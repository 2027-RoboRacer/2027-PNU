#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "f110_msgs/msg/obstacle_array.hpp"
#include "f110_msgs/msg/state_machine.hpp"
#include "f110_msgs/msg/wpnt_array.hpp"
#include "lattice_planner/lattice_core.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace lattice_planner
{

class LatticePlannerNode : public rclcpp::Node
{
public:
  LatticePlannerNode()
  : Node("lattice_planner_node"), core_(readParams())
  {
    odom_timeout_sec_ = declare_parameter<double>("odom_timeout_sec", 0.5);
    obstacle_timeout_sec_ = declare_parameter<double>("obstacle_timeout_sec", 1.0);
    caution_hold_sec_ = declare_parameter<double>("caution_hold_sec", 1.0);
    allow_cruise_ = declare_parameter<bool>("allow_cruise_transition", true);
    opponent_timeout_sec_ = declare_parameter<double>("opponent_stale_timeout_sec", 0.3);
    cruise_hold_sec_ = declare_parameter<double>("cruise_hold_sec", 1.5);
    const double rate_hz = declare_parameter<double>("rate_hz", 20.0);
    if (!(rate_hz > 0.0)) {
      throw std::invalid_argument("rate_hz must be positive");
    }

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    const auto reliable = rclcpp::QoS(1).reliable();
    path_pub_ = create_publisher<f110_msgs::msg::WpntArray>(
      topic("local_waypoints_topic", "/local_waypoints"), reliable);
    view_pub_ = create_publisher<nav_msgs::msg::Path>(
      topic("local_path_topic", "/local_waypoints/path"), reliable);
    state_pub_ = create_publisher<f110_msgs::msg::StateMachine>(
      topic("state_topic", "/state"), latched);

    global_sub_ = create_subscription<f110_msgs::msg::WpntArray>(
      topic("global_waypoints_topic", "/global_waypoints"), latched,
      [this](f110_msgs::msg::WpntArray::ConstSharedPtr msg) {onGlobal(*msg);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      topic("frenet_odom_topic", "/car_state/frenet/odom"), reliable,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_ = msg;
        odom_time_ = now();
      });
    obstacle_sub_ = create_subscription<f110_msgs::msg::ObstacleArray>(
      topic("obstacles_topic", "/confirmed_static_obs"), reliable,
      [this](f110_msgs::msg::ObstacleArray::ConstSharedPtr msg) {
        obstacles_ = msg;
        obstacle_time_ = now();
      });
    caution_sub_ = create_subscription<f110_msgs::msg::ObstacleArray>(
      topic("caution_topic", "/static_obs"), reliable,
      [this](f110_msgs::msg::ObstacleArray::ConstSharedPtr msg) {
        // 검출이 한두 프레임 비어도 감속이 풀리지 않게 마지막 물체를 잠시 유지한다.
        if (!msg->obstacles.empty()) {
          cautions_ = toObstacles(*msg);
          caution_time_ = now();
        }
      });
    opponent_sub_ = create_subscription<f110_msgs::msg::ObstacleArray>(
      topic("opponent_topic", "/opp_obs"), reliable,
      [this](f110_msgs::msg::ObstacleArray::ConstSharedPtr msg) {
        opponent_ = msg;
        opponent_time_ = now();
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {publish();});
  }

private:
  std::string topic(const std::string & name, const std::string & fallback)
  {
    return declare_parameter<std::string>(name, fallback);
  }

  Params readParams()
  {
    Params p;
    const auto read = [this](const char * name, double & value) {
        value = declare_parameter<double>(name, value);
      };
    read("station_step_m", p.station_step_m);
    read("lateral_step_m", p.lateral_step_m);
    read("max_offset_m", p.max_offset_m);
    read("max_slope", p.max_slope);
    read("horizon_m", p.horizon_m);
    read("half_width_m", p.half_width_m);
    read("front_length_m", p.front_length_m);
    read("rear_length_m", p.rear_length_m);
    read("obstacle_margin_m", p.obstacle_margin_m);
    read("wall_margin_m", p.wall_margin_m);
    read("longitudinal_margin_m", p.longitudinal_margin_m);
    read("max_curvature_radpm", p.max_curvature_radpm);
    read("comfort_clearance_m", p.comfort_clearance_m);
    read("weight_offset", p.weight_offset);
    read("weight_slope", p.weight_slope);
    read("weight_curvature", p.weight_curvature);
    read("weight_clearance", p.weight_clearance);
    read("weight_previous", p.weight_previous);
    read("replan_from_ego_m", p.replan_from_ego_m);
    read("stop_buffer_m", p.stop_buffer_m);
    read("max_lateral_accel_mps2", p.max_lateral_accel_mps2);
    read("decel_mps2", p.decel_mps2);
    read("obstacle_speed_mps", p.obstacle_speed_mps);
    read("caution_speed_mps", p.caution_speed_mps);
    read("interference_distance_m", p.interference_distance_m);
    read("interference_lateral_margin_m", p.interference_lateral_margin_m);
    return p;
  }

  static std::vector<Obstacle> toObstacles(const f110_msgs::msg::ObstacleArray & msg)
  {
    std::vector<Obstacle> obstacles;
    for (const auto & o : msg.obstacles) {
      obstacles.push_back({o.s_start, o.s_end, o.d_right, o.d_left});
    }
    return obstacles;
  }

  // 상대차를 따라갈지 정한다. 진입은 실제로 보일 때만 하고, 놓친 뒤에는 cruise_hold_sec 동안
  // 유지한다. 바로 풀면 cruise_controller의 속도 상한이 사라져 가려진 상대차로 가속한다.
  bool updateCruise(const Ego & ego, const rclcpp::Time & stamp)
  {
    if (allow_cruise_ && opponent_ &&
      (stamp - opponent_time_).seconds() < opponent_timeout_sec_)
    {
      for (const auto & o : opponent_->obstacles) {
        const Opponent opponent{o.s_center, o.d_center, 0.5 * std::abs(o.d_left - o.d_right)};
        if (!o.is_static && (o.is_visible || cruising_) &&
          core_.opponentInterferes(ego, opponent))
        {
          interference_time_ = stamp;
          interference_seen_ = true;
        }
      }
    }
    const bool cruising = interference_seen_ &&
      (stamp - interference_time_).seconds() < cruise_hold_sec_;
    if (cruising != cruising_) {
      RCLCPP_INFO(get_logger(), cruising ? "크루즈 시작: 앞에 상대차" : "크루즈 종료: 앞이 비었음");
    }
    cruising_ = cruising;
    return cruising;
  }

  void onGlobal(const f110_msgs::msg::WpntArray & msg)
  {
    // 전역 경로는 주기적으로 같은 내용이 다시 온다. 바뀐 경우에만 다시 만든다.
    if (msg.wpnts == global_ || msg.wpnts.size() < 8) {
      return;
    }
    std::vector<RefPoint> reference;
    for (const auto & w : msg.wpnts) {
      reference.push_back(
        {w.s_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm, w.d_left, w.d_right, w.vx_mps});
    }
    const auto & last = reference.back();
    const double closing = std::hypot(
      reference.front().x - last.x, reference.front().y - last.y);
    core_.setReference(reference, last.s + closing);
    global_ = msg.wpnts;
    RCLCPP_INFO(
      get_logger(), "전역 경로 수신: %zu점, %.1f m", reference.size(), last.s + closing);
  }

  void publish()
  {
    if (!core_.ready() || !odom_) {
      return;
    }
    const auto stamp = now();
    const bool odom_ok = (stamp - odom_time_).seconds() < odom_timeout_sec_;
    const bool obstacles_ok = obstacles_ &&
      (stamp - obstacle_time_).seconds() < obstacle_timeout_sec_;
    if (!odom_ok || !obstacles_ok) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "입력 끊김(위치 %s, 장애물 %s) — 정지",
        odom_ok ? "정상" : "끊김", obstacles_ok ? "정상" : "끊김");
    }

    Ego ego;
    ego.s = odom_->pose.pose.position.x;
    ego.d = odom_->pose.pose.position.y;
    const auto & q = odom_->pose.pose.orientation;
    ego.slope = std::tan(std::clamp(2.0 * std::atan2(q.z, q.w), -1.0, 1.0));
    if (!std::isfinite(ego.s) || !std::isfinite(ego.d) || !std::isfinite(ego.slope)) {
      return;
    }
    std::vector<Obstacle> obstacles;
    if (obstacles_) {
      obstacles = toObstacles(*obstacles_);
    }
    if (!cautions_.empty() && (stamp - caution_time_).seconds() > caution_hold_sec_) {
      cautions_.clear();
    }
    const Plan plan = core_.plan(ego, obstacles, cautions_);
    if (plan.blocked) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "통과할 틈이 없음 — 앞에서 정지 (s=%.1f, d=%.2f)",
        ego.s, ego.d);
    }

    f110_msgs::msg::WpntArray path;
    path.header.stamp = stamp;
    path.header.frame_id = "map";
    nav_msgs::msg::Path view;
    view.header = path.header;
    for (size_t i = 0; i < plan.points.size(); ++i) {
      const auto & p = plan.points[i];
      f110_msgs::msg::Wpnt w = global_[i];
      w.d_m = p.d;
      w.x_m = p.x;
      w.y_m = p.y;
      w.d_left = p.ref.d_left - p.d;
      w.d_right = p.ref.d_right + p.d;
      w.psi_rad = p.yaw;
      w.kappa_radpm = p.kappa;
      w.vx_mps = odom_ok && obstacles_ok ? p.speed : 0.0;
      path.wpnts.push_back(w);
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      pose.pose.orientation.z = std::sin(0.5 * p.yaw);
      pose.pose.orientation.w = std::cos(0.5 * p.yaw);
      view.poses.push_back(pose);
    }
    path_pub_->publish(path);
    view_pub_->publish(view);

    f110_msgs::msg::StateMachine state;
    state.header = path.header;
    // 경로는 상태와 상관없이 같으므로, 회피 중에도 상대차가 있으면 CRUISE로 속도를 제한한다.
    state.state = f110_msgs::msg::StateMachine::STATE_GLOBAL;
    if (updateCruise(ego, stamp)) {
      state.state = f110_msgs::msg::StateMachine::STATE_CRUISE;
    } else if (plan.avoiding) {
      state.state = f110_msgs::msg::StateMachine::STATE_AVOID;
    }
    state_pub_->publish(state);
  }

  LatticeCore core_;
  double odom_timeout_sec_{0.5};
  double obstacle_timeout_sec_{1.0};
  double caution_hold_sec_{1.0};
  bool allow_cruise_{true};
  double opponent_timeout_sec_{0.3};
  double cruise_hold_sec_{1.5};
  bool cruising_{false};
  bool interference_seen_{false};
  std::vector<f110_msgs::msg::Wpnt> global_;
  std::vector<Obstacle> cautions_;
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  f110_msgs::msg::ObstacleArray::ConstSharedPtr obstacles_;
  rclcpp::Time odom_time_;
  f110_msgs::msg::ObstacleArray::ConstSharedPtr opponent_;
  rclcpp::Time obstacle_time_;
  rclcpp::Time caution_time_;
  rclcpp::Time opponent_time_;
  rclcpp::Time interference_time_;
  rclcpp::Publisher<f110_msgs::msg::WpntArray>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr view_pub_;
  rclcpp::Publisher<f110_msgs::msg::StateMachine>::SharedPtr state_pub_;
  rclcpp::Subscription<f110_msgs::msg::WpntArray>::SharedPtr global_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<f110_msgs::msg::ObstacleArray>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<f110_msgs::msg::ObstacleArray>::SharedPtr caution_sub_;
  rclcpp::Subscription<f110_msgs::msg::ObstacleArray>::SharedPtr opponent_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace lattice_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lattice_planner::LatticePlannerNode>());
  rclcpp::shutdown();
  return 0;
}
