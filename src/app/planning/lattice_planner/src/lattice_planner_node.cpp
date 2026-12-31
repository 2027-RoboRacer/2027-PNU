#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "f110_msgs/msg/obstacle_array.hpp"
#include "f110_msgs/msg/state_machine.hpp"
#include "f110_msgs/msg/wpnt_array.hpp"
#include "interactive_markers/interactive_marker_server.hpp"
#include "interactive_markers/menu_handler.hpp"
#include "lattice_planner/lattice_core.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace lattice_planner
{
namespace
{
constexpr double kMinDragSpeed = 0.5;    // RViz에서 끌어 내릴 수 있는 최저 속도 [m/s]
constexpr double kMaxZoneSpeed = 9.0;    // [m/s]
constexpr double kZoneSpeedStep = 0.1;   // RViz에서 끌 때의 눈금 [m/s]
constexpr double kSpeedBarHeight = 0.2;  // 1 m/s당 속도 막대 높이 [m]
constexpr double kSpeedTextSpacing = 2.0;  // 속도 숫자 간격 [m]
}  // namespace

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
    zone_length_ = declare_parameter<double>("speed_zone_length_m", 1.0);
    if (!(zone_length_ >= 0.5)) {
      throw std::invalid_argument("speed_zone_length_m must be at least 0.5");
    }
    const double rate_hz = declare_parameter<double>("rate_hz", 20.0);
    if (!(rate_hz > 0.0)) {
      throw std::invalid_argument("rate_hz must be positive");
    }

    zone_server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
      "speed_zones", get_node_base_interface(), get_node_clock_interface(),
      get_node_logging_interface(), get_node_topics_interface(), get_node_services_interface());
    buildZoneMenu();

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    const auto reliable = rclcpp::QoS(1).reliable();
    path_pub_ = create_publisher<f110_msgs::msg::WpntArray>(
      topic("local_waypoints_topic", "/local_waypoints"), reliable);
    view_pub_ = create_publisher<nav_msgs::msg::Path>(
      topic("local_path_topic", "/local_waypoints/path"), reliable);
    state_pub_ = create_publisher<f110_msgs::msg::StateMachine>(
      topic("state_topic", "/state"), latched);
    zone_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      topic("speed_zone_markers_topic", "/speed_zones/markers"), latched);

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
    speed_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      topic("speed_markers_topic", "/local_waypoints/speed_markers"), reliable);
    speed_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() {publishSpeeds();});
    // 늦게 켠 RViz에도 보이도록 1초마다 다시 낸다.
    zone_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publishZones();});
  }

private:
  using ZoneFeedback = visualization_msgs::msg::InteractiveMarkerFeedback;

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

  static std::string zoneName(size_t index) {return "speed_zone_" + std::to_string(index);}

  // 트랙 길이에 맞춰 구간을 똑같이 나누고, 구간마다 파라미터를 하나씩 둔다. 그래야 주행 중에 한
  // 구간만 바꿀 수 있다. YAML에 적은 speed_zone_<번호>는 여기서 선언할 때 읽힌다.
  void setupSpeedZones(double track_length)
  {
    zone_callback_.reset();
    const bool new_track = !zones_.empty();
    rcl_interfaces::msg::ParameterDescriptor speed;
    speed.description = "Target speed inside this zone [m/s]. 0 keeps the global path speed";
    speed.floating_point_range.resize(1);
    speed.floating_point_range[0].from_value = 0.0;
    speed.floating_point_range[0].to_value = kMaxZoneSpeed;

    const size_t count = std::max<int64_t>(1, std::llround(track_length / zone_length_));
    zones_.clear();
    dragged_zone_ = -1;
    for (size_t i = 0; i < count; ++i) {
      const std::string name = zoneName(i);
      if (!has_parameter(name)) {
        declare_parameter<double>(name, 0.0, speed);
      }
      // 주행 중에 경로가 바뀌면 이전 경로에 맞춘 속도를 새 경로에 쓰지 않는다.
      if (new_track) {
        set_parameter(rclcpp::Parameter(name, 0.0));
      }
      zones_.push_back({track_length * i / count, get_parameter(name).as_double()});
    }
    core_.setSpeedZones(zones_);
    RCLCPP_INFO(get_logger(), "속도 구간 %zu개 (%.2f m 간격)", count, track_length / count);

    // 허용 범위와 자료형은 위 descriptor로 rclcpp가 먼저 검사한다.
    zone_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        for (const auto & parameter : parameters) {
          for (size_t i = 0; i < zones_.size(); ++i) {
            if (parameter.get_name() == zoneName(i)) {
              zones_[i].speed = parameter.as_double();
              RCLCPP_INFO(
                get_logger(), "속도 구간 %zu: %.1f m/s (0은 원래 속도)", i, zones_[i].speed);
            }
          }
        }
        core_.setSpeedZones(zones_);
        publishZones();
        moveZoneHandles();
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        return result;
      });
  }

  // 구간 가운데의 전역 경로 점
  const f110_msgs::msg::Wpnt & zoneCenter(size_t index) const
  {
    const double start = zones_[index].start_s;
    const double end = index + 1 < zones_.size() ? zones_[index + 1].start_s : global_.back().s_m;
    const double middle = 0.5 * (start + end);
    return *std::min_element(
      global_.begin(), global_.end(), [middle](const auto & a, const auto & b) {
        return std::abs(a.s_m - middle) < std::abs(b.s_m - middle);
      });
  }

  // 화면에 보일 구간 속도. 정하지 않은 구간은 전역 경로 속도다.
  double shownSpeed(size_t index) const
  {
    if (dragged_zone_ == static_cast<int>(index)) {
      return dragged_speed_;
    }
    return zones_[index].speed > 0.0 ? zones_[index].speed : zoneCenter(index).vx_mps;
  }

  geometry_msgs::msg::Pose zoneHandlePose(size_t index) const
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = zoneCenter(index).x_m;
    pose.position.y = zoneCenter(index).y_m;
    pose.position.z = shownSpeed(index) * kSpeedBarHeight;
    return pose;
  }

  // RViz에서도 파라미터로 바꾼다. 그래야 ros2 param, rqt와 값이 어긋나지 않는다.
  void requestZoneSpeeds(const std::vector<rclcpp::Parameter> & parameters)
  {
    const auto result = set_parameters_atomically(parameters);
    if (!result.successful) {
      RCLCPP_WARN(get_logger(), "속도 구간 변경 실패: %s", result.reason.c_str());
    }
  }

  void buildZoneMenu()
  {
    zone_menu_.insert(
      "원래 속도로", [this](ZoneFeedback::ConstSharedPtr feedback) {
        requestZoneSpeeds({rclcpp::Parameter(feedback->marker_name, 0.0)});
      });
    for (const double speed : {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0}) {
      char title[16];
      std::snprintf(title, sizeof(title), "%.1f m/s", speed);
      zone_menu_.insert(
        title, [this, speed](ZoneFeedback::ConstSharedPtr feedback) {
          requestZoneSpeeds({rclcpp::Parameter(feedback->marker_name, speed)});
        });
    }
    zone_menu_.insert(
      "모든 구간 원래 속도로", [this](ZoneFeedback::ConstSharedPtr) {
        std::vector<rclcpp::Parameter> parameters;
        for (size_t i = 0; i < zones_.size(); ++i) {
          parameters.emplace_back(zoneName(i), 0.0);
        }
        requestZoneSpeeds(parameters);
      });
  }

  // 구간 가운데에 위아래로 끄는 손잡이를 둔다. 끄는 동안은 글자만 바뀌고 놓을 때 적용한다.
  void buildZoneHandles()
  {
    zone_server_->clear();
    for (size_t i = 0; i < zones_.size(); ++i) {
      visualization_msgs::msg::InteractiveMarker handle;
      handle.header.frame_id = "map";
      handle.name = zoneName(i);
      handle.pose = zoneHandlePose(i);
      handle.scale = 0.8;
      visualization_msgs::msg::InteractiveMarkerControl control;
      control.name = "speed";
      control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
      control.orientation.w = control.orientation.y = std::sqrt(0.5);  // x축을 위로 세운다
      control.always_visible = true;
      visualization_msgs::msg::Marker ball;
      ball.type = visualization_msgs::msg::Marker::SPHERE;
      ball.scale.x = ball.scale.y = ball.scale.z = 0.28;
      ball.color.r = 1.0;
      ball.color.g = 0.75;
      ball.color.a = 1.0;
      control.markers.push_back(ball);
      handle.controls.push_back(control);
      zone_server_->insert(
        handle, [this, i](ZoneFeedback::ConstSharedPtr feedback) {onZoneHandle(i, *feedback);});
      zone_menu_.apply(*zone_server_, handle.name);
    }
    zone_server_->applyChanges();
  }

  void moveZoneHandles()
  {
    if (global_.empty()) {
      return;
    }
    for (size_t i = 0; i < zones_.size(); ++i) {
      zone_server_->setPose(zoneName(i), zoneHandlePose(i));
    }
    zone_server_->applyChanges();
  }

  void onZoneHandle(size_t index, const ZoneFeedback & feedback)
  {
    const double speed = feedback.pose.position.z / kSpeedBarHeight;
    if (feedback.event_type == ZoneFeedback::POSE_UPDATE && std::isfinite(speed)) {
      dragged_zone_ = static_cast<int>(index);
      dragged_speed_ = std::clamp(
        std::round(speed / kZoneSpeedStep) * kZoneSpeedStep, kMinDragSpeed, kMaxZoneSpeed);
      publishZones();
    } else if (feedback.event_type == ZoneFeedback::MOUSE_UP &&
      dragged_zone_ == static_cast<int>(index))
    {
      dragged_zone_ = -1;
      requestZoneSpeeds({rclcpp::Parameter(zoneName(index), dragged_speed_)});
    }
  }

  // 구간별 선·막대(느림 빨강, 그대로 흰색, 빠름 초록)와 번호 글자(바꾼 구간은 속도까지)
  void publishZones()
  {
    if (global_.empty()) {
      return;
    }
    visualization_msgs::msg::MarkerArray markers;
    for (size_t i = 0; i < zones_.size(); ++i) {
      visualization_msgs::msg::Marker line;
      line.header.frame_id = "map";
      line.header.stamp = now();
      line.ns = "speed_zone_line";
      line.id = static_cast<int>(i);
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.08;
      const bool dragged = dragged_zone_ == static_cast<int>(i);
      const double speed = shownSpeed(i);
      const bool changed = dragged || zones_[i].speed > 0.0;
      const bool slower = changed && speed < zoneCenter(i).vx_mps;
      line.color.a = 1.0;
      line.color.r = changed && !slower ? 0.0 : 1.0;
      line.color.g = slower ? 0.0 : 1.0;
      line.color.b = changed ? 0.0 : 1.0;
      const double end = i + 1 < zones_.size() ? zones_[i + 1].start_s :
        std::numeric_limits<double>::infinity();
      for (const auto & w : global_) {
        if (w.s_m >= zones_[i].start_s && w.s_m < end) {
          geometry_msgs::msg::Point point;
          point.x = w.x_m;
          point.y = w.y_m;
          line.points.push_back(point);
        }
      }
      if (line.points.size() < 2) {
        continue;
      }
      visualization_msgs::msg::Marker text = line;
      text.ns = "speed_zone_text";
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.pose = zoneHandlePose(i);
      text.pose.position.z += 0.3;
      text.points.clear();
      text.scale.z = changed ? 0.5 : 0.35;
      char label[32];
      if (!changed) {
        std::snprintf(label, sizeof(label), "%zu", i);  // 바꾼 구간만 속도까지 보여 겹치지 않게 한다
      } else {
        std::snprintf(label, sizeof(label), "%zu: %.1f m/s%s", i, speed, dragged ? " ?" : "");
      }
      text.text = label;
      visualization_msgs::msg::Marker bar = line;
      bar.ns = "speed_zone_bar";
      bar.type = visualization_msgs::msg::Marker::CYLINDER;
      bar.points.clear();
      bar.pose = zoneHandlePose(i);
      bar.pose.position.z *= 0.5;
      bar.scale.x = bar.scale.y = 0.12;
      bar.scale.z = speed * kSpeedBarHeight;
      markers.markers.push_back(line);
      markers.markers.push_back(bar);
      markers.markers.push_back(text);
    }
    zone_pub_->publish(markers);
  }

  // 지금 내보내는 경로의 점마다 속도 막대(느림 빨강 → 빠름 초록)와 일정 간격 숫자
  void publishSpeeds()
  {
    if (local_.wpnts.empty() || speed_pub_->get_subscription_count() == 0) {
      return;
    }
    const auto [slowest, fastest] = std::minmax_element(
      local_.wpnts.begin(), local_.wpnts.end(),
      [](const auto & a, const auto & b) {return a.vx_mps < b.vx_mps;});
    const double low = slowest->vx_mps;
    const double range = std::max(fastest->vx_mps - low, 0.1);

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);  // 숫자 개수가 바뀌어도 남지 않게 한다
    visualization_msgs::msg::Marker bars;
    bars.header = local_.header;
    bars.ns = "speed_bar";
    bars.type = visualization_msgs::msg::Marker::LINE_LIST;
    bars.pose.orientation.w = 1.0;
    bars.scale.x = 0.05;
    bars.color.a = 1.0;
    double next_text = 0.0;
    for (const auto & w : local_.wpnts) {
      const double ratio = (w.vx_mps - low) / range;
      std_msgs::msg::ColorRGBA color;
      color.a = 1.0;
      color.r = std::min(1.0, 2.0 * (1.0 - ratio));
      color.g = std::min(1.0, 2.0 * ratio);
      geometry_msgs::msg::Point point;
      point.x = w.x_m;
      point.y = w.y_m;
      bars.points.push_back(point);
      point.z = w.vx_mps * kSpeedBarHeight;
      bars.points.push_back(point);
      bars.colors.insert(bars.colors.end(), 2, color);
      if (w.s_m < next_text) {
        continue;
      }
      next_text = w.s_m + kSpeedTextSpacing;
      visualization_msgs::msg::Marker text;
      text.header = local_.header;
      text.ns = "speed_text";
      text.id = static_cast<int>(markers.markers.size());
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.pose.position = point;
      text.pose.position.z += 0.2;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.4;
      text.color = color;
      char label[16];
      std::snprintf(label, sizeof(label), "%.1f", w.vx_mps);
      text.text = label;
      markers.markers.push_back(text);
    }
    markers.markers.push_back(bars);
    speed_pub_->publish(markers);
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
    setupSpeedZones(last.s + closing);
    publishZones();
    buildZoneHandles();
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
    local_ = path;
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
  f110_msgs::msg::WpntArray local_;  // 마지막으로 내보낸 경로
  std::vector<Obstacle> cautions_;
  std::vector<SpeedZone> zones_;
  double zone_length_{1.0};
  int dragged_zone_{-1};  // RViz에서 끄는 중인 구간. 없으면 -1
  double dragged_speed_{0.0};
  interactive_markers::MenuHandler zone_menu_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> zone_server_;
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
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr zone_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr zone_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr zone_timer_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr speed_pub_;
  rclcpp::TimerBase::SharedPtr speed_timer_;
};

}  // namespace lattice_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lattice_planner::LatticePlannerNode>());
  rclcpp::shutdown();
  return 0;
}
