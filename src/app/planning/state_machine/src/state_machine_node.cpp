#include "state_machine/state_machine_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace state_machine
{
namespace
{

double track_length_from(const f110_msgs::msg::WpntArray & global_wpnts)
{
  const auto & wpnts = global_wpnts.wpnts;
  if (wpnts.size() < 2U) {
    return 0.0;
  }
  const double last_gap = wpnts.back().s_m - wpnts[wpnts.size() - 2U].s_m;
  return wpnts.back().s_m + std::max(0.0, last_gap);
}

}  // namespace

StateMachineNode::StateMachineNode()
: Node("state_machine_node")
{
  declare_parameter<std::string>("state_topic", "/state");
  declare_parameter<std::string>("local_waypoints_topic", "/local_waypoints");
  declare_parameter<std::string>("local_path_topic", "/local_waypoints/path");
  declare_parameter<std::string>("frenet_odom_topic", "/car_state/frenet/odom");
  declare_parameter<std::string>("global_waypoints_topic", "/global_waypoints");
  declare_parameter<std::string>("avoid_waypoints_topic", "/avoid_waypoints");
  declare_parameter<std::string>("opponent_topic", "/opp_obs");
  declare_parameter<std::string>("frame_id", "map");
  declare_parameter<std::string>("handoff_ot_line", "raceline_global_handoff");

  declare_parameter<double>("publish_rate_hz", 20.0);
  declare_parameter<double>("global_publisher_warn_timeout_sec", 5.0);
  declare_parameter<double>("frenet_stale_timeout_sec", 5.0);
  declare_parameter<double>("avoid_path_timeout_sec", 0.5);
  declare_parameter<double>("opponent_stale_timeout_sec", 0.3);

  // 간섭 판단은 /opp_obs의 위치·속도·공분산을 이용해 이 노드가 직접 수행한다.
  declare_parameter<double>("interference_distance_m", 5.0);
  declare_parameter<double>("interference_horizon_sec", 1.0);
  declare_parameter<double>("interference_p_on", 0.7);
  declare_parameter<double>("interference_p_off", 0.4);
  declare_parameter<double>("interference_ego_half_width_m", 0.16);
  declare_parameter<double>("interference_lateral_margin_m", 0.10);
  declare_parameter<double>("interference_ego_front_offset_m", 0.25);

  declare_parameter<bool>("allow_avoid_transition", true);
  declare_parameter<bool>("allow_cruise_transition", true);

  // CRUISE -> GLOBAL 이탈 M-of-N(프레임 단위). 진입은 즉시(감속=안전 방향)이고
  // 이탈만 확인 게이트를 거친다.
  declare_parameter<int64_t>("cruise_exit_window_size", 30);
  declare_parameter<int64_t>("cruise_exit_min_hits", 30);


  state_topic_ = get_parameter("state_topic").as_string();
  local_waypoints_topic_ = get_parameter("local_waypoints_topic").as_string();
  local_path_topic_ = get_parameter("local_path_topic").as_string();
  frame_id_ = get_parameter("frame_id").as_string();
  handoff_ot_line_ = get_parameter("handoff_ot_line").as_string();

  allow_avoid_transition_ = get_parameter("allow_avoid_transition").as_bool();
  allow_cruise_transition_ = get_parameter("allow_cruise_transition").as_bool();
  cruise_exit_window_size_ = std::max<int64_t>(
    1, get_parameter("cruise_exit_window_size").as_int());
  cruise_exit_min_hits_ = std::clamp<int64_t>(
    get_parameter("cruise_exit_min_hits").as_int(),
    1,
    cruise_exit_window_size_);

  const double publish_rate_hz = get_parameter("publish_rate_hz").as_double();
  global_publisher_warn_timeout_sec_ =
    get_parameter("global_publisher_warn_timeout_sec").as_double();
  frenet_stale_timeout_sec_ = get_parameter("frenet_stale_timeout_sec").as_double();
  avoid_path_timeout_sec_ = get_parameter("avoid_path_timeout_sec").as_double();
  opponent_stale_timeout_sec_ = get_parameter("opponent_stale_timeout_sec").as_double();

  interference_distance_m_ = get_parameter("interference_distance_m").as_double();
  interference_horizon_sec_ = get_parameter("interference_horizon_sec").as_double();
  interference_p_on_ = get_parameter("interference_p_on").as_double();
  interference_p_off_ = get_parameter("interference_p_off").as_double();
  interference_ego_half_width_m_ = get_parameter("interference_ego_half_width_m").as_double();
  interference_lateral_margin_m_ = get_parameter("interference_lateral_margin_m").as_double();
  interference_ego_front_offset_m_ =
    get_parameter("interference_ego_front_offset_m").as_double();

  if (!std::isfinite(publish_rate_hz) || publish_rate_hz <= 0.0) {
    throw std::invalid_argument("publish_rate_hz must be finite and positive");
  }
  if (!std::isfinite(global_publisher_warn_timeout_sec_) ||
    global_publisher_warn_timeout_sec_ <= 0.0)
  {
    throw std::invalid_argument(
            "global_publisher_warn_timeout_sec must be finite and positive");
  }
  if (!std::isfinite(frenet_stale_timeout_sec_) || frenet_stale_timeout_sec_ <= 0.0) {
    throw std::invalid_argument("frenet_stale_timeout_sec must be finite and positive");
  }
  if (!std::isfinite(avoid_path_timeout_sec_) || avoid_path_timeout_sec_ <= 0.0) {
    throw std::invalid_argument("avoid_path_timeout_sec must be finite and positive");
  }
  if (!std::isfinite(opponent_stale_timeout_sec_) || opponent_stale_timeout_sec_ <= 0.0) {
    throw std::invalid_argument("opponent_stale_timeout_sec must be finite and positive");
  }
  if (!std::isfinite(interference_distance_m_) || interference_distance_m_ <= 0.0 ||
    !std::isfinite(interference_horizon_sec_) || interference_horizon_sec_ < 0.0 ||
    !std::isfinite(interference_ego_half_width_m_) || interference_ego_half_width_m_ < 0.0 ||
    !std::isfinite(interference_lateral_margin_m_) || interference_lateral_margin_m_ < 0.0 ||
    !std::isfinite(interference_ego_front_offset_m_) || interference_ego_front_offset_m_ < 0.0)
  {
    throw std::invalid_argument("invalid interference geometry parameter value");
  }
  if (!std::isfinite(interference_p_on_) || !std::isfinite(interference_p_off_) ||
    interference_p_on_ <= 0.0 || interference_p_on_ > 1.0 ||
    interference_p_off_ < 0.0 || interference_p_off_ >= interference_p_on_)
  {
    throw std::invalid_argument("interference_p_on/p_off must satisfy 0 <= p_off < p_on <= 1");
  }
  if (handoff_ot_line_.empty()) {
    throw std::invalid_argument("handoff_ot_line must be non-empty");
  }
  const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
  const auto volatile_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
  const auto global_qos = rclcpp::QoS(1).reliable().transient_local();

  state_pub_ = create_publisher<f110_msgs::msg::StateMachine>(state_topic_, state_qos);
  local_waypoints_pub_ =
    create_publisher<f110_msgs::msg::WpntArray>(local_waypoints_topic_, volatile_qos);
  local_path_pub_ = create_publisher<nav_msgs::msg::Path>(local_path_topic_, volatile_qos);

  frenet_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    get_parameter("frenet_odom_topic").as_string(),
    volatile_qos,
    std::bind(&StateMachineNode::on_frenet_odom, this, std::placeholders::_1));
  global_sub_ = create_subscription<f110_msgs::msg::WpntArray>(
    get_parameter("global_waypoints_topic").as_string(),
    global_qos,
    std::bind(&StateMachineNode::on_global_waypoints, this, std::placeholders::_1));
  avoid_sub_ = create_subscription<f110_msgs::msg::OTWpntArray>(
    get_parameter("avoid_waypoints_topic").as_string(),
    volatile_qos,
    std::bind(&StateMachineNode::on_avoid_wpnts, this, std::placeholders::_1));
  opponent_sub_ = create_subscription<f110_msgs::msg::ObstacleArray>(
    get_parameter("opponent_topic").as_string(),
    volatile_qos,
    std::bind(&StateMachineNode::on_opponent, this, std::placeholders::_1));

  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / publish_rate_hz));
  timer_ = create_wall_timer(period, std::bind(&StateMachineNode::publish_state_cycle, this));

  RCLCPP_INFO(
    get_logger(),
    "Integrated state_machine_node started: state='%s', local_waypoints='%s'.",
    state_topic_.c_str(),
    local_waypoints_topic_.c_str());
  if (!allow_avoid_transition_ && !allow_cruise_transition_) {
    RCLCPP_WARN(
      get_logger(),
      "Both AVOID and CRUISE transitions are disabled. The FSM will stay in GLOBAL.");
  }
}

bool StateMachineNode::is_fresh(const rclcpp::Time & stamp, double timeout_sec) const
{
  return (now() - stamp).seconds() <= timeout_sec;
}

bool StateMachineNode::cruise_clear_confirmed() const
{
  return std::count(cruise_clear_history_.begin(), cruise_clear_history_.end(), true) >=
         cruise_exit_min_hits_;
}

bool StateMachineNode::has_valid_global() const
{
  return has_global_ && global_wpnts_msg_ != nullptr && global_wpnts_msg_->wpnts.size() >= 2U;
}

bool StateMachineNode::has_fresh_frenet() const
{
  return has_frenet_ && frenet_odom_msg_ != nullptr &&
         is_fresh(last_frenet_time_, frenet_stale_timeout_sec_);
}

bool StateMachineNode::has_fresh_avoid_wpnts() const
{
  return avoid_wpnts_msg_ != nullptr && is_fresh(last_avoid_time_, avoid_path_timeout_sec_);
}

bool StateMachineNode::has_interfering_opponent()
{
  if (!allow_cruise_transition_ || !opponent_seen_ ||
    !is_fresh(last_opponent_time_, opponent_stale_timeout_sec_))
  {
    interference_probabilistic_latched_ = false;
    interference_probabilistic_latched_id_ = -1;
    return false;
  }
  return evaluate_probabilistic_interference();
}

bool StateMachineNode::evaluate_probabilistic_interference()
{
  if (!selected_opponent_.has_value() || !has_fresh_frenet() || !has_valid_global()) {
    interference_probabilistic_latched_ = false;
    interference_probabilistic_latched_id_ = -1;
    return false;
  }
  const double track_length = track_length_from(*global_wpnts_msg_);
  if (!(track_length > 0.0)) {
    interference_probabilistic_latched_ = false;
    interference_probabilistic_latched_id_ = -1;
    return false;
  }

  const auto & opponent = selected_opponent_.value();

  InterferenceEgoState ego;
  ego.s = frenet_odom_msg_->pose.pose.position.x;
  ego.d = frenet_odom_msg_->pose.pose.position.y;
  ego.vs = frenet_odom_msg_->twist.twist.linear.x;
  ego.track_length = track_length;

  InterferenceOpponentState opponent_state;
  opponent_state.id = opponent.id;
  opponent_state.s_center = opponent.s_center;
  opponent_state.s_start = opponent.s_start;
  opponent_state.s_end = opponent.s_end;
  opponent_state.d_center = opponent.d_center;
  opponent_state.vs = opponent.vs;
  opponent_state.vd = opponent.vd;
  opponent_state.s_var = opponent.s_var;
  opponent_state.d_var = opponent.d_var;
  opponent_state.vs_var = opponent.vs_var;
  opponent_state.vd_var = opponent.vd_var;
  opponent_state.s_vs_cov = opponent.s_vs_cov;
  opponent_state.d_vd_cov = opponent.d_vd_cov;
  opponent_state.d_left = opponent.d_left;
  opponent_state.d_right = opponent.d_right;
  opponent_state.is_visible = opponent.is_visible;

  InterferenceGeometryConfig config;
  config.distance_m = interference_distance_m_;
  config.horizon_sec = interference_horizon_sec_;
  config.ego_half_width_m = interference_ego_half_width_m_;
  config.lateral_margin_m = interference_lateral_margin_m_;
  config.ego_front_offset_m = interference_ego_front_offset_m_;

  const double p_star = interferenceProbability(ego, opponent_state, config);
  const double longitudinal_gap_m = longitudinalGapMeters(ego, opponent_state, config);
  const bool close_enough = longitudinal_gap_m <= interference_distance_m_;

  const bool same_latched_opponent =
    interference_probabilistic_latched_ &&
    interference_probabilistic_latched_id_ == opponent.id;
  // 고스트 게이트: 진입은 실측 프레임(is_visible)에서만, 래치 유지는 예측 프레임에서도 허용.
  // 종방향/횡방향 두 조건은 OR: 어느 한쪽만 충족해도 간섭으로 판정한다(2026-08-25 복원).
  const bool interfering = same_latched_opponent ?
    (close_enough || p_star > interference_p_off_) :
    (opponent.is_visible && (close_enough || p_star >= interference_p_on_));

  interference_probabilistic_latched_ = interfering;
  interference_probabilistic_latched_id_ = interfering ? opponent.id : -1;
  return interfering;
}

bool StateMachineNode::validate_global_waypoints(
  const f110_msgs::msg::WpntArray & message,
  std::string * error) const
{
  if (message.wpnts.size() < 2U) {
    *error = "global path requires at least two waypoints";
    return false;
  }

  for (std::size_t index = 0U; index < message.wpnts.size(); ++index) {
    const auto & waypoint = message.wpnts[index];
    if (!std::isfinite(waypoint.s_m) || !std::isfinite(waypoint.x_m) ||
      !std::isfinite(waypoint.y_m))
    {
      *error = "global path contains non-finite s_m/x_m/y_m values";
      return false;
    }
    if (index > 0U && waypoint.s_m <= message.wpnts[index - 1U].s_m) {
      *error = "global s_m must be strictly increasing";
      return false;
    }
  }
  return true;
}

bool StateMachineNode::planner_is_avoiding() const
{
  return allow_avoid_transition_ && has_fresh_avoid_wpnts() &&
         avoid_wpnts_msg_->ot_line != handoff_ot_line_;
}

void StateMachineNode::on_frenet_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (msg == nullptr) {
    return;
  }
  has_frenet_ = true;
  frenet_odom_msg_ = msg;
  last_frenet_time_ = now();
}

void StateMachineNode::on_global_waypoints(const f110_msgs::msg::WpntArray::SharedPtr msg)
{
  std::string error = "global waypoint message is null";
  if (msg == nullptr || !validate_global_waypoints(*msg, &error)) {
    has_global_ = false;
    global_wpnts_msg_.reset();
    RCLCPP_ERROR(get_logger(), "Rejected global waypoints: %s.", error.c_str());
    return;
  }

  global_wpnts_msg_ = msg;
  has_global_ = true;
  last_global_receive_time_ = now();
}

void StateMachineNode::on_avoid_wpnts(const f110_msgs::msg::OTWpntArray::SharedPtr msg)
{
  if (msg == nullptr || msg->wpnts.size() < 2U) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Ignored an empty local planner path.");
    return;
  }
  avoid_wpnts_msg_ = msg;
  last_avoid_time_ = now();
  // 받은 즉시 넘겨 타이머 주기만큼 늦지 않게 한다.
  publish_selected_waypoints();
}

void StateMachineNode::on_opponent(const f110_msgs::msg::ObstacleArray::SharedPtr msg)
{
  if (msg == nullptr) {
    return;
  }
  opponent_seen_ = true;
  // /opp_obs publishes at most one nearest-ahead confirmed dynamic object. Cache the first
  // non-static, fully-finite entry; NaN/Inf must not reach the predicate's sqrt()/erfc() calls.
  selected_opponent_.reset();
  for (const auto & obstacle : msg->obstacles) {
    if (obstacle.is_static) {
      continue;
    }
    const bool finite =
      std::isfinite(obstacle.s_center) && std::isfinite(obstacle.s_start) &&
      std::isfinite(obstacle.s_end) && std::isfinite(obstacle.d_center) &&
      std::isfinite(obstacle.d_left) && std::isfinite(obstacle.d_right) &&
      std::isfinite(obstacle.vs) && std::isfinite(obstacle.vd) &&
      std::isfinite(obstacle.s_var) && std::isfinite(obstacle.d_var) &&
      std::isfinite(obstacle.vs_var) && std::isfinite(obstacle.vd_var) &&
      std::isfinite(obstacle.s_vs_cov) && std::isfinite(obstacle.d_vd_cov);
    if (!finite) {
      continue;
    }
    selected_opponent_ = obstacle;
    break;
  }
  last_opponent_time_ = now();
}

uint8_t StateMachineNode::resolve_requested_state()
{
  const uint8_t previous_state = committed_state_;
  const bool cruise_requested = has_interfering_opponent();

  // CRUISE 진입은 즉시, 이탈은 M-of-N으로 확인한다. 상대차가 잠깐 가려졌다고 바로 풀면
  // cruise_controller의 속도 상한이 사라져 가려진 상대차로 가속한다.
  cruise_clear_history_.push_back(!cruise_requested);
  while (static_cast<int64_t>(cruise_clear_history_.size()) > cruise_exit_window_size_) {
    cruise_clear_history_.pop_front();
  }
  const bool cruising = cruise_requested ||
    (previous_state == f110_msgs::msg::StateMachine::STATE_CRUISE && !cruise_clear_confirmed());

  // CRUISE가 AVOID보다 우선이다. 경로는 상태와 상관없이 플래너의 것이라 회피는 계속되고,
  // 속도 상한만 더해진다.
  if (cruising) {
    committed_state_ = f110_msgs::msg::StateMachine::STATE_CRUISE;
  } else if (planner_is_avoiding()) {
    committed_state_ = f110_msgs::msg::StateMachine::STATE_AVOID;
  } else {
    committed_state_ = f110_msgs::msg::StateMachine::STATE_GLOBAL;
  }
  if (committed_state_ != previous_state) {
    cruise_clear_history_.clear();
  }
  return committed_state_;
}

void StateMachineNode::publish_state_cycle()
{
  const bool global_ready = has_valid_global();
  const bool frenet_ready = has_fresh_frenet();

  if (!global_ready || !frenet_ready) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "FSM inputs: global=%s frenet=%s opp_obs=%s.",
      global_ready ? "true" : "false",
      frenet_ready ? "true" : "false",
      opponent_seen_ ? (has_interfering_opponent() ? "interfering" : "clear") : "unseen");
  }
  if (global_ready &&
    (now() - last_global_receive_time_).seconds() > global_publisher_warn_timeout_sec_)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Global waypoint publisher is silent; continuing with the last validated static path.");
  }

  const uint8_t state = resolve_requested_state();
  f110_msgs::msg::StateMachine message;
  message.header.stamp = now();
  message.header.frame_id = frame_id_;
  message.state = state;
  state_pub_->publish(message);
  // 플래너가 있으면 경로는 on_avoid_wpnts가 받는 대로 내보낸다.
  if (!has_fresh_avoid_wpnts()) {
    publish_selected_waypoints();
  }

  if (!last_published_state_.has_value() || last_published_state_.value() != state) {
    RCLCPP_INFO(get_logger(), "Published state changed to %u.", state);
    last_published_state_ = state;
  }
}

void StateMachineNode::publish_selected_waypoints()
{
  if (!has_fresh_frenet()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Frenet odometry is stale; local waypoint publication stopped.");
    return;
  }
  if (!has_valid_global()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "No validated global waypoints; local waypoint publication stopped.");
    return;
  }

  const rclcpp::Time stamp = now();
  const auto waypoints = select_waypoints(stamp);
  if (!waypoints.has_value()) {
    return;
  }

  local_waypoints_pub_->publish(waypoints.value());
  local_path_pub_->publish(build_path(waypoints.value()));
}

std::optional<f110_msgs::msg::WpntArray> StateMachineNode::select_waypoints(
  const rclcpp::Time & stamp)
{
  if (has_fresh_avoid_wpnts()) {
    return convert_ot_waypoints(*avoid_wpnts_msg_, stamp);
  }
  // 플래너가 켜져 있는데 경로가 없거나 끊겼으면 아무것도 내지 않는다. 제어가 안전 정지한다.
  // 여기서 글로벌 라인으로 바꾸면 장애물로 돌진할 수 있다.
  if (avoid_wpnts_msg_ != nullptr || avoid_sub_->get_publisher_count() > 0U) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Local planner path is missing or stale; local waypoint publication stopped.");
    return std::nullopt;
  }
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "No local planner: following the global line WITHOUT obstacle avoidance.");
  return build_global_waypoints(stamp);
}

std::optional<f110_msgs::msg::WpntArray> StateMachineNode::build_global_waypoints(
  const rclcpp::Time & stamp)
{
  if (!has_valid_global()) {
    return std::nullopt;
  }
  // 창 없이 통과. 제어기는 이 배열을 닫힌 루프로 판정해 자체 인덱스 추적기로 추종한다
  // (2026-08-26 docs/global_passthrough_proposal.md). Frenet 신선도 게이트는 호출자
  // publish_selected_waypoints()가 유지한다 — /local_waypoints 발행 자체가 하트비트다.
  f110_msgs::msg::WpntArray output = *global_wpnts_msg_;
  output.header.stamp = stamp;
  if (output.header.frame_id.empty()) {
    output.header.frame_id = frame_id_;
  }
  return output;
}

f110_msgs::msg::WpntArray StateMachineNode::convert_ot_waypoints(
  const f110_msgs::msg::OTWpntArray & source,
  const rclcpp::Time & stamp) const
{
  f110_msgs::msg::WpntArray output;
  output.header = source.header;
  output.header.stamp = stamp;
  if (output.header.frame_id.empty()) {
    output.header.frame_id = frame_id_;
  }
  output.wpnts = source.wpnts;
  return output;
}

nav_msgs::msg::Path StateMachineNode::build_path(
  const f110_msgs::msg::WpntArray & waypoints) const
{
  nav_msgs::msg::Path path;
  path.header = waypoints.header;
  path.poses.reserve(waypoints.wpnts.size());
  for (const auto & waypoint : waypoints.wpnts) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = waypoint.x_m;
    pose.pose.position.y = waypoint.y_m;
    pose.pose.position.z = 0.0;
    const double half_yaw = waypoint.psi_rad * 0.5;
    pose.pose.orientation.z = std::sin(half_yaw);
    pose.pose.orientation.w = std::cos(half_yaw);
    path.poses.push_back(std::move(pose));
  }
  return path;
}

}  // namespace state_machine

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<state_machine::StateMachineNode>());
  rclcpp::shutdown();
  return 0;
}
