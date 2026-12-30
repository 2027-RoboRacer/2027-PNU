// drive_calibration_node: 직진 중립·거리 스케일·좌우 조향 게인을 실차 주행으로 측정한다.
// 자율 체결 한 번에 측정 한 번. 값은 화면과 파일로 알려 주기만 하고 vesc.yaml은 고치지 않는다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "drive_calibration/calibration_math.hpp"

namespace dc = drive_calibration;
using std::placeholders::_1;

namespace
{
// SSH나 터미널이 끊기면 온다. 바로 죽지 않고 정지 명령을 낸 뒤 끝낸다.
volatile std::sig_atomic_t g_hangup = 0;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = 180.0 / kPi;

double mean(const std::vector<double> & v)
{
  double sum = 0.0;
  for (double x : v) {sum += x;}
  return sum / static_cast<double>(v.size());
}

double spread(const std::vector<double> & v)
{
  const auto [lo, hi] = std::minmax_element(v.begin(), v.end());
  return *hi - *lo;
}
}  // namespace

class DriveCalibrationNode : public rclcpp::Node
{
public:
  DriveCalibrationNode()
  : Node("drive_calibration_node")
  {
    mode_ = declare_parameter<std::string>("mode", "straight");
    // vesc.yaml에서 와야 하는 값이라 기본값을 두지 않는다. 없으면 시작하지 않는다.
    map_.offset = declare_parameter<double>("steering_angle_to_servo_offset");
    map_.gain_left = declare_parameter<double>("steering_angle_to_servo_gain_left");
    map_.gain_right = declare_parameter<double>("steering_angle_to_servo_gain_right");
    map_.servo_min = declare_parameter<double>("servo_min");
    map_.servo_max = declare_parameter<double>("servo_max");
    erpm_gain_ = declare_parameter<double>("speed_to_erpm_gain");
    wheelbase_ = declare_parameter<double>("wheelbase", 0.33);
    understeer_left_ = declare_parameter<double>("understeer_gradient_left", 0.014);
    understeer_right_ = declare_parameter<double>("understeer_gradient_right", 0.019);

    drive_topic_ = declare_parameter<std::string>("drive_topic", "/drive");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/pf/pose/odom");
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "/sensors/imu/raw");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    mode_topic_ = declare_parameter<std::string>("drive_mode_topic", "/drive_mode");
    const auto deadman_topic =
      declare_parameter<std::string>("deadman_topic", "/autonomous_unlock");
    deadman_timeout_ = declare_parameter<double>("deadman_timeout", 0.25);
    deadman_release_time_ = declare_parameter<double>("deadman_release_time", 0.5);
    engaged_value_ = declare_parameter<std::string>("engaged_mode_value", "autonomous");
    imu_scale_ = declare_parameter<double>("imu_angular_scale", kPi / 180.0);

    odom_speed_sign_ = declare_parameter<double>("odom_speed_sign", 1.0);
    speed_ = declare_parameter<double>("speed", 1.0);
    launch_speed_ = declare_parameter<double>("launch_speed", 0.9);
    launch_exit_speed_ = declare_parameter<double>("launch_exit_speed", 0.5);
    straight_distance_ = declare_parameter<double>("straight_distance", 5.0);
    const auto straight_runs = declare_parameter<int>("straight_runs", 4);
    const auto angles =
      declare_parameter<std::vector<double>>("steering_angles", {0.15, 0.25, 0.35});
    const double target_distance = declare_parameter<double>("target_distance", 5.0);
    const double target_angle = declare_parameter<double>("target_angle", 0.25);
    target_distance_ = target_distance;
    brake_deceleration_ = declare_parameter<double>("brake_deceleration", 2.0);
    stop_hold_ = declare_parameter<double>("stop_hold", 1.0);
    straight_ = mode_ == "straight" || mode_ == "tape_straight";
    tape_ = mode_ == "tape_straight" || mode_ == "tape_steering";
    circle_turns_ = declare_parameter<double>("circle_turns", 1.0);
    settle_time_ = declare_parameter<double>("settle_time", 1.0);

    still_time_ = declare_parameter<double>("still_time", 2.0);
    still_speed_ = declare_parameter<double>("still_speed", 0.2);
    still_tolerance_ = declare_parameter<double>("still_yaw_rate_tolerance", 0.01);

    stop_distance_ = declare_parameter<double>("obstacle_stop_distance", 1.0);
    stop_half_angle_ = declare_parameter<double>("obstacle_half_angle", 0.35);
    sensor_timeout_ = declare_parameter<double>("sensor_timeout", 0.3);
    mode_timeout_ = declare_parameter<double>("drive_mode_timeout", 1.0);
    launch_timeout_ = declare_parameter<double>("launch_timeout", 2.0);
    accel_timeout_ = declare_parameter<double>("accel_timeout", 8.0);
    measure_timeout_ = declare_parameter<double>("measure_timeout", 40.0);
    max_straight_error_ = declare_parameter<double>("max_straight_error", 0.15);
    max_ratio_error_ = declare_parameter<double>("max_steering_ratio_error", 0.5);

    const double loop_rate = declare_parameter<double>("loop_rate", 50.0);
    result_dir_ = declare_parameter<std::string>("result_directory", "");

    // 정지로 보는 속도에서는 출발 판정이 나면 안 되므로 launch_exit_speed > still_speed.
    require(std::abs(odom_speed_sign_) == 1.0, "odom_speed_sign은 1.0 또는 -1.0이어야 합니다");
    require(launch_timeout_ > 0.0, "launch_timeout은 양수여야 합니다");
    require(deadman_timeout_ > 0.0 && deadman_release_time_ > deadman_timeout_,
      "deadman_release_time > deadman_timeout > 0 이어야 합니다");
    require(speed_ > launch_exit_speed_ && speed_ <= 2.0,
      "speed는 launch_exit_speed보다 크고 2.0 m/s 이하여야 합니다");
    require(launch_speed_ > launch_exit_speed_ && launch_exit_speed_ > still_speed_,
      "launch_speed > launch_exit_speed > still_speed 이어야 합니다");
    require(straight_distance_ > 0.0 && straight_runs > 0 && circle_turns_ > 0.0 &&
      loop_rate > 0.0 && brake_deceleration_ > 0.0 && wheelbase_ > 0.0 && erpm_gain_ > 0.0,
      "거리·횟수·주기·축거·erpm 게인은 양수여야 합니다");
    require(map_.gain_left * map_.gain_right > 0.0, "좌우 servo 게인은 0이 아니고 부호가 같아야 합니다");
    require(map_.servo_min < map_.offset && map_.offset < map_.servo_max,
      "offset이 servo_min~servo_max 밖입니다");

    if (mode_ == "tape_straight") {
      require(target_distance > 0.0, "target_distance는 양수여야 합니다");
      commands_ = {0.0};
    } else if (mode_ == "tape_steering") {
      require(target_angle != 0.0 && target_angle <= map_.max_left() &&
        -target_angle <= map_.max_right(), "target_angle이 0이거나 servo 한계를 넘습니다");
      commands_ = {target_angle};
    } else if (mode_ == "straight") {
      commands_.assign(static_cast<size_t>(straight_runs), 0.0);
    } else if (mode_ == "steering") {
      require(!angles.empty(), "steering_angles가 비어 있습니다");
      for (double angle : angles) {
        require(angle > 0.0 && angle <= map_.max_left() && angle <= map_.max_right(),
          "steering_angles에 servo 한계를 넘는 각이 있습니다. 클리핑된 표본은 게인을 왜곡합니다");
        commands_.push_back(angle);
        commands_.push_back(-angle);
      }
    } else {
      require(false, "mode는 straight, steering, tape_straight, tape_steering 중 하나여야 합니다");
    }

    if (result_dir_.empty()) {
      const char * home = std::getenv("HOME");
      result_dir_ = std::string(home ? home : "/tmp") + "/.f1tenth/calibration";
    }

    // 센서는 발행자가 BEST_EFFORT여도 받을 수 있도록 SensorDataQoS로 구독한다.
    const auto sensor_qos = rclcpp::SensorDataQoS();
    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic_, 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, sensor_qos, std::bind(&DriveCalibrationNode::on_odom, this, _1));
    pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      pose_topic, sensor_qos, std::bind(&DriveCalibrationNode::on_pose, this, _1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, sensor_qos, std::bind(&DriveCalibrationNode::on_imu, this, _1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, sensor_qos, std::bind(&DriveCalibrationNode::on_scan, this, _1));
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      mode_topic_, 10, std::bind(&DriveCalibrationNode::on_mode, this, _1));
    deadman_sub_ = create_subscription<std_msgs::msg::Bool>(
      deadman_topic, sensor_qos, std::bind(&DriveCalibrationNode::on_deadman, this, _1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / loop_rate), std::bind(&DriveCalibrationNode::tick, this));

    // 주행 중 Ctrl-C로 끝내도 마지막 명령이 정지가 되게 한다.
    get_node_base_interface()->get_context()->add_pre_shutdown_callback(
      [this]() {
        if (phase_ == Phase::Wait) {return;}
        stopping_ = true;   // 그사이 tick이 주행 명령을 내도 속도 0으로 나간다
        // 보내자마자 끝나면 전달되기 전에 사라지므로 잠깐 되풀이한다.
        for (int i = 0; i < 10; ++i) {
          publish(0.0, 0.0);
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      });

    RCLCPP_INFO(get_logger(),
      "캘리브레이션 [%s] 시작. 기준값: offset %.4f / 좌 게인 %.4f / 우 게인 %.4f / erpm %.0f ",
      mode_.c_str(), map_.offset, map_.gain_left, map_.gain_right, erpm_gain_);
    announce_next();
  }

private:
  enum class Phase {Wait, Still, Accel, Measure, Stop};
  using Clock = std::chrono::steady_clock;

  struct PosePoint {double x, y, distance, heading;};

  static void require(bool ok, const std::string & message)
  {
    if (!ok) {throw std::invalid_argument(message);}
  }

  static double age(const std::optional<Clock::time_point> & t)
  {
    return t ? std::chrono::duration<double>(Clock::now() - *t).count() :
           std::numeric_limits<double>::infinity();
  }

  // ── 수신 ──────────────────────────────────────────────────────────────────
  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    if (!std::isfinite(msg->twist.twist.linear.x)) {return;}
    velocity_ = odom_speed_sign_ * msg->twist.twist.linear.x;
    odom_time_ = Clock::now();
  }

  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    if (!std::isfinite(msg->angular_velocity.z)) {return;}
    yaw_rate_ = msg->angular_velocity.z * imu_scale_;
    imu_time_ = Clock::now();
    if (phase_ == Phase::Still) {bias_samples_.push_back(yaw_rate_);}
  }

  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
  {
    front_range_ = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      const double range = msg->ranges[i];
      if (std::abs(angle) <= stop_half_angle_ && std::isfinite(range) && range >= msg->range_min) {
        front_range_ = std::min(front_range_, range);
      }
    }
    scan_time_ = Clock::now();
  }

  void on_mode(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    engaged_ = msg->data == engaged_value_;
    mode_time_ = Clock::now();
  }

  // joy_teleop은 RB를 누른 동안만 false(잠금 해제)를 보내고, 떼면 아무것도 보내지 않는다.
  void on_deadman(const std_msgs::msg::Bool::ConstSharedPtr msg)
  {
    if (msg->data) {
      unlock_time_.reset();
    } else {
      unlock_time_ = Clock::now();
    }
  }

  void on_pose(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    if (phase_ != Phase::Measure) {return;}
    // 직전 tick 이후 이동분까지 더해, 포즈와 휠 거리가 같은 순간을 가리키게 한다.
    const double dt = age(tick_time_);
    const PosePoint p{msg->pose.pose.position.x, msg->pose.pose.position.y,
      distance_ + velocity_ * dt, heading_ + (yaw_rate_ - bias_) * dt};
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return;}
    if (!pose_first_) {pose_first_ = p;}
    pose_last_ = p;
  }

  // ── 상태기 ────────────────────────────────────────────────────────────────
  // /drive_mode가 있으면(bringup_with_modes) 그 모드를, 없으면(순정 bringup) RB 잠금을 따른다.
  // released: 해제 상태임을 실제로 확인했는지. 확인 전에는 출발을 준비하지 않는다.
  void read_engagement(bool & engaged, bool & released)
  {
    if (deadman_sub_->get_publisher_count() == 0) {
      deadman_seen_.reset();
    } else if (!deadman_seen_) {
      deadman_seen_ = Clock::now();
    }
    if (count_publishers(mode_topic_) > 0) {
      const bool fresh = age(mode_time_) <= mode_timeout_;
      engaged = fresh && engaged_;
      released = fresh && !engaged_;
    } else {
      engaged = age(unlock_time_) <= deadman_timeout_;
      // 떼고 있을 때는 메시지가 없으므로, 연결된 뒤 충분히 조용했는지로 판단한다.
      released = deadman_seen_ && age(deadman_seen_) >= deadman_release_time_ &&
        age(unlock_time_) >= deadman_release_time_;
    }
  }

  void tick()
  {
    const double dt = tick_time_ ? age(tick_time_) : 0.0;
    tick_time_ = Clock::now();
    if (g_hangup) {
      rclcpp::shutdown();
      return;
    }

    bool engaged = false;
    bool released = false;
    read_engagement(engaged, released);
    armed_ = armed_ || released;
    // 측정을 마치고 멈추는 중이면 해제돼도 결과를 낼 때까지 계속한다.
    if (!engaged && !(phase_ == Phase::Stop && completed_)) {
      if (phase_ != Phase::Wait) {
        publish(0.0, 0.0);
        if (phase_ != Phase::Stop) {
          RCLCPP_WARN(get_logger(), "자율 해제로 이번 측정을 버립니다.");
        }
        announce_next();
      }
      phase_ = Phase::Wait;
      armed_ = released;
      return;
    }

    if (phase_ == Phase::Wait) {
      publish(0.0, 0.0);
      if (armed_ && index_ < commands_.size()) {
        armed_ = false;
        enter(Phase::Still);
      } else if (phase_ == Phase::Wait && index_ < commands_.size()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "출발하려면 RB를 1초쯤 완전히 뗐다가 다시 누르세요(bringup_with_modes는 X -> A).");
      }
      return;
    }

    const double steering = index_ < commands_.size() ? commands_[index_] : 0.0;
    if (phase_ == Phase::Stop) {
      publish(0.0, stop_steering_);
      if (tape_ && completed_ && age(odom_time_) > sensor_timeout_) {
        RCLCPP_ERROR(get_logger(), "정지 중 휠 odom이 끊겨 이번 측정은 버립니다.");
        rclcpp::shutdown();
        return;
      }
      total_distance_ += velocity_ * dt;
      // 저속에서는 제동 없이 굴러가므로, 느려진 뒤에도 잠시 더 거리를 센다.
      if (std::abs(velocity_) >= still_speed_) {
        phase_start_ = Clock::now();
      } else if (age(phase_start_) >= stop_hold_) {
        if (completed_) {
          RCLCPP_INFO(get_logger(), "출발부터 정지까지 휠 거리: %.3f m", total_distance_);
        }
        phase_ = Phase::Wait;
        if (tape_ && completed_) {
          rclcpp::shutdown();
          return;
        }
        announce_next();
      }
      return;
    }

    const std::string fault = safety_fault();
    if (!fault.empty()) {
      abort(fault);
      return;
    }

    // 전진 속도를 읽지 못하면 거리를 모르는 채 달리게 되므로 바로 멈춘다.
    if (phase_ != Phase::Still) {
      if (velocity_ < -launch_exit_speed_) {
        abort("휠 속도가 음수입니다. 바퀴가 앞으로 돌았으면 odom_speed_sign을, "
          "뒤로 돌았으면 모터 방향을 확인하세요");
        return;
      }
      if (velocity_ > launch_exit_speed_) {
        moving_time_ = Clock::now();
      } else if (age(moving_time_) > launch_timeout_) {
        abort("속도 명령을 냈는데 휠 속도가 오르지 않습니다");
        return;
      }
    }

    total_distance_ += velocity_ * dt;
    // 줄자 직진: 지금 멈추기 시작하면 목표 총거리에 닿는 순간 끝낸다.
    if (mode_ == "tape_straight" && phase_ != Phase::Still && total_distance_ +
      velocity_ * velocity_ / (2.0 * brake_deceleration_) >= target_distance_)
    {
      finish_run(steering);
      return;
    }
    switch (phase_) {
      case Phase::Still:
        total_distance_ = 0.0;
        publish(0.0, steering);
        update_still();
        break;
      case Phase::Accel:
        launched_ = launched_ || velocity_ > launch_exit_speed_;
        publish(launched_ ? speed_ : std::min(speed_, launch_speed_), steering);
        if (velocity_ < 0.8 * speed_) {
          settle_start_ = Clock::now();
        } else if (age(settle_start_) >= settle_time_) {
          distance_ = heading_ = duration_ = 0.0;
          pose_first_.reset();
          pose_last_.reset();
          enter(Phase::Measure);
          break;
        }
        if (age(phase_start_) > accel_timeout_) {abort("목표 속도에 도달하지 못했습니다");}
        break;
      case Phase::Measure:
        publish(speed_, steering);
        distance_ += velocity_ * dt;
        heading_ += (yaw_rate_ - bias_) * dt;
        duration_ += dt;
        if (straight_ ? !tape_ && distance_ >= straight_distance_ :
          std::abs(heading_) >= 2.0 * kPi * circle_turns_)
        {
          finish_run(steering);
        } else if (age(phase_start_) > measure_timeout_) {
          abort("측정 시간이 초과됐습니다");
        }
        break;
      default:
        break;
    }
  }

  std::string safety_fault() const
  {
    if (count_publishers(drive_topic_) > 1) {
      return drive_topic_ + "에 다른 발행자가 있습니다. control 스택을 끄고 다시 하세요";
    }
    if (age(odom_time_) > sensor_timeout_) {return "휠 odom이 끊겼습니다";}
    if (age(imu_time_) > sensor_timeout_) {return "IMU가 끊겼습니다";}
    if (age(scan_time_) > sensor_timeout_) {return "라이다 scan이 끊겼습니다";}
    if (front_range_ < stop_distance_) {return "전방 장애물이 가깝습니다";}
    return "";
  }

  void enter(Phase phase)
  {
    phase_ = phase;
    phase_start_ = Clock::now();
    if (phase == Phase::Still) {
      bias_samples_.clear();
      completed_ = false;
    } else if (phase == Phase::Accel) {
      launched_ = false;
      settle_start_ = moving_time_ = Clock::now();
    } else if (phase == Phase::Stop) {
      stop_steering_ = index_ < commands_.size() ? commands_[index_] : 0.0;
    }
  }

  // 자이로 영점은 매 주행 직전 정지 상태에서 다시 잡는다.
  void update_still()
  {
    if (std::abs(velocity_) > still_speed_) {
      enter(Phase::Still);
      return;
    }
    if (age(phase_start_) < still_time_ || bias_samples_.empty()) {return;}
    if (spread(bias_samples_) > 2.0 * still_tolerance_) {
      RCLCPP_WARN(get_logger(), "차가 흔들려 자이로 영점을 다시 잡습니다.");
      enter(Phase::Still);
      return;
    }
    bias_ = mean(bias_samples_);
    enter(Phase::Accel);
  }

  void abort(const std::string & reason)
  {
    RCLCPP_ERROR(get_logger(), "정지: %s. 이번 측정은 버립니다.", reason.c_str());
    publish(0.0, commands_[index_]);
    enter(Phase::Stop);
  }

  void publish(double speed, double steering)
  {
    ackermann_msgs::msg::AckermannDriveStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.drive.speed = stopping_ ? 0.0F : static_cast<float>(speed);
    msg.drive.steering_angle = static_cast<float>(steering);
    drive_pub_->publish(msg);
  }

  void announce_next()
  {
    if (index_ >= commands_.size()) {
      RCLCPP_INFO(get_logger(), "모든 측정이 끝났습니다. 자율을 해제하고 Ctrl-C로 종료하세요.");
      return;
    }
    if (straight_) {
      RCLCPP_INFO(get_logger(),
        "[%zu/%zu] 직진 측정. %s 세우고 RB를 누르고 있으면 출발합니다. 떼면 멈춥니다.",
        index_ + 1, commands_.size(), index_ % 2 == 0 ? "정방향으로" : "반대 방향으로 돌려");
    } else {
      const double angle = commands_[index_];
      RCLCPP_INFO(get_logger(),
        "[%zu/%zu] %s %.2f rad 원 주행(지름 약 %.1f m). RB를 누르고 있으면 출발합니다. 떼면 멈춥니다.",
        index_ + 1, commands_.size(), angle > 0.0 ? "좌" : "우", std::abs(angle),
        2.0 * wheelbase_ / std::tan(std::abs(angle)));
    }
  }

  // ── 결과 ──────────────────────────────────────────────────────────────────
  void finish_run(double command)
  {
    completed_ = true;
    if (tape_) {   // 계산은 줄자 값을 받은 calibrate.py가 한다
      enter(Phase::Stop);
      ++index_;
      return;
    }
    const double actual = dc::actual_steering(
      heading_, distance_, distance_ / duration_, wheelbase_, understeer_left_, understeer_right_);
    const bool plausible = straight_ ? std::abs(actual) <= max_straight_error_ :
      std::abs(actual / command - 1.0) <= max_ratio_error_;
    if (!plausible) {
      completed_ = false;
      std::ostringstream why;
      why << std::fixed << std::setprecision(3) << "명령 " << command << " rad에 실제 " << actual <<
        " rad로 계산됐습니다. imu_angular_scale 단위·부호와 서보암을 확인하세요";
      abort(why.str());
      return;
    }

    enter(Phase::Stop);
    samples_.push_back({command, actual});
    ++index_;
    RCLCPP_INFO(get_logger(), "측정 완료: 명령 %+.3f rad, 실제 %+.4f rad (%+.2f도), 휠 거리 %.3f m",
      command, actual, actual * kDeg, distance_);

    if (straight_) {
      // 측정 구간의 대부분에서 포즈가 들어온 주행만 거리 기준으로 쓴다.
      if (pose_first_ && pose_last_->distance - pose_first_->distance > 0.8 * distance_) {
        const double wheel = pose_last_->distance - pose_first_->distance;
        const double chord =
          std::hypot(pose_last_->x - pose_first_->x, pose_last_->y - pose_first_->y);
        const double arc =
          dc::chord_to_arc(chord, pose_last_->heading - pose_first_->heading);
        if (arc > 0.0) {
          distance_ratios_.push_back(wheel / arc);
          RCLCPP_INFO(get_logger(), "거리 비교: 휠 %.3f m / 위치추정 %.3f m = %.4f",
            wheel, arc, wheel / arc);
        }
      } else {
        RCLCPP_WARN(get_logger(), "위치추정 포즈가 부족해 이번 거리 비교는 생략합니다.");
      }
    }
    if (index_ == commands_.size()) {report();}
  }

  void report()
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "# drive_calibration [" << mode_ << "]\n";
    for (const auto & s : samples_) {
      out << "#   명령 " << std::showpos << s.command << " rad -> 실제 " << s.actual <<
        " rad\n" << std::noshowpos;
    }
    out << (straight_ ? straight_report() : steering_report());

    RCLCPP_INFO(get_logger(), "\n%s", out.str().c_str());

    const std::time_t t = std::time(nullptr);
    std::ostringstream path;
    path << result_dir_ << "/" << mode_ << "_" <<
      std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S") << ".yaml";
    std::error_code error;
    std::filesystem::create_directories(result_dir_, error);
    std::ofstream file(path.str());
    file << out.str();
    file.close();
    if (file) {
      RCLCPP_INFO(get_logger(), "결과 저장: %s", path.str().c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "결과 저장 실패: %s", path.str().c_str());
    }
  }

  std::string limits_report(const dc::SteeringMap & map) const
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    out << "# 이 값을 적용했을 때 낼 수 있는 최대 조향각: 좌 " << map.max_left() << " / 우 " <<
      map.max_right() << " rad\n"
      "#   control_real.launch.py의 max_steering_left/right와 local_planning.yaml의\n"
      "#   control_max_steering_left/right_rad가 이 값을 넘지 않게 함께 고칠 것\n";
    return out.str();
  }

  std::string straight_report() const
  {
    std::vector<double> errors;
    for (const auto & s : samples_) {errors.push_back(s.actual);}
    const double error = mean(errors);
    dc::SteeringMap corrected = map_;
    corrected.offset = dc::corrected_offset(map_, error);

    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "# 직진 쏠림: " << (error >= 0.0 ? "좌 " : "우 ") << std::abs(error) << " rad (" <<
      std::abs(error) * kDeg << "도), 주행 간 편차 " << spread(errors) << " rad\n";
    if (spread(errors) > std::abs(error)) {
      out << "# 주의: 편차가 쏠림보다 크다. 이미 맞거나 바닥 기울기·유격 영향이므로 적용을 보류할 것\n";
    }
    out << "steering_angle_to_servo_offset: " << corrected.offset << "  # 기존 " << map_.offset <<
      "\n" << limits_report(corrected);
    if (corrected.offset <= map_.servo_min || corrected.offset >= map_.servo_max) {
      out << "# 주의: 추천 offset이 servo 범위 밖이다. 적용하지 말고 서보암을 다시 끼울 것\n";
    }
    if (distance_ratios_.empty()) {
      out << "# 거리 스케일: 위치추정 포즈가 없어 계산하지 않음\n";
    } else {
      const double ratio = mean(distance_ratios_);
      out << "# 휠/위치추정 거리 비율 " << ratio << ", 주행 간 편차 " << spread(distance_ratios_) <<
        " (" << distance_ratios_.size() << "회)\n";
      out << "speed_to_erpm_gain: " << std::setprecision(1) << erpm_gain_ * ratio << "  # 기존 " <<
        erpm_gain_ << "\n";
    }
    return out.str();
  }

  std::string steering_report() const
  {
    std::vector<dc::SteeringSample> left, right;
    for (const auto & s : samples_) {(s.command > 0.0 ? left : right).push_back(s);}
    dc::SteeringMap corrected = map_;
    corrected.gain_left = dc::corrected_gain(map_.gain_left, left);
    corrected.gain_right = dc::corrected_gain(map_.gain_right, right);

    // 새 게인을 적용해도 직선 하나로 설명되지 않는 양. 크면 offset이 틀렸거나 링키지가 비선형이다.
    double residual = 0.0;
    for (const auto & s : samples_) {
      const double predicted = s.command * map_.gain(s.command) / corrected.gain(s.command);
      residual = std::max(residual, std::abs(predicted - s.actual));
    }

    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    out << "# 실제/명령 비율: 좌 " << map_.gain_left / corrected.gain_left << " / 우 " <<
      map_.gain_right / corrected.gain_right << ", 보정 후 최대 잔차 " << residual << " rad\n";
    out << "steering_angle_to_servo_gain_left: " << corrected.gain_left << "  # 기존 " <<
      map_.gain_left << "\n";
    out << "steering_angle_to_servo_gain_right: " << corrected.gain_right << "  # 기존 " <<
      map_.gain_right << "\n";
    out << "# vesc.yaml에 공용 steering_angle_to_servo_gain 하나만 있으면 평균: " <<
      0.5 * (corrected.gain_left + corrected.gain_right) << "\n" << limits_report(corrected);
    out << "# 주의: 제어기의 steering_reach_ratio도 같은 도달각 손실을 보상한다. 게인을 고쳤으면\n"
      "#   steering_reach_ratio를 그대로 두지 말고 저속에서 다시 확인할 것(이중 보상)\n";
    return out.str();
  }

  // 파라미터
  std::string mode_, mode_topic_, drive_topic_, engaged_value_, result_dir_;
  dc::SteeringMap map_;
  double erpm_gain_, wheelbase_, understeer_left_, understeer_right_, imu_scale_;
  double speed_, launch_speed_, launch_exit_speed_, straight_distance_, circle_turns_, settle_time_;
  double still_time_, still_speed_, still_tolerance_, stop_distance_, stop_half_angle_;
  double odom_speed_sign_, launch_timeout_;
  double deadman_timeout_, deadman_release_time_;
  double sensor_timeout_, mode_timeout_, accel_timeout_, measure_timeout_;
  double max_straight_error_, max_ratio_error_;
  double target_distance_, brake_deceleration_, stop_hold_;
  bool straight_, tape_;

  // 센서 최신값
  double velocity_{0.0}, yaw_rate_{0.0}, front_range_{0.0};
  bool engaged_{false};
  std::optional<Clock::time_point> odom_time_, imu_time_, scan_time_, mode_time_, tick_time_;
  std::optional<Clock::time_point> unlock_time_, deadman_seen_, moving_time_;

  // 진행 상태
  std::atomic<bool> stopping_{false};
  Phase phase_{Phase::Wait};
  bool armed_{false}, launched_{false}, completed_{false};
  std::optional<Clock::time_point> phase_start_, settle_start_;
  std::vector<double> commands_;
  size_t index_{0};
  double stop_steering_{0.0}, bias_{0.0}, distance_{0.0}, heading_{0.0}, duration_{0.0};
  double total_distance_{0.0};
  std::vector<double> bias_samples_, distance_ratios_;
  std::vector<dc::SteeringSample> samples_;
  std::optional<PosePoint> pose_first_, pose_last_;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr deadman_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGHUP, [](int) {g_hangup = 1;});
  std::signal(SIGPIPE, SIG_IGN);   // 화면을 읽던 calibrate.py가 죽어도 정지 명령까지는 낸다
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<DriveCalibrationNode>());
  } catch (const std::exception & e) {
    std::cerr << "drive_calibration_node 종료: " << e.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
