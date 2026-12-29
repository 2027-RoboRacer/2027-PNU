#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"

using ackermann_msgs::msg::AckermannDriveStamped;
using sensor_msgs::msg::Joy;
using SteadyClock = std::chrono::steady_clock;

// 조이스틱 버튼으로 estop / manual / autonomous 를 고르고, 고른 명령만 통과시킨다.
//   - 기동 직후와 /joy 끊김은 estop. estop 은 수동 버튼으로만 풀린다(estop → 자율 직행 금지).
//   - estop 중에는 속도 명령을 끊고 제동 전류만 낸다. VESC 는 마지막 명령이 이기므로
//     둘을 같이 내면 제동이 풀린다.
class DriveModeManager : public rclcpp::Node
{
public:
  DriveModeManager()
  : Node("drive_mode_manager")
  {
    button_autonomous_ = declare_parameter<int>("button_autonomous", 0);
    button_estop_ = declare_parameter<int>("button_estop", 1);
    button_manual_ = declare_parameter<int>("button_manual", 2);
    joy_timeout_ = positive("joy_timeout_sec", 0.5);
    command_timeout_ = positive("command_timeout_sec", 0.2);
    brake_current_ = positive("estop_brake_current", 8.0);
    const double rate = positive("publish_rate_hz", 50.0);
    if (button_autonomous_ < 0 || button_estop_ < 0 || button_manual_ < 0 ||
      button_autonomous_ == button_estop_ || button_autonomous_ == button_manual_ ||
      button_estop_ == button_manual_)
    {
      throw std::invalid_argument("버튼 번호는 0 이상이고 서로 달라야 합니다");
    }

    output_pub_ = create_publisher<AckermannDriveStamped>(
      declare_parameter<std::string>("output_topic", "/drive_gated"), 10);
    brake_pub_ = create_publisher<std_msgs::msg::Float64>(
      declare_parameter<std::string>("brake_topic", "/commands/motor/brake"), 10);
    mode_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("drive_mode_topic", "/drive_mode"), 10);

    joy_sub_ = create_subscription<Joy>(
      declare_parameter<std::string>("joy_topic", "/joy"), 10,
      std::bind(&DriveModeManager::onJoy, this, std::placeholders::_1));
    teleop_sub_ = create_subscription<AckermannDriveStamped>(
      declare_parameter<std::string>("teleop_topic", "/teleop"), 10,
      [this](const AckermannDriveStamped::ConstSharedPtr msg) {store(manual_, *msg);});
    autonomous_sub_ = create_subscription<AckermannDriveStamped>(
      declare_parameter<std::string>("autonomous_topic", "/drive"), 10,
      [this](const AckermannDriveStamped::ConstSharedPtr msg) {store(autonomous_, *msg);});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&DriveModeManager::onTimer, this));
    RCLCPP_INFO(
      get_logger(), "estop 상태로 시작. 버튼: 자율=%d, estop=%d, 수동=%d",
      button_autonomous_, button_estop_, button_manual_);
  }

private:
  enum class Mode {ESTOP, MANUAL, AUTONOMOUS};

  struct Command
  {
    AckermannDriveStamped msg;
    SteadyClock::time_point stamp{};
  };

  double positive(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(name + " 은 양수여야 합니다");
    }
    return value;
  }

  static bool fresh(SteadyClock::time_point stamp, double timeout)
  {
    return stamp != SteadyClock::time_point{} &&
           std::chrono::duration<double>(SteadyClock::now() - stamp).count() < timeout;
  }

  static void store(Command & command, const AckermannDriveStamped & msg)
  {
    command.msg = msg;
    command.stamp = SteadyClock::now();
  }

  static const char * name(Mode mode)
  {
    switch (mode) {
      case Mode::MANUAL: return "manual";
      case Mode::AUTONOMOUS: return "autonomous";
      default: return "estop";
    }
  }

  void setMode(Mode mode, const char * reason)
  {
    if (mode == mode_) {return;}
    RCLCPP_WARN(get_logger(), "%s -> %s (%s)", name(mode_), name(mode), reason);
    mode_ = mode;
  }

  void onJoy(const Joy::ConstSharedPtr msg)
  {
    joy_stamp_ = SteadyClock::now();
    const auto pressed = [&msg](int index) {
        return static_cast<std::size_t>(index) < msg->buttons.size() && msg->buttons[index] == 1;
      };
    const bool autonomous_pressed = pressed(button_autonomous_);
    if (pressed(button_estop_)) {
      setMode(Mode::ESTOP, "버튼");
    } else if (pressed(button_manual_)) {
      setMode(Mode::MANUAL, "버튼");
    } else if (autonomous_pressed && !autonomous_was_pressed_) {
      if (mode_ == Mode::MANUAL) {
        setMode(Mode::AUTONOMOUS, "버튼");
      } else if (mode_ == Mode::ESTOP) {
        RCLCPP_WARN(get_logger(), "estop 에서는 자율로 바로 못 간다. 수동 버튼을 먼저 누를 것");
      }
    }
    autonomous_was_pressed_ = autonomous_pressed;
  }

  void onTimer()
  {
    if (mode_ != Mode::ESTOP && !fresh(joy_stamp_, joy_timeout_)) {
      setMode(Mode::ESTOP, "/joy 끊김");
    }

    std_msgs::msg::String mode_msg;
    mode_msg.data = name(mode_);
    mode_pub_->publish(mode_msg);

    if (mode_ == Mode::ESTOP) {
      std_msgs::msg::Float64 brake;
      brake.data = brake_current_;
      brake_pub_->publish(brake);
      return;
    }

    const Command & source = mode_ == Mode::AUTONOMOUS ? autonomous_ : manual_;
    AckermannDriveStamped output;  // 기본값 = 속도 0, 조향 0
    if (fresh(source.stamp, command_timeout_) && std::isfinite(source.msg.drive.speed) &&
      std::isfinite(source.msg.drive.steering_angle))
    {
      output = source.msg;
    }
    output.header.stamp = now();
    output_pub_->publish(output);
  }

  int button_autonomous_, button_estop_, button_manual_;
  double joy_timeout_, command_timeout_, brake_current_;
  Mode mode_{Mode::ESTOP};
  bool autonomous_was_pressed_{false};
  SteadyClock::time_point joy_stamp_{};
  Command manual_, autonomous_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr output_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr brake_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Subscription<Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr teleop_sub_, autonomous_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveModeManager>());
  rclcpp::shutdown();
  return 0;
}
