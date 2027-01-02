// Copyright 2027 PNU RoboRacer Team
// SPDX-License-Identifier: MIT

#ifndef PARTICLE_FILTER_CPP__GYRO_ODOMETRY_HPP_
#define PARTICLE_FILTER_CPP__GYRO_ODOMETRY_HPP_

#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

#include "particle_filter_cpp/mcl_core.hpp"

namespace particle_filter_cpp
{

// Rebuilds the odometry pose from wheel distance and gyro heading.
// The VESC odometry derives its yaw from the steering command, which leads the real turn,
// so only its travelled distance is kept. An interval the gyro does not cover keeps the
// wheel yaw. The output pose starts at the origin; only its increments are meaningful.
class GyroOdometry
{
public:
  explicit GyroOdometry(const double max_gyro_gap_sec)
  : max_gyro_gap_ns_(static_cast<int64_t>(max_gyro_gap_sec * 1.0e9)) {}

  void add_gyro(const int64_t stamp_ns, const double yaw_rate)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_gyro_) {
      const int64_t gap_ns = stamp_ns - gyro_stamp_ns_;
      if (gap_ns < 0 || gap_ns > max_gyro_gap_ns_) {
        ++gyro_segment_;  // heading change across the gap is unknown
      } else {
        gyro_yaw_ += 0.5 * (gyro_rate_ + yaw_rate) * (static_cast<double>(gap_ns) / 1.0e9);
      }
    }
    has_gyro_ = true;
    gyro_stamp_ns_ = stamp_ns;
    gyro_rate_ = yaw_rate;
  }

  // Returns the wheel sample with its pose replaced. A stamp that does not advance adds no
  // motion; one that is a second or more old restarts from that sample, as OdomBuffer does.
  OdomSample update(const OdomSample & wheel)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    OdomSample output = wheel;
    const std::optional<GyroYaw> gyro = gyro_yaw_at(wheel.stamp_ns);
    if (gyro) {
      output.angular_speed = gyro_rate_;
    }
    if (previous_wheel_ && wheel.stamp_ns <= previous_wheel_->stamp_ns) {
      if (previous_wheel_->stamp_ns - wheel.stamp_ns >= kRestartThresholdNs) {
        previous_wheel_ = wheel;
        previous_gyro_ = gyro;
      }
      output.pose = pose_;
      return output;
    }
    if (previous_wheel_) {
      Pose2d step = compose(inverse(previous_wheel_->pose), wheel.pose);
      if (gyro && previous_gyro_ && gyro->segment == previous_gyro_->segment) {
        const double distance = std::copysign(std::hypot(step.x, step.y), step.x);
        const double yaw = gyro->yaw - previous_gyro_->yaw;
        step = {distance * std::cos(0.5 * yaw), distance * std::sin(0.5 * yaw), yaw};
      }
      pose_ = compose(pose_, step);
    }
    previous_wheel_ = wheel;
    previous_gyro_ = gyro;
    output.pose = pose_;
    return output;
  }

private:
  struct GyroYaw
  {
    double yaw;
    int segment;
  };

  // Integrated gyro yaw at a stamp near the newest gyro sample; wheel and gyro messages
  // arrive a few milliseconds apart, so the last rate is extended to the asked stamp.
  std::optional<GyroYaw> gyro_yaw_at(const int64_t stamp_ns) const
  {
    const int64_t offset_ns = stamp_ns - gyro_stamp_ns_;
    if (!has_gyro_ || std::abs(offset_ns) > max_gyro_gap_ns_) {
      return std::nullopt;
    }
    return GyroYaw{
      gyro_yaw_ + gyro_rate_ * (static_cast<double>(offset_ns) / 1.0e9), gyro_segment_};
  }

  static constexpr int64_t kRestartThresholdNs = 1000000000LL;
  int64_t max_gyro_gap_ns_;
  std::mutex mutex_;
  bool has_gyro_{false};
  int64_t gyro_stamp_ns_{0};
  double gyro_rate_{0.0};
  double gyro_yaw_{0.0};
  int gyro_segment_{0};
  std::optional<OdomSample> previous_wheel_;
  std::optional<GyroYaw> previous_gyro_;
  Pose2d pose_{};
};

}  // namespace particle_filter_cpp

#endif  // PARTICLE_FILTER_CPP__GYRO_ODOMETRY_HPP_
