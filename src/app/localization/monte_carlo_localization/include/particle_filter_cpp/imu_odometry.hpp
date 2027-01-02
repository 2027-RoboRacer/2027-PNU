// Copyright 2027 PNU RoboRacer Team
// SPDX-License-Identifier: MIT

#ifndef PARTICLE_FILTER_CPP__IMU_ODOMETRY_HPP_
#define PARTICLE_FILTER_CPP__IMU_ODOMETRY_HPP_

#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

#include "particle_filter_cpp/mcl_core.hpp"

namespace particle_filter_cpp
{

// Rebuilds the odometry pose from the IMU: heading from the gyro, distance from the
// integrated forward acceleration. The wheel odometry only times the samples, fills in
// intervals the IMU does not cover, and gives the speed to restart from after such a gap.
//
// An accelerometer alone cannot hold a speed: bias and body pitch make the integral
// drift. The owner must therefore feed back what the LiDAR sees, with correct_speed()
// after each accepted correction and hold_still() while the car is known to stand.
// The output pose starts at the origin; only its increments are meaningful.
class ImuOdometry
{
public:
  ImuOdometry(const double max_imu_gap_sec, const double still_bias_gain)
  : max_imu_gap_ns_(static_cast<int64_t>(max_imu_gap_sec * 1.0e9)),
    still_bias_gain_(still_bias_gain) {}

  void add_imu(const int64_t stamp_ns, const double yaw_rate, const double forward_acceleration)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_imu_) {
      const int64_t gap_ns = stamp_ns - imu_stamp_ns_;
      if (gap_ns < 0 || gap_ns > max_imu_gap_ns_) {
        ++segment_;  // motion across the gap is unknown
      } else {
        const double dt = static_cast<double>(gap_ns) / 1.0e9;
        yaw_ += 0.5 * (yaw_rate_ + yaw_rate) * dt;
        const double next_speed =
          speed_ + (0.5 * (acceleration_ + forward_acceleration) - bias_) * dt;
        distance_ += 0.5 * (speed_ + next_speed) * dt;
        speed_ = next_speed;
      }
    }
    has_imu_ = true;
    imu_stamp_ns_ = stamp_ns;
    yaw_rate_ = yaw_rate;
    acceleration_ = forward_acceleration;
  }

  // The car stands: zero the speed and learn the accelerometer bias.
  void hold_still()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_ = 0.0;
    bias_ += still_bias_gain_ * (acceleration_ - bias_);
  }

  // The LiDAR correction found the car moving speed_error faster (+) or slower (-) than
  // this odometry assumed. gain is the share of it taken over at once; bias_gain turns a
  // lasting error into an accelerometer bias.
  void correct_speed(const double speed_error, const double gain, const double bias_gain)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_ += gain * speed_error;
    bias_ -= bias_gain * speed_error;
  }

  double speed() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return speed_;
  }

  // Returns the wheel sample with its pose replaced. A stamp that does not advance adds no
  // motion; one that is a second or more old restarts from that sample, as OdomBuffer does.
  OdomSample update(const OdomSample & wheel)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    OdomSample output = wheel;
    const std::optional<ImuState> imu = imu_state_at(wheel.stamp_ns);
    if (imu) {
      output.angular_speed = yaw_rate_;
    }
    if (previous_wheel_ && wheel.stamp_ns <= previous_wheel_->stamp_ns) {
      if (previous_wheel_->stamp_ns - wheel.stamp_ns >= kRestartThresholdNs) {
        previous_wheel_ = wheel;
        previous_imu_ = imu;
      }
      output.pose = pose_;
      return output;
    }
    if (previous_wheel_) {
      Pose2d step = compose(inverse(previous_wheel_->pose), wheel.pose);
      if (imu && previous_imu_ && imu->segment == previous_imu_->segment) {
        const double distance = imu->distance - previous_imu_->distance;
        const double yaw = imu->yaw - previous_imu_->yaw;
        step = {distance * std::cos(0.5 * yaw), distance * std::sin(0.5 * yaw), yaw};
      } else {
        speed_ = wheel.linear_speed;  // the integrated speed did not cover this interval
      }
      pose_ = compose(pose_, step);
    } else {
      speed_ = wheel.linear_speed;  // first sample: the car may already be moving
    }
    previous_wheel_ = wheel;
    previous_imu_ = imu;
    output.pose = pose_;
    return output;
  }

private:
  struct ImuState
  {
    double yaw;
    double distance;
    int segment;
  };

  // Integrated state at a stamp near the newest IMU sample; wheel and IMU messages arrive
  // a few milliseconds apart, so the last rates are extended to the asked stamp.
  std::optional<ImuState> imu_state_at(const int64_t stamp_ns) const
  {
    const int64_t offset_ns = stamp_ns - imu_stamp_ns_;
    if (!has_imu_ || std::abs(offset_ns) > max_imu_gap_ns_) {
      return std::nullopt;
    }
    const double offset = static_cast<double>(offset_ns) / 1.0e9;
    return ImuState{yaw_ + yaw_rate_ * offset, distance_ + speed_ * offset, segment_};
  }

  static constexpr int64_t kRestartThresholdNs = 1000000000LL;
  int64_t max_imu_gap_ns_;
  double still_bias_gain_;
  mutable std::mutex mutex_;
  bool has_imu_{false};
  int64_t imu_stamp_ns_{0};
  double yaw_rate_{0.0};
  double acceleration_{0.0};
  double bias_{0.0};
  double yaw_{0.0};
  double speed_{0.0};
  double distance_{0.0};
  int segment_{0};
  std::optional<OdomSample> previous_wheel_;
  std::optional<ImuState> previous_imu_;
  Pose2d pose_{};
};

}  // namespace particle_filter_cpp

#endif  // PARTICLE_FILTER_CPP__IMU_ODOMETRY_HPP_
