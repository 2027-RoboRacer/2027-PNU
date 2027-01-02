// Copyright 2027 PNU RoboRacer Team
// SPDX-License-Identifier: MIT

#include <cmath>

#include "gtest/gtest.h"
#include "particle_filter_cpp/gyro_odometry.hpp"

namespace pf = particle_filter_cpp;

namespace
{
constexpr int64_t kMs = 1000000LL;

// Wheel odometry that drives straight along x at 1 m/s, one sample every 20 ms.
pf::OdomSample straight_wheel(const int step)
{
  return {step * 20 * kMs, {0.02 * step, 0.0, 0.0}, 1.0, 0.0};
}
}  // namespace

TEST(GyroOdometry, WithoutGyroFollowsWheelOdometry)
{
  pf::GyroOdometry odometry(0.06);
  const pf::Pose2d start{3.0, -1.0, 0.5};
  odometry.update({0, start, 1.0, 0.3});
  const pf::Pose2d motion{0.4, 0.1, 0.2};
  const auto output = odometry.update({20 * kMs, pf::compose(start, motion), 1.0, 0.3});
  EXPECT_NEAR(output.pose.x, motion.x, 1.0e-12);
  EXPECT_NEAR(output.pose.y, motion.y, 1.0e-12);
  EXPECT_NEAR(output.pose.yaw, motion.yaw, 1.0e-12);
  EXPECT_DOUBLE_EQ(output.angular_speed, 0.3);
}

TEST(GyroOdometry, TakesHeadingFromGyroAndDistanceFromWheels)
{
  // The wheels report a straight line while the gyro measures a steady 1 rad/s turn.
  pf::GyroOdometry odometry(0.06);
  pf::OdomSample output;
  for (int step = 0; step <= 50; ++step) {
    odometry.add_gyro(step * 20 * kMs - 3 * kMs, 1.0);
    output = odometry.update(straight_wheel(step));
  }
  // One second on a circle of radius 1 m.
  EXPECT_NEAR(output.pose.yaw, 1.0, 1.0e-9);
  EXPECT_NEAR(output.pose.x, std::sin(1.0), 1.0e-4);
  EXPECT_NEAR(output.pose.y, 1.0 - std::cos(1.0), 1.0e-4);
  EXPECT_DOUBLE_EQ(output.angular_speed, 1.0);
}

TEST(GyroOdometry, GyroDropoutFallsBackToWheelYaw)
{
  pf::GyroOdometry odometry(0.06);
  pf::OdomSample output;
  for (int step = 0; step <= 50; ++step) {
    if (step <= 10 || step >= 40) {
      odometry.add_gyro(step * 20 * kMs, 1.0);
    }
    output = odometry.update(straight_wheel(step));
  }
  // Gyro heading for the first and last 0.2 s, plus the 0.06 s the last rate is held after
  // the gyro stops. Wheel heading (straight) in between.
  EXPECT_NEAR(output.pose.yaw, 0.46, 1.0e-9);
}

TEST(GyroOdometry, IgnoresRepeatedStampAndRestartsAfterTimeReset)
{
  pf::GyroOdometry odometry(0.06);
  odometry.update({2000 * kMs, {0.0, 0.0, 0.0}, 1.0, 0.0});
  odometry.update({2020 * kMs, {1.0, 0.0, 0.0}, 1.0, 0.0});
  auto output = odometry.update({2020 * kMs, {5.0, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.0, 1.0e-12);
  output = odometry.update({0, {100.0, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.0, 1.0e-12);
  output = odometry.update({20 * kMs, {100.5, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.5, 1.0e-12);
}
