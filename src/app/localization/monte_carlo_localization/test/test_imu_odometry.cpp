// Copyright 2027 PNU RoboRacer Team
// SPDX-License-Identifier: MIT

#include <cmath>

#include "gtest/gtest.h"
#include "particle_filter_cpp/imu_odometry.hpp"

namespace pf = particle_filter_cpp;

namespace
{
constexpr int64_t kMs = 1000000LL;

// Wheel odometry that claims a straight 1 m/s drive along x, one sample every 20 ms.
pf::OdomSample straight_wheel(const int step)
{
  return {step * 20 * kMs, {0.02 * step, 0.0, 0.0}, 1.0, 0.0};
}
}  // namespace

TEST(ImuOdometry, WithoutImuFollowsWheelOdometry)
{
  pf::ImuOdometry odometry(0.06, 0.02);
  const pf::Pose2d start{3.0, -1.0, 0.5};
  odometry.update({0, start, 1.0, 0.3});
  const pf::Pose2d motion{0.4, 0.1, 0.2};
  const auto output = odometry.update({20 * kMs, pf::compose(start, motion), 1.0, 0.3});
  EXPECT_NEAR(output.pose.x, motion.x, 1.0e-12);
  EXPECT_NEAR(output.pose.y, motion.y, 1.0e-12);
  EXPECT_NEAR(output.pose.yaw, motion.yaw, 1.0e-12);
  EXPECT_DOUBLE_EQ(output.angular_speed, 0.3);
}

TEST(ImuOdometry, TakesDistanceAndHeadingFromImu)
{
  // The wheels claim 1 m/s straight. The IMU measures 2 m/s^2 from rest and a 1 rad/s turn.
  pf::ImuOdometry odometry(0.06, 0.02);
  pf::OdomSample first = straight_wheel(0);
  first.linear_speed = 0.0;  // the integrated speed starts from the first wheel sample
  odometry.add_imu(-3 * kMs, 1.0, 2.0);
  odometry.update(first);
  pf::OdomSample output;
  for (int step = 1; step <= 50; ++step) {
    odometry.add_imu(step * 20 * kMs - 3 * kMs, 1.0, 2.0);
    output = odometry.update(straight_wheel(step));
  }
  EXPECT_NEAR(output.pose.yaw, 1.0, 1.0e-9);
  EXPECT_NEAR(odometry.speed(), 2.0, 0.01);
  // One second at 2 m/s^2 covers 1 m, on a curve that ends 1 rad to the left.
  EXPECT_NEAR(std::hypot(output.pose.x, output.pose.y), 1.0, 0.03);
  EXPECT_GT(output.pose.y, 0.2);
  EXPECT_DOUBLE_EQ(output.angular_speed, 1.0);
}

TEST(ImuOdometry, HoldStillZeroesSpeedAndLearnsBias)
{
  pf::ImuOdometry odometry(0.06, 0.5);
  pf::OdomSample wheel{0, {}, 0.0, 0.0};
  odometry.update(wheel);
  // A parked car whose accelerometer reads a constant 0.5 m/s^2.
  for (int step = 1; step <= 100; ++step) {
    odometry.add_imu(step * 20 * kMs, 0.0, 0.5);
    odometry.hold_still();
  }
  EXPECT_DOUBLE_EQ(odometry.speed(), 0.0);
  const double before = odometry.update({2000 * kMs, {}, 0.0, 0.0}).pose.x;
  for (int step = 101; step <= 150; ++step) {
    odometry.add_imu(step * 20 * kMs, 0.0, 0.5);
  }
  // With the bias learned, one more second of the same reading moves nothing.
  EXPECT_NEAR(odometry.update({3000 * kMs, {}, 0.0, 0.0}).pose.x, before, 1.0e-6);
}

TEST(ImuOdometry, CorrectSpeedTakesOverShareOfError)
{
  pf::ImuOdometry odometry(0.06, 0.02);
  odometry.correct_speed(2.0, 0.25, 0.0);
  EXPECT_DOUBLE_EQ(odometry.speed(), 0.5);
}

TEST(ImuOdometry, ImuDropoutFallsBackToWheelMotion)
{
  pf::ImuOdometry odometry(0.06, 0.02);
  pf::OdomSample output;
  for (int step = 0; step <= 50; ++step) {
    if (step <= 10) {
      odometry.add_imu(step * 20 * kMs, 1.0, 0.0);
    }
    output = odometry.update(straight_wheel(step));
  }
  // IMU heading for 0.2 s plus the 0.06 s its last rate is held, then wheel heading.
  EXPECT_NEAR(output.pose.yaw, 0.26, 1.0e-9);
  // The speed restarts from the wheel speed once the IMU no longer covers an interval.
  EXPECT_DOUBLE_EQ(odometry.speed(), 1.0);
  EXPECT_NEAR(std::hypot(output.pose.x, output.pose.y), 1.0, 0.03);
}

TEST(ImuOdometry, IgnoresRepeatedStampAndRestartsAfterTimeReset)
{
  pf::ImuOdometry odometry(0.06, 0.02);
  odometry.update({2000 * kMs, {0.0, 0.0, 0.0}, 1.0, 0.0});
  odometry.update({2020 * kMs, {1.0, 0.0, 0.0}, 1.0, 0.0});
  auto output = odometry.update({2020 * kMs, {5.0, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.0, 1.0e-12);
  output = odometry.update({0, {100.0, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.0, 1.0e-12);
  output = odometry.update({20 * kMs, {100.5, 0.0, 0.0}, 1.0, 0.0});
  EXPECT_NEAR(output.pose.x, 1.5, 1.0e-12);
}
