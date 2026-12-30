#include <gtest/gtest.h>

#include "drive_calibration/calibration_math.hpp"

namespace dc = drive_calibration;

namespace
{
const dc::SteeringMap kCar{0.4672, -0.5785, -0.4702, 0.23, 0.66};
}

TEST(CalibrationMath, LimitsMatchKnownVehicleValues)
{
  EXPECT_NEAR(kCar.max_left(), 0.410, 1e-3);
  EXPECT_NEAR(kCar.max_right(), 0.410, 1e-3);
  auto shifted = kCar;
  shifted.offset = 0.49;
  EXPECT_NEAR(shifted.max_right(), 0.3615, 1e-3);
}

TEST(CalibrationMath, LimitsHandleReversedServo)
{
  const dc::SteeringMap reversed{0.5, 0.5, 0.5, 0.3, 0.6};
  EXPECT_NEAR(reversed.max_left(), 0.2, 1e-9);
  EXPECT_NEAR(reversed.max_right(), 0.4, 1e-9);
}

TEST(CalibrationMath, LeftPullMovesOffsetRight)
{
  // 우조향이 servo 증가 방향이므로 좌로 쏠리면 offset이 커져야 한다.
  EXPECT_NEAR(dc::corrected_offset(kCar, 0.02), 0.4672 + 0.5785 * 0.02, 1e-12);
  EXPECT_NEAR(dc::corrected_offset(kCar, -0.02), 0.4672 - 0.4702 * 0.02, 1e-12);
}

TEST(CalibrationMath, ActualSteeringIncludesUndersteer)
{
  const double kappa = 0.8;
  const double left = dc::actual_steering(kappa * 5.0, 5.0, 1.5, 0.33, 0.014, 0.019);
  EXPECT_NEAR(left, std::atan(0.33 * kappa) + 0.014 * 1.5 * 1.5 * kappa, 1e-12);
  const double right = dc::actual_steering(-kappa * 5.0, 5.0, 1.5, 0.33, 0.014, 0.019);
  EXPECT_NEAR(right, -std::atan(0.33 * kappa) - 0.019 * 1.5 * 1.5 * kappa, 1e-12);
}

TEST(CalibrationMath, GainGrowsWhenWheelsUnderReach)
{
  EXPECT_NEAR(dc::corrected_gain(-0.5, {{0.2, 0.16}, {0.3, 0.24}}), -0.625, 1e-12);
  EXPECT_NEAR(dc::corrected_gain(-0.5, {{-0.2, -0.16}}), -0.625, 1e-12);
  EXPECT_THROW(dc::corrected_gain(-0.5, {{0.2, -0.16}}), std::invalid_argument);
}

TEST(CalibrationMath, ChordToArc)
{
  EXPECT_DOUBLE_EQ(dc::chord_to_arc(5.0, 0.0), 5.0);
  const double radius = 10.0, theta = 0.5;
  EXPECT_NEAR(dc::chord_to_arc(2.0 * radius * std::sin(theta / 2), -theta), radius * theta, 1e-9);
}
