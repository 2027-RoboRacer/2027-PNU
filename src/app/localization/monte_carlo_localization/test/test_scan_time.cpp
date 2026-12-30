// SPDX-License-Identifier: MIT

#include <limits>

#include "gtest/gtest.h"
#include "particle_filter_cpp/scan_time.hpp"

namespace pf = particle_filter_cpp;

TEST(ScanCenterOffset, Ust10lxFrontRay)
{
  // 1081 rays over 270 deg at 40 Hz: the front ray is 540 * 17.361 us after the first one.
  EXPECT_NEAR(pf::scan_center_offset_ns(1081U, 1.736111516947858e-05), 9375002, 1);
}

TEST(ScanCenterOffset, ZeroWithoutRayTiming)
{
  EXPECT_EQ(pf::scan_center_offset_ns(1080U, 0.0), 0);
  EXPECT_EQ(pf::scan_center_offset_ns(1080U, -1.0e-5), 0);
  EXPECT_EQ(pf::scan_center_offset_ns(1080U, std::numeric_limits<double>::quiet_NaN()), 0);
  EXPECT_EQ(pf::scan_center_offset_ns(1U, 1.0e-5), 0);
  EXPECT_EQ(pf::scan_center_offset_ns(0U, 1.0e-5), 0);
}
