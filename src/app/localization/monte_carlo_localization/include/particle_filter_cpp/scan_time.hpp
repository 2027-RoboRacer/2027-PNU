// SPDX-License-Identifier: MIT

#ifndef PARTICLE_FILTER_CPP__SCAN_TIME_HPP_
#define PARTICLE_FILTER_CPP__SCAN_TIME_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace particle_filter_cpp
{

// Time from the first ray (LaserScan header stamp) to the middle ray. Returns 0 when the scan
// carries no ray timing, e.g. the gym simulator, whose rays are all taken at the same instant.
inline int64_t scan_center_offset_ns(const std::size_t ray_count, const double time_increment_sec)
{
  if (ray_count < 2U || !std::isfinite(time_increment_sec) || time_increment_sec <= 0.0) {
    return 0;
  }
  return static_cast<int64_t>(
    std::llround(0.5e9 * static_cast<double>(ray_count - 1U) * time_increment_sec));
}

}  // namespace particle_filter_cpp

#endif  // PARTICLE_FILTER_CPP__SCAN_TIME_HPP_
