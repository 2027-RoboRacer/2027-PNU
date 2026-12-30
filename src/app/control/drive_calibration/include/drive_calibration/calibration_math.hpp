// 캘리브레이션 계산부. ROS에 의존하지 않아 단위 시험이 가능하다.
// 부호: 좌회전이 +(조향각·요레이트·곡률 공통). servo = offset + gain(좌/우) * 조향각[rad]
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace drive_calibration
{

struct SteeringMap
{
  double offset{0.0};
  double gain_left{0.0};
  double gain_right{0.0};
  double servo_min{0.0};
  double servo_max{1.0};

  double gain(double steering) const {return steering >= 0.0 ? gain_left : gain_right;}

  // servo가 가동범위 안에 있는 최대 조향각의 크기 [rad]
  double max_left() const
  {
    return ((gain_left < 0.0 ? servo_min : servo_max) - offset) / gain_left;
  }
  double max_right() const
  {
    return -((gain_right < 0.0 ? servo_max : servo_min) - offset) / gain_right;
  }
};

struct SteeringSample
{
  double command{0.0};  // 명령 조향각 [rad]
  double actual{0.0};   // 요레이트로 역산한 실제 조향각 [rad]
};

// 정상상태 자전거 모델: delta = atan(L * kappa) + K_us * a_lat
inline double actual_steering(
  double heading_change, double distance, double mean_speed,
  double wheelbase, double understeer_left, double understeer_right)
{
  const double curvature = heading_change / distance;
  const double understeer = curvature >= 0.0 ? understeer_left : understeer_right;
  return std::atan(wheelbase * curvature) + understeer * mean_speed * mean_speed * curvature;
}

// 0 rad 명령에서 실제 조향각이 steering_error였다면, 실제로 직진하는 servo 값.
// 현재 offset과 참 중립 사이는 쏠린 쪽의 게인이 지배한다.
inline double corrected_offset(const SteeringMap & map, double steering_error)
{
  return map.offset - map.gain(steering_error) * steering_error;
}

// 한쪽 방향 표본만 받아 offset을 고정한 원점 통과 최소제곱으로 게인을 구한다.
inline double corrected_gain(double gain, const std::vector<SteeringSample> & samples)
{
  double cross = 0.0;
  double square = 0.0;
  for (const auto & s : samples) {
    cross += s.command * s.actual;
    square += s.actual * s.actual;
  }
  if (square <= 0.0 || cross <= 0.0) {
    throw std::invalid_argument("게인을 계산할 수 없는 조향 표본");
  }
  return gain * cross / square;
}

// 맵 직선변위를 같은 구간의 호 길이로 바꾼다(미세 쏠림 보정).
inline double chord_to_arc(double chord, double heading_change)
{
  const double half = 0.5 * std::abs(heading_change);
  return half < 1e-6 ? chord : chord * half / std::sin(half);
}

}  // namespace drive_calibration
