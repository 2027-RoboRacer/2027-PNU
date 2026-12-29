// 전역 경로 위에서 횡오프셋 d(s)만 고르는 동적계획(DP) 플래너. ROS 비의존.
#pragma once

#include <vector>

namespace lattice_planner
{

struct RefPoint
{
  double s{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double kappa{0.0};
  double d_left{0.0};   // 왼쪽 벽까지 거리 (+)
  double d_right{0.0};  // 오른쪽 벽까지 거리 (+)
  double speed{0.0};
};

struct Obstacle
{
  double s_start{0.0};
  double s_end{0.0};
  double d_right{0.0};
  double d_left{0.0};
};

struct Ego
{
  double s{0.0};
  double d{0.0};
  double slope{0.0};  // dd/ds
};

struct Params
{
  double station_step_m{0.5};
  double lateral_step_m{0.025};
  double max_offset_m{1.0};
  double max_slope{0.5};
  double horizon_m{12.0};
  double half_width_m{0.155};
  double half_length_m{0.29};
  double obstacle_margin_m{0.15};
  double wall_margin_m{0.10};
  double longitudinal_margin_m{0.10};
  double max_curvature_radpm{1.25};
  double comfort_clearance_m{0.30};
  double weight_offset{1.0};
  double weight_slope{2.0};
  double weight_curvature{2.0};
  double weight_clearance{30.0};
  double weight_previous{2.0};
  double replan_from_ego_m{0.20};
  double stop_buffer_m{1.0};
  double max_lateral_accel_mps2{4.8};
  double decel_mps2{2.0};
  double obstacle_speed_mps{2.0};
  double cruise_distance_m{8.0};
  double cruise_lateral_margin_m{0.20};
};

struct PathPoint
{
  RefPoint ref;
  double d{0.0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double kappa{0.0};
  double speed{0.0};
};

struct Plan
{
  std::vector<PathPoint> points;  // 닫힌 루프. 전역 경로와 같은 개수·순서
  bool blocked{false};            // 통과할 틈이 없어 앞에서 멈추는 계획
  bool avoiding{false};           // 전역 경로에서 벗어난 구간이 앞에 있다
};

class LatticeCore
{
public:
  explicit LatticeCore(const Params & params);

  // 같은 경로를 다시 넣으면 진행 중인 오프셋을 지우므로 경로가 바뀔 때만 부른다.
  void setReference(const std::vector<RefPoint> & reference, double track_length_m);
  bool ready() const {return !reference_.empty();}
  Plan plan(const Ego & ego, const std::vector<Obstacle> & obstacles);
  // 상대차가 방금 계획한 경로 위, cruise_distance_m 안쪽 앞에 있으면 참. plan() 뒤에 부른다.
  bool opponentAhead(const Ego & ego, const Obstacle & opponent) const;

private:
  struct Station
  {
    double kappa{0.0};
    double d_left{0.0};
    double d_right{0.0};
  };

  // 여유를 margin_scale배로 줄여 탐색한다. 끝까지 닿은 스테이션 수를 돌려준다.
  int search(
    int first, int start_d, int start_step, const std::vector<Obstacle> & obstacles,
    double ego_s, double margin_scale, std::vector<int> & offsets) const;
  double offsetAt(double s) const;
  int wrapStation(int index) const;
  double relativeS(double s, double origin) const;

  Params params_;
  std::vector<RefPoint> reference_;
  std::vector<Station> stations_;
  std::vector<double> offsets_;  // 스테이션별 현재 계획 d [m]
  bool blocked_{false};
  double length_{0.0};
  double step_{0.0};
  int half_grid_{0};
  int max_step_{0};
  int horizon_{0};
};

}  // namespace lattice_planner
