// 전역 경로 위에서 횡오프셋 d(s)만 고르는 동적계획(DP) 플래너. ROS 비의존.
#pragma once

#include <vector>

namespace local_planning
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

// start_s부터 다음 구간 시작 전까지 전역 경로 속도 대신 speed를 쓴다. 0이면 전역 경로 속도 그대로다.
struct SpeedZone
{
  double start_s{0.0};
  double speed{0.0};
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
  double half_width_m{0.153};
  double front_length_m{0.455};  // base_link에서 앞범퍼까지
  double rear_length_m{0.095};   // base_link에서 뒤범퍼까지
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
  double caution_speed_mps{2.8};
  double rejoin_distance_m{3.0};
  double rejoin_speed_mps{1.0};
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
  bool rejoining{false};          // 트랙 폭 밖에서 시작해 저속으로 돌아오는 계획
};

class LatticeCore
{
public:
  explicit LatticeCore(const Params & params);

  // 같은 경로를 다시 넣으면 진행 중인 오프셋을 지우므로 경로가 바뀔 때만 부른다.
  void setReference(const std::vector<RefPoint> & reference, double track_length_m);
  // 구간은 start_s 오름차순이고 첫 구간은 0에서 시작해야 한다. 비우면 전역 경로 속도를 쓴다.
  void setSpeedZones(const std::vector<SpeedZone> & zones);
  bool ready() const {return !reference_.empty();}
  // cautions는 아직 정적으로 확정되지 않은 물체다. 피하지 않고 경로가 겹칠 때 감속만 한다.
  Plan plan(
    const Ego & ego, const std::vector<Obstacle> & obstacles,
    const std::vector<Obstacle> & cautions = {});

private:
  struct Station
  {
    double kappa{0.0};
    double d_left{0.0};
    double d_right{0.0};
  };

  // 여유를 margin_scale배로 줄여 탐색한다. 끝까지 닿은 스테이션 수를 돌려준다.
  // rejoin이면 시작 위치가 폭을 넘은 만큼을 봐주고, rejoin_distance_m 안에서 0으로 줄인다.
  int search(
    int first, int start_d, int start_step, const std::vector<Obstacle> & obstacles,
    double ego_s, double margin_scale, bool rejoin, std::vector<int> & offsets) const;
  // 차체가 시작 위치에서 트랙 폭을 넘은 거리. 왼쪽이 양수, 오른쪽이 음수, 안쪽이면 0이다.
  double outsideBy(int first, int start_d, double wall_width) const;
  double offsetAt(double s) const;
  double targetSpeed(const RefPoint & point) const;
  int wrapStation(int index) const;
  double relativeS(double s, double origin) const;

  Params params_;
  std::vector<RefPoint> reference_;
  std::vector<Station> stations_;
  std::vector<SpeedZone> speed_zones_;
  std::vector<double> offsets_;  // 스테이션별 현재 계획 d [m]
  bool blocked_{false};
  double length_{0.0};
  double step_{0.0};
  int half_grid_{0};
  int max_step_{0};
  int horizon_{0};
};

}  // namespace local_planning
