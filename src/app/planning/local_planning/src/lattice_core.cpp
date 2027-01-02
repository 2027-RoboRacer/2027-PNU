#include "local_planning/lattice_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace local_planning
{
namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
// 넉넉한 여유부터 시도하고, 길이 없을 때만 차체가 지나가는 폭까지 줄인다.
constexpr double kMarginScales[] = {1.0, 0.66, 0.33, 0.0};
// 정지점 뒤로 이 거리까지 속도 0을 유지한다. 제어 전방주시 거리보다 길다.
constexpr double kStopHoldLength = 6.0;
constexpr double kKeepBehind = 3.0;

double square(double value) {return value * value;}
}  // namespace

LatticeCore::LatticeCore(const Params & params)
: params_(params)
{
  if (!(params.station_step_m > 0.0) || !(params.lateral_step_m > 0.0) ||
    !(params.max_offset_m > 0.0) || !(params.max_slope > 0.0) ||
    !(params.horizon_m > params.station_step_m) || !(params.decel_mps2 > 0.0) ||
    !(params.max_lateral_accel_mps2 > 0.0) || !(params.max_curvature_radpm > 0.0))
  {
    throw std::invalid_argument("local_planning: grid, horizon and limits must be positive");
  }
}

void LatticeCore::setSpeedZones(const std::vector<SpeedZone> & zones)
{
  for (size_t i = 0; i < zones.size(); ++i) {
    const bool ordered = i == 0 ? zones[i].start_s == 0.0 :
      zones[i].start_s > zones[i - 1].start_s;
    if (!ordered || !std::isfinite(zones[i].start_s) || !(zones[i].speed >= 0.0) ||
      !std::isfinite(zones[i].speed))
    {
      throw std::invalid_argument(
              "local_planning: speed zones must start at 0, ascend and have speeds >= 0");
    }
  }
  speed_zones_ = zones;
}

double LatticeCore::targetSpeed(const RefPoint & point) const
{
  double speed = 0.0;
  for (const auto & zone : speed_zones_) {
    if (point.s < zone.start_s) {
      break;
    }
    speed = zone.speed;
  }
  return speed > 0.0 ? speed : point.speed;
}

void LatticeCore::setReference(const std::vector<RefPoint> & reference, double track_length_m)
{
  if (reference.size() < 8 || !(track_length_m > 2.0 * params_.horizon_m)) {
    throw std::invalid_argument("local_planning: reference is too short");
  }
  reference_ = reference;
  length_ = track_length_m;
  const int count = static_cast<int>(std::lround(length_ / params_.station_step_m));
  step_ = length_ / count;
  half_grid_ = static_cast<int>(std::lround(params_.max_offset_m / params_.lateral_step_m));
  max_step_ = std::max(
    1, static_cast<int>(std::floor(params_.max_slope * step_ / params_.lateral_step_m)));
  horizon_ = static_cast<int>(std::floor(params_.horizon_m / step_));

  stations_.assign(count, Station());
  offsets_.assign(count, 0.0);
  for (int j = 0; j < count; ++j) {
    double kappa_sum = 0.0;
    int samples = 0;
    double nearest = kInf;
    Station station;
    station.d_left = kInf;
    station.d_right = kInf;
    for (const auto & point : reference_) {
      const double distance = std::abs(relativeS(point.s, j * step_));
      if (distance <= 0.5 * step_ + 1e-6) {
        kappa_sum += point.kappa;
        ++samples;
        station.d_left = std::min(station.d_left, point.d_left);
        station.d_right = std::min(station.d_right, point.d_right);
      } else if (samples == 0 && distance < nearest) {
        nearest = distance;
        station.kappa = point.kappa;
        station.d_left = point.d_left;
        station.d_right = point.d_right;
      }
    }
    if (samples > 0) {
      station.kappa = kappa_sum / samples;
    }
    stations_[j] = station;
  }
}

int LatticeCore::wrapStation(int index) const
{
  const int count = static_cast<int>(stations_.size());
  return ((index % count) + count) % count;
}

double LatticeCore::relativeS(double s, double origin) const
{
  return std::remainder(s - origin, length_);
}

double LatticeCore::offsetAt(double s) const
{
  const double position = s / step_;
  const int base = static_cast<int>(std::floor(position));
  const double t = position - base;
  const double p0 = offsets_[wrapStation(base - 1)];
  const double p1 = offsets_[wrapStation(base)];
  const double p2 = offsets_[wrapStation(base + 1)];
  const double p3 = offsets_[wrapStation(base + 2)];
  return p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 +
         t * (3.0 * (p1 - p2) + p3 - p0)));
}

double LatticeCore::outsideBy(int first, int start_d, double wall_width) const
{
  const double d = start_d * params_.lateral_step_m;
  const Station & here = stations_[wrapStation(first)];
  const Station & next = stations_[wrapStation(first + 1)];
  const double left = d - (std::min(here.d_left, next.d_left) - wall_width);
  const double right = -d - (std::min(here.d_right, next.d_right) - wall_width);
  if (d > 0.0) {
    return std::max(0.0, left);
  }
  return -std::max(0.0, right);
}

int LatticeCore::search(
  int first, int start_d, int start_step, const std::vector<Obstacle> & obstacles,
  double ego_s, double margin_scale, bool rejoin, std::vector<int> & offsets) const
{
  const int lanes = 2 * half_grid_ + 1;
  const int steps = 2 * max_step_ + 1;
  const double ds = params_.lateral_step_m;
  const double front = params_.front_length_m + params_.longitudinal_margin_m * margin_scale;
  const double rear = params_.rear_length_m + params_.longitudinal_margin_m * margin_scale;
  const double obstacle_width = params_.half_width_m + params_.obstacle_margin_m * margin_scale;
  const double wall_width = params_.half_width_m + params_.wall_margin_m * margin_scale;

  const double outside = rejoin ? outsideBy(first, start_d, wall_width) : 0.0;

  // 반 스테이션·반 격자 해상도에서 장애물 면까지의 횡거리(음수면 장애물 안쪽).
  const auto clearances = [&](double s) {
      std::vector<double> row(2 * lanes - 1, kInf);
      for (const auto & obstacle : obstacles) {
        const double start = relativeS(obstacle.s_start, ego_s);
        const double end = start + std::max(0.0, relativeS(obstacle.s_end, obstacle.s_start));
        const double here = relativeS(s, ego_s);
        if (here < start - front || here > end + rear) {
          continue;
        }
        for (int i = 0; i < 2 * lanes - 1; ++i) {
          const double d = (0.5 * i - half_grid_) * ds;
          row[i] = std::min(row[i], std::max(d - obstacle.d_left, obstacle.d_right - d));
        }
      }
      return row;
    };

  const auto cell = [&](int lane, int step) {return lane * steps + step;};
  std::vector<double> cost(lanes * steps, kInf);
  std::vector<std::vector<int>> parents(horizon_ + 1, std::vector<int>(lanes * steps, -1));
  cost[cell(start_d + half_grid_, start_step + max_step_)] = 0.0;
  std::vector<double> last_cost = cost;
  int reached = 0;

  for (int j = 1; j <= horizon_; ++j) {
    const double s = (first + j) * step_;
    const Station & station = stations_[wrapStation(first + j)];
    const Station & previous_station = stations_[wrapStation(first + j - 1)];
    const double previous_plan = offsets_[wrapStation(first + j)];
    const auto middle = clearances(s - 0.5 * step_);
    const auto here = clearances(s);
    std::vector<double> next(lanes * steps, kInf);
    bool any = false;
    const double allowance =
      std::abs(outside) * std::max(0.0, 1.0 - j * step_ / params_.rejoin_distance_m);

    for (int lane = 0; lane < lanes; ++lane) {
      const double d_from = (lane - half_grid_) * ds;
      const double squeeze = 1.0 - previous_station.kappa * d_from;
      if (squeeze < 0.1) {
        continue;
      }
      for (int old_step = 0; old_step < steps; ++old_step) {
        const double base = cost[cell(lane, old_step)];
        if (!std::isfinite(base)) {
          continue;
        }
        for (int step = 0; step < steps; ++step) {
          const int to = lane + step - max_step_;
          if (to < 0 || to >= lanes) {
            continue;
          }
          const double d = (to - half_grid_) * ds;
          const double slope = (step - max_step_) * ds / step_;
          const double bend = (step - old_step) * ds / square(step_);
          const double curvature = (previous_station.kappa + bend) / squeeze;
          if (std::abs(curvature) > params_.max_curvature_radpm) {
            continue;
          }
          // 차체가 경로를 따라 비스듬할 때 모서리가 옆으로 더 나가는 만큼 넓힌다.
          const double swing = std::max(params_.front_length_m, params_.rear_length_m) * std::abs(slope);
          double left_limit = station.d_left - wall_width - swing;
          double right_limit = station.d_right - wall_width - swing;
          // 돌아오는 방향이면 바깥으로 나가는 모서리는 뒤쪽이다.
          if (allowance > 0.0 && slope * outside < 0.0) {
            const double limit_gain = allowance + swing - params_.rear_length_m * std::abs(slope);
            (outside > 0.0 ? left_limit : right_limit) += limit_gain;
          }
          if (d > left_limit || d < -right_limit) {
            continue;
          }
          const double clearance = std::min(here[2 * to], middle[lane + to]) - swing;
          if (clearance < obstacle_width) {
            continue;
          }
          const double shortage = std::max(
            0.0, params_.half_width_m + params_.comfort_clearance_m - clearance);
          const double total = base + params_.weight_offset * square(d) +
            params_.weight_slope * square(slope) + params_.weight_curvature * square(bend) +
            params_.weight_clearance * square(shortage) +
            params_.weight_previous * square(d - previous_plan);
          const int target = cell(to, step);
          if (total < next[target]) {
            next[target] = total;
            parents[j][target] = cell(lane, old_step);
            any = true;
          }
        }
      }
    }
    if (!any) {
      break;
    }
    cost.swap(next);
    last_cost = cost;
    reached = j;
  }

  // 지평선 끝에서는 전역 경로로 돌아와 있는 해를 고른다.
  int best = -1;
  double best_cost = kInf;
  for (int index = 0; index < lanes * steps; ++index) {
    const double d = (index / steps - half_grid_) * ds;
    const double total = last_cost[index] + 20.0 * params_.weight_offset * square(d);
    if (total < best_cost) {
      best_cost = total;
      best = index;
    }
  }
  offsets.assign(reached + 1, start_d);
  for (int j = reached; j > 0; --j) {
    offsets[j] = best / steps - half_grid_;
    best = parents[j][best];
  }
  return reached;
}

Plan LatticeCore::plan(
  const Ego & ego, const std::vector<Obstacle> & obstacles,
  const std::vector<Obstacle> & cautions)
{
  const double ds = params_.lateral_step_m;
  const int first = static_cast<int>(std::floor(ego.s / step_));
  const auto to_grid = [&](double d) {
      return std::clamp(static_cast<int>(std::lround(d / ds)), -half_grid_, half_grid_);
    };

  // 직전 계획 위에서 이어서 계획한다. 막혔거나 차가 계획에서 멀어졌으면 실제 위치에서 시작한다.
  int start_d = to_grid(offsets_[wrapStation(first)]);
  int start_step = start_d - to_grid(offsets_[wrapStation(first - 1)]);
  if (blocked_ || std::abs(ego.d - offsetAt(ego.s)) > params_.replan_from_ego_m) {
    start_d = to_grid(ego.d);
    start_step = static_cast<int>(std::lround(ego.slope * step_ / ds));
  }
  start_step = std::clamp(start_step, -max_step_, max_step_);

  std::vector<int> best;
  int reached = -1;
  for (const double scale : kMarginScales) {
    std::vector<int> candidate;
    const int distance = search(first, start_d, start_step, obstacles, ego.s, scale, false, candidate);
    if (distance > reached) {
      reached = distance;
      best = std::move(candidate);
    }
    if (reached == horizon_) {
      break;
    }
  }
  // 차체가 이미 폭 밖이면 평소 검사로는 첫 칸부터 막힌다. 경로 쪽으로 돌아오는 길만 다시 찾는다.
  bool rejoining = false;
  if (reached < horizon_ && std::abs(ego.d) <= params_.max_offset_m &&
    std::abs(outsideBy(first, start_d, params_.half_width_m)) > 0.0)
  {
    for (const double scale : kMarginScales) {
      std::vector<int> candidate;
      const int distance =
        search(first, start_d, start_step, obstacles, ego.s, scale, true, candidate);
      if (distance > reached) {
        reached = distance;
        best = std::move(candidate);
        rejoining = true;
      }
      if (reached == horizon_) {
        break;
      }
    }
  }

  Plan plan;
  plan.blocked = reached < horizon_;
  plan.rejoining = rejoining;
  blocked_ = plan.blocked;
  const int keep_behind = static_cast<int>(std::ceil(kKeepBehind / step_));
  std::vector<double> updated(offsets_.size(), 0.0);
  for (int j = -keep_behind; j < 0; ++j) {
    updated[wrapStation(first + j)] = offsets_[wrapStation(first + j)];
  }
  for (int j = 0; j <= horizon_; ++j) {
    const double d = best[std::min(j, reached)] * ds;
    updated[wrapStation(first + j)] = d;
    plan.avoiding = plan.avoiding || std::abs(d) > 2.0 * ds;
  }
  offsets_ = std::move(updated);

  const int count = static_cast<int>(reference_.size());
  plan.points.resize(count);
  for (int i = 0; i < count; ++i) {
    PathPoint & point = plan.points[i];
    point.ref = reference_[i];
    point.d = offsetAt(point.ref.s);
    point.x = point.ref.x - point.d * std::sin(point.ref.yaw);
    point.y = point.ref.y + point.d * std::cos(point.ref.yaw);
  }

  const double stop_s = std::max(0.0, reached * step_ - params_.stop_buffer_m);
  for (int i = 0; i < count; ++i) {
    PathPoint & point = plan.points[i];
    const PathPoint & before = plan.points[(i + count - 1) % count];
    const PathPoint & after = plan.points[(i + 1) % count];
    const double in_yaw = std::atan2(point.y - before.y, point.x - before.x);
    const double out_yaw = std::atan2(after.y - point.y, after.x - point.x);
    const double turn = std::remainder(out_yaw - in_yaw, 2.0 * M_PI);
    const double in_length = std::hypot(point.x - before.x, point.y - before.y);
    const double out_length = std::hypot(after.x - point.x, after.y - point.y);
    point.yaw = std::remainder(in_yaw + 0.5 * turn, 2.0 * M_PI);
    point.kappa = 2.0 * turn / std::max(1e-6, in_length + out_length);

    // 구간 속도는 코너·장애물·정지 상한보다 먼저 정한다. 그래서 빠르게 해도 그 상한을 넘지 않는다.
    point.speed = std::min(
      targetSpeed(point.ref),
      std::sqrt(params_.max_lateral_accel_mps2 / std::max(1e-3, std::abs(point.kappa))));
    if (rejoining) {
      point.speed = std::min(point.speed, params_.rejoin_speed_mps);
    }
    const auto beside = [&](const Obstacle & obstacle) {
        const double length = std::max(0.0, relativeS(obstacle.s_end, obstacle.s_start));
        const double from_start = relativeS(point.ref.s, obstacle.s_start);
        return from_start > -1.0 && from_start < length + 1.0;
      };
    for (const auto & obstacle : obstacles) {
      if (beside(obstacle)) {
        point.speed = std::min(point.speed, params_.obstacle_speed_mps);
      }
    }
    const double reach = params_.half_width_m + params_.obstacle_margin_m;
    for (const auto & caution : cautions) {
      if (point.d + reach > caution.d_right && point.d - reach < caution.d_left &&
        beside(caution))
      {
        point.speed = std::min(point.speed, params_.caution_speed_mps);
      }
    }
    const double ahead = relativeS(point.ref.s, ego.s);
    if (plan.blocked && ahead >= stop_s - 0.5 * step_ && ahead < stop_s + kStopHoldLength) {
      point.speed = 0.0;
    }
  }
  // 닫힌 루프이므로 두 바퀴 거꾸로 돌며 감속 가능한 속도로 맞춘다.
  for (int k = 2 * count - 1; k >= 0; --k) {
    PathPoint & point = plan.points[k % count];
    const PathPoint & after = plan.points[(k + 1) % count];
    const double distance = std::hypot(after.x - point.x, after.y - point.y);
    point.speed = std::min(
      point.speed, std::sqrt(square(after.speed) + 2.0 * params_.decel_mps2 * distance));
  }
  return plan;
}

}  // namespace local_planning
