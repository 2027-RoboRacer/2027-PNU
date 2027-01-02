#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "local_planning/lattice_core.hpp"

using local_planning::Ego;
using local_planning::LatticeCore;
using local_planning::Obstacle;
using local_planning::Params;
using local_planning::Plan;
using local_planning::RefPoint;

namespace
{
constexpr double kRadius = 8.0;
const double kLength = 2.0 * M_PI * kRadius;

// 반지름 8 m 원형 트랙, 벽은 양쪽 1 m
std::vector<RefPoint> circle(double half_track = 1.0)
{
  std::vector<RefPoint> points;
  const int count = 200;
  for (int i = 0; i < count; ++i) {
    const double angle = 2.0 * M_PI * i / count;
    points.push_back(
      {kRadius * angle, kRadius * std::cos(angle), kRadius * std::sin(angle),
        angle + M_PI / 2.0, 1.0 / kRadius, half_track, half_track, 4.0});
  }
  return points;
}

LatticeCore makeCore(double half_track = 1.0)
{
  LatticeCore core{Params()};
  core.setReference(circle(half_track), kLength);
  return core;
}

double offsetNear(const Plan & plan, double s)
{
  const auto best = std::min_element(
    plan.points.begin(), plan.points.end(), [s](const auto & a, const auto & b) {
      return std::abs(a.ref.s - s) < std::abs(b.ref.s - s);
    });
  return best->d;
}
}  // namespace

TEST(LatticeCore, FollowsRacelineWithoutObstacles)
{
  auto core = makeCore();
  const Plan plan = core.plan(Ego{5.0, 0.0, 0.0}, {});
  EXPECT_FALSE(plan.blocked);
  EXPECT_FALSE(plan.avoiding);
  for (const auto & point : plan.points) {
    EXPECT_NEAR(point.d, 0.0, 1e-9);
    EXPECT_GT(point.speed, 1.0);
  }
}

TEST(LatticeCore, PassesOnTheWiderSide)
{
  auto core = makeCore();
  const Plan plan = core.plan(Ego{2.0, 0.0, 0.0}, {Obstacle{8.0, 8.4, -0.1, 0.3}});
  EXPECT_FALSE(plan.blocked);
  EXPECT_TRUE(plan.avoiding);
  EXPECT_LE(offsetNear(plan, 8.2), -0.1 - 0.155 - 0.15 + 1e-6);
}

TEST(LatticeCore, AvoidsAcrossTheFinishLine)
{
  auto core = makeCore();
  const Plan plan = core.plan(Ego{kLength - 5.0, 0.0, 0.0}, {Obstacle{0.4, 0.8, -0.1, 0.3}});
  EXPECT_FALSE(plan.blocked);
  EXPECT_LT(offsetNear(plan, 0.6), -0.35);
}

TEST(LatticeCore, StopsBeforeFullBlockAndResumesWhenItClears)
{
  auto core = makeCore();
  const Obstacle wall{8.0, 8.4, -1.0, 1.0};
  const Plan stopped = core.plan(Ego{2.0, 0.0, 0.0}, {wall});
  EXPECT_TRUE(stopped.blocked);
  for (const auto & point : stopped.points) {
    if (point.ref.s > 7.6 && point.ref.s < 9.0) {
      EXPECT_EQ(point.speed, 0.0);
    }
  }
  // 정지 상태가 저장되지 않으므로 다음 주기에 바로 풀려야 한다.
  EXPECT_FALSE(core.plan(Ego{6.5, 0.0, 0.0}, {}).blocked);
}

TEST(LatticeCore, LeavesAStopRightNextToAnObstacle)
{
  // 헤어핀 직후 장애물에서 멈춘 실제 상황(2026-12-28): 앞범퍼 14 cm 앞에 장애물이 있지만
  // 차는 이미 옆으로 비켜 있어 그대로 전진하면 지나간다.
  Params params;
  params.half_width_m = 0.155;   // 시뮬 차체
  params.front_length_m = 0.29;
  params.rear_length_m = 0.29;
  LatticeCore core{params};
  core.setReference(circle(), kLength);
  core.plan(Ego{7.75, -0.29, 0.0}, {Obstacle{8.1, 8.6, -1.0, 1.0}});
  const Plan plan = core.plan(Ego{7.75, -0.29, 0.0}, {Obstacle{8.12, 8.62, -0.116, 0.382}});
  EXPECT_FALSE(plan.blocked);
}

TEST(LatticeCore, UsesReducedMarginOnlyWhenTheGapIsTight)
{
  auto core = makeCore(0.6);
  const Plan plan = core.plan(Ego{2.0, 0.0, 0.0}, {Obstacle{8.0, 8.4, -0.1, 0.6}});
  EXPECT_FALSE(plan.blocked);
  const double d = offsetNear(plan, 8.2);
  EXPECT_LE(d, -0.1 - 0.155 + 1e-6);   // 차체는 장애물에 닿지 않는다
  EXPECT_GE(d, -0.6 + 0.155 - 1e-6);   // 벽에도 닿지 않는다
}

TEST(LatticeCore, KeepsItsSideWhileApproaching)
{
  auto core = makeCore();
  double side = 0.0;
  double ego_d = 0.0;
  for (double s = 2.0; s < 7.5; s += 0.075) {
    // 중심이 좌우로 흔들리는 검출
    const double noise = 0.03 * std::sin(40.0 * s);
    const Plan plan = core.plan(
      Ego{s, ego_d, 0.0}, {Obstacle{8.0, 8.4, -0.2 + noise, 0.2 + noise}});
    ego_d = offsetNear(plan, s + 0.075);
    const double d = offsetNear(plan, 8.2);
    if (side == 0.0) {
      side = d;
    }
    EXPECT_GT(d * side, 0.0) << "s=" << s;
  }
}

TEST(LatticeCore, KeepsTheFrontBumperClearOfObstacles)
{
  auto core = makeCore();
  const Obstacle obstacle{8.0, 8.4, -0.1, 0.3};
  const Plan plan = core.plan(Ego{2.0, 0.0, 0.0}, {obstacle});
  // 앞범퍼가 base_link보다 0.455 m 앞이므로, 그만큼 먼저 비켜 있어야 한다.
  EXPECT_LE(offsetNear(plan, 8.0 - 0.45), obstacle.d_right - 0.153);
}

TEST(LatticeCore, SlowsDownForAnUnconfirmedObjectWithoutLeavingTheLine)
{
  auto core = makeCore();
  const auto speedNear = [](const Plan & plan, double s) {
      double speed = 1e9;
      for (const auto & point : plan.points) {
        if (std::abs(point.ref.s - s) < 0.3) {
          speed = std::min(speed, point.speed);
        }
      }
      return speed;
    };
  const Ego ego{2.0, 0.0, 0.0};
  const Plan ahead = core.plan(ego, {}, {Obstacle{8.0, 8.4, -0.2, 0.2}});
  EXPECT_FALSE(ahead.avoiding);
  EXPECT_NEAR(speedNear(ahead, 8.2), 2.8, 1e-6);
  EXPECT_NEAR(speedNear(ahead, 20.0), 4.0, 1e-6);
  // 벽에 붙어 경로와 겹치지 않는 물체에는 줄이지 않는다.
  EXPECT_NEAR(speedNear(core.plan(ego, {}, {Obstacle{8.0, 8.4, 0.6, 1.0}}), 8.2), 4.0, 1e-6);
}

TEST(LatticeCore, UsesTheZoneSpeedOnlyInsideTheZone)
{
  auto core = makeCore();
  const auto speedAt = [&core](double s) {
      const Plan plan = core.plan(Ego{2.0, 0.0, 0.0}, {});
      return std::min_element(
        plan.points.begin(), plan.points.end(), [s](const auto & a, const auto & b) {
          return std::abs(a.ref.s - s) < std::abs(b.ref.s - s);
        })->speed;
    };
  core.setSpeedZones({{0.0, 0.0}, {20.0, 2.0}, {30.0, 4.8}});
  EXPECT_NEAR(speedAt(10.0), 4.0, 1e-6);
  EXPECT_NEAR(speedAt(25.0), 2.0, 1e-6);
  EXPECT_NEAR(speedAt(40.0), 4.8, 1e-6);
  // 느린 구간에 들어가기 전부터 감속 한계에 맞춰 줄인다.
  EXPECT_LT(speedAt(19.0), 3.0);
  // 속도를 올려도 횡가속도 상한(4.8 m/s^2, 반지름 8 m)은 넘지 않는다.
  core.setSpeedZones({{0.0, 9.0}});
  EXPECT_NEAR(speedAt(10.0), std::sqrt(4.8 * kRadius), 0.05);
}

TEST(LatticeCore, FasterZoneStillStopsForABlockedTrack)
{
  auto core = makeCore();
  core.setSpeedZones({{0.0, 6.0}});
  const Plan plan = core.plan(Ego{2.0, 0.0, 0.0}, {Obstacle{8.0, 8.4, -1.0, 1.0}});
  EXPECT_TRUE(plan.blocked);
  for (const auto & point : plan.points) {
    if (point.ref.s > 7.6 && point.ref.s < 9.0) {
      EXPECT_EQ(point.speed, 0.0);
    }
  }
}

TEST(LatticeCore, RejectsBadSpeedZones)
{
  auto core = makeCore();
  EXPECT_THROW(core.setSpeedZones({{1.0, 1.0}}), std::invalid_argument);
  EXPECT_THROW(core.setSpeedZones({{0.0, 1.0}, {0.0, 1.0}}), std::invalid_argument);
  EXPECT_THROW(core.setSpeedZones({{0.0, -1.0}}), std::invalid_argument);
}

// 실차에서 출발하지 못한 상황(2027-01-01): 차는 트랙 가운데에 있었지만 경로 파일의 왼쪽 폭이
// 0.60 m로 좁게 적혀 있어, 경로에서 0.66 m 떨어진 차가 폭 밖으로 계산됐다.
TEST(LatticeCore, RejoinsSlowlyWhenStartingOutsideTheTrackWidth)
{
  for (const double side : {1.0, -1.0}) {
    auto core = makeCore(0.6);
    Ego ego{2.0, side * 0.66, 0.0};
    Plan plan = core.plan(ego, {});
    EXPECT_FALSE(plan.blocked);
    EXPECT_TRUE(plan.rejoining);
    for (const auto & point : plan.points) {
      EXPECT_GT(point.speed, 0.0);
      EXPECT_LE(point.speed, 1.0 + 1e-6);
    }
    // 계획을 따라가면 바깥으로 더 나가지 않고 3 m 안에서 폭 안으로 들어온다.
    while (ego.s < 6.0) {
      ego.s += 0.05;
      const double d = offsetNear(plan, ego.s);
      EXPECT_LE(std::abs(d), 0.66 + 0.02);
      ego.d = d;
      plan = core.plan(ego, {});
      EXPECT_FALSE(plan.blocked) << "s=" << ego.s;
    }
    EXPECT_LE(std::abs(ego.d), 0.6 - 0.153);
    EXPECT_FALSE(plan.rejoining);
  }
}

TEST(LatticeCore, RejoinStillStopsForAnObstacleInTheWay)
{
  auto core = makeCore(0.6);
  const Plan plan = core.plan(Ego{2.0, 0.66, 0.0}, {Obstacle{3.5, 3.9, -0.6, 0.9}});
  EXPECT_TRUE(plan.blocked);
  for (const auto & point : plan.points) {
    if (point.ref.s > 3.0 && point.ref.s < 4.0) {
      EXPECT_EQ(point.speed, 0.0);
    }
  }
}

TEST(LatticeCore, RejoinPathKeepsClearOfAnObstacleBetweenTheCarAndTheLine)
{
  auto core = makeCore(0.6);
  const Obstacle obstacle{4.5, 4.8, 0.25, 0.45};
  const Plan plan = core.plan(Ego{2.0, 0.66, 0.0}, {obstacle});
  ASSERT_FALSE(plan.blocked);
  EXPECT_TRUE(plan.rejoining);
  for (double s = 4.5 - 0.455; s < 4.8 + 0.095; s += 0.05) {
    EXPECT_LE(offsetNear(plan, s), obstacle.d_right - 0.153 + 0.02) << "s=" << s;
  }
}

TEST(LatticeCore, DoesNotRejoinFromBeyondTheSearchGrid)
{
  auto core = makeCore(0.6);
  EXPECT_TRUE(core.plan(Ego{2.0, 1.2, 0.0}, {}).blocked);
}
