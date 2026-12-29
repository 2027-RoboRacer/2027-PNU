#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "lattice_planner/lattice_core.hpp"

using lattice_planner::Ego;
using lattice_planner::LatticeCore;
using lattice_planner::Obstacle;
using lattice_planner::Params;
using lattice_planner::Plan;
using lattice_planner::RefPoint;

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
  auto core = makeCore();
  core.plan(Ego{7.75, -0.29, 0.0}, {Obstacle{8.1, 8.6, -1.0, 1.0}});
  const Plan plan = core.plan(Ego{7.75, -0.29, 0.0}, {Obstacle{8.12, 8.62, -0.116, 0.382}});
  EXPECT_FALSE(plan.blocked);
}

TEST(LatticeCore, DetectsOpponentAheadOnThePath)
{
  auto core = makeCore();
  const Ego ego{5.0, 0.0, 0.0};
  core.plan(ego, {});
  EXPECT_TRUE(core.opponentAhead(ego, Obstacle{8.0, 8.5, -0.15, 0.15}));    // 같은 차선 3 m 앞
  EXPECT_FALSE(core.opponentAhead(ego, Obstacle{8.0, 8.5, 0.5, 0.8}));      // 옆 차선
  EXPECT_FALSE(core.opponentAhead(ego, Obstacle{14.0, 14.5, -0.15, 0.15})); // 너무 멀다
  EXPECT_FALSE(core.opponentAhead(ego, Obstacle{3.0, 3.5, -0.15, 0.15}));   // 뒤
  // 결승선을 넘어 앞에 있는 상대차
  const Ego late{kLength - 1.0, 0.0, 0.0};
  core.plan(late, {});
  EXPECT_TRUE(core.opponentAhead(late, Obstacle{1.0, 1.5, -0.15, 0.15}));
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
