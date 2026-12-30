#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "obstacle_detector/wall_distance_filter.hpp"

namespace obstacle_detector
{
namespace
{

// 40x40 grid @ 0.1 m, origin (0,0) -> 4 m x 4 m world.
//   - wall: horizontal row gy=10, gx=5..34  (3.0 m long straight line -> WALL)
//   - blob: 3x3 block gx=18..20, gy=25..27  (compact, non-linear -> NOT wall)
//   - stub: 2 cells gx=35..36, gy=30        (linear but shorter than 1.0 m -> NOT wall)
nav_msgs::msg::OccupancyGrid makeMap()
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.resolution = 0.1F;
    map.info.width = 40;
    map.info.height = 40;
    map.info.origin.position.x = 0.0;
    map.info.origin.position.y = 0.0;
    map.data.assign(40U * 40U, 0);
    auto set = [&map](int gx, int gy) {
        map.data[static_cast<std::size_t>(gy) * 40U + static_cast<std::size_t>(gx)] = 100;
    };
    for (int gx = 5; gx <= 34; ++gx)
    {
        set(gx, 10);
    }
    for (int gx = 18; gx <= 20; ++gx)
    {
        for (int gy = 25; gy <= 27; ++gy)
        {
            set(gx, gy);
        }
    }
    set(35, 30);
    set(36, 30);
    return map;
}

WallDistanceFilter::Params testParams()
{
    WallDistanceFilter::Params params;
    params.occupied_thresh = 50;
    params.min_length_m = 1.0;
    return params;
}

TEST(WallDistanceFilter, KeepsLongLinearComponentAsWall)
{
    WallDistanceFilter filter;
    filter.buildFromMap(makeMap(), testParams());
    ASSERT_TRUE(filter.active());

    // A point on the wall row itself is wall structure.
    EXPECT_DOUBLE_EQ(filter.distanceToWall(1.05, 1.05), 0.0);
    EXPECT_TRUE(filter.isWallPoint(1.05, 1.05, 0.2));
    // The full 3.0 m span is covered, including both ends.
    EXPECT_TRUE(filter.isWallPoint(0.55, 1.05, 0.2));   // gx=5 end
    EXPECT_TRUE(filter.isWallPoint(3.45, 1.05, 0.2));   // gx=34 end
}

TEST(WallDistanceFilter, RejectsCompactBlobAndShortStub)
{
    WallDistanceFilter filter;
    filter.buildFromMap(makeMap(), testParams());
    ASSERT_TRUE(filter.active());

    // The 3x3 blob is only 0.3 m across, far below wall_min_length_m: nearby points stay
    // obstacle candidates. (이것이 게이트의 원래 의도이며, 선형성 제거 후에도 유지된다.)
    EXPECT_FALSE(filter.isWallPoint(1.95, 2.65, 0.2));  // blob centre
    EXPECT_FALSE(filter.isWallPoint(1.95, 2.45, 0.2));  // directly against the blob
    // The 2-cell stub is far below wall_min_length_m.
    EXPECT_FALSE(filter.isWallPoint(3.55, 3.05, 0.2));
    EXPECT_FALSE(filter.isWallPoint(3.65, 3.05, 0.2));
}

// 🔴 2026-08-16 회귀. 트랙 경계는 닫힌 고리이고 등방적이라 PCA 선형성 검사를 통과할 수
// 없다. 종전 게이트는 그것을 요구했고, 실측 맵에서 점유 셀의 87%를 가진 바깥 경계 성분이
// ratio 1.85로 탈락해 트랙 벽의 87%가 필터에 존재하지 않았다. 그 결과 헤어핀에서 벽이 매
// 랩 장애물 3개로 잡혔고, 유령 위치에서 "벽으로 인정된 셀"까지 2.4~2.7 m나 떨어져 있었다.
TEST(WallDistanceFilter, ClosedLoopTrackBoundaryIsWall)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.resolution = 0.1F;
    map.info.width = 40;
    map.info.height = 40;
    map.data.assign(40U * 40U, 0);
    auto set = [&map](int gx, int gy) {
        map.data[static_cast<std::size_t>(gy) * 40U + static_cast<std::size_t>(gx)] = 100;
    };
    // 닫힌 사각 고리 (트랙 바깥 경계의 축약판): 5..34 x 5..34 의 테두리.
    for (int g = 5; g <= 34; ++g)
    {
        set(g, 5);
        set(g, 34);
        set(5, g);
        set(34, g);
    }
    WallDistanceFilter filter;
    filter.buildFromMap(map, testParams());
    ASSERT_TRUE(filter.active());

    // 고리는 등방적이다 — 이 성분의 PCA 고유값비는 1에 가깝다. 그럼에도 벽이어야 한다.
    EXPECT_DOUBLE_EQ(filter.distanceToWall(0.55, 0.55), 0.0) << "고리 모서리가 벽이 아니다";
    EXPECT_TRUE(filter.isWallPoint(1.95, 0.55, 0.2)) << "고리 아래변이 벽이 아니다";
    EXPECT_TRUE(filter.isWallPoint(1.95, 3.45, 0.2)) << "고리 위변이 벽이 아니다";
    EXPECT_TRUE(filter.isWallPoint(0.55, 1.95, 0.2)) << "고리 왼변이 벽이 아니다";
    EXPECT_TRUE(filter.isWallPoint(3.45, 1.95, 0.2)) << "고리 오른변이 벽이 아니다";
    // 고리 안쪽 트랙 한복판은 벽이 아니다 (거리 변환이 살아 있는지 확인).
    EXPECT_FALSE(filter.isWallPoint(1.95, 1.95, 0.2));
}

TEST(WallDistanceFilter, DistanceTransformValuesAreGridExact)
{
    WallDistanceFilter filter;
    filter.buildFromMap(makeMap(), testParams());
    ASSERT_TRUE(filter.active());

    // Orthogonally adjacent cell: one resolution step.
    EXPECT_NEAR(filter.distanceToWall(1.05, 1.15), 0.1, 1.0e-6);
    // Diagonally adjacent to the wall end cell (5,10): sqrt(2) * resolution.
    EXPECT_NEAR(filter.distanceToWall(0.45, 1.15), 0.1 * std::sqrt(2.0), 1.0e-6);
    // Two cells away orthogonally.
    EXPECT_NEAR(filter.distanceToWall(1.05, 1.25), 0.2, 1.0e-6);
}

TEST(WallDistanceFilter, ClassifiesPointsWithinAssociationDistance)
{
    WallDistanceFilter filter;
    filter.buildFromMap(makeMap(), testParams());
    ASSERT_TRUE(filter.active());

    // Within 0.2 m of the wall -> Layer 1 structure, dropped.
    EXPECT_TRUE(filter.isWallPoint(1.05, 1.14, 0.2));   // cell dist 0.1
    EXPECT_TRUE(filter.isWallPoint(0.45, 1.15, 0.2));   // diagonal 0.141
    // At/beyond 0.2 m -> survives as an obstacle candidate.
    EXPECT_FALSE(filter.isWallPoint(1.05, 1.25, 0.2));  // cell dist exactly 0.2
    EXPECT_FALSE(filter.isWallPoint(1.05, 1.45, 0.2));  // 0.4 m away
    // A larger association distance reclaims the same points.
    EXPECT_TRUE(filter.isWallPoint(1.05, 1.25, 0.3));
}

TEST(WallDistanceFilter, InactiveOrOutOfBoundsIsNeverWall)
{
    WallDistanceFilter empty_filter;
    EXPECT_FALSE(empty_filter.active());
    EXPECT_FALSE(empty_filter.isWallPoint(1.0, 1.0, 0.2));
    EXPECT_DOUBLE_EQ(empty_filter.distanceToWall(1.0, 1.0), -1.0);

    WallDistanceFilter filter;
    filter.buildFromMap(makeMap(), testParams());
    ASSERT_TRUE(filter.active());
    EXPECT_FALSE(filter.isWallPoint(-0.5, 1.05, 0.2));  // outside the grid
    EXPECT_DOUBLE_EQ(filter.distanceToWall(-0.5, 1.05), -1.0);

    nav_msgs::msg::OccupancyGrid invalid;  // empty map -> filter stays inactive
    WallDistanceFilter invalid_filter;
    invalid_filter.buildFromMap(invalid, testParams());
    EXPECT_FALSE(invalid_filter.active());
}

// 6 m 앞까지 이어진 벽을 yaw가 2.6도 틀어진 자세로 본다 (2026-12-31 실차에서 나온 크기).
// 물체에 맞은 점이 섞여 있어도 바로잡아야 한다. 지도 해상도는 실차와 같은 2.5 cm.
TEST(WallDistanceFilter, AlignYawRemovesHeadingErrorDespiteObstaclePoints)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.resolution = 0.025F;
    map.info.width = 320;
    map.info.height = 160;
    map.data.assign(320U * 160U, 0);
    std::fill_n(map.data.begin() + 40 * 320, 320, 100);  // y = 1.0 m, 길이 8 m
    WallDistanceFilter filter;
    filter.buildFromMap(map, testParams());
    constexpr double kDeg = M_PI / 180.0;
    const double tx = 1.0;
    const double ty = 2.0;
    std::vector<std::pair<double, double>> points;  // 참 yaw = 0
    for (double x = 0.0; x < 6.0; x += 0.05)
    {
        points.emplace_back(x, 1.0125 - ty);
    }
    for (double x = 2.0; x < 2.5; x += 0.05)
    {
        points.emplace_back(x, 1.5 - ty);
    }
    for (const double error : {-2.6, 2.6})
    {
        EXPECT_NEAR(filter.alignYaw(points, tx, ty, error * kDeg, 4.0 * kDeg), 0.0, 0.4 * kDeg);
    }
    // 이미 맞으면 그대로, 범위 밖이면 믿지 않고 그대로, 끄면 그대로
    EXPECT_DOUBLE_EQ(filter.alignYaw(points, tx, ty, 0.0, 4.0 * kDeg), 0.0);
    EXPECT_DOUBLE_EQ(filter.alignYaw(points, tx, ty, 8.0 * kDeg, 4.0 * kDeg), 8.0 * kDeg);
    EXPECT_DOUBLE_EQ(filter.alignYaw(points, tx, ty, 2.6 * kDeg, 0.0), 2.6 * kDeg);
    EXPECT_DOUBLE_EQ(WallDistanceFilter().alignYaw(points, tx, ty, 0.1, 4.0 * kDeg), 0.1);
}

}  // namespace
}  // namespace obstacle_detector
