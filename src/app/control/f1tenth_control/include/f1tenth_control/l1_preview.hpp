#pragma once

#include <algorithm>
#include <cmath>

namespace f1tenth_control {

// L1 룩어헤드 축소가 시작되는 곡률과 최대가 되는 곡률 [1/m].
// 예견을 끈 기존 식(최근접점 곡률 0.3에서 시작해 1.3에서 최대)과 같은 값이다.
constexpr double kL1ShrinkStartKappa = 0.3;
constexpr double kL1ShrinkFullKappa = 1.3;

// 전방 dist[m]에 있는 곡률의 비중. 바로 앞은 1, 예견 거리 끝에서 0으로 선형 감소하므로
// 코너가 다가올수록 영향이 서서히 커진다.
inline double l1_preview_weight(double dist, double preview_dist) {
    if (preview_dist <= 0.0) return dist <= 0.0 ? 1.0 : 0.0;
    return std::clamp(1.0 - dist / preview_dist, 0.0, 1.0);
}

// 곡률 → L1에 곱할 배율 [1 - max_reduction, 1].
inline double l1_curvature_scale(double kappa, double max_reduction) {
    const double ratio = (std::abs(kappa) - kL1ShrinkStartKappa) /
                         (kL1ShrinkFullKappa - kL1ShrinkStartKappa);
    return 1.0 - max_reduction * std::clamp(ratio, 0.0, 1.0);
}

}  // namespace f1tenth_control
