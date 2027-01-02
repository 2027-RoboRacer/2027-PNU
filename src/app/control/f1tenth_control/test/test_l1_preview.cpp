#include <gtest/gtest.h>

#include "f1tenth_control/l1_preview.hpp"

using f1tenth_control::l1_curvature_scale;
using f1tenth_control::l1_preview_weight;

TEST(L1Preview, WeightGrowsAsCornerApproaches) {
    EXPECT_DOUBLE_EQ(l1_preview_weight(0.0, 4.0), 1.0);
    EXPECT_DOUBLE_EQ(l1_preview_weight(1.0, 4.0), 0.75);
    EXPECT_DOUBLE_EQ(l1_preview_weight(4.0, 4.0), 0.0);
    EXPECT_DOUBLE_EQ(l1_preview_weight(5.0, 4.0), 0.0);
}

TEST(L1Preview, StandstillLooksOnlyAtClosestPoint) {
    EXPECT_DOUBLE_EQ(l1_preview_weight(0.0, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(l1_preview_weight(0.1, 0.0), 0.0);
}

TEST(L1Preview, ScaleIsBoundedAndSymmetric) {
    EXPECT_DOUBLE_EQ(l1_curvature_scale(0.0, 0.4), 1.0);
    EXPECT_DOUBLE_EQ(l1_curvature_scale(0.3, 0.4), 1.0);
    EXPECT_NEAR(l1_curvature_scale(0.8, 0.4), 0.8, 1e-9);
    EXPECT_NEAR(l1_curvature_scale(-0.8, 0.4), 0.8, 1e-9);
    EXPECT_NEAR(l1_curvature_scale(5.0, 0.4), 0.6, 1e-9);
}
