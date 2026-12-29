// Curvature-constrained raceline optimizer (`--optimizer feasible`).
#pragma once

#include <functional>
#include <vector>

#include <opencv2/core.hpp>

namespace otg {

struct FeasibleRacelineParams {
  double kappa_left = 0.0;     // steering limit for kappa > 0 [rad/m]
  double kappa_right = 0.0;    // steering limit for kappa < 0 [rad/m], positive value
  double max_kappa_rate = 0.0; // steering speed limit as |d kappa / d s| [rad/m^2]
  double min_clearance = 0.0;  // required distance from the path to the nearest wall [m]
  double length_weight = 0.0;  // lambda in  integral(kappa^2 ds) + lambda * length  [1/m^2]
};

struct FeasibleRacelineResult {
  std::vector<cv::Point2d> points_xy;
  bool feasible = false;  // every constraint holds within the solver tolerance
};

// Bends a closed path sideways and returns it with evenly spaced points. The steering angle and
// speed limits and the wall clearance are constraints (augmented Lagrangian), not soft costs.
// `clearance_at` returns the distance to the nearest wall in meters.
FeasibleRacelineResult optimize_feasible_raceline(
    const std::vector<cv::Point2d>& initial_xy,
    const std::function<double(const cv::Point2d&)>& clearance_at,
    const FeasibleRacelineParams& params);

}  // namespace otg
