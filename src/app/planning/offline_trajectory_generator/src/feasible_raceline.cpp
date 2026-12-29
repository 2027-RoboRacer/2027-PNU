#include "feasible_raceline.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

namespace otg {

namespace {

// Solver internals: convergence settings, not driving parameters.
constexpr int kMaxOuterIterations = 150;
constexpr int kMaxInnerIterations = 20;
constexpr int kPoints = 4;       // points touched by one residual block: i-1, i, i+1, i+2
constexpr int kConstraints = 5;
constexpr int kResiduals = 3 + kConstraints;
constexpr double kSettledDistance = 2e-3;  // [m]
constexpr double kTolerance = 1e-3;  // curvature [rad/m] and clearance [m]

using Stencil = std::array<cv::Point2d, kPoints>;
using Constraints = std::array<double, kConstraints>;
using Residuals = std::array<double, kResiduals>;

constexpr Constraints kInitialPenalty{1.0, 1.0, 100.0, 1.0, 1.0};
constexpr double kMaxPenaltyGrowth = 1e3;
constexpr double kMinSpacing = 0.7;         // re-space the points when a gap leaves this
constexpr double kMaxSpacing = 1.4;         // range, relative to the mean spacing
constexpr double kDiffStep = 1e-6;          // central difference step [m]

double distance(const cv::Point2d& a, const cv::Point2d& b) {
  return std::hypot(b.x - a.x, b.y - a.y);
}

// Turning angle per meter. The circumcircle formula of headings_and_curvature() is proportional to
// sin(angle), so it reads a 180 degree cusp as straight and the optimizer would exploit that. For
// ordinary bends the two agree and this one is slightly larger, i.e. conservative.
double curvature(const cv::Point2d& prev, const cv::Point2d& cur, const cv::Point2d& next) {
  const cv::Point2d in = cur - prev, out = next - cur;
  const double angle = std::atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y);
  return 2.0 * angle / std::max(distance(prev, cur) + distance(cur, next), 1e-12);
}

// The problem is a sparse nonlinear least squares: every residual touches at most four
// neighbouring points, so Levenberg-Marquardt solves one banded system per iteration.
class Problem {
 public:
  Problem(const std::vector<cv::Point2d>& initial,
          const std::function<double(const cv::Point2d&)>& clearance_at,
          const FeasibleRacelineParams& params)
      : clearance_at_(clearance_at), params_(params), n_(static_cast<int>(initial.size())),
        multipliers_(kConstraints * n_, 0.0) {
    set_step(initial);
  }

  // Spaces the points evenly again. The multipliers belong to places on the track, not to
  // indices, so they are carried over to the new points.
  void respace_if_uneven(std::vector<cv::Point2d>& points) {
    set_step(points);
    if (evenly_spaced(points)) return;
    std::vector<cv::Point2d> new_points(n_);
    std::vector<double> new_multipliers(multipliers_.size());
    int segment = 0;
    double start = 0.0, length = distance(points[0], points[1]);
    for (int k = 0; k < n_; ++k) {
      const double target = step_ * k;
      while (segment < n_ - 1 && start + length < target) {
        start += length;
        ++segment;
        length = distance(points[segment], points[(segment + 1) % n_]);
      }
      const double t = std::clamp((target - start) / std::max(length, 1e-12), 0.0, 1.0);
      // Catmull-Rom
      const Stencil p = stencil(points, segment);
      new_points[k] = 0.5 * (2.0 * p[1] + (p[2] - p[0]) * t +
                             (2.0 * p[0] - 5.0 * p[1] + 4.0 * p[2] - p[3]) * (t * t) +
                             (3.0 * p[1] - p[0] - 3.0 * p[2] + p[3]) * (t * t * t));
      for (int c = 0; c < kConstraints; ++c) {
        new_multipliers[kConstraints * k + c] =
            (1.0 - t) * multipliers_[kConstraints * segment + c] +
            t * multipliers_[kConstraints * ((segment + 1) % n_) + c];
      }
    }
    points = std::move(new_points);
    multipliers_ = std::move(new_multipliers);
    set_step(points);
  }

  bool evenly_spaced(const std::vector<cv::Point2d>& points) const {
    for (int i = 0; i < n_; ++i) {
      const double gap = distance(points[i], points[(i + 1) % n_]);
      if (gap < kMinSpacing * step_ || gap > kMaxSpacing * step_) return false;
    }
    return true;
  }

  void set_step(const std::vector<cv::Point2d>& points) {
    step_ = 0.0;
    for (int i = 0; i < n_; ++i) step_ += distance(points[i], points[(i + 1) % n_]) / n_;
  }

  // Constraints g <= 0 at point i: left/right steering angle, wall clearance, steering speed.
  Constraints constraints(const Stencil& p) const {
    const double kappa = curvature(p[0], p[1], p[2]);
    const double change = curvature(p[1], p[2], p[3]) - kappa;
    const double max_change = params_.max_kappa_rate * distance(p[1], p[2]);
    return {kappa - params_.kappa_left, -kappa - params_.kappa_right,
            params_.min_clearance - clearance_at_(p[1]), change - max_change, -change - max_change};
  }

  Residuals residuals(int i, const Stencil& p) const {
    Residuals r{};
    const double length_scale = std::sqrt(params_.length_weight / step_);
    r[0] = std::sqrt(step_) * curvature(p[0], p[1], p[2]);
    r[1] = length_scale * (p[2].x - p[1].x);
    r[2] = length_scale * (p[2].y - p[1].y);
    const auto g = constraints(p);
    for (int c = 0; c < kConstraints; ++c) {
      const double rho = penalty_[c];
      r[3 + c] = std::sqrt(rho) * std::max(g[c] + multipliers_[kConstraints * i + c] / rho, 0.0);
    }
    return r;
  }

  Stencil stencil(const std::vector<cv::Point2d>& p, int i) const {
    return {p[(i + n_ - 1) % n_], p[i], p[(i + 1) % n_], p[(i + 2) % n_]};
  }

  double cost(const std::vector<cv::Point2d>& points) const {
    double sum = 0.0;
    for (int i = 0; i < n_; ++i) {
      for (double r : residuals(i, stencil(points, i))) sum += r * r;
    }
    return sum;
  }

  // Each point has one degree of freedom, its offset along the normal of the CURRENT path.
  // Sliding along the path does not change its shape and only makes the system stiff.
  void minimize(std::vector<cv::Point2d>& points) {
    double current = cost(points);
    double damping = 1e-3;
    for (int iter = 0; iter < kMaxInnerIterations; ++iter) {
      const std::vector<cv::Point2d> normals = left_normals(points);
      std::vector<Eigen::Triplet<double>> entries;
      entries.reserve(n_ * kPoints * kPoints);
      Eigen::VectorXd gradient = Eigen::VectorXd::Zero(n_);
      for (int i = 0; i < n_; ++i) accumulate(points, normals, i, entries, gradient);
      Eigen::SparseMatrix<double> hessian(n_, n_);
      hessian.setFromTriplets(entries.begin(), entries.end());

      bool improved = false;
      double decrease = 0.0;
      while (damping < 1e10) {
        Eigen::SparseMatrix<double> damped = hessian;
        for (int k = 0; k < n_; ++k) damped.coeffRef(k, k) += damping;
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(damped);
        if (solver.info() == Eigen::Success) {
          const Eigen::VectorXd delta = solver.solve(-gradient);
          std::vector<cv::Point2d> trial = points;
          for (int i = 0; i < n_; ++i) trial[i] += normals[i] * delta[i];
          // Never move a point further than one spacing, so the path cannot jump over a wall.
          const double trial_cost =
              delta.lpNorm<Eigen::Infinity>() < step_ ? cost(trial) : current;
          if (trial_cost < current) {
            decrease = current - trial_cost;
            current = trial_cost;
            points = std::move(trial);
            damping = std::max(damping * 0.2, 1e-9);
            improved = true;
            break;
          }
        }
        damping *= 5.0;
      }
      // Uneven points distort the curvature: stop here, the caller re-spaces them.
      if (!improved || decrease < 1e-8 * current || !evenly_spaced(points)) break;
    }
  }

  // Updates multipliers and penalties; returns the worst constraint violation.
  double update_multipliers(const std::vector<cv::Point2d>& points) {
    Constraints worst;
    worst.fill(-1e9);
    for (int i = 0; i < n_; ++i) {
      const auto g = constraints(stencil(points, i));
      for (int c = 0; c < kConstraints; ++c) {
        worst[c] = std::max(worst[c], g[c]);
        double& multiplier = multipliers_[kConstraints * i + c];
        multiplier = std::max(multiplier + penalty_[c] * g[c], 0.0);
      }
    }
    for (int c = 0; c < kConstraints; ++c) {
      if (worst[c] > kTolerance && worst[c] > 0.7 * previous_worst_[c]) {
        penalty_[c] = std::min(penalty_[c] * 2.0, kMaxPenaltyGrowth * kInitialPenalty[c]);
      }
      previous_worst_[c] = worst[c];
    }
    return *std::max_element(worst.begin(), worst.end());
  }

 private:
  std::vector<cv::Point2d> left_normals(const std::vector<cv::Point2d>& points) const {
    std::vector<cv::Point2d> normals(n_);
    for (int i = 0; i < n_; ++i) {
      const cv::Point2d chord = points[(i + 1) % n_] - points[(i + n_ - 1) % n_];
      normals[i] = cv::Point2d(-chord.y, chord.x) / std::max(std::hypot(chord.x, chord.y), 1e-12);
    }
    return normals;
  }

  void accumulate(const std::vector<cv::Point2d>& points, const std::vector<cv::Point2d>& normals,
                  int i, std::vector<Eigen::Triplet<double>>& entries,
                  Eigen::VectorXd& gradient) const {
    const Stencil base = stencil(points, i);
    const Residuals r = residuals(i, base);
    const std::array<int, kPoints> index{(i + n_ - 1) % n_, i, (i + 1) % n_, (i + 2) % n_};
    Eigen::Matrix<double, kResiduals, kPoints> jacobian;
    for (int v = 0; v < kPoints; ++v) {
      Stencil plus = base, minus = base;
      plus[v] += normals[index[v]] * kDiffStep;
      minus[v] -= normals[index[v]] * kDiffStep;
      const Residuals rp = residuals(i, plus), rm = residuals(i, minus);
      for (int k = 0; k < kResiduals; ++k) jacobian(k, v) = (rp[k] - rm[k]) / (2.0 * kDiffStep);
    }
    const Eigen::Map<const Eigen::Matrix<double, kResiduals, 1>> residual(r.data());
    const Eigen::Matrix<double, kPoints, kPoints> jtj = jacobian.transpose() * jacobian;
    const Eigen::Matrix<double, kPoints, 1> jtr = jacobian.transpose() * residual;
    for (int a = 0; a < kPoints; ++a) {
      gradient[index[a]] += jtr[a];
      for (int b = 0; b < kPoints; ++b) entries.emplace_back(index[a], index[b], jtj(a, b));
    }
  }

  const std::function<double(const cv::Point2d&)>& clearance_at_;
  FeasibleRacelineParams params_;
  int n_;
  double step_ = 0.0;
  std::vector<double> multipliers_;
  Constraints penalty_ = kInitialPenalty;
  Constraints previous_worst_{1e9, 1e9, 1e9, 1e9, 1e9};
};

}  // namespace

FeasibleRacelineResult optimize_feasible_raceline(
    const std::vector<cv::Point2d>& initial_xy,
    const std::function<double(const cv::Point2d&)>& clearance_at,
    const FeasibleRacelineParams& params) {
  Problem problem(initial_xy, clearance_at, params);
  FeasibleRacelineResult result;
  std::vector<cv::Point2d> points = initial_xy;
  for (int outer = 0; outer < kMaxOuterIterations; ++outer) {
    problem.respace_if_uneven(points);
    const std::vector<cv::Point2d> previous = points;
    problem.minimize(points);
    const bool feasible = problem.update_multipliers(points) <= kTolerance &&
                          problem.evenly_spaced(points);
    if (feasible) {
      result.points_xy = points;
      result.feasible = true;
    }
    // The first feasible iterate is usually not optimal yet: also wait until the path settles.
    double moved = 0.0;
    for (size_t i = 0; i < points.size(); ++i) {
      moved = std::max(moved, distance(previous[i], points[i]));
    }
    if (feasible && moved < kSettledDistance) break;
  }
  if (!result.feasible) result.points_xy = points;
  return result;
}

}  // namespace otg
