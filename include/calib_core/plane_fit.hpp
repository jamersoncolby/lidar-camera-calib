#pragma once

#include <Eigen/Dense>
#include <vector>

#include "ekf_core/state_estimator.hpp"  // for Status

namespace calib_core {

// Result of a least-squares plane fit. The plane is { p : normal.dot(p - centroid) = 0 }.
struct PlaneFit {
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};  // unit length; sign is arbitrary
  Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
  double rms_residual{0.0};  // RMS point-to-plane distance (m): how "thick" the surface is
};

// D3-2: fit a plane to `points` (any frame; all points in the same frame).
//   centroid = mean of the points
//   C        = 3x3 covariance of (p - centroid)
//   normal   = eigenvector of C with the SMALLEST eigenvalue (direction of least spread)
//   rms      = sqrt(mean of (normal . (p - centroid))^2)
// Returns kInvalidMeasurement for < 3 points or any non-finite point, and kNumericalInstability
// if the points do not define a plane (all collinear or coincident). `out` unchanged on error.
[[nodiscard]] ekf_core::Status FitPlane(const std::vector<Eigen::Vector3d>& points, PlaneFit& out);

}  // namespace calib_core
