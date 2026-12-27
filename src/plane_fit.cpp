#include "calib_core/plane_fit.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>

namespace calib_core {

ekf_core::Status FitPlane(const std::vector<Eigen::Vector3d>& points, PlaneFit& out) {
  // MATLAB analogy for the whole function:
  //   c = mean(P, 2);  Q = P - c;  C = (Q*Q')/N;  [V, D] = eig(C);  n = V(:, 1);
  //   rms = sqrt(mean((n' * Q).^2));

  // Step 1: guards, all before `out` is written (bad input never corrupts state).
  if (points.size() < 3) {
    return ekf_core::Status::kInvalidMeasurement;
  }
  for (const Eigen::Vector3d& p : points) {
    if (!p.allFinite()) {
      return ekf_core::Status::kInvalidMeasurement;
    }
  }
  const double n = static_cast<double>(points.size());

  // Step 2: centroid = mean of the points.
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const Eigen::Vector3d& p : points) {
    centroid += p;
  }
  centroid /= n;

  // Step 3: 3x3 covariance of the centred points (sum of outer products q * q^T, over N).
  // Centring first keeps it accurate far from the origin.
  Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
  for (const Eigen::Vector3d& p : points) {
    const Eigen::Vector3d q = p - centroid;
    C += q * q.transpose();
  }
  C /= n;

  // Step 4: symmetric eigen-decomposition; eigenvalues come back sorted ascending.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(C);
  if (solver.info() != Eigen::Success) {
    return ekf_core::Status::kNumericalInstability;
  }
  const Eigen::Vector3d& lambda = solver.eigenvalues();  // lambda(0) <= lambda(1) <= lambda(2)
  // Degenerate: all points identical (no spread at all) or on a line (two ~zero eigenvalues).
  if (lambda(2) <= 0.0 || lambda(1) <= 1e-12 * lambda(2)) {
    return ekf_core::Status::kNumericalInstability;
  }
  const Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();

  // Step 5: RMS point-to-plane distance (equals sqrt(lambda(0)) up to rounding).
  double sum_sq = 0.0;
  for (const Eigen::Vector3d& p : points) {
    const double d = normal.dot(p - centroid);
    sum_sq += d * d;
  }

  // Step 6: write the result only after every check has passed.
  out.normal = normal;
  out.centroid = centroid;
  out.rms_residual = std::sqrt(sum_sq / n);
  return ekf_core::Status::kOk;
}

}  // namespace calib_core
