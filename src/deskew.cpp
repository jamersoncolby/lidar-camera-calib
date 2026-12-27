#include "calib_core/deskew.hpp"

#include <cmath>

namespace calib_core {

constexpr double kTwoPi = 2.0 * 3.14159265358979323846;

ekf_core::Status ComputePointTimes(double t_start, double t_end, const SweepConfig& sweep,
                                   std::vector<LidarPoint>& points) {
  // --> step-1 <--  guards, all before any point is written (bad input never corrupts state)
  if (!std::isfinite(t_start) || !std::isfinite(t_end) || t_end <= t_start ||
      !std::isfinite(sweep.start_azimuth_rad)) {
    return ekf_core::Status::kInvalidMeasurement;
  }
  for (const LidarPoint& pt : points) {
    if (!pt.p_lidar.allFinite()) {
      return ekf_core::Status::kInvalidMeasurement;
    }
  }

  // Read once, outside the loop: these are the same for every point.
  const double start = sweep.start_azimuth_rad;
  const double scan_duration = t_end - t_start;

  for (LidarPoint& pt : points) {
    // --> step-2 <--  where the point is: azimuth in (-pi, pi], 0 = LiDAR +x
    const double az = std::atan2(pt.p_lidar.y(), pt.p_lidar.x());

    // --> step-3 <--  how far the head turned from the seam to reach it.
    // Clockwise (seen from above) means azimuth decreases over time, so flip the subtraction.
    const double raw = sweep.clockwise ? (start - az) : (az - start);
    // Wrap into [0, 2*pi). std::fmod keeps the sign of `raw` (unlike MATLAB mod), so fix negatives.
    double swept = std::fmod(raw, kTwoPi);
    if (swept < 0.0) {
      swept += kTwoPi;
    }
    // Rounding guard: a tiny negative (e.g. -1e-17) plus 2*pi rounds to exactly 2*pi in double,
    // which would give s = 1 and a time equal to t_end. That point is really at the seam (s = 0).
    if (swept >= kTwoPi) {
      swept = 0.0;
    }

    // --> step-4 <--  fraction of the sweep completed -> time
    const double s = swept / kTwoPi;
    pt.timestamp_sec = t_start + s * scan_duration;
  }
  return ekf_core::Status::kOk;
}

ekf_core::Status DeskewScan([[maybe_unused]] const ekf_core::PoseHistory& history,
                            [[maybe_unused]] const Eigen::Isometry3d& T_body_lidar,
                            [[maybe_unused]] double t_ref,
                            [[maybe_unused]] std::vector<LidarPoint>& points) {
  // --> step-1 <--  query the reference pose T_world_body(t_ref); reject if missing
  // --> step-2 <--  check EVERY point's time can be queried before changing any point
  //                 (bad input never corrupts state, same rule as ekf_core)
  // --> step-3 <--  for each point:
  //                   p_body  = T_body_lidar * p_lidar
  //                   p_world = R_world_body(t_i) * p_body + p_world_body(t_i)
  //                   p_body_ref = R_world_body(t_ref)^T * (p_world - p_world_body(t_ref))
  //                   p_lidar = T_body_lidar^-1 * p_body_ref   (no .inverse() on matrices:
  //                             Isometry3d has its own rigid inverse, or use R^T and -R^T t)
  //                   timestamp_sec = t_ref
  return ekf_core::Status::kInvalidMeasurement;  // TODO: replace stub
}

}  // namespace calib_core
