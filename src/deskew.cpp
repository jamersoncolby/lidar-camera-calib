#include "calib_core/deskew.hpp"

#include <cmath>
#include <optional>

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

ekf_core::Status DeskewScan(const ekf_core::PoseHistory& history,
                            const Eigen::Isometry3d& T_body_lidar, double t_ref,
                            std::vector<LidarPoint>& points) {
  // --> step-1 <--  reference pose at t_ref
  /* guard ensures t_ref or any point time can be queried */
  const std::optional<ekf_core::StampedPose> ref = history.Query(t_ref);
  if (!ref) {
    return ekf_core::Status::kInvalidMeasurement;
  }
  const Eigen::Matrix3d R_world_body_ref = ref->q_world_body.toRotationMatrix();
  const Eigen::Vector3d p_world_body_ref = ref->p_world;

  // --> step-2 <--  pre-check pass (reads only, writes nothing)
  for (const LidarPoint& pt : points) {
    if (!std::isfinite(pt.timestamp_sec) || !history.Query(pt.timestamp_sec)) {
      return ekf_core::Status::kInvalidMeasurement;
    }
  }

  // --> step-3 <--  the LiDAR <-> body extrinsic, both directions, once, before the loop
  /* Pull out T_body_lidar rotation and translation */
  const Eigen::Matrix3d R_body_lidar = T_body_lidar.linear();
  const Eigen::Vector3d p_body_lidar = T_body_lidar.translation();

  /* Take inverse */
  const Eigen::Matrix3d R_lidar_body = R_body_lidar.transpose();
  const Eigen::Vector3d p_lidar_body = -R_lidar_body * p_body_lidar;

  // --> step-4 <--  transform pass, for (LidarPoint& pt : points):
  for (LidarPoint& pt : points) {
    const ekf_core::StampedPose pose_i = *history.Query(pt.timestamp_sec);
    const Eigen::Matrix3d R_world_body_i = pose_i.q_world_body.toRotationMatrix();
    const Eigen::Vector3d p_world_body_i = pose_i.p_world;
    const Eigen::Vector3d p_body = R_body_lidar * pt.p_lidar + p_body_lidar;
    const Eigen::Vector3d p_world = R_world_body_i * p_body + p_world_body_i;
    const Eigen::Vector3d p_body_ref = R_world_body_ref.transpose() * (p_world - p_world_body_ref);
    pt.p_lidar = R_lidar_body * p_body_ref + p_lidar_body;
    pt.timestamp_sec = t_ref;
  }

  // --> step-5 <--  return kOk
  return ekf_core::Status::kOk;
}

}  // namespace calib_core
