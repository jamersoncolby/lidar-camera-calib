#pragma once

#include <Eigen/Dense>
#include <vector>

#include "ekf_core/pose_history.hpp"     // for PoseHistory, StampedPose
#include "ekf_core/state_estimator.hpp"  // for Status

namespace calib_core {

// One LiDAR return. p_lidar is in the LiDAR frame at the instant the point was measured.
struct LidarPoint {
  Eigen::Vector3d p_lidar{Eigen::Vector3d::Zero()};
  float reflectance{0.0F};
  double timestamp_sec{0.0};  // filled in by ComputePointTimes
};

// Where the sweep starts and which way the sensor spins (KITTI values verified before W3-D3).
struct SweepConfig {
  double start_azimuth_rad{0.0};  // azimuth of the first point in the sweep, atan2(y, x)
  bool clockwise{true};           // spin direction seen from above (+z up)
};

// D2-1: estimate each point's timestamp from its azimuth.
// Fraction s in [0, 1) of the sweep completed -> timestamp_sec = t_start + s * (t_end - t_start).
// Returns kInvalidMeasurement for non-finite inputs or t_end <= t_start; points unchanged on error.
[[nodiscard]] ekf_core::Status ComputePointTimes(double t_start, double t_end,
                                                 const SweepConfig& sweep,
                                                 std::vector<LidarPoint>& points);

// D2-3: re-express every point in the LiDAR frame at time t_ref, in place.
// Poses in `history` are T_world_body; T_body_lidar maps LiDAR-frame points into the body frame.
// Returns kInvalidMeasurement if t_ref or any point time cannot be queried; points unchanged on
// error.
[[nodiscard]] ekf_core::Status DeskewScan(const ekf_core::PoseHistory& history,
                                          const Eigen::Isometry3d& T_body_lidar, double t_ref,
                                          std::vector<LidarPoint>& points);

}  // namespace calib_core
