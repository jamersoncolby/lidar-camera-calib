#pragma once

// KITTI raw-data readers. All file I/O for this repo lives in apps/, never in calib_core.
// Formats follow the KITTI raw devkit readme (devkit_raw_data.zip, readme.txt).

#include <Eigen/Geometry>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "calib_core/deskew.hpp"

namespace kitti {

// Timestamp file: one "YYYY-MM-DD HH:MM:SS.nnnnnnnnn" per line -> seconds since midnight.
// (All 2011_09_26 drives are within one day, so seconds since midnight is unambiguous.)
std::optional<std::vector<double>> LoadTimestamps(const std::string& path);

// Velodyne scan (.bin): float32 x, y, z, reflectance per point, metres, LiDAR frame.
// timestamp_sec is left at 0; ComputePointTimes fills it in.
std::optional<std::vector<calib_core::LidarPoint>> LoadVelodyneScan(const std::string& path);

// First six of the 30 OXTS values per frame.
struct OxtsPacket {
  double lat_deg{0.0};
  double lon_deg{0.0};
  double alt_m{0.0};
  double roll_rad{0.0};
  double pitch_rad{0.0};
  double yaw_rad{0.0};
};
std::optional<OxtsPacket> LoadOxtsPacket(const std::string& path);

// Port of the devkit's convertOxtsToPose.m: Mercator x/y from lat/lon (scale from the first
// latitude), z = altitude, R = Rz(yaw) * Ry(pitch) * Rx(roll). Returns T_world_body per packet,
// where world = the body frame of the first packet (so the first pose is the identity).
std::vector<Eigen::Isometry3d> OxtsToPoses(const std::vector<OxtsPacket>& packets);

// Rigid calibration file with lines "R: <9 values, row-major>" and "T: <3 values>".
// calib_imu_to_velo.txt maps IMU points into the Velodyne frame, i.e. it is T_velo_imu.
std::optional<Eigen::Isometry3d> LoadRigidCalib(const std::string& path);

// Inverse of a rigid transform: rotation R^T, translation -R^T t (no general matrix inverse).
Eigen::Isometry3d RigidInverse(const Eigen::Isometry3d& T_a_b);

// KITTI frame file name, e.g. FrameFileName(5, ".bin") -> "0000000005.bin".
std::string FrameFileName(std::size_t index, const std::string& extension);

}  // namespace kitti
