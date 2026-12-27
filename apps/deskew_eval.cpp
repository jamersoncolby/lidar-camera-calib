// deskew_eval: does deskewing make real KITTI scans crisper? (W3-D3)
//
// Stacks N consecutive scans into the world frame several ways:
//   raw    : every point of a scan placed with ONE pose (the scan's mid time)
//   deskew : per-point times from azimuth (four candidate timing models: seam at 0 or pi,
//            counter-clockwise or clockwise), each point moved through its own pose
// Then cuts the stacked cloud into cubes, fits a plane in each cube with enough points, and
// reports the mean / median RMS point-to-plane residual. Smaller = thinner, crisper surfaces.
//
// Why four timing models: the devkit readme says the sensor "rotates in counter-clockwise
// direction" and each ring in the .bin files runs 0 -> 360 deg, which suggests "ccw from the
// front"; but the cameras fire when the laser faces forward and timestamps.txt is exactly mid
// sweep, which suggests the seam is behind. The data decides: the right model gives the
// smallest residual. (A Python prototype on drives 0001/0005 favoured "cw from behind" in 6/6
// windows, Dec 27 2026.)
//
// Usage: deskew_eval <drive_dir> <calib_dir> [first_scan=1] [num_scans=5] [voxel_m=0.5]
//   e.g. deskew_eval /data/kitti/2011_09_26/2011_09_26_drive_0005_sync /data/kitti/2011_09_26

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "calib_core/deskew.hpp"
#include "calib_core/plane_fit.hpp"
#include "ekf_core/pose_history.hpp"
#include "kitti.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinRangeM = 3.0;   // drop returns from the car itself
constexpr double kMaxRangeM = 40.0;  // far returns are sparse and noisy
constexpr std::size_t kMinPointsPerVoxel = 20;

// Field order: 8-byte members first, then the bools, so the struct has minimal padding
// (clang-analyzer-optin.performance.Padding).
struct Config {
  const char* name;
  double seam_rad;
  bool deskew;
  bool clockwise;
};

struct ResidualStats {
  std::size_t points{0};
  std::size_t voxels{0};
  double mean_rms_m{0.0};
  double median_rms_m{0.0};
};

using VoxelKey = std::array<std::int64_t, 3>;

ResidualStats VoxelResidual(const std::vector<Eigen::Vector3d>& cloud_world, double voxel_m) {
  std::map<VoxelKey, std::vector<Eigen::Vector3d>> voxels;
  for (const Eigen::Vector3d& p : cloud_world) {
    const VoxelKey key = {static_cast<std::int64_t>(std::floor(p.x() / voxel_m)),
                          static_cast<std::int64_t>(std::floor(p.y() / voxel_m)),
                          static_cast<std::int64_t>(std::floor(p.z() / voxel_m))};
    voxels[key].push_back(p);
  }

  std::vector<double> rms;
  for (const auto& entry : voxels) {
    if (entry.second.size() < kMinPointsPerVoxel) {
      continue;
    }
    calib_core::PlaneFit fit;
    if (calib_core::FitPlane(entry.second, fit) == ekf_core::Status::kOk) {
      rms.push_back(fit.rms_residual);
    }
  }

  ResidualStats stats;
  stats.points = cloud_world.size();
  stats.voxels = rms.size();
  if (!rms.empty()) {
    double sum = 0.0;
    for (const double r : rms) {
      sum += r;
    }
    stats.mean_rms_m = sum / static_cast<double>(rms.size());
    std::nth_element(rms.begin(), rms.begin() + static_cast<std::ptrdiff_t>(rms.size() / 2),
                     rms.end());
    stats.median_rms_m = rms[rms.size() / 2];
  }
  return stats;
}

Eigen::Isometry3d ToIsometry(const ekf_core::StampedPose& pose) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = pose.q_world_body.toRotationMatrix();
  T.translation() = pose.p_world;
  return T;
}

int Usage() {
  std::fprintf(stderr,
               "usage: deskew_eval <drive_dir> <calib_dir> [first_scan=1] [num_scans=5] "
               "[voxel_m=0.5]\n");
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    return Usage();
  }
  const std::string drive_dir = argv[1];
  const std::string calib_dir = argv[2];
  const std::size_t first_scan = argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 1;
  const std::size_t num_scans = argc > 4 ? std::strtoul(argv[4], nullptr, 10) : 5;
  const double voxel_m = argc > 5 ? std::strtod(argv[5], nullptr) : 0.5;
  if (num_scans == 0 || !(voxel_m > 0.0)) {
    return Usage();
  }

  // --- Poses: OXTS -> T_world_body -> PoseHistory ---------------------------------------
  const std::optional<std::vector<double>> oxts_times =
      kitti::LoadTimestamps(drive_dir + "/oxts/timestamps.txt");
  if (!oxts_times) {
    std::fprintf(stderr, "cannot read %s/oxts/timestamps.txt\n", drive_dir.c_str());
    return 1;
  }
  std::vector<kitti::OxtsPacket> packets;
  for (std::size_t i = 0; i < oxts_times->size(); ++i) {
    const std::string path = drive_dir + "/oxts/data/" + kitti::FrameFileName(i, ".txt");
    const std::optional<kitti::OxtsPacket> packet = kitti::LoadOxtsPacket(path);
    if (!packet) {
      std::fprintf(stderr, "cannot read %s\n", path.c_str());
      return 1;
    }
    packets.push_back(*packet);
  }
  const std::vector<Eigen::Isometry3d> poses = kitti::OxtsToPoses(packets);
  if (poses.size() > ekf_core::PoseHistory::kCapacity) {
    std::fprintf(stderr, "drive has %zu OXTS frames; PoseHistory holds %zu\n", poses.size(),
                 ekf_core::PoseHistory::kCapacity);
    return 1;
  }
  ekf_core::PoseHistory history;
  std::size_t skipped_poses = 0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    ekf_core::StampedPose pose;
    pose.timestamp_sec = (*oxts_times)[i];
    pose.p_world = poses[i].translation();
    pose.q_world_body = Eigen::Quaterniond(poses[i].linear()).normalized();
    if (history.Push(pose) != ekf_core::Status::kOk) {
      ++skipped_poses;  // duplicate or out-of-order OXTS timestamp
    }
  }

  // --- Calibration: calib_imu_to_velo is T_velo_imu = T_lidar_body; we need T_body_lidar ---
  const std::optional<Eigen::Isometry3d> T_lidar_body =
      kitti::LoadRigidCalib(calib_dir + "/calib_imu_to_velo.txt");
  if (!T_lidar_body) {
    std::fprintf(stderr, "cannot read %s/calib_imu_to_velo.txt\n", calib_dir.c_str());
    return 1;
  }
  const Eigen::Isometry3d T_body_lidar = kitti::RigidInverse(*T_lidar_body);

  // --- Scan times ------------------------------------------------------------------------
  const std::string velo_dir = drive_dir + "/velodyne_points";
  const std::optional<std::vector<double>> t_start =
      kitti::LoadTimestamps(velo_dir + "/timestamps_start.txt");
  const std::optional<std::vector<double>> t_end =
      kitti::LoadTimestamps(velo_dir + "/timestamps_end.txt");
  const std::optional<std::vector<double>> t_mid =
      kitti::LoadTimestamps(velo_dir + "/timestamps.txt");
  if (!t_start || !t_end || !t_mid || t_start->size() != t_end->size() ||
      t_start->size() != t_mid->size()) {
    std::fprintf(stderr, "cannot read Velodyne timestamps in %s\n", velo_dir.c_str());
    return 1;
  }

  // Use only scans whose whole sweep lies inside the pose history, so every config sees
  // exactly the same scans.
  std::vector<std::size_t> scans;
  for (std::size_t k = first_scan; k < t_start->size() && scans.size() < num_scans; ++k) {
    if (history.Query((*t_start)[k]) && history.Query((*t_end)[k])) {
      scans.push_back(k);
    }
  }
  if (scans.empty()) {
    std::fprintf(stderr, "no scans from index %zu lie inside the OXTS time range\n", first_scan);
    return 1;
  }

  std::printf("drive      : %s\n", drive_dir.c_str());
  std::printf("scans      : %zu (index %zu .. %zu), range %.0f-%.0f m, voxel %.2f m, >= %zu pts\n",
              scans.size(), scans.front(), scans.back(), kMinRangeM, kMaxRangeM, voxel_m,
              kMinPointsPerVoxel);
  std::printf("OXTS poses : %zu used, %zu skipped (bad timestamps)\n\n", history.size(),
              skipped_poses);

  const Config configs[] = {
      // name, seam_rad, deskew, clockwise
      {"raw (one pose per scan)", 0.0, false, false}, {"deskew ccw, seam front", 0.0, true, false},
      {"deskew ccw, seam back", kPi, true, false},    {"deskew cw,  seam front", 0.0, true, true},
      {"deskew cw,  seam back", kPi, true, true},
  };

  std::printf("%-26s %10s %8s %16s %18s\n", "config", "points", "voxels", "mean RMS [cm]",
              "median RMS [cm]");
  for (const Config& config : configs) {
    std::vector<Eigen::Vector3d> cloud_world;
    for (const std::size_t k : scans) {
      const std::string path = velo_dir + "/data/" + kitti::FrameFileName(k, ".bin");
      std::optional<std::vector<calib_core::LidarPoint>> scan = kitti::LoadVelodyneScan(path);
      if (!scan) {
        std::fprintf(stderr, "cannot read %s\n", path.c_str());
        return 1;
      }
      std::vector<calib_core::LidarPoint>& points = *scan;
      points.erase(std::remove_if(points.begin(), points.end(),
                                  [](const calib_core::LidarPoint& pt) {
                                    const double r = pt.p_lidar.norm();
                                    return r < kMinRangeM || r > kMaxRangeM;
                                  }),
                   points.end());

      const double t_ref = (*t_mid)[k];
      if (config.deskew) {
        const calib_core::SweepConfig sweep{config.seam_rad, config.clockwise};
        if (calib_core::ComputePointTimes((*t_start)[k], (*t_end)[k], sweep, points) !=
                ekf_core::Status::kOk ||
            calib_core::DeskewScan(history, T_body_lidar, t_ref, points) != ekf_core::Status::kOk) {
          std::fprintf(stderr, "deskew failed on scan %zu\n", k);
          return 1;
        }
      }

      // Both raw and deskewed points are now treated as measured at t_ref.
      const std::optional<ekf_core::StampedPose> pose_ref = history.Query(t_ref);
      if (!pose_ref) {
        std::fprintf(stderr, "no pose at mid time of scan %zu\n", k);
        return 1;
      }
      const Eigen::Isometry3d T_world_lidar = ToIsometry(*pose_ref) * T_body_lidar;
      for (const calib_core::LidarPoint& pt : points) {
        cloud_world.push_back(T_world_lidar * pt.p_lidar);
      }
    }

    const ResidualStats stats = VoxelResidual(cloud_world, voxel_m);
    std::printf("%-26s %10zu %8zu %16.2f %18.2f\n", config.name, stats.points, stats.voxels,
                100.0 * stats.mean_rms_m, 100.0 * stats.median_rms_m);
  }
  return 0;
}
