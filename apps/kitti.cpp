#include "kitti.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace kitti {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEarthRadiusM = 6378137.0;  // as in the devkit's latlonToMercator.m

}  // namespace

std::optional<std::vector<double>> LoadTimestamps(const std::string& path) {
  std::ifstream file(path);
  if (!file) {
    return std::nullopt;
  }
  std::vector<double> times;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    const std::size_t space = line.find(' ');
    if (space == std::string::npos) {
      return std::nullopt;
    }
    std::istringstream clock(line.substr(space + 1));  // "HH:MM:SS.nnnnnnnnn"
    int hours = 0;
    int minutes = 0;
    double seconds = 0.0;
    char colon1 = 0;
    char colon2 = 0;
    if (!(clock >> hours >> colon1 >> minutes >> colon2 >> seconds) || colon1 != ':' ||
        colon2 != ':') {
      return std::nullopt;
    }
    times.push_back(3600.0 * hours + 60.0 * minutes + seconds);
  }
  return times;
}

std::optional<std::vector<calib_core::LidarPoint>> LoadVelodyneScan(const std::string& path) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file) {
    return std::nullopt;
  }
  const std::streamsize bytes = file.tellg();
  constexpr std::streamsize kBytesPerPoint = 4 * static_cast<std::streamsize>(sizeof(float));
  if (bytes <= 0 || bytes % kBytesPerPoint != 0) {
    return std::nullopt;
  }
  std::vector<float> raw(static_cast<std::size_t>(bytes) / sizeof(float));
  file.seekg(0);
  if (!file.read(reinterpret_cast<char*>(raw.data()), bytes)) {
    return std::nullopt;
  }

  std::vector<calib_core::LidarPoint> points(raw.size() / 4);
  for (std::size_t i = 0; i < points.size(); ++i) {
    points[i].p_lidar =
        Eigen::Vector3d(static_cast<double>(raw[4 * i]), static_cast<double>(raw[4 * i + 1]),
                        static_cast<double>(raw[4 * i + 2]));
    points[i].reflectance = raw[4 * i + 3];
  }
  return points;
}

std::optional<OxtsPacket> LoadOxtsPacket(const std::string& path) {
  std::ifstream file(path);
  OxtsPacket packet;
  if (!(file >> packet.lat_deg >> packet.lon_deg >> packet.alt_m >> packet.roll_rad >>
        packet.pitch_rad >> packet.yaw_rad)) {
    return std::nullopt;
  }
  return packet;
}

std::vector<Eigen::Isometry3d> OxtsToPoses(const std::vector<OxtsPacket>& packets) {
  std::vector<Eigen::Isometry3d> poses;
  if (packets.empty()) {
    return poses;
  }
  poses.reserve(packets.size());
  const double scale = std::cos(packets.front().lat_deg * kPi / 180.0);

  Eigen::Isometry3d T_first_inv = Eigen::Isometry3d::Identity();
  for (std::size_t i = 0; i < packets.size(); ++i) {
    const OxtsPacket& o = packets[i];
    Eigen::Isometry3d T_mercator_body = Eigen::Isometry3d::Identity();
    T_mercator_body.translation() = Eigen::Vector3d(
        scale * o.lon_deg * kPi * kEarthRadiusM / 180.0,
        scale * kEarthRadiusM * std::log(std::tan((90.0 + o.lat_deg) * kPi / 360.0)), o.alt_m);
    T_mercator_body.linear() = (Eigen::AngleAxisd(o.yaw_rad, Eigen::Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(o.pitch_rad, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(o.roll_rad, Eigen::Vector3d::UnitX()))
                                   .toRotationMatrix();
    if (i == 0) {
      T_first_inv = RigidInverse(T_mercator_body);
    }
    poses.push_back(T_first_inv * T_mercator_body);  // T_world_body, world = first body frame
  }
  return poses;
}

std::optional<Eigen::Isometry3d> LoadRigidCalib(const std::string& path) {
  std::ifstream file(path);
  if (!file) {
    return std::nullopt;
  }
  Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  bool have_R = false;
  bool have_t = false;
  std::string line;
  while (std::getline(file, line)) {
    std::istringstream fields(line);
    std::string key;
    fields >> key;
    if (key == "R:") {
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          fields >> R(r, c);
        }
      }
      have_R = static_cast<bool>(fields);
    } else if (key == "T:") {
      fields >> t.x() >> t.y() >> t.z();
      have_t = static_cast<bool>(fields);
    }
  }
  if (!have_R || !have_t) {
    return std::nullopt;
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = R;
  T.translation() = t;
  return T;
}

Eigen::Isometry3d RigidInverse(const Eigen::Isometry3d& T_a_b) {
  Eigen::Isometry3d T_b_a = Eigen::Isometry3d::Identity();
  T_b_a.linear() = T_a_b.linear().transpose();
  T_b_a.translation() = -(T_b_a.linear() * T_a_b.translation());
  return T_b_a;
}

std::string FrameFileName(std::size_t index, const std::string& extension) {
  char name[32];
  std::snprintf(name, sizeof(name), "%010zu", index);
  return std::string(name) + extension;
}

}  // namespace kitti
