#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "calib_core/deskew.hpp"

namespace calib_core {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1e-12;

// Scan that starts at t = 0 and ends at t = 0.1 s (KITTI-like 10 Hz sweep).
constexpr double kTStart = 0.0;
constexpr double kTEnd = 0.1;

LidarPoint MakePoint(double x, double y, double z = 0.0) {
  LidarPoint pt;
  pt.p_lidar = Eigen::Vector3d(x, y, z);
  pt.timestamp_sec = -1.0;  // sentinel: lets tests detect "was this point touched?"
  return pt;
}

// One point on each axis: +x, +y, -x, -y.
std::vector<LidarPoint> FourAxisPoints() {
  return {MakePoint(1.0, 0.0), MakePoint(0.0, 1.0), MakePoint(-1.0, 0.0), MakePoint(0.0, -1.0)};
}

// ---------------------------------------------------------------------------
// D2-1: ComputePointTimes
// ---------------------------------------------------------------------------

// Start at +x, spinning counter-clockwise: +x, +y, -x, -y are 0, 1/4, 1/2, 3/4 of the sweep.
// The -y point (atan2 = -pi/2) only lands at 3/4 if the angle is wrapped into [0, 2*pi).
TEST(ComputePointTimesTest, CounterClockwiseQuartersFromZeroStart) {
  std::vector<LidarPoint> points = FourAxisPoints();
  const SweepConfig sweep{0.0, /*clockwise=*/false};

  ASSERT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
  EXPECT_NEAR(points[0].timestamp_sec, 0.000, kTol);
  EXPECT_NEAR(points[1].timestamp_sec, 0.025, kTol);
  EXPECT_NEAR(points[2].timestamp_sec, 0.050, kTol);
  EXPECT_NEAR(points[3].timestamp_sec, 0.075, kTol);
}

// Clockwise reverses the order: after +x the sensor reaches -y first, then -x, then +y.
TEST(ComputePointTimesTest, ClockwiseReversesOrder) {
  std::vector<LidarPoint> points = FourAxisPoints();
  const SweepConfig sweep{0.0, /*clockwise=*/true};

  ASSERT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
  EXPECT_NEAR(points[0].timestamp_sec, 0.000, kTol);  // +x
  EXPECT_NEAR(points[3].timestamp_sec, 0.025, kTol);  // -y
  EXPECT_NEAR(points[2].timestamp_sec, 0.050, kTol);  // -x
  EXPECT_NEAR(points[1].timestamp_sec, 0.075, kTol);  // +y
}

// Sweep starting at +y (pi/2), counter-clockwise: +y, -x, -y, +x.
TEST(ComputePointTimesTest, HonoursNonZeroStartAzimuth) {
  std::vector<LidarPoint> points = FourAxisPoints();
  const SweepConfig sweep{kPi / 2.0, /*clockwise=*/false};

  ASSERT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
  EXPECT_NEAR(points[1].timestamp_sec, 0.000, kTol);  // +y
  EXPECT_NEAR(points[2].timestamp_sec, 0.025, kTol);  // -x
  EXPECT_NEAR(points[3].timestamp_sec, 0.050, kTol);  // -y
  EXPECT_NEAR(points[0].timestamp_sec, 0.075, kTol);  // +x
}

// Time comes from azimuth only: height (z) and range must not change it.
TEST(ComputePointTimesTest, IgnoresHeightAndRange) {
  std::vector<LidarPoint> points = {MakePoint(0.0, 1.0, 0.0), MakePoint(0.0, 25.0, -3.0)};
  const SweepConfig sweep{0.0, /*clockwise=*/false};

  ASSERT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
  EXPECT_NEAR(points[0].timestamp_sec, 0.025, kTol);
  EXPECT_NEAR(points[1].timestamp_sec, 0.025, kTol);
}

// Every time lands inside [t_start, t_end) for a dense ring of points.
TEST(ComputePointTimesTest, AllTimesInsideScanWindow) {
  std::vector<LidarPoint> points;
  points.reserve(360);
  for (int deg = 0; deg < 360; ++deg) {
    const double az = deg * kPi / 180.0;
    points.push_back(MakePoint(std::cos(az), std::sin(az)));
  }
  const SweepConfig sweep{0.3, /*clockwise=*/true};

  ASSERT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
  for (const LidarPoint& pt : points) {
    EXPECT_GE(pt.timestamp_sec, kTStart);
    EXPECT_LT(pt.timestamp_sec, kTEnd);
  }
}

// An empty scan is not an error: nothing to do.
TEST(ComputePointTimesTest, EmptyScanIsOk) {
  std::vector<LidarPoint> points;
  const SweepConfig sweep{};
  EXPECT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points), ekf_core::Status::kOk);
}

// Bad scan times are rejected and no point is touched.
TEST(ComputePointTimesTest, RejectsInvalidScanTimesWithoutTouchingPoints) {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  const SweepConfig sweep{};

  struct Case {
    double t_start;
    double t_end;
  };
  const Case cases[] = {
      {0.1, 0.1},   // zero-length sweep
      {0.1, 0.0},   // end before start
      {kNaN, 0.1},  // non-finite start
      {0.0, kInf},  // non-finite end
  };

  for (const Case& c : cases) {
    std::vector<LidarPoint> points = FourAxisPoints();
    EXPECT_EQ(ComputePointTimes(c.t_start, c.t_end, sweep, points),
              ekf_core::Status::kInvalidMeasurement)
        << "t_start=" << c.t_start << " t_end=" << c.t_end;
    for (const LidarPoint& pt : points) {
      EXPECT_EQ(pt.timestamp_sec, -1.0);
    }
  }
}

// One non-finite point rejects the whole scan, and the good points are not touched either.
TEST(ComputePointTimesTest, RejectsNonFinitePointWithoutTouchingOthers) {
  std::vector<LidarPoint> points = FourAxisPoints();
  points[2].p_lidar.x() = std::numeric_limits<double>::quiet_NaN();
  const SweepConfig sweep{};

  EXPECT_EQ(ComputePointTimes(kTStart, kTEnd, sweep, points),
            ekf_core::Status::kInvalidMeasurement);
  for (const LidarPoint& pt : points) {
    EXPECT_EQ(pt.timestamp_sec, -1.0);
  }
}

// ---------------------------------------------------------------------------
// D2-3: DeskewScan
// ---------------------------------------------------------------------------

// Synthetic trajectory: drive +x at kSpeed while yawing left at kYawRate, poses every 10 ms
// over [0, 0.2] s. Position is linear and yaw is linear in t about a fixed axis, so PoseHistory's
// lerp + slerp reproduce this trajectory exactly at any time in between.
constexpr double kSpeed = 15.0;   // m/s
constexpr double kYawRate = 0.5;  // rad/s
constexpr double kHistEnd = 0.2;  // s
constexpr double kDeskewTol = 1e-9;

Eigen::Isometry3d TrueWorldBody(double t) {
  Eigen::Isometry3d T_world_body = Eigen::Isometry3d::Identity();
  T_world_body.linear() =
      Eigen::AngleAxisd(kYawRate * t, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_world_body.translation() = Eigen::Vector3d(kSpeed * t, 0.0, 0.0);
  return T_world_body;
}

ekf_core::PoseHistory MakeMovingHistory() {
  ekf_core::PoseHistory history;
  for (int k = 0; k <= 20; ++k) {
    const double t = 0.01 * k;
    const Eigen::Isometry3d T_world_body = TrueWorldBody(t);
    ekf_core::StampedPose pose;
    pose.timestamp_sec = t;
    pose.p_world = T_world_body.translation();
    pose.q_world_body = Eigen::Quaterniond(T_world_body.linear());
    EXPECT_EQ(history.Push(pose), ekf_core::Status::kOk);
  }
  return history;
}

ekf_core::PoseHistory MakeStationaryHistory() {
  ekf_core::PoseHistory history;
  for (int k = 0; k <= 20; ++k) {
    ekf_core::StampedPose pose;  // identity orientation, origin
    pose.timestamp_sec = 0.01 * k;
    EXPECT_EQ(history.Push(pose), ekf_core::Status::kOk);
  }
  return history;
}

// A non-identity LiDAR mount: 0.8 m forward, 1.7 m up, yawed 5 degrees, so the test fails if
// DeskewScan ignores or mis-inverts T_body_lidar.
Eigen::Isometry3d MakeMount() {
  Eigen::Isometry3d T_body_lidar = Eigen::Isometry3d::Identity();
  T_body_lidar.linear() =
      Eigen::AngleAxisd(5.0 * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_body_lidar.translation() = Eigen::Vector3d(0.8, 0.0, 1.7);
  return T_body_lidar;
}

// Express a fixed world point in the LiDAR frame at time t (what the sensor would measure).
// Test-side ground truth only, so Isometry3d::inverse() (a rigid R^T, -R^T t inverse) is fine here.
Eigen::Vector3d WorldToLidar(const Eigen::Vector3d& p_world, double t,
                             const Eigen::Isometry3d& T_body_lidar) {
  return (TrueWorldBody(t) * T_body_lidar).inverse() * p_world;
}

// A stationary car with an identity mount: deskew must not move any point; times become t_ref.
TEST(DeskewScanTest, StationaryCarLeavesPointsUnchanged) {
  const ekf_core::PoseHistory history = MakeStationaryHistory();
  std::vector<LidarPoint> points = {MakePoint(5.0, 1.0, -1.0), MakePoint(-3.0, 4.0, 0.5)};
  points[0].timestamp_sec = 0.02;
  points[1].timestamp_sec = 0.09;
  const std::vector<LidarPoint> before = points;

  ASSERT_EQ(DeskewScan(history, Eigen::Isometry3d::Identity(), 0.1, points), ekf_core::Status::kOk);
  for (std::size_t i = 0; i < points.size(); ++i) {
    EXPECT_TRUE(points[i].p_lidar.isApprox(before[i].p_lidar, kDeskewTol));
    EXPECT_DOUBLE_EQ(points[i].timestamp_sec, 0.1);
  }
}

// Core test: a wall 20 m ahead, sampled while driving and turning. Each point is measured from the
// pose at its own time. After deskew, every point must equal the same wall point seen from the
// t_ref pose. Also checks the raw scan really was skewed, so the test cannot pass trivially.
TEST(DeskewScanTest, MovesEveryPointToTheReferencePose) {
  const ekf_core::PoseHistory history = MakeMovingHistory();
  const Eigen::Isometry3d T_body_lidar = MakeMount();
  const double t_ref = 0.1;

  std::vector<Eigen::Vector3d> wall_world;
  std::vector<LidarPoint> points;
  for (int k = 0; k <= 10; ++k) {
    const Eigen::Vector3d p_world(20.0, -5.0 + k, 1.0);  // wall at x = 20 m, y from -5 to +5
    const double t_i = 0.01 * k;                         // measured at 0.00 .. 0.10 s
    LidarPoint pt;
    pt.p_lidar = WorldToLidar(p_world, t_i, T_body_lidar);
    pt.timestamp_sec = t_i;
    points.push_back(pt);
    wall_world.push_back(p_world);
  }

  double max_raw_error = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector3d expected = WorldToLidar(wall_world[i], t_ref, T_body_lidar);
    max_raw_error = std::max(max_raw_error, (points[i].p_lidar - expected).norm());
  }
  EXPECT_GT(max_raw_error, 1.0) << "raw scan should be skewed by > 1 m (car moves 1.5 m)";

  ASSERT_EQ(DeskewScan(history, T_body_lidar, t_ref, points), ekf_core::Status::kOk);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Eigen::Vector3d expected = WorldToLidar(wall_world[i], t_ref, T_body_lidar);
    EXPECT_NEAR((points[i].p_lidar - expected).norm(), 0.0, kDeskewTol) << "point " << i;
    EXPECT_DOUBLE_EQ(points[i].timestamp_sec, t_ref);
  }
}

// A point measured exactly at t_ref is already in the right frame and must not move.
TEST(DeskewScanTest, PointAtReferenceTimeDoesNotMove) {
  const ekf_core::PoseHistory history = MakeMovingHistory();
  const Eigen::Isometry3d T_body_lidar = MakeMount();
  std::vector<LidarPoint> points = {MakePoint(10.0, -2.0, 0.3)};
  points[0].timestamp_sec = 0.1;
  const Eigen::Vector3d before = points[0].p_lidar;

  ASSERT_EQ(DeskewScan(history, T_body_lidar, 0.1, points), ekf_core::Status::kOk);
  EXPECT_TRUE(points[0].p_lidar.isApprox(before, kDeskewTol));
}

// An empty scan is fine as long as t_ref itself is valid.
TEST(DeskewScanTest, EmptyScanIsOk) {
  const ekf_core::PoseHistory history = MakeMovingHistory();
  std::vector<LidarPoint> points;
  EXPECT_EQ(DeskewScan(history, Eigen::Isometry3d::Identity(), 0.1, points), ekf_core::Status::kOk);
}

// Helper for the rejection tests: points with valid times, so only the case under test is bad.
std::vector<LidarPoint> ValidTimedPoints() {
  std::vector<LidarPoint> points = FourAxisPoints();
  for (std::size_t i = 0; i < points.size(); ++i) {
    points[i].timestamp_sec = 0.02 * static_cast<double>(i + 1);
  }
  return points;
}

void ExpectUntouched(const std::vector<LidarPoint>& points, const std::vector<LidarPoint>& before) {
  ASSERT_EQ(points.size(), before.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    EXPECT_EQ(points[i].p_lidar, before[i].p_lidar) << "point " << i;
    // NaN != NaN by IEEE 754 (MATLAB too), so "unchanged NaN" needs its own check.
    if (std::isnan(before[i].timestamp_sec)) {
      EXPECT_TRUE(std::isnan(points[i].timestamp_sec)) << "point " << i;
    } else {
      EXPECT_EQ(points[i].timestamp_sec, before[i].timestamp_sec) << "point " << i;
    }
  }
}

// t_ref outside the pose history (before, after, NaN) is rejected; no point changes.
TEST(DeskewScanTest, RejectsReferenceTimeOutsideHistory) {
  const ekf_core::PoseHistory history = MakeMovingHistory();
  const double bad_t_refs[] = {-0.01, kHistEnd + 0.01, std::numeric_limits<double>::quiet_NaN()};

  for (const double t_ref : bad_t_refs) {
    std::vector<LidarPoint> points = ValidTimedPoints();
    const std::vector<LidarPoint> before = points;
    EXPECT_EQ(DeskewScan(history, Eigen::Isometry3d::Identity(), t_ref, points),
              ekf_core::Status::kInvalidMeasurement)
        << "t_ref=" << t_ref;
    ExpectUntouched(points, before);
  }
}

// One point whose time is outside the history (or NaN) rejects the whole scan, and the valid
// points before it are not touched either (the pre-check pass must run before any write).
TEST(DeskewScanTest, RejectsBadPointTimeWithoutTouchingOthers) {
  const ekf_core::PoseHistory history = MakeMovingHistory();
  const double bad_times[] = {kHistEnd + 0.5, -1.0, std::numeric_limits<double>::quiet_NaN()};

  for (const double bad_t : bad_times) {
    std::vector<LidarPoint> points = ValidTimedPoints();
    points.back().timestamp_sec = bad_t;  // last point is bad: earlier ones would be written first
    const std::vector<LidarPoint> before = points;
    EXPECT_EQ(DeskewScan(history, Eigen::Isometry3d::Identity(), 0.1, points),
              ekf_core::Status::kInvalidMeasurement)
        << "bad point time=" << bad_t;
    ExpectUntouched(points, before);
  }
}

// No poses at all: nothing can be queried.
TEST(DeskewScanTest, RejectsEmptyHistory) {
  const ekf_core::PoseHistory history;
  std::vector<LidarPoint> points = ValidTimedPoints();
  const std::vector<LidarPoint> before = points;
  EXPECT_EQ(DeskewScan(history, Eigen::Isometry3d::Identity(), 0.1, points),
            ekf_core::Status::kInvalidMeasurement);
  ExpectUntouched(points, before);
}

}  // namespace
}  // namespace calib_core
