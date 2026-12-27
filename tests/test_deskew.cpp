#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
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

}  // namespace
}  // namespace calib_core
