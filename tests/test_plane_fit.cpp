#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <limits>
#include <vector>

#include "calib_core/plane_fit.hpp"

namespace calib_core {
namespace {

constexpr double kTol = 1e-9;

// The normal's sign is arbitrary (n and -n describe the same plane), so compare |n . expected|.
void ExpectNormalParallel(const Eigen::Vector3d& normal, const Eigen::Vector3d& expected) {
  EXPECT_NEAR(normal.norm(), 1.0, kTol) << "normal must be unit length";
  EXPECT_NEAR(std::abs(normal.dot(expected.normalized())), 1.0, kTol)
      << "normal = " << normal.transpose();
}

// 5 x 5 grid on the plane spanned by unit vectors u, v through `origin`.
std::vector<Eigen::Vector3d> GridOnPlane(const Eigen::Vector3d& origin, const Eigen::Vector3d& u,
                                         const Eigen::Vector3d& v) {
  std::vector<Eigen::Vector3d> points;
  for (int i = -2; i <= 2; ++i) {
    for (int j = -2; j <= 2; ++j) {
      points.push_back(origin + 0.5 * i * u + 0.5 * j * v);
    }
  }
  return points;
}

// Sentinel fit: lets rejection tests detect whether `out` was written.
PlaneFit Sentinel() {
  PlaneFit fit;
  fit.normal = Eigen::Vector3d(9.0, 9.0, 9.0);
  fit.centroid = Eigen::Vector3d(9.0, 9.0, 9.0);
  fit.rms_residual = -1.0;
  return fit;
}

void ExpectUnchanged(const PlaneFit& fit) {
  EXPECT_EQ(fit.normal, Eigen::Vector3d(9.0, 9.0, 9.0));
  EXPECT_EQ(fit.centroid, Eigen::Vector3d(9.0, 9.0, 9.0));
  EXPECT_EQ(fit.rms_residual, -1.0);
}

// Flat horizontal patch at z = 2: normal is +/- z, centroid at the grid centre, zero thickness.
TEST(FitPlaneTest, HorizontalPlaneHasZeroResidual) {
  const std::vector<Eigen::Vector3d> points = GridOnPlane(
      Eigen::Vector3d(1.0, -3.0, 2.0), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY());
  PlaneFit fit;

  ASSERT_EQ(FitPlane(points, fit), ekf_core::Status::kOk);
  ExpectNormalParallel(fit.normal, Eigen::Vector3d::UnitZ());
  EXPECT_TRUE(fit.centroid.isApprox(Eigen::Vector3d(1.0, -3.0, 2.0), kTol));
  EXPECT_NEAR(fit.rms_residual, 0.0, kTol);
}

// A tilted plane with normal (1, 1, 1)/sqrt(3): the fit must recover that direction.
TEST(FitPlaneTest, TiltedPlaneRecoversNormal) {
  const Eigen::Vector3d n = Eigen::Vector3d(1.0, 1.0, 1.0).normalized();
  const Eigen::Vector3d u = Eigen::Vector3d(1.0, -1.0, 0.0).normalized();  // u, v orthogonal to n
  const Eigen::Vector3d v = n.cross(u);
  const std::vector<Eigen::Vector3d> points = GridOnPlane(Eigen::Vector3d(4.0, 0.0, -1.0), u, v);
  PlaneFit fit;

  ASSERT_EQ(FitPlane(points, fit), ekf_core::Status::kOk);
  ExpectNormalParallel(fit.normal, n);
  EXPECT_NEAR(fit.rms_residual, 0.0, kTol);
}

// A vertical wall (normal +/- x), the surface type the KITTI evaluation cares most about.
TEST(FitPlaneTest, VerticalWallRecoversNormal) {
  const std::vector<Eigen::Vector3d> points = GridOnPlane(
      Eigen::Vector3d(20.0, 0.0, 1.0), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ());
  PlaneFit fit;

  ASSERT_EQ(FitPlane(points, fit), ekf_core::Status::kOk);
  ExpectNormalParallel(fit.normal, Eigen::Vector3d::UnitX());
}

// Known thickness: a 4 x 4 grid on z = 0 with heights alternating +d / -d in a checkerboard.
// The checkerboard keeps the best-fit plane at exactly z = 0, so every point is d away: RMS = d.
TEST(FitPlaneTest, CheckerboardOffsetsGiveKnownRms) {
  const double d = 0.03;  // 3 cm, a realistic "smeared wall" thickness
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      const double z = ((i + j) % 2 == 0) ? d : -d;
      points.emplace_back(i - 1.5, j - 1.5, z);
    }
  }
  PlaneFit fit;

  ASSERT_EQ(FitPlane(points, fit), ekf_core::Status::kOk);
  ExpectNormalParallel(fit.normal, Eigen::Vector3d::UnitZ());
  EXPECT_NEAR(fit.rms_residual, d, kTol);
}

// Far from the origin (KITTI world coordinates can be hundreds of metres): subtracting the
// centroid before forming the covariance keeps the answer accurate.
TEST(FitPlaneTest, AccurateFarFromOrigin) {
  const std::vector<Eigen::Vector3d> points = GridOnPlane(
      Eigen::Vector3d(1.0e5, -2.0e5, 50.0), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ());
  PlaneFit fit;

  ASSERT_EQ(FitPlane(points, fit), ekf_core::Status::kOk);
  ExpectNormalParallel(fit.normal, Eigen::Vector3d::UnitY());
  EXPECT_NEAR(fit.rms_residual, 0.0, 1e-6);
}

// Fewer than 3 points cannot define a plane.
TEST(FitPlaneTest, RejectsFewerThanThreePoints) {
  const std::vector<std::vector<Eigen::Vector3d>> cases = {
      {},
      {Eigen::Vector3d(0.0, 0.0, 0.0)},
      {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)},
  };
  for (const std::vector<Eigen::Vector3d>& points : cases) {
    PlaneFit fit = Sentinel();
    EXPECT_EQ(FitPlane(points, fit), ekf_core::Status::kInvalidMeasurement)
        << points.size() << " points";
    ExpectUnchanged(fit);
  }
}

// One NaN or Inf point rejects the whole patch.
TEST(FitPlaneTest, RejectsNonFinitePoint) {
  const double bad_values[] = {std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()};
  for (const double bad : bad_values) {
    std::vector<Eigen::Vector3d> points =
        GridOnPlane(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY());
    points[7].z() = bad;
    PlaneFit fit = Sentinel();
    EXPECT_EQ(FitPlane(points, fit), ekf_core::Status::kInvalidMeasurement);
    ExpectUnchanged(fit);
  }
}

// Points on a line (or all identical) do not define a plane: infinitely many planes fit.
TEST(FitPlaneTest, RejectsCollinearAndCoincidentPoints) {
  std::vector<Eigen::Vector3d> collinear;
  for (int k = 0; k < 10; ++k) {
    collinear.emplace_back(1.0 + k, 2.0 + 2.0 * k, -0.5 * k);
  }
  const std::vector<Eigen::Vector3d> coincident(5, Eigen::Vector3d(3.0, 3.0, 3.0));

  const std::vector<Eigen::Vector3d>* const cases[] = {&collinear, &coincident};
  for (const std::vector<Eigen::Vector3d>* points : cases) {
    PlaneFit fit = Sentinel();
    EXPECT_EQ(FitPlane(*points, fit), ekf_core::Status::kNumericalInstability);
    ExpectUnchanged(fit);
  }
}

}  // namespace
}  // namespace calib_core
