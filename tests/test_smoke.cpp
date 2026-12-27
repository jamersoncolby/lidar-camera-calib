#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>

#include "ekf_core/pose_history.hpp"

// W3-D1 smoke test: proves ekf_core v0.2.0 was fetched, compiled and linked.
// If this builds and passes, FetchContent plumbing is working.
TEST(EkfCoreLinkTest, PoseHistoryIsUsable) {
  ekf_core::PoseHistory history;
  EXPECT_EQ(history.kCapacity, 512U);

  ekf_core::StampedPose a;
  a.timestamp_sec = 0.0;
  a.p_world = Eigen::Vector3d(0.0, 0.0, 0.0);

  ekf_core::StampedPose b;
  b.timestamp_sec = 1.0;
  b.p_world = Eigen::Vector3d(2.0, 0.0, 0.0);

  ASSERT_EQ(history.Push(a), ekf_core::Status::kOk);
  ASSERT_EQ(history.Push(b), ekf_core::Status::kOk);

  const std::optional<ekf_core::StampedPose> mid = history.Query(0.5);
  ASSERT_TRUE(mid.has_value());
  EXPECT_NEAR(mid->p_world.x(), 1.0, 1e-12);
}
