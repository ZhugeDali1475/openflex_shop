#include "icp_registration/manual_pose_guard.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{

using icp::manual_pose_guard::PlanarPose;
using icp::manual_pose_guard::evaluate;

TEST(ManualPoseGuard, AcceptsSmallRefinementWithinExplicitPrior)
{
  const auto result = evaluate(
    PlanarPose{0.13, 0.825, 0.0},
    PlanarPose{0.20, 0.76, 0.08}, 0.30, 0.25);

  EXPECT_TRUE(result.accepted);
  EXPECT_NEAR(result.position_error, std::hypot(0.07, -0.065), 1e-9);
  EXPECT_NEAR(result.yaw_error, 0.08, 1e-9);
}

TEST(ManualPoseGuard, RejectsAConvergedMatchOnAnotherAisle)
{
  const auto result = evaluate(
    PlanarPose{0.13, 0.825, 0.0},
    PlanarPose{-0.54, 1.79, -0.18}, 0.30, 0.25);

  EXPECT_FALSE(result.accepted);
  EXPECT_GT(result.position_error, 1.0);
}

TEST(ManualPoseGuard, RejectsYawOutsideExplicitPrior)
{
  const auto result = evaluate(
    PlanarPose{0.0, 0.0, M_PI - 0.02},
    PlanarPose{0.0, 0.0, -M_PI + 0.20}, 0.30, 0.10);

  EXPECT_FALSE(result.accepted);
  EXPECT_NEAR(result.yaw_error, 0.22, 1e-9);
}

TEST(ManualPoseGuard, RejectsNonFiniteCandidate)
{
  const auto result = evaluate(
    PlanarPose{},
    PlanarPose{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
    0.30, 0.25);

  EXPECT_FALSE(result.accepted);
}

}  // namespace
