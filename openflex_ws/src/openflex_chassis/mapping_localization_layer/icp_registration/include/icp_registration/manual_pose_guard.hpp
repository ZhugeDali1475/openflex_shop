#ifndef ICP_REGISTRATION_MANUAL_POSE_GUARD_HPP
#define ICP_REGISTRATION_MANUAL_POSE_GUARD_HPP

#include <cmath>

namespace icp::manual_pose_guard
{

struct PlanarPose
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct Result
{
  double position_error = 0.0;
  double yaw_error = 0.0;
  bool accepted = false;
};

inline Result evaluate(
  const PlanarPose & prior,
  const PlanarPose & candidate,
  double max_position_error,
  double max_yaw_error)
{
  Result result;
  result.position_error = std::hypot(
    candidate.x - prior.x, candidate.y - prior.y);
  result.yaw_error = std::abs(
    std::remainder(candidate.yaw - prior.yaw, 2.0 * M_PI));
  result.accepted = std::isfinite(result.position_error) &&
    std::isfinite(result.yaw_error) &&
    result.position_error <= max_position_error &&
    result.yaw_error <= max_yaw_error;
  return result;
}

}  // namespace icp::manual_pose_guard

#endif  // ICP_REGISTRATION_MANUAL_POSE_GUARD_HPP
