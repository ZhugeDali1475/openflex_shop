#ifndef ICP_REGISTRATION_RECOVERY_GUARD_HPP
#define ICP_REGISTRATION_RECOVERY_GUARD_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>

namespace icp::recovery_guard
{

struct PlanarPose
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct GateResult
{
  PlanarPose predicted;
  double position_error = 0.0;
  double yaw_error = 0.0;
  bool accepted = false;
};

// Principal axis of a 2D point spread given the second moments of the aligned
// scan cloud (sxx, sxy, syy).  The returned direction is the axis of greatest
// variance: for a line-like (self-similar shelf) cloud this is the longitudinal
// aisle direction along which point-to-point 2D ICP translation is almost
// unconstrained.  ``anisotropy`` is lam_max/lam_min, so ~1 means an isotropic
// (well-constrained) spread and a large value means a degenerate line spread.
struct PrincipalAxis
{
  double dir_x = 1.0;
  double dir_y = 0.0;
  double anisotropy = 0.0;
};

inline PrincipalAxis principalAxis(double sxx, double sxy, double syy)
{
  PrincipalAxis result;
  const double trace = sxx + syy;
  const double det = sxx * syy - sxy * sxy;
  const double disc = std::sqrt(std::max(0.0, 0.25 * trace * trace - det));
  const double lam_max = 0.5 * trace + disc;
  const double lam_min = 0.5 * trace - disc;
  double dir_x = sxy;
  double dir_y = lam_max - sxx;
  double norm = std::hypot(dir_x, dir_y);
  if (norm < 1e-12) {
    dir_x = 1.0;
    dir_y = 0.0;
    norm = 1.0;
  }
  result.dir_x = dir_x / norm;
  result.dir_y = dir_y / norm;
  if (lam_min > 1e-12) {
    result.anisotropy = lam_max / lam_min;
  } else {
    result.anisotropy = std::numeric_limits<double>::infinity();
  }
  return result;
}

// Least-squares localizability of a planar pose (x, y, yaw) from the symmetric
// normal equations H = sum_i J_i^T J_i of the point-to-plane registration.
//
// The 2D point spread (see principalAxis) only reveals an elongated cloud; it
// misses the common aisle case where two parallel shelf faces bound the short
// axis (low anisotropy) while the along-aisle translation is still almost
// unconstrained.  The point-to-plane Hessian captures that: a flat face with
// horizontal normal n contributes J = [n_x, n_y, n_x * (-p_y) + n_y * p_x], so
// sliding along the face leaves the residual unchanged and produces a near-zero
// eigenvalue.  The smallest eigenvector is the least-observable pose
// direction; ``condition`` is lam_max / lam_min.
struct PoseLocalizability
{
  bool valid = false;
  double lambda_min = 0.0;
  double lambda_mid = 0.0;
  double lambda_max = 0.0;
  double dir_x = 1.0;
  double dir_y = 0.0;
  double dir_yaw = 0.0;
  double condition = 1.0;
};

inline PoseLocalizability analyzePoseLocalizability(
  double hxx, double hxy, double hxyaw,
  double hyy, double hyyaw, double hyawyaw)
{
  PoseLocalizability result;
  double m[3][3] = {
    {hxx, hxy, hxyaw},
    {hxy, hyy, hyyaw},
    {hxyaw, hyyaw, hyawyaw}};
  double v[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

  // Classical cyclic Jacobi diagonalization (Numerical-Recipes rotation).
  for (int sweep = 0; sweep < 60; ++sweep) {
    const double off =
      std::abs(m[0][1]) + std::abs(m[0][2]) + std::abs(m[1][2]);
    if (off < 1e-14) {
      break;
    }
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        const double apq = m[p][q];
        if (std::abs(apq) < 1e-18) {
          continue;
        }
        const double theta = (m[q][q] - m[p][p]) / (2.0 * apq);
        const double t = (theta >= 0.0 ? 1.0 : -1.0) /
          (std::abs(theta) + std::sqrt(theta * theta + 1.0));
        const double c = 1.0 / std::sqrt(t * t + 1.0);
        const double s = t * c;
        const double app = m[p][p];
        const double aqq = m[q][q];
        m[p][p] = app - t * apq;
        m[q][q] = aqq + t * apq;
        m[p][q] = 0.0;
        m[q][p] = 0.0;
        for (int k = 0; k < 3; ++k) {
          if (k == p || k == q) {
            continue;
          }
          const double akp = m[k][p];
          const double akq = m[k][q];
          m[k][p] = c * akp - s * akq;
          m[p][k] = m[k][p];
          m[k][q] = s * akp + c * akq;
          m[q][k] = m[k][q];
        }
        for (int k = 0; k < 3; ++k) {
          const double vkp = v[k][p];
          const double vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }

  const double eig[3] = {m[0][0], m[1][1], m[2][2]};
  int order[3] = {0, 1, 2};
  std::sort(order, order + 3, [&eig](int a, int b) {return eig[a] < eig[b];});
  const int i_min = order[0];
  result.lambda_min = eig[order[0]];
  result.lambda_mid = eig[order[1]];
  result.lambda_max = eig[order[2]];

  result.dir_x = v[0][i_min];
  result.dir_y = v[1][i_min];
  result.dir_yaw = v[2][i_min];
  const double norm = std::sqrt(
    result.dir_x * result.dir_x + result.dir_y * result.dir_y +
    result.dir_yaw * result.dir_yaw);
  if (norm > 1e-12) {
    result.dir_x /= norm;
    result.dir_y /= norm;
    result.dir_yaw /= norm;
  } else {
    result.dir_x = 1.0;
    result.dir_y = 0.0;
    result.dir_yaw = 0.0;
  }
  // Fix the arbitrary sign so the direction is deterministic for logging/tests.
  if (result.dir_x < -1e-12 ||
      (std::abs(result.dir_x) <= 1e-12 && result.dir_y < 0.0)) {
    result.dir_x = -result.dir_x;
    result.dir_y = -result.dir_y;
    result.dir_yaw = -result.dir_yaw;
  }

  if (result.lambda_min > 1e-9) {
    result.condition = result.lambda_max / result.lambda_min;
  } else {
    result.condition = std::numeric_limits<double>::infinity();
  }
  result.valid = std::isfinite(result.lambda_max) && result.lambda_max > 0.0;
  return result;
}

class StabilityWindow
{
public:
  StabilityWindow(std::size_t window_size = 5, std::size_t required_good = 4)
  {
    configure(window_size, required_good);
  }

  void configure(std::size_t window_size, std::size_t required_good)
  {
    window_size_ = std::max<std::size_t>(1, window_size);
    required_good_ = std::max<std::size_t>(1, std::min(required_good, window_size_));
    reset();
  }

  void reset()
  {
    samples_.clear();
    good_count_ = 0;
  }

  void add(bool good)
  {
    samples_.push_back(good);
    if (good) {
      ++good_count_;
    }
    while (samples_.size() > window_size_) {
      if (samples_.front()) {
        --good_count_;
      }
      samples_.pop_front();
    }
  }

  std::size_t goodCount() const {return good_count_;}
  std::size_t sampleCount() const {return samples_.size();}
  bool ready() const {return good_count_ >= required_good_;}

private:
  std::size_t window_size_{5};
  std::size_t required_good_{4};
  std::size_t good_count_{0};
  std::deque<bool> samples_;
};

inline void recordFailureSample(
  StabilityWindow & window,
  bool localization_was_healthy,
  bool sample_already_recorded = false)
{
  if (localization_was_healthy) {
    window.reset();
  } else if (!sample_already_recorded) {
    window.add(false);
  }
}

inline bool acceptCandidateSample(
  bool candidate_exists,
  std::size_t verification_sample_count,
  bool quality_ok,
  bool candidate_consistent,
  bool wheel_gate_ok)
{
  if (!quality_ok || !wheel_gate_ok) {
    return false;
  }

  // The global/manual result is a coarse seed. The first independently
  // verified local ICP frame establishes the fine baseline; the wheel gate
  // still bounds that correction before later frames use the strict gate.
  if (!candidate_exists || verification_sample_count == 0) {
    return true;
  }
  return candidate_consistent;
}

inline double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

inline PlanarPose compose(const PlanarPose & lhs, const PlanarPose & rhs)
{
  const double c = std::cos(lhs.yaw);
  const double s = std::sin(lhs.yaw);
  return PlanarPose{
    lhs.x + c * rhs.x - s * rhs.y,
    lhs.y + s * rhs.x + c * rhs.y,
    normalizeAngle(lhs.yaw + rhs.yaw)};
}

inline PlanarPose inverse(const PlanarPose & pose)
{
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return PlanarPose{
    -(c * pose.x + s * pose.y),
    -(-s * pose.x + c * pose.y),
    normalizeAngle(-pose.yaw)};
}

inline PlanarPose propagateFromWheel(
  const PlanarPose & trusted_map_pose,
  const PlanarPose & trusted_wheel_pose,
  const PlanarPose & current_wheel_pose)
{
  return compose(
    trusted_map_pose,
    compose(inverse(trusted_wheel_pose), current_wheel_pose));
}

inline GateResult evaluateCandidate(
  const PlanarPose & trusted_map_pose,
  const PlanarPose & trusted_wheel_pose,
  const PlanarPose & current_wheel_pose,
  const PlanarPose & candidate_map_pose,
  double max_position_error,
  double max_yaw_error)
{
  GateResult result;
  result.predicted = propagateFromWheel(
    trusted_map_pose, trusted_wheel_pose, current_wheel_pose);
  result.position_error = std::hypot(
    candidate_map_pose.x - result.predicted.x,
    candidate_map_pose.y - result.predicted.y);
  result.yaw_error = std::abs(
    normalizeAngle(
      candidate_map_pose.yaw - result.predicted.yaw));
  result.accepted = result.position_error <= max_position_error &&
    result.yaw_error <= max_yaw_error;
  return result;
}

}  // namespace icp::recovery_guard

#endif  // ICP_REGISTRATION_RECOVERY_GUARD_HPP
