#ifndef NAM_TEST_SYNTHETIC_TRAJECTORY_HPP
#define NAM_TEST_SYNTHETIC_TRAJECTORY_HPP

#include "synthetic_types.hpp"

namespace nam
{
namespace synthetic
{

struct TrajectoryKinematics
{
  double speed_m_s = -1.0;   // <0 → kind default
  double radius_m = -1.0;    // <0 → kind default (circular)
  bool include_hover = false;
};

// Payload AHRS truth at time t [s]. Does not use production NAM propagation.
bool truth_navigation_at(
  TrajectoryKind kind,
  MountingFixture mounting,
  double t_s,
  TruthNavigation & out,
  const TrajectoryKinematics & kin = TrajectoryKinematics{});

// Finite-difference omega from quaternion samples (rad/s body FLU approx via log).
bool verify_trajectory_omega_consistency(
  TrajectoryKind kind,
  MountingFixture mounting,
  double t_s,
  double dt_s,
  double max_omega_err_rad_s);

}  // namespace synthetic
}  // namespace nam

#endif