#ifndef NAM_AHRS_COMPATIBILITY_HPP
#define NAM_AHRS_COMPATIBILITY_HPP

// Pure mathematical conversions for LocalSLAM AHRS source compatibility
// (NAM-A2a.5c). No ROS types. No LocalSLAM D=diag(1,-1,-1) map, no
// yaw_at_home latching — those are LocalSLAM-internal adapter policies.
//
// External LocalSLAM contract (verified):
//   sensor_msgs/Imu.orientation, ROS XYZW, REP-145 body→fixed z-up (FLU/ENU).
// NAM internal:
//   scalar-first Hamilton q_WB [w,x,y,z], body→world ENU/FLU.
//
// Deferred to sensor adapter: Mode-0 yaw_at_home, LocalSLAM-internal Euler
// after D, Imu.orientation_covariance → R, timestamps, operational σ tuning.

#include "nam_types.hpp"

#include <armadillo>

namespace nam
{

// ROS Imu orientation (x,y,z,w) → NAM q_WB [w,x,y,z]. Normalizes.
// Rejects nonfinite / near-zero norm. No axis flips.
bool quaternion_from_ros_xyzw(
  double x, double y, double z, double w,
  arma::vec::fixed<4> & q_WB_out);

// ROS / tf2 RPY (radians): body→fixed via R = Rz(yaw) Ry(pitch) Rx(roll).
// Produces NAM q_WB. Angle units: radians.
bool quaternion_from_ros_rpy(
  double roll, double pitch, double yaw,
  arma::vec::fixed<4> & q_WB_out);

// First-order map from ROS RPY-coordinate perturbations δe=[δφ,δθ,δψ]
// to NAM right-composed local body angular perturbations δθ_body at the
// same (roll,pitch,yaw):
//   ω ≈ M(φ,θ,ψ) ė   (ZYX / aerospace body rates)
//   R_theta = M R_rpy Mᵀ
// R_rpy entries are variances [rad²] in roll/pitch/yaw coordinates.
// Does not square standard deviations — caller supplies variances.
bool local_angular_covariance_from_ros_rpy(
  double roll, double pitch, double yaw,
  const arma::mat::fixed<3, 3> & R_rpy,
  arma::mat::fixed<3, 3> & R_theta_out);

// Analytical T_source = M(φ,θ,ψ) used above (3×3). Verified by FD of the
// right-composed local angular residual of RPY-perturbed attitudes.
arma::mat::fixed<3, 3> ros_rpy_to_local_angular_jacobian(
  double roll, double pitch, double yaw);

}  // namespace nam

#endif  // NAM_AHRS_COMPATIBILITY_HPP
