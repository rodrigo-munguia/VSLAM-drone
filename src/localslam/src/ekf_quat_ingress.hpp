#ifndef EKF_QUAT_INGRESS_HPP
#define EKF_QUAT_INGRESS_HPP

// LSLAM-QUAT-A7a: quaternion-native attitude ingress (ROS → nav→body WXYZ).
//
// Existing Euler path: ROS quat → tf2 RPY → ros_rpy_to_internal
//   (roll'=roll, pitch'=-pitch, yaw'=-yaw) → Euler_to_Ra2b = Rn2r.
// Documented matrix form (sensor_conversions.hpp):
//   Rn2r = D * R_FB^T * D,  D=diag(1,-1,-1)
// where R_FB is the ROS body→fixed rotation from the IMU quaternion.
//
// This path applies that matrix map and converts to WXYZ without Euler
// intermediate (except optional yaw extraction for Mode-0 home reference).

#include <armadillo>
#include <sensor_msgs/msg/imu.hpp>

#include "sensor_conversions.hpp"

namespace localslam
{

/** D = diag(1,-1,-1) for the public↔internal attitude frame map. */
arma::mat::fixed<3, 3> attitude_frame_D();

/**
 * ROS Imu.orientation (XYZW, body→fixed) → unit nav→body WXYZ.
 * Returns false on unavailable / nonfinite / near-zero-norm quaternions.
 * Does not substitute identity.
 */
bool imu_to_nav_to_body_quaternion(
  const sensor_msgs::msg::Imu & msg,
  arma::vec::fixed<4> & q_n2b_out);

/**
 * Same map from an already-validated ROS XYZW quaternion (w last).
 * Inputs are ROS (x,y,z,w).
 */
bool ros_xyzw_to_nav_to_body_quaternion(
  double qx, double qy, double qz, double qw,
  arma::vec::fixed<4> & q_n2b_out);

/**
 * Extract yaw (rad) from a nav→body quaternion via Rn2r.
 * Used for Mode-0 yaw_at_home latch; not for state storage.
 * Inverts Euler_to_Ra2b (not Ra2b_to_Euler yaw, which flips sign).
 */
bool yaw_from_nav_to_body_quaternion(
  const arma::vec::fixed<4> & q_n2b,
  double & yaw_out);

/**
 * Extract (roll,pitch,yaw) such that Euler_to_Ra2b(r,p,y) ≈ R(q)=Rn2r.
 * Publication-boundary only — does not change internal quaternion state.
 */
bool euler_from_nav_to_body_quaternion(
  const arma::vec::fixed<4> & q_n2b,
  double & roll_out, double & pitch_out, double & yaw_out);

/**
 * Mode-0 style: compose yaw-only reference so that relative yaw is
 * att_yaw - yaw_at_home in the A4 ATT path. For a pure heading reference,
 * return q_aligned = R_z(-yaw_home) composed as:
 *   Rn2r_aligned = R_z(-yaw_home) * Rn2r  (same as subtracting yaw in Euler).
 * Returns unit quaternion.
 */
bool apply_yaw_home_reference_nav_to_body(
  const arma::vec::fixed<4> & q_n2b,
  double yaw_at_home,
  arma::vec::fixed<4> & q_aligned_out);

/** Parallel Euler witness from the same Imu (existing conversion). */
bool imu_to_internal_att_euler(
  const sensor_msgs::msg::Imu & msg,
  conversions::AttObs & att_out);

}  // namespace localslam

#endif  // EKF_QUAT_INGRESS_HPP
