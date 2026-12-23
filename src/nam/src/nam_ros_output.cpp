#include "nam_ros_output.hpp"

#include "nam_ros_conversions.hpp"
#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

namespace
{

// B(q̂) = L(q̂) J_exp(0)  (4x3). Fills q_unit and the raw norm.
bool quaternion_B(
  const arma::vec::fixed<4> & q_raw, arma::mat::fixed<4, 3> & B,
  arma::vec::fixed<4> & q_unit, double & norm)
{
  if (!is_finite_vec(q_raw)) {
    return false;
  }
  norm = arma::norm(q_raw);
  if (!(norm >= kQuatNormEps)) {
    return false;
  }
  if (!quat_normalize(q_raw, q_unit)) {
    return false;
  }
  arma::mat::fixed<4, 3> Jexp;
  arma::vec::fixed<3> zero;
  zero.zeros();
  if (!quat_exp_map_jacobian(zero, Jexp)) {
    return false;
  }
  B = quat_left_multiply_matrix(q_unit) * Jexp;
  return true;
}

void fill_row_major_6x6(const arma::mat::fixed<6, 6> & C, double out[36])
{
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      out[6 * r + c] = C(r, c);
    }
  }
}

}  // namespace

bool body_rotation_error_jacobian(
  const arma::vec::fixed<4> & q_raw, arma::mat::fixed<3, 4> & A_out)
{
  arma::mat::fixed<4, 3> B;
  arma::vec::fixed<4> qu;
  double norm = 0.0;
  if (!quaternion_B(q_raw, B, qu, norm)) {
    return false;
  }
  A_out = (4.0 / norm) * B.t();
  return true;
}

bool world_rotation_error_jacobian(
  const arma::vec::fixed<4> & q_raw, arma::mat::fixed<3, 4> & A_out)
{
  arma::mat::fixed<3, 4> A_body;
  if (!body_rotation_error_jacobian(q_raw, A_body)) {
    return false;
  }
  arma::vec::fixed<4> qu;
  arma::mat::fixed<3, 3> R;
  if (!quat_normalize(q_raw, qu) || !rotation_matrix_WB(qu, R)) {
    return false;
  }
  A_out = R * A_body;
  return true;
}

bool body_velocity_from_state(
  const NavigationState & state, arma::vec::fixed<3> & v_B_out)
{
  if (!state.has_exact_nav_dimension() || !state.is_finite()) {
    return false;
  }
  arma::mat::fixed<3, 3> R;
  if (!rotation_matrix_WB(state.quaternion(), R)) {
    return false;
  }
  v_B_out = R.t() * state.velocity_world();
  return true;
}

bool odometry_pose_jacobian(
  const NavigationState & state, arma::mat::fixed<6, 13> & J_out)
{
  if (!state.has_exact_nav_dimension()) {
    return false;
  }
  arma::mat::fixed<3, 4> A;
  if (!world_rotation_error_jacobian(state.quaternion(), A)) {
    return false;
  }
  arma::mat::fixed<6, 13> J;
  J.zeros();
  for (int i = 0; i < 3; ++i) {
    J(i, kPosIdx0 + i) = 1.0;
  }
  J.submat(3, kQuatIdx0, 5, kQuatIdx0 + kQuatDim - 1) = A;
  J_out = J;
  return true;
}

bool odometry_twist_jacobian(
  const NavigationState & state, arma::mat::fixed<6, 13> & J_out)
{
  if (!state.has_exact_nav_dimension()) {
    return false;
  }
  const arma::vec::fixed<4> q = state.quaternion();
  arma::mat::fixed<3, 4> A_body;
  arma::mat::fixed<3, 3> R;
  if (!body_rotation_error_jacobian(q, A_body) || !rotation_matrix_WB(q, R)) {
    return false;
  }
  const arma::vec::fixed<3> v_B = R.t() * state.velocity_world();

  arma::mat::fixed<6, 13> J;
  J.zeros();
  // v_B rows.
  J.submat(0, kQuatIdx0, 2, kQuatIdx0 + kQuatDim - 1) = skew3(v_B) * A_body;
  J.submat(0, kVelIdx0, 2, kVelIdx0 + kVelDim - 1) = R.t();
  // omega_B rows.
  for (int i = 0; i < 3; ++i) {
    J(3 + i, kOmegaIdx0 + i) = 1.0;
  }
  J_out = J;
  return true;
}

bool navigation_state_to_odometry(
  const NavigationState & state, const arma::mat & P, Timestamp stamp,
  const NamOutputFrames & frames, nav_msgs::msg::Odometry & out)
{
  if (!state.has_exact_nav_dimension() || !state.is_finite()) {
    return false;
  }
  if (P.n_rows != static_cast<arma::uword>(kNavStateDim) ||
    P.n_cols != static_cast<arma::uword>(kNavStateDim) || !is_finite_mat(P))
  {
    return false;
  }
  const auto ros_stamp = stamp_to_ros(stamp);
  if (!ros_stamp.has_value()) {
    return false;
  }

  arma::vec::fixed<4> q_unit;
  if (!quat_normalize(state.quaternion(), q_unit)) {
    return false;
  }
  arma::vec::fixed<3> v_B;
  arma::mat::fixed<6, 13> J_pose, J_twist;
  if (!body_velocity_from_state(state, v_B) ||
    !odometry_pose_jacobian(state, J_pose) ||
    !odometry_twist_jacobian(state, J_twist))
  {
    return false;
  }

  const arma::mat::fixed<6, 6> C_pose_raw = J_pose * P * J_pose.t();
  const arma::mat::fixed<6, 6> C_twist_raw = J_twist * P * J_twist.t();
  const arma::mat::fixed<6, 6> C_pose = 0.5 * (C_pose_raw + C_pose_raw.t());
  const arma::mat::fixed<6, 6> C_twist = 0.5 * (C_twist_raw + C_twist_raw.t());
  if (!is_finite_mat(C_pose) || !is_finite_mat(C_twist)) {
    return false;
  }

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = *ros_stamp;
  msg.header.frame_id = frames.world_frame_id;
  msg.child_frame_id = frames.body_frame_id;

  const arma::vec::fixed<3> p = state.position_world();
  msg.pose.pose.position.x = p(0);
  msg.pose.pose.position.y = p(1);
  msg.pose.pose.position.z = p(2);
  // Scalar-first [w,x,y,z] → ROS XYZW.
  msg.pose.pose.orientation.w = q_unit(0);
  msg.pose.pose.orientation.x = q_unit(1);
  msg.pose.pose.orientation.y = q_unit(2);
  msg.pose.pose.orientation.z = q_unit(3);

  const arma::vec::fixed<3> w = state.omega_body();
  msg.twist.twist.linear.x = v_B(0);
  msg.twist.twist.linear.y = v_B(1);
  msg.twist.twist.linear.z = v_B(2);
  msg.twist.twist.angular.x = w(0);
  msg.twist.twist.angular.y = w(1);
  msg.twist.twist.angular.z = w(2);

  fill_row_major_6x6(C_pose, msg.pose.covariance.data());
  fill_row_major_6x6(C_twist, msg.twist.covariance.data());

  out = msg;
  return true;
}

}  // namespace nam
