#ifndef NAM_ROS_OUTPUT_HPP
#define NAM_ROS_OUTPUT_HPP

// NavigationState + P → nav_msgs/Odometry (NAM-A2a.6c).
//
// Conventions (ROS nav_msgs/Odometry):
//   header.frame_id = world frame (ENU), child_frame_id = body frame (FLU).
//   pose.position   = p_W;  pose.orientation = q_WB as ROS XYZW (from the
//                     scalar-first [w,x,y,z] state, normalized).
//   twist.linear    = v_B = R_WB(q)^T v_W   (child-frame velocity)
//   twist.angular   = omega_B                (state is already body frame)
//
// Covariances (row-major 6x6) via first-order propagation C = J P J^T:
//   Pose  [p(3), rot(3)]: rotation error = rotation about WORLD axes (ROS
//     fixed-axis convention). With q = q0 ⊗ Exp(δθ_B) and
//     B(q) = L(q) J_exp(0)  (4x3, B^T B = ¼ I for unit q):
//         δθ_B = 4 B^T δq / ‖q‖,      δθ_W = R_WB δθ_B
//         A_q  = 4 R_WB B(q̂)^T / ‖q‖  (3x4)
//     because P is expressed on the raw 4-vector quaternion coordinates and
//     radial components are annihilated by B^T q̂ = 0.
//   Twist [v_B(3), omega_B(3)]:
//         v_B = R^T v_W:   ∂v_B/∂v_W = R^T,  ∂v_B/∂δθ_B = [v_B]×
//         → J_vB_q = [v_B]× · 4 B(q̂)^T / ‖q‖  (consistent with the
//           normalizing rotation_matrix_WB used by the implemented model)
//         ∂omega/∂omega = I.
//
// Not a mathematical change to the estimator; pure output mapping.

#include "nam_types.hpp"
#include "timestamp.hpp"

#include <armadillo>
#include <nav_msgs/msg/odometry.hpp>

#include <string>

namespace nam
{

struct NamOutputFrames
{
  std::string world_frame_id = "odom";
  std::string body_frame_id = "base_link";
};

// Rotation-error Jacobian A_q (3x4): δθ_W = A_q δq_raw. False if q is
// nonfinite or near-zero norm (A_out unchanged).
bool world_rotation_error_jacobian(
  const arma::vec::fixed<4> & q_raw, arma::mat::fixed<3, 4> & A_out);

// Body-frame rotation-error Jacobian (3x4): δθ_B = 4 B^T δq / ‖q‖.
bool body_rotation_error_jacobian(
  const arma::vec::fixed<4> & q_raw, arma::mat::fixed<3, 4> & A_out);

// 6x13 pose Jacobian: rows 0-2 position selector, rows 3-5 A_q on q columns.
bool odometry_pose_jacobian(
  const NavigationState & state, arma::mat::fixed<6, 13> & J_out);

// 6x13 twist Jacobian: rows 0-2 v_B, rows 3-5 omega_B.
bool odometry_twist_jacobian(
  const NavigationState & state, arma::mat::fixed<6, 13> & J_out);

// Body-frame linear velocity v_B = R_WB^T v_W. False on invalid quaternion.
bool body_velocity_from_state(
  const NavigationState & state, arma::vec::fixed<3> & v_B_out);

// Full conversion. Returns false (out unchanged) on size/finite/quaternion
// failures or if `stamp` cannot be represented as builtin_interfaces/Time.
// Output covariances are symmetrized.
bool navigation_state_to_odometry(
  const NavigationState & state, const arma::mat & P, Timestamp stamp,
  const NamOutputFrames & frames, nav_msgs::msg::Odometry & out);

}  // namespace nam

#endif  // NAM_ROS_OUTPUT_HPP
