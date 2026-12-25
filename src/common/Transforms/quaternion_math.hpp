#ifndef COMMON_QUATERNION_MATH_HPP
#define COMMON_QUATERNION_MATH_HPP

// Scalar-first Hamilton quaternion utilities (common library).
//
// Provenance (LSLAM-QUAT-A2): adapted from verified NAM `quaternion_math`
// (src/nam/src/quaternion_math.{hpp,cpp}) plus rotated-vector Jacobians from
// nam/visual_jacobians.cpp. NAM sources are intentionally unchanged; limited
// duplication is accepted until a later consolidation slice.
//
// Storage: q = [qw, qx, qy, qz]^T, identity = [1,0,0,0]^T.
// Rotation: q maps body → navigation/world: v_n = R(q) * v_b.
// Composition: R(q1 ⊗ q2) = R(q1) * R(q2); body-frame increments use right
//   composition q_new = q_old ⊗ delta_q.
// Sign: q and −q are the same rotation; no unconditional canonicalization.
//
// Independent of ROS, LocalSLAM, and NAM estimator classes.

#include <armadillo>
#include <cmath>

namespace common
{

constexpr double kQuatNormEps = 1e-12;
constexpr double kExpMapSmallAngle = 1e-8;
constexpr double kLogMapSmallVector = 1e-8;

inline bool is_finite_vec(const arma::vec & v)
{
  return v.is_finite();
}

inline bool is_finite_mat(const arma::mat & M)
{
  return M.is_finite();
}

arma::vec::fixed<4> quat_identity();

// Hamilton product q1 ⊗ q2. Does not normalize operands or result.
arma::vec::fixed<4> quat_multiply(
  const arma::vec::fixed<4> & q1,
  const arma::vec::fixed<4> & q2);

// conjugate(q) = [qw, −qx, −qy, −qz]. Equals inverse only for unit quaternions.
arma::vec::fixed<4> quat_conjugate(const arma::vec::fixed<4> & q);

// Normalize: q / ||q||. Returns false on nonfinite or ||q|| < kQuatNormEps.
// On failure, q_out is left unchanged (no silent identity substitution).
bool quat_normalize(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<4> & q_out);

// Align q to the hemisphere of q_ref (flip sign if q·q_ref < 0).
arma::vec::fixed<4> quat_align_sign(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & q_ref);

// Body→nav/world rotation matrix. Uses a temporary normalized copy of q;
// does not mutate q. Rejects nonfinite / near-zero-norm inputs (R unchanged).
bool rotation_matrix_body_to_nav(
  const arma::vec::fixed<4> & q,
  arma::mat::fixed<3, 3> & R_bn);

// Alias matching NAM naming (body→world ≡ body→nav role).
inline bool rotation_matrix_WB(
  const arma::vec::fixed<4> & q_WB,
  arma::mat::fixed<3, 3> & R_WB)
{
  return rotation_matrix_body_to_nav(q_WB, R_WB);
}

// Rotation-vector exponential map → unit quaternion.
// phi in radians (axis-angle vector). Stable near ||phi|| = 0.
bool quat_exp_map(
  const arma::vec::fixed<3> & phi,
  arma::vec::fixed<4> & q_out);

// Principal logarithmic map: unit quaternion → rotation vector (radians).
// Aligns to the positive-scalar hemisphere before mapping.
bool quat_log_map(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<3> & phi_out);

// Analytical Jacobian of g(q) = q / ||q|| at the original q:
//   J = (I_4 − q_unit q_unit^T) / ||q||
bool quat_normalize_jacobian(
  const arma::vec::fixed<4> & q,
  arma::mat::fixed<4, 4> & J_out);

// Left Hamilton multiplication matrix L(q): q ⊗ r = L(q) * r.
arma::mat::fixed<4, 4> quat_left_multiply_matrix(
  const arma::vec::fixed<4> & q);

// Right Hamilton multiplication matrix R_mult(r): q ⊗ r = R_mult(r) * q.
arma::mat::fixed<4, 4> quat_right_multiply_matrix(
  const arma::vec::fixed<4> & r);

// Analytical Jacobian of quat_exp_map: ∂q/∂phi (4×3), including final normalize.
bool quat_exp_map_jacobian(
  const arma::vec::fixed<3> & phi,
  arma::mat::fixed<4, 3> & J_out);

arma::mat::fixed<3, 3> skew3(const arma::vec::fixed<3> & v);

// Robust DCM (body→nav) → unit quaternion. On failure leaves q_out unchanged.
bool rotation_matrix_to_quaternion(
  const arma::mat::fixed<3, 3> & R_bn,
  arma::vec::fixed<4> & q_out);

// ∂(R(q)^T * v)/∂q for ambient q (normalize internally; chain J_norm).
// Matches NAM rotated_vector_quaternion_jacobian convention.
bool rotated_vector_R_transpose_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_out);

// ∂(R(q) * v)/∂q for ambient q (normalize internally; chain J_norm).
bool rotated_vector_R_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & v,
  arma::mat::fixed<3, 4> & J_out);

}  // namespace common

#endif  // COMMON_QUATERNION_MATH_HPP
