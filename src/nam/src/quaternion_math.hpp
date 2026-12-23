#ifndef NAM_QUATERNION_MATH_HPP
#define NAM_QUATERNION_MATH_HPP

// Scalar-first Hamilton quaternion utilities for NAM (NAM-A2a.1).
//
// Storage: q = [qw, qx, qy, qz]^T, identity = [1,0,0,0]^T.
// Rotation: q_WB maps body → world: v_W = R_WB(q) * v_B.
// Composition: R(q1 ⊗ q2) = R(q1) * R(q2); future right composition
//   q_new = q_old ⊗ delta_q for body-frame increments.
// Sign: q and −q are the same rotation; no unconditional canonicalization.

#include "nam_types.hpp"

#include <armadillo>

namespace nam
{

arma::vec::fixed<4> quat_identity();

// Hamilton product q1 ⊗ q2. Does not normalize operands or result.
arma::vec::fixed<4> quat_multiply(
  const arma::vec::fixed<4> & q1,
  const arma::vec::fixed<4> & q2);

// conjugate(q) = [qw, −qx, −qy, −qz]. Equals inverse only for unit quaternions.
arma::vec::fixed<4> quat_conjugate(const arma::vec::fixed<4> & q);

// Normalize: q / ||q||. Returns false on nonfinite or ||q|| < kQuatNormEps.
// On failure, q_out is left unchanged.
bool quat_normalize(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<4> & q_out);

// Align q to the hemisphere of q_ref (flip sign if q·q_ref < 0).
// Does not normalize. Near q·q_ref ≈ 0 the choice is discontinuous.
arma::vec::fixed<4> quat_align_sign(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & q_ref);

// Body→world rotation matrix. Uses a temporary normalized copy of q_WB;
// does not mutate q_WB. Rejects nonfinite / near-zero-norm inputs (R unchanged).
bool rotation_matrix_WB(
  const arma::vec::fixed<4> & q_WB,
  arma::mat::fixed<3, 3> & R_WB);

// Rotation-vector exponential map → unit quaternion.
// phi in radians (axis-angle vector). Stable near ||phi|| = 0.
// Returns false only for nonfinite phi (q_out unchanged).
bool quat_exp_map(
  const arma::vec::fixed<3> & phi,
  arma::vec::fixed<4> & q_out);

// Principal logarithmic map: unit quaternion → rotation vector (radians).
// Aligns to the positive-scalar hemisphere (shortest rotation) before mapping:
//   theta = 2 atan2(||r||, s),  phi = (theta/||r||) r
// Small-angle: phi ≈ 2 r when ||r|| is tiny (matches Exp_q series inverse).
// Negative identity → identity after hemisphere alignment → phi = 0.
// Exact ±180°: returns a principal axis-angle of magnitude π (axis from r);
// the axis sign is discontinuous at the branch cut — callers must treat
// near-π relative rotations as geometrically sensitive.
// Returns false for nonfinite / non-normalizable input (phi_out unchanged).
bool quat_log_map(
  const arma::vec::fixed<4> & q_in,
  arma::vec::fixed<3> & phi_out);

// Small-angle threshold for Exp_q series (radians).
constexpr double kExpMapSmallAngle = 1e-8;

// Small-angle threshold for Log_q: use phi ≈ 2 r when ||r|| < this
// (after normalize + positive-scalar alignment). Mathematical safeguard.
constexpr double kLogMapSmallVector = 1e-8;

// Analytical Jacobian of g(q) = q / ||q|| evaluated at the original q:
//   J = (I_4 − q_unit q_unit^T) / ||q||
// On failure, J_out is left unchanged.
bool quat_normalize_jacobian(
  const arma::vec::fixed<4> & q,
  arma::mat::fixed<4, 4> & J_out);

// Left Hamilton multiplication matrix L(q) (4×4): q ⊗ r = L(q) * r.
// Does not normalize. Distinct from the 3×3 rotation matrix R_WB.
arma::mat::fixed<4, 4> quat_left_multiply_matrix(
  const arma::vec::fixed<4> & q);

// Right Hamilton multiplication matrix R_mult(r) (4×4): q ⊗ r = R_mult(r) * q.
// Does not normalize. Naming avoids confusion with physical R_WB.
arma::mat::fixed<4, 4> quat_right_multiply_matrix(
  const arma::vec::fixed<4> & r);

// Analytical Jacobian of the implemented quat_exp_map: ∂r/∂phi (4×3).
// Differentiates the same small-angle / trig branches and the final
// quat_normalize step. Zero rotation → [0; 0.5 I3]. On failure, J_out
// is left unchanged.
bool quat_exp_map_jacobian(
  const arma::vec::fixed<3> & phi,
  arma::mat::fixed<4, 3> & J_out);

// Optional: [v]_× skew-symmetric matrix (3×3).
arma::mat::fixed<3, 3> skew3(const arma::vec::fixed<3> & v);

}  // namespace nam

#endif  // NAM_QUATERNION_MATH_HPP
