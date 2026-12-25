#ifndef EKF_QUAT_PREDICTION_HPP
#define EKF_QUAT_PREDICTION_HPP

// LSLAM-QUAT-A3: verified quaternion nav→body prediction (not legacy).
//
 // Convention (supersedes A1 body→nav proposal; see design doc):
//   R(q) := common::rotation_matrix_body_to_nav(q)  [math util; frame-agnostic]
//   LocalSLAM interprets R(q) = Euler_to_Ra2b(e) = Rn2r (navigation→body)
//   Rr2n = R(q).t()
//   q⁺ = normalize( Exp(-ω_b Δt) ⊗ q )
//   p⁺ = p + R(q).t() * v_b * Δt
//
// Independent of ROS. Does not enable operational quaternion mode.

#include <armadillo>

namespace localslam
{

/** Nominal robot transition f_d(x_prior, dt) → x_next (length ≥ 13; landmarks copied).
 *  Returns false on nonfinite / non-normalizable quaternion or invalid dt/Tau.
 *  Does not substitute identity on failure.
 */
bool quat_nav_to_body_nominal_transition(
  const arma::vec & x_prior,
  double delta_t,
  double Tau_r,
  double Tau_p,
  arma::vec & x_next);

/** Discrete F = ∂f_d/∂x_prior (13×13) and Jfu (13×6) at the PRIOR state (A1).
 *  Process noise: U = blkdiag((σ_w Δt)² I, (σ_a Δt)² I); Q = Jfu U Jfuᵀ.
 *  J_n is folded into F_qq / F_qω — do not cov-normalize again after predict.
 */
bool Jac_quat_nav_to_body_noise_driven_model(
  const arma::vec & x_prior,
  double delta_t,
  double Tau_r,
  double Tau_p,
  arma::mat::fixed<13, 13> & Jfx,
  arma::mat::fixed<13, 6> & Jfu);

}  // namespace localslam

#endif  // EKF_QUAT_PREDICTION_HPP
