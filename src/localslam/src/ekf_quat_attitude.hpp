#ifndef EKF_QUAT_ATTITUDE_HPP
#define EKF_QUAT_ATTITUDE_HPP

// LSLAM-QUAT-A4: nav→body relative 3-D attitude observation + post-correction
// quaternion covariance normalization.
//
// Authoritative NAM pattern (navigation_measurements): relative 3-obs, sign
// align, ambient J_norm, R_theta → R_obs via T. Adapted for LocalSLAM:
//   q stores nav→body (A3); left Exp(-ωΔt) prediction
//   ⇒ relative form q_meas ⊗ conj(q_ref)  [not NAM's conj(q_ref)⊗q_meas]
//   H_q = 2 E R_mult(conj(q_ref)) J_norm(q)
// With q_LS = conj(q_NAM), NAM z ≈ −z_LS (documented in A4 report).
//
 // Does not revive Attitude_quat_Update. Does not enable operational mode.

#include <armadillo>

namespace localslam
{

/** |q·q_ref| below this (after normalize) ⇒ ambiguous sign / ~180°. */
constexpr double kAttitudeSignAmbiguityTol = 1e-8;

arma::mat::fixed<3, 4> attitude_vector_selector();

bool prepare_aligned_attitude_measurement(
  const arma::vec::fixed<4> & q_measured,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<4> & q_aligned_out);

/** z = 2 E (q_meas_aligned ⊗ conjugate(q_ref)). */
arma::vec::fixed<3> relative_quaternion_observation_nav_to_body(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned);

/** h = 2 E (normalize(q) ⊗ conjugate(q_ref)); q_ref fixed. */
bool predicted_attitude_observation_nav_to_body(
  const arma::vec::fixed<4> & q_state,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<3> & h_out);

/**
 * H (3 × n): H_q = 2 E R_mult(conj(q_ref)) J_norm(q_prior); other cols zero.
 * q_ref held fixed (not differentiated).
 */
bool attitude_observation_jacobian_nav_to_body(
  const arma::vec & x_prior,
  const arma::vec::fixed<4> & q_ref,
  arma::mat & H_out);

/** T = s I + [r]_× for q_rel = [s,r] used by z = 2 E q_rel. */
arma::mat::fixed<3, 3> attitude_noise_transform(
  const arma::vec::fixed<4> & q_rel);

/** R_obs = T R_theta Tᵀ with q_rel = q_meas ⊗ conj(q_ref). */
bool transform_attitude_observation_covariance(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<3, 3> & R_obs_out);

/** R_theta = diag(σ_att², σ_att², σ_att_yaw²) — preserves existing numeric σ. */
bool build_attitude_R_theta_from_euler_sigmas(
  double sigma_att,
  double sigma_att_yaw,
  arma::mat::fixed<3, 3> & R_theta_out);

/**
 * Normalize x[0:3] and transform P blocks (NAM A2a.1 pattern).
 * On failure leaves x and P unchanged.
 */
bool normalize_quaternion_state_covariance(arma::vec & x, arma::mat & P);

}  // namespace localslam

#endif  // EKF_QUAT_ATTITUDE_HPP
