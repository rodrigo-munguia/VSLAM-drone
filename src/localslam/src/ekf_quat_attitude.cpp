#include "ekf_quat_attitude.hpp"

#include "attitude_measurement_noise.hpp"
#include "../../common/Transforms/quaternion_math.hpp"

#include <cmath>

namespace localslam
{

arma::mat::fixed<3, 4> attitude_vector_selector()
{
  arma::mat::fixed<3, 4> E;
  E.zeros();
  E(0, 1) = 1.0;
  E(1, 2) = 1.0;
  E(2, 3) = 1.0;
  return E;
}

bool prepare_aligned_attitude_measurement(
  const arma::vec::fixed<4> & q_measured,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<4> & q_aligned_out)
{
  if (!common::is_finite_vec(q_measured) || !common::is_finite_vec(q_ref)) {
    return false;
  }
  arma::vec::fixed<4> q_n;
  if (!common::quat_normalize(q_measured, q_n)) {
    return false;
  }
  arma::vec::fixed<4> q_ref_n;
  if (!common::quat_normalize(q_ref, q_ref_n)) {
    return false;
  }
  const double d = arma::dot(q_n, q_ref_n);
  if (!std::isfinite(d) || std::abs(d) < kAttitudeSignAmbiguityTol) {
    return false;
  }
  q_aligned_out = common::quat_align_sign(q_n, q_ref_n);
  return true;
}

arma::vec::fixed<3> relative_quaternion_observation_nav_to_body(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned)
{
  // Nav→body / left composition: q_rel = q_meas ⊗ conj(q_ref)
  const arma::vec::fixed<4> q_rel = common::quat_multiply(
    q_measured_aligned, common::quat_conjugate(q_ref));
  return arma::vec::fixed<3>({2.0 * q_rel(1), 2.0 * q_rel(2), 2.0 * q_rel(3)});
}

bool predicted_attitude_observation_nav_to_body(
  const arma::vec::fixed<4> & q_state,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<3> & h_out)
{
  if (!common::is_finite_vec(q_ref)) {
    return false;
  }
  arma::vec::fixed<4> q_n;
  if (!common::quat_normalize(q_state, q_n)) {
    return false;
  }
  const arma::vec::fixed<4> q_rel =
    common::quat_multiply(q_n, common::quat_conjugate(q_ref));
  h_out = arma::vec::fixed<3>(
    {2.0 * q_rel(1), 2.0 * q_rel(2), 2.0 * q_rel(3)});
  return common::is_finite_vec(h_out);
}

bool attitude_observation_jacobian_nav_to_body(
  const arma::vec & x_prior,
  const arma::vec::fixed<4> & q_ref,
  arma::mat & H_out)
{
  if (x_prior.n_elem < 4 || !common::is_finite_vec(q_ref) ||
      !x_prior.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q_prior = x_prior.subvec(0, 3);
  arma::mat::fixed<4, 4> J_norm;
  if (!common::quat_normalize_jacobian(q_prior, J_norm)) {
    return false;
  }

  const arma::mat::fixed<3, 4> E = attitude_vector_selector();
  // h = 2 E (normalize(q) ⊗ conj(q_ref)) = 2 E R_mult(conj(q_ref)) normalize(q)
  const arma::mat::fixed<4, 4> R_c =
    common::quat_right_multiply_matrix(common::quat_conjugate(q_ref));
  const arma::mat::fixed<3, 4> H_q = 2.0 * E * R_c * J_norm;

  H_out = arma::mat(3, x_prior.n_elem, arma::fill::zeros);
  H_out.cols(0, 3) = H_q;
  return common::is_finite_mat(H_out);
}

arma::mat::fixed<3, 3> attitude_noise_transform(
  const arma::vec::fixed<4> & q_rel)
{
  const double s = q_rel(0);
  arma::vec::fixed<3> r;
  r(0) = q_rel(1);
  r(1) = q_rel(2);
  r(2) = q_rel(3);
  arma::mat::fixed<3, 3> I;
  I.eye();
  return s * I + common::skew3(r);
}

bool transform_attitude_observation_covariance(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<3, 3> & R_obs_out)
{
  if (!common::is_finite_vec(q_ref) || !common::is_finite_vec(q_measured_aligned) ||
      !common::is_finite_mat(R_theta)) {
    return false;
  }
  const arma::vec::fixed<4> q_rel = common::quat_multiply(
    q_measured_aligned, common::quat_conjugate(q_ref));
  const arma::mat::fixed<3, 3> T = attitude_noise_transform(q_rel);
  R_obs_out = T * R_theta * T.t();
  R_obs_out = 0.5 * (R_obs_out + R_obs_out.t());
  return common::is_finite_mat(R_obs_out);
}

bool build_attitude_R_theta_from_euler_sigmas(
  double sigma_att,
  double sigma_att_yaw,
  arma::mat::fixed<3, 3> & R_theta_out)
{
  if (!std::isfinite(sigma_att) || sigma_att < 0.0) {
    return false;
  }
  double vs_rp = 0.0;
  double vs_pitch = 0.0;
  double vs_yaw = 0.0;
  euler_attitude_R_variances(sigma_att, sigma_att_yaw, vs_rp, vs_pitch, vs_yaw);
  R_theta_out.zeros();
  R_theta_out(0, 0) = vs_rp;
  R_theta_out(1, 1) = vs_pitch;
  R_theta_out(2, 2) = vs_yaw;
  return true;
}

bool normalize_quaternion_state_covariance(arma::vec & x, arma::mat & P)
{
  // LSLAM-PERF-I3a: transform only quaternion-related blocks.
  // Validation still scans the full covariance (P.is_finite) as before.
  // Cross-blocks are computed independently (no symmetry assumption):
  //   Pqq' = Jn Pqq Jnᵀ,  Pqs' = Jn Pqs,  Psq' = Psq Jnᵀ,  Pss unchanged.
  if (static_cast<int>(x.n_elem) < 4) {
    return false;
  }
  if (P.n_rows != P.n_cols || P.n_rows != x.n_elem) {
    return false;
  }
  if (!x.is_finite() || !P.is_finite()) {
    return false;
  }

  const arma::vec::fixed<4> q_orig = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!common::quat_normalize_jacobian(q_orig, Jq)) {
    return false;
  }
  arma::vec::fixed<4> q_unit;
  if (!common::quat_normalize(q_orig, q_unit)) {
    return false;
  }

  const arma::uword n = x.n_elem;
  // Materialize transformed blocks in temporaries before writing back (alias-safe).
  const arma::mat::fixed<4, 4> P_qq_new =
    Jq * P(arma::span(0, 3), arma::span(0, 3)) * Jq.t();
  if (n == 4) {
    x.subvec(0, 3) = q_unit;
    P(arma::span(0, 3), arma::span(0, 3)) = P_qq_new;
    return true;
  }

  const arma::mat P_qs_new = Jq * P(arma::span(0, 3), arma::span(4, n - 1));
  const arma::mat P_sq_new = P(arma::span(4, n - 1), arma::span(0, 3)) * Jq.t();

  x.subvec(0, 3) = q_unit;
  P(arma::span(0, 3), arma::span(0, 3)) = P_qq_new;
  P(arma::span(0, 3), arma::span(4, n - 1)) = P_qs_new;
  P(arma::span(4, n - 1), arma::span(0, 3)) = P_sq_new;
  return true;
}

}  // namespace localslam
