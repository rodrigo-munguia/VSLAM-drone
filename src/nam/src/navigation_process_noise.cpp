#include "navigation_process_noise.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

double second_integrated_decay(double lambda, double dt)
{
  // b(λ,0) = 0 for any finite λ; b(0,dt) = ½ dt².
  if (dt == 0.0) {
    return 0.0;
  }
  if (lambda == 0.0) {
    return 0.5 * dt * dt;
  }

  const double z = lambda * dt;
  if (std::abs(z) < kSecondDecaySmallZ) {
    // (z + expm1(-z))/z² = 1/2 − z/6 + z²/24 − z³/120 + z⁴/720 + O(z⁵)
    const double z2 = z * z;
    const double z3 = z2 * z;
    const double z4 = z2 * z2;
    const double series =
      0.5 - z / 6.0 + z2 / 24.0 - z3 / 120.0 + z4 / 720.0;
    return dt * dt * series;
  }

  // Exact: b = dt² (z + expm1(-z)) / z² = (dt − a)/λ
  return dt * dt * (z + std::expm1(-z)) / (z * z);
}

bool predict_navigation_state_with_acceleration(
  const NavigationState & prior,
  const AccelerationDisturbance & disturbance,
  double dt,
  const MotionModelConfig & config,
  NavigationState & predicted)
{
  if (!prior.has_exact_nav_dimension() || !prior.is_finite() ||
      !prior.quaternion_norm_ok()) {
    return false;
  }
  if (!disturbance.has_exact_dimension() || !disturbance.is_finite()) {
    return false;
  }
  if (!std::isfinite(dt) || dt < 0.0) {
    return false;
  }
  if (!config.is_valid()) {
    return false;
  }

  // Original prior / disturbance — never use already-propagated values.
  const arma::vec::fixed<4> q_prior = prior.quaternion();
  const arma::vec::fixed<3> omega_prior = prior.omega_body();
  const arma::vec::fixed<3> p_prior = prior.position_world();
  const arma::vec::fixed<3> v_prior = prior.velocity_world();
  const arma::vec::fixed<3> alpha_B = disturbance.alpha_body();
  const arma::vec::fixed<3> accel_W = disturbance.accel_world();

  const double d_omega = decay(config.lambda_omega, dt);
  const double d_v = decay(config.lambda_v, dt);
  const double a_omega = integrated_decay(config.lambda_omega, dt);
  const double a_v = integrated_decay(config.lambda_v, dt);
  const double b_omega = second_integrated_decay(config.lambda_omega, dt);
  const double b_v = second_integrated_decay(config.lambda_v, dt);

  if (!std::isfinite(d_omega) || !std::isfinite(d_v) ||
      !std::isfinite(a_omega) || !std::isfinite(a_v) ||
      !std::isfinite(b_omega) || !std::isfinite(b_v)) {
    return false;
  }

  // Integrated rotation-vector approximation (exact for parallel ω, α):
  //   φ = a_ω ω⁻ + b_ω α_B
  const arma::vec::fixed<3> phi = a_omega * omega_prior + b_omega * alpha_B;

  arma::vec::fixed<4> delta_q;
  if (!quat_exp_map(phi, delta_q)) {
    return false;
  }

  const arma::vec::fixed<4> q_composed = quat_multiply(q_prior, delta_q);
  arma::vec::fixed<4> q_next;
  if (!quat_normalize(q_composed, q_next)) {
    return false;
  }

  const arma::vec::fixed<3> omega_next =
    d_omega * omega_prior + a_omega * alpha_B;
  const arma::vec::fixed<3> p_next =
    p_prior + a_v * v_prior + b_v * accel_W;
  const arma::vec::fixed<3> v_next = d_v * v_prior + a_v * accel_W;

  if (!is_finite_vec(q_next) || !is_finite_vec(omega_next) ||
      !is_finite_vec(p_next) || !is_finite_vec(v_next)) {
    return false;
  }

  NavigationState out;
  out.set_quaternion(q_next);
  out.set_omega_body(omega_next);
  out.set_position_world(p_next);
  out.set_velocity_world(v_next);
  predicted = out;
  return true;
}

bool compute_navigation_noise_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  arma::mat & G_out)
{
  // Same domain as the acceleration-driven transition at n = 0.
  if (!prior.has_exact_nav_dimension() || !prior.is_finite() ||
      !prior.quaternion_norm_ok()) {
    return false;
  }
  if (!std::isfinite(dt) || dt < 0.0) {
    return false;
  }
  if (!config.is_valid()) {
    return false;
  }

  const arma::vec::fixed<4> q_prior = prior.quaternion();
  const arma::vec::fixed<3> omega_prior = prior.omega_body();

  const double a_omega = integrated_decay(config.lambda_omega, dt);
  const double a_v = integrated_decay(config.lambda_v, dt);
  const double b_omega = second_integrated_decay(config.lambda_omega, dt);
  const double b_v = second_integrated_decay(config.lambda_v, dt);

  if (!std::isfinite(a_omega) || !std::isfinite(a_v) ||
      !std::isfinite(b_omega) || !std::isfinite(b_v)) {
    return false;
  }

  // Intermediates from the ORIGINAL prior at n = 0 (φ₀ = a_ω ω⁻).
  // Do not substitute predicted attitude / rates.
  const arma::vec::fixed<3> phi0 = a_omega * omega_prior;

  arma::vec::fixed<4> delta_q;
  if (!quat_exp_map(phi0, delta_q)) {
    return false;
  }

  const arma::vec::fixed<4> u = quat_multiply(q_prior, delta_q);

  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(u, J_norm)) {
    return false;
  }

  arma::mat::fixed<4, 3> J_exp;
  if (!quat_exp_map_jacobian(phi0, J_exp)) {
    return false;
  }

  // G_qα = b_ω J_norm(u) L(q⁻) J_exp(φ₀)
  const arma::mat::fixed<4, 4> L_q = quat_left_multiply_matrix(q_prior);
  const arma::mat::fixed<4, 3> G_q_alpha = b_omega * J_norm * L_q * J_exp;

  arma::mat::fixed<3, 3> I3;
  I3.eye();

  arma::mat G(kNavStateDim, kNoiseDim, arma::fill::zeros);
  G.submat(kQuatIdx0, kAlphaIdx0,
    kQuatIdx0 + kQuatDim - 1, kAlphaIdx0 + kAlphaDim - 1) = G_q_alpha;
  G.submat(kOmegaIdx0, kAlphaIdx0,
    kOmegaIdx0 + kOmegaDim - 1, kAlphaIdx0 + kAlphaDim - 1) = a_omega * I3;
  G.submat(kPosIdx0, kAccelIdx0,
    kPosIdx0 + kPosDim - 1, kAccelIdx0 + kAccelDim - 1) = b_v * I3;
  G.submat(kVelIdx0, kAccelIdx0,
    kVelIdx0 + kVelDim - 1, kAccelIdx0 + kAccelDim - 1) = a_v * I3;

  if (!is_finite_mat(G)) {
    return false;
  }

  G_out = G;
  return true;
}

bool compute_acceleration_noise_covariance(
  const AccelerationNoiseConfig & noise_config,
  arma::mat & Qn_out)
{
  if (!noise_config.is_valid()) {
    return false;
  }

  arma::mat::fixed<3, 3> I3;
  I3.eye();
  const double var_alpha = noise_config.sigma_alpha * noise_config.sigma_alpha;
  const double var_accel = noise_config.sigma_accel * noise_config.sigma_accel;

  arma::mat Qn(kNoiseDim, kNoiseDim, arma::fill::zeros);
  Qn.submat(kAlphaIdx0, kAlphaIdx0,
    kAlphaIdx0 + kAlphaDim - 1, kAlphaIdx0 + kAlphaDim - 1) = var_alpha * I3;
  Qn.submat(kAccelIdx0, kAccelIdx0,
    kAccelIdx0 + kAccelDim - 1, kAccelIdx0 + kAccelDim - 1) = var_accel * I3;

  if (!is_finite_mat(Qn)) {
    return false;
  }

  Qn_out = Qn;
  return true;
}

bool compute_navigation_process_covariance(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & motion_config,
  const AccelerationNoiseConfig & noise_config,
  arma::mat & Qd_out)
{
  arma::mat G;
  if (!compute_navigation_noise_jacobian(prior, dt, motion_config, G)) {
    return false;
  }

  arma::mat Qn;
  if (!compute_acceleration_noise_covariance(noise_config, Qn)) {
    return false;
  }

  const arma::mat Qd = G * Qn * G.t();
  if (!is_finite_mat(Qd)) {
    return false;
  }

  Qd_out = Qd;
  return true;
}

}  // namespace nam
