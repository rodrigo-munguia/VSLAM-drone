#include "navigation_jacobians.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

bool compute_navigation_transition_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  arma::mat & F_out)
{
  // Same mathematical domain as predict_navigation_state.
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

  // Original prior components — never substitute predicted values.
  const arma::vec::fixed<4> q_prior = prior.quaternion();
  const arma::vec::fixed<3> omega_prior = prior.omega_body();

  const double d_omega = decay(config.lambda_omega, dt);
  const double d_v = decay(config.lambda_v, dt);
  const double a_omega = integrated_decay(config.lambda_omega, dt);
  const double a_v = integrated_decay(config.lambda_v, dt);

  if (!std::isfinite(d_omega) || !std::isfinite(d_v) ||
      !std::isfinite(a_omega) || !std::isfinite(a_v)) {
    return false;
  }

  // Intermediates from the prior (same as the nominal transition).
  const arma::vec::fixed<3> phi = a_omega * omega_prior;

  arma::vec::fixed<4> delta_q;
  if (!quat_exp_map(phi, delta_q)) {
    return false;
  }

  const arma::vec::fixed<4> u = quat_multiply(q_prior, delta_q);

  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(u, J_norm)) {
    return false;
  }

  arma::mat::fixed<4, 3> J_exp;
  if (!quat_exp_map_jacobian(phi, J_exp)) {
    return false;
  }

  // F_qq = J_norm(u) * R_mult(delta_q)
  // F_qω = a_ω * J_norm(u) * L(q_prior) * J_exp(φ)
  const arma::mat::fixed<4, 4> R_delta = quat_right_multiply_matrix(delta_q);
  const arma::mat::fixed<4, 4> L_q = quat_left_multiply_matrix(q_prior);
  const arma::mat::fixed<4, 4> F_qq = J_norm * R_delta;
  const arma::mat::fixed<4, 3> F_qomega = a_omega * J_norm * L_q * J_exp;

  arma::mat::fixed<3, 3> I3;
  I3.eye();

  arma::mat F(kNavStateDim, kNavStateDim, arma::fill::zeros);

  F.submat(kQuatIdx0, kQuatIdx0,
    kQuatIdx0 + kQuatDim - 1, kQuatIdx0 + kQuatDim - 1) = F_qq;
  F.submat(kQuatIdx0, kOmegaIdx0,
    kQuatIdx0 + kQuatDim - 1, kOmegaIdx0 + kOmegaDim - 1) = F_qomega;

  F.submat(kOmegaIdx0, kOmegaIdx0,
    kOmegaIdx0 + kOmegaDim - 1, kOmegaIdx0 + kOmegaDim - 1) = d_omega * I3;

  F.submat(kPosIdx0, kPosIdx0,
    kPosIdx0 + kPosDim - 1, kPosIdx0 + kPosDim - 1) = I3;
  F.submat(kPosIdx0, kVelIdx0,
    kPosIdx0 + kPosDim - 1, kVelIdx0 + kVelDim - 1) = a_v * I3;
  F.submat(kVelIdx0, kVelIdx0,
    kVelIdx0 + kVelDim - 1, kVelIdx0 + kVelDim - 1) = d_v * I3;

  if (!is_finite_mat(F)) {
    return false;
  }

  F_out = F;
  return true;
}

}  // namespace nam
