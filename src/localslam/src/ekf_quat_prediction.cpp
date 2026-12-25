#include "ekf_quat_prediction.hpp"

#include "../../common/Transforms/quaternion_math.hpp"

#include <cmath>

namespace localslam
{
namespace
{

bool finite_dt_tau(double delta_t, double Tau_r, double Tau_p)
{
  return std::isfinite(delta_t) && delta_t >= 0.0 &&
         std::isfinite(Tau_r) && Tau_r > 0.0 &&
         std::isfinite(Tau_p) && Tau_p > 0.0;
}

}  // namespace

bool quat_nav_to_body_nominal_transition(
  const arma::vec & x_prior,
  double delta_t,
  double Tau_r,
  double Tau_p,
  arma::vec & x_next)
{
  if (x_prior.n_elem < 13 || !x_prior.is_finite() ||
      !finite_dt_tau(delta_t, Tau_r, Tau_p)) {
    return false;
  }

  const arma::vec::fixed<4> q_prior = x_prior.subvec(0, 3);
  const arma::vec::fixed<3> omega = x_prior.subvec(4, 6);
  const arma::vec::fixed<3> p = x_prior.subvec(7, 9);
  const arma::vec::fixed<3> v = x_prior.subvec(10, 12);

  // Reject invalid attitude; do not substitute identity.
  arma::vec::fixed<4> q_check;
  if (!common::quat_normalize(q_prior, q_check)) {
    return false;
  }

  arma::vec::fixed<4> delta_q;
  if (!common::quat_exp_map(-omega * delta_t, delta_q)) {
    return false;
  }

  // q_raw = Exp(-ω Δt) ⊗ q_prior  (left composition; ambient prior allowed)
  const arma::vec::fixed<4> q_raw = common::quat_multiply(delta_q, q_prior);
  arma::vec::fixed<4> q_next;
  if (!common::quat_normalize(q_raw, q_next)) {
    return false;
  }

  // R(q) math util → LocalSLAM Rn2r; Rr2n = R(q).t() for position.
  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(q_prior, Rn2r)) {
    return false;
  }
  const arma::mat::fixed<3, 3> Rr2n = Rn2r.t();

  const double kr = 1.0 / Tau_r;
  const double kp = 1.0 / Tau_p;

  x_next = x_prior;
  x_next.subvec(0, 3) = q_next;
  x_next.subvec(4, 6) = (1.0 - kr * delta_t) * omega;
  x_next.subvec(7, 9) = p + Rr2n * v * delta_t;
  x_next.subvec(10, 12) = (1.0 - kp * delta_t) * v;
  // landmarks x_next(13:) already copied from x_prior
  return x_next.is_finite();
}

bool Jac_quat_nav_to_body_noise_driven_model(
  const arma::vec & x_prior,
  double delta_t,
  double Tau_r,
  double Tau_p,
  arma::mat::fixed<13, 13> & Jfx,
  arma::mat::fixed<13, 6> & Jfu)
{
  if (x_prior.n_elem < 13 || !x_prior.is_finite() ||
      !finite_dt_tau(delta_t, Tau_r, Tau_p)) {
    return false;
  }

  const arma::vec::fixed<4> q_prior = x_prior.subvec(0, 3);
  const arma::vec::fixed<3> omega = x_prior.subvec(4, 6);
  const arma::vec::fixed<3> v = x_prior.subvec(10, 12);

  arma::vec::fixed<4> q_check;
  if (!common::quat_normalize(q_prior, q_check)) {
    return false;
  }

  const arma::vec::fixed<3> phi = -omega * delta_t;
  arma::vec::fixed<4> delta_q;
  if (!common::quat_exp_map(phi, delta_q)) {
    return false;
  }

  // Matches nominal: q_raw = delta_q ⊗ q_prior (ambient), then normalize.
  const arma::vec::fixed<4> q_raw = common::quat_multiply(delta_q, q_prior);

  arma::mat::fixed<4, 4> J_n;
  if (!common::quat_normalize_jacobian(q_raw, J_n)) {
    return false;
  }

  arma::mat::fixed<4, 3> J_exp;
  if (!common::quat_exp_map_jacobian(phi, J_exp)) {
    return false;
  }

  const arma::mat::fixed<4, 4> L_delta =
    common::quat_left_multiply_matrix(delta_q);
  const arma::mat::fixed<4, 4> R_q =
    common::quat_right_multiply_matrix(q_prior);

  // F_qq = J_n(q_raw) * L(delta_q)
  // F_qω = -Δt * J_n(q_raw) * R_mult(q_prior) * J_Exp(φ),  φ = -ω Δt
  const arma::mat::fixed<4, 4> F_qq = J_n * L_delta;
  const arma::mat::fixed<4, 3> F_qomega = (-delta_t) * (J_n * R_q * J_exp);

  // F_pq = Δt * ∂(R(q)ᵀ v)/∂q  (A2 ambient jacobian; R util normalizes)
  arma::mat::fixed<3, 4> J_RTv;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(
        q_prior, v, J_RTv)) {
    return false;
  }

  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(q_prior, Rn2r)) {
    return false;
  }
  const arma::mat::fixed<3, 3> Rr2n = Rn2r.t();

  const double kr = 1.0 / Tau_r;
  const double kp = 1.0 / Tau_p;
  arma::mat::fixed<3, 3> I3;
  I3.eye();

  Jfx.zeros();
  Jfx(arma::span(0, 3), arma::span(0, 3)) = F_qq;
  Jfx(arma::span(0, 3), arma::span(4, 6)) = F_qomega;
  Jfx(arma::span(4, 6), arma::span(4, 6)) = (1.0 - kr * delta_t) * I3;
  Jfx(arma::span(7, 9), arma::span(7, 9)) = I3;
  Jfx(arma::span(7, 9), arma::span(0, 3)) = J_RTv * delta_t;
  Jfx(arma::span(7, 9), arma::span(10, 12)) = Rr2n * delta_t;
  Jfx(arma::span(10, 12), arma::span(10, 12)) = (1.0 - kp * delta_t) * I3;

  // Same noise injection slots as Euler (ω and v indices unchanged).
  Jfu.zeros();
  Jfu(arma::span(4, 6), arma::span(0, 2)) = I3;
  Jfu(arma::span(10, 12), arma::span(3, 5)) = I3;

  return Jfx.is_finite() && Jfu.is_finite();
}

}  // namespace localslam
