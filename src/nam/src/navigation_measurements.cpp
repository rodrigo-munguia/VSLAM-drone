#include "navigation_measurements.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

arma::vec::fixed<2> predicted_position_xy(const NavigationState & state)
{
  const arma::vec::fixed<3> p = state.position_world();
  return arma::vec::fixed<2>({p(0), p(1)});
}

arma::vec::fixed<3> predicted_position_xyz(const NavigationState & state)
{
  return state.position_world();
}

arma::mat position_xy_jacobian()
{
  arma::mat H(2, kNavStateDim, arma::fill::zeros);
  H(0, kPosIdx0 + 0) = 1.0;  // p_x
  H(1, kPosIdx0 + 1) = 1.0;  // p_y
  return H;
}

arma::mat position_xyz_jacobian()
{
  arma::mat H(3, kNavStateDim, arma::fill::zeros);
  H.submat(0, kPosIdx0, 2, kPosIdx0 + 2) = arma::eye(3, 3);
  return H;
}

double predicted_altitude(const NavigationState & state)
{
  return state.position_world()(2);  // p_W,z
}

arma::mat altitude_jacobian()
{
  arma::mat H(1, kNavStateDim, arma::fill::zeros);
  H(0, kPosIdx0 + 2) = 1.0;  // p_z
  return H;
}

arma::vec::fixed<3> predicted_velocity_world(const NavigationState & state)
{
  return state.velocity_world();
}

arma::mat velocity_world_jacobian()
{
  arma::mat H(3, kNavStateDim, arma::fill::zeros);
  H.submat(0, kVelIdx0, 2, kVelIdx0 + 2) = arma::eye(3, 3);
  return H;
}

arma::mat::fixed<3, 4> attitude_vector_selector()
{
  arma::mat::fixed<3, 4> E;
  E.zeros();
  E(0, 1) = 1.0;
  E(1, 2) = 1.0;
  E(2, 3) = 1.0;
  return E;
}

arma::vec::fixed<3> relative_quaternion_observation(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned)
{
  const arma::vec::fixed<4> q_rel =
    quat_multiply(quat_conjugate(q_ref), q_measured_aligned);
  return arma::vec::fixed<3>({2.0 * q_rel(1), 2.0 * q_rel(2), 2.0 * q_rel(3)});
}

bool predicted_attitude_observation(
  const NavigationState & state,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<3> & h_out)
{
  if (!is_finite_vec(q_ref)) {
    return false;
  }
  arma::vec::fixed<4> q_n;
  if (!quat_normalize(state.quaternion(), q_n)) {
    return false;
  }
  const arma::vec::fixed<4> q_rel =
    quat_multiply(quat_conjugate(q_ref), q_n);
  h_out = arma::vec::fixed<3>(
    {2.0 * q_rel(1), 2.0 * q_rel(2), 2.0 * q_rel(3)});
  return is_finite_vec(h_out);
}

bool attitude_observation_jacobian(
  const NavigationState & state,
  const arma::vec::fixed<4> & q_ref,
  arma::mat & H_out)
{
  if (!is_finite_vec(q_ref)) {
    return false;
  }
  const arma::vec::fixed<4> q_prior = state.quaternion();
  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(q_prior, J_norm)) {
    return false;
  }

  const arma::mat::fixed<3, 4> E = attitude_vector_selector();
  const arma::mat::fixed<4, 4> L_c =
    quat_left_multiply_matrix(quat_conjugate(q_ref));
  const arma::mat::fixed<3, 4> H_q = 2.0 * E * L_c * J_norm;

  H_out = arma::mat(3, kNavStateDim, arma::fill::zeros);
  H_out.cols(kQuatIdx0, kQuatIdx0 + 3) = H_q;
  return is_finite_mat(H_out);
}

arma::mat::fixed<3, 3> attitude_noise_transform(
  const arma::vec::fixed<4> & q_rel)
{
  // T = s I + [r]_×  for q_rel = [s, r]
  const double s = q_rel(0);
  arma::vec::fixed<3> r;
  r(0) = q_rel(1);
  r(1) = q_rel(2);
  r(2) = q_rel(3);
  arma::mat::fixed<3, 3> I;
  I.eye();
  return s * I + skew3(r);
}

bool transform_attitude_observation_covariance(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<3, 3> & R_obs_out)
{
  if (!is_finite_vec(q_ref) || !is_finite_vec(q_measured_aligned) ||
      !is_finite_mat(R_theta)) {
    return false;
  }
  const arma::vec::fixed<4> q_rel =
    quat_multiply(quat_conjugate(q_ref), q_measured_aligned);
  const arma::mat::fixed<3, 3> T = attitude_noise_transform(q_rel);
  R_obs_out = T * R_theta * T.t();
  R_obs_out = 0.5 * (R_obs_out + R_obs_out.t());
  return is_finite_mat(R_obs_out);
}

bool prepare_aligned_attitude_measurement(
  const arma::vec::fixed<4> & q_measured,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<4> & q_aligned_out)
{
  if (!is_finite_vec(q_measured) || !is_finite_vec(q_ref)) {
    return false;
  }
  arma::vec::fixed<4> q_n;
  if (!quat_normalize(q_measured, q_n)) {
    return false;
  }
  arma::vec::fixed<4> q_ref_n;
  if (!quat_normalize(q_ref, q_ref_n)) {
    return false;
  }

  const double d = arma::dot(q_n, q_ref_n);
  if (!std::isfinite(d) || std::abs(d) < kAttitudeSignAmbiguityTol) {
    return false;  // ~180° / discontinuous sign boundary
  }

  q_aligned_out = quat_align_sign(q_n, q_ref_n);
  return true;
}

}  // namespace nam
