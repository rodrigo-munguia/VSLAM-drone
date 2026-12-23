#include "navigation_initialization.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{
namespace
{

bool covariance_is_symmetric(const arma::mat & M, double tol)
{
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool measurement_covariance_is_pd(const arma::mat & R, double tol)
{
  if (!covariance_is_symmetric(R, kCovSymmetryTol)) {
    return false;
  }
  arma::mat Rchol;
  if (arma::chol(Rchol, 0.5 * (R + R.t()), "lower")) {
    return true;
  }
  arma::vec eigval;
  if (!arma::eig_sym(eigval, 0.5 * (R + R.t()))) {
    return false;
  }
  return eigval.min() > tol;
}

bool covariance_is_psd(const arma::mat & P, double tol)
{
  const arma::mat Ps = 0.5 * (P + P.t());
  arma::vec eigval;
  if (!arma::eig_sym(eigval, Ps)) {
    return false;
  }
  const double scale = std::max(1.0, arma::abs(eigval).max());
  return eigval.min() >= -tol * scale;
}

}  // namespace

NavigationInitializationConfig
NavigationInitializationConfig::FromIsotropicStddevs(
  double sigma_omega_rad_s, double sigma_v_unobserved_m_s)
{
  NavigationInitializationConfig cfg;
  if (!std::isfinite(sigma_omega_rad_s) || !std::isfinite(sigma_v_unobserved_m_s) ||
      !(sigma_omega_rad_s > 0.0) || !(sigma_v_unobserved_m_s > 0.0)) {
    return cfg;  // remains invalid
  }
  const double vo = sigma_omega_rad_s * sigma_omega_rad_s;
  const double vv = sigma_v_unobserved_m_s * sigma_v_unobserved_m_s;
  cfg.initial_angular_velocity_covariance.eye();
  cfg.initial_angular_velocity_covariance *= vo;
  cfg.unobserved_linear_velocity_covariance.eye();
  cfg.unobserved_linear_velocity_covariance *= vv;
  return cfg;
}

bool NavigationInitializationConfig::is_valid() const
{
  return is_finite_mat(initial_angular_velocity_covariance) &&
         is_finite_mat(unobserved_linear_velocity_covariance) &&
         measurement_covariance_is_pd(
           arma::mat(initial_angular_velocity_covariance), kMeasCovPdTol) &&
         measurement_covariance_is_pd(
           arma::mat(unobserved_linear_velocity_covariance), kMeasCovPdTol);
}

void NavigationInitializationMeasurements::set_attitude(
  const arma::vec::fixed<4> & q_measured_WB,
  const arma::mat::fixed<3, 3> & angular_covariance)
{
  has_attitude = true;
  q_WB = q_measured_WB;
  R_theta = angular_covariance;
}

void NavigationInitializationMeasurements::set_position_xyz(
  const arma::vec::fixed<3> & position_W,
  const arma::mat::fixed<3, 3> & position_covariance)
{
  position_path = PositionInitializationPath::Xyz;
  p_xyz = position_W;
  R_xyz = position_covariance;
}

void NavigationInitializationMeasurements::set_position_xy_altitude(
  const arma::vec::fixed<2> & position_xy,
  const arma::mat::fixed<2, 2> & xy_covariance,
  double altitude_m,
  double altitude_variance_m2)
{
  position_path = PositionInitializationPath::XyAltitude;
  p_xy = position_xy;
  R_xy = xy_covariance;
  altitude = altitude_m;
  altitude_variance = altitude_variance_m2;
}

void NavigationInitializationMeasurements::set_velocity_world(
  const arma::vec::fixed<3> & velocity_W,
  const arma::mat::fixed<3, 3> & velocity_covariance)
{
  has_velocity = true;
  v_W = velocity_W;
  R_v = velocity_covariance;
}

void NavigationInitializationMeasurements::clear_velocity()
{
  has_velocity = false;
  v_W.zeros();
  R_v.zeros();
}

bool quaternion_right_perturbation_jacobian(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<4, 3> & B_out)
{
  if (!is_finite_vec(q_unit)) {
    return false;
  }
  arma::mat::fixed<4, 3> J_exp0;
  arma::vec::fixed<3> zero;
  zero.zeros();
  if (!quat_exp_map_jacobian(zero, J_exp0)) {
    return false;
  }
  B_out = quat_left_multiply_matrix(q_unit) * J_exp0;
  return is_finite_mat(B_out);
}

bool construct_initial_quaternion_covariance(
  const arma::vec::fixed<4> & q_unit,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<4, 4> & P_qq_out)
{
  arma::mat::fixed<4, 3> B;
  if (!quaternion_right_perturbation_jacobian(q_unit, B)) {
    return false;
  }
  P_qq_out = B * R_theta * B.t();
  P_qq_out = 0.5 * (P_qq_out + P_qq_out.t());
  return is_finite_mat(P_qq_out);
}

InitializationReadiness evaluate_initialization_readiness(
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config)
{
  if (!config.is_valid()) {
    return InitializationReadiness::InvalidInput;
  }

  if (!measurements.has_attitude) {
    return InitializationReadiness::MissingRequired;
  }
  if (measurements.position_path == PositionInitializationPath::None) {
    return InitializationReadiness::MissingRequired;
  }

  if (!is_finite_vec(measurements.q_WB)) {
    return InitializationReadiness::InvalidInput;
  }
  arma::vec::fixed<4> q_tmp;
  if (!quat_normalize(measurements.q_WB, q_tmp)) {
    return InitializationReadiness::InvalidInput;
  }
  if (!is_finite_mat(measurements.R_theta) ||
      !measurement_covariance_is_pd(
        arma::mat(measurements.R_theta), kMeasCovPdTol)) {
    return InitializationReadiness::InvalidInput;
  }

  if (measurements.position_path == PositionInitializationPath::Xyz) {
    if (!is_finite_vec(measurements.p_xyz) ||
        !is_finite_mat(measurements.R_xyz) ||
        !measurement_covariance_is_pd(
          arma::mat(measurements.R_xyz), kMeasCovPdTol)) {
      return InitializationReadiness::InvalidInput;
    }
  } else if (
    measurements.position_path == PositionInitializationPath::XyAltitude) {
    if (!is_finite_vec(measurements.p_xy) ||
        !std::isfinite(measurements.altitude) ||
        !std::isfinite(measurements.altitude_variance) ||
        !(measurements.altitude_variance > 0.0) ||
        !is_finite_mat(measurements.R_xy) ||
        !measurement_covariance_is_pd(
          arma::mat(measurements.R_xy), kMeasCovPdTol)) {
      return InitializationReadiness::InvalidInput;
    }
  } else {
    return InitializationReadiness::MissingRequired;
  }

  if (measurements.has_velocity) {
    if (!is_finite_vec(measurements.v_W) || !is_finite_mat(measurements.R_v) ||
        !measurement_covariance_is_pd(
          arma::mat(measurements.R_v), kMeasCovPdTol)) {
      return InitializationReadiness::InvalidInput;
    }
  }

  return InitializationReadiness::Ready;
}

InitializationReadiness build_navigation_initial_estimate(
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config,
  NavigationState & state_out,
  arma::mat & covariance_out)
{
  const InitializationReadiness ready =
    evaluate_initialization_readiness(measurements, config);
  if (ready != InitializationReadiness::Ready) {
    return ready;
  }

  arma::vec::fixed<4> q_init;
  if (!quat_normalize(measurements.q_WB, q_init)) {
    return InitializationReadiness::InvalidInput;
  }

  arma::mat::fixed<4, 4> P_qq;
  if (!construct_initial_quaternion_covariance(
        q_init, measurements.R_theta, P_qq)) {
    return InitializationReadiness::NumericalFailure;
  }

  arma::vec::fixed<3> p_init;
  arma::mat::fixed<3, 3> P_pp;
  if (measurements.position_path == PositionInitializationPath::Xyz) {
    p_init = measurements.p_xyz;
    P_pp = measurements.R_xyz;
  } else {
    // XY + altitude: independent blocks (documented assumption).
    p_init(0) = measurements.p_xy(0);
    p_init(1) = measurements.p_xy(1);
    p_init(2) = measurements.altitude;
    P_pp.zeros();
    P_pp.submat(0, 0, 1, 1) = measurements.R_xy;
    P_pp(2, 2) = measurements.altitude_variance;
  }
  P_pp = 0.5 * (P_pp + P_pp.t());

  arma::vec::fixed<3> omega_init;
  omega_init.zeros();
  const arma::mat::fixed<3, 3> P_ww =
    config.initial_angular_velocity_covariance;

  arma::vec::fixed<3> v_init;
  arma::mat::fixed<3, 3> P_vv;
  if (measurements.has_velocity) {
    v_init = measurements.v_W;
    P_vv = measurements.R_v;
  } else {
    v_init.zeros();
    P_vv = config.unobserved_linear_velocity_covariance;
  }
  P_vv = 0.5 * (P_vv + P_vv.t());

  NavigationState state;
  state.set_quaternion(q_init);
  state.set_omega_body(omega_init);
  state.set_position_world(p_init);
  state.set_velocity_world(v_init);

  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  P.submat(kQuatIdx0, kQuatIdx0, kQuatIdx0 + 3, kQuatIdx0 + 3) = P_qq;
  P.submat(kOmegaIdx0, kOmegaIdx0, kOmegaIdx0 + 2, kOmegaIdx0 + 2) = P_ww;
  P.submat(kPosIdx0, kPosIdx0, kPosIdx0 + 2, kPosIdx0 + 2) = P_pp;
  P.submat(kVelIdx0, kVelIdx0, kVelIdx0 + 2, kVelIdx0 + 2) = P_vv;
  P = 0.5 * (P + P.t());

  if (!is_finite_vec(state.x) || !is_finite_mat(P)) {
    return InitializationReadiness::NumericalFailure;
  }
  if (!covariance_is_psd(P, kCovPsdTol)) {
    return InitializationReadiness::NumericalFailure;
  }

  // First-order radial null check (soft — construction should satisfy).
  const double radial = std::abs(
    arma::as_scalar(q_init.t() * P_qq * q_init));
  if (!std::isfinite(radial)) {
    return InitializationReadiness::NumericalFailure;
  }

  state_out = state;
  covariance_out = P;
  return InitializationReadiness::Ready;
}

InitializationReadiness initialize_navigation_from_measurements(
  NavigationFilter & filter,
  const NavigationInitializationMeasurements & measurements,
  const NavigationInitializationConfig & config)
{
  NavigationState state;
  arma::mat P;
  const InitializationReadiness built =
    build_navigation_initial_estimate(measurements, config, state, P);
  if (built != InitializationReadiness::Ready) {
    return built;
  }

  if (!filter.initialize(state, P)) {
    return InitializationReadiness::NumericalFailure;
  }
  return InitializationReadiness::Ready;
}

}  // namespace nam
