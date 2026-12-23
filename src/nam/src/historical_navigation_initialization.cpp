#include "historical_navigation_initialization.hpp"

#include "navigation_filter.hpp"
#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

namespace
{

bool positive_finite(double x)
{
  return std::isfinite(x) && x > 0.0;
}

bool covariance_is_symmetric(const arma::mat & M, double tol)
{
  if (M.n_rows != M.n_cols) {
    return false;
  }
  return arma::abs(M - M.t()).max() <= tol;
}

bool covariance_is_psd(const arma::mat & P, double tol)
{
  if (!covariance_is_symmetric(P, kCovSymmetryTol)) {
    return false;
  }
  arma::vec eigval;
  if (!arma::eig_sym(eigval, P)) {
    return false;
  }
  return eigval.min() >= -tol;
}

}  // namespace

bool HistoricalInitializationUncertaintyConfig::is_valid() const
{
  return positive_finite(sigma_att_x) && positive_finite(sigma_att_y) &&
         positive_finite(sigma_att_z) && positive_finite(sigma_pos_x) &&
         positive_finite(sigma_pos_y) && positive_finite(sigma_pos_z) &&
         positive_finite(sigma_v) && positive_finite(sigma_omega);
}

arma::mat::fixed<3, 3> HistoricalInitializationUncertaintyConfig::R_theta() const
{
  arma::mat::fixed<3, 3> R;
  R.zeros();
  R(0, 0) = sigma_att_x * sigma_att_x;
  R(1, 1) = sigma_att_y * sigma_att_y;
  R(2, 2) = sigma_att_z * sigma_att_z;
  return R;
}

arma::mat::fixed<3, 3> HistoricalInitializationUncertaintyConfig::P_position() const
{
  arma::mat::fixed<3, 3> P;
  P.zeros();
  P(0, 0) = sigma_pos_x * sigma_pos_x;
  P(1, 1) = sigma_pos_y * sigma_pos_y;
  P(2, 2) = sigma_pos_z * sigma_pos_z;
  return P;
}

arma::mat::fixed<3, 3> HistoricalInitializationUncertaintyConfig::P_velocity() const
{
  arma::mat::fixed<3, 3> P;
  P.zeros();
  const double v2 = sigma_v * sigma_v;
  P(0, 0) = v2;
  P(1, 1) = v2;
  P(2, 2) = v2;
  return P;
}

arma::mat::fixed<3, 3> HistoricalInitializationUncertaintyConfig::P_omega() const
{
  arma::mat::fixed<3, 3> P;
  P.zeros();
  const double w2 = sigma_omega * sigma_omega;
  P(0, 0) = w2;
  P(1, 1) = w2;
  P(2, 2) = w2;
  return P;
}

HistoricalInitAssemblyStatus build_historical_navigation_initial_estimate(
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  NavigationState & state_out,
  arma::mat & covariance_out,
  Timestamp & t0_out)
{
  if (!uncertainty.is_valid()) {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }
  if (!readiness.complete_ready()) {
    return HistoricalInitAssemblyStatus::IncompleteReadiness;
  }
  if (!timestamp_in_domain(readiness.candidate)) {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }
  if (!readiness.attitude.ok() || readiness.attitude.t0 != readiness.candidate) {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }

  arma::vec::fixed<3> p_W;
  arma::vec::fixed<3> v_W;
  p_W.zeros();
  v_W.zeros();

  if (readiness.position_path == PositionInitializationPath::Xyz) {
    if (!readiness.position_xyz.ok() ||
        readiness.position_xyz.t0 != readiness.candidate)
    {
      return HistoricalInitAssemblyStatus::IncompleteReadiness;
    }
    if (!is_finite_vec(readiness.position_xyz.p_W) ||
        !is_finite_vec(readiness.position_xyz.v_W))
    {
      return HistoricalInitAssemblyStatus::InvalidInput;
    }
    p_W = readiness.position_xyz.p_W;
    v_W = readiness.position_xyz.v_W;
  } else if (readiness.position_path == PositionInitializationPath::XyAltitude) {
    if (!readiness.has_assembled_translation) {
      HistoricalTranslationEstimate assembled;
      if (!readiness.split_position.try_assemble_complete(assembled)) {
        return HistoricalInitAssemblyStatus::IncompleteReadiness;
      }
      p_W = assembled.p_W;
      v_W = assembled.v_W;
    } else {
      p_W = readiness.assembled_translation.p_W;
      v_W = readiness.assembled_translation.v_W;
    }
    if (!readiness.split_position.horizontal.ok() ||
        !readiness.split_position.vertical.ok() ||
        readiness.split_position.horizontal.t0 != readiness.candidate ||
        readiness.split_position.vertical.t0 != readiness.candidate)
    {
      return HistoricalInitAssemblyStatus::IncompleteReadiness;
    }
    if (!is_finite_vec(p_W) || !is_finite_vec(v_W)) {
      return HistoricalInitAssemblyStatus::InvalidInput;
    }
  } else {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }

  arma::vec::fixed<4> q_init;
  if (!quat_normalize(readiness.attitude.q_initial, q_init)) {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }
  if (!is_finite_vec(q_init)) {
    return HistoricalInitAssemblyStatus::InvalidInput;
  }

  arma::mat::fixed<4, 4> P_qq;
  if (!construct_initial_quaternion_covariance(
        q_init, uncertainty.R_theta(), P_qq))
  {
    return HistoricalInitAssemblyStatus::NumericalFailure;
  }

  arma::vec::fixed<3> omega_init;
  omega_init.zeros();  // slope is diagnostic only

  NavigationState state;
  state.set_quaternion(q_init);
  state.set_omega_body(omega_init);
  state.set_position_world(p_W);
  state.set_velocity_world(v_W);

  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  P.submat(kQuatIdx0, kQuatIdx0, kQuatIdx0 + 3, kQuatIdx0 + 3) = P_qq;
  P.submat(kOmegaIdx0, kOmegaIdx0, kOmegaIdx0 + 2, kOmegaIdx0 + 2) =
    uncertainty.P_omega();
  P.submat(kPosIdx0, kPosIdx0, kPosIdx0 + 2, kPosIdx0 + 2) =
    uncertainty.P_position();
  P.submat(kVelIdx0, kVelIdx0, kVelIdx0 + 2, kVelIdx0 + 2) =
    uncertainty.P_velocity();
  P = 0.5 * (P + P.t());

  if (!is_finite_vec(state.x) || !is_finite_mat(P) ||
      !covariance_is_psd(P, kCovPsdTol))
  {
    return HistoricalInitAssemblyStatus::NumericalFailure;
  }

  state_out = state;
  covariance_out = P;
  t0_out = readiness.candidate;
  return HistoricalInitAssemblyStatus::Ok;
}

HistoricalInitAssemblyStatus build_historical_navigation_initial_estimate(
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  HistoricalNavigationInitialEstimate & estimate_out)
{
  NavigationState state;
  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  Timestamp t0 = 0;
  const auto st = build_historical_navigation_initial_estimate(
    readiness, uncertainty, state, P, t0);
  if (st != HistoricalInitAssemblyStatus::Ok) {
    // Atomic: leave estimate_out unchanged on failure.
    return st;
  }
  estimate_out.status = HistoricalInitAssemblyStatus::Ok;
  estimate_out.t0 = t0;
  estimate_out.state = state;
  estimate_out.covariance = P;
  return HistoricalInitAssemblyStatus::Ok;
}

HistoricalInitAssemblyStatus initialize_navigation_from_historical_estimate(
  NavigationFilter & filter,
  const HistoricalReadinessResult & readiness,
  const HistoricalInitializationUncertaintyConfig & uncertainty,
  Timestamp & committed_t0_out)
{
  NavigationState state;
  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  Timestamp t0 = 0;
  const auto st = build_historical_navigation_initial_estimate(
    readiness, uncertainty, state, P, t0);
  if (st != HistoricalInitAssemblyStatus::Ok) {
    return st;
  }
  if (!filter.initialize(state, P)) {
    return HistoricalInitAssemblyStatus::NumericalFailure;
  }
  committed_t0_out = t0;
  return HistoricalInitAssemblyStatus::Ok;
}

}  // namespace nam
