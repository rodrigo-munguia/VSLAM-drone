#include "measurement_correction.hpp"

#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "nam_types.hpp"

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

MeasurementUpdateResult make_status(MeasurementUpdateStatus status)
{
  MeasurementUpdateResult r;
  r.status = status;
  return r;
}

}  // namespace

MeasurementUpdateResult apply_nav_prefix_measurement_correction(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const arma::vec & innovation,
  const arma::mat & H_nav,
  const arma::mat & R,
  const LinearMeasurementCorrectionConfig & cfg,
  arma::vec & x_out,
  arma::mat & P_out)
{
  if (!cfg.gating.is_valid()) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(x_prior) || !is_finite_mat(P_prior) ||
      !is_finite_vec(innovation) || !is_finite_mat(H_nav) || !is_finite_mat(R)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  const arma::uword D = P_prior.n_rows;
  if (P_prior.n_cols != D || static_cast<int>(x_prior.n_elem) != static_cast<int>(D)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (static_cast<int>(D) < kNavStateDim) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (H_nav.n_rows != innovation.n_elem ||
      H_nav.n_cols != static_cast<arma::uword>(kNavStateDim)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (R.n_rows != innovation.n_elem || R.n_cols != innovation.n_elem) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!measurement_covariance_is_pd(R, cfg.meas_cov_pd_tol)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }

  const arma::mat P_RR = P_prior.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  arma::mat S = H_nav * P_RR * H_nav.t() + R;
  S = 0.5 * (S + S.t());
  if (!is_finite_mat(S) || !measurement_covariance_is_pd(S, cfg.meas_cov_pd_tol)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  arma::vec y_nis;
  if (!arma::solve(y_nis, S, innovation, arma::solve_opts::likely_sympd)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }
  const double nis = arma::as_scalar(innovation.t() * y_nis);
  if (!std::isfinite(nis)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  MeasurementUpdateResult gated;
  gated.innovation = innovation;
  gated.nis = nis;
  if (cfg.gating.enabled && nis > cfg.gating.nis_threshold) {
    gated.status = MeasurementUpdateStatus::Gated;
    return gated;
  }

  const arma::mat P_nav_cols =
    P_prior.cols(0, static_cast<arma::uword>(kNavStateDim - 1));
  const arma::mat C = P_nav_cols * H_nav.t();

  arma::mat Kt;
  if (!arma::solve(Kt, S, C.t(), arma::solve_opts::likely_sympd)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }
  const arma::mat K = Kt.t();
  if (!is_finite_mat(K)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  arma::vec x_raw = x_prior + K * innovation;
  if (!is_finite_vec(x_raw)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  arma::mat P_raw = P_prior - K * C.t() - C * K.t() + K * S * K.t();
  P_raw = 0.5 * (P_raw + P_raw.t());
  if (!is_finite_mat(P_raw)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  if (!normalize_quaternion_state_covariance(x_raw, P_raw)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }
  P_raw = 0.5 * (P_raw + P_raw.t());

  if (!is_finite_vec(x_raw) || !is_finite_mat(P_raw)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }
  if (std::abs(arma::norm(x_raw.subvec(0, 3)) - 1.0) > kUnitQuatTol) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  x_out = std::move(x_raw);
  P_out = std::move(P_raw);

  MeasurementUpdateResult ok;
  ok.status = MeasurementUpdateStatus::Accepted;
  ok.innovation = innovation;
  ok.nis = nis;
  return ok;
}

}  // namespace nam