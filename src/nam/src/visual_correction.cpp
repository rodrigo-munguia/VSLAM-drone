#include "visual_correction.hpp"

#include "covariance_math.hpp"
#include "nam_types.hpp"

#include <cmath>
#include <limits>

namespace nam
{
namespace
{

constexpr double kVisualCovSymmetryTol = 1e-10;

bool covariance_is_symmetric(const arma::mat & M, double tol)
{
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool measurement_covariance_is_pd(const arma::mat & R, double tol)
{
  if (!covariance_is_symmetric(R, kVisualCovSymmetryTol)) {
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

bool compute_visual_state_measurement_cross_covariance(
  const arma::mat & P,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t landmark_state_index0,
  arma::mat & C_out)
{
  const arma::uword D = P.n_rows;
  if (P.n_cols != D || H_R.n_rows != 2 || H_R.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      H_m.n_rows != 2 || H_m.n_cols != 3) {
    return false;
  }
  const arma::uword i0 = static_cast<arma::uword>(landmark_state_index0);
  if (i0 + 2 >= D || static_cast<int>(D) < kNavStateDim + 3) {
    return false;
  }
  if (!is_finite_mat(P) || !is_finite_mat(H_R) || !is_finite_mat(H_m)) {
    return false;
  }

  const arma::mat P_nav = P.cols(0, static_cast<arma::uword>(kNavStateDim - 1));
  const arma::mat P_lm = P.cols(i0, i0 + 2);
  C_out = P_nav * H_R.t() + P_lm * H_m.t();
  return is_finite_mat(C_out) && C_out.n_rows == D && C_out.n_cols == 2;
}

bool compute_visual_innovation_covariance(
  const arma::mat & C,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t landmark_state_index0,
  const arma::mat & R_uv,
  arma::mat & S_out)
{
  if (C.n_cols != 2 || H_R.n_rows != 2 || H_R.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      H_m.n_rows != 2 || H_m.n_cols != 3 || R_uv.n_rows != 2 || R_uv.n_cols != 2) {
    return false;
  }
  const arma::uword i0 = static_cast<arma::uword>(landmark_state_index0);
  if (i0 + 2 >= C.n_rows) {
    return false;
  }
  if (!is_finite_mat(C) || !is_finite_mat(H_R) || !is_finite_mat(H_m) || !is_finite_mat(R_uv)) {
    return false;
  }

  const arma::mat C_R = C.rows(0, static_cast<arma::uword>(kNavStateDim - 1));
  const arma::mat C_mi = C.rows(i0, i0 + 2);
  S_out = H_R * C_R + H_m * C_mi + R_uv;
  S_out = 0.5 * (S_out + S_out.t());
  return is_finite_mat(S_out);
}

bool solve_visual_kalman_gain(
  const arma::mat & C,
  const arma::mat & S,
  arma::mat & K_out)
{
  if (C.n_cols != S.n_rows || S.n_rows != S.n_cols || C.n_cols == 0) {
    return false;
  }
  arma::mat Kt;
  if (!arma::solve(Kt, S, C.t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  K_out = Kt.t();
  return is_finite_mat(K_out) && K_out.n_rows == C.n_rows && K_out.n_cols == C.n_cols;
}

void apply_visual_gain_policy(VisualUpdateMode mode, arma::mat & K)
{
  if (mode == VisualUpdateMode::MappingOnly &&
      K.n_rows >= static_cast<arma::uword>(kNavStateDim)) {
    K.rows(0, static_cast<arma::uword>(kNavStateDim - 1)).zeros();
  }
}

MeasurementUpdateResult apply_visual_low_rank_correction(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const arma::vec & innovation,
  const arma::mat & C,
  const arma::mat & S,
  const arma::mat & K_applied,
  VisualUpdateMode mode,
  const VisualCorrectionMathConfig & cfg,
  arma::vec & x_out,
  arma::mat & P_out)
{
  if (!cfg.gating.is_valid()) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  const arma::uword D = P_prior.n_rows;
  const arma::uword m = innovation.n_elem;
  if (P_prior.n_cols != D || x_prior.n_elem != D || C.n_rows != D || C.n_cols != m ||
      S.n_rows != m || S.n_cols != m || K_applied.n_rows != D || K_applied.n_cols != m) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (static_cast<int>(D) < kNavStateDim || m == 0) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!is_finite_vec(x_prior) || !is_finite_mat(P_prior) || !is_finite_vec(innovation) ||
      !is_finite_mat(C) || !is_finite_mat(S) || !is_finite_mat(K_applied)) {
    return make_status(MeasurementUpdateStatus::InvalidInput);
  }
  if (!measurement_covariance_is_pd(S, cfg.meas_cov_pd_tol)) {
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

  if (mode == VisualUpdateMode::MappingOnly) {
    // Exact navigation mean preservation under zero nav gain.
    if (arma::abs(K_applied.rows(0, static_cast<arma::uword>(kNavStateDim - 1))).max() >
        0.0) {
      return make_status(MeasurementUpdateStatus::NumericalFailure);
    }
  }

  arma::vec x_raw = x_prior + K_applied * innovation;
  if (!is_finite_vec(x_raw)) {
    return make_status(MeasurementUpdateStatus::NumericalFailure);
  }

  arma::mat P_RR_prior;
  if (mode == VisualUpdateMode::MappingOnly) {
    P_RR_prior = P_prior.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  }

  arma::mat P_raw =
    P_prior - K_applied * C.t() - C * K_applied.t() + K_applied * S * K_applied.t();
  if (mode == VisualUpdateMode::MappingOnly) {
    // Exact P_RR preservation before any symmetry cleanup on the rest.
    P_raw.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) = P_RR_prior;
    // Symmetrize landmark / cross blocks only: restore P_RR then symmetrize P_RM.
    P_raw.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) =
      0.5 * (P_raw.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) +
             P_raw.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1).t());
    P_raw.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1) =
      P_raw.submat(0, kNavStateDim, kNavStateDim - 1, D - 1).t();
    if (D > static_cast<arma::uword>(kNavStateDim)) {
      arma::mat P_MM = P_raw.submat(kNavStateDim, kNavStateDim, D - 1, D - 1);
      P_MM = 0.5 * (P_MM + P_MM.t());
      P_raw.submat(kNavStateDim, kNavStateDim, D - 1, D - 1) = P_MM;
    }
    P_raw.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) = P_RR_prior;
    x_raw.subvec(0, kNavStateDim - 1) = x_prior.subvec(0, kNavStateDim - 1);
  } else {
    P_raw = 0.5 * (P_raw + P_raw.t());
    if (!normalize_quaternion_state_covariance(x_raw, P_raw)) {
      return make_status(MeasurementUpdateStatus::NumericalFailure);
    }
    P_raw = 0.5 * (P_raw + P_raw.t());
    if (std::abs(arma::norm(x_raw.subvec(0, 3)) - 1.0) > kUnitQuatTol) {
      return make_status(MeasurementUpdateStatus::NumericalFailure);
    }
  }

  if (!is_finite_vec(x_raw) || !is_finite_mat(P_raw)) {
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
