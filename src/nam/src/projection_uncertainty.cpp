#include "projection_uncertainty.hpp"

#include <cmath>

namespace nam
{
namespace
{

constexpr double kSymTol = 1e-10;
constexpr double kPsdTol = 1e-10;
constexpr double kPdTol = 1e-12;

bool matrix_symmetric(const arma::mat & M, double tol)
{
  if (M.n_rows != M.n_cols || M.n_rows == 0) {
    return false;
  }
  const double scale = std::max(1.0, arma::abs(M).max());
  return arma::abs(M - M.t()).max() <= tol * scale;
}

bool matrix_psd(const arma::mat & M, double tol)
{
  arma::mat S = 0.5 * (M + M.t());
  arma::vec eigval;
  if (!arma::eig_sym(eigval, S)) {
    return false;
  }
  return eigval.min() >= -tol;
}

bool matrix_pd(const arma::mat & M, double tol)
{
  if (!matrix_symmetric(M, kSymTol)) {
    return false;
  }
  arma::mat S = 0.5 * (M + M.t());
  arma::mat L;
  if (arma::chol(L, S, "lower")) {
    return true;
  }
  arma::vec eigval;
  if (!arma::eig_sym(eigval, S)) {
    return false;
  }
  return eigval.min() > tol;
}

}  // namespace

const char * to_string(ProjectionUncertaintyStatus s)
{
  switch (s) {
    case ProjectionUncertaintyStatus::Ok: return "Ok";
    case ProjectionUncertaintyStatus::InvalidInput: return "InvalidInput";
    case ProjectionUncertaintyStatus::InvalidBlocks: return "InvalidBlocks";
    case ProjectionUncertaintyStatus::InvalidJacobians: return "InvalidJacobians";
    case ProjectionUncertaintyStatus::NotFinite: return "NotFinite";
    case ProjectionUncertaintyStatus::NotSymmetric: return "NotSymmetric";
    case ProjectionUncertaintyStatus::NotPositiveSemidefinite:
      return "NotPositiveSemidefinite";
    case ProjectionUncertaintyStatus::InnovationNotPositiveDefinite:
      return "InnovationNotPositiveDefinite";
    case ProjectionUncertaintyStatus::NumericalFailure: return "NumericalFailure";
    case ProjectionUncertaintyStatus::LandmarkMissing: return "LandmarkMissing";
  }
  return "Unknown";
}

bool extract_landmark_covariance_blocks(
  const arma::mat & P_camera,
  std::size_t landmark_state_index0,
  LandmarkCovarianceBlocks & blocks_out)
{
  const arma::uword D = P_camera.n_rows;
  if (P_camera.n_cols != D || D < static_cast<arma::uword>(kNavStateDim + 3)) {
    return false;
  }
  const arma::uword i0 = static_cast<arma::uword>(landmark_state_index0);
  if (i0 < static_cast<arma::uword>(kNavStateDim) || i0 + 2 >= D) {
    return false;
  }
  if ((i0 - static_cast<arma::uword>(kNavStateDim)) %
        static_cast<arma::uword>(kLandmarkDim) !=
      0)
  {
    return false;
  }
  if (!is_finite_mat(P_camera)) {
    return false;
  }

  blocks_out.P_RR = P_camera.submat(
    0, 0,
    static_cast<arma::uword>(kNavStateDim - 1),
    static_cast<arma::uword>(kNavStateDim - 1));
  blocks_out.P_Rm = P_camera.submat(
    0, i0,
    static_cast<arma::uword>(kNavStateDim - 1), i0 + 2);
  blocks_out.P_mR = P_camera.submat(
    i0, 0,
    i0 + 2, static_cast<arma::uword>(kNavStateDim - 1));
  blocks_out.P_mm = P_camera.submat(i0, i0, i0 + 2, i0 + 2);

  // Coherence: P_mR should match P_Rmᵀ within numerical symmetry of P.
  if (!is_finite_mat(blocks_out.P_RR) || !is_finite_mat(blocks_out.P_Rm) ||
      !is_finite_mat(blocks_out.P_mR) || !is_finite_mat(blocks_out.P_mm))
  {
    return false;
  }
  return true;
}

bool compute_projected_pixel_covariance(
  const arma::mat & H_R,
  const arma::mat & H_m,
  const LandmarkCovarianceBlocks & blocks,
  arma::mat::fixed<2, 2> & Sigma_out)
{
  if (H_R.n_rows != 2 || H_R.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      H_m.n_rows != 2 || H_m.n_cols != 3 ||
      blocks.P_RR.n_rows != static_cast<arma::uword>(kNavStateDim) ||
      blocks.P_RR.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      blocks.P_Rm.n_rows != static_cast<arma::uword>(kNavStateDim) ||
      blocks.P_Rm.n_cols != 3 ||
      blocks.P_mR.n_rows != 3 ||
      blocks.P_mR.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      blocks.P_mm.n_rows != 3 || blocks.P_mm.n_cols != 3)
  {
    return false;
  }
  if (!is_finite_mat(H_R) || !is_finite_mat(H_m) ||
      !is_finite_mat(blocks.P_RR) || !is_finite_mat(blocks.P_Rm) ||
      !is_finite_mat(blocks.P_mR) || !is_finite_mat(blocks.P_mm))
  {
    return false;
  }

  const arma::mat Sigma =
    H_R * blocks.P_RR * H_R.t() +
    H_R * blocks.P_Rm * H_m.t() +
    H_m * blocks.P_mR * H_R.t() +
    H_m * blocks.P_mm * H_m.t();
  if (Sigma.n_rows != 2 || Sigma.n_cols != 2 || !is_finite_mat(Sigma)) {
    return false;
  }
  Sigma_out = 0.5 * (Sigma + Sigma.t());
  return true;
}

bool compute_projection_innovation_covariance(
  const arma::mat::fixed<2, 2> & Sigma_projection,
  const arma::mat & R_uv,
  arma::mat::fixed<2, 2> & S_out)
{
  if (R_uv.n_rows != 2 || R_uv.n_cols != 2 || !is_finite_mat(R_uv) ||
      !is_finite_mat(Sigma_projection))
  {
    return false;
  }
  const arma::mat S = Sigma_projection + R_uv;
  S_out = 0.5 * (S + S.t());
  return is_finite_mat(S_out);
}

bool mahalanobis_distance_squared(
  const arma::vec::fixed<2> & residual,
  const arma::mat::fixed<2, 2> & S,
  double & d2_out)
{
  if (!is_finite_vec(residual) || !is_finite_mat(S)) {
    return false;
  }
  arma::mat::fixed<2, 2> Ssym = 0.5 * (S + S.t());
  arma::vec y;
  // Solve S y = r without forming S^{-1}.
  if (!arma::solve(y, arma::mat(Ssym), arma::vec(residual), arma::solve_opts::likely_sympd)) {
    if (!arma::solve(y, arma::mat(Ssym), arma::vec(residual))) {
      return false;
    }
  }
  if (!is_finite_vec(y) || y.n_elem != 2) {
    return false;
  }
  d2_out = arma::as_scalar(residual.t() * y);
  return std::isfinite(d2_out);
}

bool projected_covariance_is_valid(
  const arma::mat::fixed<2, 2> & Sigma,
  double symmetry_tol,
  double psd_tol)
{
  if (!is_finite_mat(Sigma)) {
    return false;
  }
  if (!matrix_symmetric(Sigma, symmetry_tol)) {
    return false;
  }
  return matrix_psd(Sigma, psd_tol);
}

bool innovation_covariance_is_pd(
  const arma::mat::fixed<2, 2> & S,
  double symmetry_tol,
  double pd_tol)
{
  (void)symmetry_tol;
  return matrix_pd(S, pd_tol);
}

bool dense_projected_pixel_covariance(
  const arma::mat & P_camera,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t landmark_state_index0,
  arma::mat::fixed<2, 2> & Sigma_out)
{
  const arma::uword D = P_camera.n_rows;
  if (P_camera.n_cols != D ||
      H_R.n_rows != 2 || H_R.n_cols != static_cast<arma::uword>(kNavStateDim) ||
      H_m.n_rows != 2 || H_m.n_cols != 3)
  {
    return false;
  }
  const arma::uword i0 = static_cast<arma::uword>(landmark_state_index0);
  if (i0 + 2 >= D) {
    return false;
  }
  arma::mat H = arma::zeros(2, D);
  H.cols(0, static_cast<arma::uword>(kNavStateDim - 1)) = H_R;
  H.cols(i0, i0 + 2) = H_m;
  const arma::mat Sigma = H * P_camera * H.t();
  if (!is_finite_mat(Sigma) || Sigma.n_rows != 2 || Sigma.n_cols != 2) {
    return false;
  }
  Sigma_out = 0.5 * (Sigma + Sigma.t());
  return true;
}

ProjectedLandmarkUncertainty compute_landmark_projection_uncertainty(
  LandmarkId landmark_id,
  const NavigationState & nav_camera,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  const arma::mat & P_camera,
  std::size_t landmark_state_index0,
  const arma::mat & R_uv)
{
  ProjectedLandmarkUncertainty out;
  out.landmark_id = landmark_id;

  if (!nav_camera.has_exact_nav_dimension() || !nav_camera.is_finite() ||
      !nav_camera.quaternion_norm_ok() || !is_finite_vec(m_W) ||
      !validate_camera_model(model) || R_uv.n_rows != 2 || R_uv.n_cols != 2)
  {
    out.status = ProjectionUncertaintyStatus::InvalidInput;
    return out;
  }

  LandmarkCovarianceBlocks blocks;
  if (!extract_landmark_covariance_blocks(
        P_camera, landmark_state_index0, blocks))
  {
    out.status = ProjectionUncertaintyStatus::InvalidBlocks;
    return out;
  }

  LandmarkProjectionJacobians jac;
  if (!compute_landmark_projection_jacobians(nav_camera, m_W, model, jac)) {
    out.status = ProjectionUncertaintyStatus::InvalidJacobians;
    out.geometric_status = jac.status;
    return out;
  }
  out.geometric_status = jac.status;
  out.predicted_pixel = jac.pixel;

  arma::mat::fixed<2, 2> Sigma;
  if (!compute_projected_pixel_covariance(jac.H_R, jac.H_m, blocks, Sigma)) {
    out.status = ProjectionUncertaintyStatus::NumericalFailure;
    return out;
  }
  if (!is_finite_mat(Sigma)) {
    out.status = ProjectionUncertaintyStatus::NotFinite;
    return out;
  }
  if (!matrix_symmetric(Sigma, kSymTol)) {
    out.status = ProjectionUncertaintyStatus::NotSymmetric;
    out.Sigma_projection = Sigma;
    return out;
  }
  if (!matrix_psd(Sigma, kPsdTol)) {
    out.status = ProjectionUncertaintyStatus::NotPositiveSemidefinite;
    out.Sigma_projection = Sigma;
    return out;
  }
  out.Sigma_projection = Sigma;

  arma::mat::fixed<2, 2> S;
  if (!compute_projection_innovation_covariance(Sigma, R_uv, S)) {
    out.status = ProjectionUncertaintyStatus::NumericalFailure;
    return out;
  }
  if (!matrix_pd(S, kPdTol)) {
    out.status = ProjectionUncertaintyStatus::InnovationNotPositiveDefinite;
    out.S = S;
    out.has_innovation_covariance = true;
    return out;
  }
  out.S = S;
  out.has_innovation_covariance = true;
  out.status = ProjectionUncertaintyStatus::Ok;
  return out;
}

}  // namespace nam
