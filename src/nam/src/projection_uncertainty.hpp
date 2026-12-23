#ifndef NAM_PROJECTION_UNCERTAINTY_HPP
#define NAM_PROJECTION_UNCERTAINTY_HPP

// Camera-time mapped-landmark projection uncertainty (NAM-A3.5 Gate P).
//
// Reuses validated visual Jacobians (NAM-A2b.4) and the structured innovation
// products (NAM-A2b.5). All covariance blocks must come from one coherent
// camera-time temporary (or committed) prior — do not mix P_RR(t_c) with
// unpropagated P_Rm(t_a).
//
// Σ_proj = H_R P_RR H_Rᵀ + H_R P_Rm H_mᵀ + H_m P_mR H_Rᵀ + H_m P_mm H_mᵀ
// S      = Σ_proj + R_uv
//
// Does not apply visual EKF correction.

#include "camera_model.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "visual_jacobians.hpp"

#include <armadillo>
#include <cstdint>
#include <limits>

namespace nam
{

enum class ProjectionUncertaintyStatus : std::uint8_t
{
  Ok = 0,
  InvalidInput = 1,
  InvalidBlocks = 2,
  InvalidJacobians = 3,
  NotFinite = 4,
  NotSymmetric = 5,
  NotPositiveSemidefinite = 6,
  InnovationNotPositiveDefinite = 7,
  NumericalFailure = 8,
  LandmarkMissing = 9,
};

struct LandmarkCovarianceBlocks
{
  arma::mat P_RR;  // 13×13
  arma::mat P_Rm;  // 13×3
  arma::mat P_mR;  // 3×13
  arma::mat P_mm;  // 3×3
};

struct ProjectedLandmarkUncertainty
{
  ProjectionUncertaintyStatus status = ProjectionUncertaintyStatus::InvalidInput;
  LandmarkId landmark_id = 0;
  arma::mat::fixed<2, 2> Sigma_projection = arma::mat::fixed<2, 2>(arma::fill::zeros);
  arma::mat::fixed<2, 2> S = arma::mat::fixed<2, 2>(arma::fill::zeros);
  arma::vec::fixed<2> predicted_pixel = arma::vec::fixed<2>(arma::fill::zeros);
  bool has_innovation_covariance = false;
  ProjectionStatus geometric_status = ProjectionStatus::InvalidInput;

  bool ok() const { return status == ProjectionUncertaintyStatus::Ok; }
};

// Extract P_RR, P_Rm_i, P_m_iR, P_mm_i from one coherent augmented covariance.
// landmark_state_index0 is the first state index of the landmark (13+3*slot).
bool extract_landmark_covariance_blocks(
  const arma::mat & P_camera,
  std::size_t landmark_state_index0,
  LandmarkCovarianceBlocks & blocks_out);

// Σ_proj from blocks and validated Jacobians. Symmetrized. Does not include R_uv.
bool compute_projected_pixel_covariance(
  const arma::mat & H_R,
  const arma::mat & H_m,
  const LandmarkCovarianceBlocks & blocks,
  arma::mat::fixed<2, 2> & Sigma_out);

// S = Σ_proj + R_uv (symmetrized).
bool compute_projection_innovation_covariance(
  const arma::mat::fixed<2, 2> & Sigma_projection,
  const arma::mat & R_uv,
  arma::mat::fixed<2, 2> & S_out);

// d² = rᵀ S^{-1} r via stable solve. Returns false on numerical failure.
bool mahalanobis_distance_squared(
  const arma::vec::fixed<2> & residual,
  const arma::mat::fixed<2, 2> & S,
  double & d2_out);

// Numerical validity of a 2×2 projected covariance (finite, symmetric, PSD).
bool projected_covariance_is_valid(
  const arma::mat::fixed<2, 2> & Sigma,
  double symmetry_tol = 1e-10,
  double psd_tol = 1e-10);

// Innovation covariance must be PD for geometric gating / Mahalanobis.
bool innovation_covariance_is_pd(
  const arma::mat::fixed<2, 2> & S,
  double symmetry_tol = 1e-10,
  double pd_tol = 1e-12);

// Full camera-time projection uncertainty for one landmark.
// P_camera must be the coherent camera-time augmented covariance.
ProjectedLandmarkUncertainty compute_landmark_projection_uncertainty(
  LandmarkId landmark_id,
  const NavigationState & nav_camera,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  const arma::mat & P_camera,
  std::size_t landmark_state_index0,
  const arma::mat & R_uv);

// Dense reference: H_dense (2×D) P H_denseᵀ — for independent verification.
bool dense_projected_pixel_covariance(
  const arma::mat & P_camera,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t landmark_state_index0,
  arma::mat::fixed<2, 2> & Sigma_out);

const char * to_string(ProjectionUncertaintyStatus s);

}  // namespace nam

#endif  // NAM_PROJECTION_UNCERTAINTY_HPP
