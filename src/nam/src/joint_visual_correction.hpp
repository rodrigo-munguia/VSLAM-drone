#ifndef NAM_JOINT_VISUAL_CORRECTION_HPP
#define NAM_JOINT_VISUAL_CORRECTION_HPP

// Joint VisualFrame EKF correction (NAM-A3.8).
// One common prior linearization; one joint S / K / state-covariance update.
// MappingOnly uses an optimized block Joseph-equivalent that leaves P_RR untouched.

#include "camera_model.hpp"
#include "visual_correction.hpp"
#include "visual_frame_observations.hpp"

#include <armadillo>
#include <cstddef>
#include <limits>
#include <vector>

namespace nam
{

class NavigationFilter;

struct JointVisualObservationBlock
{
  LandmarkId landmark_id = 0;
  std::size_t state_index0 = 0;
  arma::vec::fixed<2> z = arma::vec::fixed<2>(arma::fill::zeros);
  arma::vec::fixed<2> h = arma::vec::fixed<2>(arma::fill::zeros);
  arma::mat::fixed<2, 13> H_R;
  arma::mat::fixed<2, 3> H_m;
  arma::mat::fixed<2, 2> R_uv;
};

struct JointVisualCorrectionResult
{
  VisualFrameCorrectionStatus status = VisualFrameCorrectionStatus::Failed;
  std::uint64_t accepted_corrections = 0;  // landmarks in joint update
  std::uint64_t rejected_observations = 0;
  std::uint64_t gated_observations = 0;
  std::uint64_t numerical_failures = 0;
  double joint_nis = std::numeric_limits<double>::quiet_NaN();
  arma::uword measurement_dim = 0;
};

// Assemble admitted observations at the current filter prior (common linearization).
// Applies per-observation geometric checks and optional per-obs NIS gating.
// Rejected observations are marked on `frame` and excluded from `blocks`.
bool assemble_joint_visual_observations(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model,
  std::vector<JointVisualObservationBlock> & blocks_out,
  JointVisualCorrectionResult & stats);

// Structured C ∈ R^(D×k), k=2M: C_i = P(:,R) H_R,iᵀ + P(:,m_i) H_m,iᵀ
bool compute_joint_visual_cross_covariance(
  const arma::mat & P,
  const std::vector<JointVisualObservationBlock> & blocks,
  arma::mat & C_out);

// S = H C + R (full off-diagonal innovation correlations; R block-diagonal).
bool compute_joint_visual_innovation_covariance(
  const arma::mat & C,
  const std::vector<JointVisualObservationBlock> & blocks,
  arma::mat & S_out);

// Optimized MappingOnly / FullState joint correction on (x,P).
// MappingOnly: x_R and P_RR preserved exactly; P_RM ← P_RM − C_R K_Mᵀ;
//              P_MM ← P_MM − K_M C_Mᵀ (symmetrized).
// FullState: K = C S⁻¹; x ← x + K r; P ← P − K Cᵀ (symmetrized) + quat normalize.
MeasurementUpdateStatus apply_joint_visual_correction(
  arma::vec & x,
  arma::mat & P,
  const std::vector<JointVisualObservationBlock> & blocks,
  const arma::mat & C,
  const arma::mat & S,
  VisualUpdateMode mode,
  const VisualCorrectionMathConfig & cfg,
  double * joint_nis_out = nullptr);

// Production VisualFrame path: admit → assemble → one joint correction.
VisualFrameCorrectionResult apply_visual_frame_corrections_joint(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model);

// Dense Joseph reference for tests (does not reuse production downdate).
bool joint_visual_dense_joseph_reference(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const std::vector<JointVisualObservationBlock> & blocks,
  VisualUpdateMode mode,
  arma::vec & x_out,
  arma::mat & P_out);

}  // namespace nam

#endif  // NAM_JOINT_VISUAL_CORRECTION_HPP
