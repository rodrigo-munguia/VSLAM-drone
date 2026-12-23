#ifndef NAM_VISUAL_CORRECTION_HPP
#define NAM_VISUAL_CORRECTION_HPP

// Visual landmark measurement correction (NAM-A2b.5).
//
// Modes (configured at construction; no runtime switch):
//   MappingOnly (0, default): K_nav rows exactly zero; x_R and P_RR preserved.
//   FullState   (1): conventional K = C S^{-1}; quat normalize after update.
//
// Both modes use complete C = P H^T and S = H P H^T + R with H = [H_R, …, H_mi, …].
// Low-rank Joseph-equivalent: P+ = P − K Cᵀ − C Kᵀ + K S Kᵀ.

#include "camera_model.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "navigation_measurements.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

#include <armadillo>
#include <cmath>
#include <cstddef>
#include <limits>

namespace nam
{

enum class VisualUpdateMode
{
  MappingOnly = 0,
  FullState = 1
};

inline bool visual_update_mode_is_valid(int mode)
{
  return mode == static_cast<int>(VisualUpdateMode::MappingOnly) ||
         mode == static_cast<int>(VisualUpdateMode::FullState);
}

struct VisualCorrectionConfig
{
  // 0 = MappingOnly (shipped default), 1 = FullState.
  int Visual_update_mode = 0;
  // Pixel measurement stddev [px]; squared once → default R_uv.
  double Sigma_cam_uv = 2.0;
  InnovationGatingConfig gating{};

  VisualCorrectionConfig()
  {
    gating.enabled = false;
    gating.nis_threshold = 9.21034;  // ~χ² 99%, 2 DOF
  }

  bool is_valid() const
  {
    return visual_update_mode_is_valid(Visual_update_mode) &&
           std::isfinite(Sigma_cam_uv) && Sigma_cam_uv > 0.0 &&
           std::isfinite(Sigma_cam_uv * Sigma_cam_uv) &&
           gating.is_valid();
  }

  VisualUpdateMode mode() const
  {
    return static_cast<VisualUpdateMode>(Visual_update_mode);
  }

  arma::mat::fixed<2, 2> default_R_uv() const
  {
    const double v = Sigma_cam_uv * Sigma_cam_uv;
    arma::mat::fixed<2, 2> R;
    R.zeros();
    R(0, 0) = v;
    R(1, 1) = v;
    return R;
  }
};

struct VisualMeasurementUpdateResult
{
  MeasurementUpdateStatus status = MeasurementUpdateStatus::InvalidInput;
  arma::vec innovation;
  double nis = std::numeric_limits<double>::quiet_NaN();
  arma::vec::fixed<2> predicted_pixel = arma::vec::fixed<2>(arma::fill::zeros);
  ProjectionStatus projection_status = ProjectionStatus::InvalidInput;

  bool accepted() const
  {
    return status == MeasurementUpdateStatus::Accepted;
  }

  bool has_innovation() const
  {
    return status == MeasurementUpdateStatus::Accepted ||
           status == MeasurementUpdateStatus::Gated;
  }
};

// Structured C = P(:,nav) H_Rᵀ + P(:,lm) H_mᵀ  ∈ ℝ^(D×2).
bool compute_visual_state_measurement_cross_covariance(
  const arma::mat & P,
  const arma::mat & H_R,   // 2×13
  const arma::mat & H_m,   // 2×3
  std::size_t landmark_state_index0,
  arma::mat & C_out);

// S = H_R C_R + H_m C_mi + R_uv  (complete innovation covariance).
bool compute_visual_innovation_covariance(
  const arma::mat & C,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t landmark_state_index0,
  const arma::mat & R_uv,
  arma::mat & S_out);

// K_full = C S^{-1} via solve. On failure K_out unchanged.
bool solve_visual_kalman_gain(
  const arma::mat & C,
  const arma::mat & S,
  arma::mat & K_out);

// Apply mode policy: MappingOnly zeros navigation gain rows in place.
void apply_visual_gain_policy(VisualUpdateMode mode, arma::mat & K);

struct VisualCorrectionMathConfig
{
  InnovationGatingConfig gating{};
  double meas_cov_pd_tol = 1e-12;
  double cov_symmetry_tol = 1e-10;
};

// Low-rank Joseph correction from precomputed C, S, applied K.
// Mode MappingOnly: no quat normalize; restore P_RR exactly after update.
// Mode FullState: normalize_quaternion_state_covariance on complete state.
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
  arma::mat & P_out);

}  // namespace nam

#endif  // NAM_VISUAL_CORRECTION_HPP
