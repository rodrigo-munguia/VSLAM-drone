#ifndef NAM_LANDMARK_INITIALIZATION_HPP
#define NAM_LANDMARK_INITIALIZATION_HPP

// Delayed triangulation → nav-dependent covariance → EKF augment (NAM-A4).

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "delayed_triangulation.hpp"
#include "landmark_augmentation.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "progressive_init.hpp"

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace nam
{

struct LandmarkInitializationConfig
{
  bool Landmark_init_enable = false;
  TriangulationConfig triangulation{};
  // Pixel stddev for conditional residual [px].
  double Sigma_init_uv = 2.0;
  // Base depth stddev [m]; inflated by 1/max(sin(parallax), sin_floor).
  double Sigma_init_depth = 1.0;
  double parallax_sin_floor = 0.02;
  // Absolute depth variance floor [m²].
  double depth_variance_floor = 0.25;
  int max_init_attempts_per_frame = 8;
  int max_grouped_births_per_frame = 4;
  // When true, skip full eig_sym on construction-based grouped augment.
  bool fast_construction_psd_checks = true;
  // Repeated filtered triangulation before promotion (NAM-QA-A1). Off = the
  // first eligible triangulation is promoted (Policy A).
  ProgressiveInitConfig progressive{};
  // Minimum horizontal world velocity for promotion (NAM-QA-A1b). Zero disables.
  // Filters continue while promotion is deferred; does not reset candidate state.
  double Landmark_init_min_velocity_mps = 0.0;
  // Maximum payload tilt rate √(ωx²+ωy²) [rad/s] for promotion (NAM-QA-A1c C2).
  // Zero disables. Uses NavigationState::omega_body() at the camera epoch.
  double Landmark_init_max_tilt_rate_radps = 0.03;

  bool is_valid() const;
};

struct LandmarkInitCandidate
{
  LandmarkId proposed_id = 0;
  std::vector<TriangulationView> views;
  // Optional: mark which view indices were consumed if accepted.
};

struct LandmarkInitProduct
{
  TriangulationStatus status = TriangulationStatus::InvalidInput;
  LandmarkId landmark_id = 0;
  arma::vec::fixed<3> position_world = arma::vec::fixed<3>(arma::fill::zeros);
  arma::mat cross_covariance;   // D×3
  arma::mat landmark_covariance;  // 3×3
  arma::mat J_R;                // 3×13
  arma::mat R_cond;             // 3×3 conditional residual
  TriangulationResult geometry{};
};

// Depth-ray Jacobian at the current navigation / camera pose:
//   m = p_WC + λ R_WC û(u,v)
// with λ = depth along camera Z (positive).
bool compute_depth_ray_initialization_jacobian(
  const NavigationState & nav,
  const CameraModelConfig & camera,
  double u,
  double v,
  double depth_m,
  arma::mat & J_R_3_by_13,
  arma::mat & J_nu_3_by_3);

// Build C, P_new, J_R, R_cond from current P using depth-ray model.
bool build_initialization_covariance(
  const arma::mat & P,
  const NavigationState & nav,
  const CameraModelConfig & camera,
  const TriangulationResult & geometry,
  double u_current,
  double v_current,
  const LandmarkInitializationConfig & cfg,
  arma::mat & C_out,
  arma::mat & P_new_out,
  arma::mat & J_R_out,
  arma::mat & R_cond_out);

// Evaluate one candidate: triangulate + covariance (does not mutate filter).
LandmarkInitProduct evaluate_landmark_initialization(
  const LandmarkInitCandidate & candidate,
  const CameraPoseHistory & poses,
  const arma::mat & P,
  const NavigationState & nav,
  const CameraModelConfig & camera,
  const LandmarkInitializationConfig & cfg);

struct GroupedLandmarkBirth
{
  LandmarkId id = 0;
  arma::vec::fixed<3> position = arma::vec::fixed<3>(arma::fill::zeros);
  arma::mat J_R;  // 3×13
  arma::mat R_cond;  // 3×3
};

// Grouped navigation-dependent augmentation (construction PSD when enabled).
LandmarkAugmentResult try_commit_grouped_landmark_augmentation(
  bool initialized,
  std::size_t max_landmarks,
  const arma::vec & x,
  const arma::mat & P,
  const std::vector<LandmarkSlot> & slots,
  const std::vector<GroupedLandmarkBirth> & births,
  bool fast_construction_psd_checks,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out);

}  // namespace nam

#endif  // NAM_LANDMARK_INITIALIZATION_HPP
