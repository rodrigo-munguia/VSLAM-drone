#ifndef NAM_LANDMARK_INIT_ORCHESTRATOR_HPP
#define NAM_LANDMARK_INIT_ORCHESTRATOR_HPP

// Production candidate → triangulation → grouped augment → promotion (NAM-A4),
// with grouped replacement of expendable landmarks at capacity (NAM-A5).

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "landmark_initialization.hpp"
#include "map_management.hpp"
#include "navigation_filter.hpp"
#include "progressive_init.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/image_motion.hpp"
#include "visual/mapped_projection.hpp"

#include <cstdint>
#include <limits>
#include <vector>

namespace nam
{

struct LandmarkInitDiagnostics
{
  std::uint64_t attempts = 0;
  std::uint64_t successes = 0;
  std::uint64_t rejected_parallax = 0;
  std::uint64_t rejected_baseline = 0;
  std::uint64_t rejected_other = 0;
  std::uint64_t capacity_blocks = 0;
  // Ready geometrically but deferred by Landmark_init_min_velocity_mps (QA-A1b).
  std::uint64_t velocity_deferred = 0;
  // Ready geometrically but deferred by Landmark_init_max_tilt_rate_radps (QA-A1c).
  std::uint64_t tilt_rate_deferred = 0;
};

// One committed birth, for offline analysis (NAM-QA-A1). The filtered fields are
// NaN / 0 under Policy A. Parallax and reprojection describe the triangulation
// of the birth frame; depth is that of the inserted position.
struct LandmarkBirthTelemetry
{
  Timestamp stamp = 0;
  visual::TrackId track_id = 0;
  LandmarkId landmark_id = 0;
  arma::vec::fixed<3> position = arma::vec::fixed<3>(arma::fill::zeros);
  double rho_filtered = std::numeric_limits<double>::quiet_NaN();
  double alpha_filtered = std::numeric_limits<double>::quiet_NaN();
  int valid_count = 0;
  double parallax_raw_rad = 0.0;
  double depth_current_m = 0.0;
  double reprojection_rmse_px = 0.0;
  // Estimated horizontal world velocity at the promotion epoch [m/s] (QA-A1b).
  double v_horizontal_mps = 0.0;
  // Estimated payload tilt rate √(ωx²+ωy²) [rad/s] at the promotion epoch (QA-A1c).
  double tilt_rate_radps = 0.0;
  // Native pixels at birth (QA-A2a Gate B / T1–T2 diagnostics).
  Timestamp stamp_anchor = 0;
  double u_anchor = std::numeric_limits<double>::quiet_NaN();
  double v_anchor = std::numeric_limits<double>::quiet_NaN();
  double u_curr = std::numeric_limits<double>::quiet_NaN();
  double v_curr = std::numeric_limits<double>::quiet_NaN();
};

// Map-management inputs of one initialization epoch (NAM-A5).
struct MapManagementContext
{
  const MapManagementConfig & config;
  LandmarkManagementTable & table;
  MapManagementDiagnostics & diagnostics;
  // Optional soft ranking inputs from the front end at the same epoch.
  const visual::MappedProjectionBatch * projections = nullptr;
  visual::ImageMotionEstimate image_motion{};
};

// Updates visibility / tracking statistics of every managed landmark after the
// front end processed the frame at `stamp`. Landmarks projecting onto the
// target exclusion mask are occluded, not lost, so they collect no failures.
void update_landmark_management_from_frontend(
  LandmarkManagementTable & table,
  const visual::MappedProjectionBatch & projections,
  const visual::ImageMotionEstimate & image_motion,
  const visual::CandidateTrackRegistry & registry,
  const visual::ExclusionMask & target_exclusion,
  const CameraIntrinsics & intrinsics,
  const MapManagementConfig & cfg,
  Timestamp stamp);

// Attempt bounded autonomous initializations at a camera epoch.
// Does not re-use current-frame observations as VisualFrame corrections.
//
// Without management (null, or Map_management_enable false) initialization
// stops at capacity. With management a full map never blocks evaluation: when
// N + L exceeds the capacity, expendable landmarks are removed and the births
// augmented as one transaction; births that still do not fit are deferred.
//
// With cfg.progressive enabled and a bank, eligible triangulations feed the bank
// and only its Ready estimates are born (Policy B). Candidates keep feeding it
// after the birth quota is filled, still bounded by max_init_attempts_per_frame.
// The caller configures the bank and prunes it to the active candidates.
std::size_t run_autonomous_landmark_initialization(
  NavigationFilter & filter,
  visual::CandidateTrackRegistry & registry,
  CameraPoseHistory & pose_history,
  const CameraModelConfig & camera,
  Timestamp current_stamp,
  const LandmarkInitializationConfig & cfg,
  LandmarkId & next_landmark_id_io,
  LandmarkInitDiagnostics & diag_inout,
  std::vector<visual::TrackId> * promoted_tracks_out = nullptr,
  MapManagementContext * management = nullptr,
  ProgressiveInitBank * progressive_bank = nullptr,
  std::vector<LandmarkBirthTelemetry> * births_out = nullptr);

}  // namespace nam

#endif  // NAM_LANDMARK_INIT_ORCHESTRATOR_HPP
