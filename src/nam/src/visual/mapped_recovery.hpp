#ifndef NAM_VISUAL_MAPPED_RECOVERY_HPP
#define NAM_VISUAL_MAPPED_RECOVERY_HPP

// Projection-guided descriptor recovery of lost mapped landmarks (NAM-A3.5).
// Complements optical flow; does not replace it. No visual EKF correction.

#include "camera_time_prior.hpp"
#include "landmark_index.hpp"
#include "nam_config.hpp"
#include "projection_uncertainty.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/descriptor_extractor.hpp"
#include "visual/detection_mask.hpp"
#include "visual/landmark_descriptor_store.hpp"
#include "visual/mapped_projection.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace nam
{
namespace visual
{

enum class RecoveryRejectReason : std::uint8_t
{
  None = 0,
  Disabled = 1,
  MissingDescriptor = 2,
  MissingPrior = 3,
  InvalidProjection = 4,
  ExcessiveUncertainty = 5,
  TargetMask = 6,
  InvalidTargetMask = 7,
  EmptySearchRegion = 8,
  SearchTruncatedDeferred = 9,
  NoCandidates = 10,
  DescriptorRejected = 11,
  AmbiguousDescriptor = 12,
  GeometricRejected = 13,
  AssociationConflict = 14,
  CandidateTrackConflict = 15,
  AlreadyClaimed = 16,
  BudgetExhausted = 17,
  Cooldown = 18,
  SchedulingDeferred = 19,
  LandmarkRemoved = 20,
};

enum class RecoveryAcceptStatus : std::uint8_t
{
  Rejected = 0,
  Accepted = 1,
};

struct RecoveryAttemptResult
{
  LandmarkId landmark_id = 0;
  std::optional<TrackId> track_id;
  double predicted_u = std::numeric_limits<double>::quiet_NaN();
  double predicted_v = std::numeric_limits<double>::quiet_NaN();
  double observed_u = std::numeric_limits<double>::quiet_NaN();
  double observed_v = std::numeric_limits<double>::quiet_NaN();
  int descriptor_distance = -1;
  int second_best_distance = -1;
  double residual_u = std::numeric_limits<double>::quiet_NaN();
  double residual_v = std::numeric_limits<double>::quiet_NaN();
  double mahalanobis_d2 = std::numeric_limits<double>::quiet_NaN();
  double search_radius_px = 0.0;
  bool search_truncated = false;
  RecoveryAcceptStatus status = RecoveryAcceptStatus::Rejected;
  RecoveryRejectReason reject = RecoveryRejectReason::Disabled;
};

struct RecoveryBatchDiagnostics
{
  std::size_t eligible = 0;
  std::size_t scheduled = 0;
  std::size_t attempted = 0;
  std::size_t accepted = 0;
  std::size_t rejected_ambiguity = 0;
  std::size_t rejected_geometry = 0;
  std::size_t rejected_target = 0;
  std::size_t rejected_descriptor = 0;
  std::size_t search_truncated = 0;
  std::size_t deferred_budget = 0;
  std::size_t deferred_cooldown = 0;
  double recovery_time_s = 0.0;
};

struct RecoveryBatchResult
{
  std::vector<RecoveryAttemptResult> attempts;
  RecoveryBatchDiagnostics diagnostics;
};

// Axis-aligned search box from innovation covariance ellipse + radius clamps.
struct SearchRegion
{
  double u0 = 0.0;
  double v0 = 0.0;
  double u1 = 0.0;
  double v1 = 0.0;
  double radius_px = 0.0;
  bool truncated = false;
  bool valid = false;
  bool deferred_excessive = false;
};

SearchRegion build_recovery_search_region(
  double predicted_u,
  double predicted_v,
  const arma::mat::fixed<2, 2> & S,
  const MappedRecoveryConfig & cfg,
  int image_width,
  int image_height);

// Run bounded recovery for lost mapped landmarks. Mutates registry on accept
// (reactivate + refresh observation). Does not mutate NavigationFilter.
RecoveryBatchResult recover_lost_mapped_landmarks(
  const CameraFrame & frame,
  const CameraPriorResult & prior,
  const CameraModelConfig & calibration,
  const MappedProjectionBatch & projections,
  const arma::mat & P_camera,  // coherent camera-time augmented covariance
  const std::vector<LandmarkId> & landmark_ids,
  const std::vector<arma::vec::fixed<3>> & landmark_means,
  const std::unordered_map<LandmarkId, std::size_t> & landmark_state_index0_by_id,
  const ExclusionMask & target_exclusion,
  const LandmarkDescriptorStore & descriptors,
  CandidateTrackRegistry & registry,
  const MappedRecoveryConfig & cfg,
  const VisualMeasurementFileConfig & meas_cfg,
  std::unordered_map<LandmarkId, Timestamp> & last_attempt_stamp);

const char * to_string(RecoveryRejectReason r);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_MAPPED_RECOVERY_HPP
