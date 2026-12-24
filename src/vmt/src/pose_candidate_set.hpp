#ifndef VMT_POSE_CANDIDATE_SET_HPP
#define VMT_POSE_CANDIDATE_SET_HPP

// Alternative map-frame pose candidates from one decoded observation
// (VMT-IMPL-A6b). IPPE alternatives are mutually exclusive hypotheses —
// never fused as independent measurements.

#include "direct_pose_ekf.hpp"
#include "map_marker_measurement.hpp"
#include "marker_identity.hpp"
#include "nav_types.hpp"

#include <string>
#include <vector>

namespace vmt
{

enum class CandidateGeometricReject
{
  None = 0,
  InvalidPose,
  InvalidCovariance,
  IdentityMismatch,
  TimestampMismatch,
  NonFinite,
};

struct PoseCandidateItem
{
  int candidate_index = -1;
  MapMarkerMeasurement measurement;
};

struct PoseCandidateSet
{
  MarkerIdentity identity;
  Timestamp stamp = 0;
  std::vector<PoseCandidateItem> candidates;
  // Measurement-time camera position (map ENU). Without it an observation adds
  // no viewpoint evidence.
  bool has_camera_position = false;
  Vec3d camera_position = Vec3d(0, 0, 0);
};

struct AmbiguityDiagnostics
{
  int usable_count = 0;
  double rmse_min = 0.0;
  double rmse_max = 0.0;
  double rmse_spread = 0.0;
  double max_position_separation_m = 0.0;
  double max_orientation_separation_rad = 0.0;
  double max_orientation_separation_deg = 0.0;
  // True when usable poses differ materially while RMSE remains close
  // (provisional thresholds from CandidateSelectionConfig).
  bool materially_ambiguous = false;
};

enum class CandidateRankingMode
{
  ReprojectionRmse = 0,
  MinimumNis = 1,
  InnovationLikelihood = 2,  // score = NIS + log(det(S))
};

struct CandidateSelectionConfig
{
  CandidateRankingMode ranking_mode = CandidateRankingMode::InnovationLikelihood;

  // Measurement gate (provisional; chi2_6 99% = 16.812).
  bool enable_nis_gate = true;
  double nis_threshold = kChi2_6_p99;

  // Ambiguity thresholds (provisional).
  double ambiguous_position_m = 0.10;
  double ambiguous_orientation_deg = 15.0;
  double ambiguous_rmse_spread_px = 1.0;

  // Init covariance inflation when materially ambiguous (tangent-space).
  bool inflate_init_covariance_when_ambiguous = true;
  double init_inflation_s_p = 1.0e-2;      // m² (via G position block)
  double init_inflation_s_theta = 5.0e-2;  // rad² (via G_q)

  // ConfirmationPolicy::LegacyCount only; ignored by the Evidence policy.
  int confirmation_accepted_count = 3;
  bool require_disambiguation_if_init_ambiguous = true;

  // Tentative recovery (reinit to lowest-RMSE when gate rejects persist).
  bool enable_tentative_recovery = true;
  int min_observation_rejects_before_recovery = 2;
  double recovery_orientation_deg = 30.0;
};

struct RankedCandidate
{
  int candidate_index = -1;
  int set_index = -1;  // index into PoseCandidateSet::candidates
  CandidateGeometricReject geometric_reject = CandidateGeometricReject::None;
  bool usable = false;
  bool evaluated = false;
  bool admissible = false;  // usable + gate pass (when gated)
  MeasurementEvaluation evaluation;
  double ranking_score = 0.0;
  double log_det_S = 0.0;
  bool log_det_valid = false;
  // Diagnostic snapshot of the map-frame measurement (A8b5; unused by ranking).
  bool has_pose = false;
  Vec3d p_MA = Vec3d(0, 0, 0);
  Quatd q_MA = Quatd(1, 0, 0, 0);  // wxyz
  double reprojection_rmse = 0.0;
  double projected_size_px = 0.0;
};

enum class ObservationProcessStatus
{
  Ok = 0,
  InvalidSet,
  NoUsableCandidates,
  TrackExists,
  TrackNotFound,
  DuplicateObservation,
  PredictFailed,
  AllCandidatesRejected,
  Applied,
  RecoveredAndApplied,
  Initialized,
  InitializationFailed,
};

struct ObservationProcessResult
{
  ObservationProcessStatus status = ObservationProcessStatus::InvalidSet;
  std::string message;
  AmbiguityDiagnostics ambiguity;
  std::vector<RankedCandidate> ranked;
  int selected_set_index = -1;
  int selected_candidate_index = -1;
  bool track_created = false;
  bool measurement_applied = false;
  bool recovered = false;
  bool observation_accepted = false;  // one visual observation accepted
  bool observation_rejected = false;  // one visual observation rejected
};

}  // namespace vmt

#endif  // VMT_POSE_CANDIDATE_SET_HPP
