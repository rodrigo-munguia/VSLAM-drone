#ifndef NAM_VISUAL_CANDIDATE_TRACK_REGISTRY_HPP
#define NAM_VISUAL_CANDIDATE_TRACK_REGISTRY_HPP

// Unified visual-track registry: candidate tracks (NAM-A3.3) and mapped-track
// lifecycle (NAM-A3.4b). TrackId ≠ LandmarkId ≠ OpenCV index.
// No Cartesian geometry / EKF indices / descriptors. LandmarkId identity is
// owned by the estimator; the registry only records the track association.

#include "landmark_index.hpp"
#include "nam_config.hpp"
#include "timestamp.hpp"
#include "visual/feature_detector.hpp"
#include "visual/optical_flow_tracker.hpp"
#include "visual/track_id.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace nam
{
namespace visual
{

enum class CandidateTrackState : std::uint8_t
{
  NewlyDetected = 0,
  ActiveCandidate = 1,
  Retired = 2,
};

struct CandidateObservation
{
  Timestamp acquisition_stamp = 0;
  double u = 0.0;
  double v = 0.0;
  std::uint64_t calibration_generation = 0;
  double forward_backward_error = std::numeric_limits<double>::quiet_NaN();
};

struct CandidateTrack
{
  TrackId id = 0;
  CandidateTrackState state = CandidateTrackState::NewlyDetected;
  Timestamp first_stamp = 0;
  Timestamp latest_stamp = 0;
  double u = 0.0;
  double v = 0.0;
  double u_prev = 0.0;
  double v_prev = 0.0;
  std::uint32_t age_frames = 0;
  std::uint32_t successful_observations = 0;
  std::uint64_t calibration_generation = 0;
  std::string optical_frame;
  TrackingRejectionReason last_reject =
    TrackingRejectionReason::Accepted;
  // Bounded history: preserves birth observation; drops intermediate when full.
  std::deque<CandidateObservation> history;
};

enum class MappedTrackState : std::uint8_t
{
  ActiveMapped = 0,
  LostMapped = 1,
  Retired = 2,
};

struct MappedTrack
{
  TrackId id = 0;
  LandmarkId landmark_id = 0;
  MappedTrackState state = MappedTrackState::ActiveMapped;
  Timestamp first_stamp = 0;
  Timestamp latest_stamp = 0;  // last accepted observation
  double u = 0.0;
  double v = 0.0;
  double u_prev = 0.0;
  double v_prev = 0.0;
  std::uint32_t age_frames = 0;
  std::uint32_t successful_observations = 0;
  std::uint64_t calibration_generation = 0;
  std::string optical_frame;
  TrackingRejectionReason last_reject =
    TrackingRejectionReason::Accepted;
  // Same bounding policy as CandidateTrack::history.
  std::deque<CandidateObservation> history;
  // Latest predicted pixel; NaN when none.
  double last_predicted_u = std::numeric_limits<double>::quiet_NaN();
  double last_predicted_v = std::numeric_limits<double>::quiet_NaN();
  // Order of the most recent loss (0 = never lost); smallest is evicted first.
  std::uint64_t lost_sequence = 0;
};

enum class AssociateStatus : std::uint8_t
{
  Ok = 0,
  UnknownTrack = 1,
  UnknownLandmark = 2,
  AlreadyMapped = 3,
  LandmarkAlreadyClaimed = 4,
  InvalidInput = 5,
  CapacityExceeded = 6,  // ActiveMapped count at Feature_max_mapped_tracks
};

struct RegistryDiagnostics
{
  std::size_t active_count = 0;
  std::size_t newly_detected_count = 0;
  std::size_t retired_this_frame = 0;
  std::size_t tracked_success = 0;
  std::size_t history_occupancy_sum = 0;
  std::uint64_t next_track_id = 1;
  std::uint64_t total_born = 0;
  std::uint64_t total_retired = 0;
  // Mapped tracks are counted separately; the fields above stay candidate-only.
  std::size_t active_mapped_count = 0;
  std::size_t lost_mapped_count = 0;
  std::size_t mapped_tracked_success = 0;
  std::size_t mapped_lost_this_frame = 0;
  std::uint64_t total_mapped_retired = 0;  // includes evicted lost tracks
};

class CandidateTrackRegistry
{
public:
  explicit CandidateTrackRegistry(
    const FeatureManagementConfig & config = FeatureManagementConfig{});

  void set_config(const FeatureManagementConfig & config);

  const FeatureManagementConfig & config() const { return config_; }

  RegistryDiagnostics diagnostics() const;

  // Candidate tracks only (excludes mapped tracks).
  std::size_t active_count() const { return active_.size(); }

  std::vector<const CandidateTrack *> active_tracks() const;

  // Candidate pixels only; mapped exclusion is supplied separately.
  std::vector<cv::Point2f> active_pixel_positions() const;

  // Tracks that may be optical-flowed (ActiveCandidate and ActiveMapped),
  // ordered by TrackId.
  std::vector<SuppliedFeature> tracking_batch() const;

  // Promote NewlyDetected → ActiveCandidate after their birth frame.
  void promote_new_tracks();

  // Rejected candidates are retired; rejected mapped tracks become LostMapped.
  void apply_tracking_results(
    const TrackingBatchResult & batch,
    Timestamp current_stamp,
    std::uint64_t calibration_generation);

  std::vector<TrackId> admit_detections(
    const std::vector<DetectedFeature> & detections,
    Timestamp stamp,
    std::uint64_t calibration_generation,
    const std::string & optical_frame);

  bool needs_replenishment() const;

  int replenishment_slots() const;

  // Visual reset: drops candidate and mapped tracks. TrackIds are not reused.
  void clear();

  void retire_incompatible(
    std::uint64_t calibration_generation,
    const std::string & optical_frame);

  // Candidate lookup; returns nullptr once a track has been mapped.
  const CandidateTrack * find(TrackId id) const;

  // --- Mapped-track lifecycle (NAM-A3.4b) ---
  // Returned MappedTrack pointers stay valid until that track is removed.

  // Converts a candidate into an ActiveMapped track with the same TrackId.
  // The registry cannot query the filter, so the caller states whether the
  // landmark exists. Nothing changes unless the result is Ok.
  AssociateStatus associate_candidate_to_landmark(
    TrackId track_id,
    LandmarkId landmark_id,
    bool landmark_exists_in_estimator);

  bool landmark_claimed(LandmarkId landmark_id) const;

  const MappedTrack * find_mapped(TrackId id) const;

  const MappedTrack * find_mapped_by_landmark(LandmarkId landmark_id) const;

  std::vector<const MappedTrack *> active_mapped_tracks() const;

  std::vector<const MappedTrack *> lost_mapped_tracks() const;

  std::size_t active_mapped_count() const;

  std::size_t lost_mapped_count() const;

  // ActiveMapped → LostMapped, keeping the LandmarkId association. Lost storage
  // is bounded by Feature_max_mapped_tracks; the oldest loss is dropped first.
  void mark_mapped_lost(TrackId id, TrackingRejectionReason reason);

  // LostMapped → ActiveMapped; no-op if ActiveMapped is at capacity. Pixels are
  // left as last observed: a recovery path must refresh them before tracking.
  void reactivate_mapped(TrackId id);

  // LostMapped → ActiveMapped with refreshed observation (descriptor recovery).
  // Preserves TrackId and LandmarkId. Returns false if not lost or at capacity.
  bool reactivate_mapped_observation(
    TrackId id,
    double u,
    double v,
    Timestamp acquisition_stamp,
    std::uint64_t calibration_generation);

  // Drops the association when the authoritative landmark is removed.
  void retire_landmark(LandmarkId landmark_id);

  // Retires every mapped track whose LandmarkId is not in authoritative_ids.
  void sync_landmarks(const std::vector<LandmarkId> & authoritative_ids);

  // Records a predicted pixel (non-finite input clears it). False if the
  // TrackId is not mapped.
  bool set_mapped_prediction(TrackId id, double u, double v);

private:
  FeatureManagementConfig config_;
  std::unordered_map<TrackId, CandidateTrack> active_;
  std::unordered_map<TrackId, MappedTrack> mapped_;
  std::unordered_map<LandmarkId, TrackId> landmark_to_track_;
  std::uint64_t next_id_ = 1;
  std::uint64_t total_born_ = 0;
  std::uint64_t total_retired_ = 0;
  std::uint64_t retired_this_frame_ = 0;
  std::size_t tracked_success_this_frame_ = 0;
  std::uint64_t next_lost_sequence_ = 1;
  std::uint64_t total_mapped_retired_ = 0;
  std::size_t mapped_tracked_success_this_frame_ = 0;
  std::size_t mapped_lost_this_frame_ = 0;

  void append_observation(
    std::deque<CandidateObservation> & history,
    const CandidateObservation & obs) const;
  void retire(TrackId id, TrackingRejectionReason reason);
  void retire_mapped(TrackId id);
  void enforce_lost_capacity();
  std::vector<const MappedTrack *> mapped_tracks_in_state(
    MappedTrackState state) const;
};

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_CANDIDATE_TRACK_REGISTRY_HPP
