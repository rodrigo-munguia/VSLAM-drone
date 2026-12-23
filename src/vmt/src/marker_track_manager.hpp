#ifndef VMT_MARKER_TRACK_MANAGER_HPP
#define VMT_MARKER_TRACK_MANAGER_HPP

// ROS-independent multi-marker filter bank (VMT-IMPL-A6a / A6b).
// A6b: PoseCandidateSet processing with ranking, gating, tentative recovery.

#include "candidate_selector.hpp"
#include "direct_pose_ekf.hpp"
#include "map_marker_measurement.hpp"
#include "marker_identity.hpp"
#include "marker_track.hpp"
#include "pose_candidate_set.hpp"

#include <map>
#include <string>
#include <vector>

namespace vmt
{

struct TrackManagerConfig
{
  ProcessNoiseConfig process_noise;
  MeasurementGateConfig measurement_gate;

  // Provisional confirmation count (also used inside CandidateSelectionConfig).
  int confirmation_accepted_count = 3;

  CandidateSelectionConfig candidate_selection;
};

enum class TrackManagerStatus
{
  Ok = 0,
  InvalidIdentity,
  InvalidMeasurement,
  TrackExists,
  TrackNotFound,
  PredictFailed,
  MeasureFailed,
  DuplicateObservation,
  IdentityMismatch,
  InitializationFailed,
};

class MarkerTrackManager
{
public:
  explicit MarkerTrackManager(const TrackManagerConfig & config = {});

  void set_config(const TrackManagerConfig & config);
  const TrackManagerConfig & config() const { return config_; }
  const CandidateSelector & selector() const { return selector_; }

  void clear();
  std::size_t size() const { return tracks_.size(); }
  bool empty() const { return tracks_.empty(); }
  bool has_track(const MarkerIdentity & identity) const;

  std::vector<MarkerIdentity> identities() const;

  const MarkerTrack * track(const MarkerIdentity & identity) const;
  MarkerTrack * track_mutable(const MarkerIdentity & identity);

  // Create tentative track from an explicitly selected measurement.
  TrackManagerStatus create_track(
    const MarkerIdentity & identity,
    const MapMarkerMeasurement & measurement,
    std::string * message = nullptr);

  TrackManagerStatus remove_track(
    const MarkerIdentity & identity, std::string * message = nullptr);

  TrackManagerStatus note_decoded_observation(
    const MarkerIdentity & identity,
    Timestamp stamp,
    std::string * message = nullptr);

  TrackManagerStatus predict(
    const MarkerIdentity & identity,
    Timestamp stamp,
    std::string * message = nullptr);

  TrackManagerStatus predict_all(
    Timestamp stamp, std::string * message = nullptr);

  TrackManagerStatus evaluate_measurement(
    const MarkerIdentity & identity,
    const MapMarkerMeasurement & measurement,
    MeasurementEvaluation & evaluation_out,
    std::string * message = nullptr) const;

  TrackManagerStatus apply_measurement(
    const MarkerIdentity & identity,
    const MapMarkerMeasurement & measurement,
    MeasurementEvaluation * evaluation_out = nullptr,
    std::string * message = nullptr);

  // A6b: process one visual observation's mutually exclusive candidates.
  // At most one EKF correction (or recovery reinit) per call.
  ObservationProcessStatus process_observation(
    const PoseCandidateSet & set,
    ObservationProcessResult & result_out,
    std::string * message = nullptr);

private:
  void maybe_confirm(MarkerTrack & track);
  void sync_selector_from_config();
  TrackManagerStatus ensure_identity_match(
    const MarkerIdentity & identity,
    const MapMarkerMeasurement & measurement,
    std::string * message) const;

  TrackManagerStatus create_track_internal(
    const MarkerIdentity & identity,
    const MapMarkerMeasurement & measurement,
    const cv::Matx<double, 7, 7> * P0_override,
    bool init_ambiguous,
    std::string * message);

  TrackManagerConfig config_;
  CandidateSelector selector_;
  std::map<MarkerIdentity, MarkerTrack> tracks_;
};

}  // namespace vmt

#endif  // VMT_MARKER_TRACK_MANAGER_HPP
