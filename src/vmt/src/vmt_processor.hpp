#ifndef VMT_PROCESSOR_HPP
#define VMT_PROCESSOR_HPP

// ROS-independent image-to-track orchestration (VMT-IMPL-A6c).
// Composes detector → PnP → covariance → map transform → track manager.
// Production path does not use ground truth.

#include "aruco_detector.hpp"
#include "aruco_observation.hpp"
#include "camera_calibration.hpp"
#include "map_pose_transform.hpp"
#include "marker_projection.hpp"
#include "marker_track_manager.hpp"
#include "nav_types.hpp"
#include "pnp_covariance.hpp"
#include "pose_candidate_set.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace vmt
{

struct VmtProcessorConfig
{
  ArucoDetectorConfig detector;
  double marker_side_length = 1.0;  // metres; common size baseline
  SquareMarkerPnpOptions pnp;
  ImageNoiseModel image_noise;
  AdditionalPositionNoise additional_position_noise;
  TrackManagerConfig track_manager;

  // Lazy prediction: tracks advance at process_observation / explicit query.
  // Eager predict_all of unobserved tracks is not performed per frame.
};

// Provisional A6b operational baseline (not field-calibrated).
inline VmtProcessorConfig make_provisional_processor_config()
{
  VmtProcessorConfig cfg;
  cfg.track_manager.candidate_selection.ranking_mode =
    CandidateRankingMode::InnovationLikelihood;
  cfg.track_manager.candidate_selection.enable_nis_gate = true;
  cfg.track_manager.candidate_selection.nis_threshold = kChi2_6_p99;
  cfg.track_manager.candidate_selection.inflate_init_covariance_when_ambiguous =
    true;
  cfg.track_manager.candidate_selection.require_disambiguation_if_init_ambiguous =
    true;
  cfg.track_manager.candidate_selection.enable_tentative_recovery = true;
  cfg.track_manager.confirmation_accepted_count = 3;
  cfg.track_manager.candidate_selection.confirmation_accepted_count = 3;
  return cfg;
}

enum class FrameStatus
{
  Ok = 0,
  InvalidImage,
  InvalidCalibration,
  InvalidCameraPose,
  TimestampMismatch,
  RepeatedFrameStamp,
  OutOfOrderFrame,
  InvalidConfig,
  DetectionFailed,
};

enum class ObservationPipelineStatus
{
  Processed = 0,
  DuplicateIdentityInFrame,
  LocalizationFailed,
  NoUsableMapCandidates,
  TrackManagerRejected,
};

struct ObservationPipelineResult
{
  MarkerIdentity identity;
  int decoded_index = -1;
  ObservationPipelineStatus pipeline_status =
    ObservationPipelineStatus::Processed;
  std::string message;
  LocalizeStatus localize_status = LocalizeStatus::SolverFailure;
  int geometrically_valid_candidates = 0;
  int map_usable_candidates = 0;
  ObservationProcessResult track_result;
};

struct FrameProcessResult
{
  Timestamp stamp = 0;
  FrameStatus status = FrameStatus::InvalidImage;
  std::string message;

  int decoded_count = 0;
  int duplicate_identity_count = 0;
  int geometrically_usable_count = 0;
  int initialized_count = 0;
  int accepted_correction_count = 0;
  int rejected_observation_count = 0;
  int recovery_count = 0;
  int expired_tentative_count = 0;

  MarkerObservationList detections;
  std::vector<ObservationPipelineResult> observations;
  // Tentative tracks removed at this frame's acquisition stamp (A8b5a).
  std::vector<ExpiredTrackInfo> expired_tracks;
};

class VmtProcessor
{
public:
  explicit VmtProcessor(const VmtProcessorConfig & config = {});

  void set_config(const VmtProcessorConfig & config);
  const VmtProcessorConfig & config() const { return config_; }

  MarkerTrackManager & tracks() { return tracks_; }
  const MarkerTrackManager & tracks() const { return tracks_; }

  ArucoDetector & detector() { return detector_; }
  const ArucoDetector & detector() const { return detector_; }

  // Reset tracks and frame-timestamp state.
  void reset();

  Timestamp last_processed_stamp() const { return last_processed_stamp_; }
  bool has_processed_frame() const { return has_processed_frame_; }

  // Process one calibrated image with a measurement-time camera pose.
  // camera.stamp must equal image_stamp. Rejected frames do not mutate tracks.
  FrameStatus process_frame(
    const cv::Mat & image,
    Timestamp image_stamp,
    const CameraCalibration & calibration,
    const CameraPose & camera,
    FrameProcessResult & result_out,
    std::string * message = nullptr);

  // Diagnostic projection of a maintained track into a camera view.
  ProjectionStatus project_track(
    const MarkerIdentity & identity,
    const CameraPose & camera,
    const CameraCalibration & calibration,
    MarkerProjectionResult & out,
    std::string * message = nullptr) const;

private:
  void rebuild_components();

  VmtProcessorConfig config_;
  ArucoDetector detector_;
  SquareMarkerPnp pnp_;
  PnpCovarianceEstimator cov_est_;
  MapPoseTransformer xform_;
  MarkerTrackManager tracks_;

  bool has_processed_frame_ = false;
  Timestamp last_processed_stamp_ = 0;
};

}  // namespace vmt

#endif  // VMT_PROCESSOR_HPP
