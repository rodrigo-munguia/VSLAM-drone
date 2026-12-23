#ifndef NAM_VISUAL_VISUAL_FRONTEND_HPP
#define NAM_VISUAL_VISUAL_FRONTEND_HPP

// Production visual front end (NAM-A3.3 candidate + NAM-A3.4b map-aware).
// Optical-flow-first + mask-aware replenishment. No estimator mutation.

#include "camera_time_prior.hpp"
#include "nam_config.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/detection_mask.hpp"
#include "visual/image_motion.hpp"
#include "visual/landmark_descriptor_store.hpp"
#include "visual/mapped_projection.hpp"
#include "visual/mapped_recovery.hpp"
#include "visual/optical_flow_tracker.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace nam
{
namespace visual
{

enum class FrontendStatus : std::uint8_t
{
  Ok = 0,
  SkippedDisabled = 1,
  FirstFrameSeeded = 2,
  IncompatibleFrame = 3,
  MaskSuspended = 4,
  InvalidConfig = 5,
  PriorUnavailableMapNonempty = 6,  // Case C: suspend replenishment
  DuplicateFrame = 7,
  FrameExpired = 8,
};

struct MapAwareInput
{
  CameraPriorResult prior;
  CameraModelConfig calibration;
  std::vector<LandmarkId> landmark_ids;
  std::vector<arma::vec::fixed<3>> landmark_means;
  // Coherent camera-time state indices for projection uncertainty (Gate P/C).
  std::unordered_map<LandmarkId, std::size_t> landmark_state_index0_by_id;
  ExclusionMask target_exclusion;
  // When true and landmarks nonempty but prior not ok → suspend detect.
  bool map_nonempty = false;
};

struct FrontendFrameDiagnostics
{
  FrontendStatus status = FrontendStatus::InvalidConfig;
  std::size_t active_before = 0;
  std::size_t active_after = 0;
  std::size_t active_mapped_before = 0;
  std::size_t active_mapped_after = 0;
  std::size_t lost_mapped = 0;
  std::size_t tracked_success = 0;
  std::size_t retired = 0;
  std::size_t newly_detected = 0;
  std::size_t expected_visible = 0;
  std::size_t projected_valid = 0;
  bool replenishment_attempted = false;
  bool replenishment_suspended = false;
  bool camera_prior_ok = false;
  std::string replenishment_reason;
  double eligible_area_fraction = 0.0;
  double candidate_excluded_fraction = 0.0;
  double mapped_excluded_fraction = 0.0;
  double target_excluded_fraction = 0.0;
  double of_time_s = 0.0;
  double mask_time_s = 0.0;
  double detect_time_s = 0.0;
  double project_time_s = 0.0;
  double total_time_s = 0.0;
  TrackingBatchDiagnostics tracking;
  MaskCompositionDiagnostics masks;
  FeatureDetectionDiagnostics detection;
  std::uint64_t prohibited_admissions = 0;
  std::uint64_t projection_gate_rejects = 0;
  RecoveryBatchDiagnostics recovery;
};

struct FrontendProcessResult
{
  FrontendStatus status = FrontendStatus::InvalidConfig;
  FrontendFrameDiagnostics diagnostics;
  TrackingBatchResult tracking;
  MaskCompositionResult masks;
  FeatureDetectionResult detection;
  MappedProjectionBatch projections;
  RecoveryBatchResult recovery;
  // Mean flow of the accepted tracks of this frame (invalid if too few).
  ImageMotionEstimate image_motion;
};

class VisualFrontend
{
public:
  VisualFrontend(
    const OpticalFlowConfig & of = OpticalFlowConfig{},
    const FeatureManagementConfig & fm = FeatureManagementConfig{},
    const MappedRecoveryConfig & recovery = MappedRecoveryConfig{},
    const VisualMeasurementFileConfig & meas = VisualMeasurementFileConfig{});

  void set_optical_flow_config(const OpticalFlowConfig & c);
  void set_feature_config(const FeatureManagementConfig & c);
  void set_recovery_config(const MappedRecoveryConfig & c);
  void set_measurement_config(const VisualMeasurementFileConfig & c);
  // Soft motion-aware detection priority (NAM-A5). Off by default.
  void set_motion_priority_enable(bool enable) { motion_priority_enable_ = enable; }

  const CandidateTrackRegistry & registry() const { return registry_; }
  CandidateTrackRegistry & registry() { return registry_; }

  LandmarkDescriptorStore & descriptor_store() { return descriptors_; }
  const LandmarkDescriptorStore & descriptor_store() const { return descriptors_; }

  // Candidate-only path (A3.3). Synthetic mapped exclusion optional.
  FrontendProcessResult process_frame(
    const CameraFrame * previous,
    const CameraFrame & current,
    const ExclusionMask & mapped_exclusion = ExclusionMask{},
    const ExclusionMask & target_exclusion = ExclusionMask{});

  // Map-aware path: project → track → recover → mask → detect.
  FrontendProcessResult process_map_aware_frame(
    const CameraFrame * previous,
    const CameraFrame & current,
    const MapAwareInput & input);

  void reset();

  // Last processed sequence (exactly-once guard).
  std::uint64_t last_processed_sequence() const { return last_processed_seq_; }

  cv::Mat render_frontend_overlay(
    const CameraFrame & current,
    const FrontendProcessResult & result,
    bool draw_masks = true,
    bool draw_ids = false) const;

private:
  OpticalFlowConfig of_cfg_;
  FeatureManagementConfig fm_cfg_;
  MappedRecoveryConfig recovery_cfg_;
  VisualMeasurementFileConfig meas_cfg_;
  CandidateTrackRegistry registry_;
  LandmarkDescriptorStore descriptors_;
  std::unordered_map<LandmarkId, Timestamp> recovery_last_attempt_;
  MaskCompositionConfig mask_cfg_;
  bool have_last_size_ = false;
  int last_w_ = 0;
  int last_h_ = 0;
  std::uint64_t last_gen_ = 0;
  std::string last_frame_;
  std::uint64_t last_processed_seq_ = 0;
  Timestamp last_processed_stamp_ = 0;
  bool motion_priority_enable_ = false;

  void note_frame_identity(const CameraFrame & current);
  bool prepare_frame_identity(
    const CameraFrame & current, FrontendProcessResult & out);
  FeatureDetectionResult detect_features(
    const cv::Mat & gray,
    const cv::Mat & eligibility,
    const std::vector<cv::Point2f> & active_pts,
    const FeatureManagementConfig & det_cfg,
    const ImageMotionEstimate & motion) const;
  void apply_projection_gate(
    TrackingBatchResult & tracking,
    const MappedProjectionBatch & projections,
    FrontendFrameDiagnostics & diag);
};

const char * to_string(FrontendStatus s);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_VISUAL_FRONTEND_HPP
