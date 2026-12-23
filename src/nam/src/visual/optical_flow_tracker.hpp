#ifndef NAM_VISUAL_OPTICAL_FLOW_TRACKER_HPP
#define NAM_VISUAL_OPTICAL_FLOW_TRACKER_HPP

// Primary pyramidal Lucas–Kanade optical-flow tracking kernel (NAM-A3.2).
// ROS-independent; OpenCV-dependent; no estimator / landmark / ROS coupling.
// Operates on native grayscale CameraFrame pairs and caller-supplied features.
// Does not rectify/undistort images or transform coordinates to an ideal domain.

#include "nam_config.hpp"
#include "visual/camera_frame.hpp"
#include "visual/track_id.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace nam
{
namespace visual
{

enum class TrackingRejectionReason : std::uint8_t
{
  Accepted = 0,
  InvalidInputPoint = 1,
  PreviousPointOutsideImage = 2,
  ForwardTrackingFailed = 3,
  NonfiniteForwardResult = 4,
  CurrentPointOutsideImage = 5,
  BorderMarginRejected = 6,
  BackwardTrackingFailed = 7,
  ForwardBackwardRejected = 8,
  DuplicateIdentity = 9,
  // Whole-batch rejection (also set on every feature when batch fails).
  FramePairIncompatible = 10,
  // Destination-patch λ_min/λ_max below OF_min_corner_ratio (NAM-QA-A2a V1).
  PoorTextureConditioning = 11,
};

enum class TrackingBatchStatus : std::uint8_t
{
  Ok = 0,
  EmptyFeatures = 1,
  DuplicateFeatureIds = 2,
  InvalidConfig = 3,
  IncompatibleFrames = 4,
};

struct SuppliedFeature
{
  FeatureTrackId id = 0;
  // Previous native pixel coordinates (subpixel).
  double u = 0.0;
  double v = 0.0;
  // Optional initial guess for current-frame location (nav-assisted LK).
  // When use_initial_flow is true and u_init/v_init are finite, OpenCV
  // OPTFLOW_USE_INITIAL_FLOW is used for this feature.
  bool use_initial_flow = false;
  double u_init = std::numeric_limits<double>::quiet_NaN();
  double v_init = std::numeric_limits<double>::quiet_NaN();
};

struct FeatureTrackingResult
{
  FeatureTrackId id = 0;
  double u_prev = 0.0;
  double v_prev = 0.0;
  // Estimated current coordinates when forward succeeded; else NaN.
  double u_curr = std::numeric_limits<double>::quiet_NaN();
  double v_curr = std::numeric_limits<double>::quiet_NaN();
  bool forward_status = false;
  // OpenCV photometric patch error (not geometric EPE). NaN if unavailable.
  double forward_error = std::numeric_limits<double>::quiet_NaN();
  bool backward_evaluated = false;
  bool backward_status = false;
  // Measured FB pixel error; NaN when not evaluated (distinguish from 0.0).
  double forward_backward_error = std::numeric_limits<double>::quiet_NaN();
  // Destination-patch structure-tensor λ_min/λ_max; NaN if not evaluated.
  double corner_ratio = std::numeric_limits<double>::quiet_NaN();
  TrackingRejectionReason reason = TrackingRejectionReason::InvalidInputPoint;
  bool used_initial_flow = false;
  bool used_conventional_fallback = false;
  bool accepted() const
  {
    return reason == TrackingRejectionReason::Accepted;
  }
};

struct TrackingBatchDiagnostics
{
  std::size_t input_count = 0;
  std::size_t forward_success_count = 0;
  std::size_t backward_evaluated_count = 0;
  std::size_t backward_success_count = 0;
  std::size_t accepted_count = 0;
  // Indexed by TrackingRejectionReason underlying value.
  std::uint64_t rejection_counts[12] = {};
  // FB error stats over features with measured (finite) FB error.
  double fb_error_mean = std::numeric_limits<double>::quiet_NaN();
  double fb_error_median = std::numeric_limits<double>::quiet_NaN();
  double fb_error_p95 = std::numeric_limits<double>::quiet_NaN();
  double fb_error_max = std::numeric_limits<double>::quiet_NaN();
  std::size_t fb_error_sample_count = 0;
  // Acquisition interval current - previous [s]; NaN if unavailable.
  double frame_interval_s = std::numeric_limits<double>::quiet_NaN();
  // Wall tracking time [s] for this call (includes FB when enabled).
  double tracking_time_s = std::numeric_limits<double>::quiet_NaN();
  double forward_time_s = std::numeric_limits<double>::quiet_NaN();
  double backward_time_s = std::numeric_limits<double>::quiet_NaN();
  std::size_t assisted_attempt_count = 0;
  std::size_t assisted_accepted_count = 0;
  std::size_t fallback_attempt_count = 0;
  std::size_t fallback_success_count = 0;
};

struct TrackingBatchResult
{
  TrackingBatchStatus status = TrackingBatchStatus::InvalidConfig;
  std::string status_detail;
  std::vector<FeatureTrackingResult> features;
  TrackingBatchDiagnostics diagnostics;
};

const char * to_string(TrackingRejectionReason reason);
const char * to_string(TrackingBatchStatus status);

// Primary production tracking entry. Preserves input order and identities.
// Empty feature list → status EmptyFeatures with empty features vector.
// Duplicate IDs → status DuplicateFeatureIds; every feature marked DuplicateIdentity.
// When any feature sets use_initial_flow with finite u_init/v_init, forward LK
// uses OPTFLOW_USE_INITIAL_FLOW for the whole batch (unassisted features get
// prev→prev as their initial guess). Backward LK never uses assisted guesses.
TrackingBatchResult track_optical_flow(
  const CameraFrame & previous,
  const CameraFrame & current,
  const std::vector<SuppliedFeature> & supplied,
  const OpticalFlowConfig & config);

// Assisted-then-conventional fallback for rejected assisted features only.
// At most one conventional retry per feature. Predicted pixels are never
// accepted without successful image tracking.
TrackingBatchResult track_optical_flow_with_assist_fallback(
  const CameraFrame & previous,
  const CameraFrame & current,
  const std::vector<SuppliedFeature> & supplied,
  const OpticalFlowConfig & config);

// Draw tracking overlay onto a BGR copy of the grayscale source (does not
// mutate the tracking image). Test/diagnostic utility.
cv::Mat render_tracking_overlay(
  const cv::Mat & gray_source,
  const TrackingBatchResult & batch,
  bool draw_rejected = true,
  bool draw_ids = false);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_OPTICAL_FLOW_TRACKER_HPP
