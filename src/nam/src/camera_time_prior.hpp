#ifndef NAM_CAMERA_TIME_PRIOR_HPP
#define NAM_CAMERA_TIME_PRIOR_HPP

// Camera-time navigation / augmented prior (NAM-A3.4a).
//
// Provides a causal prior at the camera acquisition epoch without a second
// persistent estimator. Temporary mode predicts read-only; committed mode
// advances the authoritative filter clock via NavigationProcessor.
//
// Image ownership remains outside nam_core. Camera events carry only metadata.

#include "camera_model.hpp"
#include "nam_types.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "timestamp.hpp"
#include "visual_measurements.hpp"

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace nam
{

enum class CameraPriorMode : std::uint8_t
{
  Temporary = 0,  // read-only mathematical prediction (production default)
  Committed = 1,  // advances authoritative estimator (experimental / A3.6 path)
};

enum class CameraPriorStatus : std::uint8_t
{
  Ok = 0,
  NotInitialized,
  BeforeInitializationEpoch,
  LateCameraEvent,
  InvalidTimestamp,
  CalibrationMismatch,
  FrameExpired,
  PredictionFailed,
  UnsupportedTemporalGap,
  Disabled,
  Overflow,
  Duplicate,
  Pending,  // admitted but waiting for chronological frontier
};

struct CameraPriorConfig
{
  bool Camera_prior_enable = true;
  // 0 = Temporary, 1 = Committed.
  int Camera_prior_mode = 0;
  int Camera_event_max_pending = 64;
  // 0 = no limit. Positive: reject prior requests with Δt larger than this [ns].
  std::int64_t Camera_prior_max_gap_ns = 0;

  bool is_valid() const;
  CameraPriorMode mode() const;
};

struct CameraEvent
{
  Timestamp acquisition_stamp{0};
  std::uint64_t sequence{0};
  std::uint64_t calibration_generation{0};
  std::uint64_t event_id{0};
};

struct CameraPriorResult
{
  CameraPriorStatus status = CameraPriorStatus::InvalidTimestamp;
  Timestamp requested_epoch{0};
  Timestamp prior_epoch{0};
  Timestamp estimator_epoch_before{0};
  NavigationState nav{};
  arma::mat P_RR;  // 13×13 navigation covariance extract
  // Coherent camera-time augmented covariance (same epoch as nav / P_RR).
  // Present when status==Ok so projection uncertainty can access P_Rm / P_mm
  // without mixing temporary P_RR(t_c) with unpropagated P_Rm(t_a).
  arma::mat P_aug;
  bool has_augmented_covariance = false;
  CameraPose camera_pose{};
  std::uint64_t calibration_generation{0};
  CameraPriorMode mode = CameraPriorMode::Temporary;
  bool committed_prediction = false;
  bool temporary_prediction = false;
  double predict_dt_seconds = 0.0;
  std::uint64_t camera_sequence{0};
  std::uint64_t camera_event_id{0};

  bool ok() const { return status == CameraPriorStatus::Ok; }
};

struct CameraPriorDiagnostics
{
  std::uint64_t events_received = 0;
  std::uint64_t events_admitted = 0;
  std::uint64_t events_released = 0;
  std::uint64_t priors_ok = 0;
  std::uint64_t rejected_not_initialized = 0;
  std::uint64_t rejected_before_init = 0;
  std::uint64_t rejected_late = 0;
  std::uint64_t rejected_invalid = 0;
  std::uint64_t rejected_calibration = 0;
  std::uint64_t rejected_prediction = 0;
  std::uint64_t rejected_gap = 0;
  std::uint64_t rejected_overflow = 0;
  std::uint64_t rejected_duplicate = 0;
  std::uint64_t rejected_disabled = 0;
  std::uint64_t temporary_predictions = 0;
  std::uint64_t committed_predictions = 0;
  std::size_t max_pending = 0;
  double sum_predict_dt_s = 0.0;
  double sum_predict_dt2_s2 = 0.0;
};

struct CameraEventAdmitResult
{
  CameraPriorStatus status = CameraPriorStatus::InvalidTimestamp;
  std::vector<CameraPriorResult> released_priors;
};

// Bounded pending camera-event queue (metadata only). Release when the
// navigation watermark frontier reaches the acquisition stamp.
class CameraEventBuffer
{
public:
  explicit CameraEventBuffer(std::size_t max_pending = 64);

  void set_max_pending(std::size_t n);

  std::size_t max_pending() const { return max_pending_; }
  std::size_t pending_size() const { return pending_.size(); }

  CameraPriorStatus admit(const CameraEvent & event, Timestamp watermark);

  // Pop and return events with acquisition_stamp <= frontier (chronological).
  std::vector<CameraEvent> release_eligible(Timestamp frontier);

  void clear();

  const CameraPriorDiagnostics & diagnostics() const { return diag_; }
  CameraPriorDiagnostics & diagnostics_mutable() { return diag_; }

private:
  std::size_t max_pending_{64};
  std::deque<CameraEvent> pending_;
  CameraPriorDiagnostics diag_;
};

// Predict augmented estimate without mutation (shared math with NavigationFilter).
bool predict_augmented_estimate(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  double dt,
  const MotionModelConfig & motion,
  const AccelerationNoiseConfig & noise,
  arma::vec & x_out,
  arma::mat & P_out);

bool extract_navigation_covariance(const arma::mat & P_aug, arma::mat & P_RR_out);

const char * camera_prior_status_name(CameraPriorStatus s);

}  // namespace nam

#endif  // NAM_CAMERA_TIME_PRIOR_HPP
