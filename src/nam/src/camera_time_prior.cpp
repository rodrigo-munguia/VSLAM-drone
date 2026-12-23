#include "camera_time_prior.hpp"

#include "augmented_prediction.hpp"
#include "navigation_jacobians.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"

#include <algorithm>
#include <cmath>

namespace nam
{

bool CameraPriorConfig::is_valid() const
{
  if (Camera_prior_mode != 0 && Camera_prior_mode != 1) {
    return false;
  }
  if (Camera_event_max_pending <= 0) {
    return false;
  }
  if (Camera_prior_max_gap_ns < 0) {
    return false;
  }
  return true;
}

CameraPriorMode CameraPriorConfig::mode() const
{
  return Camera_prior_mode == 1 ? CameraPriorMode::Committed
                                : CameraPriorMode::Temporary;
}

const char * camera_prior_status_name(CameraPriorStatus s)
{
  switch (s) {
    case CameraPriorStatus::Ok: return "Ok";
    case CameraPriorStatus::NotInitialized: return "NotInitialized";
    case CameraPriorStatus::BeforeInitializationEpoch:
      return "BeforeInitializationEpoch";
    case CameraPriorStatus::LateCameraEvent: return "LateCameraEvent";
    case CameraPriorStatus::InvalidTimestamp: return "InvalidTimestamp";
    case CameraPriorStatus::CalibrationMismatch: return "CalibrationMismatch";
    case CameraPriorStatus::FrameExpired: return "FrameExpired";
    case CameraPriorStatus::PredictionFailed: return "PredictionFailed";
    case CameraPriorStatus::UnsupportedTemporalGap:
      return "UnsupportedTemporalGap";
    case CameraPriorStatus::Disabled: return "Disabled";
    case CameraPriorStatus::Overflow: return "Overflow";
    case CameraPriorStatus::Duplicate: return "Duplicate";
    case CameraPriorStatus::Pending: return "Pending";
  }
  return "Unknown";
}

bool extract_navigation_covariance(const arma::mat & P_aug, arma::mat & P_RR_out)
{
  if (P_aug.n_rows < kNavStateDim || P_aug.n_cols < kNavStateDim) {
    return false;
  }
  P_RR_out = P_aug.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  return is_finite_mat(P_RR_out);
}

bool predict_augmented_estimate(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  double dt,
  const MotionModelConfig & motion,
  const AccelerationNoiseConfig & noise,
  arma::vec & x_out,
  arma::mat & P_out)
{
  if (x_prior.n_elem < kNavStateDim ||
      P_prior.n_rows != x_prior.n_elem ||
      P_prior.n_cols != x_prior.n_elem)
  {
    return false;
  }
  if (!std::isfinite(dt) || dt < 0.0) {
    return false;
  }
  if (!motion.is_valid() || !noise.is_valid()) {
    return false;
  }
  if (dt == 0.0) {
    x_out = x_prior;
    P_out = P_prior;
    return true;
  }

  NavigationState x_prior_nav;
  x_prior_nav.x = x_prior.subvec(0, kNavStateDim - 1);
  if (!x_prior_nav.is_finite() || !x_prior_nav.quaternion_norm_ok()) {
    return false;
  }

  arma::mat F;
  if (!compute_navigation_transition_jacobian(x_prior_nav, dt, motion, F)) {
    return false;
  }
  arma::mat Q_d;
  if (!compute_navigation_process_covariance(
        x_prior_nav, dt, motion, noise, Q_d)) {
    return false;
  }
  NavigationState x_predicted_nav;
  if (!predict_navigation_state(x_prior_nav, dt, motion, x_predicted_nav)) {
    return false;
  }
  arma::mat P_predicted;
  if (!predict_augmented_covariance(P_prior, F, Q_d, P_predicted)) {
    return false;
  }
  if (!x_predicted_nav.is_finite() || !is_finite_mat(P_predicted) ||
      !x_predicted_nav.quaternion_norm_ok())
  {
    return false;
  }

  x_out = x_prior;
  x_out.subvec(0, kNavStateDim - 1) = x_predicted_nav.x;
  P_out = std::move(P_predicted);
  return true;
}

CameraEventBuffer::CameraEventBuffer(std::size_t max_pending)
: max_pending_(max_pending == 0 ? 1 : max_pending)
{
}

void CameraEventBuffer::set_max_pending(std::size_t n)
{
  max_pending_ = n == 0 ? 1 : n;
}

void CameraEventBuffer::clear()
{
  pending_.clear();
}

CameraPriorStatus CameraEventBuffer::admit(
  const CameraEvent & event, Timestamp watermark)
{
  ++diag_.events_received;
  if (!timestamp_in_domain(event.acquisition_stamp)) {
    ++diag_.rejected_invalid;
    return CameraPriorStatus::InvalidTimestamp;
  }
  // Late relative to a finalized watermark: reject (causal frontier).
  if (watermark > 0 && event.acquisition_stamp < watermark) {
    ++diag_.rejected_late;
    return CameraPriorStatus::LateCameraEvent;
  }
  (void)watermark;
  for (const auto & e : pending_) {
    if (e.event_id != 0 && e.event_id == event.event_id) {
      ++diag_.rejected_duplicate;
      return CameraPriorStatus::Duplicate;
    }
    if (e.acquisition_stamp == event.acquisition_stamp &&
        e.sequence == event.sequence)
    {
      ++diag_.rejected_duplicate;
      return CameraPriorStatus::Duplicate;
    }
  }
  if (pending_.size() >= max_pending_) {
    ++diag_.rejected_overflow;
    return CameraPriorStatus::Overflow;
  }

  auto it = std::upper_bound(
    pending_.begin(), pending_.end(), event,
    [](const CameraEvent & a, const CameraEvent & b) {
      if (a.acquisition_stamp != b.acquisition_stamp) {
        return a.acquisition_stamp < b.acquisition_stamp;
      }
      return a.sequence < b.sequence;
    });
  pending_.insert(it, event);
  ++diag_.events_admitted;
  diag_.max_pending = std::max(diag_.max_pending, pending_.size());
  return CameraPriorStatus::Pending;
}

std::vector<CameraEvent> CameraEventBuffer::release_eligible(Timestamp frontier)
{
  std::vector<CameraEvent> out;
  if (!timestamp_in_domain(frontier)) {
    return out;
  }
  while (!pending_.empty() &&
         pending_.front().acquisition_stamp <= frontier)
  {
    out.push_back(pending_.front());
    pending_.pop_front();
    ++diag_.events_released;
  }
  return out;
}

}  // namespace nam
