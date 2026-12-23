#include "visual/visual_frontend.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace nam
{
namespace visual
{

const char * to_string(FrontendStatus s)
{
  switch (s) {
    case FrontendStatus::Ok: return "Ok";
    case FrontendStatus::SkippedDisabled: return "SkippedDisabled";
    case FrontendStatus::FirstFrameSeeded: return "FirstFrameSeeded";
    case FrontendStatus::IncompatibleFrame: return "IncompatibleFrame";
    case FrontendStatus::MaskSuspended: return "MaskSuspended";
    case FrontendStatus::InvalidConfig: return "InvalidConfig";
    case FrontendStatus::PriorUnavailableMapNonempty:
      return "PriorUnavailableMapNonempty";
    case FrontendStatus::DuplicateFrame: return "DuplicateFrame";
    case FrontendStatus::FrameExpired: return "FrameExpired";
  }
  return "Unknown";
}

namespace
{

ImageMotionEstimate motion_from_batch(const TrackingBatchResult & batch)
{
  std::vector<cv::Point2f> prev;
  std::vector<cv::Point2f> curr;
  std::vector<uchar> status;
  prev.reserve(batch.features.size());
  curr.reserve(batch.features.size());
  status.reserve(batch.features.size());
  for (const auto & f : batch.features) {
    prev.emplace_back(static_cast<float>(f.u_prev), static_cast<float>(f.v_prev));
    curr.emplace_back(static_cast<float>(f.u_curr), static_cast<float>(f.v_curr));
    status.push_back(f.accepted() ? 1 : 0);
  }
  return estimate_image_motion_from_tracks(
    prev, curr, status, batch.diagnostics.frame_interval_s);
}

}  // namespace

VisualFrontend::VisualFrontend(
  const OpticalFlowConfig & of,
  const FeatureManagementConfig & fm,
  const MappedRecoveryConfig & recovery,
  const VisualMeasurementFileConfig & meas)
: of_cfg_(of),
  fm_cfg_(fm),
  recovery_cfg_(recovery),
  meas_cfg_(meas),
  registry_(fm),
  descriptors_(static_cast<std::size_t>(
    std::max(1, fm.Feature_max_mapped_tracks)))
{
  mask_cfg_.border_margin_px = of.OF_image_border_margin;
  mask_cfg_.candidate_exclusion_radius_px = fm.Feature_min_distance_px;
  mask_cfg_.mapped_exclusion_radius_px = fm.Feature_mapped_exclusion_radius_px;
}

void VisualFrontend::set_optical_flow_config(const OpticalFlowConfig & c)
{
  of_cfg_ = c;
  mask_cfg_.border_margin_px = c.OF_image_border_margin;
}

void VisualFrontend::set_feature_config(const FeatureManagementConfig & c)
{
  fm_cfg_ = c;
  registry_.set_config(c);
  descriptors_.set_capacity(
    static_cast<std::size_t>(std::max(1, c.Feature_max_mapped_tracks)));
  mask_cfg_.candidate_exclusion_radius_px = c.Feature_min_distance_px;
  mask_cfg_.mapped_exclusion_radius_px = c.Feature_mapped_exclusion_radius_px;
}

void VisualFrontend::set_recovery_config(const MappedRecoveryConfig & c)
{
  recovery_cfg_ = c;
}

void VisualFrontend::set_measurement_config(const VisualMeasurementFileConfig & c)
{
  meas_cfg_ = c;
}

void VisualFrontend::reset()
{
  registry_.clear();
  descriptors_.clear();
  recovery_last_attempt_.clear();
  have_last_size_ = false;
  last_processed_seq_ = 0;
  last_processed_stamp_ = 0;
}

void VisualFrontend::note_frame_identity(const CameraFrame & current)
{
  last_w_ = current.gray.cols;
  last_h_ = current.gray.rows;
  last_gen_ = current.calibration_generation;
  last_frame_ = current.optical_frame;
  have_last_size_ = true;
  last_processed_seq_ = current.sequence;
  last_processed_stamp_ = current.acquisition_stamp;
}

bool VisualFrontend::prepare_frame_identity(
  const CameraFrame & current, FrontendProcessResult & out)
{
  if (current.sequence != 0 && current.sequence == last_processed_seq_) {
    out.status = FrontendStatus::DuplicateFrame;
    out.diagnostics.status = out.status;
    return false;
  }
  if (last_processed_stamp_ != 0 &&
      current.acquisition_stamp < last_processed_stamp_)
  {
    out.status = FrontendStatus::IncompatibleFrame;
    out.diagnostics.status = out.status;
    out.diagnostics.replenishment_reason = "non_monotonic_acquisition_stamp";
    return false;
  }
  if (have_last_size_) {
    if (current.gray.cols != last_w_ || current.gray.rows != last_h_ ||
        current.calibration_generation != last_gen_ ||
        (!last_frame_.empty() && !current.optical_frame.empty() &&
         last_frame_ != current.optical_frame))
    {
      registry_.clear();
    } else {
      registry_.retire_incompatible(
        current.calibration_generation, current.optical_frame);
    }
  }
  return true;
}

FrontendProcessResult VisualFrontend::process_frame(
  const CameraFrame * previous,
  const CameraFrame & current,
  const ExclusionMask & mapped_exclusion,
  const ExclusionMask & target_exclusion)
{
  const auto t0 = std::chrono::steady_clock::now();
  FrontendProcessResult out;

  if (!of_cfg_.is_valid() || !fm_cfg_.is_valid()) {
    out.status = FrontendStatus::InvalidConfig;
    out.diagnostics.status = out.status;
    return out;
  }
  if (!fm_cfg_.Feature_frontend_enable) {
    out.status = FrontendStatus::SkippedDisabled;
    out.diagnostics.status = out.status;
    return out;
  }
  if (current.gray.empty() || current.gray.type() != CV_8UC1) {
    out.status = FrontendStatus::IncompatibleFrame;
    out.diagnostics.status = out.status;
    return out;
  }
  if (!prepare_frame_identity(current, out)) {
    return out;
  }
  note_frame_identity(current);

  out.diagnostics.active_before = registry_.active_count();
  out.diagnostics.active_mapped_before = registry_.active_mapped_count();

  registry_.promote_new_tracks();
  auto batch_feats = registry_.tracking_batch();
  if (previous != nullptr && !batch_feats.empty()) {
    const auto tf0 = std::chrono::steady_clock::now();
    out.tracking = track_optical_flow(*previous, current, batch_feats, of_cfg_);
    const auto tf1 = std::chrono::steady_clock::now();
    out.diagnostics.of_time_s =
      std::chrono::duration<double>(tf1 - tf0).count();
    out.diagnostics.tracking = out.tracking.diagnostics;
    if (out.tracking.status == TrackingBatchStatus::Ok ||
        out.tracking.status == TrackingBatchStatus::EmptyFeatures)
    {
      registry_.apply_tracking_results(
        out.tracking, current.acquisition_stamp, current.calibration_generation);
      out.image_motion = motion_from_batch(out.tracking);
    } else {
      registry_.clear();
      out.status = FrontendStatus::IncompatibleFrame;
      out.diagnostics.status = out.status;
      const auto t1 = std::chrono::steady_clock::now();
      out.diagnostics.total_time_s =
        std::chrono::duration<double>(t1 - t0).count();
      out.diagnostics.active_after = registry_.active_count();
      return out;
    }
  }

  out.diagnostics.tracked_success = registry_.diagnostics().tracked_success;
  out.diagnostics.retired = registry_.diagnostics().retired_this_frame;
  out.diagnostics.lost_mapped = registry_.diagnostics().mapped_lost_this_frame;

  const auto tm0 = std::chrono::steady_clock::now();
  auto active_pts = registry_.active_pixel_positions();
  out.masks = compose_detection_mask(
    current, active_pts, mapped_exclusion, target_exclusion, mask_cfg_);
  const auto tm1 = std::chrono::steady_clock::now();
  out.diagnostics.mask_time_s =
    std::chrono::duration<double>(tm1 - tm0).count();
  out.diagnostics.masks = out.masks.diagnostics;
  out.diagnostics.eligible_area_fraction =
    out.masks.diagnostics.eligible_area_fraction;
  out.diagnostics.candidate_excluded_fraction =
    out.masks.diagnostics.candidate_excluded_fraction;
  out.diagnostics.mapped_excluded_fraction =
    out.masks.diagnostics.mapped_excluded_fraction;
  out.diagnostics.target_excluded_fraction =
    out.masks.diagnostics.target_excluded_fraction;

  if (out.masks.status != MaskStatus::Ok) {
    out.status = FrontendStatus::MaskSuspended;
    out.diagnostics.status = out.status;
    out.diagnostics.replenishment_suspended = true;
    out.diagnostics.replenishment_reason = out.masks.diagnostics.detail;
    out.diagnostics.active_after = registry_.active_count();
    const auto t1 = std::chrono::steady_clock::now();
    out.diagnostics.total_time_s =
      std::chrono::duration<double>(t1 - t0).count();
    return out;
  }

  const bool first = (previous == nullptr) || (out.diagnostics.active_before == 0 &&
                                               registry_.active_count() == 0);
  const int slots = first
                      ? std::min(
                          fm_cfg_.Feature_target_active_tracks,
                          fm_cfg_.Feature_max_new_per_frame)
                      : registry_.replenishment_slots();

  if (slots > 0) {
    out.diagnostics.replenishment_attempted = true;
    out.diagnostics.replenishment_reason =
      first ? "first_frame_or_empty" : "below_threshold_or_target";
    FeatureManagementConfig det_cfg = fm_cfg_;
    det_cfg.Feature_max_new_per_frame = slots;
    const auto td0 = std::chrono::steady_clock::now();
    out.detection = detect_features(
      current.gray, out.masks.eligibility, active_pts, det_cfg, out.image_motion);
    const auto td1 = std::chrono::steady_clock::now();
    out.diagnostics.detect_time_s =
      std::chrono::duration<double>(td1 - td0).count();
    out.diagnostics.detection = out.detection.diagnostics;

    for (const auto & f : out.detection.features) {
      if (!pixel_eligible(out.masks.eligibility, f.u, f.v)) {
        ++out.diagnostics.prohibited_admissions;
      }
    }
    auto ids = registry_.admit_detections(
      out.detection.features, current.acquisition_stamp,
      current.calibration_generation, current.optical_frame);
    out.diagnostics.newly_detected = ids.size();
  }

  out.diagnostics.active_after = registry_.active_count();
  out.diagnostics.active_mapped_after = registry_.active_mapped_count();
  out.status = first && out.diagnostics.newly_detected > 0
                 ? FrontendStatus::FirstFrameSeeded
                 : FrontendStatus::Ok;
  out.diagnostics.status = out.status;
  const auto t1 = std::chrono::steady_clock::now();
  out.diagnostics.total_time_s =
    std::chrono::duration<double>(t1 - t0).count();
  return out;
}

FeatureDetectionResult VisualFrontend::detect_features(
  const cv::Mat & gray,
  const cv::Mat & eligibility,
  const std::vector<cv::Point2f> & active_pts,
  const FeatureManagementConfig & det_cfg,
  const ImageMotionEstimate & motion) const
{
  if (!motion_priority_enable_ || !image_motion_has_direction(motion)) {
    return detect_and_select_features(
      gray, eligibility, active_pts, det_cfg, DetectorKind::Gftt);
  }
  std::vector<float> priorities;
  compute_motion_cell_priorities(
    det_cfg.Feature_grid_rows, det_cfg.Feature_grid_columns, gray.cols, gray.rows,
    motion, priorities);
  return detect_and_select_features(
    gray, eligibility, active_pts, det_cfg, DetectorKind::Gftt, &priorities);
}

void VisualFrontend::apply_projection_gate(
  TrackingBatchResult & tracking,
  const MappedProjectionBatch & projections,
  FrontendFrameDiagnostics & diag)
{
  if (!of_cfg_.OF_projection_gate_enable) {
    return;
  }
  std::unordered_map<TrackId, const MappedLandmarkProjection *> by_track;
  for (const auto & p : projections.projections) {
    if (p.track_id.has_value()) {
      by_track[*p.track_id] = &p;
    }
  }
  for (auto & f : tracking.features) {
    if (!f.accepted()) {
      continue;
    }
    auto it = by_track.find(f.id);
    if (it == by_track.end()) {
      continue;
    }
    const auto * proj = it->second;
    if (proj->reliability != ProjectionReliability::Reliable) {
      continue;
    }
    const double du = f.u_curr - proj->u;
    const double dv = f.v_curr - proj->v;
    const double e = std::sqrt(du * du + dv * dv);
    if (e > of_cfg_.OF_projection_max_error_px) {
      // Heuristic geometric reject — not a calibrated NIS gate.
      f.reason = TrackingRejectionReason::ForwardBackwardRejected;
      ++diag.projection_gate_rejects;
      if (tracking.diagnostics.accepted_count > 0) {
        --tracking.diagnostics.accepted_count;
      }
    }
  }
}

FrontendProcessResult VisualFrontend::process_map_aware_frame(
  const CameraFrame * previous,
  const CameraFrame & current,
  const MapAwareInput & input)
{
  const auto t0 = std::chrono::steady_clock::now();
  FrontendProcessResult out;

  if (!of_cfg_.is_valid() || !fm_cfg_.is_valid()) {
    out.status = FrontendStatus::InvalidConfig;
    out.diagnostics.status = out.status;
    return out;
  }
  if (!fm_cfg_.Feature_frontend_enable) {
    out.status = FrontendStatus::SkippedDisabled;
    out.diagnostics.status = out.status;
    return out;
  }
  if (current.gray.empty() || current.gray.type() != CV_8UC1) {
    out.status = FrontendStatus::IncompatibleFrame;
    out.diagnostics.status = out.status;
    return out;
  }
  if (!prepare_frame_identity(current, out)) {
    return out;
  }

  out.diagnostics.camera_prior_ok = input.prior.ok();
  out.diagnostics.active_before = registry_.active_count();
  out.diagnostics.active_mapped_before = registry_.active_mapped_count();

  // Case C: nonempty map without prior → track without assist; suspend detect.
  const bool suspend_detect =
    input.map_nonempty && !input.prior.ok();

  // 1) Project map when prior available.
  if (input.prior.ok() && !input.landmark_ids.empty()) {
    const auto tp0 = std::chrono::steady_clock::now();
    out.projections = project_mapped_landmarks(
      input.prior, input.calibration, input.landmark_ids, input.landmark_means,
      &registry_);
    const auto tp1 = std::chrono::steady_clock::now();
    out.diagnostics.project_time_s =
      std::chrono::duration<double>(tp1 - tp0).count();
    out.diagnostics.expected_visible = out.projections.expected_visible;
    out.diagnostics.projected_valid = out.projections.valid_inside;
    for (const auto & p : out.projections.projections) {
      if (p.track_id.has_value() &&
          p.reliability == ProjectionReliability::Reliable)
      {
        registry_.set_mapped_prediction(*p.track_id, p.u, p.v);
      }
    }
  }

  // 2) Track existing candidate + mapped features.
  registry_.promote_new_tracks();
  std::vector<SuppliedFeature> batch_feats;
  if (input.prior.ok() && of_cfg_.OF_navigation_assist_enable) {
    batch_feats = registry_.tracking_batch();
    std::unordered_map<LandmarkId, const MappedLandmarkProjection *> by_lm;
    for (const auto & p : out.projections.projections) {
      by_lm[p.landmark_id] = &p;
    }
    for (auto & f : batch_feats) {
      const MappedTrack * mt = registry_.find_mapped(f.id);
      if (mt == nullptr) {
        continue;
      }
      auto it = by_lm.find(mt->landmark_id);
      if (it == by_lm.end()) {
        continue;
      }
      const auto * proj = it->second;
      if (proj->reliability == ProjectionReliability::Reliable &&
          proj->visibility == MappedVisibility::ValidInsideImage &&
          std::isfinite(proj->u) && std::isfinite(proj->v))
      {
        f.use_initial_flow = true;
        f.u_init = proj->u;
        f.v_init = proj->v;
      }
    }
  } else {
    batch_feats = registry_.tracking_batch();
  }

  if (previous != nullptr && !batch_feats.empty()) {
    const auto tf0 = std::chrono::steady_clock::now();
    if (of_cfg_.OF_navigation_assist_enable &&
        of_cfg_.OF_navigation_assist_fallback_enable)
    {
      out.tracking = track_optical_flow_with_assist_fallback(
        *previous, current, batch_feats, of_cfg_);
    } else {
      out.tracking =
        track_optical_flow(*previous, current, batch_feats, of_cfg_);
    }
    const auto tf1 = std::chrono::steady_clock::now();
    out.diagnostics.of_time_s =
      std::chrono::duration<double>(tf1 - tf0).count();
    out.diagnostics.tracking = out.tracking.diagnostics;

    apply_projection_gate(out.tracking, out.projections, out.diagnostics);

    if (out.tracking.status == TrackingBatchStatus::Ok ||
        out.tracking.status == TrackingBatchStatus::EmptyFeatures)
    {
      registry_.apply_tracking_results(
        out.tracking, current.acquisition_stamp, current.calibration_generation);
      out.image_motion = motion_from_batch(out.tracking);
    } else {
      registry_.clear();
      out.status = FrontendStatus::IncompatibleFrame;
      out.diagnostics.status = out.status;
      note_frame_identity(current);
      const auto t1 = std::chrono::steady_clock::now();
      out.diagnostics.total_time_s =
        std::chrono::duration<double>(t1 - t0).count();
      return out;
    }
  }

  out.diagnostics.tracked_success =
    registry_.diagnostics().tracked_success +
    registry_.diagnostics().mapped_tracked_success;
  out.diagnostics.retired = registry_.diagnostics().retired_this_frame;
  out.diagnostics.lost_mapped = registry_.diagnostics().mapped_lost_this_frame;

  // 2b) Bounded descriptor recovery of lost mapped landmarks (before mask/detect).
  if (recovery_cfg_.Recovery_enable && input.prior.ok() &&
      input.prior.has_augmented_covariance &&
      registry_.lost_mapped_count() > 0)
  {
    out.recovery = recover_lost_mapped_landmarks(
      current,
      input.prior,
      input.calibration,
      out.projections,
      input.prior.P_aug,
      input.landmark_ids,
      input.landmark_means,
      input.landmark_state_index0_by_id,
      input.target_exclusion,
      descriptors_,
      registry_,
      recovery_cfg_,
      meas_cfg_,
      recovery_last_attempt_);
    out.diagnostics.recovery = out.recovery.diagnostics;
  }

  // Sync descriptor store with authoritative landmark set.
  descriptors_.retain_only(input.landmark_ids);

  // 3) Build mapped exclusions after tracking/recovery (observed preferred).
  ExclusionMask mapped_excl;
  if (input.prior.ok() && !out.projections.projections.empty()) {
    mapped_excl = build_mapped_exclusion_mask(
      current, out.projections, registry_,
      fm_cfg_.Feature_mapped_exclusion_radius_px);
  } else {
    mapped_excl.present = false;
  }

  const auto tm0 = std::chrono::steady_clock::now();
  auto active_pts = registry_.active_pixel_positions();
  // Also exclude active mapped observed pixels via mapped mask (already).
  out.masks = compose_detection_mask(
    current, active_pts, mapped_excl, input.target_exclusion, mask_cfg_);
  const auto tm1 = std::chrono::steady_clock::now();
  out.diagnostics.mask_time_s =
    std::chrono::duration<double>(tm1 - tm0).count();
  out.diagnostics.masks = out.masks.diagnostics;
  out.diagnostics.eligible_area_fraction =
    out.masks.diagnostics.eligible_area_fraction;
  out.diagnostics.candidate_excluded_fraction =
    out.masks.diagnostics.candidate_excluded_fraction;
  out.diagnostics.mapped_excluded_fraction =
    out.masks.diagnostics.mapped_excluded_fraction;
  out.diagnostics.target_excluded_fraction =
    out.masks.diagnostics.target_excluded_fraction;

  note_frame_identity(current);

  if (suspend_detect) {
    out.status = FrontendStatus::PriorUnavailableMapNonempty;
    out.diagnostics.status = out.status;
    out.diagnostics.replenishment_suspended = true;
    out.diagnostics.replenishment_reason = "missing_prior_nonempty_map";
    out.diagnostics.active_after = registry_.active_count();
    out.diagnostics.active_mapped_after = registry_.active_mapped_count();
    const auto t1 = std::chrono::steady_clock::now();
    out.diagnostics.total_time_s =
      std::chrono::duration<double>(t1 - t0).count();
    return out;
  }

  if (out.masks.status != MaskStatus::Ok) {
    out.status = FrontendStatus::MaskSuspended;
    out.diagnostics.status = out.status;
    out.diagnostics.replenishment_suspended = true;
    out.diagnostics.replenishment_reason = out.masks.diagnostics.detail;
    out.diagnostics.active_after = registry_.active_count();
    out.diagnostics.active_mapped_after = registry_.active_mapped_count();
    const auto t1 = std::chrono::steady_clock::now();
    out.diagnostics.total_time_s =
      std::chrono::duration<double>(t1 - t0).count();
    return out;
  }

  // 4) Detect new candidates only in eligible regions.
  const bool first = (previous == nullptr) ||
                     (out.diagnostics.active_before == 0 &&
                      out.diagnostics.active_mapped_before == 0 &&
                      registry_.active_count() == 0 &&
                      registry_.active_mapped_count() == 0);
  const int slots = first
                      ? std::min(
                          fm_cfg_.Feature_target_active_tracks,
                          fm_cfg_.Feature_max_new_per_frame)
                      : registry_.replenishment_slots();

  if (slots > 0) {
    out.diagnostics.replenishment_attempted = true;
    out.diagnostics.replenishment_reason =
      first ? "first_frame_or_empty" : "below_threshold_or_target";
    FeatureManagementConfig det_cfg = fm_cfg_;
    det_cfg.Feature_max_new_per_frame = slots;
    const auto td0 = std::chrono::steady_clock::now();
    out.detection = detect_features(
      current.gray, out.masks.eligibility, active_pts, det_cfg, out.image_motion);
    const auto td1 = std::chrono::steady_clock::now();
    out.diagnostics.detect_time_s =
      std::chrono::duration<double>(td1 - td0).count();
    out.diagnostics.detection = out.detection.diagnostics;

    for (const auto & f : out.detection.features) {
      if (!pixel_eligible(out.masks.eligibility, f.u, f.v)) {
        ++out.diagnostics.prohibited_admissions;
      }
    }
    auto ids = registry_.admit_detections(
      out.detection.features, current.acquisition_stamp,
      current.calibration_generation, current.optical_frame);
    out.diagnostics.newly_detected = ids.size();
  }

  out.diagnostics.active_after = registry_.active_count();
  out.diagnostics.active_mapped_after = registry_.active_mapped_count();
  out.status = first && out.diagnostics.newly_detected > 0
                 ? FrontendStatus::FirstFrameSeeded
                 : FrontendStatus::Ok;
  out.diagnostics.status = out.status;
  const auto t1 = std::chrono::steady_clock::now();
  out.diagnostics.total_time_s =
    std::chrono::duration<double>(t1 - t0).count();
  return out;
}

cv::Mat VisualFrontend::render_frontend_overlay(
  const CameraFrame & current,
  const FrontendProcessResult & result,
  bool draw_masks,
  bool draw_ids) const
{
  cv::Mat bgr;
  if (current.gray.empty()) {
    return bgr;
  }
  cv::cvtColor(current.gray, bgr, cv::COLOR_GRAY2BGR);

  if (draw_masks && !result.masks.eligibility.empty()) {
    cv::Mat color(bgr.size(), CV_8UC3, cv::Scalar(0, 0, 0));
    if (!result.masks.target_excl.empty()) {
      for (int y = 0; y < bgr.rows; ++y) {
        for (int x = 0; x < bgr.cols; ++x) {
          if (result.masks.target_excl.at<uint8_t>(y, x) == 0) {
            color.at<cv::Vec3b>(y, x) = cv::Vec3b(80, 40, 0);
          }
        }
      }
    }
    if (!result.masks.mapped_excl.empty()) {
      for (int y = 0; y < bgr.rows; y += 2) {
        for (int x = 0; x < bgr.cols; x += 2) {
          if (result.masks.mapped_excl.at<uint8_t>(y, x) == 0) {
            color.at<cv::Vec3b>(y, x) = cv::Vec3b(0, 60, 80);
          }
        }
      }
    }
    cv::addWeighted(bgr, 1.0, color, 0.35, 0, bgr);
  }

  // Predicted mapped pixels — blue outlined circles (BGR).
  for (const auto & p : result.projections.projections) {
    if (p.visibility != MappedVisibility::ValidInsideImage) {
      continue;
    }
    const cv::Point2f pp(static_cast<float>(p.u), static_cast<float>(p.v));
    cv::circle(bgr, pp, 6, cv::Scalar(255, 80, 0), 1, cv::LINE_AA);
  }

  // Optical-flow tracks: green accepted mapped/candidate; red rejected.
  for (const auto & f : result.tracking.features) {
    const cv::Point2f p0(static_cast<float>(f.u_prev), static_cast<float>(f.v_prev));
    const cv::Point2f p1(static_cast<float>(f.u_curr), static_cast<float>(f.v_curr));
    if (!f.accepted()) {
      cv::circle(bgr, p1, 3, cv::Scalar(0, 0, 220), 1, cv::LINE_AA);
      continue;
    }
    cv::arrowedLine(bgr, p0, p1, cv::Scalar(40, 200, 40), 1, cv::LINE_AA, 0, 0.25);
  }

  // Yellow: uninitialized candidates (BGR yellow = 0,255,255).
  for (const auto * t : registry_.active_tracks()) {
    const cv::Point2f p(static_cast<float>(t->u), static_cast<float>(t->v));
    const cv::Scalar col = cv::Scalar(0, 255, 255);
    cv::circle(bgr, p, 2, col, -1, cv::LINE_AA);
    if (draw_ids) {
      cv::putText(
        bgr, std::to_string(t->id), p + cv::Point2f(3.f, -3.f),
        cv::FONT_HERSHEY_SIMPLEX, 0.3, col, 1, cv::LINE_AA);
    }
  }
  // Green: successfully tracked mapped landmarks.
  for (const auto * t : registry_.active_mapped_tracks()) {
    const cv::Point2f p(static_cast<float>(t->u), static_cast<float>(t->v));
    cv::circle(bgr, p, 3, cv::Scalar(0, 220, 0), -1, cv::LINE_AA);
    if (draw_ids) {
      cv::putText(
        bgr, std::to_string(t->landmark_id), p + cv::Point2f(3.f, -3.f),
        cv::FONT_HERSHEY_SIMPLEX, 0.3, cv::Scalar(0, 220, 0), 1, cv::LINE_AA);
    }
  }
  // Lost mapped with prediction inside FOV — dark yellow outline.
  for (const auto * t : registry_.lost_mapped_tracks()) {
    if (std::isfinite(t->last_predicted_u) && std::isfinite(t->last_predicted_v)) {
      const cv::Point2f p(
        static_cast<float>(t->last_predicted_u),
        static_cast<float>(t->last_predicted_v));
      cv::circle(bgr, p, 4, cv::Scalar(0, 180, 180), 1, cv::LINE_AA);
    }
  }

  // Recovery search regions (cyan) and accepted recoveries (green thick).
  for (const auto & a : result.recovery.attempts) {
    if (std::isfinite(a.predicted_u) && std::isfinite(a.predicted_v) &&
        a.search_radius_px > 0.0)
    {
      cv::circle(
        bgr,
        cv::Point2f(static_cast<float>(a.predicted_u), static_cast<float>(a.predicted_v)),
        static_cast<int>(std::lround(a.search_radius_px)),
        cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    }
    if (a.status == RecoveryAcceptStatus::Accepted &&
        std::isfinite(a.observed_u) && std::isfinite(a.observed_v))
    {
      const cv::Point2f pred(
        static_cast<float>(a.predicted_u), static_cast<float>(a.predicted_v));
      const cv::Point2f obs(
        static_cast<float>(a.observed_u), static_cast<float>(a.observed_v));
      cv::arrowedLine(bgr, pred, obs, cv::Scalar(0, 255, 0), 2, cv::LINE_AA, 0, 0.3);
      cv::circle(bgr, obs, 5, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }
  }

  char buf[192];
  std::snprintf(
    buf, sizeof(buf),
    "cand=%zu mapped=%zu lost=%zu new=%zu elig=%.2f",
    result.diagnostics.active_after, result.diagnostics.active_mapped_after,
    result.diagnostics.lost_mapped, result.diagnostics.newly_detected,
    result.diagnostics.eligible_area_fraction);
  cv::putText(
    bgr, buf, cv::Point(8, 16), cv::FONT_HERSHEY_SIMPLEX, 0.4,
    cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
  // Compact legend (bottom-left).
  cv::putText(
    bgr, "Yel=cand Grn=mapped Blu=pred Cyan=new Red=rej",
    cv::Point(8, bgr.rows - 8), cv::FONT_HERSHEY_SIMPLEX, 0.35,
    cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
  return bgr;
}

}  // namespace visual
}  // namespace nam
