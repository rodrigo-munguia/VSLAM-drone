#include "visual/optical_flow_tracker.hpp"

#include "timestamp.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <unordered_set>

namespace nam
{
namespace visual
{
namespace
{

bool point_in_image(double u, double v, int width, int height, int margin)
{
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  return u >= static_cast<double>(margin) &&
         v >= static_cast<double>(margin) &&
         u < static_cast<double>(width - margin) &&
         v < static_cast<double>(height - margin);
}

bool point_in_geometric_image(double u, double v, int width, int height)
{
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  return u >= 0.0 && v >= 0.0 &&
         u < static_cast<double>(width) &&
         v < static_cast<double>(height);
}

TrackingBatchResult make_batch_failure(
  TrackingBatchStatus status,
  const std::string & detail,
  const std::vector<SuppliedFeature> & supplied,
  TrackingRejectionReason feature_reason)
{
  TrackingBatchResult out;
  out.status = status;
  out.status_detail = detail;
  out.diagnostics.input_count = supplied.size();
  out.features.reserve(supplied.size());
  for (const auto & f : supplied) {
    FeatureTrackingResult r;
    r.id = f.id;
    r.u_prev = f.u;
    r.v_prev = f.v;
    r.reason = feature_reason;
    out.features.push_back(r);
    ++out.diagnostics.rejection_counts[static_cast<std::size_t>(feature_reason)];
  }
  return out;
}

std::string frame_pair_error(
  const CameraFrame & previous, const CameraFrame & current,
  const OpticalFlowConfig & config)
{
  if (previous.gray.empty() || current.gray.empty()) {
    return "empty image";
  }
  if (previous.gray.type() != CV_8UC1 || current.gray.type() != CV_8UC1) {
    return "unsupported image type (require CV_8UC1)";
  }
  if (previous.gray.cols != current.gray.cols ||
      previous.gray.rows != current.gray.rows) {
    return "resolution mismatch";
  }
  if (!timestamp_in_domain(previous.acquisition_stamp) ||
      !timestamp_in_domain(current.acquisition_stamp)) {
    return "invalid acquisition timestamp";
  }
  if (current.acquisition_stamp <= previous.acquisition_stamp) {
    return "non-increasing acquisition timestamp";
  }
  if (previous.calibration_generation != current.calibration_generation) {
    return "calibration generation mismatch";
  }
  if (!previous.optical_frame.empty() && !current.optical_frame.empty() &&
      previous.optical_frame != current.optical_frame) {
    return "camera optical frame mismatch";
  }
  if (!config.is_compatible_with_image(previous.gray.cols, previous.gray.rows)) {
    return "config incompatible with image dimensions";
  }
  if (config.OF_max_tracking_interval_ns > 0) {
    const Timestamp dt =
      current.acquisition_stamp - previous.acquisition_stamp;
    if (static_cast<std::int64_t>(dt) > config.OF_max_tracking_interval_ns) {
      return "inter-frame interval exceeds OF_max_tracking_interval_ns";
    }
  }
  return {};
}

void compute_fb_stats(TrackingBatchDiagnostics & d, std::vector<double> & errs)
{
  d.fb_error_sample_count = errs.size();
  if (errs.empty()) {
    return;
  }
  std::sort(errs.begin(), errs.end());
  double sum = 0.0;
  for (double e : errs) {
    sum += e;
  }
  d.fb_error_mean = sum / static_cast<double>(errs.size());
  d.fb_error_median = errs[errs.size() / 2];
  d.fb_error_max = errs.back();
  const std::size_t p95_i =
    static_cast<std::size_t>(
      std::min(errs.size() - 1,
        static_cast<std::size_t>(
          std::ceil(0.95 * static_cast<double>(errs.size())) - 1.0)));
  d.fb_error_p95 = errs[p95_i];
}

}  // namespace

const char * to_string(TrackingRejectionReason reason)
{
  switch (reason) {
    case TrackingRejectionReason::Accepted: return "Accepted";
    case TrackingRejectionReason::InvalidInputPoint: return "InvalidInputPoint";
    case TrackingRejectionReason::PreviousPointOutsideImage:
      return "PreviousPointOutsideImage";
    case TrackingRejectionReason::ForwardTrackingFailed:
      return "ForwardTrackingFailed";
    case TrackingRejectionReason::NonfiniteForwardResult:
      return "NonfiniteForwardResult";
    case TrackingRejectionReason::CurrentPointOutsideImage:
      return "CurrentPointOutsideImage";
    case TrackingRejectionReason::BorderMarginRejected:
      return "BorderMarginRejected";
    case TrackingRejectionReason::BackwardTrackingFailed:
      return "BackwardTrackingFailed";
    case TrackingRejectionReason::ForwardBackwardRejected:
      return "ForwardBackwardRejected";
    case TrackingRejectionReason::DuplicateIdentity: return "DuplicateIdentity";
    case TrackingRejectionReason::FramePairIncompatible:
      return "FramePairIncompatible";
    case TrackingRejectionReason::PoorTextureConditioning:
      return "PoorTextureConditioning";
  }
  return "Unknown";
}

// Local 2×2 structure-tensor λ_min/λ_max on a small destination patch.
// Returns false if the patch cannot be evaluated (border / empty).
bool destination_corner_ratio(
  const cv::Mat & gray, double u, double v, int half_win, double & ratio_out)
{
  if (gray.empty() || gray.type() != CV_8UC1 || half_win < 1) {
    return false;
  }
  const int x0 = static_cast<int>(std::lround(u));
  const int y0 = static_cast<int>(std::lround(v));
  if (x0 - half_win < 1 || y0 - half_win < 1 ||
      x0 + half_win >= gray.cols - 1 || y0 + half_win >= gray.rows - 1)
  {
    return false;
  }
  double gxx = 0.0;
  double gxy = 0.0;
  double gyy = 0.0;
  for (int y = y0 - half_win; y <= y0 + half_win; ++y) {
    const uchar * row = gray.ptr<uchar>(y);
    const uchar * row_m = gray.ptr<uchar>(y - 1);
    const uchar * row_p = gray.ptr<uchar>(y + 1);
    for (int x = x0 - half_win; x <= x0 + half_win; ++x) {
      const double ix = 0.5 * (static_cast<double>(row[x + 1]) -
                              static_cast<double>(row[x - 1]));
      const double iy = 0.5 * (static_cast<double>(row_p[x]) -
                              static_cast<double>(row_m[x]));
      gxx += ix * ix;
      gxy += ix * iy;
      gyy += iy * iy;
    }
  }
  // Eigenvalues of [[gxx,gxy],[gxy,gyy]]: (tr ± sqrt(tr² − 4 det))/2
  const double tr = gxx + gyy;
  const double det = gxx * gyy - gxy * gxy;
  const double disc = std::max(0.0, tr * tr - 4.0 * det);
  const double s = std::sqrt(disc);
  const double lmax = 0.5 * (tr + s);
  const double lmin = 0.5 * (tr - s);
  if (!(lmax > 1e-12) || !std::isfinite(lmin) || !std::isfinite(lmax)) {
    return false;
  }
  ratio_out = lmin / lmax;
  return std::isfinite(ratio_out);
}

bool accept_or_texture_reject(
  FeatureTrackingResult & r,
  const cv::Mat & current_gray,
  const OpticalFlowConfig & config,
  TrackingBatchDiagnostics & diag)
{
  if (config.OF_min_corner_ratio > 0.0) {
    const int half = std::max(2, config.OF_window_size / 4);
    double ratio = std::numeric_limits<double>::quiet_NaN();
    if (destination_corner_ratio(
          current_gray, r.u_curr, r.v_curr, half, ratio))
    {
      r.corner_ratio = ratio;
      if (ratio < config.OF_min_corner_ratio) {
        r.reason = TrackingRejectionReason::PoorTextureConditioning;
        ++diag.rejection_counts[static_cast<std::size_t>(r.reason)];
        return false;
      }
    }
  }
  r.reason = TrackingRejectionReason::Accepted;
  ++diag.accepted_count;
  ++diag.rejection_counts[
    static_cast<std::size_t>(TrackingRejectionReason::Accepted)];
  return true;
}

const char * to_string(TrackingBatchStatus status)
{
  switch (status) {
    case TrackingBatchStatus::Ok: return "Ok";
    case TrackingBatchStatus::EmptyFeatures: return "EmptyFeatures";
    case TrackingBatchStatus::DuplicateFeatureIds: return "DuplicateFeatureIds";
    case TrackingBatchStatus::InvalidConfig: return "InvalidConfig";
    case TrackingBatchStatus::IncompatibleFrames: return "IncompatibleFrames";
  }
  return "Unknown";
}

TrackingBatchResult track_optical_flow(
  const CameraFrame & previous,
  const CameraFrame & current,
  const std::vector<SuppliedFeature> & supplied,
  const OpticalFlowConfig & config)
{
  const auto t0 = std::chrono::steady_clock::now();

  if (!config.is_valid()) {
    return make_batch_failure(
      TrackingBatchStatus::InvalidConfig, "invalid OpticalFlowConfig",
      supplied, TrackingRejectionReason::FramePairIncompatible);
  }

  const std::string pair_err = frame_pair_error(previous, current, config);
  if (!pair_err.empty()) {
    return make_batch_failure(
      TrackingBatchStatus::IncompatibleFrames, pair_err,
      supplied, TrackingRejectionReason::FramePairIncompatible);
  }

  if (supplied.empty()) {
    TrackingBatchResult out;
    out.status = TrackingBatchStatus::EmptyFeatures;
    out.status_detail = "no supplied features";
    double dt = std::numeric_limits<double>::quiet_NaN();
    (void)timestamp_delta_seconds(
      current.acquisition_stamp, previous.acquisition_stamp, dt);
    out.diagnostics.frame_interval_s = dt;
    out.diagnostics.tracking_time_s = 0.0;
    out.diagnostics.forward_time_s = 0.0;
    out.diagnostics.backward_time_s = 0.0;
    return out;
  }

  {
    std::unordered_set<FeatureTrackId> seen;
    seen.reserve(supplied.size() * 2);
    for (const auto & f : supplied) {
      if (!seen.insert(f.id).second) {
        return make_batch_failure(
          TrackingBatchStatus::DuplicateFeatureIds,
          "duplicate supplied feature identity",
          supplied, TrackingRejectionReason::DuplicateIdentity);
      }
    }
  }

  TrackingBatchResult out;
  out.status = TrackingBatchStatus::Ok;
  out.diagnostics.input_count = supplied.size();
  {
    double dt = std::numeric_limits<double>::quiet_NaN();
    (void)timestamp_delta_seconds(
      current.acquisition_stamp, previous.acquisition_stamp, dt);
    out.diagnostics.frame_interval_s = dt;
  }
  out.features.resize(supplied.size());

  const int width = previous.gray.cols;
  const int height = previous.gray.rows;
  const int margin = config.OF_image_border_margin;

  std::vector<cv::Point2f> prev_pts;
  prev_pts.reserve(supplied.size());
  std::vector<cv::Point2f> next_pts_init;
  next_pts_init.reserve(supplied.size());
  std::vector<std::size_t> fwd_index;
  fwd_index.reserve(supplied.size());
  bool any_assist = false;

  for (std::size_t i = 0; i < supplied.size(); ++i) {
    FeatureTrackingResult & r = out.features[i];
    const SuppliedFeature & f = supplied[i];
    r.id = f.id;
    r.u_prev = f.u;
    r.v_prev = f.v;

    if (!std::isfinite(f.u) || !std::isfinite(f.v)) {
      r.reason = TrackingRejectionReason::InvalidInputPoint;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    if (!point_in_geometric_image(f.u, f.v, width, height)) {
      r.reason = TrackingRejectionReason::PreviousPointOutsideImage;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    if (!point_in_image(f.u, f.v, width, height, margin)) {
      r.reason = TrackingRejectionReason::BorderMarginRejected;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    prev_pts.emplace_back(static_cast<float>(f.u), static_cast<float>(f.v));
    const bool assist = f.use_initial_flow && std::isfinite(f.u_init) &&
                        std::isfinite(f.v_init) &&
                        point_in_geometric_image(f.u_init, f.v_init, width, height);
    if (assist) {
      next_pts_init.emplace_back(
        static_cast<float>(f.u_init), static_cast<float>(f.v_init));
      r.used_initial_flow = true;
      any_assist = true;
      ++out.diagnostics.assisted_attempt_count;
    } else {
      // Unassisted: seed next with previous (OpenCV initial-flow convention).
      next_pts_init.emplace_back(
        static_cast<float>(f.u), static_cast<float>(f.v));
    }
    fwd_index.push_back(i);
  }

  if (prev_pts.empty()) {
    const auto t1 = std::chrono::steady_clock::now();
    out.diagnostics.tracking_time_s =
      std::chrono::duration<double>(t1 - t0).count();
    out.diagnostics.forward_time_s = 0.0;
    out.diagnostics.backward_time_s = 0.0;
    return out;
  }

  std::vector<cv::Point2f> next_pts = next_pts_init;
  std::vector<uchar> fwd_status;
  std::vector<float> fwd_err;
  const cv::Size win(
    config.OF_window_size, config.OF_window_size);
  const cv::TermCriteria criteria(
    cv::TermCriteria::COUNT | cv::TermCriteria::EPS,
    config.OF_max_iterations,
    config.OF_termination_epsilon);

  const int lk_flags = any_assist ? cv::OPTFLOW_USE_INITIAL_FLOW : 0;
  const auto tf0 = std::chrono::steady_clock::now();
  cv::calcOpticalFlowPyrLK(
    previous.gray, current.gray, prev_pts, next_pts,
    fwd_status, fwd_err, win, config.OF_pyramid_max_level, criteria,
    lk_flags, config.OF_min_eigenvalue);
  const auto tf1 = std::chrono::steady_clock::now();
  out.diagnostics.forward_time_s =
    std::chrono::duration<double>(tf1 - tf0).count();

  std::vector<cv::Point2f> back_pts_in;
  std::vector<std::size_t> back_index;
  back_pts_in.reserve(next_pts.size());
  back_index.reserve(next_pts.size());

  for (std::size_t k = 0; k < fwd_index.size(); ++k) {
    FeatureTrackingResult & r = out.features[fwd_index[k]];
    const bool st = (k < fwd_status.size()) && (fwd_status[k] != 0);
    r.forward_status = st;
    if (k < fwd_err.size() && std::isfinite(fwd_err[k])) {
      r.forward_error = static_cast<double>(fwd_err[k]);
    }
    if (!st || k >= next_pts.size()) {
      r.reason = TrackingRejectionReason::ForwardTrackingFailed;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    const double u = static_cast<double>(next_pts[k].x);
    const double v = static_cast<double>(next_pts[k].y);
    if (!std::isfinite(u) || !std::isfinite(v)) {
      r.reason = TrackingRejectionReason::NonfiniteForwardResult;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    r.u_curr = u;
    r.v_curr = v;
    ++out.diagnostics.forward_success_count;

    if (!point_in_geometric_image(u, v, width, height)) {
      r.reason = TrackingRejectionReason::CurrentPointOutsideImage;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }
    if (!point_in_image(u, v, width, height, margin)) {
      r.reason = TrackingRejectionReason::BorderMarginRejected;
      ++out.diagnostics.rejection_counts[
        static_cast<std::size_t>(r.reason)];
      continue;
    }

    if (!config.OF_forward_backward_enable) {
      (void)accept_or_texture_reject(
        r, current.gray, config, out.diagnostics);
      continue;
    }

    back_pts_in.emplace_back(next_pts[k]);
    back_index.push_back(fwd_index[k]);
  }

  double backward_time = 0.0;
  if (config.OF_forward_backward_enable && !back_pts_in.empty()) {
    std::vector<cv::Point2f> back_pts_out;
    std::vector<uchar> back_status;
    std::vector<float> back_err;
    const auto tb0 = std::chrono::steady_clock::now();
    cv::calcOpticalFlowPyrLK(
      current.gray, previous.gray, back_pts_in, back_pts_out,
      back_status, back_err, win, config.OF_pyramid_max_level, criteria,
      0, config.OF_min_eigenvalue);
    const auto tb1 = std::chrono::steady_clock::now();
    backward_time = std::chrono::duration<double>(tb1 - tb0).count();

    out.diagnostics.backward_evaluated_count = back_index.size();
    std::vector<double> fb_samples;
    fb_samples.reserve(back_index.size());

    for (std::size_t k = 0; k < back_index.size(); ++k) {
      FeatureTrackingResult & r = out.features[back_index[k]];
      r.backward_evaluated = true;
      const bool st = (k < back_status.size()) && (back_status[k] != 0);
      r.backward_status = st;
      if (!st || k >= back_pts_out.size()) {
        r.reason = TrackingRejectionReason::BackwardTrackingFailed;
        ++out.diagnostics.rejection_counts[
          static_cast<std::size_t>(r.reason)];
        continue;
      }
      const double bu = static_cast<double>(back_pts_out[k].x);
      const double bv = static_cast<double>(back_pts_out[k].y);
      if (!std::isfinite(bu) || !std::isfinite(bv)) {
        r.reason = TrackingRejectionReason::BackwardTrackingFailed;
        ++out.diagnostics.rejection_counts[
          static_cast<std::size_t>(r.reason)];
        continue;
      }
      ++out.diagnostics.backward_success_count;
      const double du = r.u_prev - bu;
      const double dv = r.v_prev - bv;
      const double e_fb = std::sqrt(du * du + dv * dv);
      r.forward_backward_error = e_fb;
      fb_samples.push_back(e_fb);
      if (e_fb > config.OF_forward_backward_max_error) {
        r.reason = TrackingRejectionReason::ForwardBackwardRejected;
        ++out.diagnostics.rejection_counts[
          static_cast<std::size_t>(r.reason)];
        continue;
      }
      (void)accept_or_texture_reject(
        r, current.gray, config, out.diagnostics);
    }
    compute_fb_stats(out.diagnostics, fb_samples);
  }

  out.diagnostics.backward_time_s = backward_time;
  for (const auto & f : out.features) {
    if (f.accepted() && f.used_initial_flow) {
      ++out.diagnostics.assisted_accepted_count;
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  out.diagnostics.tracking_time_s =
    std::chrono::duration<double>(t1 - t0).count();
  return out;
}

TrackingBatchResult track_optical_flow_with_assist_fallback(
  const CameraFrame & previous,
  const CameraFrame & current,
  const std::vector<SuppliedFeature> & supplied,
  const OpticalFlowConfig & config)
{
  TrackingBatchResult primary =
    track_optical_flow(previous, current, supplied, config);
  if (primary.status != TrackingBatchStatus::Ok) {
    return primary;
  }

  std::vector<SuppliedFeature> retry;
  std::vector<std::size_t> retry_idx;
  for (std::size_t i = 0; i < primary.features.size(); ++i) {
    const auto & r = primary.features[i];
    if (r.accepted() || !r.used_initial_flow) {
      continue;
    }
    // At most one conventional fallback: clear assist flags.
    SuppliedFeature s = supplied[i];
    s.use_initial_flow = false;
    s.u_init = std::numeric_limits<double>::quiet_NaN();
    s.v_init = std::numeric_limits<double>::quiet_NaN();
    retry.push_back(s);
    retry_idx.push_back(i);
    ++primary.diagnostics.fallback_attempt_count;
  }
  if (retry.empty()) {
    return primary;
  }

  TrackingBatchResult fb =
    track_optical_flow(previous, current, retry, config);
  for (std::size_t k = 0; k < retry_idx.size() && k < fb.features.size(); ++k) {
    FeatureTrackingResult & dst = primary.features[retry_idx[k]];
    if (fb.features[k].accepted()) {
      // Adjust rejection bookkeeping: move from reject → accept.
      if (dst.reason != TrackingRejectionReason::Accepted) {
        const auto old = static_cast<std::size_t>(dst.reason);
        if (old < 12 && primary.diagnostics.rejection_counts[old] > 0) {
          --primary.diagnostics.rejection_counts[old];
        }
      }
      dst = fb.features[k];
      dst.used_initial_flow = false;
      dst.used_conventional_fallback = true;
      ++primary.diagnostics.accepted_count;
      ++primary.diagnostics.fallback_success_count;
      ++primary.diagnostics.rejection_counts[
        static_cast<std::size_t>(TrackingRejectionReason::Accepted)];
    }
  }
  return primary;
}

cv::Mat render_tracking_overlay(
  const cv::Mat & gray_source,
  const TrackingBatchResult & batch,
  bool draw_rejected,
  bool draw_ids)
{
  cv::Mat bgr;
  if (gray_source.empty()) {
    return bgr;
  }
  if (gray_source.type() == CV_8UC1) {
    cv::cvtColor(gray_source, bgr, cv::COLOR_GRAY2BGR);
  } else if (gray_source.type() == CV_8UC3) {
    bgr = gray_source.clone();
  } else {
    return bgr;
  }

  int accepted = 0;
  int rejected = 0;
  for (const auto & f : batch.features) {
    if (f.accepted()) {
      ++accepted;
      const cv::Point2f p0(
        static_cast<float>(f.u_prev), static_cast<float>(f.v_prev));
      const cv::Point2f p1(
        static_cast<float>(f.u_curr), static_cast<float>(f.v_curr));
      cv::circle(bgr, p0, 2, cv::Scalar(80, 180, 80), 1, cv::LINE_AA);
      cv::circle(bgr, p1, 2, cv::Scalar(40, 220, 40), -1, cv::LINE_AA);
      cv::arrowedLine(bgr, p0, p1, cv::Scalar(40, 200, 40), 1, cv::LINE_AA, 0, 0.25);
      if (draw_ids) {
        cv::putText(
          bgr, std::to_string(f.id), p1 + cv::Point2f(3.f, -3.f),
          cv::FONT_HERSHEY_SIMPLEX, 0.3, cv::Scalar(200, 255, 200), 1, cv::LINE_AA);
      }
    } else if (draw_rejected) {
      ++rejected;
      const cv::Point2f p0(
        static_cast<float>(f.u_prev), static_cast<float>(f.v_prev));
      cv::circle(bgr, p0, 2, cv::Scalar(40, 40, 220), 1, cv::LINE_AA);
      if (std::isfinite(f.u_curr) && std::isfinite(f.v_curr)) {
        const cv::Point2f p1(
          static_cast<float>(f.u_curr), static_cast<float>(f.v_curr));
        cv::line(bgr, p0, p1, cv::Scalar(40, 40, 180), 1, cv::LINE_AA);
      }
    }
  }

  char buf[128];
  std::snprintf(
    buf, sizeof(buf), "acc=%d rej=%d fb_med=%.3f",
    accepted, rejected,
    batch.diagnostics.fb_error_median);
  cv::putText(
    bgr, buf, cv::Point(8, 16), cv::FONT_HERSHEY_SIMPLEX, 0.45,
    cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
  return bgr;
}

}  // namespace visual
}  // namespace nam
