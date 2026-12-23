#include "visual/detection_mask.hpp"

#include <opencv2/imgproc.hpp>

#include <cmath>

namespace nam
{
namespace visual
{

const char * to_string(MaskStatus s)
{
  switch (s) {
    case MaskStatus::Ok: return "Ok";
    case MaskStatus::MissingOptional: return "MissingOptional";
    case MaskStatus::InvalidDimensions: return "InvalidDimensions";
    case MaskStatus::CalibrationMismatch: return "CalibrationMismatch";
    case MaskStatus::FrameMismatch: return "FrameMismatch";
    case MaskStatus::TimestampIncompatible: return "TimestampIncompatible";
    case MaskStatus::EmptyImage: return "EmptyImage";
  }
  return "Unknown";
}

cv::Mat make_valid_region_mask(int width, int height, int border_margin_px)
{
  cv::Mat m(height, width, CV_8UC1, cv::Scalar(0));
  if (width <= 0 || height <= 0 || border_margin_px < 0) {
    return m;
  }
  const int x0 = border_margin_px;
  const int y0 = border_margin_px;
  const int x1 = width - border_margin_px;
  const int y1 = height - border_margin_px;
  if (x1 > x0 && y1 > y0) {
    m(cv::Rect(x0, y0, x1 - x0, y1 - y0)).setTo(255);
  }
  return m;
}

cv::Mat make_point_exclusion_mask(
  int width, int height,
  const std::vector<cv::Point2f> & points,
  int radius_px)
{
  cv::Mat m(height, width, CV_8UC1, cv::Scalar(255));
  if (width <= 0 || height <= 0 || radius_px <= 0) {
    return m;
  }
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    cv::circle(
      m, cv::Point(cvRound(p.x), cvRound(p.y)), radius_px, cv::Scalar(0),
      cv::FILLED, cv::LINE_8);
  }
  return m;
}

MaskStatus validate_exclusion_mask(
  const ExclusionMask & excl, const CameraFrame & frame, std::string * detail)
{
  if (!excl.present) {
    if (detail) {
      *detail = "optional mask absent";
    }
    return MaskStatus::MissingOptional;
  }
  if (excl.mask.empty() || excl.mask.type() != CV_8UC1) {
    if (detail) {
      *detail = "empty or non-CV_8UC1 mask";
    }
    return MaskStatus::InvalidDimensions;
  }
  if (excl.mask.cols != frame.gray.cols || excl.mask.rows != frame.gray.rows) {
    if (detail) {
      *detail = "mask dimensions mismatch frame";
    }
    return MaskStatus::InvalidDimensions;
  }
  if (excl.calibration_generation != 0 && frame.calibration_generation != 0 &&
      excl.calibration_generation != frame.calibration_generation)
  {
    if (detail) {
      *detail = "calibration generation mismatch";
    }
    return MaskStatus::CalibrationMismatch;
  }
  if (!excl.optical_frame.empty() && !frame.optical_frame.empty() &&
      excl.optical_frame != frame.optical_frame)
  {
    if (detail) {
      *detail = "optical frame mismatch";
    }
    return MaskStatus::FrameMismatch;
  }
  // Exact frame association: stamp must match current acquisition.
  if (excl.acquisition_stamp != 0 &&
      excl.acquisition_stamp != frame.acquisition_stamp)
  {
    if (detail) {
      *detail = "mask acquisition stamp != frame stamp";
    }
    return MaskStatus::TimestampIncompatible;
  }
  return MaskStatus::Ok;
}

namespace
{

double fraction_zero(const cv::Mat & m)
{
  if (m.empty()) {
    return 0.0;
  }
  const int zeros = m.total() - cv::countNonZero(m);
  return static_cast<double>(zeros) / static_cast<double>(m.total());
}

double fraction_nonzero(const cv::Mat & m)
{
  if (m.empty()) {
    return 0.0;
  }
  return static_cast<double>(cv::countNonZero(m)) /
         static_cast<double>(m.total());
}

}  // namespace

MaskCompositionResult compose_detection_mask(
  const CameraFrame & frame,
  const std::vector<cv::Point2f> & active_candidate_pixels,
  const ExclusionMask & mapped_exclusion,
  const ExclusionMask & target_exclusion,
  const MaskCompositionConfig & config)
{
  MaskCompositionResult out;
  if (frame.gray.empty()) {
    out.status = MaskStatus::EmptyImage;
    out.diagnostics.detail = "empty frame";
    return out;
  }
  const int w = frame.gray.cols;
  const int h = frame.gray.rows;

  out.valid = make_valid_region_mask(w, h, config.border_margin_px);
  out.candidate_excl = make_point_exclusion_mask(
    w, h, active_candidate_pixels, config.candidate_exclusion_radius_px);

  // Mapped exclusion: optional points-mask or full mask.
  std::string mapped_detail;
  out.diagnostics.mapped_status =
    validate_exclusion_mask(mapped_exclusion, frame, &mapped_detail);
  if (out.diagnostics.mapped_status == MaskStatus::MissingOptional) {
    out.mapped_excl = cv::Mat(h, w, CV_8UC1, cv::Scalar(255));
  } else if (out.diagnostics.mapped_status != MaskStatus::Ok) {
    out.status = out.diagnostics.mapped_status;
    out.diagnostics.detail = "mapped: " + mapped_detail;
    return out;
  } else {
    out.mapped_excl = mapped_exclusion.mask;
  }

  std::string target_detail;
  out.diagnostics.target_status =
    validate_exclusion_mask(target_exclusion, frame, &target_detail);
  if (out.diagnostics.target_status == MaskStatus::MissingOptional) {
    out.target_excl = cv::Mat(h, w, CV_8UC1, cv::Scalar(255));
  } else if (out.diagnostics.target_status != MaskStatus::Ok) {
    out.status = out.diagnostics.target_status;
    out.diagnostics.detail = "target: " + target_detail;
    return out;
  } else {
    out.target_excl = target_exclusion.mask;
  }

  // M_detect = M_valid & candidate & mapped & target  (255 where all allow)
  out.eligibility = out.valid.clone();
  cv::bitwise_and(out.eligibility, out.candidate_excl, out.eligibility);
  cv::bitwise_and(out.eligibility, out.mapped_excl, out.eligibility);
  cv::bitwise_and(out.eligibility, out.target_excl, out.eligibility);

  out.diagnostics.valid_area_fraction = fraction_nonzero(out.valid);
  out.diagnostics.candidate_excluded_fraction = fraction_zero(out.candidate_excl);
  out.diagnostics.mapped_excluded_fraction = fraction_zero(out.mapped_excl);
  out.diagnostics.target_excluded_fraction = fraction_zero(out.target_excl);
  // Union excluded relative to full image: where eligibility is 0 inside valid,
  // or simply 1 - eligible/full.
  out.diagnostics.eligible_area_fraction = fraction_nonzero(out.eligibility);
  out.diagnostics.union_excluded_fraction =
    1.0 - out.diagnostics.eligible_area_fraction;
  out.status = MaskStatus::Ok;
  return out;
}

bool pixel_eligible(const cv::Mat & eligibility, double u, double v)
{
  if (eligibility.empty() || eligibility.type() != CV_8UC1) {
    return false;
  }
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  const int x = static_cast<int>(std::floor(u));
  const int y = static_cast<int>(std::floor(v));
  if (x < 0 || y < 0 || x >= eligibility.cols || y >= eligibility.rows) {
    return false;
  }
  return eligibility.at<uint8_t>(y, x) != 0;
}

}  // namespace visual
}  // namespace nam
