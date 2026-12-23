#ifndef NAM_VISUAL_DETECTION_MASK_HPP
#define NAM_VISUAL_DETECTION_MASK_HPP

// Composite detection eligibility mask (NAM-A3.3).
// Convention: CV_8UC1, 0 = detection prohibited, 255 = detection permitted.
// Exclusion inputs use the same convention (0 = exclude / prohibit).

#include "timestamp.hpp"
#include "visual/camera_frame.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace nam
{
namespace visual
{

enum class MaskStatus : std::uint8_t
{
  Ok = 0,
  MissingOptional = 1,
  InvalidDimensions = 2,
  CalibrationMismatch = 3,
  FrameMismatch = 4,
  TimestampIncompatible = 5,
  EmptyImage = 6,
};

// Externally supplied exclusion mask (mapped landmarks or targets).
// Optional: absence is MissingOptional, distinct from an all-permitted mask.
struct ExclusionMask
{
  cv::Mat mask;  // CV_8UC1; 0 = exclude, 255 = allow (same as eligibility)
  Timestamp acquisition_stamp = 0;
  std::uint64_t calibration_generation = 0;
  std::string optical_frame;
  bool present = false;  // false → optional absence
};

struct MaskCompositionConfig
{
  int border_margin_px = 5;
  int candidate_exclusion_radius_px = 10;
  int mapped_exclusion_radius_px = 20;
};

struct MaskCompositionDiagnostics
{
  double valid_area_fraction = 0.0;
  double candidate_excluded_fraction = 0.0;
  double mapped_excluded_fraction = 0.0;
  double target_excluded_fraction = 0.0;
  double union_excluded_fraction = 0.0;
  double eligible_area_fraction = 0.0;
  MaskStatus mapped_status = MaskStatus::MissingOptional;
  MaskStatus target_status = MaskStatus::MissingOptional;
  std::string detail;
};

struct MaskCompositionResult
{
  MaskStatus status = MaskStatus::Ok;
  cv::Mat eligibility;  // final M_detect
  cv::Mat valid;        // M_valid
  cv::Mat candidate_excl;
  cv::Mat mapped_excl;
  cv::Mat target_excl;
  MaskCompositionDiagnostics diagnostics;
};

const char * to_string(MaskStatus s);

// Build M_valid from image size + border margin.
cv::Mat make_valid_region_mask(int width, int height, int border_margin_px);

// Dilate point exclusions into a 0/255 exclusion mask (0 at excluded disks).
cv::Mat make_point_exclusion_mask(
  int width, int height,
  const std::vector<cv::Point2f> & points,
  int radius_px);

// Validate optional exclusion against current frame. MissingOptional if !present.
MaskStatus validate_exclusion_mask(
  const ExclusionMask & excl, const CameraFrame & frame, std::string * detail = nullptr);

// Compose:
//   M_detect = M_valid AND NOT M_mapped AND NOT M_candidate AND NOT M_target
// Mapped/target optional: MissingOptional → treat as no exclusion.
// If mapped/target Present but invalid → status != Ok and eligibility empty
// (conservative: suspend replenishment).
MaskCompositionResult compose_detection_mask(
  const CameraFrame & frame,
  const std::vector<cv::Point2f> & active_candidate_pixels,
  const ExclusionMask & mapped_exclusion,
  const ExclusionMask & target_exclusion,
  const MaskCompositionConfig & config);

// True iff pixel (u,v) is eligible (255) in mask.
bool pixel_eligible(const cv::Mat & eligibility, double u, double v);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_DETECTION_MASK_HPP
