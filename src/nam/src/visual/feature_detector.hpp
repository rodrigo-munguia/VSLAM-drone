#ifndef NAM_VISUAL_FEATURE_DETECTOR_HPP
#define NAM_VISUAL_FEATURE_DETECTOR_HPP

// Mask-aware GFTT detection + grid spatial selection (NAM-A3.3).
// No descriptors. SSC not used (provenance unresolved).

#include "nam_config.hpp"
#include "visual/detection_mask.hpp"

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace nam
{
namespace visual
{

enum class DetectorKind : std::uint8_t
{
  Gftt = 0,
  Fast = 1,  // comparison only; production default remains GFTT
};

enum class DetectionStatus : std::uint8_t
{
  Ok = 0,
  InvalidInput = 1,
  MaskSuspend = 2,  // invalid required exclusion → no detection
  NoEligibleArea = 3,
  CapacitySaturated = 4,
};

struct DetectedFeature
{
  double u = 0.0;
  double v = 0.0;
  float response = 0.0f;
};

struct FeatureDetectionDiagnostics
{
  std::size_t raw_detector_count = 0;
  std::size_t admitted_count = 0;
  std::size_t rejected_mask = 0;
  std::size_t rejected_separation = 0;
  std::size_t rejected_capacity = 0;
  double detection_time_s = 0.0;
  double selection_time_s = 0.0;
  int occupied_grid_cells = 0;
  int eligible_grid_cells = 0;
  std::string limit_reason;
};

struct FeatureDetectionResult
{
  DetectionStatus status = DetectionStatus::InvalidInput;
  std::vector<DetectedFeature> features;
  FeatureDetectionDiagnostics diagnostics;
};

const char * to_string(DetectionStatus s);
const char * to_string(DetectorKind k);

// Detect + spatially select new features in eligibility mask.
// existing_points: current-frame active candidates (and any other occupied pts).
// cell_priorities: optional soft weights in [0, 1], row-major
// Feature_grid_rows × Feature_grid_columns (NAM-A5). They bias how many
// features each cell receives but never admit an ineligible pixel. Null, wrong
// size or non-finite → plain occupancy / response order.
FeatureDetectionResult detect_and_select_features(
  const cv::Mat & gray,
  const cv::Mat & eligibility_mask,
  const std::vector<cv::Point2f> & existing_points,
  const FeatureManagementConfig & config,
  DetectorKind kind = DetectorKind::Gftt,
  const std::vector<float> * cell_priorities = nullptr);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_FEATURE_DETECTOR_HPP
