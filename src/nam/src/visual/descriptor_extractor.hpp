#ifndef NAM_VISUAL_DESCRIPTOR_EXTRACTOR_HPP
#define NAM_VISUAL_DESCRIPTOR_EXTRACTOR_HPP

// Selective ORB descriptor extraction at supplied native-pixel locations
// (NAM-A3.5 Gate A). Does not replace GFTT detection. OpenCV-dependent;
// nam_core remains OpenCV-free.

#include "timestamp.hpp"

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace nam
{
namespace visual
{

enum class DescriptorType : std::uint8_t
{
  Orb256 = 0,  // OpenCV ORB, WTA_K=2 → 32 bytes, NORM_HAMMING
};

enum class DescriptorOrientPolicy : std::uint8_t
{
  // Leave KeyPoint::angle = -1 so ORB::compute estimates intensity-centroid
  // orientation. Documented OpenCV behavior for supplied keypoints.
  OrbComputed = 0,
  // Force upright (angle = 0). Useful for diagnostics / negative controls.
  Upright = 1,
};

struct DescriptorExtractorConfig
{
  DescriptorType type = DescriptorType::Orb256;
  DescriptorOrientPolicy orientation = DescriptorOrientPolicy::OrbComputed;
  float patch_size_px = 31.0f;   // ORB support region (KeyPoint::size)
  int border_margin_px = 16;     // reject keypoints needing support outside image
  int nfeatures = 500;           // ORB factory (unused for compute-only path)
  float scale_factor = 1.2f;
  int nlevels = 1;               // single octave for supplied-point recovery
  int edge_threshold = 31;
  int first_level = 0;
  int wta_k = 2;                 // → NORM_HAMMING
  int patch_size = 31;
  int fast_threshold = 20;

  bool is_valid() const;
};

struct SuppliedKeypoint
{
  double u = 0.0;
  double v = 0.0;
  std::uint64_t tag = 0;  // caller identity (TrackId / LandmarkId / index)
};

enum class DescriptorExtractStatus : std::uint8_t
{
  Ok = 0,
  InvalidImage = 1,
  InvalidConfig = 2,
  EmptyRequest = 3,
  AllRejected = 4,
};

struct ExtractedDescriptor
{
  std::uint64_t tag = 0;
  double u = 0.0;
  double v = 0.0;
  float angle_deg = 0.0f;
  float size_px = 0.0f;
  int octave = 0;
  bool valid = false;
  // 32 bytes for Orb256; empty if invalid.
  std::vector<std::uint8_t> bytes;
};

struct DescriptorExtractResult
{
  DescriptorExtractStatus status = DescriptorExtractStatus::EmptyRequest;
  std::vector<ExtractedDescriptor> descriptors;  // same order as request; invalid rows marked
  std::size_t valid_count = 0;
  std::size_t rejected_border = 0;
  std::size_t rejected_by_opencv = 0;
};

// Compute ORB descriptors at supplied native-pixel coordinates.
// Preserves request order: descriptors[i].tag == request[i].tag.
// Keypoints rejected near borders are returned with valid=false (no silent remap).
DescriptorExtractResult extract_orb_at_locations(
  const cv::Mat & image_gray,
  const std::vector<SuppliedKeypoint> & request,
  const DescriptorExtractorConfig & config = DescriptorExtractorConfig{});

// Hamming distance for equal-length binary descriptors (WTA_K=2).
int hamming_distance(
  const std::vector<std::uint8_t> & a,
  const std::vector<std::uint8_t> & b);

const char * to_string(DescriptorExtractStatus s);
const char * to_string(DescriptorType t);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_DESCRIPTOR_EXTRACTOR_HPP
