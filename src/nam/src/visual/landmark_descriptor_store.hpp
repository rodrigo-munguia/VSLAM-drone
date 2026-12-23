#ifndef NAM_VISUAL_LANDMARK_DESCRIPTOR_STORE_HPP
#define NAM_VISUAL_LANDMARK_DESCRIPTOR_STORE_HPP

// Reference descriptor ownership by LandmarkId (NAM-A3.5 Gate A).
// Visual front-end metadata only — Cartesian landmarks remain in NavigationFilter.
// Fixed single-reference policy (no auto-refresh). Capacity bounded by Max_landmarks.

#include "landmark_index.hpp"
#include "timestamp.hpp"
#include "visual/descriptor_extractor.hpp"

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

namespace nam
{
namespace visual
{

enum class DescriptorValidity : std::uint8_t
{
  Valid = 0,
  Missing = 1,
  Invalid = 2,
  IncompatibleCalibration = 3,
  ExpiredFrame = 4,
};

struct ReferenceDescriptor
{
  LandmarkId landmark_id = 0;
  DescriptorType type = DescriptorType::Orb256;
  std::vector<std::uint8_t> bytes;
  Timestamp acquisition_stamp = 0;
  double u = 0.0;
  double v = 0.0;
  std::uint64_t calibration_generation = 0;
  float angle_deg = 0.0f;
  float size_px = 31.0f;
  int octave = 0;
  DescriptorValidity validity = DescriptorValidity::Missing;

  bool usable() const
  {
    return validity == DescriptorValidity::Valid && !bytes.empty();
  }
};

enum class DescriptorStoreStatus : std::uint8_t
{
  Ok = 0,
  Duplicate = 1,
  UnknownLandmark = 2,
  CapacityExceeded = 3,
  InvalidDescriptor = 4,
  InvalidInput = 5,
};

struct DescriptorStoreDiagnostics
{
  std::size_t stored = 0;
  std::size_t capacity = 0;
  std::uint64_t created = 0;
  std::uint64_t rejected_duplicate = 0;
  std::uint64_t rejected_capacity = 0;
  std::uint64_t removed = 0;
  std::uint64_t marked_incompatible = 0;
};

class LandmarkDescriptorStore
{
public:
  explicit LandmarkDescriptorStore(std::size_t capacity = kDefaultMaxLandmarks);

  void set_capacity(std::size_t capacity);
  std::size_t capacity() const { return capacity_; }
  std::size_t size() const { return records_.size(); }

  // Insert or reject duplicate. Does not overwrite (fixed-reference policy).
  DescriptorStoreStatus insert(const ReferenceDescriptor & record);

  // Production interface for future candidate→mapped promotion.
  DescriptorStoreStatus create_from_observation(
    LandmarkId landmark_id,
    const ExtractedDescriptor & descriptor,
    Timestamp acquisition_stamp,
    std::uint64_t calibration_generation);

  std::optional<ReferenceDescriptor> get(LandmarkId id) const;
  bool has_usable(LandmarkId id) const;

  bool remove(LandmarkId id);
  void clear();

  // After landmark removal / compaction: drop ids not in keep set.
  std::size_t retain_only(const std::vector<LandmarkId> & keep_ids);

  // Calibration / image-domain change: mark all incompatible (conservative).
  std::size_t mark_incompatible_with_calibration(std::uint64_t new_generation);

  const DescriptorStoreDiagnostics & diagnostics() const { return diag_; }

  // Payload bytes for one Orb256 descriptor (excludes metadata).
  static constexpr std::size_t kOrb256PayloadBytes = 32;
  // Approximate per-record metadata overhead beyond descriptor bytes.
  static constexpr std::size_t kApproxMetadataBytes = 64;

private:
  std::size_t capacity_;
  std::unordered_map<LandmarkId, ReferenceDescriptor> records_;
  DescriptorStoreDiagnostics diag_;
};

const char * to_string(DescriptorValidity v);
const char * to_string(DescriptorStoreStatus s);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_LANDMARK_DESCRIPTOR_STORE_HPP
