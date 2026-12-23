#include "visual/landmark_descriptor_store.hpp"

#include <unordered_set>

namespace nam
{
namespace visual
{

const char * to_string(DescriptorValidity v)
{
  switch (v) {
    case DescriptorValidity::Valid: return "Valid";
    case DescriptorValidity::Missing: return "Missing";
    case DescriptorValidity::Invalid: return "Invalid";
    case DescriptorValidity::IncompatibleCalibration: return "IncompatibleCalibration";
    case DescriptorValidity::ExpiredFrame: return "ExpiredFrame";
  }
  return "Unknown";
}

const char * to_string(DescriptorStoreStatus s)
{
  switch (s) {
    case DescriptorStoreStatus::Ok: return "Ok";
    case DescriptorStoreStatus::Duplicate: return "Duplicate";
    case DescriptorStoreStatus::UnknownLandmark: return "UnknownLandmark";
    case DescriptorStoreStatus::CapacityExceeded: return "CapacityExceeded";
    case DescriptorStoreStatus::InvalidDescriptor: return "InvalidDescriptor";
    case DescriptorStoreStatus::InvalidInput: return "InvalidInput";
  }
  return "Unknown";
}

LandmarkDescriptorStore::LandmarkDescriptorStore(std::size_t capacity)
: capacity_(capacity == 0 ? 1 : capacity)
{
  diag_.capacity = capacity_;
}

void LandmarkDescriptorStore::set_capacity(std::size_t capacity)
{
  capacity_ = capacity == 0 ? 1 : capacity;
  diag_.capacity = capacity_;
}

DescriptorStoreStatus LandmarkDescriptorStore::insert(const ReferenceDescriptor & record)
{
  if (record.landmark_id == 0 || record.bytes.empty() ||
      record.validity != DescriptorValidity::Valid)
  {
    return DescriptorStoreStatus::InvalidInput;
  }
  if (records_.count(record.landmark_id) != 0) {
    ++diag_.rejected_duplicate;
    return DescriptorStoreStatus::Duplicate;
  }
  if (records_.size() >= capacity_) {
    ++diag_.rejected_capacity;
    return DescriptorStoreStatus::CapacityExceeded;
  }
  records_[record.landmark_id] = record;
  ++diag_.created;
  diag_.stored = records_.size();
  return DescriptorStoreStatus::Ok;
}

DescriptorStoreStatus LandmarkDescriptorStore::create_from_observation(
  LandmarkId landmark_id,
  const ExtractedDescriptor & descriptor,
  Timestamp acquisition_stamp,
  std::uint64_t calibration_generation)
{
  if (landmark_id == 0 || !descriptor.valid || descriptor.bytes.empty()) {
    return DescriptorStoreStatus::InvalidDescriptor;
  }
  ReferenceDescriptor rec;
  rec.landmark_id = landmark_id;
  rec.type = DescriptorType::Orb256;
  rec.bytes = descriptor.bytes;
  rec.acquisition_stamp = acquisition_stamp;
  rec.u = descriptor.u;
  rec.v = descriptor.v;
  rec.calibration_generation = calibration_generation;
  rec.angle_deg = descriptor.angle_deg;
  rec.size_px = descriptor.size_px;
  rec.octave = descriptor.octave;
  rec.validity = DescriptorValidity::Valid;
  return insert(rec);
}

std::optional<ReferenceDescriptor> LandmarkDescriptorStore::get(LandmarkId id) const
{
  const auto it = records_.find(id);
  if (it == records_.end()) {
    return std::nullopt;
  }
  return it->second;
}

bool LandmarkDescriptorStore::has_usable(LandmarkId id) const
{
  const auto it = records_.find(id);
  return it != records_.end() && it->second.usable();
}

bool LandmarkDescriptorStore::remove(LandmarkId id)
{
  const auto n = records_.erase(id);
  if (n > 0) {
    ++diag_.removed;
    diag_.stored = records_.size();
    return true;
  }
  return false;
}

void LandmarkDescriptorStore::clear()
{
  records_.clear();
  diag_.stored = 0;
}

std::size_t LandmarkDescriptorStore::retain_only(
  const std::vector<LandmarkId> & keep_ids)
{
  std::unordered_set<LandmarkId> keep(keep_ids.begin(), keep_ids.end());
  std::size_t removed = 0;
  for (auto it = records_.begin(); it != records_.end();) {
    if (keep.count(it->first) == 0) {
      it = records_.erase(it);
      ++removed;
      ++diag_.removed;
    } else {
      ++it;
    }
  }
  diag_.stored = records_.size();
  return removed;
}

std::size_t LandmarkDescriptorStore::mark_incompatible_with_calibration(
  std::uint64_t new_generation)
{
  std::size_t n = 0;
  for (auto & kv : records_) {
    if (kv.second.calibration_generation != new_generation &&
        kv.second.validity == DescriptorValidity::Valid)
    {
      kv.second.validity = DescriptorValidity::IncompatibleCalibration;
      ++n;
      ++diag_.marked_incompatible;
    }
  }
  return n;
}

}  // namespace visual
}  // namespace nam
