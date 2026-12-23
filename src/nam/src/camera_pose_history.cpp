#include "camera_pose_history.hpp"

#include "nam_types.hpp"

namespace nam
{

CameraPoseHistory::CameraPoseHistory(CameraPoseHistoryConfig cfg)
: cfg_(std::move(cfg))
{
}

void CameraPoseHistory::clear()
{
  records_.clear();
}

bool CameraPoseHistory::insert(const CameraPoseRecord & record)
{
  if (!cfg_.is_valid() || record.acquisition_stamp <= 0) {
    return false;
  }
  if (!is_finite_mat(record.pose.R_WC) || !is_finite_vec(record.pose.p_WC)) {
    return false;
  }

  for (auto & existing : records_) {
    if (existing.acquisition_stamp == record.acquisition_stamp) {
      existing = record;
      prune(record.acquisition_stamp);
      return true;
    }
  }

  // Keep ascending stamp order.
  auto it = records_.begin();
  while (it != records_.end() && it->acquisition_stamp < record.acquisition_stamp) {
    ++it;
  }
  records_.insert(it, record);
  prune(record.acquisition_stamp);
  return true;
}

std::optional<CameraPoseRecord> CameraPoseHistory::find(Timestamp stamp) const
{
  for (const auto & r : records_) {
    if (r.acquisition_stamp == stamp) {
      return r;
    }
  }
  return std::nullopt;
}

std::optional<CameraPoseRecord> CameraPoseHistory::find_sequence(
  std::uint64_t sequence) const
{
  for (const auto & r : records_) {
    if (r.frame_sequence == sequence) {
      return r;
    }
  }
  return std::nullopt;
}

void CameraPoseHistory::prune(Timestamp newest_stamp)
{
  if (cfg_.max_age_ns > 0 && newest_stamp > 0) {
    const Timestamp cutoff =
      (newest_stamp > static_cast<Timestamp>(cfg_.max_age_ns))
        ? (newest_stamp - static_cast<Timestamp>(cfg_.max_age_ns))
        : Timestamp{0};
    while (!records_.empty() && records_.front().acquisition_stamp < cutoff) {
      records_.pop_front();
    }
  }
  while (static_cast<int>(records_.size()) > cfg_.max_poses) {
    records_.pop_front();
  }
}

void CameraPoseHistory::invalidate_calibration(std::uint64_t surviving_generation)
{
  auto it = records_.begin();
  while (it != records_.end()) {
    if (it->calibration_generation != surviving_generation) {
      it = records_.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace nam
