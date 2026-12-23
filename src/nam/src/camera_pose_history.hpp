#ifndef NAM_CAMERA_POSE_HISTORY_HPP
#define NAM_CAMERA_POSE_HISTORY_HPP

// Bounded acquisition-time camera pose buffer (NAM-A4).
// Outside the authoritative EKF — shared by candidate observation references.

#include "timestamp.hpp"
#include "visual_measurements.hpp"

#include <armadillo>
#include <cstdint>
#include <deque>
#include <optional>

namespace nam
{

struct CameraPoseHistoryConfig
{
  int max_poses = 64;
  // 0 = no age limit.
  std::int64_t max_age_ns = 0;

  bool is_valid() const
  {
    return max_poses > 0 && max_age_ns >= 0;
  }
};

struct CameraPoseRecord
{
  Timestamp acquisition_stamp{0};
  std::uint64_t frame_sequence{0};
  std::uint64_t calibration_generation{0};
  CameraPose pose{};
  arma::mat::fixed<13, 13> P_RR = arma::mat::fixed<13, 13>(arma::fill::zeros);
  bool has_P_RR = false;
};

class CameraPoseHistory
{
public:
  explicit CameraPoseHistory(CameraPoseHistoryConfig cfg = {});

  const CameraPoseHistoryConfig & config() const { return cfg_; }

  void clear();

  // Insert or replace by acquisition_stamp. Evicts oldest when over capacity /
  // age. Returns false on invalid input.
  bool insert(const CameraPoseRecord & record);

  std::optional<CameraPoseRecord> find(Timestamp stamp) const;
  std::optional<CameraPoseRecord> find_sequence(std::uint64_t sequence) const;

  std::size_t size() const { return records_.size(); }
  bool empty() const { return records_.empty(); }

  // Drop records older than (newest_stamp - max_age) and capacity overflow.
  void prune(Timestamp newest_stamp);

  void invalidate_calibration(std::uint64_t surviving_generation);

private:
  CameraPoseHistoryConfig cfg_;
  std::deque<CameraPoseRecord> records_;
};

}  // namespace nam

#endif  // NAM_CAMERA_POSE_HISTORY_HPP
