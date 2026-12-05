#pragma once
// Bounded measurement retention for timestamp-driven UAV ingress (TIME-E2+).
//
// Invariants (see docs/localslam_timing.md):
// - Callbacks admit under mutex_dat using physical acquisition time (t_acq).
// - The EKF worker never holds mutex_dat during prediction, visual work, or publish.
// - Each regular cycle takes a fixed snapshot: latest eligible t_acq per modality in
//   [t_state, t_horizon], executes corrections in chronological order, then predicts to t_horizon.
// - Samples with t_acq < committed t_state are obsolete; future samples (t_acq > t_horizon) stay retained.
// - Multi-sample modalities drop the furthest-future sample on overflow (not the oldest).
// - Unselected eligible samples in the window are discarded at selection time.
//
// The class name PendingLatestSlots is historical; behavior is bounded deques per modality.

#include <atomic>
#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "localslam_types.hpp"
#include "range_frame_association.hpp"

namespace localslam
{

struct MeasurementSelectionConfig
{
  double attitude_min_interval_ms{20.0};
  double range_assoc_min_m{0.4};
  double range_assoc_max_m{6.0};
  bool range_allow_altitude_fallback{true};
};

/** Deterministic tie-break at equal acquisition ns (lower rank = earlier). */
int measurement_tie_rank(const std::string & data_type);

/** Intentional attitude min-interval using acquisition time, not wall time. */
bool measurement_passes_freq_selection(
  const DATA & dat,
  const MeasurementSelectionConfig & cfg,
  int64_t last_selected_att_ns);

/** Per-modality retention capacity (UAV production: 8 / 4 / 4 / 4 att/frame/range/alt). */
size_t measurement_retention_capacity(const std::string & data_type);

class PendingLatestSlots
{
public:
  struct AdmitResult
  {
    bool logically_selected{false};
    bool freq_selection_skip{false};
    bool stale_arrival{false};
    bool computational_overwrite{false};
    bool invalid_timestamp{false};
    bool equal_timestamp_replace{false};
    bool overflow_drop_incoming{false};
    bool overflow_evict_future{false};
  };

  struct PopResult
  {
    bool available{false};
    DATA dat{};
  };

  struct CycleSelection
  {
    std::vector<DATA> execution_order;
  };

  void clear();
  void reset_selection_state();

  void set_committed_state_boundary_ns(int64_t state_ns);

  AdmitResult admit(const DATA & dat, const MeasurementSelectionConfig & cfg);

  /**
   * Fixed cycle boundary: latest eligible per modality in
   * [t_cycle_start, t_cycle_end], purge below t_cycle_start, retain future.
   */
  CycleSelection select_for_regular_cycle(
    int64_t t_cycle_start_ns, int64_t t_cycle_end_ns);

  /** Legacy odometry / diagnostic: globally oldest pending sample. */
  PopResult select_and_take_oldest(
    RangeFrameAssociationState & assoc,
    const MeasurementSelectionConfig & cfg);

  PopResult take_oldest_excluding_modalities(
    const std::unordered_set<std::string> & excluded,
    RangeFrameAssociationState & assoc,
    const MeasurementSelectionConfig & cfg,
    int64_t max_acq_ns = INT64_MAX);

  PopResult take_earliest_attitude();
  PopResult take_earliest_attitude_not_after(int64_t max_acq_ns);

  size_t pending_count() const;
  size_t occupied_slots() const;
  size_t pending_count_for_type(const std::string & type) const;
  int64_t min_occupied_acquisition_ns() const;

  int64_t last_selected_attitude_ns() const { return last_selected_att_ns_; }

private:
  struct ModalityQueue
  {
    std::deque<DATA> samples;
  };

  static int64_t acquisition_ns(const DATA & dat);
  PopResult take_global_oldest(
    const std::unordered_set<std::string> * excluded,
    int64_t max_acq_ns);
  ModalityQueue & queue_for(const std::string & type);
  const ModalityQueue & queue_for(const std::string & type) const;
  int64_t newest_acquisition_ns(const ModalityQueue & q) const;

  void purge_obsolete_before_admit();
  void purge_samples_before(int64_t cutoff_ns);
  static void sort_execution_order(std::vector<DATA> & items);

  std::unordered_map<std::string, ModalityQueue> queues_;
  int64_t last_selected_att_ns_{-1};
  std::atomic<int64_t> committed_state_ns_{-1};
};

}  // namespace localslam