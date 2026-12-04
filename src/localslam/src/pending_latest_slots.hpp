#pragma once
// Latest-value pending measurements: one occupied sample per modality.
// Callbacks replace the slot under the ingress mutex; the worker copies a
// sample out and then runs EKF/visual work without holding that mutex.
// A newer valid stamp overwrites an older pending sample (computational
// overwrite). Attitude may be skipped at admit when its acquisition interval
// is below Attitude_meas_min_interval_ms.

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>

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
  };

  struct PopResult
  {
    bool available{false};
    DATA dat{};
  };

  void clear();
  void reset_selection_state();

  AdmitResult admit(const DATA & dat, const MeasurementSelectionConfig & cfg);
  PopResult select_and_take_oldest(
    RangeFrameAssociationState & assoc,
    const MeasurementSelectionConfig & cfg);
  /** Oldest pending among modalities not already corrected this cycle. */
  PopResult take_oldest_excluding_modalities(
    const std::unordered_set<std::string> & excluded,
    RangeFrameAssociationState & assoc,
    const MeasurementSelectionConfig & cfg,
    int64_t max_acq_ns = INT64_MAX);
  PopResult take_earliest_attitude();

  size_t pending_count() const;
  size_t occupied_slots() const;
  /** Earliest acquisition ns among occupied slots, or -1 if empty. */
  int64_t min_occupied_acquisition_ns() const;

  int64_t last_selected_attitude_ns() const { return last_selected_att_ns_; }

private:
  struct Slot
  {
    bool occupied{false};
    DATA dat{};
    int64_t sort_ns{0};
  };

  static int64_t acquisition_ns(const DATA & dat);
  Slot * slot_for_type(const std::string & type);
  const Slot * slot_for_type(const std::string & type) const;

  std::unordered_map<std::string, Slot> slots_;
  int64_t last_selected_att_ns_{-1};
};

}  // namespace localslam