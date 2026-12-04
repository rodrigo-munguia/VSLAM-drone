#include "pending_latest_slots.hpp"

#include "range_frame_association.hpp"
#include "time_diag.hpp"
#include "timestamp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace localslam
{

namespace
{

int64_t min_interval_ns(double ms)
{
  if (!std::isfinite(ms) || ms <= 0.0) {
    return 0;
  }
  return static_cast<int64_t>(std::llround(ms * 1e6));
}

}  // namespace

int measurement_tie_rank(const std::string & data_type)
{
  if (data_type == "attitude") {
    return 0;
  }
  if (data_type == "alt") {
    return 1;
  }
  if (data_type == "range") {
    return 2;
  }
  if (data_type == "rangetobase") {
    return 3;
  }
  if (data_type == "speed") {
    return 4;
  }
  if (data_type == "odometry_diff") {
    return 5;
  }
  if (data_type == "odometry_vw") {
    return 6;
  }
  if (data_type == "frame") {
    return 7;
  }
  if (data_type == "gps") {
    return 8;
  }
  return 9;
}

bool measurement_passes_freq_selection(
  const DATA & dat,
  const MeasurementSelectionConfig & cfg,
  int64_t last_selected_att_ns)
{
  if (dat.data_type != "attitude") {
    return true;
  }
  const TimestampNs t = data_acquisition_time(dat);
  if (!t.valid) {
    return false;
  }
  const int64_t min_ns = min_interval_ns(cfg.attitude_min_interval_ms);
  if (min_ns <= 0) {
    return true;
  }
  if (last_selected_att_ns < 0) {
    return true;
  }
  return (t.ns - last_selected_att_ns) >= min_ns;
}

int64_t PendingLatestSlots::acquisition_ns(const DATA & dat)
{
  const TimestampNs t = data_acquisition_time(dat);
  return t.valid ? t.ns : static_cast<int64_t>(-1);
}

PendingLatestSlots::Slot * PendingLatestSlots::slot_for_type(const std::string & type)
{
  return &slots_[type];
}

const PendingLatestSlots::Slot * PendingLatestSlots::slot_for_type(
  const std::string & type) const
{
  const auto it = slots_.find(type);
  if (it == slots_.end()) {
    return nullptr;
  }
  return &it->second;
}

void PendingLatestSlots::clear()
{
  slots_.clear();
  reset_selection_state();
}

void PendingLatestSlots::reset_selection_state()
{
  last_selected_att_ns_ = -1;
}

size_t PendingLatestSlots::pending_count() const
{
  return occupied_slots();
}

size_t PendingLatestSlots::occupied_slots() const
{
  size_t n = 0;
  for (const auto & kv : slots_) {
    if (kv.second.occupied) {
      ++n;
    }
  }
  return n;
}

int64_t PendingLatestSlots::min_occupied_acquisition_ns() const
{
  int64_t min_ns = -1;
  for (const auto & kv : slots_) {
    if (!kv.second.occupied) {
      continue;
    }
    if (min_ns < 0 || kv.second.sort_ns < min_ns) {
      min_ns = kv.second.sort_ns;
    }
  }
  return min_ns;
}

PendingLatestSlots::AdmitResult PendingLatestSlots::admit(
  const DATA & dat,
  const MeasurementSelectionConfig & cfg)
{
  AdmitResult out;
  if (dat.data_type.empty() || dat.data_type == "null") {
    return out;
  }

  const int64_t ns = acquisition_ns(dat);
  if (ns < 0) {
    out.invalid_timestamp = true;
    if (time_diag::enabled()) {
      time_diag::record_meas_b3_invalid_timestamp(dat.data_type.c_str());
    }
    return out;
  }

  Slot & slot = *slot_for_type(dat.data_type);
  if (slot.occupied && ns < slot.sort_ns) {
    out.stale_arrival = true;
    if (time_diag::enabled()) {
      time_diag::record_meas_b3d_stale_arrival(dat.data_type.c_str());
    }
    return out;
  }

  if (!measurement_passes_freq_selection(dat, cfg, last_selected_att_ns_)) {
    out.freq_selection_skip = true;
    if (time_diag::enabled()) {
      time_diag::record_meas_b3d_freq_selection_skip(dat.data_type.c_str());
    }
    return out;
  }

  out.logically_selected = true;
  if (time_diag::enabled()) {
    time_diag::record_meas_b3d_logical_select(dat.data_type.c_str());
  }

  if (dat.data_type == "attitude") {
    last_selected_att_ns_ = ns;
  }

  if (slot.occupied) {
    if (ns == slot.sort_ns) {
      out.equal_timestamp_replace = true;
    } else {
      out.computational_overwrite = true;
    }
    if (time_diag::enabled()) {
      time_diag::record_meas_b3d_computational_overwrite(dat.data_type.c_str());
      time_diag::record_measurement_buffered(
        dat.data_type.c_str(), data_acquisition_time(dat).to_ms(), true);
    }
  } else if (time_diag::enabled()) {
    time_diag::record_measurement_buffered(
      dat.data_type.c_str(), data_acquisition_time(dat).to_ms(), false);
  }

  slot.occupied = true;
  slot.dat = dat;
  slot.sort_ns = ns;

  if (time_diag::enabled()) {
    time_diag::record_meas_b3_admitted(dat.data_type.c_str());
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }
  return out;
}

PendingLatestSlots::PopResult PendingLatestSlots::take_oldest_excluding_modalities(
  const std::unordered_set<std::string> & excluded,
  RangeFrameAssociationState & assoc,
  const MeasurementSelectionConfig & cfg,
  const int64_t max_acq_ns)
{
  PopResult out;
  const Slot * best = nullptr;
  int best_rank = std::numeric_limits<int>::max();

  for (const auto & kv : slots_) {
    const Slot & s = kv.second;
    if (!s.occupied || excluded.count(kv.first) > 0 || s.sort_ns > max_acq_ns) {
      continue;
    }
    const int rank = measurement_tie_rank(kv.first);
    if (best == nullptr || s.sort_ns < best->sort_ns ||
        (s.sort_ns == best->sort_ns && rank < best_rank))
    {
      best = &s;
      best_rank = rank;
    }
  }

  if (best == nullptr) {
    return out;
  }

  out.dat = best->dat;
  out.available = true;
  slots_[best->dat.data_type].occupied = false;

  if (time_diag::enabled()) {
    time_diag::record_meas_b3_consumed(best->dat.data_type.c_str());
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }

  if (out.dat.data_type == "alt") {
    note_altitude_for_fallback(assoc, out.dat.alt.altitude);
  }

  if (out.dat.data_type == "range") {
    const long int time_ms =
      out.dat.range.time != 0 ? out.dat.range.time : out.dat.time;
    if (!note_downward_range(
          assoc, out.dat.range.range, time_ms,
          cfg.range_assoc_min_m, cfg.range_assoc_max_m))
    {
      out.dat.data_type = "null";
      if (time_diag::enabled()) {
        time_diag::record_measurement_rejected("range", "assoc_gate");
      }
    }
  }

  if (out.dat.data_type == "frame") {
    const long int frame_ms =
      out.dat.frame.time != 0 ? out.dat.frame.time : out.dat.time;
    out.dat.frame.range_type = associate_depth_to_frame(
      assoc, out.dat.frame.range, frame_ms, cfg.range_allow_altitude_fallback);
    if (time_diag::enabled()) {
      time_diag::record_meas_b3_frame_consumed();
    }
  }

  if (time_diag::enabled() && !out.dat.data_type.empty() &&
      out.dat.data_type != "null")
  {
    const TimestampNs acqu = data_acquisition_time(out.dat);
    time_diag::record_measurement_consumed(
      out.dat.data_type.c_str(), acqu.to_ms(), 0, 0, false, 0);
  }

  return out;
}

PendingLatestSlots::PopResult PendingLatestSlots::select_and_take_oldest(
  RangeFrameAssociationState & assoc,
  const MeasurementSelectionConfig & cfg)
{
  PopResult out;
  const Slot * best = nullptr;
  int best_rank = std::numeric_limits<int>::max();

  for (const auto & kv : slots_) {
    const Slot & s = kv.second;
    if (!s.occupied) {
      continue;
    }
    int rank = measurement_tie_rank(kv.first);
    if (best == nullptr || s.sort_ns < best->sort_ns ||
        (s.sort_ns == best->sort_ns && rank < best_rank))
    {
      best = &s;
      best_rank = rank;
    }
  }

  if (best == nullptr) {
    return out;
  }

  out.dat = best->dat;
  out.available = true;
  slots_[best->dat.data_type].occupied = false;

  if (time_diag::enabled()) {
    time_diag::record_meas_b3_consumed(best->dat.data_type.c_str());
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }

  if (out.dat.data_type == "alt") {
    note_altitude_for_fallback(assoc, out.dat.alt.altitude);
  }

  if (out.dat.data_type == "range") {
    const long int time_ms =
      out.dat.range.time != 0 ? out.dat.range.time : out.dat.time;
    if (!note_downward_range(
          assoc, out.dat.range.range, time_ms,
          cfg.range_assoc_min_m, cfg.range_assoc_max_m))
    {
      out.dat.data_type = "null";
      if (time_diag::enabled()) {
        time_diag::record_measurement_rejected("range", "assoc_gate");
      }
    }
  }

  if (out.dat.data_type == "frame") {
    const long int frame_ms =
      out.dat.frame.time != 0 ? out.dat.frame.time : out.dat.time;
    out.dat.frame.range_type = associate_depth_to_frame(
      assoc, out.dat.frame.range, frame_ms, cfg.range_allow_altitude_fallback);
    if (time_diag::enabled()) {
      time_diag::record_meas_b3_frame_consumed();
    }
  }

  if (time_diag::enabled() && !out.dat.data_type.empty() &&
      out.dat.data_type != "null")
  {
    const TimestampNs acqu = data_acquisition_time(out.dat);
    time_diag::record_measurement_consumed(
      out.dat.data_type.c_str(), acqu.to_ms(), 0, 0, false, 0);
  }

  return out;
}

PendingLatestSlots::PopResult PendingLatestSlots::take_earliest_attitude()
{
  PopResult out;
  const Slot * best = nullptr;
  for (const auto & kv : slots_) {
    if (kv.first != "attitude" || !kv.second.occupied) {
      continue;
    }
    if (best == nullptr || kv.second.sort_ns < best->sort_ns) {
      best = &kv.second;
    }
  }
  if (best == nullptr) {
    return out;
  }
  out.dat = best->dat;
  out.available = true;
  slots_["attitude"].occupied = false;
  if (time_diag::enabled()) {
    const TimestampNs acqu = data_acquisition_time(out.dat);
    time_diag::record_measurement_consumed(
      out.dat.data_type.c_str(), acqu.to_ms(), 0, 0, false, 0);
    time_diag::record_meas_b3_consumed("attitude");
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }
  return out;
}

}  // namespace localslam