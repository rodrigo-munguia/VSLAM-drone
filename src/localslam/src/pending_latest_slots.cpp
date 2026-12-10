#include "pending_latest_slots.hpp"

#include "time_diag.hpp"
#include "timestamp.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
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

bool dat_less_chrono(const DATA & a, const DATA & b)
{
  const int64_t na = data_acquisition_time(a).valid ? data_acquisition_time(a).ns : -1;
  const int64_t nb = data_acquisition_time(b).valid ? data_acquisition_time(b).ns : -1;
  if (na != nb) {
    return na < nb;
  }
  return measurement_tie_rank(a.data_type) < measurement_tie_rank(b.data_type);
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
  if (data_type == "pos_xy") {
    return 9;
  }
  return 10;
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

size_t measurement_retention_capacity(const std::string & data_type)
{
  if (data_type == "attitude") {
    return 8u;
  }
  if (data_type == "frame") {
    return 4u;
  }
  if (data_type == "range") {
    return 4u;
  }
  if (data_type == "alt") {
    return 4u;
  }
  if (data_type == "pos_xy") {
    return 4u;
  }
  return 1u;
}

int64_t PendingLatestSlots::acquisition_ns(const DATA & dat)
{
  const TimestampNs t = data_acquisition_time(dat);
  return t.valid ? t.ns : static_cast<int64_t>(-1);
}

PendingLatestSlots::ModalityQueue & PendingLatestSlots::queue_for(
  const std::string & type)
{
  return queues_[type];
}

const PendingLatestSlots::ModalityQueue & PendingLatestSlots::queue_for(
  const std::string & type) const
{
  static const ModalityQueue kEmpty{};
  const auto it = queues_.find(type);
  if (it == queues_.end()) {
    return kEmpty;
  }
  return it->second;
}

int64_t PendingLatestSlots::newest_acquisition_ns(const ModalityQueue & q) const
{
  if (q.samples.empty()) {
    return -1;
  }
  return acquisition_ns(q.samples.back());
}

void PendingLatestSlots::set_committed_state_boundary_ns(int64_t state_ns)
{
  committed_state_ns_.store(state_ns, std::memory_order_release);
}

void PendingLatestSlots::purge_obsolete_before_admit()
{
  const int64_t cutoff = committed_state_ns_.load(std::memory_order_acquire);
  if (cutoff < 0) {
    return;
  }
  purge_samples_before(cutoff);
}

void PendingLatestSlots::purge_samples_before(int64_t cutoff_ns)
{
  for (auto & kv : queues_) {
    auto & samples = kv.second.samples;
    while (!samples.empty() &&
           acquisition_ns(samples.front()) < cutoff_ns)
    {
      if (time_diag::enabled()) {
        time_diag::record_meas_b3_drop_unselected_eligible(kv.first.c_str());
      }
      samples.pop_front();
    }
  }
}

void PendingLatestSlots::clear()
{
  queues_.clear();
  reset_selection_state();
  committed_state_ns_.store(-1, std::memory_order_release);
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
  for (const auto & kv : queues_) {
    n += kv.second.samples.size();
  }
  return n;
}

size_t PendingLatestSlots::pending_count_for_type(
  const std::string & type) const
{
  return queue_for(type).samples.size();
}

int64_t PendingLatestSlots::min_occupied_acquisition_ns() const
{
  int64_t min_ns = -1;
  for (const auto & kv : queues_) {
    for (const DATA & dat : kv.second.samples) {
      const int64_t ns = acquisition_ns(dat);
      if (ns < 0) {
        continue;
      }
      if (min_ns < 0 || ns < min_ns) {
        min_ns = ns;
      }
    }
  }
  return min_ns;
}

void PendingLatestSlots::sort_execution_order(std::vector<DATA> & items)
{
  std::sort(items.begin(), items.end(), dat_less_chrono);
}

PendingLatestSlots::AdmitResult PendingLatestSlots::admit(
  const DATA & dat,
  const MeasurementSelectionConfig & cfg)
{
  AdmitResult out;
  if (dat.data_type.empty() || dat.data_type == "null") {
    return out;
  }

  purge_obsolete_before_admit();

  const int64_t ns = acquisition_ns(dat);
  if (ns < 0) {
    out.invalid_timestamp = true;
    if (time_diag::enabled()) {
      time_diag::record_meas_b3_invalid_timestamp(dat.data_type.c_str());
    }
    return out;
  }

  ModalityQueue & q = queue_for(dat.data_type);
  const int64_t newest = newest_acquisition_ns(q);
  if (newest >= 0 && ns < newest) {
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

  const size_t cap = measurement_retention_capacity(dat.data_type);

  for (auto it = q.samples.begin(); it != q.samples.end(); ++it) {
    if (acquisition_ns(*it) == ns) {
      out.equal_timestamp_replace = true;
      *it = dat;
      if (time_diag::enabled()) {
        time_diag::record_meas_b3d_computational_overwrite(dat.data_type.c_str());
      }
      if (dat.data_type == "attitude") {
        last_selected_att_ns_ = ns;
      }
      if (time_diag::enabled()) {
        time_diag::record_meas_b3_admitted(dat.data_type.c_str());
        time_diag::record_modality_buffer_depth(
          dat.data_type.c_str(), static_cast<int>(q.samples.size()));
        time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
      }
      return out;
    }
  }

  if (cap <= 1) {
    if (!q.samples.empty()) {
      out.computational_overwrite = true;
      if (time_diag::enabled()) {
        time_diag::record_meas_b3d_computational_overwrite(dat.data_type.c_str());
        time_diag::record_measurement_buffered(
          dat.data_type.c_str(), data_acquisition_time(dat).to_ms(), true);
      }
    } else if (time_diag::enabled()) {
      time_diag::record_measurement_buffered(
        dat.data_type.c_str(), data_acquisition_time(dat).to_ms(), false);
    }
    q.samples.clear();
    q.samples.push_back(dat);
  } else {
    std::vector<DATA> combined;
    combined.reserve(q.samples.size() + 1);
    combined.insert(combined.end(), q.samples.begin(), q.samples.end());
    combined.push_back(dat);
    std::sort(combined.begin(), combined.end(), dat_less_chrono);

    while (combined.size() > cap) {
      const DATA dropped = combined.back();
      combined.pop_back();
      const bool incoming_dropped =
        acquisition_ns(dropped) == ns && dropped.data_type == dat.data_type;
      if (incoming_dropped) {
        out.overflow_drop_incoming = true;
        out.logically_selected = false;
        if (time_diag::enabled()) {
          time_diag::record_meas_b3_overflow_drop_future(dat.data_type.c_str());
        }
        return out;
      }
      out.overflow_evict_future = true;
      if (time_diag::enabled()) {
        time_diag::record_meas_b3_overflow_drop_future(dropped.data_type.c_str());
      }
    }

    if (time_diag::enabled()) {
      const bool overwritten = !q.samples.empty();
      time_diag::record_measurement_buffered(
        dat.data_type.c_str(), data_acquisition_time(dat).to_ms(), overwritten);
    }
    q.samples.assign(combined.begin(), combined.end());
  }

  if (dat.data_type == "attitude") {
    last_selected_att_ns_ = ns;
  }

  if (time_diag::enabled()) {
    time_diag::record_meas_b3_admitted(dat.data_type.c_str());
    time_diag::record_modality_buffer_depth(
      dat.data_type.c_str(), static_cast<int>(q.samples.size()));
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }
  return out;
}

PendingLatestSlots::CycleSelection PendingLatestSlots::select_for_regular_cycle(
  int64_t t_cycle_start_ns, int64_t t_cycle_end_ns)
{
  CycleSelection out;
  std::unordered_map<std::string, size_t> selected_idx;

  for (auto & kv : queues_) {
    const std::string & type = kv.first;
    auto & samples = kv.second.samples;
    if (samples.empty()) {
      continue;
    }

    ssize_t best = -1;
    int64_t best_ns = -1;
    int best_rank = std::numeric_limits<int>::max();

    for (size_t i = 0; i < samples.size(); ++i) {
      const int64_t acq = acquisition_ns(samples[i]);
      if (acq < t_cycle_start_ns || acq > t_cycle_end_ns) {
        continue;
      }
      const int rank = measurement_tie_rank(type);
      if (best < 0 || acq > best_ns ||
          (acq == best_ns && rank < best_rank))
      {
        best = static_cast<ssize_t>(i);
        best_ns = acq;
        best_rank = rank;
      }
    }

    if (best < 0) {
      continue;
    }

    for (size_t i = 0; i < samples.size(); ++i) {
      if (static_cast<ssize_t>(i) == best) {
        continue;
      }
      const int64_t acq = acquisition_ns(samples[i]);
      if (acq >= t_cycle_start_ns && acq <= t_cycle_end_ns) {
        if (time_diag::enabled()) {
          time_diag::record_meas_b3_drop_unselected_eligible(type.c_str());
        }
      }
    }

    out.execution_order.push_back(samples[static_cast<size_t>(best)]);
    selected_idx[type] = static_cast<size_t>(best);

    if (time_diag::enabled()) {
      time_diag::record_meas_b3_cycle_selected(type.c_str(), best_ns);
    }
  }

  for (auto & kv : queues_) {
    const std::string & type = kv.first;
    auto & samples = kv.second.samples;
    const auto sel_it = selected_idx.find(type);
    const bool had_sel = sel_it != selected_idx.end();
    const size_t sel_i = had_sel ? sel_it->second : samples.size();

    std::deque<DATA> kept;
    for (size_t i = 0; i < samples.size(); ++i) {
      if (had_sel && i == sel_i) {
        continue;
      }
      const int64_t acq = acquisition_ns(samples[i]);
      if (acq < t_cycle_start_ns) {
        if (time_diag::enabled()) {
          time_diag::record_meas_b3_drop_unselected_eligible(type.c_str());
        }
        continue;
      }
      if (acq <= t_cycle_end_ns) {
        if (time_diag::enabled()) {
          time_diag::record_meas_b3_drop_unselected_eligible(type.c_str());
        }
        continue;
      }
      kept.push_back(samples[i]);
    }
    samples.swap(kept);
  }

  sort_execution_order(out.execution_order);
  return out;
}

PendingLatestSlots::PopResult PendingLatestSlots::take_global_oldest(
  const std::unordered_set<std::string> * excluded,
  int64_t max_acq_ns)
{
  PopResult out;
  const DATA * best = nullptr;
  int best_rank = std::numeric_limits<int>::max();

  for (const auto & kv : queues_) {
    if (excluded && excluded->count(kv.first) > 0) {
      continue;
    }
    for (const DATA & dat : kv.second.samples) {
      const int64_t ns = acquisition_ns(dat);
      if (ns > max_acq_ns) {
        continue;
      }
      const int rank = measurement_tie_rank(kv.first);
      if (best == nullptr || ns < acquisition_ns(*best) ||
          (ns == acquisition_ns(*best) && rank < best_rank))
      {
        best = &dat;
        best_rank = rank;
      }
    }
  }

  if (best == nullptr) {
    return out;
  }

  ModalityQueue & q = queue_for(best->data_type);
  for (auto it = q.samples.begin(); it != q.samples.end(); ++it) {
    if (acquisition_ns(*it) == acquisition_ns(*best) &&
        it->data_type == best->data_type)
    {
      out.dat = *it;
      out.available = true;
      q.samples.erase(it);
      break;
    }
  }

  if (time_diag::enabled()) {
    time_diag::record_meas_b3_consumed(out.dat.data_type.c_str());
    time_diag::record_buffer_depth(static_cast<int>(occupied_slots()));
  }
  return out;
}

PendingLatestSlots::PopResult PendingLatestSlots::take_oldest_excluding_modalities(
  const std::unordered_set<std::string> & excluded,
  RangeFrameAssociationState & /*assoc*/,
  const MeasurementSelectionConfig & /*cfg*/,
  const int64_t max_acq_ns)
{
  return take_global_oldest(&excluded, max_acq_ns);
}

PendingLatestSlots::PopResult PendingLatestSlots::select_and_take_oldest(
  RangeFrameAssociationState & assoc,
  const MeasurementSelectionConfig & cfg)
{
  (void)assoc;
  (void)cfg;
  return take_global_oldest(nullptr, INT64_MAX);
}

PendingLatestSlots::PopResult PendingLatestSlots::take_earliest_attitude()
{
  return take_earliest_attitude_not_after(INT64_MAX);
}

PendingLatestSlots::PopResult PendingLatestSlots::take_earliest_attitude_not_after(
  int64_t max_acq_ns)
{
  PopResult out;
  ModalityQueue & q = queue_for("attitude");
  ssize_t best = -1;
  int64_t best_ns = INT64_MAX;
  for (size_t i = 0; i < q.samples.size(); ++i) {
    const int64_t ns = acquisition_ns(q.samples[i]);
    if (ns > max_acq_ns) {
      continue;
    }
    if (best < 0 || ns < best_ns) {
      best = static_cast<ssize_t>(i);
      best_ns = ns;
    }
  }
  if (best < 0) {
    return out;
  }
  out.dat = q.samples[static_cast<size_t>(best)];
  out.available = true;
  q.samples.erase(q.samples.begin() + static_cast<ssize_t>(best));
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