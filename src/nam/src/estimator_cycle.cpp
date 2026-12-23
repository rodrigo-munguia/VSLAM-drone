#include "estimator_cycle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace nam
{

EstimatorModality modality_from_measurement_type(NavigationMeasurementType t)
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      return EstimatorModality::Attitude;
    case NavigationMeasurementType::PositionXy:
      return EstimatorModality::HorizontalPosition;
    case NavigationMeasurementType::Altitude:
      return EstimatorModality::Altitude;
    case NavigationMeasurementType::PositionXyz:
      return EstimatorModality::PositionXYZ;
    case NavigationMeasurementType::VelocityWorld:
      return EstimatorModality::Velocity;
  }
  return EstimatorModality::Attitude;
}

NavigationMeasurementType measurement_type_from_modality(EstimatorModality m)
{
  switch (m) {
    case EstimatorModality::Attitude:
      return NavigationMeasurementType::Attitude;
    case EstimatorModality::HorizontalPosition:
      return NavigationMeasurementType::PositionXy;
    case EstimatorModality::Altitude:
      return NavigationMeasurementType::Altitude;
    case EstimatorModality::PositionXYZ:
      return NavigationMeasurementType::PositionXyz;
    case EstimatorModality::Velocity:
      return NavigationMeasurementType::VelocityWorld;
    case EstimatorModality::VisualFrame:
    case EstimatorModality::Count:
      break;
  }
  return NavigationMeasurementType::Attitude;
}

Timestamp estimator_cycle_period_ns(double frequency_hz)
{
  if (!std::isfinite(frequency_hz) || !(frequency_hz > 0.0)) {
    return 0;
  }
  const double period_ns_d = (1.0 / frequency_hz) * 1.0e9;
  if (!(period_ns_d >= 1.0) ||
      period_ns_d >
        static_cast<double>(std::numeric_limits<Timestamp>::max() / 4))
  {
    return 0;
  }
  const Timestamp period = static_cast<Timestamp>(std::llround(period_ns_d));
  return period > 0 ? period : 0;
}

bool EstimatorCycleOrchestrator::configure(
  double cycle_frequency_hz, int max_catch_up)
{
  const Timestamp period = estimator_cycle_period_ns(cycle_frequency_hz);
  if (period <= 0 || max_catch_up <= 0) {
    configured_ = false;
    return false;
  }
  cycle_frequency_hz_ = cycle_frequency_hz;
  period_ns_ = period;
  max_catch_up_ = max_catch_up;
  configured_ = true;
  diag_.cycle_frequency_hz = cycle_frequency_hz_;
  diag_.period_ns = period_ns_;
  return true;
}

void EstimatorCycleOrchestrator::arm(Timestamp init_epoch)
{
  previous_cycle_end_ = init_epoch;
  current_cycle_end_ = init_epoch + period_ns_;
  cycles_completed_ = 0;
  armed_ = configured_;
  clear_pending();
  diag_.armed = armed_;
  diag_.previous_cycle_end = previous_cycle_end_;
  diag_.current_cycle_end = current_cycle_end_;
}

void EstimatorCycleOrchestrator::clear_pending()
{
  for (auto & q : queues_) {
    q.clear();
  }
  camera_pending_.clear();
  visual_frame_pending_.clear();
}

void EstimatorCycleOrchestrator::update_pending_peaks()
{
  std::size_t nav = 0;
  for (const auto & q : queues_) {
    nav += q.size();
  }
  diag_.max_pending_nav = std::max(diag_.max_pending_nav, nav);
  diag_.max_pending_camera =
    std::max(diag_.max_pending_camera, camera_pending_.size());
}

void EstimatorCycleOrchestrator::admit_navigation(
  const TimestampedNavigationMeasurement & m)
{
  if (!armed_) {
    return;
  }
  const EstimatorModality mod =
    modality_from_measurement_type(measurement_type(m));
  const std::size_t idx = static_cast<std::size_t>(mod);
  if (idx >= kEstimatorModalityCount || mod == EstimatorModality::VisualFrame) {
    return;
  }
  queues_[idx].push_back(PendingNav{m});
  update_pending_peaks();
}

void EstimatorCycleOrchestrator::admit_camera(const CameraEvent & event)
{
  if (!armed_) {
    return;
  }
  camera_pending_.push_back(event);
  update_pending_peaks();
}

void EstimatorCycleOrchestrator::admit_visual_frame(
  Timestamp acquisition_stamp,
  std::uint64_t frame_sequence,
  std::uint32_t landmark_subcorrections)
{
  if (!armed_) {
    return;
  }
  CycleEvent ev;
  ev.kind = CycleEventKind::VisualFrame;
  ev.stamp = acquisition_stamp;
  ev.modality = EstimatorModality::VisualFrame;
  ev.visual_sequence = frame_sequence;
  ev.visual_landmark_subcorrections = landmark_subcorrections;
  visual_frame_pending_.push_back(ev);
}

void EstimatorCycleOrchestrator::admit_visual_frame_mock(
  Timestamp acquisition_stamp, std::uint32_t landmark_subcorrections)
{
  admit_visual_frame(acquisition_stamp, /*frame_sequence=*/0, landmark_subcorrections);
}

bool EstimatorCycleOrchestrator::is_due(Timestamp finalized_frontier) const
{
  return armed_ && configured_ && timestamp_in_domain(finalized_frontier) &&
         finalized_frontier >= current_cycle_end_;
}

bool EstimatorCycleOrchestrator::event_order_less(
  const CycleEvent & a, const CycleEvent & b)
{
  if (a.stamp != b.stamp) {
    return a.stamp < b.stamp;
  }
  // Equal stamp: navigation before camera before VisualFrame.
  const auto rank = [](CycleEventKind k) -> int {
    switch (k) {
      case CycleEventKind::NavigationCorrection:
        return 0;
      case CycleEventKind::CameraPrior:
        return 1;
      case CycleEventKind::VisualFrame:
        return 2;
    }
    return 3;
  };
  return rank(a.kind) < rank(b.kind);
}

std::optional<EstimatorCyclePlan> EstimatorCycleOrchestrator::finalize_select(
  Timestamp finalized_frontier,
  CycleFrequencyEligibleFn freq_eligible,
  const void * freq_ctx,
  bool (*active_path)(const void * ctx, NavigationMeasurementType t),
  const void * active_ctx,
  bool (*payload_valid)(const void * ctx,
    const TimestampedNavigationMeasurement & m),
  const void * payload_ctx)
{
  if (!is_due(finalized_frontier)) {
    return std::nullopt;
  }

  EstimatorCyclePlan plan;
  plan.previous_cycle_end = previous_cycle_end_;
  plan.current_cycle_end = current_cycle_end_;
  plan.cycle_index = cycles_completed_;

  const Timestamp win_lo = previous_cycle_end_;  // exclusive
  const Timestamp win_hi = current_cycle_end_;   // inclusive

  // --- Navigation modalities ---
  for (std::size_t mi = 0; mi < kEstimatorModalityCount; ++mi) {
    const auto modality = static_cast<EstimatorModality>(mi);
    if (modality == EstimatorModality::VisualFrame) {
      continue;
    }
    auto & q = queues_[mi];
    if (q.empty()) {
      continue;
    }

    std::optional<std::size_t> best_i;
    Timestamp best_stamp = 0;
    MeasurementIdentity best_id{};

    for (std::size_t i = 0; i < q.size(); ++i) {
      const auto & m = q[i].measurement;
      const Timestamp stamp = measurement_stamp(m);
      if (!(stamp > win_lo && stamp <= win_hi)) {
        continue;
      }
      const auto mtype = measurement_type(m);
      if (active_path != nullptr && !active_path(active_ctx, mtype)) {
        continue;
      }
      if (payload_valid != nullptr && !payload_valid(payload_ctx, m)) {
        continue;
      }
      if (freq_eligible != nullptr &&
          !freq_eligible(freq_ctx, modality, stamp))
      {
        continue;
      }
      const auto id = measurement_identity(m);
      if (!best_i.has_value() || stamp > best_stamp ||
          (stamp == best_stamp && id.observation_id > best_id.observation_id))
      {
        best_i = i;
        best_stamp = stamp;
        best_id = id;
      }
    }

    std::deque<PendingNav> kept;
    for (std::size_t i = 0; i < q.size(); ++i) {
      const auto & m = q[i].measurement;
      const Timestamp stamp = measurement_stamp(m);
      if (stamp <= win_lo) {
        ++plan.late_discarded;
        ++diag_.late_discarded;
        continue;
      }
      if (stamp > win_hi) {
        kept.push_back(q[i]);
        continue;
      }
      // In window.
      if (best_i.has_value() && i == *best_i) {
        CycleEvent ev;
        ev.kind = CycleEventKind::NavigationCorrection;
        ev.stamp = stamp;
        ev.modality = modality;
        ev.navigation = m;
        plan.events.push_back(std::move(ev));
        plan.empty_corrections = false;
        switch (modality) {
          case EstimatorModality::Attitude:
            ++diag_.selected_attitude;
            break;
          case EstimatorModality::HorizontalPosition:
            ++diag_.selected_horizontal_position;
            break;
          case EstimatorModality::Altitude:
            ++diag_.selected_altitude;
            break;
          case EstimatorModality::PositionXYZ:
            ++diag_.selected_position_xyz;
            break;
          case EstimatorModality::Velocity:
            ++diag_.selected_velocity;
            break;
          default:
            break;
        }
        continue;
      }
      // In-window but not selected.
      const auto mtype = measurement_type(m);
      const bool path_ok =
        active_path == nullptr || active_path(active_ctx, mtype);
      const bool valid_ok =
        payload_valid == nullptr || payload_valid(payload_ctx, m);
      const bool freq_ok =
        freq_eligible == nullptr ||
        freq_eligible(freq_ctx, modality_from_measurement_type(mtype), stamp);
      if (path_ok && valid_ok && !freq_ok) {
        ++plan.frequency_ineligible_discarded;
        ++diag_.frequency_ineligible_discarded;
      } else {
        ++plan.superseded_count;
        ++diag_.superseded;
      }
    }
    q.swap(kept);
  }

  // --- Camera priors in window ---
  {
    std::deque<CameraEvent> kept;
    for (const auto & ce : camera_pending_) {
      if (ce.acquisition_stamp <= win_lo) {
        ++plan.late_discarded;
        ++diag_.late_discarded;
        continue;
      }
      if (ce.acquisition_stamp > win_hi) {
        kept.push_back(ce);
        continue;
      }
      CycleEvent ev;
      ev.kind = CycleEventKind::CameraPrior;
      ev.stamp = ce.acquisition_stamp;
      ev.camera = ce;
      plan.events.push_back(std::move(ev));
      ++diag_.camera_events_in_cycles;
    }
    camera_pending_.swap(kept);
  }

  // --- VisualFrame correction opportunities in window ---
  {
    std::deque<CycleEvent> kept;
    for (auto & ve : visual_frame_pending_) {
      if (ve.stamp <= win_lo) {
        ++plan.late_discarded;
        ++diag_.late_discarded;
        continue;
      }
      if (ve.stamp > win_hi) {
        kept.push_back(ve);
        continue;
      }
      // At most one VisualFrame per cycle: keep latest.
      auto existing = std::find_if(
        plan.events.begin(), plan.events.end(), [](const CycleEvent & e) {
          return e.kind == CycleEventKind::VisualFrame;
        });
      if (existing != plan.events.end()) {
        if (ve.stamp >= existing->stamp) {
          ++plan.superseded_count;
          ++diag_.superseded;
          *existing = ve;
        } else {
          ++plan.superseded_count;
          ++diag_.superseded;
        }
      } else {
        plan.events.push_back(ve);
        plan.empty_corrections = false;
        ++diag_.selected_visual_frame;
      }
    }
    visual_frame_pending_.swap(kept);
  }

  std::stable_sort(plan.events.begin(), plan.events.end(), event_order_less);

  // Advance lattice.
  previous_cycle_end_ = current_cycle_end_;
  if (current_cycle_end_ >
      std::numeric_limits<Timestamp>::max() - period_ns_)
  {
    // Saturate; further cycles will not be due with a finite frontier.
    current_cycle_end_ = std::numeric_limits<Timestamp>::max();
  } else {
    current_cycle_end_ += period_ns_;
  }
  ++cycles_completed_;
  if (plan.empty_corrections &&
      std::none_of(plan.events.begin(), plan.events.end(),
        [](const CycleEvent & e) {
          return e.kind == CycleEventKind::CameraPrior;
        }))
  {
    ++diag_.empty_cycles;
  }
  diag_.cycles_completed = cycles_completed_;
  diag_.previous_cycle_end = previous_cycle_end_;
  diag_.current_cycle_end = current_cycle_end_;
  update_pending_peaks();
  return plan;
}

EstimatorCycleDiagnostics EstimatorCycleOrchestrator::diagnostics() const
{
  EstimatorCycleDiagnostics d = diag_;
  d.armed = armed_;
  d.cycle_frequency_hz = cycle_frequency_hz_;
  d.period_ns = period_ns_;
  d.previous_cycle_end = previous_cycle_end_;
  d.current_cycle_end = current_cycle_end_;
  d.cycles_completed = cycles_completed_;
  return d;
}

void EstimatorCycleOrchestrator::note_predict_dt(double dt_s)
{
  if (!(dt_s > 0.0) || !std::isfinite(dt_s)) {
    return;
  }
  diag_.sum_predict_dt_s += dt_s;
  diag_.sum_predict_dt2_s2 += dt_s * dt_s;
  if (!diag_.have_predict_dt) {
    diag_.min_predict_dt_s = dt_s;
    diag_.max_predict_dt_s = dt_s;
    diag_.have_predict_dt = true;
  } else {
    diag_.min_predict_dt_s = std::min(diag_.min_predict_dt_s, dt_s);
    diag_.max_predict_dt_s = std::max(diag_.max_predict_dt_s, dt_s);
  }
}

void EstimatorCycleOrchestrator::note_acquisition_prediction(double dt_s)
{
  ++diag_.acquisition_alignment_predictions;
  note_predict_dt(dt_s);
}

void EstimatorCycleOrchestrator::note_tail_prediction(double dt_s)
{
  ++diag_.tail_predictions;
  note_predict_dt(dt_s);
}

void EstimatorCycleOrchestrator::note_zero_duration_skip()
{
  ++diag_.zero_duration_skips;
}

void EstimatorCycleOrchestrator::note_repeated_modality_violation()
{
  ++diag_.repeated_modality_violations;
}

void EstimatorCycleOrchestrator::note_positive_duration_predict_failure()
{
  ++diag_.positive_duration_predict_failures;
}

void EstimatorCycleOrchestrator::note_camera_time_commit(double dt_s)
{
  ++diag_.camera_time_commits;
  // Authoritative predict-to-camera is a prediction interval, not a tail.
  note_predict_dt(dt_s);
}

void EstimatorCycleOrchestrator::note_visual_frame_corrected(
  std::uint32_t landmark_corrections)
{
  ++diag_.visual_frames_corrected;
  diag_.visual_landmark_corrections += landmark_corrections;
}

void EstimatorCycleOrchestrator::note_visual_empty_opportunity()
{
  ++diag_.visual_empty_opportunities;
}

}  // namespace nam
