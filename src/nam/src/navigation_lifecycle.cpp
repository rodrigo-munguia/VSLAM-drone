#include "navigation_lifecycle.hpp"

#include "quaternion_math.hpp"
#include "visual_frame_correction.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace nam
{

namespace
{

arma::mat::fixed<3, 3> default_or_supplied_R_theta(
  const NamConfig & cfg, const std::optional<arma::mat::fixed<3, 3>> & R)
{
  return R.has_value() ? *R : cfg.default_attitude_R_theta();
}

arma::mat::fixed<2, 2> default_or_supplied_R_xy(
  const NamConfig & cfg, const std::optional<arma::mat::fixed<2, 2>> & R)
{
  return R.has_value() ? *R : cfg.default_position_R_xy();
}

arma::mat::fixed<3, 3> default_or_supplied_R_xyz(
  const NamConfig & cfg, const std::optional<arma::mat::fixed<3, 3>> & R)
{
  return R.has_value() ? *R : cfg.default_position_R_xyz();
}

double default_or_supplied_alt_var(
  const NamConfig & cfg, const std::optional<double> & v)
{
  return v.has_value() ? *v : cfg.default_altitude_variance();
}

arma::mat::fixed<3, 3> default_or_supplied_R_v(
  const NamConfig & cfg, const std::optional<arma::mat::fixed<3, 3>> & R)
{
  return R.has_value() ? *R : cfg.default_velocity_R_v();
}

}  // namespace

namespace
{

// When the regular cycle is enabled and a modality's configured correction
// frequency matches the cycle frequency, the ≤1/modality/cycle rule already
// enforces that rate. Keep the MeasurementScheduler unlimited for that
// modality to avoid unintended double decimation (A3.6a.1 Gate A).
NamConfig processor_config_for_cycle(const NamConfig & config)
{
  NamConfig out = config;
  if (!config.estimator_cycle.Estimator_cycle_enable) {
    return out;
  }
  const double f_cycle = config.estimator_cycle.Estimator_cycle_frequency_Hz;
  auto maybe_unlimited = [f_cycle](double & f_mod) {
    if (f_mod > 0.0 && std::abs(f_mod - f_cycle) <= 1.0e-9) {
      f_mod = 0.0;
    }
  };
  maybe_unlimited(out.attitude_scheduling.attitude_update_frequency_hz);
  maybe_unlimited(out.attitude_scheduling.position_xy_update_frequency_hz);
  maybe_unlimited(out.attitude_scheduling.position_xyz_update_frequency_hz);
  maybe_unlimited(out.attitude_scheduling.altitude_update_frequency_hz);
  maybe_unlimited(out.attitude_scheduling.velocity_update_frequency_hz);
  // Processor config may show unlimited attitude while the public NamConfig
  // retains the operational 50 Hz correction intent; disable cycle consistency
  // check against the mutated copy by turning cycle off in the processor view.
  out.estimator_cycle.Estimator_cycle_enable = false;
  return out;
}

}  // namespace

NavigationLifecycle::NavigationLifecycle(const NamConfig & config)
: config_(config)
, buffer_(config.buffer_config())
, collector_(config.historical_collector_config())
, processor_(processor_config_for_cycle(config))
, camera_events_(
    static_cast<std::size_t>(
      std::max(1, config.camera_time_prior.Camera_event_max_pending)))
, cycle_enabled_(config.estimator_cycle.Estimator_cycle_enable)
{
  diag_.initialization_mode = config_.lifecycle.Initialization_mode;
  diag_.position_path = config_.lifecycle.position_path();
  if (cycle_enabled_) {
    (void)cycle_orch_.configure(
      config.estimator_cycle.Estimator_cycle_frequency_Hz,
      config.estimator_cycle.Estimator_cycle_max_catch_up);
  }
}

bool NavigationLifecycle::is_active_position_type(
  NavigationMeasurementType t) const
{
  const auto path = config_.lifecycle.position_path();
  if (path == PositionInitializationPath::Xyz) {
    return t != NavigationMeasurementType::PositionXy &&
           t != NavigationMeasurementType::Altitude;
  }
  if (path == PositionInitializationPath::XyAltitude) {
    return t != NavigationMeasurementType::PositionXyz;
  }
  return true;
}

Timestamp NavigationLifecycle::sync_tolerance_ns() const
{
  return static_cast<Timestamp>(
    std::llround(config_.lifecycle.Initialization_sync_tolerance_ms * 1.0e6));
}

void NavigationLifecycle::release_historical_storage_after_init()
{
  if (historical_storage_released_) {
    return;
  }
  collector_.clear();
  historical_storage_released_ = true;
}

LifecycleSubmitResult NavigationLifecycle::submit(
  const TimestampedNavigationMeasurement & observation)
{
  LifecycleSubmitResult result;
  if (validate_nam_config(config_) != NamConfigStatus::Ok) {
    result.status = LifecycleSubmitStatus::InvalidInput;
    return result;
  }

  const BufferAdmitResult admit = buffer_.insert(observation);
  result.buffer_status = admit.status;
  if (admit.status != BufferAdmitStatus::Admitted) {
    result.status = LifecycleSubmitStatus::BufferRejected;
    return result;
  }

  const Timestamp frontier =
    buffer_.has_watermark() ? buffer_.watermark() : measurement_stamp(observation);
  handle_released_batch(admit.released, frontier, result);
  if (result.initialization_committed) {
    result.status = LifecycleSubmitStatus::Ok;
    return result;
  }
  if (result.status == LifecycleSubmitStatus::InvalidInput) {
    result.status = LifecycleSubmitStatus::Ok;
  }
  return result;
}

void NavigationLifecycle::handle_released_batch(
  const std::vector<TimestampedNavigationMeasurement> & batch,
  Timestamp finalized_frontier,
  LifecycleSubmitResult & result)
{
  result.released_count = batch.size();

  if (phase_ != LifecyclePhase::Initialized) {
    diag_.pre_init_released += batch.size();
    if (!batch.empty()) {
      const auto cst = collector_.admit_batch(batch);
      if (cst != CollectorAdmitStatus::Admitted &&
          cst != CollectorAdmitStatus::VelocityIgnored)
      {
        result.status = LifecycleSubmitStatus::CollectorRejected;
      }
    }
    // Advance retention to trusted finalized frontier (may be empty release).
    if (timestamp_in_domain(finalized_frontier)) {
      collector_.advance_collection_frontier(finalized_frontier);
    }
    if (activation_requested_) {
      if (try_commit_initialization(finalized_frontier)) {
        result.initialization_committed = true;
        // After init, process only observations strictly newer than t0 from
        // this same batch, interleaved with eligible camera priors.
        if (cycle_enabled_) {
          admit_released_to_cycle(batch, finalized_frontier, result, true);
          run_due_cycles(finalized_frontier, result);
        } else {
          dispatch_legacy_interleaved(
            batch, finalized_frontier, result, true);
        }
      }
    }
    return;
  }

  // Initialized.
  if (cycle_enabled_) {
    admit_released_to_cycle(batch, finalized_frontier, result, true);
    run_due_cycles(finalized_frontier, result);
  } else {
    dispatch_legacy_interleaved(batch, finalized_frontier, result, false);
  }
}

void NavigationLifecycle::arm_estimator_cycle_after_init()
{
  if (!cycle_enabled_ || !has_t0_) {
    return;
  }
  cycle_orch_.arm(t0_);
  cycle_modality_consumed_.fill(false);
}

void NavigationLifecycle::admit_visual_frame_mock_for_test(
  Timestamp acquisition_stamp, std::uint32_t landmark_subcorrections)
{
  if (!cycle_enabled_ || !cycle_orch_.is_armed()) {
    return;
  }
  cycle_orch_.admit_visual_frame_mock(
    acquisition_stamp, landmark_subcorrections);
}

void NavigationLifecycle::admit_visual_frame_opportunity(
  Timestamp acquisition_stamp, std::uint64_t frame_sequence)
{
  if (!cycle_enabled_ || !cycle_orch_.is_armed()) {
    return;
  }
  // VisualFrame opportunities drive both EKF corrections and landmark init.
  if (!config_.visual_measurement.Visual_correction_enable &&
      !config_.landmark_initialization.Landmark_init_enable)
  {
    return;
  }
  cycle_orch_.admit_visual_frame(acquisition_stamp, frame_sequence);
}

void NavigationLifecycle::set_visual_frame_hooks(
  CameraPriorAssociationFn on_camera_prior,
  FillVisualObservationsFn fill_observations,
  void * ctx,
  AfterVisualFrameFn after_visual,
  VisualCorrectionResultFn on_correction_result)
{
  on_camera_prior_fn_ = on_camera_prior;
  fill_visual_obs_fn_ = fill_observations;
  after_visual_fn_ = after_visual;
  visual_correction_result_fn_ = on_correction_result;
  visual_hook_ctx_ = ctx;
}

void NavigationLifecycle::dispatch_legacy_interleaved(
  const std::vector<TimestampedNavigationMeasurement> & batch,
  Timestamp finalized_frontier,
  LifecycleSubmitResult & result,
  bool skip_at_or_before_t0)
{
  std::size_t nav_i = 0;
  auto cams = camera_events_.release_eligible(finalized_frontier);
  std::size_t cam_i = 0;
  while (nav_i < batch.size() || cam_i < cams.size()) {
    const bool have_nav = nav_i < batch.size();
    const bool have_cam = cam_i < cams.size();
    const Timestamp nav_stamp =
      have_nav ? measurement_stamp(batch[nav_i]) : Timestamp{0};
    const Timestamp cam_stamp =
      have_cam ? cams[cam_i].acquisition_stamp : Timestamp{0};
    const bool take_nav =
      have_nav && (!have_cam || nav_stamp < cam_stamp ||
                   (nav_stamp == cam_stamp));
    if (take_nav) {
      if (skip_at_or_before_t0 && measurement_stamp(batch[nav_i]) <= t0_) {
        ++result.excluded_at_init_boundary;
        ++diag_.excluded_at_init_boundary;
      } else {
        dispatch_nav_measurement(batch[nav_i], result);
      }
      ++nav_i;
    } else {
      (void)materialize_camera_prior(cams[cam_i]);
      ++cam_i;
    }
  }
}

namespace
{

bool lifecycle_active_path_cb(const void * ctx, NavigationMeasurementType t)
{
  const auto * self = static_cast<const NavigationLifecycle *>(ctx);
  const auto path = self->config().lifecycle.position_path();
  if (path == PositionInitializationPath::Xyz) {
    return t != NavigationMeasurementType::PositionXy &&
           t != NavigationMeasurementType::Altitude;
  }
  if (path == PositionInitializationPath::XyAltitude) {
    return t != NavigationMeasurementType::PositionXyz;
  }
  return true;
}

bool lifecycle_payload_valid_cb(
  const void * ctx, const TimestampedNavigationMeasurement & m)
{
  const auto * self = static_cast<const NavigationLifecycle *>(ctx);
  return self->processor().is_payload_valid_for_selection(m);
}

bool lifecycle_freq_eligible_cb(
  const void * ctx, EstimatorModality modality, Timestamp stamp)
{
  const auto * self = static_cast<const NavigationLifecycle *>(ctx);
  if (modality == EstimatorModality::VisualFrame) {
    return true;
  }
  return self->processor().is_frequency_eligible(
    measurement_type_from_modality(modality), stamp);
}

}  // namespace

void NavigationLifecycle::admit_released_to_cycle(
  const std::vector<TimestampedNavigationMeasurement> & batch,
  Timestamp finalized_frontier,
  LifecycleSubmitResult & result,
  bool skip_at_or_before_t0)
{
  for (const auto & m : batch) {
    const Timestamp stamp = measurement_stamp(m);
    if (skip_at_or_before_t0 && stamp <= t0_) {
      ++result.excluded_at_init_boundary;
      ++diag_.excluded_at_init_boundary;
      continue;
    }
    const auto mtype = measurement_type(m);
    if (!is_active_position_type(mtype)) {
      ++result.inactive_path_skipped;
      ++diag_.inactive_path_skipped;
      continue;
    }
    cycle_orch_.admit_navigation(m);
  }
  auto cams = camera_events_.release_eligible(finalized_frontier);
  for (const auto & ce : cams) {
    cycle_orch_.admit_camera(ce);
    if (config_.visual_measurement.Visual_correction_enable ||
        config_.landmark_initialization.Landmark_init_enable)
    {
      cycle_orch_.admit_visual_frame(ce.acquisition_stamp, ce.sequence);
    }
  }
}

void NavigationLifecycle::run_due_cycles(
  Timestamp finalized_frontier, LifecycleSubmitResult & result)
{
  if (!cycle_enabled_ || !cycle_orch_.is_armed()) {
    return;
  }
  int catch_up = 0;
  const int max_catch =
    config_.estimator_cycle.Estimator_cycle_max_catch_up;
  while (cycle_orch_.is_due(finalized_frontier) && catch_up < max_catch) {
    auto plan = cycle_orch_.finalize_select(
      finalized_frontier,
      lifecycle_freq_eligible_cb,
      this,
      lifecycle_active_path_cb,
      this,
      lifecycle_payload_valid_cb,
      this);
    if (!plan.has_value()) {
      break;
    }
    if (catch_up > 0) {
      // counted inside orch via catch_up note — bump externally
    }
    if (!execute_cycle_plan(*plan, result)) {
      break;
    }
    ++catch_up;
  }
  if (cycle_orch_.is_due(finalized_frontier) && catch_up >= max_catch) {
    // Bound hit; remaining cycles wait for a later callback.
    EstimatorCycleDiagnostics d = cycle_orch_.diagnostics();
    (void)d;
  }
}

bool NavigationLifecycle::execute_cycle_plan(
  const EstimatorCyclePlan & plan, LifecycleSubmitResult & result)
{
  cycle_modality_consumed_.fill(false);
  bool positive_duration_ok = false;
  bool predict_failed = false;

  for (const auto & ev : plan.events) {
    if (ev.kind == CycleEventKind::CameraPrior) {
      if (ev.camera.has_value()) {
        const CameraPriorResult prior = materialize_camera_prior(*ev.camera);
        // Association / tracking on temporary prior (Alt B) before VisualFrame.
        if (on_camera_prior_fn_ != nullptr && prior.ok()) {
          on_camera_prior_fn_(visual_hook_ctx_, prior);
        }
      }
      continue;
    }
    if (ev.kind == CycleEventKind::VisualFrame) {
      const std::size_t mi =
        static_cast<std::size_t>(EstimatorModality::VisualFrame);
      if (cycle_modality_consumed_[mi]) {
        cycle_orch_.note_repeated_modality_violation();
        continue;
      }
      cycle_modality_consumed_[mi] = true;

      const bool want_correction =
        config_.visual_measurement.Visual_correction_enable;
      const bool want_init =
        config_.landmark_initialization.Landmark_init_enable &&
        after_visual_fn_ != nullptr;
      if (!want_correction && !want_init) {
        (void)ev.visual_landmark_subcorrections;
        cycle_orch_.note_visual_empty_opportunity();
        continue;
      }

      VisualFrameObservations frame_obs;
      frame_obs.acquisition_stamp = ev.stamp;
      frame_obs.frame_sequence = ev.visual_sequence;
      bool have_obs = false;
      if (want_correction && fill_visual_obs_fn_ != nullptr) {
        have_obs = fill_visual_obs_fn_(
          visual_hook_ctx_, ev.stamp, ev.visual_sequence, frame_obs);
      }
      const bool empty_obs = !have_obs || frame_obs.observations.empty();

      // Empty mapped observations: still commit to t_c when initializing so
      // delayed triangulation uses the authoritative camera-time epoch.
      if (empty_obs && !want_init) {
        cycle_orch_.note_visual_empty_opportunity();
        continue;
      }

      // Alt B conditional authoritative commit to t_c.
      const Timestamp t_before = processor_.estimator_timestamp();
      const ProcessorResult commit =
        processor_.authoritative_predict_to(ev.stamp);
      if (commit.status == ProcessorStatus::PredictionFailure ||
          commit.status == ProcessorStatus::InvalidInput ||
          commit.status == ProcessorStatus::Late)
      {
        cycle_orch_.note_positive_duration_predict_failure();
        predict_failed = true;
        result.status = LifecycleSubmitStatus::ProcessorRejected;
        break;
      }
      if (commit.predicted && commit.predict_dt_seconds > 0.0) {
        cycle_orch_.note_camera_time_commit(commit.predict_dt_seconds);
        positive_duration_ok = true;
      } else if (ev.stamp == t_before) {
        cycle_orch_.note_zero_duration_skip();
      }

      if (!have_camera_model_) {
        cycle_orch_.note_visual_empty_opportunity();
        continue;
      }
      if (want_correction && !empty_obs) {
        VisualFrameCorrectionResult vcr = apply_visual_frame_corrections(
          processor_.filter_mutable(), frame_obs, camera_model_);
        if (visual_correction_result_fn_ != nullptr) {
          visual_correction_result_fn_(visual_hook_ctx_, frame_obs, vcr);
        }
        if (vcr.accepted_corrections > 0) {
          cycle_orch_.note_visual_frame_corrected(vcr.accepted_corrections);
        } else {
          cycle_orch_.note_visual_empty_opportunity();
        }
      } else {
        cycle_orch_.note_visual_empty_opportunity();
      }
      if (want_init) {
        after_visual_fn_(visual_hook_ctx_, ev.stamp, ev.visual_sequence);
      }
      (void)ev.visual_landmark_subcorrections;
      continue;
    }

    if (!ev.navigation.has_value()) {
      continue;
    }
    const std::size_t mi = static_cast<std::size_t>(ev.modality);
    if (mi < kEstimatorModalityCount && cycle_modality_consumed_[mi]) {
      cycle_orch_.note_repeated_modality_violation();
      continue;
    }
    if (mi < kEstimatorModalityCount) {
      cycle_modality_consumed_[mi] = true;
    }

    const Timestamp t_before = processor_.estimator_timestamp();
    const ProcessorResult pr = processor_.process(*ev.navigation);
    result.last_processor_result = pr;
    ++result.dispatched_to_processor;
    ++diag_.post_init_dispatched;

    if (pr.predicted && pr.predict_dt_seconds > 0.0) {
      cycle_orch_.note_acquisition_prediction(pr.predict_dt_seconds);
      positive_duration_ok = true;
    } else if (
      measurement_stamp(*ev.navigation) == t_before ||
      (!pr.predicted && pr.status != ProcessorStatus::PredictionFailure &&
       measurement_stamp(*ev.navigation) ==
         processor_.estimator_timestamp()))
    {
      cycle_orch_.note_zero_duration_skip();
    }

    if (pr.status == ProcessorStatus::PredictionFailure) {
      cycle_orch_.note_positive_duration_predict_failure();
      predict_failed = true;
      result.status = LifecycleSubmitStatus::ProcessorRejected;
      break;
    }
    if (pr.status != ProcessorStatus::Accepted &&
        pr.status != ProcessorStatus::Gated &&
        pr.status != ProcessorStatus::FrequencyLimited &&
        pr.status != ProcessorStatus::VelocityAidingDisabled)
    {
      // Late / invalid after selection are unexpected but non-fatal for cycle.
      if (pr.status == ProcessorStatus::Late ||
          pr.status == ProcessorStatus::ChronologicalViolation ||
          pr.status == ProcessorStatus::InvalidInput ||
          pr.status == ProcessorStatus::CorrectionFailure)
      {
        result.status = LifecycleSubmitStatus::ProcessorRejected;
      }
    }
  }

  if (predict_failed) {
    return false;
  }

  // Tail prediction to cycle horizon.
  const Timestamp t_filter = processor_.estimator_timestamp();
  if (t_filter < plan.current_cycle_end) {
    const ProcessorResult tail =
      processor_.authoritative_predict_to(plan.current_cycle_end);
    if (tail.status == ProcessorStatus::PredictionFailure ||
        tail.status == ProcessorStatus::InvalidInput ||
        tail.status == ProcessorStatus::Late)
    {
      cycle_orch_.note_positive_duration_predict_failure();
      result.status = LifecycleSubmitStatus::ProcessorRejected;
      return false;
    }
    if (tail.predicted && tail.predict_dt_seconds > 0.0) {
      cycle_orch_.note_tail_prediction(tail.predict_dt_seconds);
      positive_duration_ok = true;
    } else {
      cycle_orch_.note_zero_duration_skip();
    }
  } else if (t_filter == plan.current_cycle_end) {
    cycle_orch_.note_zero_duration_skip();
  }

  (void)positive_duration_ok;
  return true;
}

void NavigationLifecycle::dispatch_nav_measurement(
  const TimestampedNavigationMeasurement & m,
  LifecycleSubmitResult & result)
{
  const Timestamp stamp = measurement_stamp(m);
  const auto mtype = measurement_type(m);
  if (stamp <= t0_) {
    ++result.excluded_at_init_boundary;
    ++diag_.excluded_at_init_boundary;
    return;
  }
  if (!is_active_position_type(mtype)) {
    ++result.inactive_path_skipped;
    ++diag_.inactive_path_skipped;
    return;
  }
  const ProcessorResult pr = processor_.process(m);
  result.last_processor_result = pr;
  ++result.dispatched_to_processor;
  ++diag_.post_init_dispatched;
  if (pr.status != ProcessorStatus::Accepted &&
      pr.status != ProcessorStatus::Gated &&
      pr.status != ProcessorStatus::FrequencyLimited &&
      pr.status != ProcessorStatus::VelocityAidingDisabled)
  {
    result.status = LifecycleSubmitStatus::ProcessorRejected;
  }
}

CameraPriorResult NavigationLifecycle::materialize_camera_prior(
  const CameraEvent & event)
{
  CameraPriorResult r;
  r.requested_epoch = event.acquisition_stamp;
  r.camera_sequence = event.sequence;
  r.camera_event_id = event.event_id;
  r.calibration_generation = event.calibration_generation;
  r.mode = config_.camera_time_prior.mode();

  auto & cdiag = camera_events_.diagnostics_mutable();

  if (!config_.camera_time_prior.Camera_prior_enable) {
    r.status = CameraPriorStatus::Disabled;
    ++cdiag.rejected_disabled;
    last_camera_prior_ = r;
    return r;
  }
  if (phase_ != LifecyclePhase::Initialized || !has_t0_) {
    r.status = CameraPriorStatus::NotInitialized;
    ++cdiag.rejected_not_initialized;
    last_camera_prior_ = r;
    return r;
  }
  if (event.acquisition_stamp < t0_) {
    r.status = CameraPriorStatus::BeforeInitializationEpoch;
    ++cdiag.rejected_before_init;
    last_camera_prior_ = r;
    return r;
  }
  if (!have_camera_model_ ||
      camera_model_.generation != event.calibration_generation)
  {
    r.status = CameraPriorStatus::CalibrationMismatch;
    ++cdiag.rejected_calibration;
    last_camera_prior_ = r;
    return r;
  }

  // t0 exactly: allow read-only initialized prior (association geometry only).
  r = processor_.request_camera_prior(
    event.acquisition_stamp, camera_model_, config_.camera_time_prior.mode());
  r.camera_sequence = event.sequence;
  r.camera_event_id = event.event_id;

  if (r.status == CameraPriorStatus::Ok) {
    ++cdiag.priors_ok;
    if (r.temporary_prediction) {
      ++cdiag.temporary_predictions;
      cdiag.sum_predict_dt_s += r.predict_dt_seconds;
      cdiag.sum_predict_dt2_s2 +=
        r.predict_dt_seconds * r.predict_dt_seconds;
    }
    if (r.committed_prediction) {
      ++cdiag.committed_predictions;
      cdiag.sum_predict_dt_s += r.predict_dt_seconds;
      cdiag.sum_predict_dt2_s2 +=
        r.predict_dt_seconds * r.predict_dt_seconds;
    }
  } else if (r.status == CameraPriorStatus::LateCameraEvent) {
    ++cdiag.rejected_late;
  } else if (r.status == CameraPriorStatus::PredictionFailed) {
    ++cdiag.rejected_prediction;
  } else if (r.status == CameraPriorStatus::UnsupportedTemporalGap) {
    ++cdiag.rejected_gap;
  } else if (r.status == CameraPriorStatus::InvalidTimestamp) {
    ++cdiag.rejected_invalid;
  } else if (r.status == CameraPriorStatus::CalibrationMismatch) {
    ++cdiag.rejected_calibration;
  } else if (r.status == CameraPriorStatus::NotInitialized) {
    ++cdiag.rejected_not_initialized;
  }

  last_camera_prior_ = r;
  return r;
}

std::vector<CameraPriorResult> NavigationLifecycle::release_camera_priors_through(
  Timestamp frontier)
{
  std::vector<CameraPriorResult> out;
  if (phase_ != LifecyclePhase::Initialized) {
    return out;
  }
  auto cams = camera_events_.release_eligible(frontier);
  out.reserve(cams.size());
  for (const auto & e : cams) {
    out.push_back(materialize_camera_prior(e));
  }
  return out;
}

CameraEventAdmitResult NavigationLifecycle::admit_camera_event(
  const CameraEvent & event, const CameraModelConfig & camera_model)
{
  CameraEventAdmitResult result;
  if (!config_.camera_time_prior.Camera_prior_enable) {
    result.status = CameraPriorStatus::Disabled;
    ++camera_events_.diagnostics_mutable().rejected_disabled;
    return result;
  }
  if (!validate_camera_model(camera_model)) {
    result.status = CameraPriorStatus::CalibrationMismatch;
    ++camera_events_.diagnostics_mutable().rejected_calibration;
    return result;
  }

  // Associate / refresh active calibration for pending materialization.
  if (!have_camera_model_ ||
      camera_model.generation != camera_model_.generation)
  {
    // Material calibration change: drop incompatible pending events.
    camera_events_.clear();
  }
  camera_model_ = camera_model;
  have_camera_model_ = true;

  const Timestamp watermark =
    buffer_.has_watermark() ? buffer_.watermark() : Timestamp{0};
  const CameraPriorStatus st = camera_events_.admit(event, watermark);
  result.status = st;
  if (st != CameraPriorStatus::Pending) {
    return result;
  }

  // If frontier already covers this stamp, release into the regular cycle
  // (or materialize immediately under legacy scheduling).
  if (buffer_.has_watermark() &&
      event.acquisition_stamp <= buffer_.watermark())
  {
    if (cycle_enabled_ && phase_ == LifecyclePhase::Initialized &&
        cycle_orch_.is_armed())
    {
      LifecycleSubmitResult tmp;
      auto cams = camera_events_.release_eligible(buffer_.watermark());
      for (const auto & ce : cams) {
        cycle_orch_.admit_camera(ce);
        if (config_.visual_measurement.Visual_correction_enable ||
            config_.landmark_initialization.Landmark_init_enable)
        {
          cycle_orch_.admit_visual_frame(
            ce.acquisition_stamp, ce.sequence);
        }
      }
      run_due_cycles(buffer_.watermark(), tmp);
      if (last_camera_prior_.has_value()) {
        result.status = last_camera_prior_->status;
        result.released_priors.push_back(*last_camera_prior_);
      } else {
        result.status = CameraPriorStatus::Pending;
      }
    } else {
      result.released_priors =
        release_camera_priors_through(buffer_.watermark());
      if (!result.released_priors.empty()) {
        result.status = result.released_priors.back().status;
      }
    }
  }
  return result;
}

CameraPriorResult NavigationLifecycle::request_camera_prior_direct(
  Timestamp camera_acquisition_stamp,
  const CameraModelConfig & camera_model)
{
  CameraEvent e;
  e.acquisition_stamp = camera_acquisition_stamp;
  e.calibration_generation = camera_model.generation;
  camera_model_ = camera_model;
  have_camera_model_ = true;
  return materialize_camera_prior(e);
}

bool NavigationLifecycle::try_commit_initialization(Timestamp finalized_frontier)
{
  ++diag_.initialization_attempts;
  bool ok = false;
  if (config_.lifecycle.historical_mode()) {
    ok = try_commit_historical(finalized_frontier);
  } else if (config_.lifecycle.instantaneous_mode()) {
    ok = try_commit_instantaneous(finalized_frontier);
  }
  if (ok) {
    ++diag_.initialization_successes;
    phase_ = LifecyclePhase::Initialized;
    diag_.phase = phase_;
    diag_.has_committed_t0 = true;
    diag_.committed_t0 = t0_;
    release_historical_storage_after_init();
    arm_estimator_cycle_after_init();
    return true;
  }
  ++diag_.initialization_failures;
  if (activation_requested_ && phase_ == LifecyclePhase::Collecting) {
    phase_ = LifecyclePhase::ActivationPending;
    diag_.phase = phase_;
  }
  return false;
}

bool NavigationLifecycle::try_commit_historical(Timestamp finalized_frontier)
{
  if (!collector_.has_collection_reference()) {
    diag_.last_historical_readiness =
      HistoricalReadinessStatus::UnsupportedCandidateEpoch;
    return false;
  }
  const Timestamp candidate = collector_.collection_reference();
  if (candidate > finalized_frontier) {
    diag_.last_historical_readiness =
      HistoricalReadinessStatus::UnsupportedCandidateEpoch;
    return false;
  }
  const auto readiness = collector_.evaluate_readiness(
    candidate, config_.lifecycle.position_path(), finalized_frontier);
  diag_.last_historical_readiness = readiness.status;
  if (!readiness.complete_ready()) {
    return false;
  }

  NavigationState state;
  arma::mat P(kNavStateDim, kNavStateDim, arma::fill::zeros);
  Timestamp t0 = 0;
  const auto assembled = build_historical_navigation_initial_estimate(
    readiness,
    config_.historical_initialization_uncertainty_config(),
    state, P, t0);
  if (assembled != HistoricalInitAssemblyStatus::Ok) {
    return false;
  }

  const ProcessorResult pr =
    processor_.initialize_from_estimate(state, P, t0);
  if (pr.status != ProcessorStatus::Accepted) {
    return false;
  }
  t0_ = t0;
  has_t0_ = true;
  return true;
}

bool NavigationLifecycle::build_instantaneous_measurements(
  Timestamp candidate,
  NavigationInitializationMeasurements & out) const
{
  const Timestamp tol = sync_tolerance_ns();
  const auto & d = collector_.diagnostics();
  (void)d;

  if (!collector_.attitude_history().empty()) {
    const auto & a = collector_.attitude_history().back();
    if (a.stamp > candidate) {
      return false;
    }
    if (candidate - a.stamp > tol) {
      return false;
    }
    out.set_attitude(
      a.q_WB, default_or_supplied_R_theta(config_, a.R_theta));
  } else {
    return false;
  }

  const auto path = config_.lifecycle.position_path();
  if (path == PositionInitializationPath::Xyz) {
    if (collector_.position_xyz_history().empty()) {
      return false;
    }
    const auto & p = collector_.position_xyz_history().back();
    if (p.stamp > candidate || candidate - p.stamp > tol) {
      return false;
    }
    // Mutual separation vs attitude
    const auto & a = collector_.attitude_history().back();
    const Timestamp sep =
      (p.stamp >= a.stamp) ? (p.stamp - a.stamp) : (a.stamp - p.stamp);
    if (sep > tol) {
      return false;
    }
    out.set_position_xyz(
      p.z_xyz, default_or_supplied_R_xyz(config_, p.R_xyz));
  } else if (path == PositionInitializationPath::XyAltitude) {
    if (collector_.position_xy_history().empty() ||
        collector_.altitude_history().empty())
    {
      return false;
    }
    const auto & xy = collector_.position_xy_history().back();
    const auto & alt = collector_.altitude_history().back();
    const auto & a = collector_.attitude_history().back();
    if (xy.stamp > candidate || alt.stamp > candidate ||
        candidate - xy.stamp > tol || candidate - alt.stamp > tol)
    {
      return false;
    }
    auto sep = [](Timestamp x, Timestamp y) {
      return (x >= y) ? (x - y) : (y - x);
    };
    if (sep(xy.stamp, a.stamp) > tol || sep(alt.stamp, a.stamp) > tol ||
        sep(xy.stamp, alt.stamp) > tol)
    {
      return false;
    }
    out.set_position_xy_altitude(
      xy.z_xy, default_or_supplied_R_xy(config_, xy.R_xy), alt.altitude,
      default_or_supplied_alt_var(config_, alt.altitude_variance));
  } else {
    return false;
  }

  if (config_.measurements.Velocity_aiding_enable) {
    // Latest velocity from collector optional retention
    const auto readiness_probe = collector_.evaluate_readiness(
      candidate, path,
      candidate);  // may fail readiness; we only need latest_velocity side channel
    (void)readiness_probe;
    // Access via diagnostics is insufficient; use evaluate which copies latest.
    // Prefer reading from a temporary readiness when collection ref matches.
  }

  // Direct velocity: check collector by re-evaluating with matching candidate
  // when collection_reference == candidate; latest_velocity is on readiness.
  if (config_.measurements.Velocity_aiding_enable &&
      collector_.has_collection_reference() &&
      collector_.collection_reference() == candidate)
  {
    const auto r = collector_.evaluate_readiness(
      candidate, path, candidate);
    if (r.latest_velocity.has_value()) {
      const auto & v = *r.latest_velocity;
      if (v.stamp <= candidate && candidate - v.stamp <= tol) {
        out.set_velocity_world(
          v.velocity, default_or_supplied_R_v(config_, v.R_v));
      }
    }
  }
  return true;
}

bool NavigationLifecycle::try_commit_instantaneous(Timestamp finalized_frontier)
{
  if (!collector_.has_collection_reference()) {
    diag_.last_instantaneous_readiness = InitializationReadiness::MissingRequired;
    return false;
  }
  const Timestamp candidate = collector_.collection_reference();
  if (candidate > finalized_frontier) {
    diag_.last_instantaneous_readiness = InitializationReadiness::InvalidInput;
    return false;
  }

  NavigationInitializationMeasurements m;
  if (!build_instantaneous_measurements(candidate, m)) {
    diag_.last_instantaneous_readiness = InitializationReadiness::MissingRequired;
    return false;
  }
  if (!config_.measurements.Velocity_aiding_enable) {
    m.clear_velocity();
  }

  const auto ready = evaluate_initialization_readiness(
    m, config_.initialization_config());
  diag_.last_instantaneous_readiness = ready;
  if (ready != InitializationReadiness::Ready) {
    return false;
  }

  const ProcessorResult pr = processor_.initialize(m, candidate);
  if (pr.status != ProcessorStatus::Accepted) {
    return false;
  }
  t0_ = candidate;
  has_t0_ = true;
  return true;
}

LifecycleActivationResult NavigationLifecycle::request_activation()
{
  LifecycleActivationResult out;
  ++diag_.activation_requests;
  out.phase = phase_;

  if (validate_nam_config(config_) != NamConfigStatus::Ok) {
    out.status = ActivationRequestStatus::InvalidConfig;
    return out;
  }
  if (phase_ == LifecyclePhase::Initialized) {
    out.status = ActivationRequestStatus::AlreadyInitialized;
    out.has_committed_t0 = has_t0_;
    out.committed_t0 = t0_;
    return out;
  }

  activation_requested_ = true;
  diag_.activation_requested = true;
  phase_ = LifecyclePhase::ActivationPending;
  diag_.phase = phase_;

  // Do NOT flush the asynchronous buffer here. Flushing would prematurely
  // finalize acquisition epochs still inside the reordering window.
  // Callers that need deterministic complete delivery (replay/tests) must
  // invoke flush() or advance_watermark() explicitly.
  const Timestamp frontier =
    buffer_.has_watermark() ? buffer_.watermark()
                            : (collector_.has_collection_reference()
                                 ? collector_.collection_reference()
                                 : 0);
  if (timestamp_in_domain(frontier) &&
      try_commit_initialization(frontier))
  {
    out.status = ActivationRequestStatus::InitializedNow;
    out.phase = phase_;
    out.has_committed_t0 = has_t0_;
    out.committed_t0 = t0_;
    out.historical_readiness = diag_.last_historical_readiness;
    out.instantaneous_readiness = diag_.last_instantaneous_readiness;
    return out;
  }

  out.status = ActivationRequestStatus::AcceptedPending;
  out.phase = phase_;
  out.historical_readiness = diag_.last_historical_readiness;
  out.instantaneous_readiness = diag_.last_instantaneous_readiness;
  return out;
}

BufferAdvanceResult NavigationLifecycle::advance_watermark(Timestamp stamp)
{
  BufferAdvanceResult adv = buffer_.advance_watermark(stamp);
  LifecycleSubmitResult tmp;
  handle_released_batch(
    adv.released, buffer_.has_watermark() ? buffer_.watermark() : stamp, tmp);
  return adv;
}

BufferAdvanceResult NavigationLifecycle::flush()
{
  BufferAdvanceResult fl = buffer_.flush();
  LifecycleSubmitResult tmp;
  const Timestamp frontier =
    buffer_.has_watermark() ? buffer_.watermark()
                            : (collector_.has_collection_reference()
                                 ? collector_.collection_reference()
                                 : 0);
  handle_released_batch(fl.released, frontier, tmp);
  return fl;
}

LifecycleDiagnostics NavigationLifecycle::diagnostics() const
{
  LifecycleDiagnostics d = diag_;
  d.phase = phase_;
  d.activation_requested = activation_requested_;
  d.has_committed_t0 = has_t0_;
  d.committed_t0 = t0_;
  d.initialization_mode = config_.lifecycle.Initialization_mode;
  d.position_path = config_.lifecycle.position_path();
  d.camera_prior = camera_events_.diagnostics();
  d.estimator_cycle = cycle_orch_.diagnostics();
  return d;
}

}  // namespace nam
