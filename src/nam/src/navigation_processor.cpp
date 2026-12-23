#include "navigation_processor.hpp"

#include "quaternion_math.hpp"
#include "visual_measurements.hpp"

#include <cmath>
#include <type_traits>

namespace nam
{
namespace
{

bool cov_symmetric_pd(const arma::mat & R, double sym_tol, double pd_tol)
{
  const double scale = std::max(1.0, arma::abs(R).max());
  if (arma::abs(R - R.t()).max() > sym_tol * scale) {
    return false;
  }
  arma::mat chol;
  if (arma::chol(chol, 0.5 * (R + R.t()), "lower")) {
    return true;
  }
  arma::vec e;
  if (!arma::eig_sym(e, 0.5 * (R + R.t()))) {
    return false;
  }
  return e.min() > pd_tol;
}

bool finite_vec(const arma::vec & v)
{
  return is_finite_vec(v);
}

}  // namespace

NavigationProcessor::NavigationProcessor(const NamConfig & config)
: config_(config),
  filter_(
    config.motion_config(), config.noise_config(), config.max_landmarks(),
    config.visual_correction_config())
{
}

ProcessorResult NavigationProcessor::make_status(ProcessorStatus s) const
{
  ProcessorResult r;
  r.status = s;
  return r;
}

const MeasurementScheduler & NavigationProcessor::scheduler(
  NavigationMeasurementType t) const
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      return sched_attitude_;
    case NavigationMeasurementType::PositionXy:
      return sched_pos_xy_;
    case NavigationMeasurementType::PositionXyz:
      return sched_pos_xyz_;
    case NavigationMeasurementType::Altitude:
      return sched_altitude_;
    case NavigationMeasurementType::VelocityWorld:
      return sched_velocity_;
  }
  return sched_attitude_;
}

MeasurementScheduler & NavigationProcessor::scheduler_mutable(
  NavigationMeasurementType t)
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      return sched_attitude_;
    case NavigationMeasurementType::PositionXy:
      return sched_pos_xy_;
    case NavigationMeasurementType::PositionXyz:
      return sched_pos_xyz_;
    case NavigationMeasurementType::Altitude:
      return sched_altitude_;
    case NavigationMeasurementType::VelocityWorld:
      return sched_velocity_;
  }
  return sched_attitude_;
}

double NavigationProcessor::configured_frequency_hz(
  NavigationMeasurementType t) const
{
  const auto & s = config_.attitude_scheduling;
  switch (t) {
    case NavigationMeasurementType::Attitude:
      return s.attitude_update_frequency_hz;
    case NavigationMeasurementType::PositionXy:
      return s.position_xy_update_frequency_hz;
    case NavigationMeasurementType::PositionXyz:
      return s.position_xyz_update_frequency_hz;
    case NavigationMeasurementType::Altitude:
      return s.altitude_update_frequency_hz;
    case NavigationMeasurementType::VelocityWorld:
      return s.velocity_update_frequency_hz;
  }
  return 0.0;
}

void NavigationProcessor::note_rate_limited(NavigationMeasurementType t)
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      ++diag_.rate_limited_attitude;
      break;
    case NavigationMeasurementType::PositionXy:
      ++diag_.rate_limited_pos_xy;
      break;
    case NavigationMeasurementType::PositionXyz:
      ++diag_.rate_limited_pos_xyz;
      break;
    case NavigationMeasurementType::Altitude:
      ++diag_.rate_limited_altitude;
      break;
    case NavigationMeasurementType::VelocityWorld:
      ++diag_.rate_limited_velocity;
      break;
  }
}

void NavigationProcessor::note_selected(NavigationMeasurementType t)
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      ++diag_.selected_attitude;
      break;
    case NavigationMeasurementType::PositionXy:
      ++diag_.selected_pos_xy;
      break;
    case NavigationMeasurementType::PositionXyz:
      ++diag_.selected_pos_xyz;
      break;
    case NavigationMeasurementType::Altitude:
      ++diag_.selected_altitude;
      break;
    case NavigationMeasurementType::VelocityWorld:
      ++diag_.selected_velocity;
      break;
  }
}

void NavigationProcessor::note_predict_success(double dt)
{
  ++diag_.successful_predictions;
  diag_.sum_predict_dt_s += dt;
  diag_.total_propagated_time_s += dt;
  diag_.max_predict_dt_s = std::max(diag_.max_predict_dt_s, dt);
  if (!std::isfinite(diag_.min_predict_dt_s) || dt < diag_.min_predict_dt_s) {
    diag_.min_predict_dt_s = dt;
  }
}

void NavigationProcessor::note_received(NavigationMeasurementType t)
{
  switch (t) {
    case NavigationMeasurementType::Attitude:
      ++diag_.received_attitude;
      break;
    case NavigationMeasurementType::PositionXy:
      ++diag_.received_pos_xy;
      break;
    case NavigationMeasurementType::PositionXyz:
      ++diag_.received_pos_xyz;
      break;
    case NavigationMeasurementType::Altitude:
      ++diag_.received_altitude;
      break;
    case NavigationMeasurementType::VelocityWorld:
      ++diag_.received_velocity;
      break;
  }
}

void NavigationProcessor::finish_correction(
  ProcessorResult & r, const MeasurementUpdateResult & mur,
  NavigationMeasurementType t, bool same_time)
{
  r.measurement_result = mur;
  if (same_time) {
    ++diag_.same_timestamp_corrections;
  }
  if (mur.status == MeasurementUpdateStatus::Accepted) {
    r.status = ProcessorStatus::Accepted;
    switch (t) {
      case NavigationMeasurementType::Attitude:
        ++diag_.accepted_attitude;
        break;
      case NavigationMeasurementType::PositionXy:
        ++diag_.accepted_pos_xy;
        break;
      case NavigationMeasurementType::PositionXyz:
        ++diag_.accepted_pos_xyz;
        break;
      case NavigationMeasurementType::Altitude:
        ++diag_.accepted_altitude;
        break;
      case NavigationMeasurementType::VelocityWorld:
        ++diag_.accepted_velocity;
        break;
    }
  } else if (mur.status == MeasurementUpdateStatus::Gated) {
    r.status = ProcessorStatus::Gated;
    ++diag_.gated;
  } else {
    r.status = ProcessorStatus::CorrectionFailure;
    ++diag_.correction_failures;
  }
}

ProcessorResult NavigationProcessor::initialize(
  const NavigationInitializationMeasurements & measurements,
  Timestamp init_stamp)
{
  if (initialized_) {
    return make_status(ProcessorStatus::AlreadyInitialized);
  }
  if (!timestamp_in_domain(init_stamp)) {
    return make_status(ProcessorStatus::InvalidInput);
  }
  if (validate_nam_config(config_) != NamConfigStatus::Ok) {
    return make_status(ProcessorStatus::InvalidInput);
  }

  const NavigationMeasurementType types[] = {
    NavigationMeasurementType::Attitude,
    NavigationMeasurementType::PositionXy,
    NavigationMeasurementType::PositionXyz,
    NavigationMeasurementType::Altitude,
    NavigationMeasurementType::VelocityWorld,
  };
  for (NavigationMeasurementType t : types) {
    if (!scheduler_mutable(t).configure(configured_frequency_hz(t))) {
      return make_status(ProcessorStatus::InvalidInput);
    }
  }

  NavigationInitializationMeasurements m = measurements;
  if (!config_.measurements.Velocity_aiding_enable && m.has_velocity) {
    m.clear_velocity();
  }

  const InitializationReadiness ready = initialize_navigation_from_measurements(
    filter_, m, config_.initialization_config());
  if (ready != InitializationReadiness::Ready) {
    return make_status(ProcessorStatus::InvalidInput);
  }

  t_filter_ = init_stamp;
  t_input_watermark_ = init_stamp;
  has_input_watermark_ = true;
  for (NavigationMeasurementType t : types) {
    // first_ordinary_after_init: limited modalities skip init-epoch re-fuse.
    scheduler_mutable(t).reset(init_stamp, /*first_ordinary_after_init=*/true);
  }
  initialized_ = true;
  diag_ = TemporalDiagnostics{};
  return make_status(ProcessorStatus::Accepted);
}

ProcessorResult NavigationProcessor::initialize_from_estimate(
  const NavigationState & state,
  const arma::mat & covariance,
  Timestamp init_stamp)
{
  if (initialized_) {
    return make_status(ProcessorStatus::AlreadyInitialized);
  }
  if (!timestamp_in_domain(init_stamp)) {
    return make_status(ProcessorStatus::InvalidInput);
  }
  if (validate_nam_config(config_) != NamConfigStatus::Ok) {
    return make_status(ProcessorStatus::InvalidInput);
  }

  const NavigationMeasurementType types[] = {
    NavigationMeasurementType::Attitude,
    NavigationMeasurementType::PositionXy,
    NavigationMeasurementType::PositionXyz,
    NavigationMeasurementType::Altitude,
    NavigationMeasurementType::VelocityWorld,
  };
  for (NavigationMeasurementType t : types) {
    if (!scheduler_mutable(t).configure(configured_frequency_hz(t))) {
      return make_status(ProcessorStatus::InvalidInput);
    }
  }

  if (!filter_.initialize(state, covariance)) {
    return make_status(ProcessorStatus::InvalidInput);
  }

  t_filter_ = init_stamp;
  t_input_watermark_ = init_stamp;
  has_input_watermark_ = true;
  for (NavigationMeasurementType t : types) {
    scheduler_mutable(t).reset(init_stamp, /*first_ordinary_after_init=*/true);
  }
  initialized_ = true;
  diag_ = TemporalDiagnostics{};
  return make_status(ProcessorStatus::Accepted);
}

CameraPriorResult NavigationProcessor::request_camera_prior(
  Timestamp camera_acquisition_stamp,
  const CameraModelConfig & camera_model,
  CameraPriorMode mode)
{
  CameraPriorResult out;
  out.requested_epoch = camera_acquisition_stamp;
  out.mode = mode;
  out.calibration_generation = camera_model.generation;

  if (!config_.camera_time_prior.Camera_prior_enable) {
    out.status = CameraPriorStatus::Disabled;
    return out;
  }
  if (!initialized_) {
    out.status = CameraPriorStatus::NotInitialized;
    return out;
  }
  if (!timestamp_in_domain(camera_acquisition_stamp)) {
    out.status = CameraPriorStatus::InvalidTimestamp;
    return out;
  }
  if (!validate_camera_model(camera_model)) {
    out.status = CameraPriorStatus::CalibrationMismatch;
    return out;
  }

  out.estimator_epoch_before = t_filter_;

  if (camera_acquisition_stamp < t_filter_) {
    out.status = CameraPriorStatus::LateCameraEvent;
    return out;
  }

  const auto & gap_cfg = config_.camera_time_prior;
  if (gap_cfg.Camera_prior_max_gap_ns > 0 &&
      camera_acquisition_stamp > t_filter_)
  {
    const Timestamp gap = camera_acquisition_stamp - t_filter_;
    if (gap > gap_cfg.Camera_prior_max_gap_ns) {
      out.status = CameraPriorStatus::UnsupportedTemporalGap;
      return out;
    }
  }

  double dt = 0.0;
  if (camera_acquisition_stamp > t_filter_) {
    if (!timestamp_delta_seconds(camera_acquisition_stamp, t_filter_, dt)) {
      out.status = CameraPriorStatus::InvalidTimestamp;
      return out;
    }
  }

  if (mode == CameraPriorMode::Committed) {
    bool predicted = false;
    double dt_out = 0.0;
    if (auto early = ensure_time(camera_acquisition_stamp, predicted, dt_out)) {
      if (early->status == ProcessorStatus::Late) {
        out.status = CameraPriorStatus::LateCameraEvent;
      } else if (early->status == ProcessorStatus::PredictionFailure) {
        out.status = CameraPriorStatus::PredictionFailed;
      } else {
        out.status = CameraPriorStatus::InvalidTimestamp;
      }
      return out;
    }
    out.committed_prediction = predicted;
    out.predict_dt_seconds = dt_out;
    out.prior_epoch = t_filter_;
    out.nav = filter_.state();
    out.P_aug = filter_.augmented_covariance();
    out.has_augmented_covariance = true;
    if (!extract_navigation_covariance(out.P_aug, out.P_RR)) {
      out.status = CameraPriorStatus::PredictionFailed;
      out.has_augmented_covariance = false;
      return out;
    }
    if (!compute_camera_pose(out.nav, camera_model, out.camera_pose)) {
      out.status = CameraPriorStatus::PredictionFailed;
      out.has_augmented_covariance = false;
      return out;
    }
    out.status = CameraPriorStatus::Ok;
    return out;
  }

  // Temporary read-only prediction (full augmented P retained for Gate P).
  arma::vec x_tmp;
  arma::mat P_tmp;
  if (!filter_.predict_temporary(dt, x_tmp, P_tmp)) {
    out.status = CameraPriorStatus::PredictionFailed;
    return out;
  }
  out.temporary_prediction = (dt > 0.0);
  out.predict_dt_seconds = dt;
  out.prior_epoch = camera_acquisition_stamp;
  out.nav.x = x_tmp.subvec(0, kNavStateDim - 1);
  out.P_aug = std::move(P_tmp);
  out.has_augmented_covariance = true;
  if (!extract_navigation_covariance(out.P_aug, out.P_RR)) {
    out.status = CameraPriorStatus::PredictionFailed;
    out.has_augmented_covariance = false;
    return out;
  }
  if (!compute_camera_pose(out.nav, camera_model, out.camera_pose)) {
    out.status = CameraPriorStatus::PredictionFailed;
    out.has_augmented_covariance = false;
    return out;
  }
  out.status = CameraPriorStatus::Ok;
  return out;
}

ProcessorResult NavigationProcessor::authoritative_predict_to(Timestamp stamp)
{
  if (!initialized_) {
    return make_status(ProcessorStatus::Uninitialized);
  }
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(stamp, predicted, dt)) {
    return *early;
  }
  ProcessorResult r = make_status(ProcessorStatus::Accepted);
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  return r;
}

bool NavigationProcessor::is_payload_valid_for_selection(
  const TimestampedNavigationMeasurement & m) const
{
  return validate_payload_before_predict(m);
}

bool NavigationProcessor::is_frequency_eligible(
  NavigationMeasurementType t, Timestamp stamp) const
{
  return scheduler(t).is_eligible(stamp);
}

std::optional<ProcessorResult> NavigationProcessor::ensure_time(
  Timestamp stamp, bool & predicted, double & dt_out)
{
  predicted = false;
  dt_out = 0.0;
  if (!timestamp_in_domain(stamp)) {
    ++diag_.invalid;
    return make_status(ProcessorStatus::InvalidInput);
  }
  if (stamp < t_filter_) {
    ++diag_.late;
    return make_status(ProcessorStatus::Late);
  }
  if (stamp == t_filter_) {
    return std::nullopt;
  }
  double dt = 0.0;
  if (!timestamp_delta_seconds(stamp, t_filter_, dt)) {
    ++diag_.invalid;
    return make_status(ProcessorStatus::InvalidInput);
  }
  if (!filter_.predict(dt)) {
    ++diag_.failed_predictions;
    return make_status(ProcessorStatus::PredictionFailure);
  }
  t_filter_ = stamp;
  predicted = true;
  dt_out = dt;
  note_predict_success(dt);
  return std::nullopt;
}

bool NavigationProcessor::validate_payload_before_predict(
  const TimestampedNavigationMeasurement & m) const
{
  return std::visit(
    [](const auto & x) -> bool {
      using T = std::decay_t<decltype(x)>;
      if constexpr (std::is_same_v<T, TimestampedAttitude>) {
        if (!is_finite_vec(x.q_WB)) {
          return false;
        }
        arma::vec::fixed<4> qn;
        if (!quat_normalize(x.q_WB, qn)) {
          return false;
        }
        if (x.R_theta.has_value()) {
          if (!is_finite_mat(*x.R_theta) ||
              !cov_symmetric_pd(*x.R_theta, kCovSymmetryTol, kMeasCovPdTol)) {
            return false;
          }
        }
        return true;
      } else if constexpr (std::is_same_v<T, TimestampedPositionXy>) {
        if (!finite_vec(x.z_xy)) {
          return false;
        }
        if (x.R_xy.has_value() &&
            (!is_finite_mat(*x.R_xy) ||
             !cov_symmetric_pd(*x.R_xy, kCovSymmetryTol, kMeasCovPdTol))) {
          return false;
        }
        return true;
      } else if constexpr (std::is_same_v<T, TimestampedPositionXyz>) {
        if (!finite_vec(x.z_xyz)) {
          return false;
        }
        if (x.R_xyz.has_value() &&
            (!is_finite_mat(*x.R_xyz) ||
             !cov_symmetric_pd(*x.R_xyz, kCovSymmetryTol, kMeasCovPdTol))) {
          return false;
        }
        return true;
      } else if constexpr (std::is_same_v<T, TimestampedAltitude>) {
        if (!std::isfinite(x.altitude)) {
          return false;
        }
        if (x.altitude_variance.has_value()) {
          const double v = *x.altitude_variance;
          if (!std::isfinite(v) || !(v > 0.0)) {
            return false;
          }
        }
        return true;
      } else {
        if (!finite_vec(x.velocity)) {
          return false;
        }
        if (x.R_v.has_value() &&
            (!is_finite_mat(*x.R_v) ||
             !cov_symmetric_pd(*x.R_v, kCovSymmetryTol, kMeasCovPdTol))) {
          return false;
        }
        return true;
      }
    },
    m);
}

ProcessorResult NavigationProcessor::process(
  const TimestampedNavigationMeasurement & measurement)
{
  if (!initialized_) {
    return make_status(ProcessorStatus::Uninitialized);
  }

  const Timestamp stamp = measurement_stamp(measurement);
  const NavigationMeasurementType mtype = measurement_type(measurement);
  note_received(mtype);

  if (stamp < t_filter_) {
    ++diag_.late;
    return make_status(ProcessorStatus::Late);
  }

  if (has_input_watermark_ && stamp < t_input_watermark_) {
    ++diag_.chronological_violations;
    return make_status(ProcessorStatus::ChronologicalViolation);
  }

  // Disabled aiding: no schedule consumption, no prediction.
  if (mtype == NavigationMeasurementType::VelocityWorld &&
      !config_.measurements.Velocity_aiding_enable)
  {
    ++diag_.disabled_velocity;
    t_input_watermark_ = std::max(t_input_watermark_, stamp);
    return make_status(ProcessorStatus::VelocityAidingDisabled);
  }

  // Invalid payload before selection: do not consume schedule opportunity.
  if (!validate_payload_before_predict(measurement)) {
    ++diag_.invalid;
    return make_status(ProcessorStatus::InvalidInput);
  }

  MeasurementScheduler & sched = scheduler_mutable(mtype);
  if (!sched.is_eligible(stamp)) {
    note_rate_limited(mtype);
    t_input_watermark_ = std::max(t_input_watermark_, stamp);
    return make_status(ProcessorStatus::FrequencyLimited);
  }

  // Consume scheduling opportunity for this selected attempt (including
  // subsequent NIS rejection or correction failure). Prediction failure after
  // select also leaves the schedule advanced (A2a.6b1 policy preserved).
  sched.select(stamp);
  note_selected(mtype);

  switch (mtype) {
    case NavigationMeasurementType::Attitude:
      return process_attitude(std::get<TimestampedAttitude>(measurement));
    case NavigationMeasurementType::PositionXy:
      return process_pos_xy(std::get<TimestampedPositionXy>(measurement));
    case NavigationMeasurementType::PositionXyz:
      return process_pos_xyz(std::get<TimestampedPositionXyz>(measurement));
    case NavigationMeasurementType::Altitude:
      return process_altitude(std::get<TimestampedAltitude>(measurement));
    case NavigationMeasurementType::VelocityWorld:
      return process_velocity(std::get<TimestampedVelocityWorld>(measurement));
  }
  ++diag_.invalid;
  return make_status(ProcessorStatus::InvalidInput);
}

ProcessorResult NavigationProcessor::process_attitude(const TimestampedAttitude & m)
{
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(m.stamp, predicted, dt)) {
    return *early;
  }
  const bool same = !predicted;

  arma::mat::fixed<3, 3> R =
    m.R_theta.has_value() ? *m.R_theta : config_.default_attitude_R_theta();

  ProcessorResult r;
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  const auto mur =
    filter_.update_attitude(m.q_WB, R, config_.gating.attitude);
  finish_correction(r, mur, NavigationMeasurementType::Attitude, same);
  t_input_watermark_ = std::max(t_input_watermark_, m.stamp);
  return r;
}

ProcessorResult NavigationProcessor::process_pos_xy(const TimestampedPositionXy & m)
{
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(m.stamp, predicted, dt)) {
    return *early;
  }
  const bool same = !predicted;
  arma::mat::fixed<2, 2> R =
    m.R_xy.has_value() ? *m.R_xy : config_.default_position_R_xy();
  ProcessorResult r;
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  const auto mur =
    filter_.update_position_xy(m.z_xy, R, config_.gating.position_xy);
  finish_correction(r, mur, NavigationMeasurementType::PositionXy, same);
  t_input_watermark_ = std::max(t_input_watermark_, m.stamp);
  return r;
}

ProcessorResult NavigationProcessor::process_pos_xyz(
  const TimestampedPositionXyz & m)
{
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(m.stamp, predicted, dt)) {
    return *early;
  }
  const bool same = !predicted;
  arma::mat::fixed<3, 3> R =
    m.R_xyz.has_value() ? *m.R_xyz : config_.default_position_R_xyz();
  ProcessorResult r;
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  const auto mur =
    filter_.update_position_xyz(m.z_xyz, R, config_.gating.position_xyz);
  finish_correction(r, mur, NavigationMeasurementType::PositionXyz, same);
  t_input_watermark_ = std::max(t_input_watermark_, m.stamp);
  return r;
}

ProcessorResult NavigationProcessor::process_altitude(const TimestampedAltitude & m)
{
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(m.stamp, predicted, dt)) {
    return *early;
  }
  const bool same = !predicted;
  const double var = m.altitude_variance.has_value()
                       ? *m.altitude_variance
                       : config_.default_altitude_variance();
  ProcessorResult r;
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  const auto mur =
    filter_.update_altitude(m.altitude, var, config_.gating.altitude);
  finish_correction(r, mur, NavigationMeasurementType::Altitude, same);
  t_input_watermark_ = std::max(t_input_watermark_, m.stamp);
  return r;
}

ProcessorResult NavigationProcessor::process_velocity(
  const TimestampedVelocityWorld & m)
{
  bool predicted = false;
  double dt = 0.0;
  if (auto early = ensure_time(m.stamp, predicted, dt)) {
    return *early;
  }
  const bool same = !predicted;
  arma::mat::fixed<3, 3> R =
    m.R_v.has_value() ? *m.R_v : config_.default_velocity_R_v();
  ProcessorResult r;
  r.predicted = predicted;
  r.predict_dt_seconds = dt;
  const auto mur =
    filter_.update_velocity_world(m.velocity, R, config_.gating.velocity_world);
  finish_correction(r, mur, NavigationMeasurementType::VelocityWorld, same);
  t_input_watermark_ = std::max(t_input_watermark_, m.stamp);
  return r;
}

}  // namespace nam
