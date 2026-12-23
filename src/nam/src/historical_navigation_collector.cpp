#include "historical_navigation_collector.hpp"

#include "navigation_filter.hpp"
#include "quaternion_math.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>
#include <vector>

namespace nam
{

namespace
{

bool cov_symmetric_pd(const arma::mat & R, double sym_tol, double pd_tol)
{
  if (R.n_rows != R.n_cols || R.n_rows == 0) {
    return false;
  }
  if (!is_finite_mat(R)) {
    return false;
  }
  if (arma::abs(R - R.t()).max() > sym_tol) {
    return false;
  }
  arma::vec eigval;
  if (!arma::eig_sym(eigval, R)) {
    return false;
  }
  return eigval.min() > pd_tol;
}

bool validate_attitude_payload(const TimestampedAttitude & x)
{
  if (!timestamp_in_domain(x.stamp) || !is_finite_vec(x.q_WB)) {
    return false;
  }
  arma::vec::fixed<4> qn;
  if (!quat_normalize(x.q_WB, qn)) {
    return false;
  }
  if (x.R_theta.has_value()) {
    if (!is_finite_mat(*x.R_theta) ||
        !cov_symmetric_pd(*x.R_theta, kCovSymmetryTol, kMeasCovPdTol))
    {
      return false;
    }
  }
  return true;
}

bool validate_xy_payload(const TimestampedPositionXy & x)
{
  if (!timestamp_in_domain(x.stamp) || !is_finite_vec(x.z_xy)) {
    return false;
  }
  if (x.R_xy.has_value()) {
    if (!is_finite_mat(*x.R_xy) ||
        !cov_symmetric_pd(*x.R_xy, kCovSymmetryTol, kMeasCovPdTol))
    {
      return false;
    }
  }
  return true;
}

bool validate_xyz_payload(const TimestampedPositionXyz & x)
{
  if (!timestamp_in_domain(x.stamp) || !is_finite_vec(x.z_xyz)) {
    return false;
  }
  if (x.R_xyz.has_value()) {
    if (!is_finite_mat(*x.R_xyz) ||
        !cov_symmetric_pd(*x.R_xyz, kCovSymmetryTol, kMeasCovPdTol))
    {
      return false;
    }
  }
  return true;
}

bool validate_altitude_payload(const TimestampedAltitude & x)
{
  if (!timestamp_in_domain(x.stamp) || !std::isfinite(x.altitude)) {
    return false;
  }
  if (x.altitude_variance.has_value()) {
    const double v = *x.altitude_variance;
    if (!std::isfinite(v) || !(v > 0.0)) {
      return false;
    }
  }
  return true;
}

bool validate_velocity_payload(const TimestampedVelocityWorld & x)
{
  if (!timestamp_in_domain(x.stamp) || !is_finite_vec(x.velocity)) {
    return false;
  }
  if (x.R_v.has_value()) {
    if (!is_finite_mat(*x.R_v) ||
        !cov_symmetric_pd(*x.R_v, kCovSymmetryTol, kMeasCovPdTol))
    {
      return false;
    }
  }
  return true;
}

Timestamp window_ns_from_seconds(double window_s)
{
  return static_cast<Timestamp>(std::llround(window_s * 1.0e9));
}

template <typename Obs>
bool identity_present(
  const std::deque<Obs> & store, const MeasurementIdentity & id)
{
  for (const auto & o : store) {
    if (o.identity == id) {
      return true;
    }
  }
  return false;
}

template <typename Obs>
void prune_older_than(
  std::deque<Obs> & store,
  Timestamp cutoff_exclusive,
  HistoricalStreamDiagnostics & diag)
{
  while (!store.empty() && store.front().stamp < cutoff_exclusive) {
    store.pop_front();
    ++diag.time_evictions;
  }
}

template <typename Obs>
std::vector<Obs> to_vector(const std::deque<Obs> & store)
{
  return std::vector<Obs>(store.begin(), store.end());
}

}  // namespace

bool HistoricalNavigationCollectorConfig::is_valid() const
{
  if (!attitude.is_valid() || !position.is_valid()) {
    return false;
  }
  if (attitude_max_samples == 0 || position_max_samples == 0) {
    return false;
  }
  if (attitude_max_samples < attitude.min_samples) {
    return false;
  }
  if (position_max_samples < position.min_samples) {
    return false;
  }
  return true;
}

HistoricalNavigationCollector::HistoricalNavigationCollector(
  const HistoricalNavigationCollectorConfig & config)
: config_(config)
{
}

void HistoricalNavigationCollector::refresh_stream_span(
  HistoricalStreamDiagnostics & d, bool empty, Timestamp oldest,
  Timestamp newest) const
{
  d.retained = 0;
  d.has_span = false;
  d.retained_span_s = 0.0;
  d.oldest_stamp = 0;
  d.newest_stamp = 0;
  if (empty) {
    return;
  }
  d.oldest_stamp = oldest;
  d.newest_stamp = newest;
  double span = 0.0;
  if (timestamp_delta_seconds(newest, oldest, span)) {
    d.has_span = true;
    d.retained_span_s = span;
  }
}

void HistoricalNavigationCollector::note_collection_reference(Timestamp stamp)
{
  if (!has_collection_reference_ || stamp > collection_reference_) {
    collection_reference_ = stamp;
    has_collection_reference_ = true;
  }
}

void HistoricalNavigationCollector::prune_all_to_reference()
{
  if (!has_collection_reference_) {
    return;
  }
  const Timestamp att_w = window_ns_from_seconds(config_.attitude.window_s);
  const Timestamp pos_w = window_ns_from_seconds(config_.position.window_s);

  Timestamp att_cut = kTimestampMin;
  if (collection_reference_ >= kTimestampMin + att_w) {
    att_cut = collection_reference_ - att_w;
  }
  Timestamp pos_cut = kTimestampMin;
  if (collection_reference_ >= kTimestampMin + pos_w) {
    pos_cut = collection_reference_ - pos_w;
  }

  // Inclusive oldest boundary: remove strictly older than (t_ref - W).
  prune_older_than(attitude_, att_cut, diag_att_);
  prune_older_than(xyz_, pos_cut, diag_xyz_);
  prune_older_than(xy_, pos_cut, diag_xy_);
  prune_older_than(altitude_, pos_cut, diag_alt_);

  diag_att_.retained = attitude_.size();
  diag_xyz_.retained = xyz_.size();
  diag_xy_.retained = xy_.size();
  diag_alt_.retained = altitude_.size();
  diag_att_.max_retained = std::max(diag_att_.max_retained, attitude_.size());
  diag_xyz_.max_retained = std::max(diag_xyz_.max_retained, xyz_.size());
  diag_xy_.max_retained = std::max(diag_xy_.max_retained, xy_.size());
  diag_alt_.max_retained = std::max(diag_alt_.max_retained, altitude_.size());

  if (!attitude_.empty()) {
    refresh_stream_span(
      diag_att_, false, attitude_.front().stamp, attitude_.back().stamp);
    diag_att_.retained = attitude_.size();
  } else {
    refresh_stream_span(diag_att_, true, 0, 0);
  }
  if (!xyz_.empty()) {
    refresh_stream_span(diag_xyz_, false, xyz_.front().stamp, xyz_.back().stamp);
    diag_xyz_.retained = xyz_.size();
  } else {
    refresh_stream_span(diag_xyz_, true, 0, 0);
  }
  if (!xy_.empty()) {
    refresh_stream_span(diag_xy_, false, xy_.front().stamp, xy_.back().stamp);
    diag_xy_.retained = xy_.size();
  } else {
    refresh_stream_span(diag_xy_, true, 0, 0);
  }
  if (!altitude_.empty()) {
    refresh_stream_span(
      diag_alt_, false, altitude_.front().stamp, altitude_.back().stamp);
    diag_alt_.retained = altitude_.size();
  } else {
    refresh_stream_span(diag_alt_, true, 0, 0);
  }
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_attitude(
  const TimestampedAttitude & obs)
{
  ++diag_att_.received;
  if (!validate_attitude_payload(obs)) {
    ++diag_att_.invalid;
    return CollectorAdmitStatus::InvalidInput;
  }
  if (has_last_input_ && obs.stamp < last_input_stamp_) {
    ++diag_att_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }
  if (has_attitude_source_ && obs.identity.source_id != attitude_source_) {
    ++diag_att_.source_conflict;
    return CollectorAdmitStatus::SourceConflict;
  }
  if (identity_present(attitude_, obs.identity)) {
    ++diag_att_.duplicate_identity;
    return CollectorAdmitStatus::DuplicateIdentity;
  }
  if (!attitude_.empty() && obs.stamp == attitude_.back().stamp) {
    ++diag_att_.same_timestamp;
    return CollectorAdmitStatus::SameTimestamp;
  }
  if (!attitude_.empty() && obs.stamp < attitude_.back().stamp) {
    ++diag_att_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }

  if (!has_attitude_source_) {
    has_attitude_source_ = true;
    attitude_source_ = obs.identity.source_id;
  }

  note_collection_reference(obs.stamp);
  prune_all_to_reference();

  while (attitude_.size() >= config_.attitude_max_samples) {
    attitude_.pop_front();
    ++diag_att_.capacity_evictions;
  }
  attitude_.push_back(obs);
  ++diag_att_.admitted;
  last_input_stamp_ = obs.stamp;
  has_last_input_ = true;
  prune_all_to_reference();
  return CollectorAdmitStatus::Admitted;
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_xyz(
  const TimestampedPositionXyz & obs)
{
  ++diag_xyz_.received;
  if (!validate_xyz_payload(obs)) {
    ++diag_xyz_.invalid;
    return CollectorAdmitStatus::InvalidInput;
  }
  if (has_last_input_ && obs.stamp < last_input_stamp_) {
    ++diag_xyz_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }
  if (has_xyz_source_ && obs.identity.source_id != xyz_source_) {
    ++diag_xyz_.source_conflict;
    return CollectorAdmitStatus::SourceConflict;
  }
  if (identity_present(xyz_, obs.identity)) {
    ++diag_xyz_.duplicate_identity;
    return CollectorAdmitStatus::DuplicateIdentity;
  }
  if (!xyz_.empty() && obs.stamp == xyz_.back().stamp) {
    ++diag_xyz_.same_timestamp;
    return CollectorAdmitStatus::SameTimestamp;
  }
  if (!xyz_.empty() && obs.stamp < xyz_.back().stamp) {
    ++diag_xyz_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }

  if (!has_xyz_source_) {
    has_xyz_source_ = true;
    xyz_source_ = obs.identity.source_id;
  }

  note_collection_reference(obs.stamp);
  prune_all_to_reference();
  while (xyz_.size() >= config_.position_max_samples) {
    xyz_.pop_front();
    ++diag_xyz_.capacity_evictions;
  }
  xyz_.push_back(obs);
  ++diag_xyz_.admitted;
  last_input_stamp_ = obs.stamp;
  has_last_input_ = true;
  prune_all_to_reference();
  return CollectorAdmitStatus::Admitted;
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_xy(
  const TimestampedPositionXy & obs)
{
  ++diag_xy_.received;
  if (!validate_xy_payload(obs)) {
    ++diag_xy_.invalid;
    return CollectorAdmitStatus::InvalidInput;
  }
  if (has_last_input_ && obs.stamp < last_input_stamp_) {
    ++diag_xy_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }
  if (has_xy_source_ && obs.identity.source_id != xy_source_) {
    ++diag_xy_.source_conflict;
    return CollectorAdmitStatus::SourceConflict;
  }
  if (identity_present(xy_, obs.identity)) {
    ++diag_xy_.duplicate_identity;
    return CollectorAdmitStatus::DuplicateIdentity;
  }
  if (!xy_.empty() && obs.stamp == xy_.back().stamp) {
    ++diag_xy_.same_timestamp;
    return CollectorAdmitStatus::SameTimestamp;
  }
  if (!xy_.empty() && obs.stamp < xy_.back().stamp) {
    ++diag_xy_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }

  if (!has_xy_source_) {
    has_xy_source_ = true;
    xy_source_ = obs.identity.source_id;
  }

  note_collection_reference(obs.stamp);
  prune_all_to_reference();
  while (xy_.size() >= config_.position_max_samples) {
    xy_.pop_front();
    ++diag_xy_.capacity_evictions;
  }
  xy_.push_back(obs);
  ++diag_xy_.admitted;
  last_input_stamp_ = obs.stamp;
  has_last_input_ = true;
  prune_all_to_reference();
  return CollectorAdmitStatus::Admitted;
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_altitude(
  const TimestampedAltitude & obs)
{
  ++diag_alt_.received;
  if (!validate_altitude_payload(obs)) {
    ++diag_alt_.invalid;
    return CollectorAdmitStatus::InvalidInput;
  }
  if (has_last_input_ && obs.stamp < last_input_stamp_) {
    ++diag_alt_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }
  if (has_altitude_source_ && obs.identity.source_id != altitude_source_) {
    ++diag_alt_.source_conflict;
    return CollectorAdmitStatus::SourceConflict;
  }
  if (identity_present(altitude_, obs.identity)) {
    ++diag_alt_.duplicate_identity;
    return CollectorAdmitStatus::DuplicateIdentity;
  }
  if (!altitude_.empty() && obs.stamp == altitude_.back().stamp) {
    ++diag_alt_.same_timestamp;
    return CollectorAdmitStatus::SameTimestamp;
  }
  if (!altitude_.empty() && obs.stamp < altitude_.back().stamp) {
    ++diag_alt_.chronological_violation;
    return CollectorAdmitStatus::ChronologicalViolation;
  }

  if (!has_altitude_source_) {
    has_altitude_source_ = true;
    altitude_source_ = obs.identity.source_id;
  }

  note_collection_reference(obs.stamp);
  prune_all_to_reference();
  while (altitude_.size() >= config_.position_max_samples) {
    altitude_.pop_front();
    ++diag_alt_.capacity_evictions;
  }
  altitude_.push_back(obs);
  ++diag_alt_.admitted;
  last_input_stamp_ = obs.stamp;
  has_last_input_ = true;
  prune_all_to_reference();
  return CollectorAdmitStatus::Admitted;
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_velocity(
  const TimestampedVelocityWorld & obs)
{
  ++velocity_received_;
  if (!config_.velocity_aiding_enable) {
    ++velocity_ignored_;
    // Chronological contract without retaining or advancing collection ref.
    if (has_last_input_ && obs.stamp < last_input_stamp_) {
      return CollectorAdmitStatus::ChronologicalViolation;
    }
    last_input_stamp_ = obs.stamp;
    has_last_input_ = true;
    return CollectorAdmitStatus::VelocityIgnored;
  }
  if (!validate_velocity_payload(obs)) {
    ++velocity_invalid_;
    return CollectorAdmitStatus::InvalidInput;
  }
  if (has_last_input_ && obs.stamp < last_input_stamp_) {
    return CollectorAdmitStatus::ChronologicalViolation;
  }
  if (has_velocity_source_ && obs.identity.source_id != velocity_source_) {
    return CollectorAdmitStatus::SourceConflict;
  }
  if (!has_velocity_source_) {
    has_velocity_source_ = true;
    velocity_source_ = obs.identity.source_id;
  }

  note_collection_reference(obs.stamp);
  prune_all_to_reference();
  latest_velocity_ = obs;
  ++velocity_retained_updates_;
  last_input_stamp_ = obs.stamp;
  has_last_input_ = true;
  return CollectorAdmitStatus::Admitted;
}

CollectorAdmitStatus HistoricalNavigationCollector::admit(
  const TimestampedNavigationMeasurement & observation)
{
  return std::visit(
    [this](const auto & x) -> CollectorAdmitStatus {
      using T = std::decay_t<decltype(x)>;
      if constexpr (std::is_same_v<T, TimestampedAttitude>) {
        return admit_attitude(x);
      } else if constexpr (std::is_same_v<T, TimestampedPositionXyz>) {
        return admit_xyz(x);
      } else if constexpr (std::is_same_v<T, TimestampedPositionXy>) {
        return admit_xy(x);
      } else if constexpr (std::is_same_v<T, TimestampedAltitude>) {
        return admit_altitude(x);
      } else {
        return admit_velocity(x);
      }
    },
    observation);
}

CollectorAdmitStatus HistoricalNavigationCollector::admit_batch(
  const std::vector<TimestampedNavigationMeasurement> & batch)
{
  CollectorAdmitStatus first_issue = CollectorAdmitStatus::Admitted;
  bool saw_issue = false;
  for (const auto & m : batch) {
    const auto st = admit(m);
    if (st != CollectorAdmitStatus::Admitted &&
        st != CollectorAdmitStatus::VelocityIgnored)
    {
      if (!saw_issue) {
        first_issue = st;
        saw_issue = true;
      }
    }
  }
  return saw_issue ? first_issue : CollectorAdmitStatus::Admitted;
}

bool HistoricalNavigationCollector::advance_collection_frontier(Timestamp stamp)
{
  if (!timestamp_in_domain(stamp)) {
    return false;
  }
  if (has_collection_reference_ && stamp < collection_reference_) {
    return false;
  }
  collection_reference_ = stamp;
  has_collection_reference_ = true;
  ++frontier_advances_;
  prune_all_to_reference();
  return true;
}

HistoricalReadinessResult HistoricalNavigationCollector::evaluate_readiness(
  Timestamp candidate,
  PositionInitializationPath position_path,
  Timestamp finalized_frontier) const
{
  HistoricalReadinessResult out;
  out.candidate = candidate;
  out.position_path = position_path;
  out.finalized_frontier = finalized_frontier;
  out.has_collection_reference = has_collection_reference_;
  out.collection_reference = collection_reference_;

  if (!attitude_.empty()) {
    out.latest_attitude = attitude_.back();
  }
  if (!xyz_.empty()) {
    out.latest_position_xyz = xyz_.back();
  }
  if (!xy_.empty()) {
    out.latest_position_xy = xy_.back();
  }
  if (!altitude_.empty()) {
    out.latest_altitude = altitude_.back();
  }
  if (latest_velocity_.has_value()) {
    out.latest_velocity = latest_velocity_;
  }

  if (!timestamp_in_domain(candidate) || !timestamp_in_domain(finalized_frontier) ||
      position_path == PositionInitializationPath::None)
  {
    out.status = HistoricalReadinessStatus::InvalidRequest;
    return out;
  }
  if (!has_collection_reference_) {
    out.status = HistoricalReadinessStatus::UnsupportedCandidateEpoch;
    return out;
  }
  // Narrow supported domain: current collection reference only, and not newer
  // than the trusted finalized frontier from the async buffer.
  if (candidate != collection_reference_ || candidate > finalized_frontier) {
    out.status = HistoricalReadinessStatus::UnsupportedCandidateEpoch;
    return out;
  }

  out.attitude = estimate_historical_attitude(
    to_vector(attitude_), candidate, config_.attitude);

  bool translation_ok = false;
  if (position_path == PositionInitializationPath::Xyz) {
    out.position_xyz = estimate_historical_position_xyz(
      to_vector(xyz_), candidate, config_.position);
    translation_ok = out.position_xyz.ok();
  } else if (position_path == PositionInitializationPath::XyAltitude) {
    out.split_position = estimate_historical_position_xy_altitude(
      to_vector(xy_), to_vector(altitude_), candidate, config_.position);
    translation_ok = out.split_position.complete_ok();
    if (translation_ok) {
      out.has_assembled_translation =
        out.split_position.try_assemble_complete(out.assembled_translation);
      translation_ok = out.has_assembled_translation;
    }
  } else {
    out.status = HistoricalReadinessStatus::InvalidRequest;
    return out;
  }

  const bool att_ok = out.attitude.ok();
  if (att_ok && translation_ok) {
    out.status = HistoricalReadinessStatus::Ready;
    return out;
  }

  // Prefer InsufficientHistory when any required kernel reports readiness-style
  // failure; otherwise KernelFailure (geometry / numerical / invalid).
  auto is_insuff = [](HistoricalAttitudeStatus s) {
    return s == HistoricalAttitudeStatus::InsufficientSamples ||
           s == HistoricalAttitudeStatus::InsufficientSpan ||
           s == HistoricalAttitudeStatus::StaleHistory;
  };
  auto is_insuff_p = [](HistoricalPositionStatus s) {
    return s == HistoricalPositionStatus::InsufficientSamples ||
           s == HistoricalPositionStatus::InsufficientSpan ||
           s == HistoricalPositionStatus::StaleHistory;
  };

  if (!att_ok && is_insuff(out.attitude.status)) {
    out.status = HistoricalReadinessStatus::InsufficientHistory;
    return out;
  }
  if (position_path == PositionInitializationPath::Xyz) {
    if (!out.position_xyz.ok() && is_insuff_p(out.position_xyz.status)) {
      out.status = HistoricalReadinessStatus::InsufficientHistory;
      return out;
    }
  } else {
    const bool h_ok = out.split_position.horizontal.ok();
    const bool v_ok = out.split_position.vertical.ok();
    if ((!h_ok && is_insuff_p(out.split_position.horizontal.status)) ||
        (!v_ok && is_insuff_p(out.split_position.vertical.status)))
    {
      out.status = HistoricalReadinessStatus::InsufficientHistory;
      return out;
    }
  }
  out.status = HistoricalReadinessStatus::KernelFailure;
  return out;
}

void HistoricalNavigationCollector::clear()
{
  attitude_.clear();
  xyz_.clear();
  xy_.clear();
  altitude_.clear();
  latest_velocity_.reset();
  has_last_input_ = false;
  last_input_stamp_ = 0;
  has_collection_reference_ = false;
  collection_reference_ = 0;
  has_attitude_source_ = false;
  has_xyz_source_ = false;
  has_xy_source_ = false;
  has_altitude_source_ = false;
  has_velocity_source_ = false;
  diag_att_ = {};
  diag_xyz_ = {};
  diag_xy_ = {};
  diag_alt_ = {};
  velocity_received_ = 0;
  velocity_retained_updates_ = 0;
  velocity_ignored_ = 0;
  velocity_invalid_ = 0;
  frontier_advances_ = 0;
}

HistoricalCollectionDiagnostics HistoricalNavigationCollector::diagnostics() const
{
  HistoricalCollectionDiagnostics d;
  d.attitude = diag_att_;
  d.position_xyz = diag_xyz_;
  d.position_xy = diag_xy_;
  d.altitude = diag_alt_;
  d.attitude.retained = attitude_.size();
  d.position_xyz.retained = xyz_.size();
  d.position_xy.retained = xy_.size();
  d.altitude.retained = altitude_.size();
  d.velocity_received = velocity_received_;
  d.velocity_retained_updates = velocity_retained_updates_;
  d.velocity_ignored = velocity_ignored_;
  d.velocity_invalid = velocity_invalid_;
  d.has_collection_reference = has_collection_reference_;
  d.collection_reference = collection_reference_;
  d.frontier_advances = frontier_advances_;
  return d;
}

}  // namespace nam
