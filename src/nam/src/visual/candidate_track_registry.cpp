#include "visual/candidate_track_registry.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <utility>

namespace nam
{
namespace visual
{

namespace
{

// Applies an accepted optical-flow result to a candidate or mapped track and
// returns the observation to append to its history.
template<typename Track>
CandidateObservation apply_accepted_result(
  Track & t,
  const FeatureTrackingResult & f,
  Timestamp current_stamp,
  std::uint64_t calibration_generation)
{
  t.u_prev = t.u;
  t.v_prev = t.v;
  t.u = f.u_curr;
  t.v = f.v_curr;
  t.latest_stamp = current_stamp;
  t.calibration_generation = calibration_generation;
  ++t.age_frames;
  ++t.successful_observations;
  CandidateObservation obs;
  obs.acquisition_stamp = current_stamp;
  obs.u = f.u_curr;
  obs.v = f.v_curr;
  obs.calibration_generation = calibration_generation;
  obs.forward_backward_error = f.forward_backward_error;
  return obs;
}

}  // namespace

CandidateTrackRegistry::CandidateTrackRegistry(
  const FeatureManagementConfig & config)
: config_(config)
{
}

void CandidateTrackRegistry::set_config(const FeatureManagementConfig & config)
{
  config_ = config;
  enforce_lost_capacity();
}

RegistryDiagnostics CandidateTrackRegistry::diagnostics() const
{
  RegistryDiagnostics d;
  d.next_track_id = next_id_;
  d.total_born = total_born_;
  d.total_retired = total_retired_;
  d.retired_this_frame = retired_this_frame_;
  d.tracked_success = tracked_success_this_frame_;
  for (const auto & kv : active_) {
    if (kv.second.state == CandidateTrackState::NewlyDetected) {
      ++d.newly_detected_count;
    } else if (kv.second.state == CandidateTrackState::ActiveCandidate) {
      ++d.active_count;
    }
    d.history_occupancy_sum += kv.second.history.size();
  }
  d.active_mapped_count = active_mapped_count();
  d.lost_mapped_count = lost_mapped_count();
  d.mapped_tracked_success = mapped_tracked_success_this_frame_;
  d.mapped_lost_this_frame = mapped_lost_this_frame_;
  d.total_mapped_retired = total_mapped_retired_;
  return d;
}

std::vector<const CandidateTrack *> CandidateTrackRegistry::active_tracks() const
{
  std::vector<const CandidateTrack *> out;
  out.reserve(active_.size());
  for (const auto & kv : active_) {
    out.push_back(&kv.second);
  }
  std::sort(out.begin(), out.end(),
    [](const CandidateTrack * a, const CandidateTrack * b) {
      return a->id < b->id;
    });
  return out;
}

std::vector<cv::Point2f> CandidateTrackRegistry::active_pixel_positions() const
{
  std::vector<cv::Point2f> out;
  out.reserve(active_.size());
  for (const auto & kv : active_) {
    out.emplace_back(
      static_cast<float>(kv.second.u), static_cast<float>(kv.second.v));
  }
  return out;
}

std::vector<SuppliedFeature> CandidateTrackRegistry::tracking_batch() const
{
  std::vector<SuppliedFeature> out;
  for (const auto & kv : active_) {
    if (kv.second.state != CandidateTrackState::ActiveCandidate) {
      continue;
    }
    out.push_back(SuppliedFeature{kv.second.id, kv.second.u, kv.second.v});
  }
  for (const auto & kv : mapped_) {
    if (kv.second.state != MappedTrackState::ActiveMapped) {
      continue;
    }
    out.push_back(SuppliedFeature{kv.second.id, kv.second.u, kv.second.v});
  }
  std::sort(out.begin(), out.end(),
    [](const SuppliedFeature & a, const SuppliedFeature & b) {
      return a.id < b.id;
    });
  return out;
}

void CandidateTrackRegistry::promote_new_tracks()
{
  for (auto & kv : active_) {
    if (kv.second.state == CandidateTrackState::NewlyDetected) {
      kv.second.state = CandidateTrackState::ActiveCandidate;
    }
  }
}

void CandidateTrackRegistry::append_observation(
  std::deque<CandidateObservation> & history,
  const CandidateObservation & obs) const
{
  const int cap = config_.Feature_history_max_observations;
  if (cap <= 0) {
    return;
  }
  if (static_cast<int>(history.size()) >= cap && !history.empty()) {
    // Preserve birth (front); drop oldest intermediate (second).
    if (history.size() >= 2) {
      history.erase(std::next(history.begin()));
    } else {
      history.pop_front();
    }
  }
  // Reject duplicate stamp for same track.
  if (!history.empty() &&
      history.back().acquisition_stamp == obs.acquisition_stamp)
  {
    return;
  }
  history.push_back(obs);
}

void CandidateTrackRegistry::retire(
  TrackId id, TrackingRejectionReason reason)
{
  auto it = active_.find(id);
  if (it == active_.end()) {
    return;
  }
  it->second.state = CandidateTrackState::Retired;
  it->second.last_reject = reason;
  active_.erase(it);
  ++total_retired_;
  ++retired_this_frame_;
}

void CandidateTrackRegistry::apply_tracking_results(
  const TrackingBatchResult & batch,
  Timestamp current_stamp,
  std::uint64_t calibration_generation)
{
  retired_this_frame_ = 0;
  tracked_success_this_frame_ = 0;
  mapped_tracked_success_this_frame_ = 0;
  mapped_lost_this_frame_ = 0;
  std::vector<TrackId> to_retire;
  std::vector<std::pair<TrackId, TrackingRejectionReason>> to_lose;
  for (const auto & f : batch.features) {
    auto it = active_.find(f.id);
    if (it != active_.end()) {
      CandidateTrack & t = it->second;
      if (!f.accepted()) {
        to_retire.push_back(f.id);
        t.last_reject = f.reason;
        continue;
      }
      append_observation(
        t.history,
        apply_accepted_result(t, f, current_stamp, calibration_generation));
      ++tracked_success_this_frame_;
      continue;
    }
    auto mit = mapped_.find(f.id);
    if (mit == mapped_.end() ||
        mit->second.state != MappedTrackState::ActiveMapped)
    {
      continue;
    }
    MappedTrack & m = mit->second;
    if (!f.accepted()) {
      to_lose.emplace_back(f.id, f.reason);
      continue;
    }
    append_observation(
      m.history,
      apply_accepted_result(m, f, current_stamp, calibration_generation));
    m.last_reject = TrackingRejectionReason::Accepted;
    ++mapped_tracked_success_this_frame_;
  }
  for (TrackId id : to_retire) {
    auto it = active_.find(id);
    const auto reason = (it != active_.end())
                          ? it->second.last_reject
                          : TrackingRejectionReason::ForwardTrackingFailed;
    retire(id, reason);
  }
  for (const auto & lost : to_lose) {
    mark_mapped_lost(lost.first, lost.second);
  }
}

std::vector<TrackId> CandidateTrackRegistry::admit_detections(
  const std::vector<DetectedFeature> & detections,
  Timestamp stamp,
  std::uint64_t calibration_generation,
  const std::string & optical_frame)
{
  std::vector<TrackId> ids;
  for (const auto & d : detections) {
    if (static_cast<int>(active_.size()) >= config_.Feature_max_active_tracks) {
      break;
    }
    CandidateTrack t;
    t.id = next_id_++;
    t.state = CandidateTrackState::NewlyDetected;
    t.first_stamp = stamp;
    t.latest_stamp = stamp;
    t.u = d.u;
    t.v = d.v;
    t.u_prev = d.u;
    t.v_prev = d.v;
    t.age_frames = 0;
    t.successful_observations = 1;
    t.calibration_generation = calibration_generation;
    t.optical_frame = optical_frame;
    CandidateObservation obs;
    obs.acquisition_stamp = stamp;
    obs.u = d.u;
    obs.v = d.v;
    obs.calibration_generation = calibration_generation;
    append_observation(t.history, obs);
    ids.push_back(t.id);
    active_.emplace(t.id, std::move(t));
    ++total_born_;
  }
  return ids;
}

bool CandidateTrackRegistry::needs_replenishment() const
{
  return static_cast<int>(active_.size()) < config_.Feature_replenishment_threshold;
}

int CandidateTrackRegistry::replenishment_slots() const
{
  const int room =
    config_.Feature_max_active_tracks - static_cast<int>(active_.size());
  if (room <= 0) {
    return 0;
  }
  if (!needs_replenishment()) {
    // Still allow mild fill toward target if under target.
    if (static_cast<int>(active_.size()) >= config_.Feature_target_active_tracks) {
      return 0;
    }
  }
  const int toward_target =
    config_.Feature_target_active_tracks - static_cast<int>(active_.size());
  return std::max(0, std::min({room, toward_target, config_.Feature_max_new_per_frame}));
}

void CandidateTrackRegistry::clear()
{
  total_retired_ += active_.size();
  active_.clear();
  total_mapped_retired_ += mapped_.size();
  mapped_.clear();
  landmark_to_track_.clear();
  retired_this_frame_ = 0;
  tracked_success_this_frame_ = 0;
  mapped_tracked_success_this_frame_ = 0;
  mapped_lost_this_frame_ = 0;
  // Do not reuse IDs within session: next_id_ unchanged.
}

void CandidateTrackRegistry::retire_incompatible(
  std::uint64_t calibration_generation,
  const std::string & optical_frame)
{
  const auto incompatible = [&](const auto & t) {
      return t.calibration_generation != calibration_generation ||
             (!optical_frame.empty() && !t.optical_frame.empty() &&
             t.optical_frame != optical_frame);
    };

  std::vector<TrackId> ids;
  for (const auto & kv : active_) {
    if (incompatible(kv.second)) {
      ids.push_back(kv.first);
    }
  }
  for (TrackId id : ids) {
    retire(id, TrackingRejectionReason::FramePairIncompatible);
  }

  std::vector<TrackId> mapped_ids;
  for (const auto & kv : mapped_) {
    if (incompatible(kv.second)) {
      mapped_ids.push_back(kv.first);
    }
  }
  for (TrackId id : mapped_ids) {
    retire_mapped(id);
  }
}

const CandidateTrack * CandidateTrackRegistry::find(TrackId id) const
{
  auto it = active_.find(id);
  if (it == active_.end()) {
    return nullptr;
  }
  return &it->second;
}

AssociateStatus CandidateTrackRegistry::associate_candidate_to_landmark(
  TrackId track_id,
  LandmarkId landmark_id,
  bool landmark_exists_in_estimator)
{
  if (track_id == 0 || landmark_id == 0) {
    return AssociateStatus::InvalidInput;
  }
  if (mapped_.count(track_id) != 0) {
    return AssociateStatus::AlreadyMapped;
  }
  auto it = active_.find(track_id);
  if (it == active_.end()) {
    return AssociateStatus::UnknownTrack;
  }
  if (!landmark_exists_in_estimator) {
    return AssociateStatus::UnknownLandmark;
  }
  if (landmark_claimed(landmark_id)) {
    return AssociateStatus::LandmarkAlreadyClaimed;
  }
  if (static_cast<int>(active_mapped_count()) >= config_.Feature_max_mapped_tracks) {
    return AssociateStatus::CapacityExceeded;
  }

  CandidateTrack & c = it->second;
  MappedTrack m;
  m.id = c.id;
  m.landmark_id = landmark_id;
  m.state = MappedTrackState::ActiveMapped;
  m.first_stamp = c.first_stamp;
  m.latest_stamp = c.latest_stamp;
  m.u = c.u;
  m.v = c.v;
  m.u_prev = c.u_prev;
  m.v_prev = c.v_prev;
  m.age_frames = c.age_frames;
  m.successful_observations = c.successful_observations;
  m.calibration_generation = c.calibration_generation;
  m.optical_frame = std::move(c.optical_frame);
  m.last_reject = c.last_reject;
  m.history = std::move(c.history);

  active_.erase(it);
  mapped_.emplace(track_id, std::move(m));
  landmark_to_track_.emplace(landmark_id, track_id);
  return AssociateStatus::Ok;
}

bool CandidateTrackRegistry::landmark_claimed(LandmarkId landmark_id) const
{
  return landmark_to_track_.count(landmark_id) != 0;
}

const MappedTrack * CandidateTrackRegistry::find_mapped(TrackId id) const
{
  auto it = mapped_.find(id);
  if (it == mapped_.end()) {
    return nullptr;
  }
  return &it->second;
}

const MappedTrack * CandidateTrackRegistry::find_mapped_by_landmark(
  LandmarkId landmark_id) const
{
  auto it = landmark_to_track_.find(landmark_id);
  if (it == landmark_to_track_.end()) {
    return nullptr;
  }
  return find_mapped(it->second);
}

std::vector<const MappedTrack *> CandidateTrackRegistry::mapped_tracks_in_state(
  MappedTrackState state) const
{
  std::vector<const MappedTrack *> out;
  out.reserve(mapped_.size());
  for (const auto & kv : mapped_) {
    if (kv.second.state == state) {
      out.push_back(&kv.second);
    }
  }
  std::sort(out.begin(), out.end(),
    [](const MappedTrack * a, const MappedTrack * b) {
      return a->id < b->id;
    });
  return out;
}

std::vector<const MappedTrack *> CandidateTrackRegistry::active_mapped_tracks() const
{
  return mapped_tracks_in_state(MappedTrackState::ActiveMapped);
}

std::vector<const MappedTrack *> CandidateTrackRegistry::lost_mapped_tracks() const
{
  return mapped_tracks_in_state(MappedTrackState::LostMapped);
}

std::size_t CandidateTrackRegistry::active_mapped_count() const
{
  return static_cast<std::size_t>(std::count_if(
    mapped_.begin(), mapped_.end(),
    [](const auto & kv) {
      return kv.second.state == MappedTrackState::ActiveMapped;
    }));
}

std::size_t CandidateTrackRegistry::lost_mapped_count() const
{
  return mapped_.size() - active_mapped_count();
}

void CandidateTrackRegistry::mark_mapped_lost(
  TrackId id, TrackingRejectionReason reason)
{
  auto it = mapped_.find(id);
  if (it == mapped_.end() || it->second.state != MappedTrackState::ActiveMapped) {
    return;
  }
  it->second.state = MappedTrackState::LostMapped;
  it->second.last_reject = reason;
  it->second.lost_sequence = next_lost_sequence_++;
  ++mapped_lost_this_frame_;
  enforce_lost_capacity();
}

void CandidateTrackRegistry::reactivate_mapped(TrackId id)
{
  auto it = mapped_.find(id);
  if (it == mapped_.end() || it->second.state != MappedTrackState::LostMapped) {
    return;
  }
  if (static_cast<int>(active_mapped_count()) >= config_.Feature_max_mapped_tracks) {
    return;
  }
  it->second.state = MappedTrackState::ActiveMapped;
  it->second.last_reject = TrackingRejectionReason::Accepted;
}

bool CandidateTrackRegistry::reactivate_mapped_observation(
  TrackId id,
  double u,
  double v,
  Timestamp acquisition_stamp,
  std::uint64_t calibration_generation)
{
  auto it = mapped_.find(id);
  if (it == mapped_.end() || it->second.state != MappedTrackState::LostMapped) {
    return false;
  }
  if (static_cast<int>(active_mapped_count()) >= config_.Feature_max_mapped_tracks) {
    return false;
  }
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }
  MappedTrack & mt = it->second;
  mt.u_prev = mt.u;
  mt.v_prev = mt.v;
  mt.u = u;
  mt.v = v;
  mt.latest_stamp = acquisition_stamp;
  mt.calibration_generation = calibration_generation;
  mt.state = MappedTrackState::ActiveMapped;
  mt.last_reject = TrackingRejectionReason::Accepted;
  ++mt.successful_observations;
  CandidateObservation obs;
  obs.acquisition_stamp = acquisition_stamp;
  obs.u = u;
  obs.v = v;
  obs.calibration_generation = calibration_generation;
  append_observation(mt.history, obs);
  return true;
}

void CandidateTrackRegistry::retire_mapped(TrackId id)
{
  auto it = mapped_.find(id);
  if (it == mapped_.end()) {
    return;
  }
  landmark_to_track_.erase(it->second.landmark_id);
  mapped_.erase(it);
  ++total_mapped_retired_;
}

void CandidateTrackRegistry::enforce_lost_capacity()
{
  const std::size_t cap = static_cast<std::size_t>(
    std::max(0, config_.Feature_max_mapped_tracks));
  while (lost_mapped_count() > cap) {
    const MappedTrack * oldest = nullptr;
    for (const auto & kv : mapped_) {
      if (kv.second.state == MappedTrackState::LostMapped &&
          (oldest == nullptr || kv.second.lost_sequence < oldest->lost_sequence))
      {
        oldest = &kv.second;
      }
    }
    retire_mapped(oldest->id);
  }
}

void CandidateTrackRegistry::retire_landmark(LandmarkId landmark_id)
{
  auto it = landmark_to_track_.find(landmark_id);
  if (it == landmark_to_track_.end()) {
    return;
  }
  retire_mapped(it->second);
}

void CandidateTrackRegistry::sync_landmarks(
  const std::vector<LandmarkId> & authoritative_ids)
{
  const std::unordered_set<LandmarkId> keep(
    authoritative_ids.begin(), authoritative_ids.end());
  std::vector<TrackId> stale;
  for (const auto & kv : mapped_) {
    if (keep.count(kv.second.landmark_id) == 0) {
      stale.push_back(kv.first);
    }
  }
  for (TrackId id : stale) {
    retire_mapped(id);
  }
}

bool CandidateTrackRegistry::set_mapped_prediction(TrackId id, double u, double v)
{
  auto it = mapped_.find(id);
  if (it == mapped_.end()) {
    return false;
  }
  const bool finite = std::isfinite(u) && std::isfinite(v);
  it->second.last_predicted_u =
    finite ? u : std::numeric_limits<double>::quiet_NaN();
  it->second.last_predicted_v =
    finite ? v : std::numeric_limits<double>::quiet_NaN();
  return true;
}

}  // namespace visual
}  // namespace nam
