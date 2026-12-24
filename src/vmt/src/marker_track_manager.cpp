#include "marker_track_manager.hpp"

#include "nav_timestamp.hpp"

#include <cmath>
#include <vector>

namespace vmt
{
namespace
{

void set_msg(std::string * message, const char * text)
{
  if (message != nullptr) {
    *message = text;
  }
}

}  // namespace

MarkerTrackManager::MarkerTrackManager(const TrackManagerConfig & config)
: config_(config)
, selector_(config.candidate_selection)
{
  sync_selector_from_config();
}

void MarkerTrackManager::sync_selector_from_config()
{
  // An invalid configuration never confirms; process_frame reports it.
  confirmation_config_valid_ =
    validate_confirmation_config(config_.confirmation);
  if (config_.confirmation_accepted_count < 1) {
    config_.confirmation_accepted_count = 1;
  }
  config_.candidate_selection.confirmation_accepted_count =
    config_.confirmation_accepted_count;
  // Keep direct apply_measurement EKF gate aligned with selection policy.
  config_.measurement_gate.enable_nis_gate =
    config_.candidate_selection.enable_nis_gate;
  config_.measurement_gate.nis_threshold =
    config_.candidate_selection.nis_threshold;
  // Invalid timeout disables expiration rather than inventing a default age.
  if (!std::isfinite(config_.tentative_max_unsupported_age_s) ||
    !(config_.tentative_max_unsupported_age_s > 0.0))
  {
    config_.tentative_expiration_enabled = false;
  }
  selector_.set_config(config_.candidate_selection);
}

void MarkerTrackManager::set_config(const TrackManagerConfig & config)
{
  config_ = config;
  sync_selector_from_config();
  for (auto & kv : tracks_) {
    kv.second.ekf.set_process_noise(config_.process_noise);
    kv.second.ekf.set_measurement_gate(config_.measurement_gate);
  }
}

void MarkerTrackManager::clear()
{
  tracks_.clear();
}

bool MarkerTrackManager::has_track(const MarkerIdentity & identity) const
{
  return tracks_.find(identity) != tracks_.end();
}

std::vector<MarkerIdentity> MarkerTrackManager::identities() const
{
  std::vector<MarkerIdentity> out;
  out.reserve(tracks_.size());
  for (const auto & kv : tracks_) {
    out.push_back(kv.first);
  }
  return out;
}

const MarkerTrack * MarkerTrackManager::track(
  const MarkerIdentity & identity) const
{
  const auto it = tracks_.find(identity);
  return it == tracks_.end() ? nullptr : &it->second;
}

MarkerTrack * MarkerTrackManager::track_mutable(
  const MarkerIdentity & identity)
{
  const auto it = tracks_.find(identity);
  return it == tracks_.end() ? nullptr : &it->second;
}

TrackManagerStatus MarkerTrackManager::ensure_identity_match(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  std::string * message) const
{
  if (!identity.valid()) {
    set_msg(message, "invalid marker identity");
    return TrackManagerStatus::InvalidIdentity;
  }
  if (measurement.marker_id != identity.marker_id) {
    set_msg(message, "measurement marker_id does not match track identity");
    return TrackManagerStatus::IdentityMismatch;
  }
  return TrackManagerStatus::Ok;
}

void MarkerTrackManager::maybe_confirm(MarkerTrack & track)
{
  if (track.lifecycle == TrackLifecycle::Confirmed) {
    return;
  }
  if (config_.confirmation.policy == ConfirmationPolicy::Evidence) {
    if (!confirmation_config_valid_) {
      return;
    }
    const ConfirmationCheck check = check_confirmation(
      track.evidence, track.last_accepted_stamp, config_.confirmation);
    if (check.eligible) {
      track.lifecycle = TrackLifecycle::Confirmed;
      track.confirmed_stamp = track.last_accepted_stamp;
      track.confirmation_path = check.path();
    }
    return;
  }

  const int need = config_.candidate_selection.confirmation_accepted_count;
  if (track.accepted_observation_count < need) {
    return;
  }
  if (track.init_was_ambiguous &&
    config_.candidate_selection.require_disambiguation_if_init_ambiguous &&
    !track.has_disambiguating_accept)
  {
    return;
  }
  track.lifecycle = TrackLifecycle::Confirmed;
  track.confirmed_stamp = track.last_accepted_stamp;
  track.confirmation_path = ConfirmationPath::LegacyCount;
}

void MarkerTrackManager::add_evidence(
  MarkerTrack & track, Timestamp stamp, const PoseCandidateSet * set,
  int selected, int usable_count) const
{
  ConfirmationEvidence & e = track.evidence;
  if (e.accepted_count == 0) {
    e.start_stamp = stamp;
  }
  ++e.accepted_count;
  if (set == nullptr) {
    return;
  }
  if (set->candidates.size() == 2 && usable_count == 2 &&
    (selected == 0 || selected == 1))
  {
    add_fit_pair(
      e,
      set->candidates[static_cast<std::size_t>(selected)]
        .measurement.reprojection_rmse,
      set->candidates[static_cast<std::size_t>(1 - selected)]
        .measurement.reprojection_rmse,
      config_.confirmation.fit_clip_px2);
  }
  if (set->has_camera_position) {
    add_viewpoint(e, track.ekf.state().p, set->camera_position);
  }
}

TrackManagerStatus MarkerTrackManager::create_track_internal(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  const cv::Matx<double, 7, 7> * P0_override,
  bool init_ambiguous,
  const PoseCandidateSet * set, int selected, int usable_count,
  std::string * message)
{
  if (!identity.valid()) {
    set_msg(message, "invalid marker identity");
    return TrackManagerStatus::InvalidIdentity;
  }
  const TrackManagerStatus id_st =
    ensure_identity_match(identity, measurement, message);
  if (id_st != TrackManagerStatus::Ok) {
    return id_st;
  }
  if (!measurement.pose_valid || !measurement.covariance_valid) {
    set_msg(message, "measurement pose/covariance invalid");
    return TrackManagerStatus::InvalidMeasurement;
  }
  if (has_track(identity)) {
    set_msg(message, "track already exists for identity");
    return TrackManagerStatus::TrackExists;
  }

  MarkerTrack track;
  track.identity = identity;
  track.ekf = DirectPoseEkf(config_.process_noise);
  track.ekf.set_measurement_gate(config_.measurement_gate);

  const cv::Matx<double, 7, 7> & P0 =
    (P0_override != nullptr) ? *P0_override : measurement.covariance;

  const EkfInitStatus init_st = track.ekf.initialize(
    measurement.stamp, measurement.p_MA, measurement.q_MA, P0, message);
  if (init_st != EkfInitStatus::Ok) {
    return TrackManagerStatus::InitializationFailed;
  }

  track.lifecycle = TrackLifecycle::Tentative;
  track.first_accepted_stamp = measurement.stamp;
  track.last_accepted_stamp = measurement.stamp;
  track.last_decoded_stamp = measurement.stamp;
  track.accepted_observation_count = 1;
  track.geometrically_usable_observation_count = 1;
  track.rejected_measurement_count = 0;
  track.last_reprojection_rmse = measurement.reprojection_rmse;
  track.last_projected_size_px = measurement.projected_size_px;
  track.last_correction_stamp = measurement.stamp;
  track.has_correction = true;
  track.init_was_ambiguous = init_ambiguous;
  track.has_disambiguating_accept = !init_ambiguous;
  track.consecutive_observation_rejects = 0;
  add_evidence(track, measurement.stamp, set, selected, usable_count);
  maybe_confirm(track);

  tracks_.emplace(identity, std::move(track));
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

TrackManagerStatus MarkerTrackManager::create_track(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  std::string * message)
{
  return create_track_internal(
    identity, measurement, nullptr, false, nullptr, -1, 0, message);
}

TrackManagerStatus MarkerTrackManager::remove_track(
  const MarkerIdentity & identity, std::string * message)
{
  if (!identity.valid()) {
    set_msg(message, "invalid marker identity");
    return TrackManagerStatus::InvalidIdentity;
  }
  const auto it = tracks_.find(identity);
  if (it == tracks_.end()) {
    set_msg(message, "track not found");
    return TrackManagerStatus::TrackNotFound;
  }
  tracks_.erase(it);
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

std::vector<ExpiredTrackInfo> MarkerTrackManager::expire_tentative_tracks(
  Timestamp evaluation_stamp)
{
  std::vector<ExpiredTrackInfo> expired;
  if (!config_.tentative_expiration_enabled) {
    return expired;
  }
  const double max_age = config_.tentative_max_unsupported_age_s;
  if (!std::isfinite(max_age) || !(max_age > 0.0)) {
    return expired;
  }
  if (!timestamp_in_domain(evaluation_stamp)) {
    return expired;
  }

  std::vector<MarkerIdentity> to_remove;
  for (const auto & kv : tracks_) {
    const MarkerTrack & t = kv.second;
    if (t.lifecycle != TrackLifecycle::Tentative) {
      continue;
    }
    // Init / accepted correction / recovery all set last_accepted_stamp.
    // Timestamp 0 is a valid acquisition time (do not treat as "unset").
    if (evaluation_stamp < t.last_accepted_stamp) {
      // Evaluation before support stamp: skip (out-of-order / rewind path
      // should not expire via this API; clock reset clears separately).
      continue;
    }
    double age_s = 0.0;
    if (!timestamp_delta_seconds(
        evaluation_stamp, t.last_accepted_stamp, age_s))
    {
      continue;
    }
    if (age_s + 0.0 >= max_age) {
      ExpiredTrackInfo info;
      info.identity = kv.first;
      info.evaluation_stamp = evaluation_stamp;
      info.last_accepted_stamp = t.last_accepted_stamp;
      info.unsupported_age_s = age_s;
      info.reason = "tentative_unsupported_timeout";
      expired.push_back(info);
      to_remove.push_back(kv.first);
    }
  }

  for (const MarkerIdentity & id : to_remove) {
    tracks_.erase(id);
  }
  return expired;
}

TrackManagerStatus MarkerTrackManager::note_decoded_observation(
  const MarkerIdentity & identity,
  Timestamp stamp,
  std::string * message)
{
  if (!identity.valid()) {
    set_msg(message, "invalid marker identity");
    return TrackManagerStatus::InvalidIdentity;
  }
  if (!timestamp_in_domain(stamp)) {
    set_msg(message, "decoded observation stamp out of domain");
    return TrackManagerStatus::InvalidMeasurement;
  }
  MarkerTrack * t = track_mutable(identity);
  if (t == nullptr) {
    set_msg(message, "track not found");
    return TrackManagerStatus::TrackNotFound;
  }
  t->last_decoded_stamp = stamp;
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

TrackManagerStatus MarkerTrackManager::predict(
  const MarkerIdentity & identity,
  Timestamp stamp,
  std::string * message)
{
  MarkerTrack * t = track_mutable(identity);
  if (t == nullptr) {
    set_msg(message, "track not found");
    return TrackManagerStatus::TrackNotFound;
  }
  const Timestamp first_a = t->first_accepted_stamp;
  const Timestamp last_a = t->last_accepted_stamp;
  const Timestamp last_d = t->last_decoded_stamp;
  const int accepted = t->accepted_observation_count;
  const int rejected = t->rejected_measurement_count;
  const int usable = t->geometrically_usable_observation_count;

  const EkfPredictStatus st = t->ekf.predict(stamp, message);
  if (st != EkfPredictStatus::Ok) {
    return TrackManagerStatus::PredictFailed;
  }

  t->first_accepted_stamp = first_a;
  t->last_accepted_stamp = last_a;
  t->last_decoded_stamp = last_d;
  t->accepted_observation_count = accepted;
  t->rejected_measurement_count = rejected;
  t->geometrically_usable_observation_count = usable;
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

TrackManagerStatus MarkerTrackManager::predict_all(
  Timestamp stamp, std::string * message)
{
  for (auto & kv : tracks_) {
    const TrackManagerStatus st = predict(kv.first, stamp, message);
    if (st != TrackManagerStatus::Ok) {
      return st;
    }
  }
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

TrackManagerStatus MarkerTrackManager::evaluate_measurement(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation & evaluation_out,
  std::string * message) const
{
  const TrackManagerStatus id_st =
    ensure_identity_match(identity, measurement, message);
  if (id_st != TrackManagerStatus::Ok) {
    return id_st;
  }
  const MarkerTrack * t = track(identity);
  if (t == nullptr) {
    set_msg(message, "track not found");
    return TrackManagerStatus::TrackNotFound;
  }
  if (!t->ekf.initialized() || t->ekf.state().stamp != measurement.stamp) {
    set_msg(message, "track state stamp must match measurement stamp");
    return TrackManagerStatus::PredictFailed;
  }
  const EkfMeasureStatus st = t->ekf.evaluate(measurement, evaluation_out);
  if (st != EkfMeasureStatus::Ok) {
    set_msg(message, evaluation_out.message.c_str());
    return TrackManagerStatus::MeasureFailed;
  }
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

TrackManagerStatus MarkerTrackManager::apply_measurement(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation * evaluation_out,
  std::string * message)
{
  const TrackManagerStatus st =
    correct_track(identity, measurement, evaluation_out, message);
  if (st == TrackManagerStatus::Ok) {
    MarkerTrack * t = track_mutable(identity);
    add_evidence(*t, measurement.stamp, nullptr, -1, 0);
    maybe_confirm(*t);
  }
  return st;
}

TrackManagerStatus MarkerTrackManager::correct_track(
  const MarkerIdentity & identity,
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation * evaluation_out,
  std::string * message)
{
  const TrackManagerStatus id_st =
    ensure_identity_match(identity, measurement, message);
  if (id_st != TrackManagerStatus::Ok) {
    return id_st;
  }
  if (!measurement.pose_valid || !measurement.covariance_valid) {
    set_msg(message, "measurement pose/covariance invalid");
    return TrackManagerStatus::InvalidMeasurement;
  }

  MarkerTrack * t = track_mutable(identity);
  if (t == nullptr) {
    set_msg(message, "track not found");
    return TrackManagerStatus::TrackNotFound;
  }

  if (timestamp_in_domain(measurement.stamp)) {
    t->last_decoded_stamp = measurement.stamp;
  }

  if (t->has_correction && t->last_correction_stamp == measurement.stamp) {
    ++t->rejected_measurement_count;
    set_msg(message, "duplicate observation at this acquisition stamp");
    return TrackManagerStatus::DuplicateObservation;
  }

  if (t->ekf.state().stamp != measurement.stamp) {
    const EkfPredictStatus pst = t->ekf.predict(measurement.stamp, message);
    if (pst != EkfPredictStatus::Ok) {
      ++t->rejected_measurement_count;
      return TrackManagerStatus::PredictFailed;
    }
  }

  MeasurementEvaluation ev;
  const EkfMeasureStatus mst = t->ekf.correct(measurement, &ev, message);
  if (evaluation_out != nullptr) {
    *evaluation_out = ev;
  }
  t->last_reprojection_rmse = measurement.reprojection_rmse;
  t->last_projected_size_px = measurement.projected_size_px;

  if (mst != EkfMeasureStatus::Ok) {
    ++t->rejected_measurement_count;
    return TrackManagerStatus::MeasureFailed;
  }

  if (t->accepted_observation_count == 0) {
    t->first_accepted_stamp = measurement.stamp;
  }
  t->last_accepted_stamp = measurement.stamp;
  ++t->accepted_observation_count;
  t->last_correction_stamp = measurement.stamp;
  t->has_correction = true;
  t->consecutive_observation_rejects = 0;
  set_msg(message, "ok");
  return TrackManagerStatus::Ok;
}

ObservationProcessStatus MarkerTrackManager::process_observation(
  const PoseCandidateSet & set,
  ObservationProcessResult & result_out,
  std::string * message)
{
  result_out = ObservationProcessResult{};

  if (!set.identity.valid() || set.candidates.empty()) {
    result_out.status = ObservationProcessStatus::InvalidSet;
    result_out.message = "invalid candidate set";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }
  for (const auto & c : set.candidates) {
    if (c.measurement.stamp != set.stamp ||
      c.measurement.marker_id != set.identity.marker_id)
    {
      // Still characterize; individual rejects recorded.
      break;
    }
  }

  result_out.ambiguity = selector_.characterize(set, result_out.ranked);
  // Prefill RMSE scores for ranking mode.
  for (RankedCandidate & rc : result_out.ranked) {
    if (rc.usable) {
      rc.ranking_score =
        set.candidates[static_cast<std::size_t>(rc.set_index)]
          .measurement.reprojection_rmse;
    }
  }

  if (result_out.ambiguity.usable_count == 0) {
    result_out.status = ObservationProcessStatus::NoUsableCandidates;
    result_out.message = "no usable candidates";
    result_out.observation_rejected = true;
    if (has_track(set.identity)) {
      MarkerTrack * t = track_mutable(set.identity);
      t->last_decoded_stamp = set.stamp;
      ++t->rejected_measurement_count;
      ++t->consecutive_observation_rejects;
    }
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  // ---- Unknown marker: lowest RMSE init ----
  if (!has_track(set.identity)) {
    const int best = selector_.select_best(
      result_out.ranked, CandidateRankingMode::ReprojectionRmse, false, message);
    if (best < 0) {
      result_out.status = ObservationProcessStatus::NoUsableCandidates;
      result_out.message = "no init candidate";
      set_msg(message, result_out.message.c_str());
      return result_out.status;
    }
    result_out.selected_set_index = best;
    result_out.selected_candidate_index =
      set.candidates[static_cast<std::size_t>(best)].candidate_index;
    MapMarkerMeasurement m =
      set.candidates[static_cast<std::size_t>(best)].measurement;

    cv::Matx<double, 7, 7> P0 = m.covariance;
    const bool amb = result_out.ambiguity.materially_ambiguous;
    if (amb &&
      config_.candidate_selection.inflate_init_covariance_when_ambiguous)
    {
      cv::Matx<double, 7, 7> Pinf;
      if (CandidateSelector::inflate_init_covariance(
          m.q_MA, m.covariance,
          config_.candidate_selection.init_inflation_s_p,
          config_.candidate_selection.init_inflation_s_theta, Pinf))
      {
        P0 = Pinf;
      }
    }

    const TrackManagerStatus cst = create_track_internal(
      set.identity, m, &P0, amb, &set, best,
      result_out.ambiguity.usable_count, message);
    if (cst != TrackManagerStatus::Ok) {
      result_out.status = ObservationProcessStatus::InitializationFailed;
      result_out.message = message ? *message : "init failed";
      return result_out.status;
    }
    result_out.track_created = true;
    result_out.observation_accepted = true;
    result_out.status = ObservationProcessStatus::Initialized;
    result_out.message = "initialized from lowest-RMSE candidate";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  // ---- Existing track ----
  MarkerTrack * t = track_mutable(set.identity);
  t->last_decoded_stamp = set.stamp;
  ++t->geometrically_usable_observation_count;

  if (t->has_correction && t->last_correction_stamp == set.stamp) {
    ++t->rejected_measurement_count;
    ++t->consecutive_observation_rejects;
    result_out.status = ObservationProcessStatus::DuplicateObservation;
    result_out.message = "duplicate observation stamp";
    result_out.observation_rejected = true;
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  if (t->ekf.state().stamp != set.stamp) {
    const EkfPredictStatus pst = t->ekf.predict(set.stamp, message);
    if (pst != EkfPredictStatus::Ok) {
      ++t->rejected_measurement_count;
      ++t->consecutive_observation_rejects;
      result_out.status = ObservationProcessStatus::PredictFailed;
      result_out.message = message ? *message : "predict failed";
      result_out.observation_rejected = true;
      return result_out.status;
    }
  }

  if (!selector_.evaluate_against_track(
      t->ekf, set, result_out.ranked, message))
  {
    result_out.status = ObservationProcessStatus::PredictFailed;
    result_out.message = message ? *message : "evaluate failed";
    return result_out.status;
  }
  t->candidate_evaluation_count += result_out.ambiguity.usable_count;

  // Prefill RMSE again after evaluate (scores for likelihood/NIS from eval).
  for (RankedCandidate & rc : result_out.ranked) {
    if (rc.usable) {
      rc.ranking_score =
        set.candidates[static_cast<std::size_t>(rc.set_index)]
          .measurement.reprojection_rmse;
    }
  }

  const CandidateRankingMode mode = config_.candidate_selection.ranking_mode;
  int selected = selector_.select_best(
    result_out.ranked, mode, /*require_admissible=*/true, message);

  // Recovery path for Tentative when nothing admissible.
  if (selected < 0) {
    ++t->rejected_measurement_count;
    ++t->consecutive_observation_rejects;
    result_out.observation_rejected = true;

    const bool can_recover =
      config_.candidate_selection.enable_tentative_recovery &&
      t->lifecycle == TrackLifecycle::Tentative &&
      t->consecutive_observation_rejects >=
        config_.candidate_selection.min_observation_rejects_before_recovery;

    if (can_recover) {
      // Lowest-RMSE usable that differs materially from current pose.
      int rmse_best = selector_.select_best(
        result_out.ranked, CandidateRankingMode::ReprojectionRmse, false,
        message);
      if (rmse_best >= 0) {
        const MapMarkerMeasurement & mrec =
          set.candidates[static_cast<std::size_t>(rmse_best)].measurement;
        double ang = 0.0;
        CandidateSelector::orientation_separation_rad(
          t->ekf.state().q, mrec.q_MA, ang);
        const double ang_deg = ang * 180.0 / CV_PI;
        if (ang_deg >= config_.candidate_selection.recovery_orientation_deg ||
          cv::norm(t->ekf.state().p - mrec.p_MA) >=
            config_.candidate_selection.ambiguous_position_m)
        {
          // Reinitialize through validated EKF init; preserve lifetime counts.
          const int accepted = t->accepted_observation_count;
          const int rejected = t->rejected_measurement_count;
          const int usable = t->geometrically_usable_observation_count;
          const int evals = t->candidate_evaluation_count;
          const int recoveries = t->recovery_count + 1;
          const Timestamp first_a = t->first_accepted_stamp;
          const bool was_amb = t->init_was_ambiguous ||
            result_out.ambiguity.materially_ambiguous;

          cv::Matx<double, 7, 7> P0 = mrec.covariance;
          if (was_amb &&
            config_.candidate_selection.inflate_init_covariance_when_ambiguous)
          {
            cv::Matx<double, 7, 7> Pinf;
            if (CandidateSelector::inflate_init_covariance(
                mrec.q_MA, mrec.covariance,
                config_.candidate_selection.init_inflation_s_p,
                config_.candidate_selection.init_inflation_s_theta, Pinf))
            {
              P0 = Pinf;
            }
          }

          std::string init_msg;
          const EkfInitStatus ist = t->ekf.initialize(
            mrec.stamp, mrec.p_MA, mrec.q_MA, P0, &init_msg);
          if (ist == EkfInitStatus::Ok) {
            t->lifecycle = TrackLifecycle::Tentative;
            t->last_accepted_stamp = mrec.stamp;
            if (accepted == 0) {
              t->first_accepted_stamp = mrec.stamp;
            } else {
              t->first_accepted_stamp = first_a;
            }
            t->accepted_observation_count = accepted + 1;
            t->rejected_measurement_count = rejected;
            t->geometrically_usable_observation_count = usable;
            t->candidate_evaluation_count = evals;
            t->recovery_count = recoveries;
            t->last_correction_stamp = mrec.stamp;
            t->has_correction = true;
            t->last_reprojection_rmse = mrec.reprojection_rmse;
            t->last_projected_size_px = mrec.projected_size_px;
            t->init_was_ambiguous = was_amb;
            t->has_disambiguating_accept = false;
            t->consecutive_observation_rejects = 0;
            // New hypothesis: nothing gathered for the abandoned pose counts.
            t->evidence = ConfirmationEvidence{};
            add_evidence(
              *t, mrec.stamp, &set, rmse_best,
              result_out.ambiguity.usable_count);
            maybe_confirm(*t);

            result_out.selected_set_index = rmse_best;
            result_out.selected_candidate_index =
              set.candidates[static_cast<std::size_t>(rmse_best)].candidate_index;
            result_out.recovered = true;
            result_out.measurement_applied = true;
            result_out.observation_accepted = true;
            result_out.observation_rejected = false;
            result_out.status = ObservationProcessStatus::RecoveredAndApplied;
            result_out.message = "tentative track recovered and reinitialized";
            set_msg(message, result_out.message.c_str());
            return result_out.status;
          }
        }
      }
    }

    result_out.status = ObservationProcessStatus::AllCandidatesRejected;
    result_out.message = "no admissible candidate";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  // Apply exactly one selected admissible candidate.
  result_out.selected_set_index = selected;
  result_out.selected_candidate_index =
    set.candidates[static_cast<std::size_t>(selected)].candidate_index;
  const MapMarkerMeasurement & msel =
    set.candidates[static_cast<std::size_t>(selected)].measurement;

  MeasurementEvaluation ev;
  const TrackManagerStatus ast =
    correct_track(set.identity, msel, &ev, message);
  if (ast != TrackManagerStatus::Ok) {
    // correct_track already counted reject for failures; avoid double count
    // for duplicate (shouldn't happen). Mark observation rejected if needed.
    result_out.status = ObservationProcessStatus::AllCandidatesRejected;
    result_out.message = message ? *message : "apply failed";
    result_out.observation_rejected = true;
    return result_out.status;
  }

  // LegacyCount only. Disambiguation requires that alternative hypotheses became distinguishable
  // by reprojection (pose-far AND RMSE spread above threshold). Accepting
  // another still-materially-ambiguous observation is NOT sufficient.
  if (!t->init_was_ambiguous) {
    t->has_disambiguating_accept = true;
  } else {
    const AmbiguityDiagnostics & amb = result_out.ambiguity;
    const bool pose_far =
      amb.max_position_separation_m >=
        config_.candidate_selection.ambiguous_position_m ||
      amb.max_orientation_separation_deg >=
        config_.candidate_selection.ambiguous_orientation_deg;
    const bool rmse_distinguishable =
      amb.rmse_spread > config_.candidate_selection.ambiguous_rmse_spread_px;
    if (amb.usable_count >= 2 && pose_far && rmse_distinguishable) {
      t->has_disambiguating_accept = true;
    }
  }
  add_evidence(
    *t, set.stamp, &set, selected, result_out.ambiguity.usable_count);
  maybe_confirm(*t);

  result_out.measurement_applied = true;
  result_out.observation_accepted = true;
  result_out.status = ObservationProcessStatus::Applied;
  result_out.message = "selected candidate applied";
  set_msg(message, result_out.message.c_str());
  return result_out.status;
}

}  // namespace vmt
