#include "ros/frame_diagnostics_reporting.hpp"

#include <cmath>
#include <optional>
#include <sstream>

namespace vmt
{
namespace
{

const char * pipeline_status_string(ObservationPipelineStatus st)
{
  switch (st) {
    case ObservationPipelineStatus::Processed: return "Processed";
    case ObservationPipelineStatus::DuplicateIdentityInFrame:
      return "DuplicateIdentityInFrame";
    case ObservationPipelineStatus::LocalizationFailed:
      return "LocalizationFailed";
    case ObservationPipelineStatus::NoUsableMapCandidates:
      return "NoUsableMapCandidates";
    case ObservationPipelineStatus::TrackManagerRejected:
      return "TrackManagerRejected";
  }
  return "Unknown";
}

const char * track_status_string(ObservationProcessStatus st)
{
  switch (st) {
    case ObservationProcessStatus::Ok: return "Ok";
    case ObservationProcessStatus::InvalidSet: return "InvalidSet";
    case ObservationProcessStatus::NoUsableCandidates: return "NoUsableCandidates";
    case ObservationProcessStatus::TrackExists: return "TrackExists";
    case ObservationProcessStatus::TrackNotFound: return "TrackNotFound";
    case ObservationProcessStatus::DuplicateObservation:
      return "DuplicateObservation";
    case ObservationProcessStatus::PredictFailed: return "PredictFailed";
    case ObservationProcessStatus::AllCandidatesRejected:
      return "AllCandidatesRejected";
    case ObservationProcessStatus::Applied: return "Applied";
    case ObservationProcessStatus::RecoveredAndApplied:
      return "RecoveredAndApplied";
    case ObservationProcessStatus::Initialized: return "Initialized";
    case ObservationProcessStatus::InitializationFailed:
      return "InitializationFailed";
  }
  return "Unknown";
}

const char * lifecycle_string(TrackLifecycle life)
{
  return life == TrackLifecycle::Confirmed ? "confirmed" : "tentative";
}

void append_number(std::ostringstream & oss, double v)
{
  if (std::isfinite(v)) {
    oss << v;
  } else {
    oss << "null";
  }
}

std::optional<double> observation_nis(const ObservationPipelineResult & op)
{
  const auto & tr = op.track_result;
  if (tr.selected_candidate_index >= 0) {
    for (const RankedCandidate & rc : tr.ranked) {
      if (!rc.evaluated) {
        continue;
      }
      if (rc.candidate_index == tr.selected_candidate_index &&
        (tr.selected_set_index < 0 || rc.set_index == tr.selected_set_index))
      {
        return rc.evaluation.nis;
      }
    }
  }
  std::optional<double> best;
  for (const RankedCandidate & rc : tr.ranked) {
    if (!rc.evaluated) {
      continue;
    }
    if (!best.has_value() || rc.evaluation.nis < *best) {
      best = rc.evaluation.nis;
    }
  }
  return best;
}

void append_candidates_json(
  std::ostringstream & oss,
  const ObservationProcessResult & tr)
{
  oss << ",\"candidates\":[";
  bool first = true;
  for (const RankedCandidate & rc : tr.ranked) {
    if (!rc.usable && !rc.evaluated) {
      continue;
    }
    if (!first) {
      oss << ',';
    }
    first = false;
    oss << "{\"idx\":" << rc.candidate_index;
    oss << ",\"set\":" << rc.set_index;
    oss << ",\"usable\":" << (rc.usable ? "true" : "false");
    oss << ",\"evaluated\":" << (rc.evaluated ? "true" : "false");
    oss << ",\"admissible\":" << (rc.admissible ? "true" : "false");
    oss << ",\"rmse\":";
    append_number(
      oss, rc.has_pose ? rc.reprojection_rmse : rc.ranking_score);
    if (rc.has_pose) {
      oss << ",\"p\":[" << rc.p_MA(0) << ',' << rc.p_MA(1) << ','
          << rc.p_MA(2) << "]";
      oss << ",\"q_wxyz\":[" << rc.q_MA(0) << ',' << rc.q_MA(1) << ','
          << rc.q_MA(2) << ',' << rc.q_MA(3) << "]";
      oss << ",\"projected_size_px\":";
      append_number(oss, rc.projected_size_px);
    }
    if (rc.evaluated) {
      oss << ",\"nis\":";
      append_number(oss, rc.evaluation.nis);
      oss << ",\"pos_innov_m\":";
      append_number(oss, rc.evaluation.position_error_m);
      oss << ",\"ori_innov_rad\":";
      append_number(oss, rc.evaluation.orientation_error_rad);
      oss << ",\"nu\":[";
      for (int i = 0; i < 6; ++i) {
        if (i) {
          oss << ',';
        }
        append_number(oss, rc.evaluation.innovation(i));
      }
      oss << "]";
    }
    oss << "}";
  }
  oss << "]";
}

void append_ambiguity_json(
  std::ostringstream & oss,
  const AmbiguityDiagnostics & amb)
{
  oss << ",\"ambiguity\":{";
  oss << "\"usable\":" << amb.usable_count;
  oss << ",\"rmse_min\":";
  append_number(oss, amb.rmse_min);
  oss << ",\"rmse_max\":";
  append_number(oss, amb.rmse_max);
  oss << ",\"rmse_spread\":";
  append_number(oss, amb.rmse_spread);
  oss << ",\"max_pos_sep_m\":";
  append_number(oss, amb.max_position_separation_m);
  oss << ",\"max_ori_sep_deg\":";
  append_number(oss, amb.max_orientation_separation_deg);
  oss << ",\"materially_ambiguous\":"
      << (amb.materially_ambiguous ? "true" : "false");
  oss << "}";
}

void append_confirmation_json(
  std::ostringstream & oss, const MarkerTrack & t,
  const ConfirmationConfig & config)
{
  const ConfirmationEvidence & e = t.evidence;
  const ConfirmationCheck c =
    check_confirmation(e, t.last_accepted_stamp, config);
  oss << ",\"confirmation\":{\"policy\":\""
      << (config.policy == ConfirmationPolicy::Evidence ?
    "evidence" : "legacy_count") << "\"";
  oss << ",\"hypothesis_start_ns\":" << e.start_stamp;
  oss << ",\"accepted\":" << e.accepted_count;
  oss << ",\"duration_s\":" << c.duration_s;
  oss << ",\"fit_pairs\":" << e.fit_pair_count;
  // null = no two-candidate observation yet, as opposed to a measured zero.
  oss << ",\"fit_margin_px2\":";
  if (e.fit_pair_count > 0) {
    append_number(oss, e.mean_fit_margin_px2());
  } else {
    oss << "null";
  }
  oss << ",\"viewpoint_deg\":" << e.max_viewpoint_deg;
  // Current evidence against the Evidence policy, also after confirmation.
  oss << ",\"eligible\":" << (c.eligible ? "true" : "false");
  oss << ",\"unsatisfied\":[";
  bool first = true;
  for (const char * name : c.unsatisfied()) {
    oss << (first ? "\"" : ",\"") << name << "\"";
    first = false;
  }
  oss << "]";
  if (t.lifecycle == TrackLifecycle::Confirmed) {
    oss << ",\"path\":\"" << to_string(t.confirmation_path) << "\"";
    oss << ",\"confirmed_ns\":" << t.confirmed_stamp;
  }
  oss << "}";
}

void append_track_snapshot_json(
  std::ostringstream & oss,
  const MarkerTrack & t)
{
  const auto & st = t.ekf.state();
  oss << ",\"lifecycle\":\"" << lifecycle_string(t.lifecycle) << "\"";
  oss << ",\"accepted_count\":" << t.accepted_observation_count;
  oss << ",\"rejected_count\":" << t.rejected_measurement_count;
  oss << ",\"consecutive_rejects\":" << t.consecutive_observation_rejects;
  oss << ",\"recovery_count\":" << t.recovery_count;
  oss << ",\"init_was_ambiguous\":"
      << (t.init_was_ambiguous ? "true" : "false");
  oss << ",\"has_disambiguating_accept\":"
      << (t.has_disambiguating_accept ? "true" : "false");
  oss << ",\"projected_size_px\":";
  append_number(oss, t.last_projected_size_px);
  oss << ",\"reproj_rmse\":";
  append_number(oss, t.last_reprojection_rmse);
  if (st.initialized) {
    oss << ",\"est_p\":[" << st.p(0) << ',' << st.p(1) << ',' << st.p(2) << "]";
    oss << ",\"est_q_wxyz\":[" << st.q(0) << ',' << st.q(1) << ','
        << st.q(2) << ',' << st.q(3) << "]";
    oss << ",\"Pdiag_p\":[" << st.P(0, 0) << ',' << st.P(1, 1) << ','
        << st.P(2, 2) << "]";
  }
}

void append_observation_json(
  std::ostringstream & oss,
  const ObservationPipelineResult & op,
  const MarkerTrackManager * tracks)
{
  const auto & tr = op.track_result;
  oss << "{\"id\":" << op.identity.marker_id;
  oss << ",\"pipeline_status\":\""
      << pipeline_status_string(op.pipeline_status) << "\"";
  oss << ",\"track_status\":\"" << track_status_string(tr.status) << "\"";
  if (!op.message.empty()) {
    // Escape minimal JSON string content (messages are ASCII status text).
    oss << ",\"message\":\"";
    for (char c : op.message) {
      if (c == '"' || c == '\\') {
        oss << '\\';
      }
      oss << c;
    }
    oss << "\"";
  }
  const auto nis = observation_nis(op);
  if (nis.has_value() && std::isfinite(*nis)) {
    oss << ",\"nis\":" << *nis;
  }
  oss << ",\"accepted\":" << (tr.observation_accepted ? "true" : "false");
  oss << ",\"recovered\":" << (tr.recovered ? "true" : "false");
  oss << ",\"evidence_reset\":" << (tr.recovered ? "true" : "false");
  oss << ",\"selected_candidate\":" << tr.selected_candidate_index;
  oss << ",\"selected_set\":" << tr.selected_set_index;
  oss << ",\"geo_valid\":" << op.geometrically_valid_candidates;
  oss << ",\"map_usable\":" << op.map_usable_candidates;

  if (tr.ambiguity.usable_count > 0 || !tr.ranked.empty()) {
    append_ambiguity_json(oss, tr.ambiguity);
  }
  if (!tr.ranked.empty()) {
    append_candidates_json(oss, tr);
  }

  if (tracks != nullptr) {
    const MarkerTrack * t = tracks->track(op.identity);
    if (t != nullptr) {
      append_track_snapshot_json(oss, *t);
    }
  }
  oss << "}";
}

void append_bank_json(
  std::ostringstream & oss,
  const MarkerTrackManager & tracks)
{
  oss << ",\"tracks\":[";
  bool first = true;
  for (const MarkerIdentity & id : tracks.identities()) {
    const MarkerTrack * t = tracks.track(id);
    if (t == nullptr) {
      continue;
    }
    if (!first) {
      oss << ',';
    }
    first = false;
    const auto & st = t->ekf.state();
    oss << "{\"id\":" << id.marker_id;
    oss << ",\"lifecycle\":\"" << lifecycle_string(t->lifecycle) << "\"";
    oss << ",\"accepted_count\":" << t->accepted_observation_count;
    oss << ",\"rejected_count\":" << t->rejected_measurement_count;
    oss << ",\"consecutive_rejects\":" << t->consecutive_observation_rejects;
    oss << ",\"recovery_count\":" << t->recovery_count;
    oss << ",\"init_was_ambiguous\":"
        << (t->init_was_ambiguous ? "true" : "false");
    oss << ",\"has_disambiguating_accept\":"
        << (t->has_disambiguating_accept ? "true" : "false");
    append_confirmation_json(oss, *t, tracks.config().confirmation);
    if (st.initialized) {
      oss << ",\"est_p\":[" << st.p(0) << ',' << st.p(1) << ',' << st.p(2)
          << "]";
      oss << ",\"Pdiag_p\":[" << st.P(0, 0) << ',' << st.P(1, 1) << ','
          << st.P(2, 2) << "]";
    }
    oss << "}";
  }
  oss << "]";
}

}  // namespace

std::string build_frame_diagnostics_json(
  const FrameProcessResult & frame,
  const std::uint64_t clock_resets,
  const MarkerTrackManager * tracks)
{
  std::ostringstream oss;
  oss << "{";
  oss << "\"stamp_ns\":" << frame.stamp;
  oss << ",\"decoded_count\":" << frame.decoded_count;
  oss << ",\"geometrically_usable_count\":" << frame.geometrically_usable_count;
  oss << ",\"accepted_correction_count\":" << frame.accepted_correction_count;
  oss << ",\"rejected_observation_count\":" << frame.rejected_observation_count;
  oss << ",\"recovery_count\":" << frame.recovery_count;
  oss << ",\"initialized_count\":" << frame.initialized_count;
  oss << ",\"expired_tentative_count\":" << frame.expired_tentative_count;
  oss << ",\"clock_resets\":" << clock_resets;
  oss << ",\"observations\":[";
  for (std::size_t i = 0; i < frame.observations.size(); ++i) {
    if (i > 0) {
      oss << ',';
    }
    append_observation_json(oss, frame.observations[i], tracks);
  }
  oss << "]";
  oss << ",\"expired\":[";
  for (std::size_t i = 0; i < frame.expired_tracks.size(); ++i) {
    if (i > 0) {
      oss << ',';
    }
    const ExpiredTrackInfo & e = frame.expired_tracks[i];
    oss << "{\"id\":" << e.identity.marker_id;
    oss << ",\"expire_stamp_ns\":" << e.evaluation_stamp;
    oss << ",\"last_accepted_stamp_ns\":" << e.last_accepted_stamp;
    oss << ",\"unsupported_age_s\":";
    append_number(oss, e.unsupported_age_s);
    oss << ",\"reason\":\"" << (e.reason != nullptr ? e.reason : "") << "\"";
    oss << "}";
  }
  oss << "]";
  if (tracks != nullptr) {
    append_bank_json(oss, *tracks);
  }
  oss << "}";
  return oss.str();
}

}  // namespace vmt
