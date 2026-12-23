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

void append_observation_json(
  std::ostringstream & oss,
  const ObservationPipelineResult & op)
{
  oss << "{\"id\":" << op.identity.marker_id;
  oss << ",\"pipeline_status\":\""
      << pipeline_status_string(op.pipeline_status) << "\"";
  const auto nis = observation_nis(op);
  if (nis.has_value() && std::isfinite(*nis)) {
    oss << ",\"nis\":" << *nis;
  }
  oss << ",\"accepted\":"
      << (op.track_result.observation_accepted ? "true" : "false")
      << "}";
}

}  // namespace

std::string build_frame_diagnostics_json(
  const FrameProcessResult & frame,
  const std::uint64_t clock_resets)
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
  oss << ",\"clock_resets\":" << clock_resets;
  oss << ",\"observations\":[";
  for (std::size_t i = 0; i < frame.observations.size(); ++i) {
    if (i > 0) {
      oss << ',';
    }
    append_observation_json(oss, frame.observations[i]);
  }
  oss << "]}";
  return oss.str();
}

}  // namespace vmt