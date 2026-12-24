#ifndef VMT_MARKER_TRACK_HPP
#define VMT_MARKER_TRACK_HPP

// Single-marker track wrapping DirectPoseEkf + lifecycle metadata
// (VMT-IMPL-A6a / A6b). Mathematical EKF state remains in DirectPoseEkf.

#include "confirmation_evidence.hpp"
#include "direct_pose_ekf.hpp"
#include "marker_identity.hpp"
#include "nav_types.hpp"

namespace vmt
{

enum class TrackLifecycle
{
  Tentative = 0,
  Confirmed = 1,
};

struct MarkerTrack
{
  MarkerIdentity identity;
  DirectPoseEkf ekf;
  TrackLifecycle lifecycle = TrackLifecycle::Tentative;

  Timestamp first_accepted_stamp = 0;
  Timestamp last_accepted_stamp = 0;
  // Last time a decoded observation was reported for this identity
  // (may precede geometric acceptance). 0 = never.
  Timestamp last_decoded_stamp = 0;

  int accepted_observation_count = 0;
  int rejected_measurement_count = 0;  // observation-level rejects (not per-IPPE)
  int geometrically_usable_observation_count = 0;
  int candidate_evaluation_count = 0;
  int recovery_count = 0;

  // Latest geometric quality from an accepted (or last attempted) measurement.
  double last_reprojection_rmse = 0.0;
  double last_projected_size_px = 0.0;

  // Duplicate-correction guard: stamp of last successful correct()/init.
  Timestamp last_correction_stamp = 0;
  bool has_correction = false;

  // Evidence for the current pose hypothesis only (A8b5b1). The counters above
  // are lifetime diagnostics and survive recovery.
  ConfirmationEvidence evidence;
  Timestamp confirmed_stamp = 0;  // valid when confirmation_path != None
  ConfirmationPath confirmation_path = ConfirmationPath::None;

  // init_was_ambiguous is sticky across recovery because recovery uses it to
  // inflate P0. Only ConfirmationPolicy::LegacyCount confirms from these two.
  bool init_was_ambiguous = false;
  bool has_disambiguating_accept = false;
  int consecutive_observation_rejects = 0;
};

}  // namespace vmt

#endif  // VMT_MARKER_TRACK_HPP
