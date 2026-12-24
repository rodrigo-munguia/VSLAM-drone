#ifndef VMT_CONFIRMATION_EVIDENCE_HPP
#define VMT_CONFIRMATION_EVIDENCE_HPP

// Evidence-based Tentative -> Confirmed decision (VMT-IMPL-A8b5b1).
// Evidence belongs to ONE pose hypothesis: it restarts on initialization and on
// tentative recovery. Constant memory; no ground truth.

#include "nav_types.hpp"

#include <string>
#include <vector>

namespace vmt
{

enum class ConfirmationPolicy
{
  Evidence = 0,     // production default
  // Historical regression control (A6b): lifetime accepted count plus the
  // single-frame RMSE-spread latch. Uses confirmation_accepted_count and
  // require_disambiguation_if_init_ambiguous, which Evidence ignores.
  LegacyCount = 1,
};

// PROVISIONAL values from the A8b5b0b replays; not calibrated on hardware.
struct ConfirmationConfig
{
  ConfirmationPolicy policy = ConfirmationPolicy::Evidence;
  int min_accepted = 3;
  double min_duration_s = 0.5;
  double min_fit_margin_px2 = 0.0;
  // Either of the next two must be reached.
  double strong_fit_margin_px2 = 0.25;
  double min_viewpoint_deg = 10.0;
  // Bounds the influence of any single observation on the mean margin.
  double fit_clip_px2 = 1.0;
};

bool validate_confirmation_config(
  const ConfirmationConfig & config, std::string * message = nullptr);

struct ConfirmationEvidence
{
  Timestamp start_stamp = 0;
  int accepted_count = 0;
  // Sum over accepted observations with two usable candidates of
  // clip(alternative_rmse^2 - selected_rmse^2).
  double fit_margin_sum_px2 = 0.0;
  int fit_pair_count = 0;
  bool has_first_camera = false;
  Vec3d first_camera_position = Vec3d(0, 0, 0);
  // Camera position that gives the largest angle, and the last one counted.
  // Keeping positions lets the angle follow the current marker estimate instead
  // of latching a value computed from an early, less accurate one.
  Vec3d farthest_camera_position = Vec3d(0, 0, 0);
  Vec3d last_camera_position = Vec3d(0, 0, 0);
  double max_viewpoint_deg = 0.0;

  // Mean margin. Without any pair there is no measurement: the value is 0, so
  // it neither contradicts the pose nor reaches the strong-fit threshold.
  // Check fit_pair_count to tell this from a measured zero.
  double mean_fit_margin_px2() const
  {
    return fit_pair_count > 0 ? fit_margin_sum_px2 / fit_pair_count : 0.0;
  }
};

void add_fit_pair(
  ConfirmationEvidence & evidence, double selected_rmse_px,
  double alternative_rmse_px, double clip_px2);

// Largest angle at the marker between the first and any later camera position,
// all seen from the current marker estimate. A position counts once it is more
// than 5 cm from the last one counted. Rotating the camera in place adds
// nothing. Non-finite or coincident points are ignored.
void add_viewpoint(
  ConfirmationEvidence & evidence, const Vec3d & marker_position,
  const Vec3d & camera_position);

enum class ConfirmationPath
{
  None = 0,
  StrongFit,
  Viewpoint,
  StrongFitAndViewpoint,
  LegacyCount,
};

struct ConfirmationCheck
{
  double duration_s = 0.0;
  bool accepted_ok = false;
  bool duration_ok = false;
  bool fit_ok = false;
  bool strong_fit = false;
  bool viewpoint_ok = false;
  bool eligible = false;
  ConfirmationPath path() const;
  std::vector<const char *> unsatisfied() const;
};

ConfirmationCheck check_confirmation(
  const ConfirmationEvidence & evidence, Timestamp last_accepted_stamp,
  const ConfirmationConfig & config);

const char * to_string(ConfirmationPath path);

}  // namespace vmt

#endif  // VMT_CONFIRMATION_EVIDENCE_HPP
