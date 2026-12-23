#ifndef NAM_MAP_MANAGEMENT_HPP
#define NAM_MAP_MANAGEMENT_HPP

// Bounded landmark map management (NAM-A5).
//
// Pure bookkeeping + deterministic lexicographic ranking: no OpenCV, no ROS and
// no covariance decomposition. The estimator remains authoritative for which
// landmarks exist; this module only decides which ones may be replaced when a
// validated birth needs the capacity.

#include "landmark_index.hpp"
#include "timestamp.hpp"
#include "visual_frame_observations.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace nam
{

enum class LandmarkVisibilityStatus : std::uint8_t
{
  Unknown = 0,
  Inside,
  NearBoundary,  // inside, predicted to exit within Visibility_horizon_s
  Outside,
  Behind,
  Invalid
};

enum class LandmarkRemovalReason : std::uint8_t
{
  None = 0,
  InvalidGeometry,
  PersistentlyLostVisible,
  OldOutOfView,
  CapacityReplacement,
  PersistentlyWeak
};

constexpr std::size_t kLandmarkRemovalReasonCount = 6;

// Sentinel for "no exit predicted" (no usable image motion).
constexpr double kNoExpectedExitS = 1.0e9;

struct LandmarkManagementRecord
{
  LandmarkId id{};
  Timestamp init_stamp{};
  Timestamp last_track_stamp{};
  // Equals init_stamp until the first accepted correction.
  Timestamp last_correction_stamp{};
  std::uint32_t successful_observations{};
  std::uint32_t consec_track_fail_when_expected_visible{};
  std::uint32_t consec_correction_rejects{};
  LandmarkVisibilityStatus visibility{LandmarkVisibilityStatus::Unknown};
  bool currently_tracked{false};
};

struct MapManagementConfig
{
  bool Map_management_enable{true};
  bool Motion_priority_enable{true};
  double Visibility_horizon_s{0.4};
  // Consecutive expected-visible track failures (or correction rejects).
  int Track_fail_tolerance{8};
  double Recent_observe_retain_s{3.0};
  int Max_replacements_per_frame{4};
  double Min_replacement_lifetime_s{1.0};
  int Min_successful_observations_protect{3};

  bool is_valid() const;
};

struct LandmarkUtilitySnapshot
{
  LandmarkId id{};
  LandmarkManagementRecord rec{};
  // Last known / predicted pixel; NaN when unknown.
  double u{std::numeric_limits<double>::quiet_NaN()};
  double v{std::numeric_limits<double>::quiet_NaN()};
  double expected_exit_s{kNoExpectedExitS};
  // Outputs of assess_landmark_removal(); higher rank = remove first, 0 = keep.
  int removal_priority_rank{0};
  LandmarkRemovalReason suggested_reason{LandmarkRemovalReason::None};
};

struct MapManagementDiagnostics
{
  std::uint64_t removals{};
  std::uint64_t births_after_replace{};
  std::uint64_t capacity_deferred{};     // validated births not admitted
  std::uint64_t protected_skips{};       // protected landmarks passed over
  std::uint64_t transaction_failures{};  // remove+augment rolled back
  // Indexed by LandmarkRemovalReason underlying value.
  std::array<std::uint64_t, kLandmarkRemovalReasonCount> removals_by_reason{};
};

// True when the landmark must not be replaced: younger than the minimum
// lifetime, or established (tracked + recently corrected + enough observations
// and not persistently rejected). Invalid geometry overrides protection.
bool landmark_is_protected(
  const LandmarkUtilitySnapshot & snapshot,
  const MapManagementConfig & cfg,
  Timestamp now);

// Fills removal_priority_rank / suggested_reason.
void assess_landmark_removal(
  LandmarkUtilitySnapshot & snapshot,
  const MapManagementConfig & cfg,
  Timestamp now);

// Deterministic lexicographic selection of at most
// min(slots_needed, Max_replacements_per_frame) landmarks. Tiers, first removed
// to last:
//   1. invalid geometry
//   2. persistently lost while expected visible
//   3. out of view for longer than Recent_observe_retain_s
//   4. persistently rejected by the correction
//   5. out of view more recently
//   6. untracked with unknown visibility beyond the retention window
//   7. tracked but about to leave the image, and not yet established
// Landmarks matching no tier are never returned. Ranks are recomputed here;
// input order does not affect the result.
std::vector<LandmarkId> select_landmarks_for_removal(
  const std::vector<LandmarkUtilitySnapshot> & candidates,
  std::size_t slots_needed,
  const MapManagementConfig & cfg,
  Timestamp now,
  std::vector<LandmarkRemovalReason> * reasons_out = nullptr);

// Time until a pixel moving at (du, dv) [px/s] leaves the image; 0 if already
// outside, kNoExpectedExitS if it is not moving or inputs are not finite.
double estimate_time_to_exit_s(
  double u, double v, double du_px_s, double dv_px_s, int width, int height);

// Per-landmark lifecycle bookkeeping, bounded by the estimator capacity.
class LandmarkManagementTable
{
public:
  // capacity = Max_landmarks.
  explicit LandmarkManagementTable(std::size_t capacity = 0);

  std::size_t capacity() const { return capacity_; }
  std::size_t size() const { return records_.size(); }

  const LandmarkManagementRecord * find(LandmarkId id) const;

  // Ascending LandmarkId.
  std::vector<LandmarkId> ids() const;

  // Creates or resets a record. False if id is 0 or the table is full.
  bool upsert_on_birth(LandmarkId id, Timestamp stamp);

  // The note_* methods ignore unknown ids.
  void note_track_success(
    LandmarkId id, Timestamp stamp,
    LandmarkVisibilityStatus visibility = LandmarkVisibilityStatus::Inside);
  void note_track_fail_expected_visible(
    LandmarkId id,
    LandmarkVisibilityStatus visibility = LandmarkVisibilityStatus::Inside);
  // Not tracked and not expected to be: no evidence against the landmark.
  void note_out_of_view(
    LandmarkId id,
    LandmarkVisibilityStatus visibility = LandmarkVisibilityStatus::Outside);
  void note_correction_accept(LandmarkId id, Timestamp stamp);
  void note_correction_reject(LandmarkId id);

  bool erase(LandmarkId id);
  void retain_only(const std::vector<LandmarkId> & ids);

  // Aligns the table with the authoritative landmark set: drops stale records
  // and creates missing ones (landmarks not born through the orchestrator).
  void sync(const std::vector<LandmarkId> & authoritative_ids, Timestamp stamp);

  void clear() { records_.clear(); }

private:
  std::size_t capacity_;
  std::unordered_map<LandmarkId, LandmarkManagementRecord> records_;

  LandmarkManagementRecord * find_mutable(LandmarkId id);
};

// Records per-landmark accept / reject outcomes of one VisualFrame correction.
// A failed joint update is not evidence against individual landmarks.
void note_visual_correction_outcomes(
  LandmarkManagementTable & table,
  const VisualFrameObservations & frame,
  const VisualFrameCorrectionResult & result);

const char * to_string(LandmarkVisibilityStatus s);
const char * to_string(LandmarkRemovalReason r);

}  // namespace nam

#endif  // NAM_MAP_MANAGEMENT_HPP
