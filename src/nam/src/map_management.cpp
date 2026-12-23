#include "map_management.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace nam
{
namespace
{

// Removal tiers (higher = removed first). See select_landmarks_for_removal().
constexpr int kRankKeep = 0;
constexpr int kRankExitingUnestablished = 10;
constexpr int kRankUnknownStale = 20;
constexpr int kRankRecentOutOfView = 30;
constexpr int kRankWeak = 40;
constexpr int kRankOldOutOfView = 50;
constexpr int kRankLostVisible = 60;
constexpr int kRankInvalid = 70;

// Image speed below which no exit is predicted [px/s].
constexpr double kMinExitSpeedPxS = 1.0e-6;

double age_s(Timestamp now, Timestamp then)
{
  return now <= then ? 0.0 : static_cast<double>(now - then) * 1.0e-9;
}

bool nonnegative_finite(double x)
{
  return std::isfinite(x) && x >= 0.0;
}

bool out_of_view(LandmarkVisibilityStatus v)
{
  return v == LandmarkVisibilityStatus::Outside ||
         v == LandmarkVisibilityStatus::Behind;
}

bool persistently_rejected(
  const LandmarkManagementRecord & rec, const MapManagementConfig & cfg)
{
  return rec.consec_correction_rejects >=
         static_cast<std::uint32_t>(cfg.Track_fail_tolerance);
}

// Strict weak ordering: true when a should be removed before b.
bool removed_before(
  const LandmarkUtilitySnapshot & a, const LandmarkUtilitySnapshot & b)
{
  if (a.removal_priority_rank != b.removal_priority_rank) {
    return a.removal_priority_rank > b.removal_priority_rank;
  }
  const LandmarkManagementRecord & ra = a.rec;
  const LandmarkManagementRecord & rb = b.rec;
  if (a.removal_priority_rank == kRankLostVisible &&
      ra.consec_track_fail_when_expected_visible !=
        rb.consec_track_fail_when_expected_visible)
  {
    return ra.consec_track_fail_when_expected_visible >
           rb.consec_track_fail_when_expected_visible;
  }
  if (ra.last_track_stamp != rb.last_track_stamp) {
    return ra.last_track_stamp < rb.last_track_stamp;
  }
  if (a.expected_exit_s != b.expected_exit_s) {
    return a.expected_exit_s < b.expected_exit_s;
  }
  if (ra.successful_observations != rb.successful_observations) {
    return ra.successful_observations < rb.successful_observations;
  }
  return a.id < b.id;
}

}  // namespace

const char * to_string(LandmarkVisibilityStatus s)
{
  switch (s) {
    case LandmarkVisibilityStatus::Unknown: return "Unknown";
    case LandmarkVisibilityStatus::Inside: return "Inside";
    case LandmarkVisibilityStatus::NearBoundary: return "NearBoundary";
    case LandmarkVisibilityStatus::Outside: return "Outside";
    case LandmarkVisibilityStatus::Behind: return "Behind";
    case LandmarkVisibilityStatus::Invalid: return "Invalid";
  }
  return "Unknown";
}

const char * to_string(LandmarkRemovalReason r)
{
  switch (r) {
    case LandmarkRemovalReason::None: return "None";
    case LandmarkRemovalReason::InvalidGeometry: return "InvalidGeometry";
    case LandmarkRemovalReason::PersistentlyLostVisible:
      return "PersistentlyLostVisible";
    case LandmarkRemovalReason::OldOutOfView: return "OldOutOfView";
    case LandmarkRemovalReason::CapacityReplacement: return "CapacityReplacement";
    case LandmarkRemovalReason::PersistentlyWeak: return "PersistentlyWeak";
  }
  return "Unknown";
}

bool MapManagementConfig::is_valid() const
{
  return nonnegative_finite(Visibility_horizon_s) && Track_fail_tolerance > 0 &&
         nonnegative_finite(Recent_observe_retain_s) &&
         Max_replacements_per_frame > 0 &&
         nonnegative_finite(Min_replacement_lifetime_s) &&
         Min_successful_observations_protect >= 0;
}

bool landmark_is_protected(
  const LandmarkUtilitySnapshot & snapshot,
  const MapManagementConfig & cfg,
  Timestamp now)
{
  const LandmarkManagementRecord & rec = snapshot.rec;
  if (rec.visibility == LandmarkVisibilityStatus::Invalid) {
    return false;
  }
  if (age_s(now, rec.init_stamp) < cfg.Min_replacement_lifetime_s) {
    return true;
  }
  const bool recently_corrected =
    rec.last_correction_stamp > rec.init_stamp &&
    age_s(now, rec.last_correction_stamp) <= cfg.Recent_observe_retain_s;
  return rec.currently_tracked && recently_corrected &&
         !persistently_rejected(rec, cfg) &&
         rec.successful_observations >=
         static_cast<std::uint32_t>(cfg.Min_successful_observations_protect);
}

void assess_landmark_removal(
  LandmarkUtilitySnapshot & snapshot,
  const MapManagementConfig & cfg,
  Timestamp now)
{
  const auto assign = [&snapshot](int rank, LandmarkRemovalReason reason) {
      snapshot.removal_priority_rank = rank;
      snapshot.suggested_reason = reason;
    };
  const LandmarkManagementRecord & rec = snapshot.rec;
  assign(kRankKeep, LandmarkRemovalReason::None);

  if (rec.visibility == LandmarkVisibilityStatus::Invalid) {
    assign(kRankInvalid, LandmarkRemovalReason::InvalidGeometry);
    return;
  }
  if (landmark_is_protected(snapshot, cfg, now)) {
    return;
  }
  const bool stale = !rec.currently_tracked &&
                     age_s(now, rec.last_track_stamp) > cfg.Recent_observe_retain_s;
  const bool gone = !rec.currently_tracked && out_of_view(rec.visibility);
  if (!rec.currently_tracked &&
      rec.consec_track_fail_when_expected_visible >=
      static_cast<std::uint32_t>(cfg.Track_fail_tolerance))
  {
    assign(kRankLostVisible, LandmarkRemovalReason::PersistentlyLostVisible);
  } else if (gone && stale) {
    assign(kRankOldOutOfView, LandmarkRemovalReason::OldOutOfView);
  } else if (persistently_rejected(rec, cfg)) {
    assign(kRankWeak, LandmarkRemovalReason::PersistentlyWeak);
  } else if (gone) {
    assign(kRankRecentOutOfView, LandmarkRemovalReason::CapacityReplacement);
  } else if (stale && rec.visibility == LandmarkVisibilityStatus::Unknown) {
    assign(kRankUnknownStale, LandmarkRemovalReason::CapacityReplacement);
  } else if (rec.currently_tracked &&
    rec.visibility == LandmarkVisibilityStatus::NearBoundary &&
    snapshot.expected_exit_s <= cfg.Visibility_horizon_s)
  {
    assign(kRankExitingUnestablished, LandmarkRemovalReason::CapacityReplacement);
  }
}

std::vector<LandmarkId> select_landmarks_for_removal(
  const std::vector<LandmarkUtilitySnapshot> & candidates,
  std::size_t slots_needed,
  const MapManagementConfig & cfg,
  Timestamp now,
  std::vector<LandmarkRemovalReason> * reasons_out)
{
  std::vector<LandmarkId> out;
  if (reasons_out != nullptr) {
    reasons_out->clear();
  }
  if (slots_needed == 0 || !cfg.Map_management_enable || !cfg.is_valid()) {
    return out;
  }

  std::vector<LandmarkUtilitySnapshot> ranked;
  ranked.reserve(candidates.size());
  for (LandmarkUtilitySnapshot s : candidates) {
    if (s.id == 0) {
      continue;
    }
    if (std::isnan(s.expected_exit_s)) {
      s.expected_exit_s = kNoExpectedExitS;
    }
    assess_landmark_removal(s, cfg, now);
    if (s.removal_priority_rank > kRankKeep) {
      ranked.push_back(s);
    }
  }
  std::sort(ranked.begin(), ranked.end(), removed_before);

  const std::size_t n = std::min(
    {slots_needed, static_cast<std::size_t>(cfg.Max_replacements_per_frame),
      ranked.size()});
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    out.push_back(ranked[i].id);
    if (reasons_out != nullptr) {
      reasons_out->push_back(ranked[i].suggested_reason);
    }
  }
  return out;
}

double estimate_time_to_exit_s(
  double u, double v, double du_px_s, double dv_px_s, int width, int height)
{
  if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(du_px_s) ||
      !std::isfinite(dv_px_s) || width <= 0 || height <= 0)
  {
    return kNoExpectedExitS;
  }
  const double u_max = static_cast<double>(width - 1);
  const double v_max = static_cast<double>(height - 1);
  if (u < 0.0 || v < 0.0 || u > u_max || v > v_max) {
    return 0.0;
  }
  const auto axis_exit = [](double x, double x_max, double rate) {
      if (std::abs(rate) < kMinExitSpeedPxS) {
        return kNoExpectedExitS;
      }
      return (rate > 0.0 ? x_max - x : x) / std::abs(rate);
    };
  return std::min(
    {axis_exit(u, u_max, du_px_s), axis_exit(v, v_max, dv_px_s),
      kNoExpectedExitS});
}

LandmarkManagementTable::LandmarkManagementTable(std::size_t capacity)
: capacity_(capacity)
{
}

const LandmarkManagementRecord * LandmarkManagementTable::find(LandmarkId id) const
{
  const auto it = records_.find(id);
  return it == records_.end() ? nullptr : &it->second;
}

LandmarkManagementRecord * LandmarkManagementTable::find_mutable(LandmarkId id)
{
  const auto it = records_.find(id);
  return it == records_.end() ? nullptr : &it->second;
}

std::vector<LandmarkId> LandmarkManagementTable::ids() const
{
  std::vector<LandmarkId> out;
  out.reserve(records_.size());
  for (const auto & kv : records_) {
    out.push_back(kv.first);
  }
  std::sort(out.begin(), out.end());
  return out;
}

bool LandmarkManagementTable::upsert_on_birth(LandmarkId id, Timestamp stamp)
{
  if (id == 0 || (records_.count(id) == 0 && records_.size() >= capacity_)) {
    return false;
  }
  LandmarkManagementRecord rec;
  rec.id = id;
  rec.init_stamp = stamp;
  rec.last_track_stamp = stamp;
  rec.last_correction_stamp = stamp;
  rec.successful_observations = 1;
  rec.visibility = LandmarkVisibilityStatus::Inside;
  rec.currently_tracked = true;
  records_[id] = rec;
  return true;
}

void LandmarkManagementTable::note_track_success(
  LandmarkId id, Timestamp stamp, LandmarkVisibilityStatus visibility)
{
  if (LandmarkManagementRecord * rec = find_mutable(id)) {
    rec->last_track_stamp = stamp;
    ++rec->successful_observations;
    rec->consec_track_fail_when_expected_visible = 0;
    rec->visibility = visibility;
    rec->currently_tracked = true;
  }
}

void LandmarkManagementTable::note_track_fail_expected_visible(
  LandmarkId id, LandmarkVisibilityStatus visibility)
{
  if (LandmarkManagementRecord * rec = find_mutable(id)) {
    ++rec->consec_track_fail_when_expected_visible;
    rec->visibility = visibility;
    rec->currently_tracked = false;
  }
}

void LandmarkManagementTable::note_out_of_view(
  LandmarkId id, LandmarkVisibilityStatus visibility)
{
  if (LandmarkManagementRecord * rec = find_mutable(id)) {
    rec->visibility = visibility;
    rec->currently_tracked = false;
  }
}

void LandmarkManagementTable::note_correction_accept(LandmarkId id, Timestamp stamp)
{
  if (LandmarkManagementRecord * rec = find_mutable(id)) {
    rec->last_correction_stamp = stamp;
    rec->consec_correction_rejects = 0;
  }
}

void LandmarkManagementTable::note_correction_reject(LandmarkId id)
{
  if (LandmarkManagementRecord * rec = find_mutable(id)) {
    ++rec->consec_correction_rejects;
  }
}

bool LandmarkManagementTable::erase(LandmarkId id)
{
  return records_.erase(id) > 0;
}

void LandmarkManagementTable::retain_only(const std::vector<LandmarkId> & ids)
{
  const std::unordered_set<LandmarkId> keep(ids.begin(), ids.end());
  for (auto it = records_.begin(); it != records_.end();) {
    if (keep.count(it->first) == 0) {
      it = records_.erase(it);
    } else {
      ++it;
    }
  }
}

void LandmarkManagementTable::sync(
  const std::vector<LandmarkId> & authoritative_ids, Timestamp stamp)
{
  retain_only(authoritative_ids);
  for (LandmarkId id : authoritative_ids) {
    if (records_.count(id) == 0) {
      upsert_on_birth(id, stamp);
    }
  }
}

void note_visual_correction_outcomes(
  LandmarkManagementTable & table,
  const VisualFrameObservations & frame,
  const VisualFrameCorrectionResult & result)
{
  for (const VisualObservation & obs : frame.observations) {
    if (obs.eligibility != VisualObservationEligibility::Eligible) {
      table.note_correction_reject(obs.landmark_id);
    } else if (result.accepted_corrections > 0) {
      table.note_correction_accept(obs.landmark_id, frame.acquisition_stamp);
    }
  }
}

}  // namespace nam
