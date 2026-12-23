#include "landmark_init_orchestrator.hpp"

#include "delayed_triangulation.hpp"
#include "visual_measurements.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>

namespace nam
{

namespace
{

void tally_reject(LandmarkInitDiagnostics & d, TriangulationStatus st)
{
  switch (st) {
    case TriangulationStatus::InsufficientParallax:
      ++d.rejected_parallax;
      break;
    case TriangulationStatus::InsufficientBaseline:
      ++d.rejected_baseline;
      break;
    case TriangulationStatus::CapacityUnavailable:
      ++d.capacity_blocks;
      break;
    default:
      ++d.rejected_other;
      break;
  }
}

void tally_reject(LandmarkInitDiagnostics & d, ProgressiveInitStatus st)
{
  switch (st) {
    case ProgressiveInitStatus::Accumulating:
    case ProgressiveInitStatus::Ready:
      break;
    case ProgressiveInitStatus::RejectedInsufficient:
      ++d.rejected_parallax;
      break;
    case ProgressiveInitStatus::RejectedInvalid:
    case ProgressiveInitStatus::RejectedUnstable:
      ++d.rejected_other;
      break;
  }
}

// Replaces the raw triangulation in `prod` by the filtered position, linearized
// at the current camera. The filtered parallax sets the depth stddev.
bool rebuild_product_at(
  const arma::vec::fixed<3> & m_birth, double alpha_f,
  const NavigationFilter & filter, const CameraModelConfig & camera,
  const LandmarkInitializationConfig & cfg, LandmarkInitProduct & prod)
{
  LandmarkProjection proj;
  if (!project_landmark(filter.state(), m_birth, camera, proj) ||
      !projection_is_geometrically_valid(proj.status))
  {
    return false;
  }
  TriangulationResult geometry = prod.geometry;
  geometry.position_world = m_birth;
  geometry.depth_current_m = proj.m_C(2);
  geometry.parallax_rad = alpha_f;
  if (!build_initialization_covariance(
        filter.augmented_covariance(), filter.state(), camera, geometry,
        proj.pixel(0), proj.pixel(1), cfg, prod.cross_covariance,
        prod.landmark_covariance, prod.J_R, prod.R_cond))
  {
    return false;
  }
  prod.geometry = geometry;
  prod.position_world = m_birth;
  return true;
}

LandmarkVisibilityStatus visibility_from_projection(visual::MappedVisibility v)
{
  switch (v) {
    case visual::MappedVisibility::ValidInsideImage:
      return LandmarkVisibilityStatus::Inside;
    case visual::MappedVisibility::ValidOutsideImage:
    case visual::MappedVisibility::InvalidDistortionDomain:
      return LandmarkVisibilityStatus::Outside;
    case visual::MappedVisibility::BehindCamera:
    case visual::MappedVisibility::NearZeroDepth:
      return LandmarkVisibilityStatus::Behind;
    case visual::MappedVisibility::InvalidGeometry:
    case visual::MappedVisibility::Nonfinite:
      return LandmarkVisibilityStatus::Invalid;
    case visual::MappedVisibility::Unreliable:
      break;
  }
  return LandmarkVisibilityStatus::Unknown;
}

using ProjectionIndex =
  std::unordered_map<LandmarkId, const visual::MappedLandmarkProjection *>;

ProjectionIndex index_projections(const visual::MappedProjectionBatch & batch)
{
  ProjectionIndex out;
  out.reserve(batch.projections.size());
  for (const auto & p : batch.projections) {
    out[p.landmark_id] = &p;
  }
  return out;
}

double exit_time_s(
  double u, double v, const visual::ImageMotionEstimate & motion,
  const CameraIntrinsics & K)
{
  return motion.valid
         ? estimate_time_to_exit_s(
    u, v, motion.mean_du, motion.mean_dv, K.width, K.height)
         : kNoExpectedExitS;
}

std::vector<LandmarkUtilitySnapshot> build_utility_snapshots(
  const NavigationFilter & filter,
  const visual::CandidateTrackRegistry & registry,
  const MapManagementContext & management,
  const CameraIntrinsics & intrinsics)
{
  ProjectionIndex by_id;
  if (management.projections != nullptr) {
    by_id = index_projections(*management.projections);
  }
  std::vector<LandmarkUtilitySnapshot> out;
  out.reserve(filter.landmark_count());
  for (const LandmarkSlot & slot : filter.landmark_slots()) {
    const LandmarkManagementRecord * rec = management.table.find(slot.id);
    if (rec == nullptr) {
      continue;
    }
    LandmarkUtilitySnapshot s;
    s.id = slot.id;
    s.rec = *rec;
    const visual::MappedTrack * mt = registry.find_mapped_by_landmark(slot.id);
    const auto it = by_id.find(slot.id);
    if (rec->currently_tracked && mt != nullptr) {
      s.u = mt->u;
      s.v = mt->v;
    } else if (it != by_id.end()) {
      s.u = it->second->u;
      s.v = it->second->v;
    }
    s.expected_exit_s =
      exit_time_s(s.u, s.v, management.image_motion, intrinsics);
    out.push_back(s);
  }
  return out;
}

}  // namespace

void update_landmark_management_from_frontend(
  LandmarkManagementTable & table,
  const visual::MappedProjectionBatch & projections,
  const visual::ImageMotionEstimate & image_motion,
  const visual::CandidateTrackRegistry & registry,
  const visual::ExclusionMask & target_exclusion,
  const CameraIntrinsics & intrinsics,
  const MapManagementConfig & cfg,
  Timestamp stamp)
{
  const ProjectionIndex by_id = index_projections(projections);
  const bool have_target_mask =
    target_exclusion.present &&
    target_exclusion.mask.cols == intrinsics.width &&
    target_exclusion.mask.rows == intrinsics.height;

  for (LandmarkId id : table.ids()) {
    LandmarkVisibilityStatus vis = LandmarkVisibilityStatus::Unknown;
    double u = std::numeric_limits<double>::quiet_NaN();
    double v = u;
    const auto it = by_id.find(id);
    if (it != by_id.end()) {
      vis = visibility_from_projection(it->second->visibility);
      u = it->second->u;
      v = it->second->v;
    }

    const visual::MappedTrack * mt = registry.find_mapped_by_landmark(id);
    const bool tracked =
      mt != nullptr && mt->state == visual::MappedTrackState::ActiveMapped &&
      mt->latest_stamp == stamp;
    if (tracked) {
      u = mt->u;
      v = mt->v;
    }
    if (vis == LandmarkVisibilityStatus::Inside &&
        exit_time_s(u, v, image_motion, intrinsics) <= cfg.Visibility_horizon_s)
    {
      vis = LandmarkVisibilityStatus::NearBoundary;
    }

    if (tracked) {
      table.note_track_success(id, stamp, vis);
      continue;
    }
    const bool inside = vis == LandmarkVisibilityStatus::Inside ||
                        vis == LandmarkVisibilityStatus::NearBoundary;
    if (!inside) {
      table.note_out_of_view(id, vis);
    } else if (have_target_mask &&
      !visual::pixel_eligible(target_exclusion.mask, u, v))
    {
      table.note_out_of_view(id, LandmarkVisibilityStatus::Unknown);
    } else {
      table.note_track_fail_expected_visible(id, vis);
    }
  }
}

std::size_t run_autonomous_landmark_initialization(
  NavigationFilter & filter,
  visual::CandidateTrackRegistry & registry,
  CameraPoseHistory & pose_history,
  const CameraModelConfig & camera,
  Timestamp current_stamp,
  const LandmarkInitializationConfig & cfg,
  LandmarkId & next_landmark_id_io,
  LandmarkInitDiagnostics & diag_inout,
  std::vector<visual::TrackId> * promoted_tracks_out,
  MapManagementContext * management,
  ProgressiveInitBank * progressive_bank,
  std::vector<LandmarkBirthTelemetry> * births_out)
{
  if (!cfg.Landmark_init_enable || !cfg.is_valid() || !filter.is_initialized()) {
    return 0;
  }
  const bool managed = management != nullptr &&
                       management->config.Map_management_enable &&
                       management->config.is_valid();
  const std::size_t n_max = filter.max_landmarks();
  if (n_max == 0 || (!managed && filter.landmark_count() >= n_max)) {
    ++diag_inout.capacity_blocks;
    return 0;
  }

  std::size_t max_births = static_cast<std::size_t>(cfg.max_grouped_births_per_frame);
  if (managed) {
    // Every admitted birth must also get a mapped track, or it would occupy the
    // map without ever being corrected.
    const std::size_t track_cap = static_cast<std::size_t>(
      std::max(0, registry.config().Feature_max_mapped_tracks));
    const std::size_t n_active = registry.active_mapped_count();
    max_births = std::min(
      {max_births, n_max, track_cap > n_active ? track_cap - n_active : 0});
  } else {
    max_births = std::min(max_births, n_max - filter.landmark_count());
  }

  std::vector<GroupedLandmarkBirth> births;
  std::vector<visual::TrackId> birth_tracks;
  std::vector<LandmarkBirthTelemetry> telemetry;
  births.reserve(max_births);
  const bool progressive =
    cfg.progressive.Progressive_init_enable && progressive_bank != nullptr;

  int attempts = 0;
  // Oldest first (largest parallax).
  std::vector<const visual::CandidateTrack *> candidates = registry.active_tracks();
  if (managed && management->config.Motion_priority_enable) {
    // Soft preference: a landmark leaving the image before it may be replaced
    // only blocks capacity, so try longer-lived candidates first.
    std::stable_partition(
      candidates.begin(), candidates.end(),
      [&](const visual::CandidateTrack * t) {
        return t != nullptr &&
               exit_time_s(t->u, t->v, management->image_motion, camera.intrinsics) >=
               management->config.Min_replacement_lifetime_s;
      });
  }

  for (const visual::CandidateTrack * trp : candidates) {
    if (trp == nullptr) {
      continue;
    }
    if (attempts >= cfg.max_init_attempts_per_frame) {
      break;
    }
    if (!progressive && births.size() >= max_births) {
      break;
    }

    const visual::CandidateTrack & tr = *trp;
    if (tr.state != visual::CandidateTrackState::ActiveCandidate) {
      continue;
    }
    if (static_cast<int>(tr.history.size()) < cfg.triangulation.min_observations) {
      continue;
    }
    if (tr.latest_stamp != current_stamp) {
      continue;
    }

    LandmarkInitCandidate cand;
    cand.proposed_id = next_landmark_id_io;
    cand.views.reserve(tr.history.size());
    for (const auto & obs : tr.history) {
      // A track older than the pose history would otherwise be rejected on every
      // frame and, being oldest, use up the bounded attempts of all others.
      if (managed && !pose_history.find(obs.acquisition_stamp).has_value()) {
        continue;
      }
      TriangulationView v;
      v.acquisition_stamp = obs.acquisition_stamp;
      v.frame_sequence = 0;
      v.calibration_generation = obs.calibration_generation;
      v.u = obs.u;
      v.v = obs.v;
      v.target_excluded = false;
      cand.views.push_back(v);
    }

    ++attempts;
    ++diag_inout.attempts;
    auto prod = evaluate_landmark_initialization(
      cand, pose_history, filter.augmented_covariance(), filter.state(), camera,
      cfg);
    if (prod.status != TriangulationStatus::Eligible) {
      tally_reject(diag_inout, prod.status);
      continue;
    }

    LandmarkBirthTelemetry tel;
    tel.parallax_raw_rad = prod.geometry.parallax_rad;
    tel.depth_current_m = prod.geometry.depth_current_m;
    tel.reprojection_rmse_px = prod.geometry.reprojection_rmse_px;
    if (!cand.views.empty()) {
      tel.stamp_anchor = cand.views.front().acquisition_stamp;
      tel.u_anchor = cand.views.front().u;
      tel.v_anchor = cand.views.front().v;
      tel.u_curr = cand.views.back().u;
      tel.v_curr = cand.views.back().v;
    }
    if (progressive) {
      arma::vec::fixed<3> m_birth;
      ProgressiveInitRecord rec;
      const ProgressiveInitStatus pst = progressive_bank->update(
        tr.id, prod.geometry, pose_history, camera, cand.views, current_stamp,
        &m_birth, &rec);
      if (pst != ProgressiveInitStatus::Ready) {
        tally_reject(diag_inout, pst);
        continue;
      }
      if (births.size() >= max_births) {
        continue;  // stays Ready in the bank for a later frame
      }
      if (!rebuild_product_at(m_birth, rec.alpha_f, filter, camera, cfg, prod)) {
        ++diag_inout.rejected_other;
        continue;
      }
      tel.rho_filtered = rec.rho_f;
      tel.alpha_filtered = rec.alpha_f;
      tel.valid_count = rec.valid_count;
      tel.depth_current_m = prod.geometry.depth_current_m;
    }

    // Promotion-only motion gates (QA-A1b velocity, QA-A1c tilt rate). Filters /
    // tracks keep updating; Ready records stay until a later eligible frame.
    {
      const NavigationState nav = filter.state();
      const arma::vec::fixed<3> v_w = nav.velocity_world();
      const arma::vec::fixed<3> w_b = nav.omega_body();
      const double v_h =
        std::sqrt(v_w(0) * v_w(0) + v_w(1) * v_w(1));
      const double tilt_rate =
        std::sqrt(w_b(0) * w_b(0) + w_b(1) * w_b(1));
      tel.v_horizontal_mps = v_h;
      tel.tilt_rate_radps = tilt_rate;
      if (
        cfg.Landmark_init_min_velocity_mps > 0.0 &&
        !(v_h >= cfg.Landmark_init_min_velocity_mps))
      {
        ++diag_inout.velocity_deferred;
        continue;
      }
      if (
        cfg.Landmark_init_max_tilt_rate_radps > 0.0 &&
        !(tilt_rate <= cfg.Landmark_init_max_tilt_rate_radps))
      {
        ++diag_inout.tilt_rate_deferred;
        continue;
      }
    }

    tel.stamp = current_stamp;
    tel.track_id = tr.id;
    tel.landmark_id = prod.landmark_id;
    tel.position = prod.position_world;
    telemetry.push_back(tel);

    GroupedLandmarkBirth b;
    b.id = prod.landmark_id;
    b.position = prod.position_world;
    b.J_R = prod.J_R;
    b.R_cond = prod.R_cond;
    births.push_back(b);
    birth_tracks.push_back(tr.id);
    ++next_landmark_id_io;
  }

  if (births.empty()) {
    return 0;
  }

  // Grouped replacement: free exactly the slots the births need, or shrink the
  // birth group to what can be freed.
  std::vector<LandmarkId> removed;
  std::vector<LandmarkRemovalReason> removal_reasons;
  const std::size_t n_landmarks = filter.landmark_count();
  if (managed && n_landmarks + births.size() > n_max) {
    const std::size_t required = n_landmarks + births.size() - n_max;
    const auto snapshots =
      build_utility_snapshots(filter, registry, *management, camera.intrinsics);
    removed = select_landmarks_for_removal(
      snapshots, required, management->config, current_stamp, &removal_reasons);
    management->diagnostics.protected_skips += static_cast<std::uint64_t>(
      std::count_if(
        snapshots.begin(), snapshots.end(),
        [&](const LandmarkUtilitySnapshot & s) {
          return landmark_is_protected(s, management->config, current_stamp);
        }));
    if (removed.size() < required) {
      const std::size_t deferred = required - removed.size();
      management->diagnostics.capacity_deferred += deferred;
      ++diag_inout.capacity_blocks;
      births.resize(births.size() - deferred);
      birth_tracks.resize(births.size());
      telemetry.resize(births.size());
      next_landmark_id_io -= static_cast<LandmarkId>(deferred);
      if (births.empty()) {
        return 0;
      }
    }
  }

  LandmarkAugmentResult ar;
  if (removed.empty()) {
    ar = filter.augment_landmarks_grouped(births, cfg.fast_construction_psd_checks);
  } else {
    // Commit removal and augmentation together: a rejected birth group must not
    // cost the map its existing landmarks.
    NavigationFilter trial = filter;
    if (trial.remove_landmarks(removed).status == LandmarkRemoveStatus::Accepted) {
      ar = trial.augment_landmarks_grouped(births, cfg.fast_construction_psd_checks);
    } else {
      ar.status = LandmarkAugmentStatus::InvalidInput;
    }
    if (ar.status == LandmarkAugmentStatus::Accepted) {
      filter = std::move(trial);
    } else {
      ++management->diagnostics.transaction_failures;
    }
  }
  if (ar.status != LandmarkAugmentStatus::Accepted) {
    if (ar.status == LandmarkAugmentStatus::CapacityExceeded) {
      ++diag_inout.capacity_blocks;
    } else {
      ++diag_inout.rejected_other;
    }
    next_landmark_id_io -= static_cast<LandmarkId>(births.size());
    return 0;
  }

  if (managed) {
    MapManagementDiagnostics & md = management->diagnostics;
    for (std::size_t i = 0; i < removed.size(); ++i) {
      registry.retire_landmark(removed[i]);
      management->table.erase(removed[i]);
      ++md.removals_by_reason[static_cast<std::size_t>(removal_reasons[i])];
    }
    md.removals += removed.size();
    if (!removed.empty()) {
      md.births_after_replace += births.size();
    }
    for (const GroupedLandmarkBirth & b : births) {
      management->table.upsert_on_birth(b.id, current_stamp);
    }
  }

  if (births_out != nullptr) {
    *births_out = std::move(telemetry);
  }

  std::size_t n_ok = 0;
  for (std::size_t i = 0; i < births.size(); ++i) {
    if (progressive) {
      progressive_bank->erase(birth_tracks[i]);
    }
    const auto st = registry.associate_candidate_to_landmark(
      birth_tracks[i], births[i].id, /*landmark_exists_in_estimator=*/true);
    if (st == visual::AssociateStatus::Ok) {
      ++n_ok;
      ++diag_inout.successes;
      if (promoted_tracks_out != nullptr) {
        promoted_tracks_out->push_back(birth_tracks[i]);
      }
    } else {
      ++diag_inout.rejected_other;
    }
  }
  return n_ok;
}

}  // namespace nam
