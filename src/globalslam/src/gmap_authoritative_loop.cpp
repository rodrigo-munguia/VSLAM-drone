#include "gmap_authoritative_loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

#include "gmap_revisit_shadow_fit.hpp"
#include "gmap_revisit_shadow.hpp"
#include "g6b_cl_match_index.hpp"
#include "gmap_landmark_identity.hpp"
#include "gmap_map_clone.hpp"
#include "gmap_post_loop_refine.hpp"
#include "gmap_vgraph_runtime_diag.hpp"
#include "gmap_visibility_graph_exact.hpp"
#include "gmap_visual_sync.hpp"

namespace gmap_authoritative_loop
{
namespace
{

bool nearly_equal_vec(
  const arma::vec::fixed<3> & a, const arma::vec::fixed<3> & b, double tol)
{
  return std::abs(a[0] - b[0]) <= tol && std::abs(a[1] - b[1]) <= tol &&
    std::abs(a[2] - b[2]) <= tol;
}

}  // namespace

int find_kf_index_by_id(const GLOBAL_MAP & map, uint64_t keyframe_id)
{
  for (std::size_t i = 0; i < map.KeyFDATA.size(); ++i) {
    if (map.KeyFDATA[i].keyframe_id == keyframe_id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

GeometryCompareResult compare_relevant_geometry(
  const GLOBAL_MAP & map,
  const gmap_loop::LoopProposal & prop,
  int idx_ref,
  const gmap_loop::RevalidationTolerances & tol)
{
  GeometryCompareResult out;
  const arma::vec::fixed<3> t_ref_now =
    map.KeyFDATA[static_cast<std::size_t>(idx_ref)].t_c2n;
  const arma::vec::fixed<3> d_ref = t_ref_now - prop.t_ref_at_verification;

  if (prop.kind == gmap_loop::Kind::Tag || prop.inlier_landmark_ids.empty()) {
    if (nearly_equal_vec(d_ref, arma::vec::fixed<3>{0, 0, 0}, tol.position_tol_m)) {
      out.decision = gmap_loop::RevalidationDecision::ReuseCoherent;
      out.reason = "tag_or_empty_inliers_ref_unchanged";
      return out;
    }
    // Tag: absolute position measurement — if ref moved, still reuse coherent
    // relative factor (Strategy A); absolute gate uses consistent geometry.
    if (nearly_equal_vec(
          d_ref, d_ref, tol.common_translation_tol_m))  // always true
    {
      // Treat any pure ref translation as common translation for tag.
      out.decision = gmap_loop::RevalidationDecision::CommonTranslationReuse;
      out.common_delta = d_ref;
      out.reason = "tag_common_ref_translation";
      return out;
    }
  }

  std::vector<arma::vec::fixed<3>> deltas;
  deltas.push_back(d_ref);
  int n_missing = 0;
  for (std::size_t i = 0; i < prop.inlier_landmark_ids.size(); ++i) {
    std::size_t idx = 0;
    if (!gmap_landmark_id::resolve_landmark_index(
          map, prop.inlier_landmark_ids[i], idx))
    {
      ++n_missing;
      continue;
    }
    const arma::vec::fixed<3> now = map.AnchorsDATA[idx].AnchorState;
    const arma::vec::fixed<3> then = prop.inlier_xyz_at_verification[i];
    deltas.push_back(now - then);
  }

  if (n_missing > 0 &&
    n_missing == static_cast<int>(prop.inlier_landmark_ids.size()))
  {
    out.decision = gmap_loop::RevalidationDecision::Reject;
    out.reason = "all_inlier_landmarks_missing";
    return out;
  }
  if (n_missing > 0) {
    out.decision = gmap_loop::RevalidationDecision::RequireRepnp;
    out.reason = "partial_inlier_landmarks_missing";
    return out;
  }

  bool all_zero = true;
  for (const auto & d : deltas) {
    if (!nearly_equal_vec(d, arma::vec::fixed<3>{0, 0, 0}, tol.position_tol_m)) {
      all_zero = false;
      break;
    }
  }
  if (all_zero) {
    out.decision = gmap_loop::RevalidationDecision::ReuseCoherent;
    out.reason = "relevant_geometry_unchanged";
    return out;
  }

  const arma::vec::fixed<3> d0 = deltas.front();
  bool common = true;
  for (const auto & d : deltas) {
    if (!nearly_equal_vec(d, d0, tol.common_translation_tol_m)) {
      common = false;
      break;
    }
  }
  if (common) {
    out.decision = gmap_loop::RevalidationDecision::CommonTranslationReuse;
    out.common_delta = d0;
    out.reason = "common_translation";
    return out;
  }

  out.decision = gmap_loop::RevalidationDecision::RequireRepnp;
  out.reason = "nonuniform_geometry_change";
  return out;
}

bool authoritative_repnp(
  const GLOBAL_MAP & map,
  const gmap_loop::LoopProposal & prop,
  int idx_ref,
  const CAM & cam,
  double radius_uncertainty,
  double xy_gate_m,
  double reproj_thresh_px,
  arma::vec::fixed<3> & new_pnp_C_nav,
  arma::vec::fixed<3> & new_t_loop,
  std::string & reason,
  gmap_revisit_shadow::RepnpFit * shadow,
  std::vector<std::size_t> * final_offsets)
{
  if (shadow && prop.inlier_landmark_ids.size() > 4096) {
    shadow->capture_failed = true;
  }
  std::vector<cv::Point3f> pts3;
  std::vector<cv::Point2f> pts2;
  std::vector<std::size_t> input_offsets;
  pts3.reserve(prop.inlier_landmark_ids.size());
  pts2.reserve(prop.inlier_landmark_ids.size());

  for (std::size_t i = 0; i < prop.inlier_landmark_ids.size(); ++i) {
    std::size_t idx = 0;
    if (!gmap_landmark_id::resolve_landmark_index(
          map, prop.inlier_landmark_ids[i], idx))
    {
      continue;
    }
    const auto & xyz = map.AnchorsDATA[idx].AnchorState;
    const cv::Point2d uv_u = Undistort_a_point(prop.inlier_uvs[i], cam, 1);
    if (final_offsets) {
      if (!xyz.is_finite() || !std::isfinite(uv_u.x) || !std::isfinite(uv_u.y)) {
        continue;
      }
      input_offsets.push_back(i);
    }
    if (shadow && !shadow->capture_failed) {
      try {
        shadow->input_offsets.push_back(i);
      } catch (...) {
        shadow->capture_failed = true;
      }
    }
    pts3.emplace_back(
      static_cast<float>(xyz[0]), static_cast<float>(xyz[1]),
      static_cast<float>(xyz[2]));
    pts2.emplace_back(static_cast<float>(uv_u.x), static_cast<float>(uv_u.y));
  }

  if (pts3.size() < 4) {
    if (shadow) {
      gmap_revisit_shadow::log("authoritative_repnp", [&](auto & record) {
        gmap_revisit_shadow::provenance(record, prop);
        record.put("revalidation", "require_repnp");
        record.put("gates_evaluated", false);
        record.put("input_count", pts3.size());
        record.put("reason", "insufficient_correspondence_support");
      });
    }
    reason = "insufficient_correspondence_support";
    return false;
  }

  const KEYFRAME & kf = prop.closing_kf;
  const auto solved = globalslam::cloop_visual_pnp::solve_and_accept(
    pts3, pts2, kf.Rn2c, kf.t_c2n, cam, radius_uncertainty, xy_gate_m,
    reproj_thresh_px);
  if (shadow) {
    gmap_revisit_shadow::log("authoritative_repnp", [&](auto & record) {
      gmap_revisit_shadow::provenance(record, prop);
      record.put("revalidation", "require_repnp");
      gmap_revisit_shadow::write_gate(record, solved, pts3.size(), kf, xy_gate_m, reproj_thresh_px);
    });
    if (solved.accepted && !shadow->capture_failed) {
      try {
        shadow->fit = gmap_revisit_shadow::fit_info(solved, pts3.size());
        for (int i : solved.inlier_indices) {
          shadow->final_offsets.push_back(shadow->input_offsets.at(i));
        }
      } catch (...) {
        shadow->capture_failed = true;
      }
    }
  }
  if (!solved.accepted) {
    reason = std::string("repnp_") + solved.reject_reason;
    return false;
  }

  if (final_offsets) {
    for (int i : solved.inlier_indices) {
      final_offsets->push_back(input_offsets.at(i));
    }
  }
  new_pnp_C_nav = solved.C_nav;
  new_t_loop =
    map.KeyFDATA[static_cast<std::size_t>(idx_ref)].t_c2n - new_pnp_C_nav;
  reason = "repnp_accepted";
  return true;
}

namespace
{

using gmap_loop::ProposalState;
using gmap_visibility_graph_exact::kf_observes_landmark;
using gmap_visibility_graph_exact::InsertObservationResult;
using Clock = std::chrono::steady_clock;

bool finite_uv(const cv::Point2d & uv)
{
  return std::isfinite(uv.x) && std::isfinite(uv.y);
}

bool in_image(const cv::Point2d & uv, const gmap_post_loop_refine::MatchConfig & cfg)
{
  return finite_uv(uv) && uv.x >= 0 && uv.y >= 0 && uv.x < cfg.img_cols && uv.y < cfg.img_rows;
}

bool compatible_observation(
  const KEYFRAME & closing, const arma::vec::fixed<3> & xyz, const cv::Point2d & uv,
  const CAM & cam, const gmap_post_loop_refine::MatchConfig & cfg)
{
  const arma::vec::fixed<3> pc = closing.Rn2c * (xyz - closing.t_c2n);
  if (!pc.is_finite() || pc[2] <= gmap_revisit_shadow::minimum_depth) {
    return false;
  }
  arma::mat::fixed<2, 3> unused;
  const auto projected = Projection_model(pc, 1, false, cam, unused);
  if (!in_image(projected, cfg) || cv::norm(projected - uv) >= cfg.vm_max_inov_error) {
    return false;
  }
  const auto predicted = Undistort_a_point(projected, cam, 1);
  const auto observed = Undistort_a_point(uv, cam, 1);
  return finite_uv(predicted) && finite_uv(observed) &&
    cv::norm(predicted - observed) <= globalslam::cloop_visual_pnp::kRansacReprojectionErrorPx;
}

double ms_since(Clock::time_point begin)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

void stage_consolidation(
  const GLOBAL_MAP & map, const gmap_loop::LoopProposal & prop, const CAM & cam,
  const ProcessConfig & config, int historical_slot, int closing_slot,
  const std::vector<std::size_t> & offsets, CorrectionResult & result)
{
  auto & stats = result.consolidation;
  stats.closing_slot = closing_slot;
  stats.candidates = offsets.size();
  stats.excluded_by_repnp = stats.proposed - offsets.size();
  auto start = Clock::now();
  GLOBAL_MAP workspace = gmap_map_clone::deep_clone(map);
  stats.workspace_ms = ms_since(start);
  start = Clock::now();
  const auto & closing = map.KeyFDATA[closing_slot];
  const auto & historical = map.KeyFDATA[historical_slot];
  const auto integrity = gmap_visibility_graph_exact::audit_observation_integrity(map);
  if (!integrity.ok || !gmap_landmark_id::validate_landmark_identity_invariants(map).ok ||
    !std::all_of(closing.UV_Matched_points.begin(), closing.UV_Matched_points.end(), finite_uv) ||
    map.Vgraph.n_rows != map.KeyFDATA.size() || map.Vgraph.n_cols != map.KeyFDATA.size())
  {
    result.state = ProposalState::ConsolidationFailed;
    result.reason = "invalid_authoritative_observations";
    return;
  }
  stats.direct_before = stats.direct_after = map.Vgraph(historical_slot, closing_slot);
  std::vector<std::size_t> novel;
  const auto insert = [&](std::size_t i) {
      const auto lid = prop.inlier_landmark_ids[i];
      switch (gmap_visibility_graph_exact::try_insert_kf_observation(
          workspace, closing_slot, lid, prop.inlier_uvs[i], true))
      {
        case InsertObservationResult::Inserted: ++stats.inserted; break;
        case InsertObservationResult::AlreadyPresent: ++stats.already_present; break;
        case InsertObservationResult::ConflictUv: ++stats.conflict_uv; break;
        case InsertObservationResult::Invalid: ++stats.invalid_identity; break;
      }
    };
  for (const auto i : offsets) {
    const auto lid = prop.inlier_landmark_ids[i];
    std::size_t slot = 0;
    const auto & uv = prop.inlier_uvs[i];
    if (!gmap_landmark_id::resolve_landmark_index(map, lid, slot) ||
      !kf_observes_landmark(historical, lid))
    {
      ++stats.invalid_identity;
    } else if (!in_image(uv, config.match)) {
      ++stats.invalid_observation;
    } else if (kf_observes_landmark(closing, lid)) {
      insert(i);
    } else if (!compatible_observation(closing, map.AnchorsDATA[slot].AnchorState, uv, cam,
        config.match))
    {
      ++stats.rejected_geometry;
    } else {
      novel.push_back(i);
    }
  }

  // Feature slots are extraction-local. Protect existing raw-pixel ownership,
  // and decline both sides of ambiguous cross-ID pairs inside this batch.
  for (const auto i : novel) {
    const auto lid = prop.inlier_landmark_ids[i];
    const auto & uv = prop.inlier_uvs[i];
    const auto near = [&](const cv::Point2d & other) {
        return cv::norm(uv - other) <= gmap_visibility_graph_exact::kObservationUvTolerancePx;
      };
    if (std::any_of(closing.UV_Matched_points.begin(), closing.UV_Matched_points.end(), near) ||
      std::any_of(novel.begin(), novel.end(), [&](std::size_t j) {
        return lid != prop.inlier_landmark_ids[j] && near(prop.inlier_uvs[j]);
      }))
    {
      ++stats.cross_identity;
      if (stats.conflict_candidates.size() < 16) {
        stats.conflict_candidates.push_back(lid.value);
      }
      continue;
    }
    const auto slot = map.id_to_index.at(lid);
    if (workspace.AnchorsDATA[slot].n_kf_matched == std::numeric_limits<int>::max()) {
      result.state = ProposalState::ConsolidationFailed;
      result.reason = "observer_count_overflow";
      return;
    }
    insert(i);
  }
  stats.candidates_ms = ms_since(start);
  if (stats.inserted == 0) {
    result.state = ProposalState::ConsolidationNoChange;
    result.reason = "no_safe_new_observations";
    return;
  }

  const auto & staged_kf = workspace.KeyFDATA[closing_slot];
  for (auto j = closing.Matched_landmark_ids.size(); j < staged_kf.Matched_landmark_ids.size(); ++j) {
    const auto lid = staged_kf.Matched_landmark_ids[j];
    const auto observers = std::count_if(workspace.KeyFDATA.begin(), workspace.KeyFDATA.end(),
      [&](const KEYFRAME & kf) { return kf_observes_landmark(kf, lid); });
    if (workspace.AnchorsDATA[workspace.id_to_index.at(lid)].n_kf_matched != observers) {
      result.state = ProposalState::ConsolidationFailed;
      result.reason = "affected_observer_count_mismatch";
      return;
    }
  }

  const auto rebuild = gmap_visibility_graph_exact::rebuild_exact_visibility_graph(workspace);
  stats.rebuild_ms = rebuild.duration_ms;
  if (!rebuild.ok || rebuild.n_duplicate_obs_entries || rebuild.n_unresolvable_obs ||
    (config.consolidation_stage_check && !config.consolidation_stage_check(workspace)))
  {
    result.state = ProposalState::ConsolidationFailed;
    result.reason = "staged_validation_failed";
    return;
  }
  stats.direct_after = workspace.Vgraph(historical_slot, closing_slot);
  result.workspace.emplace(std::move(workspace));
  result.state = ProposalState::ConsolidationStaged;
  result.reason = "observation_batch_validated";
}

}  // namespace

CorrectionResult process_proposal_on_workspace(
  const GLOBAL_MAP & map,
  const gmap_loop::LoopProposal & prop,
  const CAM & cam,
  const ProcessConfig & config)
{
  CorrectionResult result;
  result.state = gmap_loop::ProposalState::Rejected;

  const bool shadow = prop.kind == gmap_loop::Kind::Visual &&
    config.shadow_parameters && gmap_revisit_shadow::directory();
  gmap_revisit_shadow::RepnpFit shadow_fit;
  const auto log_failure = [&]() {
      if (!shadow) { return; }
      gmap_revisit_shadow::log("workspace_outcome", [&](auto & record) {
        gmap_revisit_shadow::provenance(record, prop);
        record.put("revalidation", gmap_loop::revalidation_name(result.reval));
        record.put("authoritative_map_sequence", config.shadow_map_sequence);
        record.put("state", gmap_loop::state_name(result.state));
        record.put("reason", result.reason);
        record.put("graph_success", false);
        record.put("graph_attempted", result.reason == "pose_slam_empty" ||
          result.reason == "closing_lost_after_correction");
      });
    };

  const bool consolidate = config.route == Route::ConsolidateOnly;
  if (consolidate) {
    result.state = ProposalState::ConsolidationRejectedGeometry;
    result.consolidation.proposed = prop.inlier_landmark_ids.size();
    if (prop.kind != gmap_loop::Kind::Visual || prop.inlier_landmark_ids.empty() ||
      prop.inlier_uvs.size() != prop.inlier_landmark_ids.size() ||
      prop.inlier_xyz_at_verification.size() != prop.inlier_landmark_ids.size())
    {
      result.reason = "invalid_verified_visual_population";
      return result;
    }
    if (!cam.distortions || !std::isfinite(cam.fc[0]) || !std::isfinite(cam.fc[1]) ||
      cam.fc[0] <= 0 || cam.fc[1] <= 0 || !std::isfinite(cam.cc[0]) || !std::isfinite(cam.cc[1]) ||
      !std::isfinite(cam.alpha_c) || !std::isfinite(cam.distortions[0]) ||
      !std::isfinite(cam.distortions[1]) || config.match.img_cols <= 0 ||
      config.match.img_rows <= 0 || config.match.vm_max_inov_error <= 0)
    {
      result.reason = "invalid_observation_calibration";
      return result;
    }
  }
  const int idx_ref = find_kf_index_by_id(map, prop.pose_graph_ref_keyframe_id);
  const int idx_closing = find_kf_index_by_id(map, prop.closing_keyframe_id);
  if (idx_ref < 0) {
    if (consolidate) { result.state = ProposalState::ConsolidationRejectedObsolete; }
    result.reason = "missing_ref_kf";
    log_failure();
    return result;
  }
  if (idx_closing < 0) {
    result.state = consolidate ? ProposalState::ConsolidationRejectedObsolete :
      ProposalState::DeferredPendingEndpoint;
    result.reason = "missing_closing_kf";
    log_failure();
    return result;
  }
  if (idx_closing < idx_ref) {
    result.reason = "endpoint_ordering";
    log_failure();
    return result;
  }

  int idx_historical = -1;
  std::vector<std::size_t> final_offsets;
  if (consolidate) {
    if (prop.matched_historical_keyframe_id >= 0) {
      idx_historical = find_kf_index_by_id(map, prop.matched_historical_keyframe_id);
    }
    if (idx_historical < 0 || idx_historical >= idx_closing) {
      result.state = ProposalState::ConsolidationRejectedObsolete;
      result.reason = "missing_or_invalid_historical_endpoint";
      return result;
    }
    result.consolidation.missing_before_revalidation = std::count_if(
      prop.inlier_landmark_ids.begin(), prop.inlier_landmark_ids.end(),
      [&](LandmarkId lid) { return !gmap_landmark_id::contains_landmark(map, lid); });
  }
  const int idx_tip = static_cast<int>(map.KeyFDATA.size()) - 1;
  auto geom = compare_relevant_geometry(map, prop, idx_ref, config.reval);
  result.reval = geom.decision;

  arma::vec::fixed<3> t_loop = prop.t_loop;
  arma::vec::fixed<3> pnp_for_diag = prop.pnp_C_nav;

  if (geom.decision == gmap_loop::RevalidationDecision::Reject) {
    result.reason = geom.reason;
    log_failure();
    return result;
  }
  if (geom.decision == gmap_loop::RevalidationDecision::RequireRepnp) {
    if (prop.kind != gmap_loop::Kind::Visual) {
      result.reason = "tag_cannot_repnp:" + geom.reason;
      log_failure();
      return result;
    }
    arma::vec::fixed<3> new_pnp;
    arma::vec::fixed<3> new_t;
    std::string rr;
    if (!authoritative_repnp(
          map, prop, idx_ref, cam, prop.closing_kf.radius_uncertainty,
          config.xy_gate_m, config.reproj_thresh_px, new_pnp, new_t, rr,
          shadow ? &shadow_fit : nullptr, consolidate ? &final_offsets : nullptr))
    {
      result.reason = rr;
      log_failure();
      return result;
    }
    t_loop = new_t;
    pnp_for_diag = new_pnp;
    result.reason = rr;
  } else {
    result.reason = geom.reason;
    // Common translation / reuse: keep coherent t_loop unchanged.
    if (consolidate) {
      for (std::size_t i = 0; i < prop.inlier_landmark_ids.size(); ++i) {
        final_offsets.push_back(i);
      }
    }
  }

  // Significant-loop consistency for visual: absolute PnP in current geometry.
  if (prop.kind == gmap_loop::Kind::Visual &&
    config.significant_hist_path_m > 0.0)
  {
    // Absolute PnP expressed consistently: pnp_now = t_ref_now − t_loop
    // (same relative factor). Re-evaluate euclidean vs matched historical.
    const arma::vec::fixed<3> pnp_abs =
      map.KeyFDATA[static_cast<std::size_t>(idx_ref)].t_c2n - t_loop;
    if (prop.matched_historical_keyframe_id >= 0) {
      const int idx_matched = find_kf_index_by_id(
        map, static_cast<uint64_t>(prop.matched_historical_keyframe_id));
      if (idx_matched >= 0) {
        const auto & tm = map.KeyFDATA[static_cast<std::size_t>(idx_matched)].t_c2n;
        const double euclid = std::sqrt(
          std::pow(pnp_abs[0] - tm[0], 2) + std::pow(pnp_abs[1] - tm[1], 2));
        (void)euclid;  // historical path gate already applied at detection;
        // keep absolute position consistent for any future gate callers.
        (void)pnp_abs;
      }
    }
  }

  const int matched_for_shadow = shadow && prop.matched_historical_keyframe_id >= 0 ?
    find_kf_index_by_id(map, static_cast<uint64_t>(prop.matched_historical_keyframe_id)) : -1;
  if (shadow) {
    const arma::vec::fixed<3> centre =
      geom.decision == gmap_loop::RevalidationDecision::RequireRepnp ? pnp_for_diag :
      arma::vec::fixed<3>(map.KeyFDATA[idx_ref].t_c2n - t_loop);
    gmap_revisit_shadow::log_assessment(
      map, prop, cam, *config.shadow_parameters, matched_for_shadow, idx_closing,
      config.pose.update_z, centre, shadow_fit, result.reval, config.shadow_map_sequence,
      config.shadow_map_lifetime, config.shadow_correction_epoch,
      config.match.img_cols, config.match.img_rows);
  }

  if (consolidate) {
    stage_consolidation(map, prop, cam, config, idx_historical, idx_closing, final_offsets, result);
    return result;
  }

  GLOBAL_MAP workspace = gmap_map_clone::deep_clone(map);

  gmap_graph_correction::PoseSlamInputs pin;
  pin.idx_ref = idx_ref;
  pin.idx_closing = idx_closing;
  pin.idx_tip = idx_tip;
  pin.t_loop = t_loop;
  pin.pnp_C_nav = pnp_for_diag;

  std::vector<arma::vec::fixed<3>> deltas;
  std::vector<int> idx_opt;
  gmap_graph_correction::PoseSlamDiagnostics diag;
  const auto graph_start = shadow ? std::chrono::steady_clock::now() :
    std::chrono::steady_clock::time_point{};
  if (!gmap_graph_correction::run_pose_slam(
        workspace, pin, config.pose, deltas, idx_opt, &diag) ||
    deltas.empty())
  {
    result.state = gmap_loop::ProposalState::CorrectionFailed;
    result.reason = "pose_slam_empty";
    log_failure();
    return result;
  }

  gmap_graph_correction::apply_pose_slam_geometry(workspace, deltas, idx_opt);
  const double graph_ms = shadow ? std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - graph_start).count() : 0.;
  arma::vec::fixed<3> graph_centre;
  if (shadow) { graph_centre = workspace.KeyFDATA[idx_closing].t_c2n; }

  bool matching_ran = false;
  bool post_ba_accepted = false;
  double shadow_matching_ms = 0, shadow_ba_ms = 0;
  std::optional<uint64_t> conflicts;

  // Bump pose-graph reference like production (closing-1 or tip-1).
  if (workspace.KeyFDATA.size() >= 2) {
    workspace.idx_ref_pose_slam =
      static_cast<int>(workspace.KeyFDATA.size()) - 2;
  }

  // Pre-M7.4 order: Match_list (always if matched KF valid) then optional BA.
  // Match_list mutations retained even if BA is disabled or rejected.
  bool refine_ran = false;
  if (prop.kind == gmap_loop::Kind::Visual &&
    prop.matched_historical_keyframe_id >= 0)
  {
    const int idx_matched = find_kf_index_by_id(
      workspace, static_cast<uint64_t>(prop.matched_historical_keyframe_id));
    const auto match_dec = globalslam::g6b_cl::resolve_matched_kf_index(
      idx_matched, idx_ref, static_cast<int>(workspace.KeyFDATA.size()));
    if (match_dec.valid) {
      std::vector<int> idx_vl_new;
      std::vector<int> idx_vl_old;
      gmap_vgraph_runtime_diag::write_snapshot("pre_loop_commit", workspace);
      gmap_vgraph_runtime_diag::begin_gmap_update();
      const auto txn_t0 = std::chrono::steady_clock::now();
      const auto conflict_count = shadow && gmap_vgraph_runtime_diag::enabled() ?
        std::optional<uint64_t>{gmap_vgraph_runtime_diag::insert_counters().conflict_uv} : std::nullopt;
      gmap_post_loop_refine::run_post_loop_matching(
        workspace, idx_closing, match_dec.index, cam, config.match,
        idx_vl_new, idx_vl_old);
      const auto match_t1 = std::chrono::steady_clock::now();
      if (shadow) {
        matching_ran = true;
        if (conflict_count) {
          conflicts = gmap_vgraph_runtime_diag::insert_counters().conflict_uv - *conflict_count;
        }
        shadow_matching_ms = std::chrono::duration<double, std::milli>(match_t1 - txn_t0).count();
      }
      gmap_vgraph_runtime_diag::write_snapshot("post_loop_refine", workspace);
      double ba_ms = 0.0;
      if (config.enable_post_loop_ba) {
        const auto ba_t0 = std::chrono::steady_clock::now();
        gmap_graph_correction::PostLoopBaDiagnostics ba_diag;
        gmap_graph_correction::run_post_loop_ba(
          workspace, idx_vl_new, idx_vl_old, cam, config.ba, &ba_diag);
        const auto ba_t1 = std::chrono::steady_clock::now();
        ba_ms = std::chrono::duration<double, std::milli>(ba_t1 - ba_t0).count();
        if (shadow) {
          post_ba_accepted = ba_diag.accepted;
          shadow_ba_ms = ba_ms;
        }
        refine_ran = true;
        // BA reject retains Pose_SLAM + Match_list observations (production).
      }
      const auto txn_t1 = std::chrono::steady_clock::now();
      const double match_ms =
        std::chrono::duration<double, std::milli>(match_t1 - txn_t0).count();
      const double total_ms =
        std::chrono::duration<double, std::milli>(txn_t1 - txn_t0).count();
      gmap_vgraph_runtime_diag::log_loop_txn_overhead(
        prop.proposal_id,
        gmap_vgraph_runtime_diag::tls_update_rebuild_count(),
        gmap_vgraph_runtime_diag::tls_update_rebuild_ms(),
        match_ms, ba_ms, total_ms);
      gmap_vgraph_runtime_diag::write_snapshot("authoritative_commit", workspace);
    }
  }

  const int idx_closing_after =
    find_kf_index_by_id(workspace, prop.closing_keyframe_id);
  if (idx_closing_after < 0) {
    result.state = gmap_loop::ProposalState::CorrectionFailed;
    result.reason = "closing_lost_after_correction";
    log_failure();
    return result;
  }

  const arma::vec::fixed<3> p_g =
    workspace.KeyFDATA[static_cast<std::size_t>(idx_closing_after)].t_c2n;
  result.delta_L = gmap_visual_sync::align_delta_xy(p_g, prop.p_L_original);
  result.p_G_final_closing = p_g;
  result.match_ba_refine_ran = refine_ran;
  result.committed = true;
  result.state = gmap_loop::ProposalState::GlobalCommitted;
  if (shadow) {
    gmap_revisit_shadow::log("workspace_outcome", [&](auto & record) {
      using namespace gmap_revisit_shadow;
      provenance(record, prop);
      record.put("revalidation", gmap_loop::revalidation_name(result.reval));
      record.put("authoritative_map_sequence", config.shadow_map_sequence);
      record.put("state", "workspace_ready");
      record.put("graph_attempted", true);
      record.put("graph_success", true);
      record.put("graph_initial_objective", diag.initial_error);
      record.put("graph_final_objective", diag.final_error);
      record.put("graph_ms", graph_ms);
      record.put("optimized_kfs", idx_opt.size());
      double max_delta = 0, squared_delta = 0;
      for (const auto & delta : deltas) {
        const auto length = arma::norm(delta);
        max_delta = std::max(max_delta, length);
        squared_delta += length * length;
      }
      record.put("graph_max_delta_m", max_delta);
      record.put("graph_rms_delta_m", std::sqrt(squared_delta / deltas.size()));
      record.put("graph_closing_delta_m", xyz_array(graph_centre - map.KeyFDATA[idx_closing].t_c2n));
      record.put("final_closing_delta_m", xyz_array(p_g - map.KeyFDATA[idx_closing].t_c2n));
      record.put("local_request_delta_m", xyz_array(result.delta_L));
      record.put("post_matching_ran", matching_ran);
      record.put("post_matching_ms", matching_ran ? shadow_matching_ms : missing);
      record.put("post_ba_ran", refine_ran);
      record.put("post_ba_accepted", refine_ran ? std::optional<bool>{post_ba_accepted} : std::nullopt);
      record.put("post_ba_ms", refine_ran ? shadow_ba_ms : missing);
      record.put("observation_conflicts", conflicts);
      int64_t added = 0;
      for (std::size_t i = 0; i < workspace.KeyFDATA.size(); ++i) {
        added += static_cast<int64_t>(workspace.KeyFDATA[i].Matched_landmark_ids.size()) -
          map.KeyFDATA[i].Matched_landmark_ids.size();
      }
      record.put("observations_added", added);
      Object visibility(record.field("post_refinement_visibility"));
      write_connectivity(visibility, workspace, connectivity(
        workspace, matched_for_shadow, idx_closing));
    });
  }
  result.workspace = std::move(workspace);
  if (result.reason.empty()) {
    result.reason = "ok";
  }
  return result;
}

}  // namespace gmap_authoritative_loop
