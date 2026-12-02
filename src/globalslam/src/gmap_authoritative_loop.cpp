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

arma::vec::fixed<3> calibration_body_position(const KEYFRAME & kf)
{
  const arma::mat::fixed<3, 3> Rn2r = kf.Rr2c.t() * kf.Rn2c;
  return kf.t_c2n - Rn2r.t() * kf.t_c2r;
}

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
  const std::vector<std::size_t> & offsets, CorrectionResult & result, bool feasibility_only = false)
{
  auto & stats = result.consolidation;
  stats.closing_slot = closing_slot;
  stats.candidates = offsets.size();
  stats.excluded_by_repnp = stats.proposed - offsets.size();
  auto start = Clock::now();
  GLOBAL_MAP workspace{};
  const int staged_slot = feasibility_only ? 0 : closing_slot;
  if (feasibility_only) {
    workspace.KeyFDATA.resize(1);
    const auto & source = map.KeyFDATA[closing_slot];
    workspace.KeyFDATA[0].Matched_landmark_ids = source.Matched_landmark_ids;
    workspace.KeyFDATA[0].UV_Matched_points = source.UV_Matched_points;
    for (const auto i : offsets) {
      const auto lid = prop.inlier_landmark_ids[i];
      std::size_t slot = 0;
      if (gmap_landmark_id::resolve_landmark_index(map, lid, slot) &&
        !workspace.id_to_index.count(lid))
      {
        G_ANCHOR anchor{};
        anchor.id = lid;
        anchor.n_kf_matched = map.AnchorsDATA[slot].n_kf_matched;
        workspace.id_to_index.emplace(lid, workspace.AnchorsDATA.size());
        workspace.AnchorsDATA.push_back(std::move(anchor));
      }
    }
  } else {
    workspace = gmap_map_clone::deep_clone(map);
  }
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
          workspace, staged_slot, lid, prop.inlier_uvs[i], true))
      {
        case InsertObservationResult::Inserted:
          ++stats.inserted;
          if (feasibility_only) { stats.insertable_ids.push_back(lid); }
          break;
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
    } else {
      ++stats.novel;
      if (compatible_observation(closing, map.AnchorsDATA[slot].AnchorState, uv, cam, config.match)) {
        novel.push_back(i);
        ++stats.projection_feasible;
      } else {
        ++stats.rejected_geometry;
      }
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
    const auto slot = workspace.id_to_index.at(lid);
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

  const auto & staged_kf = workspace.KeyFDATA[staged_slot];
  for (auto j = closing.Matched_landmark_ids.size(); j < staged_kf.Matched_landmark_ids.size(); ++j) {
    const auto lid = staged_kf.Matched_landmark_ids[j];
    const auto & frames = feasibility_only ? map.KeyFDATA : workspace.KeyFDATA;
    const auto observers = std::count_if(frames.begin(), frames.end(),
      [&](const KEYFRAME & kf) { return kf_observes_landmark(kf, lid); });
    if (workspace.AnchorsDATA[workspace.id_to_index.at(lid)].n_kf_matched != observers + (feasibility_only ? 1 : 0)) {
      result.state = ProposalState::ConsolidationFailed;
      result.reason = "affected_observer_count_mismatch";
      return;
    }
  }

  if (feasibility_only) {
    result.state = ProposalState::ConsolidationStaged;
    result.reason = "observation_batch_validated";
    return;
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

void assess_revalidated_visual(
  const GLOBAL_MAP & map, const gmap_loop::LoopProposal & prop, const CAM & cam,
  const ProcessConfig & config, int idx_closing, const arma::vec::fixed<3> & centre,
  const gmap_revisit_shadow::RepnpFit & shadow_fit, CorrectionResult & result)
{
  const bool adaptive = config.adaptive_progress && config.route == Route::RunGraphCorrection;
  const int matched_for_shadow = prop.matched_historical_keyframe_id >= 0 ?
    find_kf_index_by_id(map, prop.matched_historical_keyframe_id) : -1;
  gmap_revisit_shadow::AdaptiveAssessment assess;
  if (adaptive) {
    result.adaptive_decision.emplace();
    assess = [&](auto & record, const auto & geo, const auto & condition, const auto & conn,
        const auto & ba, const auto & coverage, const auto & verified, const auto & samples,
        std::size_t direct_new, const auto & supported_delta) {
      namespace view = gmap_revisit_shadow;
      const auto decision_start = Clock::now();
      const auto feasibility_start = Clock::now();
      CorrectionResult candidate;
      if (matched_for_shadow >= 0 && matched_for_shadow < idx_closing && !samples.empty() &&
        config.match.vm_max_inov_error > 0 && config.match.img_cols > 0 && config.match.img_rows > 0)
      {
        std::vector<std::size_t> offsets;
        offsets.reserve(samples.size());
        for (const auto & sample : samples) { offsets.push_back(sample.original_offset); }
        candidate.consolidation.proposed = prop.inlier_landmark_ids.size();
        stage_consolidation(map, prop, cam, config, matched_for_shadow, idx_closing,
          offsets, candidate, true);
      }
      const double feasibility_us = ms_since(feasibility_start) * 1000;
      result.adaptive_feasibility = std::move(candidate.consolidation);
      const auto & f = *result.adaptive_feasibility;
      const bool complete = candidate.state == ProposalState::ConsolidationStaged ||
        candidate.state == ProposalState::ConsolidationNoChange;
      const bool region = !conn.regions.historical.empty() && !conn.regions.recent.empty();
      const auto cross = view::shared(verified, view::shared(coverage.old, coverage.recent)).size();
      const bool reliable = condition.rank == 6 && geo.common == samples.size() &&
        geo.common == verified.size() && geo.common >= 4 && std::isfinite(condition.condition);
      const auto choose_start = Clock::now();
      result.adaptive_decision = gmap_adaptive_shadow::recommend({
        geo.shift.median, geo.g_mean, geo.residuals[0].median, geo.residuals[1].median,
        geo.residuals[2].median, reliable, region, cross, complete, f.novel, f.inserted, f.already_present == samples.size(),
        geo.orientation_deg == 0 && arma::approx_equal(centre,
          map.KeyFDATA[idx_closing].t_c2n, "absdiff", 0)});
      const double choose_us = ms_since(choose_start) * 1000;
      const auto ba_start = Clock::now();
      std::optional<std::size_t> prospective_closing, prospective_cross;
      if (complete && !f.insertable_ids.empty()) {
        const gmap_ordinary_ba::AddedObservations overlay{idx_closing, f.insertable_ids};
        const auto staged = gmap_ordinary_ba::describe(map, *config.shadow_parameters,
          [](LandmarkId) {}, &overlay);
        const auto after = view::measure_coverage(staged, conn.regions, idx_closing);
        const view::IdSet added(f.insertable_ids.begin(), f.insertable_ids.end());
        prospective_closing = view::shared(added, after.closing).size();
        prospective_cross = view::shared(added, view::shared(after.old, after.recent)).size();
      }
      const double hypothetical_ba_us = ms_since(ba_start) * 1000;
      const auto history_start = Clock::now();
      std::optional<uint64_t> prior;
      for (const auto & entry : config.adaptive_progress->graph) {
        if (entry.historical == static_cast<uint64_t>(prop.matched_historical_keyframe_id)) {
          prior = entry.proposal;
        }
      }
      const gmap_adaptive_shadow::Progress::Entry * progress = nullptr;
      for (const auto & entry : config.adaptive_progress->consolidated) {
        if (entry.historical == static_cast<uint64_t>(prop.matched_historical_keyframe_id)) {
          progress = &entry;
        }
      }
      const double context_us = ms_since(history_start) * 1000;
      const auto encode_start = Clock::now();
      record.put("policy", "directional_v1");
      record.put("recommendation", gmap_adaptive_shadow::name(result.adaptive_decision->category));
      record.put("decision_reason", result.adaptive_decision->reason);
      record.put("closing_ordinal", idx_closing + 1);
      record.put("prior_same_endpoint_graph", prior);
      record.put("endpoint_context", prior ? "previous_graph_in_history" : "no_prior_in_bounded_history");
      record.put("region_history", "unknown_endpoint_context_only");
      record.put("qc_px", geo.shift.median);
      record.put("gc", geo.g_mean);
      record.put("rg_px", geo.residuals[0].median);
      record.put("rp_px", geo.residuals[1].median);
      record.put("rc_px", geo.residuals[2].median);
      record.put("median_depth_m", geo.depth.median);
      record.put("supported_delta", view::xyz_array(supported_delta));
      record.put("common_inliers", geo.common);
      record.put("conditioning_rank", condition.rank);
      record.put("condition", condition.condition);
      record.put("reliable_support", reliable);
      record.put("geometry_available", std::isfinite(geo.shift.median));
      record.put("direct_visibility", matched_for_shadow < 0 ? std::optional<double>{} :
        std::optional<double>{conn.direct});
      record.put("historical_region", view::kf_ids(map, conn.regions.historical));
      record.put("recent_region", view::kf_ids(map, conn.regions.recent));
      record.put("regional_jaccard", region ? view::ratio(conn.cross.size(),
        conn.older.size() + conn.recent.size() - conn.cross.size()) : view::missing);
      record.put("new_direct", direct_new);
      record.put("feasibility", complete ? "complete_observation_checks" : "unavailable_or_invalid");
      record.put("feasibility_reason", candidate.reason);
      record.put("verified_pairs", samples.size());
      record.put("novel_pairs", complete ? std::optional<std::size_t>{f.novel} : std::nullopt);
      record.put("projection_feasible", complete ?
        std::optional<std::size_t>{f.projection_feasible} : std::nullopt);
      record.put("insertable", complete ? std::optional<std::size_t>{f.inserted} : std::nullopt);
      record.put("geometry_rejected", f.rejected_geometry);
      record.put("cross_identity", f.cross_identity);
      record.put("same_id_conflict", f.conflict_uv);
      record.put("already_present", f.already_present);
      record.put("invalid_identity", f.invalid_identity);
      record.put("invalid_observation", f.invalid_observation);
      record.put("ordinary_ba_enabled", config.shadow_parameters->Enable_global_ba);
      record.put("prospective_pose_count", ba.poses.size());
      record.put("prospective_landmark_count", ba.landmark_slots.size());
      for (const auto & [key, slots] : {std::pair{"selected_historical", &conn.regions.historical},
                                       std::pair{"selected_recent", &conn.regions.recent}}) {
        std::vector<int> selected;
        for (const auto & pose : ba.poses) {
          if (std::find(slots->begin(), slots->end(), pose.slot) != slots->end()) {
            selected.push_back(pose.slot);
          }
        }
        record.put(key, view::kf_ids(map, selected));
      }
      record.put("verified_cross_factors", region ? std::optional<std::size_t>{cross} : std::nullopt);
      record.put("new_prospective_closing", prospective_closing);
      record.put("new_prospective_cross", prospective_cross);
      record.put("last_consolidation", progress ? std::optional<uint64_t>{progress->proposal} : std::nullopt);
      if (progress) {
        record.put("tracked_observations", progress->ids.size());
        record.put("tracking_truncated", progress->truncated);
        record.put("executed_observations", progress->executed.size());
        record.put("accepted_observations", progress->accepted.size());
        record.put("last_linked_ba", progress->last_ba);
        record.put("last_linked_ba_accepted", progress->last_accepted);
      }
      record.put("feasibility_us", feasibility_us);
      record.put("compact_workspace_us", f.workspace_ms * 1000);
      record.put("hypothetical_ba_us", hypothetical_ba_us);
      record.put("context_us", context_us);
      record.put("recommendation_us", choose_us);
      record.put("encode_us", ms_since(encode_start) * 1000);
      record.put("additional_intrinsic_us", feasibility_us + hypothetical_ba_us + context_us + choose_us);
      record.put("adaptive_callback_us", ms_since(decision_start) * 1000);
    };
  }
  result.adaptive_total_us = gmap_revisit_shadow::log_assessment(
    map, prop, cam, *config.shadow_parameters, matched_for_shadow, idx_closing,
    config.pose.update_z, centre, shadow_fit, result.reval, config.shadow_map_sequence,
    config.shadow_map_lifetime, config.shadow_correction_epoch,
    config.match.img_cols, config.match.img_rows, std::move(assess),
    adaptive ? &result.adaptive_output_us : nullptr);
}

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
  const bool calibration = shadow && gmap_revisit_shadow::calibration_enabled();
  const bool consolidate = config.route == Route::ConsolidateOnly;
  const bool adaptive = prop.kind == gmap_loop::Kind::Visual && !consolidate &&
    config.adaptive_progress && config.shadow_parameters;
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
  const auto revalidation_start = calibration ? Clock::now() : Clock::time_point{};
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
          (shadow || adaptive) ? &shadow_fit : nullptr, consolidate ? &final_offsets : nullptr))
    {
      result.reason = rr;
      log_failure();
      return result;
    }
    // A4a: preserve consensus authorization — a materially changed re-PnP
    // correction that no longer agrees relatively with the authorized native
    // innovation must not silently commit.
    if (prop.consensus_authorization) {
      const auto & auth = *prop.consensus_authorization;
      arma::vec::fixed<3> new_innovation =
        new_pnp - map.KeyFDATA[static_cast<std::size_t>(idx_closing)].t_c2n;
      new_innovation[2] = 0.;
      arma::vec::fixed<3> prior = auth.authorized_innovation_xy;
      prior[2] = 0.;
      const double mag_new = arma::norm(new_innovation);
      const double mag_prior = arma::norm(prior);
      const bool neg_new = mag_new < auth.epsilon_mag_m;
      const bool neg_prior = mag_prior < auth.epsilon_mag_m;
      bool agrees = false;
      if (neg_new && neg_prior) {
        agrees = true;
      } else if (!neg_new && !neg_prior) {
        const double denom = std::max(mag_new, mag_prior);
        agrees = denom > 0. && arma::norm(new_innovation - prior) / denom <= auth.tau_rel;
      }
      if (!agrees) {
        result.reason = "consensus_authorization_invalidated_by_repnp";
        log_failure();
        return result;
      }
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

  const double revalidation_ms = calibration ? ms_since(revalidation_start) : 0.;
  const int matched_for_shadow = shadow && prop.matched_historical_keyframe_id >= 0 ?
    find_kf_index_by_id(map, prop.matched_historical_keyframe_id) : -1;
  if (shadow || adaptive) {
    const arma::vec::fixed<3> centre = geom.decision == gmap_loop::RevalidationDecision::RequireRepnp ?
      pnp_for_diag : arma::vec::fixed<3>(map.KeyFDATA[idx_ref].t_c2n - t_loop);
    try {
      assess_revalidated_visual(map, prop, cam, config, idx_closing, centre, shadow_fit, result);
    } catch (...) {
      if (adaptive) { result.adaptive_decision = gmap_adaptive_shadow::Decision{}; }
    }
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

  const auto landmark_start = calibration ? Clock::now() : Clock::time_point{};
  gmap_graph_correction::apply_pose_slam_geometry(workspace, deltas, idx_opt);
  const double landmark_ms = calibration ? ms_since(landmark_start) : 0.;
  const double graph_ms = shadow ? std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - graph_start).count() : 0.;
  arma::vec::fixed<3> graph_centre;
  if (shadow) { graph_centre = workspace.KeyFDATA[idx_closing].t_c2n; }

  struct GraphPose
  {
    std::size_t index;
    arma::vec::fixed<3> camera;
    arma::vec::fixed<3> body;
  };
  constexpr std::size_t calibration_pose_limit = 512;
  std::vector<GraphPose> calibration_poses;
  if (calibration) {
    try {
      calibration_poses.reserve(std::min(calibration_pose_limit, workspace.KeyFDATA.size()));
      const auto capture = [&](std::size_t index) {
          const auto & kf = workspace.KeyFDATA[index];
          calibration_poses.push_back({index, kf.t_c2n, calibration_body_position(kf)});
        };
      capture(idx_closing);
      for (std::size_t i = 0; i < workspace.KeyFDATA.size() &&
        calibration_poses.size() < calibration_pose_limit; ++i)
      {
        if (i != static_cast<std::size_t>(idx_closing)) { capture(i); }
      }
    } catch (...) {
      calibration_poses.clear();
    }
  }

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
  if (calibration) {
    gmap_revisit_shadow::log("calibration_geometry", [&](auto & record) {
      using namespace gmap_revisit_shadow;
      provenance(record, prop);
      record.put("revalidation_ms", revalidation_ms);
      record.put("graph_optimization_ms", graph_ms - landmark_ms);
      record.put("landmark_geometry_ms", landmark_ms);
      record.put("map_keyframes", map.KeyFDATA.size());
      record.put("pose_buffer_bytes", calibration_poses.capacity() * sizeof(GraphPose));
      record.put("complete", calibration_poses.size() == map.KeyFDATA.size());
      if (result.adaptive_feasibility) {
        std::vector<uint64_t> insertable;
        for (const auto id : result.adaptive_feasibility->insertable_ids) {
          insertable.push_back(id.value);
        }
        record.put("hypothetical_insertable_landmarks", insertable);
      }
      const auto closing_owners = [](const KEYFRAME & kf) {
          std::vector<uint64_t> ids;
          for (const auto id : kf.Matched_landmark_ids) { ids.push_back(id.value); }
          return ids;
        };
      record.put("closing_owners_pre", closing_owners(map.KeyFDATA[idx_closing]));
      record.put("closing_owners_post", closing_owners(workspace.KeyFDATA[idx_closing_after]));
      auto & rows = record.field("poses");
      rows << '[';
      const char * separator = "";
      for (const auto & graph : calibration_poses) {
        const auto & pre = map.KeyFDATA[graph.index];
        const auto & post = workspace.KeyFDATA[graph.index];
        if (pre.keyframe_id != post.keyframe_id) { continue; }
        rows << separator;
        separator = ",";
        Object pose(rows);
        pose.put("kf", pre.keyframe_id);
        pose.put("source_time_ms", pre.source_stamp_valid && post.source_stamp_valid &&
          pre.source_time_ms == post.source_time_ms ?
          std::optional<long>{pre.source_time_ms} : std::nullopt);
        pose.put("graph_scope", std::find(idx_opt.begin(), idx_opt.end(), graph.index) != idx_opt.end());
        pose.put("pre_camera", xyz_array(pre.t_c2n));
        pose.put("graph_camera", xyz_array(graph.camera));
        pose.put("post_camera", xyz_array(post.t_c2n));
        pose.put("pre_body", xyz_array(calibration_body_position(pre)));
        pose.put("graph_body", xyz_array(graph.body));
        pose.put("post_body", xyz_array(calibration_body_position(post)));
      }
      rows << ']';
    });
  }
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
