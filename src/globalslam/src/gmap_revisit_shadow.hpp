#ifndef GMAP_REVISIT_SHADOW_HPP
#define GMAP_REVISIT_SHADOW_HPP

#include <functional>

#include <unordered_map>
#include <unordered_set>

#include "gmap_ordinary_ba_problem.hpp"
#include "gmap_revisit_shadow_geometry.hpp"

namespace gmap_revisit_shadow
{

using IdSet = std::unordered_set<LandmarkId>;

struct Regions
{
  static constexpr int width = 3;
  std::vector<int> historical, recent, removed_historical, removed_recent;
  int initial_overlap{0};
};

inline Regions regions(int historical, int closing)
{
  Regions result;
  if (historical < 0 || historical >= closing) { return result; }
  const int middle = historical + (closing - historical) / 2;
  const int first = std::max(0, historical - (Regions::width - 1) / 2);
  for (int i = first; i <= closing && i < first + Regions::width; ++i) {
    (i <= middle ? result.historical : result.removed_historical).push_back(i);
    result.initial_overlap += i >= std::max(0, closing - Regions::width + 1);
  }
  for (int i = std::max(0, closing - Regions::width + 1); i <= closing; ++i) {
    (i > middle ? result.recent : result.removed_recent).push_back(i);
  }
  return result;
}

inline IdSet observed(const GLOBAL_MAP & map, const std::vector<int> & slots)
{
  IdSet result;
  for (int slot : slots) {
    for (LandmarkId lid : map.KeyFDATA[slot].Matched_landmark_ids) {
      std::size_t index;
      if (gmap_landmark_id::resolve_landmark_index(map, lid, index)) { result.insert(lid); }
    }
  }
  return result;
}

inline IdSet shared(const IdSet & a, const IdSet & b)
{
  IdSet result;
  for (LandmarkId id : a) {
    if (b.count(id)) { result.insert(id); }
  }
  return result;
}

inline std::vector<uint64_t> sorted_ids(const IdSet & set)
{
  std::vector<uint64_t> result;
  result.reserve(set.size());
  for (auto id : set) { result.push_back(id.value); }
  std::sort(result.begin(), result.end());
  return result;
}

inline double ratio(std::size_t numerator, std::size_t denominator)
{
  return denominator ? double(numerator) / denominator : missing;
}

inline void write_overlap(std::ostream & out, std::size_t n, std::size_t a, std::size_t b)
{
  Object record(out);
  record.put("historical_count", a);
  record.put("recent_count", b);
  record.put("shared", n);
  if (n > std::min(a, b)) {
    record.put("status", "inconsistent");
    return;
  }
  record.put("containment", ratio(n, std::min(a, b)));
  record.put("jaccard", ratio(n, a + b - n));
}

inline std::vector<uint64_t> kf_ids(const GLOBAL_MAP & map, const std::vector<int> & slots)
{
  std::vector<uint64_t> result;
  for (int slot : slots) { result.push_back(map.KeyFDATA[slot].keyframe_id); }
  return result;
}

struct Connectivity
{
  Regions regions;
  IdSet older, recent, old_endpoint, closing, cross;
  double direct{missing};
  double set_us{missing}, intersection_us{missing};
};

inline Connectivity connectivity(const GLOBAL_MAP & map, int h, int k)
{
  Connectivity c;
  c.regions = regions(h, k);
  if (c.regions.historical.empty() || c.regions.recent.empty()) { return c; }
  const auto gather_start = std::chrono::steady_clock::now();
  c.old_endpoint = observed(map, {h});
  c.closing = observed(map, {k});
  c.older = observed(map, c.regions.historical);
  c.recent = observed(map, c.regions.recent);
  const auto overlap_start = std::chrono::steady_clock::now();
  c.cross = shared(c.older, c.recent);
  c.set_us = std::chrono::duration<double, std::micro>(overlap_start - gather_start).count();
  c.intersection_us = std::chrono::duration<double, std::micro>(
    std::chrono::steady_clock::now() - overlap_start).count();
  c.direct = map.Vgraph.at(h, k);
  return c;
}

inline void write_connectivity(Object & record, const GLOBAL_MAP & map, const Connectivity & c)
{
  record.put("overlap_before_clip", c.regions.initial_overlap);
  record.put("width", Regions::width);
  record.put("historical_ids", kf_ids(map, c.regions.historical));
  record.put("recent_ids", kf_ids(map, c.regions.recent));
  record.put("removed_historical", kf_ids(map, c.regions.removed_historical));
  record.put("removed_recent", kf_ids(map, c.regions.removed_recent));
  record.put("direct_matrix_weight", c.direct);
  if (!std::isfinite(c.direct)) {
    record.put("status", "unavailable_endpoints");
    return;
  }
  write_overlap(record.field("direct"), shared(c.old_endpoint, c.closing).size(),
    c.old_endpoint.size(), c.closing.size());
  write_overlap(record.field("regional"), c.cross.size(), c.older.size(), c.recent.size());
  const auto contribution = [&](const std::vector<int> & slots) {
      std::vector<std::size_t> counts;
      for (int i : slots) { counts.push_back(shared(observed(map, {i}), c.cross).size()); }
      return counts;
    };
  const auto old_counts = contribution(c.regions.historical);
  const auto recent_counts = contribution(c.regions.recent);
  const auto nonzero = [](const auto & counts) {
      return std::count_if(counts.begin(), counts.end(), [](auto value) { return value > 0; });
    };
  record.put("historical_cross_per_kf", old_counts);
  record.put("recent_cross_per_kf", recent_counts);
  record.put("historical_contributing_kfs", nonzero(old_counts));
  record.put("recent_contributing_kfs", nonzero(recent_counts));
  record.put("historical_max_track_share", ratio(
    *std::max_element(old_counts.begin(), old_counts.end()), c.cross.size()));
  record.put("recent_max_track_share", ratio(
    *std::max_element(recent_counts.begin(), recent_counts.end()), c.cross.size()));
}

struct Coverage
{
  IdSet represented, old, recent, closing;
  std::unordered_map<LandmarkId, std::vector<int>> old_slots, recent_slots;
};

inline Coverage measure_coverage(const gmap_ordinary_ba::Problem & ba, const Regions & region, int closing)
{
  Coverage result;
  for (const auto & pose : ba.poses) {
    const bool historical = std::find(
      region.historical.begin(), region.historical.end(), pose.slot) != region.historical.end();
    const bool recent = std::find(
      region.recent.begin(), region.recent.end(), pose.slot) != region.recent.end();
    for (const auto & obs : pose.observations) {
      const auto id = obs.landmark_id;
      result.represented.insert(id);
      if (historical) {
        result.old.insert(id);
        result.old_slots[id].push_back(pose.slot);
      }
      if (recent) {
        result.recent.insert(id);
        result.recent_slots[id].push_back(pose.slot);
      }
      if (pose.slot == closing) { result.closing.insert(id); }
    }
  }
  return result;
}

inline void write_ba(
  Object & record, const GLOBAL_MAP & map, const parameters & par,
  const gmap_ordinary_ba::Problem & ba, const Connectivity & conn,
  const IdSet & verified, const Coverage & coverage, int h, int k)
{
  record.put("status", "prospective_current");
  record.put("ordinary_ba_enabled", par.Enable_global_ba);
  record.put("current_size_supports_invocation", map.KeyFDATA.size() > 2);
  record.put("capacity", par.BA_max_n_kf_optimized);
  record.put("nominal_latest", par.BA_min_n_latest_kf_to_optimize);
  record.put("visibility_added", kf_ids(map, ba.visibility_added));
  record.put("gauge_lid", ba.landmark_slots.empty() ? std::optional<uint64_t>{} :
    std::optional<uint64_t>{map.AnchorsDATA[ba.landmark_slots.front()].id.value});
  record.put("gauge_sigma_m", par.BA_sigma_kf_pt);
  record.put("sigma_uv", par.BA_sigma_uv);
  auto & poses = record.field("poses");
  poses << '[';
  const char * separator = "";
  std::vector<int> selected;
  for (const auto & pose : ba.poses) {
    poses << separator;
    Object row(poses);
    const auto divisor = pose.prior_divisor;
    row.put("id", map.KeyFDATA[pose.slot].keyframe_id);
    row.put("slot", pose.slot);
    row.put("role", divisor == 10000 ? "gauge_prior" : divisor == 10 ?
      "second_tight_prior" : "ordinary_prior");
    row.put("prior_sigmas", std::vector<double>{par.BA_sigma_kf_att / divisor,
      par.BA_sigma_kf_xy / divisor, par.BA_sigma_kf_z / divisor});
    separator = ",";
    selected.push_back(pose.slot);
  }
  poses << ']';
  const auto selected_role = [&](const std::vector<int> & slots) {
      std::vector<int> result;
      std::set_intersection(selected.begin(), selected.end(), slots.begin(), slots.end(),
        std::back_inserter(result));
      return kf_ids(map, result);
    };
  record.put("closing_selected", std::binary_search(selected.begin(), selected.end(), k));
  record.put("historical_selected", std::binary_search(selected.begin(), selected.end(), h));
  record.put("historical_selected_ids", selected_role(conn.regions.historical));
  record.put("recent_selected_ids", selected_role(conn.regions.recent));

  if (conn.regions.historical.empty() || conn.regions.recent.empty()) {
    record.put("coverage_status", "unavailable_endpoints");
    return;
  }
  const auto cross = shared(coverage.old, coverage.recent);
  const auto verified_cross = shared(cross, verified);
  record.put("coverage_status", cross.empty() ? "no_cross_region_factors" : "cross_region_factors_present");
  record.put("n_i", verified.size());
  record.put("n_ba", shared(verified, coverage.represented).size());
  record.put("n_cross", verified_cross.size());
  record.put("n_closing", shared(verified, coverage.closing).size());
  record.put("c_factor", ratio(verified_cross.size(), verified.size()));
  record.put("regional_cross", cross.size());

  std::vector<double> parallax, baseline_depth;
  const auto & closing_pose = map.KeyFDATA[k];
  for (auto id : verified_cross) {
    std::size_t slot;
    if (!gmap_landmark_id::resolve_landmark_index(map, id, slot)) { continue; }
    const auto & xyz = map.AnchorsDATA[slot].AnchorState;
    double max_angle = 0, max_base = 0;
    bool valid = false;
    for (auto a : coverage.old_slots.at(id)) {
      for (auto b : coverage.recent_slots.at(id)) {
        const Vec u = xyz - map.KeyFDATA[a].t_c2n, v = xyz - map.KeyFDATA[b].t_c2n;
        const double norm_product = arma::norm(u) * arma::norm(v);
        if (norm_product > minimum_depth && std::isfinite(norm_product)) {
          valid = true;
          max_angle = std::max(max_angle,
            std::atan2(arma::norm(arma::cross(u, v)), arma::dot(u, v)));
          max_base = std::max(max_base, arma::norm(u - v));
        }
      }
    }
    const double depth = arma::dot(closing_pose.Rn2c.row(2), xyz - closing_pose.t_c2n);
    if (valid) {
      parallax.push_back(max_angle * 180 / arma::datum::pi);
      if (depth > minimum_depth && std::isfinite(depth)) { baseline_depth.push_back(max_base / depth); }
    }
  }
  record.put("tracks_with_parallax", parallax.size());
  write_distribution(record.field("parallax_deg"), distribution(std::move(parallax)));
  write_distribution(record.field("baseline_over_closing_depth"), distribution(std::move(baseline_depth)));
}

inline std::atomic<unsigned> replay_packets{0};
inline std::atomic<unsigned> dropped_replays{0};

struct RepnpFit
{
  std::optional<gmap_loop::VisualFit> fit;
  std::vector<std::size_t> input_offsets;
  std::vector<std::size_t> final_offsets;
  bool capture_failed{false};
};

inline void write_reliability(Object & record, const gmap_loop::VisualFit & fit,
  const Geometry & geo, const Conditioning & condition, std::size_t duplicate_count)
{
  record.put("fit_population", "opencv_returned_ransac_indices_scored_at_returned_pose");
  record.put("input", fit.input_count);
  record.put("ransac", fit.ransac_count);
  record.put("scored", fit.scored_count);
  record.put("ransac_ratio", ratio(fit.ransac_count, fit.input_count));
  record.put("legacy_mean_px", fit.mean_px);
  record.put("duplicate_active_ids", duplicate_count);
  record.put("uv_spread_rms_px", geo.uv_spread_px);
  record.put("fitted_positive_depth_fraction", geo.fitted_positive_depth_fraction);
  write_distribution(record.field("fitted_residual_px"), geo.fitted_residual);
  Object rank(record.field("condition"));
  rank.put("status", condition.status);
  rank.put("n", condition.n);
  rank.put("rank", condition.singular.empty() ? std::optional<int>{} : condition.rank);
  rank.put("relative_svd_tolerance", 1e-8);
  rank.put("centre_scale_m", condition.depth_m);
  rank.put("singular", condition.singular);
  rank.put("condition_number", condition.condition);
  rank.put("weakest", condition.weakest);
  rank.put("translation_fixed_rotation_singular", condition.translation_fixed);
  rank.put("translation_free_rotation_singular", condition.translation_free);
  rank.put("units", "camera_left_rotation_rad_nav_centre_over_median_depth");
  rank.put("confidence", "conditional_fixed_landmarks_uncalibrated");
}

inline void write_significance(Object & record, const Geometry & geo)
{
  record.put("status", geo.common ? "available" : "no_common_valid_pairs");
  record.put("common", geo.common);
  record.put("invalid_uv", geo.invalid_uv);
  for (std::size_t i = 0; i < 3; ++i) {
    const char * names[] = {"global", "pnp", "supported"};
    Object pose(record.field(names[i]));
    pose.put("valid", geo.counts[i].valid);
    pose.put("invalid_depth", geo.counts[i].bad_depth);
    pose.put("invalid_projection", geo.counts[i].bad_projection);
    pose.put("out_of_image", geo.counts[i].out_of_image);
    write_distribution(pose.field("residual_px"), geo.residuals[i]);
  }
  write_distribution(record.field("projection_shift_px"), geo.shift);
  write_distribution(record.field("paired_gain_px"), geo.paired);
  write_distribution(record.field("authoritative_optical_depth_m"), geo.depth);
  record.put("d_xy_m", geo.d_xy);
  record.put("d_over_median_depth", geo.d_over_depth);
  record.put("harmonic_depth_m", geo.harmonic_depth);
  record.put("orientation_change_deg", geo.orientation_deg);
  record.put("g_total", geo.g_total);
  record.put("g_mean", geo.g_mean);
  record.put("g_relative", geo.g_relative);
  record.put("loss", "radial_huber_on_norm_over_nominal_sigma");
  record.put("loss_k", huber_k);
  record.put("loss_sigma_px", loss_sigma_px);
  record.put("loss_sigma_calibrated", false);
  record.put("full_median_gain_px", geo.residuals[0].median - geo.residuals[1].median);
  record.put("supported_median_gain_px", geo.residuals[0].median - geo.residuals[2].median);
  record.put("median_relative_gain", geo.median_relative);
  record.put("improved_fraction", geo.improved);
  record.put("worsened_fraction", geo.worsened);
  record.put("full_improved_supported_worsened", geo.common ?
    std::optional<bool>{geo.residuals[1].median < geo.residuals[0].median &&
    geo.residuals[2].median > geo.residuals[0].median} : std::nullopt);
}

struct Sample
{
  Pair current;
  Vec verification_xyz;
  std::size_t original_offset;
};

inline void write_replay(Object & record, const GLOBAL_MAP & map,
  const gmap_ordinary_ba::Problem & ba, const Connectivity & conn, const std::vector<Sample> & sample,
  const std::array<Pose, 3> & hypotheses, const CAM & cam, int h, int k, int width, int height)
{
  record.put("calibration", std::vector<double>{
    cam.fc[0], cam.fc[1], cam.cc[0], cam.cc[1], cam.alpha_c, cam.distortions[0], cam.distortions[1]});
  record.put("image_size", std::vector<int>{width, height});
  write_pose(record.field("T_G"), hypotheses[0]);
  write_pose(record.field("T_P"), hypotheses[1]);
  write_pose(record.field("T_C"), hypotheses[2]);

  auto & out = record.field("pairs");
  out << '[';
  const char * separator = "";
  for (const auto & row : sample) {
    out << separator;
    Object item(out);
    item.put("id", row.current.id.value);
    item.put("raw_uv", std::vector<double>{row.current.image.x, row.current.image.y});
    item.put("xyz", xyz_array(row.current.xyz));
    item.put("verification_xyz", xyz_array(row.verification_xyz));
    item.put("original_offset", row.original_offset);
    separator = ",";
  }
  out << ']';
  record.put("cross_region_ids", sorted_ids(conn.cross));

  std::vector<int> region_slots = conn.regions.historical;
  region_slots.insert(region_slots.end(), conn.regions.recent.begin(), conn.regions.recent.end());
  region_slots.push_back(h);
  region_slots.push_back(k);
  std::sort(region_slots.begin(), region_slots.end());
  region_slots.erase(std::unique(region_slots.begin(), region_slots.end()), region_slots.end());
  auto & relationship = record.field("observations");
  relationship << '[';
  separator = "";
  for (auto i : region_slots) {
    if (i < 0) { continue; }
    relationship << separator;
    Object item(relationship);
    item.put("id", map.KeyFDATA[i].keyframe_id);
    item.put("landmarks", sorted_ids(observed(map, {i})));
    separator = ",";
  }
  relationship << ']';

  auto & factors = record.field("ba_factors");
  factors << '[';
  separator = "";
  for (const auto & pose : ba.poses) {
    factors << separator;
    Object row(factors);
    row.put("id", map.KeyFDATA[pose.slot].keyframe_id);
    std::vector<uint64_t> lids;
    for (const auto & obs : pose.observations) { lids.push_back(obs.landmark_id.value); }
    row.put("landmarks_in_factor_order", lids);
    separator = ",";
  }
  factors << ']';
}

using AdaptiveAssessment = std::function<void(Object &, const Geometry &, const Conditioning &,
  const Connectivity &, const gmap_ordinary_ba::Problem &, const Coverage &, const IdSet &,
  const std::vector<Sample> &, std::size_t, const Vec &)>;

inline double log_assessment(const GLOBAL_MAP & map, const gmap_loop::LoopProposal & prop,
  const CAM & cam, const parameters & live_ba, int h, int k, bool z, const Vec & centre,
  const RepnpFit & repnp, gmap_loop::RevalidationDecision revalidation,
  std::optional<uint64_t> map_sequence, uint64_t authority_lifetime, uint64_t authority_epoch,
  int width, int height, AdaptiveAssessment adaptive = {}, double * output_us = nullptr)
{
  const bool legacy = directory() != nullptr;
  return log(legacy ? "authoritative_pre" : "adaptive_pre", [&](Object & record) {
    const auto begin = std::chrono::steady_clock::now();
    const auto elapsed = [](auto mark) {
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - mark).count();
      };
    provenance(record, prop);
    record.put("revalidation", gmap_loop::revalidation_name(revalidation));
    record.put("authoritative_map_sequence", map_sequence);
    record.put("authoritative_map_lifetime", authority_lifetime);
    record.put("authoritative_correction_epoch", authority_epoch);
    record.put("detection_map_sequence", prop.detection_map_sequence);
    record.put("detection_direct_weight", prop.detection_direct_weight);
    record.put("detection_attempt", prop.detection_attempt);
    record.put("update_z", z);
    record.put("local_original_m", xyz_array(prop.p_L_original));
    record.put("scope_classification", "unclassified_broader_utility");
    const bool fresh = revalidation == gmap_loop::RevalidationDecision::RequireRepnp;
    const auto & fit = fresh ? repnp.fit : prop.visual_fit;
    const auto n = prop.inlier_landmark_ids.size();
    record.put("original_pairs", n);
    if (!fit || repnp.capture_failed || prop.inlier_uvs.size() != n ||
      prop.inlier_xyz_at_verification.size() != n || !fit->nav_to_camera.is_finite() ||
      !centre.is_finite() || (fresh && repnp.final_offsets.size() != fit->scored_count) ||
      (!fresh && n != fit->scored_count))
    {
      record.put("status", "unavailable_fit_or_pairing");
      if (adaptive) {
        record.put("policy", "directional_v1");
        record.put("recommendation", "UNDETERMINED");
        record.put("decision_reason", "unavailable_fit_or_pairing");
      }
      return;
    }
    if (n > 4096) {
      record.put("status", "assessment_pair_limit");
      if (adaptive) {
        record.put("policy", "directional_v1");
        record.put("recommendation", "UNDETERMINED");
        record.put("decision_reason", "assessment_pair_limit");
      }
      return;
    }

    std::size_t unresolved = 0;
    std::vector<Sample> samples;
    std::vector<Pair> pairs;
    IdSet verified;
    for (std::size_t j = 0; j < (fresh ? repnp.final_offsets.size() : n); ++j) {
      const std::size_t i = fresh ? repnp.final_offsets[j] : j;
      if (i >= n) {
        record.put("status", "invalid_pair_offset");
      if (adaptive) {
        record.put("policy", "directional_v1");
        record.put("recommendation", "UNDETERMINED");
        record.put("decision_reason", "invalid_pair_offset");
      }
        return;
      }
      const auto id = prop.inlier_landmark_ids[i];
      std::size_t slot;
      if (!gmap_landmark_id::resolve_landmark_index(map, id, slot)) {
        ++unresolved;
        continue;
      }
      const Pair pair{id, prop.inlier_uvs[i], map.AnchorsDATA[slot].AnchorState};
      samples.push_back({pair, prop.inlier_xyz_at_verification[i], i});
      pairs.push_back(pair);
      verified.insert(id);
    }
    record.put("unresolved_final_pairs", unresolved);
    record.put("active_pairs", pairs.size());
    record.put("distinct_active", verified.size());
    if (fresh) {
      record.put("repnp_surviving_input_offsets", repnp.input_offsets.size());
      record.put("repnp_missing_input", n - repnp.input_offsets.size());
    }

    const auto & frame = map.KeyFDATA[k];
    std::array<Pose, 3> hypotheses{Pose{frame.Rn2c, frame.t_c2n},
      Pose{fit->nav_to_camera, centre}, Pose{frame.Rn2c, centre}};
    if (!z) { hypotheses[2].C[2] = frame.t_c2n[2]; }

    auto start = std::chrono::steady_clock::now();
    const auto geo = evaluate(pairs, hypotheses, cam, width, height);
    record.put("projection_us", elapsed(start));
    start = std::chrono::steady_clock::now();
    const auto fit_condition = condition(pairs, hypotheses[1], cam);
    record.put("condition_us", elapsed(start));
    start = std::chrono::steady_clock::now();
    const auto conn = connectivity(map, h, k);
    record.put("regional_us", elapsed(start));
    record.put("regional_set_us", conn.set_us);
    record.put("regional_intersection_us", conn.intersection_us);
    start = std::chrono::steady_clock::now();
    const auto ba = gmap_ordinary_ba::describe(map, live_ba);
    record.put("enumeration_us", elapsed(start));
    start = std::chrono::steady_clock::now();
    const auto coverage = measure_coverage(ba, conn.regions, k);
    record.put("coverage_us", elapsed(start));
    start = std::chrono::steady_clock::now();
    const auto direct_new = verified.size() - shared(verified, observed(map, {k})).size();
    const bool has_region = !conn.regions.recent.empty();
    const auto regional_new = verified.size() - shared(verified, conn.recent).size();
    record.put("novelty_us", elapsed(start));
    record.put("status", "evaluated");
    if (adaptive) {
      record.put("reused_analysis_us", elapsed(begin));
      adaptive(record, geo, fit_condition, conn, ba, coverage, verified, samples,
        direct_new, Vec(hypotheses[2].C - hypotheses[0].C));
      if (!legacy) { return; }
    }
    {
      Object reliability(record.field("reliability"));
      write_reliability(reliability, *fit, geo, fit_condition, pairs.size() - verified.size());
    }
    {
      Object significance(record.field("significance"));
      write_significance(significance, geo);
    }
    {
      Object scope(record.field("visibility"));
      write_connectivity(scope, map, conn);
    }
    {
      Object coverage_log(record.field("ba"));
      write_ba(coverage_log, map, live_ba, ba, conn, verified, coverage, h, k);
    }
    {
      Object novelty(record.field("novelty"));
      novelty.put("n_i", verified.size());
      novelty.put("new_direct", direct_new);
      novelty.put("new_regional", has_region ? std::optional<std::size_t>{regional_new} : std::nullopt);
      novelty.put("direct_fraction", ratio(direct_new, verified.size()));
      novelty.put("regional_fraction", has_region ? ratio(regional_new, verified.size()) : missing);
      novelty.put("safety", "unassessed_observation_opportunity");
    }
    std::size_t factor_rows = 0;
    for (const auto & pose : ba.poses) { factor_rows += pose.observations.size(); }
    const auto region_rows = conn.older.size() + conn.recent.size() +
      conn.old_endpoint.size() + conn.closing.size();
    constexpr unsigned replay_limit = 128;
    if (!pairs.empty() && pairs.size() <= 512 && factor_rows + region_rows * 6 <= 25000 &&
      replay_packets.load() < replay_limit)
    {
      // GMAP is the sole production assessment writer.
      ++replay_packets;
      start = std::chrono::steady_clock::now();
      {
        Object replay(record.field("replay"));
        write_replay(replay, map, ba, conn, samples, hypotheses, cam, h, k, width, height);
      }
      record.put("replay_serialize_us", elapsed(start));
      record.put("replay_status", "retained");
    } else {
      ++dropped_replays;
      record.put("replay_status", "not_retained_empty_or_limit");
    }
    record.put("dropped_replays", dropped_replays.load());
    record.put("render_us", elapsed(begin));
  }, bool(adaptive), output_us);
}

}  // namespace gmap_revisit_shadow

#endif
