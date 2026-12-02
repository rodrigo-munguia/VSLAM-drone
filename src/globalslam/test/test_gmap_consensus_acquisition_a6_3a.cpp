#include "cloop_consensus_shadow.hpp"
#include "gmap_consensus_acquisition.hpp"
#include "gmap_landmark_identity.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace acq = gmap_consensus_acquisition;
namespace shadow = cloop_consensus_shadow;

namespace
{
std::filesystem::path temp_dir(const char * name)
{
  if (const auto * root = std::getenv("GSLAM_ACQUISITION_TEST_ROOT")) {
    const auto out = std::filesystem::path(root) / name;
    std::filesystem::create_directories(out);
    return out;
  }
  std::string pattern =
    (std::filesystem::temp_directory_path() / "gslam-a63a.XXXXXX").string();
  if (!mkdtemp(pattern.data())) { throw std::runtime_error("mkdtemp failed"); }
  return pattern;
}

KEYFRAME make_kf(uint64_t id, double x, long source_ms)
{
  KEYFRAME kf{};
  kf.keyframe_id = id;
  kf.session_id[0] = 1;
  kf.epoch_id = 1;
  kf.t_c2n = kf.r_N = {x, 0., 0.};
  kf.t_c2n_local_original = {x + 0.1, 0., 0.};
  kf.local_original_valid = true;
  kf.Rn2c.eye();
  kf.Rr2c.eye();
  kf.Rn2r.eye();
  kf.t_c2r.zeros();
  kf.source_stamp_valid = true;
  kf.source_time_ms = source_ms;
  return kf;
}

LandmarkId add_landmark(GLOBAL_MAP & map, uint64_t historical_kf, const arma::vec::fixed<3> & xyz,
  double u, double v)
{
  G_ANCHOR anchor{};
  anchor.AnchorState = xyz;
  anchor.n_kf_matched = 1;
  anchor.init_KF = 0;
  const auto id = gmap_landmark_id::insert_landmark(map, anchor);
  auto & kf = map.KeyFDATA.at(historical_kf);
  kf.Matched_landmark_ids.push_back(id);
  kf.UV_Matched_points.emplace_back(u, v);
  return id;
}

GLOBAL_MAP make_map()
{
  GLOBAL_MAP map{};
  // Frames: reference 1, historicals 10/20/30/40, closings 100/200/300/400.
  map.KeyFDATA = {
    make_kf(1, 0., 1000),
    make_kf(10, -5., 1100),
    make_kf(20, -4., 1200),
    make_kf(30, -3., 1300),
    make_kf(40, -2., 1400),
    make_kf(100, 1., 2100),
    make_kf(200, 2., 2200),
    make_kf(300, 3., 2300),
    make_kf(400, 4., 2400),
  };
  map.idx_ref_pose_slam = 0;
  map.Vgraph.ones(map.KeyFDATA.size(), map.KeyFDATA.size());
  // Shared + per-historical landmarks so cross-KF alternatives can form compatible support.
  std::vector<LandmarkId> shared;
  for (int i = 0; i < 8; ++i) {
    shared.push_back(add_landmark(map, 1, {0.1 * i, 0.05 * i, 8. + 0.1 * i}, 200. + i, 120. + i));
  }
  for (std::size_t hi = 2; hi <= 4; ++hi) {
    for (const auto id : shared) {
      std::size_t index = 0;
      if (!gmap_landmark_id::resolve_landmark_index(map, id, index)) { continue; }
      map.KeyFDATA[hi].Matched_landmark_ids.push_back(id);
      map.KeyFDATA[hi].UV_Matched_points.emplace_back(200., 120.);
      map.AnchorsDATA[index].n_kf_matched += 1;
    }
    for (int i = 0; i < 4; ++i) {
      add_landmark(map, hi, {static_cast<double>(hi) + 0.1 * i, 0.1 * i, 8.5}, 210. + i, 125. + i);
    }
  }
  // Duplicate ownership on closing frames for ownership checks.
  for (std::size_t hi = 1; hi <= 4; ++hi) {
    const auto closing_index = hi + 4;
    for (const auto id : map.KeyFDATA[hi].Matched_landmark_ids) {
      map.KeyFDATA[closing_index].Matched_landmark_ids.push_back(id);
      map.KeyFDATA[closing_index].UV_Matched_points.emplace_back(200., 120.);
    }
  }
  gmap_landmark_id::rebuild_id_to_index(map);
  return map;
}

acq::Fit make_fit(uint64_t fit_id, uint64_t closing, uint64_t historical, uint64_t reference,
  const GLOBAL_MAP & map, const std::vector<LandmarkId> & landmarks, double dx,
  acq::Context seed, uint64_t ordinal)
{
  acq::Fit fit;
  fit.id = fit_id;
  fit.ordinal = ordinal;
  fit.historical = historical;
  fit.reference = reference;
  fit.seed = seed;
  fit.accepted = true;
  fit.gates_evaluated = true;
  fit.radius_m = 2.;
  fit.xy_gate_m = 6.;
  fit.mean_px_limit = 3.;
  fit.image_width = 400;
  fit.image_height = 240;
  fit.calibration = {200, 200, 200, 120, 0, 0, 0};
  fit.rank = 4;
  fit.condition = 10.;
  fit.rp = 0.5;
  // Must use the acquisition steady clock: residence eviction compares finish_ns to Clock::now().
  fit.finish_ns = acq::ns();
  fit.start_ns = fit.finish_ns > 1000 ? fit.finish_ns - 1000 : fit.finish_ns;
  const auto closing_kf = *std::find_if(map.KeyFDATA.begin(), map.KeyFDATA.end(),
    [&](const auto & kf) { return kf.keyframe_id == closing; });
  const auto historical_kf = *std::find_if(map.KeyFDATA.begin(), map.KeyFDATA.end(),
    [&](const auto & kf) { return kf.keyframe_id == historical; });
  const auto reference_kf = *std::find_if(map.KeyFDATA.begin(), map.KeyFDATA.end(),
    [&](const auto & kf) { return kf.keyframe_id == reference; });
  fit.closing_pose.emplace(closing_kf);
  fit.historical_pose.emplace(historical_kf);
  fit.reference_pose.emplace(reference_kf);
  fit.fitted_rotation.eye();
  fit.fitted_centre = fit.closing_pose->centre;
  fit.fitted_centre[0] += dx;
  for (const auto id : landmarks) {
    std::size_t index = 0;
    if (!gmap_landmark_id::resolve_landmark_index(map, id, index)) {
      throw std::runtime_error("missing landmark in make_fit");
    }
    const auto & xyz = map.AnchorsDATA[index].AnchorState;
    const auto u = 200. + 200. * (xyz[0] - fit.fitted_centre[0]) / xyz[2];
    const auto v = 120. + 200. * xyz[1] / xyz[2];
    fit.scored_offsets.push_back(static_cast<int>(fit.input.size()));
    fit.input.push_back({id.value, cv::Point2d(u, v), cv::Point2f(u, v),
      cv::Point3f(xyz[0], xyz[1], xyz[2]), xyz});
  }
  fit.total_input = fit.input.size();
  fit.scored_count = static_cast<int>(fit.input.size());
  fit.returned_count = fit.scored_count;
  fit.common = fit.input.size();
  return fit;
}

std::vector<LandmarkId> landmarks_for_historical(const GLOBAL_MAP & map, uint64_t historical)
{
  const auto & kf = *std::find_if(map.KeyFDATA.begin(), map.KeyFDATA.end(),
    [&](const auto & frame) { return frame.keyframe_id == historical; });
  return kf.Matched_landmark_ids;
}
}  // namespace

TEST(AcquisitionA63a, LegacyModeStillReplacesSameClosing)
{
  const auto dir = temp_dir("legacy");
  acq::Run run(dir / "consensus_acquisition.jsonl");
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  const auto lm = landmarks_for_historical(map, 10);
  auto a = make_fit(1, 100, 10, 1, map, {lm.begin(), lm.begin() + 6}, 0.8, ctx, 1);
  auto b = make_fit(2, 100, 10, 1, map, {lm.begin() + 2, lm.begin() + 8}, 0.55, ctx, 2);
  const auto first = run.common(map, a, ctx, 2);
  EXPECT_TRUE(first.retained_new_fit);
  EXPECT_FALSE(first.multi_candidate);
  EXPECT_EQ(first.events.size(), 1u);
  const auto second = run.common(map, b, ctx, 3);
  EXPECT_EQ(second.events.size(), 1u);
  EXPECT_EQ(second.events.front(), 2u);
  EXPECT_EQ(run.retained_candidates(), 1u);
}

TEST(AcquisitionA63a, MultiCandidateRetainsDistinctAlternativesAndDedupesGeometry)
{
  const auto dir = temp_dir("multi");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  const auto lm = landmarks_for_historical(map, 10);
  auto selected = make_fit(10, 100, 10, 1, map, {lm.begin(), lm.begin() + 6}, 0.80, ctx, 1);
  auto alternative = make_fit(11, 100, 10, 1, map, {lm.begin() + 1, lm.begin() + 7}, 0.45, ctx, 2);
  const auto first = run.common(map, selected, ctx, 2);
  const auto second = run.common(map, alternative, ctx, 3);
  ASSERT_EQ(second.events.size(), 2u);
  EXPECT_EQ(second.distinct_closings, 1u);
  ASSERT_EQ(second.candidates_per_closing.size(), 1u);
  EXPECT_EQ(second.candidates_per_closing.front().second, 2u);
  std::set<uint64_t> landmark_ids;
  for (const auto & row : second.landmarks) { landmark_ids.insert(row.id); }
  EXPECT_EQ(landmark_ids.size(), second.landmarks.size());
  EXPECT_GE(landmark_ids.size(), 7u);
  EXPECT_LE(landmark_ids.size(), 8u);
  // Shared landmark appears once with ownership preserved.
  const auto shared = std::find_if(second.landmarks.begin(), second.landmarks.end(),
    [&](const auto & row) { return row.id == lm[2].value; });
  ASSERT_NE(shared, second.landmarks.end());
  EXPECT_NE(std::find(shared->owners.begin(), shared->owners.end(), 10u), shared->owners.end());
}

TEST(AcquisitionA63a, TwoKfCapturedWithoutWaitingAndExtendedByAdditionalKfs)
{
  const auto dir = temp_dir("two_kf");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  auto a = make_fit(1, 100, 10, 1, map, landmarks_for_historical(map, 10), 0.8, ctx, 1);
  auto b = make_fit(2, 200, 20, 1, map, landmarks_for_historical(map, 20), 0.75, ctx, 2);
  run.common(map, a, ctx, 2);
  const auto two = run.common(map, b, ctx, 3);
  EXPECT_EQ(two.distinct_closings, 2u);
  EXPECT_EQ(two.events.size(), 2u);
  auto c = make_fit(3, 300, 30, 1, map, landmarks_for_historical(map, 30), 0.7, ctx, 3);
  auto d = make_fit(4, 400, 40, 1, map, landmarks_for_historical(map, 40), 0.65, ctx, 4);
  run.common(map, c, ctx, 4);
  const auto four = run.common(map, d, ctx, 5);
  EXPECT_EQ(four.distinct_closings, 4u);
  EXPECT_EQ(four.events.size(), 4u);
}

TEST(AcquisitionA63a, CandidateAndClosingBoundsAreObservable)
{
  const auto dir = temp_dir("bounds");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  const auto lm = landmarks_for_historical(map, 10);
  acq::Common last;
  // Same closing ordinal for all alternatives — production shares the closing-query ordinal.
  for (std::size_t i = 0; i < acq::candidates_per_closing_limit + 3; ++i) {
    auto fit = make_fit(100 + i, 100, 10, 1, map, lm, 0.5 + 0.01 * i, ctx, 1);
    last = run.common(map, fit, ctx, 2);
  }
  EXPECT_EQ(last.candidates_per_closing.front().second, acq::candidates_per_closing_limit);
  EXPECT_GT(last.overflow_evicted, 0u);

  // Five distinct closings: oldest closing cohort is retired.
  uint64_t live = 3;
  for (uint64_t closing : {200u, 300u, 400u, 500u}) {
    map.KeyFDATA.push_back(make_kf(closing, static_cast<double>(closing) / 100., 3000 + closing));
    map.Vgraph = arma::ones(map.KeyFDATA.size(), map.KeyFDATA.size());
    const auto hist = closing == 500 ? 10u : closing / 10;
    auto fit = make_fit(closing, closing, hist, 1, map, landmarks_for_historical(map, hist), 0.6, ctx,
      live);
    last = run.common(map, fit, ctx, live + 1);
    ++live;
  }
  EXPECT_LE(last.distinct_closings, acq::recent_limit);
  EXPECT_LE(last.events.size(), acq::recent_candidate_limit);
}

TEST(AcquisitionA63a, CoherentRefreshTransferAndNonSelectedSupport)
{
  const auto dir = temp_dir("replay");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};

  // Four closings × two alternatives each. Alternative (smaller dx) participates in
  // a coherent relative-support population; ordinal is per closing query.
  std::vector<acq::Fit> fits;
  const std::array<std::pair<uint64_t, uint64_t>, 4> closings{
    {{100, 10}, {200, 20}, {300, 30}, {400, 40}}};
  uint64_t id = 1;
  uint64_t ordinal = 1;
  acq::Common packet;
  for (const auto & [closing, hist] : closings) {
    const auto lm = landmarks_for_historical(map, hist);
    auto selected = make_fit(id++, closing, hist, 1, map, {lm.begin(), lm.begin() + 6}, 1.20, ctx,
      ordinal);
    auto alternative = make_fit(id++, closing, hist, 1, map, {lm.begin() + 1, lm.begin() + 7}, 0.80,
      ctx, ordinal);
    run.common(map, selected, ctx, ordinal + 1);
    packet = run.common(map, alternative, ctx, ordinal + 1);
    fits.push_back(std::move(selected));
    fits.push_back(std::move(alternative));
    ++ordinal;
  }
  EXPECT_EQ(packet.distinct_closings, 4u);
  EXPECT_EQ(packet.events.size(), 8u);
  EXPECT_TRUE(packet.complete);
  run.write_common(packet);
  run.summary(0, true);

  shadow::Cost cost;
  std::vector<shadow::Model> models;
  for (const auto & fit : fits) {
    // Unchanged coherent geometry → exact native reuse (R0 without silent stale innovation).
    auto model = shadow::refresh_fit(fit, packet, cost, false);
    EXPECT_STREQ(model.refresh, "exact_native_reuse") << "fit=" << fit.id;
    ASSERT_FALSE(model.fixed.empty()) << fit.id;
    models.push_back(std::move(model));
  }

  // Geometry change must not silently reuse stale native innovations.
  for (auto & landmark : packet.landmarks) {
    if (landmark.xyz) { (*landmark.xyz)[0] += 0.02; }
  }
  auto refreshed_alt = shadow::refresh_fit(fits[1], packet, cost, false);
  EXPECT_STRNE(refreshed_alt.refresh, "exact_native_reuse");

  // Non-selected alternatives (even fit ids) form a coherent support population using the
  // production transfer/significance helpers. Models share verified tracks for compatibility.
  shadow::Common support_packet = packet;
  support_packet.complete = true;
  std::vector<shadow::Model> alternatives;
  for (unsigned i = 0; i < 4; ++i) {
    shadow::Model m;
    m.id = 2 + 2 * i;  // non-selected fit identities from the multi-candidate window
    m.closing = closings[i].first;
    m.historical = 10;
    m.current.R.eye();
    m.current.C.zeros();
    m.fitted = m.current;
    m.fitted.C[0] = 0.80;
    m.calibration = {200, 200, 200, 120, 0, 0, 0};
    m.width = 400;
    m.height = 240;
    m.fraction = 1.;
    for (unsigned k = 0; k < 24; ++k) {
      const shadow::Vec xyz{(k % 6) * .29 - .6, (k / 6) * .29 - .4, 8. + (k % 5) * .5};
      const cv::Point2d uv{200. + 200. * (xyz[0] - 0.80) / xyz[2], 120. + 200. * xyz[1] / xyz[2]};
      m.fixed.push_back({LandmarkId{1000 + k}, uv, xyz});
      m.input_ids.insert(1000 + k);
      m.owners[1000 + k] = {10};
    }
    shadow::describe(m);
    alternatives.push_back(std::move(m));
  }
  const auto scored = shadow::score(alternatives, support_packet, cost);
  ASSERT_FALSE(scored.decisions.empty());
  bool any_mature = false;
  std::string states;
  for (const auto & lane : scored.decisions) {
    for (const auto & decision : lane) {
      states.append(decision.state).append(";");
      if (std::string_view(decision.state) == "mature_shadow") {
        any_mature = true;
        ASSERT_TRUE(decision.source.has_value());
        const auto source_id = alternatives[*decision.source].id;
        EXPECT_TRUE(source_id == 2 || source_id == 4 || source_id == 6 || source_id == 8);
      }
    }
  }
  EXPECT_TRUE(any_mature) << states;

  // Candidate-specific transfer remains evaluable for a non-selected alternative.
  const auto transferred = shadow::transfer(alternatives[1], alternatives[0].innovation());
  EXPECT_GT(transferred.count, 0u);

  // BA geometry change appears in a later coherent packet.
  const auto probe = landmarks_for_historical(map, 40).front();
  std::size_t probe_index = 0;
  ASSERT_TRUE(gmap_landmark_id::resolve_landmark_index(map, probe, probe_index));
  const double before = map.AnchorsDATA[probe_index].AnchorState[0];
  for (auto & anchor : map.AnchorsDATA) { anchor.AnchorState[0] += 0.15; }
  auto later_fit = make_fit(99, 400, 40, 1, map, landmarks_for_historical(map, 40), 0.8, ctx, ordinal);
  const auto later = run.common(map, later_fit, ctx, ordinal + 1);
  const auto moved = std::find_if(later.landmarks.begin(), later.landmarks.end(),
    [&](const auto & row) { return row.id == probe.value; });
  ASSERT_NE(moved, later.landmarks.end());
  ASSERT_TRUE(moved->xyz.has_value());
  EXPECT_NEAR((*moved->xyz)[0], before + 0.15, 1e-9);

  // Lifetime/generation boundary clears the window.
  const acq::Context next{1, 2, 1, 2};
  auto boundary = make_fit(1000, 100, 10, 1, map, landmarks_for_historical(map, 10), 0.8, next, 1);
  const auto cleared = run.common(map, boundary, next, 2);
  EXPECT_EQ(cleared.events.size(), 1u);
  EXPECT_EQ(cleared.distinct_closings, 1u);
}

TEST(AcquisitionA63a, CulledAndMissingGeometryAreExplicit)
{
  const auto dir = temp_dir("cull");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  const auto lm = landmarks_for_historical(map, 10);
  auto fit = make_fit(1, 100, 10, 1, map, lm, 0.8, ctx, 1);
  // Cull one landmark after the fit was formed.
  const auto culled = lm.front();
  map.AnchorsDATA.erase(
    std::remove_if(map.AnchorsDATA.begin(), map.AnchorsDATA.end(),
      [&](const auto & anchor) { return anchor.id == culled; }),
    map.AnchorsDATA.end());
  gmap_landmark_id::rebuild_id_to_index(map);
  for (auto & kf : map.KeyFDATA) {
    std::vector<LandmarkId> ids;
    std::vector<cv::Point2d> uvs;
    for (std::size_t i = 0; i < kf.Matched_landmark_ids.size(); ++i) {
      if (kf.Matched_landmark_ids[i] == culled) { continue; }
      ids.push_back(kf.Matched_landmark_ids[i]);
      if (i < kf.UV_Matched_points.size()) { uvs.push_back(kf.UV_Matched_points[i]); }
    }
    kf.Matched_landmark_ids = std::move(ids);
    kf.UV_Matched_points = std::move(uvs);
  }
  const auto packet = run.common(map, fit, ctx, 2);
  EXPECT_FALSE(packet.complete);
  const auto row = std::find_if(packet.landmarks.begin(), packet.landmarks.end(),
    [&](const auto & l) { return l.id == culled.value; });
  ASSERT_NE(row, packet.landmarks.end());
  EXPECT_FALSE(row->xyz.has_value());
}

TEST(AcquisitionA63a, TimeAndDistanceInputsPresentInPacket)
{
  const auto dir = temp_dir("drift_inputs");
  acq::Options options;
  options.multi_candidate = true;
  acq::Run run(dir / "consensus_acquisition.jsonl", acq::output_limit_bytes, options);
  auto map = make_map();
  const acq::Context ctx{1, 1, 1, 1};
  auto a = make_fit(1, 100, 10, 1, map, landmarks_for_historical(map, 10), 0.8, ctx, 1);
  auto b = make_fit(2, 200, 20, 1, map, landmarks_for_historical(map, 20), 0.7, ctx, 2);
  run.common(map, a, ctx, 2);
  const auto packet = run.common(map, b, ctx, 3);
  ASSERT_EQ(packet.retained.size(), 2u);
  ASSERT_TRUE(packet.retained[0].source_time_ms.has_value());
  ASSERT_TRUE(packet.retained[1].source_time_ms.has_value());
  ASSERT_TRUE(packet.retained[0].closing_xy_nav.has_value());
  ASSERT_TRUE(packet.retained[1].closing_xy_nav.has_value());
  const auto dt = *packet.retained[1].source_time_ms - *packet.retained[0].source_time_ms;
  EXPECT_EQ(dt, 100);
  const auto dx = (*packet.retained[1].closing_xy_nav)[0] - (*packet.retained[0].closing_xy_nav)[0];
  EXPECT_NEAR(dx, 1.0, 1e-9);
  run.write_common(packet);
  run.summary(0, true);
}
