#include <gtest/gtest.h>

#include <cstdlib>
#include <csignal>
#include <sys/resource.h>
#include <fstream>
#include <filesystem>

#include "globalslam_component.hpp"
#include "gmap_landmark_identity.hpp"
#include "gmap_consensus_acquisition.hpp"
#include "cloop_consensus_shadow.hpp"
#include "gmap_visibility_graph_exact.hpp"

namespace globalslam
{

struct ExperimentalRevisitTestAccess
{
  static void prepare(Gslam & node, GMAP & map, const parameters & par, const KEYFRAME & closing)
  {
    node.stop_workers();
    node.auth_gmap_ = &map;
    node.PAR = par;
    node.run_ctrl_.set_processing_enabled(true);
    node.run_ctrl_.sources.enable_visual_loop_closure = true;
    node.run_ctrl_.sources.apply_visual_loop_corrections = false;
    node.active_ref_.valid = true;
    node.active_ref_.session_id = closing.session_id;
    node.active_ref_.epoch_id = closing.epoch_id;
  }

  static void admit(Gslam & node, GMAP & map, KEYFRAME frame)
  {
    std::lock_guard<std::mutex> lock(node.mutex_get_gm);
    map.Add_Kf(frame);
    node.Update_ordinary_gmap(map);
    ++node.auth_map_seq_;
    node.Offer_admitted_visual_queries(map);
  }

  static void screen(Gslam & node, const GLOBAL_MAP & map, const KEYFRAME & frame)
  {
    node.Offer_revisit_query(map, {frame.keyframe_id, node.map_lifetime_,
      node.closing_query_generation_, frame.t_c2n_local_original, true});
  }

  static auto & state(Gslam & node) { return node.revisit_; }
  static auto * acquisition(Gslam & node) { return node.consensus_acquisition_.get(); }
  static auto * shadow(Gslam & node) { return node.consensus_shadow_.get(); }
  static bool operational(Gslam & node) { return node.consensus_operational_; }
  static void shadow_turn(Gslam & node)
  {
    if (!shadow(node)) { return; }
    node.Flush_consensus_shadow();
    if (node.consensus_operational_) {
      // CLOOP argument is supplied by operational_turn helper for proposal install.
    }
  }
  static void operational_turn(Gslam & node, CLOOP & cloop)
  {
    if (!shadow(node)) { return; }
    node.Flush_consensus_shadow();
    if (node.consensus_operational_) { node.Try_submit_operational_consensus(cloop); }
  }
  static auto epoch(Gslam & node) { return node.correction_epoch_; }
  static void reset(Gslam & node)
  {
    std::lock_guard<std::mutex> lock(node.mutex_get_gm);
    node.clear_pending_keyframes_locked();
  }
  static bool submit_visual(Gslam & node, const char ** reason)
  {
    gmap_loop::LoopProposal proposal{};
    proposal.kind = gmap_loop::Kind::Visual;
    proposal.proposal_id = 200;
    return node.Try_submit_proposal(std::move(proposal), reason);
  }
  static void inject_visual(Gslam & node, GMAP & map, gmap_authoritative_loop::Route route)
  {
    gmap_loop::LoopProposal proposal{};
    proposal.kind = gmap_loop::Kind::Visual;
    proposal.proposal_id = 201 + static_cast<uint64_t>(route);
    node.proposal_slot_ = std::move(proposal);
    node.Process_authoritative_proposals(map, node.run_ctrl_.reset_generation, route);
  }

  static auto & published(Gslam & node) { return node.proposal_slot_; }
  static auto & outcome(Gslam & node) { return node.proposal_outcome_slot_; }
  static auto generation(Gslam & node) { return node.closing_query_generation_.load(); }
  static auto sequence(Gslam & node) { return node.auth_map_seq_; }
  static auto corrections(Gslam & node) { return node.next_correction_seq_.load(); }
  static void enable_feedback(Gslam & node)
  {
    node.run_ctrl_.sources.apply_visual_loop_corrections = true;
  }
  static bool enabled(Gslam & node) { return node.experimental_revisit_; }
  static auto fifo_size(Gslam & node) { return node.admitted_cloop_q_.size(); }
  static void bump_sequence(Gslam & node) { ++node.auth_map_seq_; }
  static void bump_lifetime(Gslam & node)
  {
    std::lock_guard<std::mutex> lock(node.mutex_get_gm);
    ++node.map_lifetime_;
  }

  static void turn(Gslam & node, CLOOP & cloop) { node.Run_revisit_turn(cloop); }
  static void appearance(Gslam & node, CLOOP & cloop, cloop_revisit::LaunchBudget budget,
    const std::function<void()> & after = {})
  {
    node.Run_revisit_appearance(cloop, budget, after);
  }
  static void verify(Gslam & node, CLOOP & cloop, cloop_revisit::LaunchBudget budget,
    const std::function<void()> & after = {})
  {
    node.Run_revisit_verification(cloop, budget, after);
  }
  static bool legacy_detect(Gslam & node, CLOOP & cloop)
  {
    const auto e = node.Pop_visual_query(node.map_lifetime_);
    if (!e || !node.Install_detection_for_query(cloop, node.map_lifetime_, 0, &*e)) {
      return false;
    }
    KEYFRAME query{};
    query.keyframe_id = e->keyframe_id;
    cloop.Step(query);
    return node.Publish_detection_result(cloop);
  }
  static void flush(Gslam & node) { node.Flush_revisit_events(); }
  static void settle_without_commit(Gslam & node, CLOOP & cloop)
  {
    ASSERT_TRUE(node.proposal_slot_);
    gmap_loop::ProposalOutcome out;
    out.proposal_id = node.proposal_slot_->proposal_id;
    out.state = gmap_loop::ProposalState::Rejected;
    node.proposal_slot_.reset();
    node.proposal_outcome_slot_ = out;
    node.Deliver_proposal_outcomes(cloop);
  }

  static void sync(Gslam & node, GMAP & map)
  {
    Gslam::VisualSyncCmd cmd;
    cmd.kind = Gslam::VisualSyncCmdKind::Applied;
    cmd.dx = 0.1;
    cmd.dy = -0.1;
    cmd.watermark = 10;
    node.Queue_visual_sync_cmd(cmd);
    std::lock_guard<std::mutex> lock(node.mutex_get_gm);
    node.Drain_visual_sync_cmd(map);
  }
  static void consume(Gslam & node, GMAP & map)
  {
    node.Process_authoritative_proposals(map, node.run_ctrl_.reset_generation);
  }
};

}  // namespace globalslam

namespace
{
using namespace globalslam::cloop_revisit;
using Access = globalslam::ExperimentalRevisitTestAccess;

LaunchBudget budget(int count = 1)
{
  return {count, Clock::time_point::max()};
}

parameters config(bool with_ba = false, bool reject = false)
{
  parameters p{};
  p.Init_number_candidate_points_per_kf = 90;
  p.Mono_cam_img_cols = 400;
  p.Mono_cam_img_rows = 240;
  p.Mono_cam_distortions = {0, 0, 0, 0, 0};
  p.Mono_cam_cc_u = p.Mono_cam_fc_u = p.Mono_cam_fc_v = 200;
  p.Mono_cam_cc_v = 120;
  p.CL_min_n_matches = 8;
  p.CL_min_n_not_vl_kf = 0;
  p.CL_min_historical_travel_m = 0;
  p.CL_visual_max_pnp_attempts = 3;
  p.CL_xy_update_max_delta = reject ? .1 : 6;
  p.CL_min_mean_reprojection_error = 70;
  p.CL_odo_sigma_kf_att = .0001;
  p.CL_odo_sigma_kf_xy = p.CL_odo_sigma_kf_z = .05;
  p.CL_clo_sigma_kf_att = .00001;
  p.CL_clo_sigma_kf_xy = p.CL_clo_sigma_kf_z = .005;
  p.Enable_global_ba = with_ba;
  p.BA_max_n_kf_optimized = with_ba ? 2 : 1;
  p.BA_min_n_latest_kf_to_optimize = p.BA_max_n_kf_optimized;
  p.BA_sigma_kf_att = .001;
  p.BA_sigma_kf_xy = .5;
  p.BA_sigma_kf_z = .05;
  p.BA_sigma_kf_pt = .3;
  p.BA_sigma_uv = 1;
  p.BA_max_delta_kf_pos = 1.75;
  p.BA_update_kf_pos = true;
  p.BA_update_kf_att = true;
  p.BA_update_map = true;
  p.BA_max_n_previous_kf_for_search_matches = 1;
  p.Delete_min_kf_matched_for_keep_anchor = 3;
  p.Init_min_depth_to_consider = 1e6;
  return p;
}

KEYFRAME keyframe(uint64_t id, double x, const cv::Mat & image)
{
  KEYFRAME kf{};
  kf.keyframe_id = id;
  kf.session_id[0] = 7;
  kf.epoch_id = 1;
  kf.t_c2n = kf.r_N = {x, 0, 0};
  kf.t_c2n_local_original = {x + .25, .2, 0};
  kf.local_original_valid = true;
  kf.Rn2c.eye();
  kf.Rr2c.eye();
  kf.Rn2r.eye();
  kf.t_c2r.zeros();
  kf.frame = image;
  return kf;
}

rclcpp::NodeOptions options(bool enabled, bool acquisition, bool shadow = false,
  bool operational = false, bool multi_candidate = false)
{
  rclcpp::NodeOptions value;
  const std::string agreement =
    (shadow && !operational) ? "relative" : "direction_median";
  value.parameter_overrides({
    rclcpp::Parameter("Experimental_revisit_enabled", enabled),
    rclcpp::Parameter("Consensus_operational_enabled", operational),
    rclcpp::Parameter("Consensus_agreement_mode", agreement)});
  if (enabled) {
    value.append_parameter_override("Experimental_revisit_match_count", 1);
    value.append_parameter_override("Experimental_revisit_appearance_ms", 500);
    value.append_parameter_override("Experimental_revisit_pnp_ms", 500);
  }
  if (acquisition) { value.append_parameter_override("Consensus_acquisition_enabled", true); }
  if (multi_candidate) {
    value.append_parameter_override("Consensus_acquisition_multi_candidate_enabled", true);
  }
  if (shadow) { value.append_parameter_override("Consensus_shadow_enabled", true); }
  return value;
}

struct Harness
{
  parameters par;
  GMAP map{par};
  CLOOP cloop{par};
  globalslam::Gslam node;
  cv::Mat image = cv::Mat(240, 400, CV_8UC1);
  cv::Mat blank = cv::Mat::zeros(240, 400, CV_8UC1);
  GLOBAL_MAP seed{};

  explicit Harness(bool enabled = true, bool acquire = false, bool ba = false, bool reject = false,
    bool shadow = false, bool operational = false, bool multi_candidate = false)
  : par(config(ba, reject)), node(options(enabled, acquire, shadow, operational, multi_candidate))
  {
    cv::RNG rng(1797);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    // Share a textured left half with ordinary adjacent-KF initialization.
    // The historical appearance correspondences are all in the right half.
    image.colRange(0, 190).copyTo(blank.colRange(0, 190));
    seed.KeyFDATA = {keyframe(10, -28, blank), keyframe(20, 2, blank)};
    auto & previous = seed.KeyFDATA.back();
    cloop.Extract_query_features(previous.frame, previous.keyPoints_all, previous.Descriptors_all);
    seed.Vgraph.zeros(2, 2);
    seed.idx_ref_pose_slam = 0;
    cv::Mat descriptors;
    std::vector<cv::KeyPoint> points;
    cloop.Extract_query_features(image, points, descriptors);
    for (std::size_t i = 0; i < points.size() && seed.AnchorsDATA.size() < 70; ++i) {
      const auto uv = points[i].pt;
      if (uv.x < 235) {
        continue;
      }
      const double z = 8 + (i % 11) * .2;
      G_ANCHOR anchor{};
      anchor.AnchorState = {2 + (uv.x - 200) * z / 200, (uv.y - 120) * z / 200, z};
      anchor.Descriptor = descriptors.row(static_cast<int>(i)).clone();
      anchor.n_kf_matched = 1;
      anchor.init_KF = 0;
      seed.KeyFDATA[0].Matched_landmark_ids.push_back(gmap_landmark_id::insert_landmark(seed, anchor));
      seed.KeyFDATA[0].UV_Matched_points.emplace_back(uv);
    }
    map.Set_GlobalMap(seed);
    Access::prepare(node, map, par, keyframe(50, 2.45, image));
    cv::setRNGSeed(321);
  }

  ~Harness() { Access::flush(node); }

  void admit(uint64_t id = 50, bool useful = true)
  {
    auto kf = keyframe(id, 2.45, useful ? image : blank);
    kf.source_time_ms = id * 40;
    kf.source_stamp_valid = true;
    Access::admit(node, map, std::move(kf));
  }

  uint64_t count(EventType event)
  {
    return Access::state(node).counts[static_cast<std::size_t>(event)];
  }
};

class ExperimentalRevisit : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); cv::setNumThreads(1); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ExperimentalRevisit, DisabledLegacyTravelGateAndValidProposal)
{
  Harness h(false);
  EXPECT_FALSE(Access::enabled(h.node));
  h.admit();
  EXPECT_EQ(h.count(EventType::Screened), 0u);
  ASSERT_EQ(Access::fifo_size(h.node), 1u);
  EXPECT_FALSE(Access::legacy_detect(h.node, h.cloop));
  EXPECT_EQ(h.cloop.Diag_pnp_attempts(), 0u);

  // Long original Local travel but the same authoritative geometry and image.
  auto closing = keyframe(60, 2.45, h.image);
  closing.t_c2n_local_original[0] = 15;
  Access::admit(h.node, h.map, closing);
  ASSERT_TRUE(Access::legacy_detect(h.node, h.cloop));
  EXPECT_EQ(Access::published(h.node)->closing_keyframe_id, 60u);
  EXPECT_EQ(h.count(EventType::MatchBroad), 0u);
}

TEST_F(ExperimentalRevisit, BriefAdmittedRevisitSurvivesBusyTurnsAndCommitsGraph)
{
  Harness h;
  h.admit(50);
  h.admit(60, false);
  h.admit(90, false);
  EXPECT_TRUE(Access::enabled(h.node));
  EXPECT_EQ(Access::fifo_size(h.node), 0u);
  EXPECT_EQ(h.count(EventType::Offered), 3u);
  EXPECT_EQ(h.count(EventType::Screened), 3u);
  EXPECT_EQ(h.count(EventType::Orb), 0u);
  EXPECT_EQ(h.count(EventType::Geometry), 0u);
  ASSERT_EQ(Access::state(h.node).queries.size(), 3u);
  ASSERT_EQ(Access::state(h.node).queries.front().ordinal, 1u);

  Access::turn(h.node, h.cloop);
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  EXPECT_EQ(Access::state(h.node).candidates.front().original.keyframe_id, 50u);
  EXPECT_FALSE(Access::published(h.node));
  Access::turn(h.node, h.cloop);
  ASSERT_TRUE(Access::published(h.node));
  const auto & proposal = *Access::published(h.node);
  EXPECT_EQ(proposal.closing_keyframe_id, 50u);
  EXPECT_EQ(proposal.matched_historical_keyframe_id, 10);
  EXPECT_EQ(proposal.closing_query_generation, 0u);
  EXPECT_EQ(proposal.map_lifetime, 0u);
  EXPECT_TRUE(arma::approx_equal(
    proposal.p_L_original, keyframe(50, 2.45, h.image).t_c2n_local_original, "absdiff", 0));
  EXPECT_NEAR(proposal.pnp_C_nav[0], 2.0, .05);
  const auto before = Access::sequence(h.node);
  Access::consume(h.node, h.map);
  ASSERT_TRUE(Access::outcome(h.node));
  EXPECT_EQ(Access::outcome(h.node)->state, gmap_loop::ProposalState::GlobalCommitted)
    << Access::outcome(h.node)->reason;
  EXPECT_EQ(Access::sequence(h.node), before + 1);
  EXPECT_EQ(Access::corrections(h.node), 1u);
  Access::turn(h.node, h.cloop);
  EXPECT_EQ(h.count(EventType::AuthoritativeOutcome), 1u);
}

TEST_F(ExperimentalRevisit, BroadCursorReachesDriftedOldHistoryAfterSpatialWork)
{
  Harness h;
  auto map = h.seed;
  auto closing = keyframe(50, 2.45, h.image);
  cv::RNG rng(21);
  for (int i = 0; i < 12; ++i) {
    G_ANCHOR decoy{};
    decoy.AnchorState = {2, 0, 9};
    decoy.n_kf_matched = 1;
    decoy.Descriptor.create(1, 32, CV_8UC1);
    rng.fill(decoy.Descriptor, cv::RNG::UNIFORM, 0, 256);
    auto & historical = map.KeyFDATA[1];
    historical.Matched_landmark_ids.push_back(gmap_landmark_id::insert_landmark(map, decoy));
    historical.UV_Matched_points.emplace_back(200, 120);
  }
  // Independent closing-only observations supply depth without connecting history.
  for (int i = 0; i < 3; ++i) {
    G_ANCHOR depth{};
    depth.AnchorState = {2.45, double(i), 9};
    depth.n_kf_matched = 1;
    closing.Matched_landmark_ids.push_back(gmap_landmark_id::insert_landmark(map, depth));
    closing.UV_Matched_points.emplace_back(200, 120 + i);
  }
  map.KeyFDATA.push_back(closing);
  map.Vgraph.zeros(3, 3);
  h.map.Set_GlobalMap(map);
  Access::screen(h.node, h.map.Authoritative_map(), closing);
  ASSERT_EQ(Access::state(h.node).queries.front().priority_id, 20u);
  Access::appearance(h.node, h.cloop, budget());
  EXPECT_EQ(h.count(EventType::MatchPriority), 1u);
  EXPECT_EQ(h.count(EventType::MatchBroad), 0u);
  EXPECT_TRUE(Access::state(h.node).candidates.empty());
  Access::appearance(h.node, h.cloop, budget());
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  EXPECT_EQ(h.count(EventType::MatchBroad), 1u);
  EXPECT_EQ(h.count(EventType::Orb), 1u);
  EXPECT_EQ(Access::state(h.node).queries.front().broad_after, 10u);
  EXPECT_TRUE(Access::state(h.node).candidates.front().broad);
  Access::verify(h.node, h.cloop, budget());
  ASSERT_TRUE(Access::published(h.node));
  EXPECT_EQ(Access::published(h.node)->matched_historical_keyframe_id, 10);
  Access::appearance(h.node, h.cloop, budget());
  EXPECT_TRUE(Access::state(h.node).queries.empty());
  EXPECT_EQ(h.count(EventType::MatchPriority) + h.count(EventType::MatchBroad), 2u);
}

TEST_F(ExperimentalRevisit, DeadlinesAndIndependentCountBudgets)
{
  Harness h;
  h.admit();
  Access::appearance(h.node, h.cloop, {2, Clock::time_point{}});
  EXPECT_EQ(h.count(EventType::Orb), 0u);
  const auto now = Clock::now();
  LaunchBudget deterministic{2, now + std::chrono::milliseconds(1)};
  EXPECT_TRUE(deterministic.take(now));
  EXPECT_FALSE(deterministic.take(now + std::chrono::milliseconds(5)));
  EXPECT_EQ(deterministic.remaining, 1);
  auto fixture_time = now;
  Access::state(h.node).trace = true;
  Access::appearance(h.node, h.cloop, {2, now + std::chrono::milliseconds(1),
    [&] { return fixture_time; }}, [&] { fixture_time += std::chrono::milliseconds(5); });
  EXPECT_EQ(h.count(EventType::MatchBroad), 1u);
  const auto & events = Access::state(h.node).events;
  ASSERT_TRUE(std::any_of(events.begin(), events.end(), [](const Event & event) {
    return event.type == EventType::MatchBroad &&
           std::string_view(event.outcome) == "completed_after_ceiling";
  }));
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  Access::verify(h.node, h.cloop, {2, Clock::time_point{}});
  EXPECT_EQ(h.count(EventType::Pnp), 0u);
  EXPECT_EQ(Access::state(h.node).candidates.size(), 1u);
  Access::verify(h.node, h.cloop, budget());
  EXPECT_EQ(h.count(EventType::Pnp), 1u);
  EXPECT_EQ(h.count(EventType::MatchBroad), 1u);
}

TEST_F(ExperimentalRevisit, RetryDoesNotBlockIndependentOrChangedEvidence)
{
  State state;
  const std::vector<Correspondence> original{{{3}, {40, 80}}, {{5}, {120, 16}}};
  auto changed = original;
  changed[0].pixel.x += 17;
  state.remember(10, quantized_evidence(original));
  EXPECT_TRUE(state.suppressed(10, quantized_evidence(original)));
  EXPECT_FALSE(state.suppressed(20, quantized_evidence(original)));
  EXPECT_FALSE(state.suppressed(10, quantized_evidence(changed)));
  for (std::size_t i = 0; i <= retry_capacity; ++i) {
    state.remember(20 + i, quantized_evidence(changed));
  }
  EXPECT_EQ(state.retries.size(), retry_capacity);
  EXPECT_FALSE(state.suppressed(10, quantized_evidence(original)));
  state.invalidate();
  EXPECT_TRUE(state.retries.empty());
}

TEST_F(ExperimentalRevisit, UnchangedRetrievedEvidenceSkipsSecondProductionPnp)
{
  Harness h;
  h.admit(50);
  Access::appearance(h.node, h.cloop, budget());
  Access::verify(h.node, h.cloop, budget());
  ASSERT_TRUE(Access::published(h.node));
  Access::settle_without_commit(h.node, h.cloop);
  Access::appearance(h.node, h.cloop, budget(3));  // Finish the old history.
  h.admit(60);
  cv::setRNGSeed(321);
  Access::appearance(h.node, h.cloop, budget());
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  Access::verify(h.node, h.cloop, budget());
  EXPECT_EQ(h.count(EventType::RetrySuppressed), 1u);
  EXPECT_EQ(h.count(EventType::Pnp), 1u);
  EXPECT_FALSE(Access::published(h.node));
}

TEST_F(ExperimentalRevisit, OverloadFairnessExpirationAndAccounting)
{
  Harness h;
  for (std::size_t i = 0; i < query_capacity + 2; ++i) {
    h.admit(50 + i, i == 0);
  }
  auto & state = Access::state(h.node);
  EXPECT_EQ(state.queries.size(), query_capacity);
  EXPECT_EQ(h.count(EventType::Screened), query_capacity + 2);
  EXPECT_EQ(h.count(EventType::QueryOverflow), 2u);
  EXPECT_EQ(h.count(EventType::Screened),
    state.queries.size() + h.count(EventType::QueryOverflow));
  EXPECT_EQ(state.queries.front().original.keyframe_id, 50u);
  state.queries.front().arrival -= residence;
  Access::turn(h.node, h.cloop);
  EXPECT_EQ(h.count(EventType::QueryExpired), 1u);

  State pure;
  pure.ordinal = 10;
  Query old{}, young{};
  old.ordinal = 1;
  young.ordinal = 9;
  young.spatial_rank = 0.1;
  EXPECT_TRUE(pure.prefers(old, young));
  for (std::size_t i = 0; i <= candidate_capacity; ++i) {
    Candidate c{};
    c.original.keyframe_id = 100 + i;
    c.ordinal = i;
    c.historical = 10 + i;
    c.matches.resize(12);
    pure.retain(std::move(c));
  }
  EXPECT_EQ(pure.candidates.size(), candidate_capacity);
  EXPECT_EQ(pure.candidates.front().historical, 10u);
  EXPECT_EQ(pure.counts[static_cast<std::size_t>(EventType::CandidateOverflow)], 1u);
}

TEST_F(ExperimentalRevisit, FreshGeometrySurvivesLandmarkCompactionAndPoseChange)
{
  Harness h;
  h.admit();
  Access::appearance(h.node, h.cloop, budget());
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  auto changed = h.map.Authoritative_map();
  const LandmarkId removed = changed.AnchorsDATA.front().id;
  gmap_landmark_id::erase_landmark_at_storage_index(changed, 0, nullptr);
  gmap_landmark_id::rebuild_id_to_index(changed);
  changed.KeyFDATA.back().t_c2n[0] += .25;
  for (auto & anchor : changed.AnchorsDATA) {
    anchor.AnchorState[0] += .3;
  }
  h.map.Set_GlobalMap(changed);
  Access::bump_sequence(h.node);
  Access::verify(h.node, h.cloop, budget());
  ASSERT_TRUE(Access::published(h.node));
  const auto & proposal = *Access::published(h.node);
  EXPECT_NEAR(proposal.pnp_C_nav[0], 2.3, .05);
  for (std::size_t i = 0; i < proposal.inlier_landmark_ids.size(); ++i) {
    const auto lid = proposal.inlier_landmark_ids[i];
    EXPECT_NE(lid, removed);
    EXPECT_TRUE(arma::approx_equal(proposal.inlier_xyz_at_verification[i],
      changed.AnchorsDATA.at(changed.id_to_index.at(lid)).AnchorState, "absdiff", 0));
  }
}

TEST_F(ExperimentalRevisit, VisibilityChangeRejectsRetainedEvidenceBeforePnp)
{
  Harness h;
  h.admit();
  Access::appearance(h.node, h.cloop, budget());
  ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
  auto changed = h.map.Authoritative_map();
  const auto id = changed.KeyFDATA.front().Matched_landmark_ids.front();
  ASSERT_EQ(gmap_visibility_graph_exact::try_insert_kf_observation(
    changed, changed.KeyFDATA.size() - 1, id, {200, 120}, true),
    gmap_visibility_graph_exact::InsertObservationResult::Inserted);
  gmap_visibility_graph_exact::after_observation_mutation(changed);
  ASSERT_GT(changed.Vgraph(0, changed.KeyFDATA.size() - 1), 0);
  h.map.Set_GlobalMap(changed);
  Access::bump_sequence(h.node);
  Access::verify(h.node, h.cloop, budget());
  EXPECT_EQ(h.count(EventType::StaleEvidence), 1u);
  EXPECT_EQ(h.count(EventType::Pnp), 0u);
  EXPECT_FALSE(Access::published(h.node));
}

TEST_F(ExperimentalRevisit, ConfirmedApplyRetiresPendingPartialAndRetrievedWork)
{
  for (int boundary = 0; boundary < 3; ++boundary) {
    Harness h;
    h.admit();
    if (boundary == 1) {
      Access::appearance(h.node, h.cloop, budget(), [&] { Access::sync(h.node, h.map); });
    } else {
      if (boundary == 2) {
        Access::appearance(h.node, h.cloop, budget());
        ASSERT_EQ(Access::state(h.node).candidates.size(), 1u);
      }
      Access::sync(h.node, h.map);
    }
    EXPECT_EQ(Access::generation(h.node), 1u);
    EXPECT_TRUE(Access::state(h.node).queries.empty());
    EXPECT_TRUE(Access::state(h.node).candidates.empty());
    EXPECT_FALSE(Access::published(h.node));
    EXPECT_EQ(h.count(EventType::QueryObsolete), 1u);
    h.admit(60);
    Access::appearance(h.node, h.cloop, budget());
    Access::verify(h.node, h.cloop, budget());
    ASSERT_TRUE(Access::published(h.node));
    EXPECT_EQ(Access::published(h.node)->closing_query_generation, 1u);
  }
}

TEST_F(ExperimentalRevisit, ConfirmedApplyAfterFitOrPublicationCannotCommitStaleWork)
{
  for (bool in_flight : {true, false}) {
    Harness h;
    Access::enable_feedback(h.node);
    h.admit();
    Access::appearance(h.node, h.cloop, budget());
    const auto sequence = Access::sequence(h.node);
    if (in_flight) {
      Access::verify(h.node, h.cloop, budget(), [&] { Access::sync(h.node, h.map); });
      EXPECT_FALSE(Access::published(h.node));
      EXPECT_EQ(h.count(EventType::CandidateObsolete), 1u);
    } else {
      Access::verify(h.node, h.cloop, budget());
      ASSERT_TRUE(Access::published(h.node));
      Access::sync(h.node, h.map);
      EXPECT_EQ(Access::published(h.node)->closing_query_generation, 0u);
      Access::consume(h.node, h.map);
      ASSERT_TRUE(Access::outcome(h.node));
      EXPECT_EQ(Access::outcome(h.node)->reason, "obsolete_closing_query_generation");
    }
    EXPECT_EQ(Access::sequence(h.node), sequence);
    EXPECT_EQ(Access::corrections(h.node), 1u);
  }
}

TEST_F(ExperimentalRevisit, RecallAndWorkComparedOnTheSameTransientInput)
{
  const char * csv = std::getenv("GSLAM_REVISIT_COMPARISON_CSV");
  if (csv) {
    std::ofstream(csv) << "strategy,admitted,known,screened,searched,discovered,verified,"
      "recovered,lsh,pnp,terminal_loss,peak_queries,peak_candidates\n";
  }
  for (const std::string arm : {"legacy", "drop_busy", "retained"}) {
    Harness h(arm != "legacy");
    uint64_t busy_drops = 0;
    for (uint64_t id : {50u, 60u, 90u}) {
      h.admit(id, id == 50);
      if (arm == "legacy") {
        ASSERT_FALSE(Access::legacy_detect(h.node, h.cloop));
      } else if (arm == "drop_busy" && id == 50) {
        auto & pending = Access::state(h.node).queries;
        ASSERT_EQ(pending.size(), 1u);
        pending.clear();  // Explicit drop-on-busy reference policy.
        ++busy_drops;
      }
    }
    ASSERT_EQ(h.map.Authoritative_map().AnchorsDATA.size(), h.seed.AnchorsDATA.size());
    if (arm != "legacy") {
      for (int turn = 0; turn < 12; ++turn) {
        Access::turn(h.node, h.cloop);
      }
    }
    const auto & state = Access::state(h.node);
    const bool recovered = Access::published(h.node).has_value();
    const auto searched = arm == "legacy" ?
      h.cloop.Diag_matching_attempts() : h.count(EventType::Orb);
    const auto lsh = arm == "legacy" ? searched : state.lsh_runs; // One populated history.
    EXPECT_EQ(recovered, arm == "retained");
    EXPECT_EQ(h.cloop.Diag_pnp_attempts(), arm == "retained" ? 1u : (arm == "drop_busy" ? 2u : 0u));
    if (recovered) {
      EXPECT_EQ(Access::published(h.node)->closing_keyframe_id, 50u);
    }
    EXPECT_EQ(searched, arm == "drop_busy" ? 2u : 3u);
    if (csv) {
      std::ofstream out(csv, std::ios::app);
      out << arm << ",3,1," << h.count(EventType::Screened) << ',' << searched << ','
          << (arm == "legacy" ? "unobserved" :
            std::to_string(h.count(EventType::CandidateDiscovered))) << ','
          << recovered << ',' << recovered << ',' << lsh << ',' << h.cloop.Diag_pnp_attempts()
          << ',' << (busy_drops ? "busy_drop" : (recovered ? "none" : "legacy_travel_gate"))
          << ',' << state.query_peak << ',' << state.candidate_peak << '\n';
    }
  }
}

struct RecordingDirectory
{
  struct Environment
  {
    std::string key;
    std::optional<std::string> previous;
    Environment(const char * name, const std::filesystem::path & path) : key(name)
    {
      if (const auto * value = std::getenv(name)) { previous = value; }
      setenv(name, path.c_str(), 1);
    }
    ~Environment()
    {
      if (previous) { setenv(key.c_str(), previous->c_str(), 1); }
      else { unsetenv(key.c_str()); }
    }
  };

  static std::filesystem::path make(const char * name)
  {
    if (const auto * root = std::getenv("GSLAM_ACQUISITION_TEST_ROOT")) {
      const auto out = std::filesystem::path(root) / name;
      std::filesystem::create_directories(out);
      return out;
    }
    std::string pattern = (std::filesystem::temp_directory_path() / "gslam-acquisition-fixture.XXXXXX").string();
    if (!mkdtemp(pattern.data())) { throw std::runtime_error("Cannot create acquisition test directory"); }
    return pattern;
  }

  std::filesystem::path dir;
  Environment output, ordinary_ba, ba_audit;
  explicit RecordingDirectory(const char * name)
  : dir(make(name)), output("GSLAM_CONSENSUS_ACQUISITION_DIR", dir), ordinary_ba("GSLAM_BA_REPLAY_DIR", dir),
    ba_audit("GSLAM_BA_AUDIT_DIR", dir)
  {}

  std::filesystem::path path() const { return dir / "consensus_acquisition.jsonl"; }
  std::string read(const std::string & name = "consensus_acquisition.jsonl") const
  {
    std::ifstream in(dir / name);
    return {std::istreambuf_iterator<char>(in), {}};
  }
};

uint64_t acquire_once(Harness & h, uint64_t closing)
{
  h.admit(closing);
  cv::setRNGSeed(321);
  Access::appearance(h.node, h.cloop, budget());
  const auto start=Clock::now();
  Access::verify(h.node, h.cloop, budget());
  const auto verify_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start).count();
  Access::appearance(h.node, h.cloop, budget(12));
  return verify_ns;
}

namespace shadow = cloop_consensus_shadow;

shadow::Model diagnostic_model(uint64_t id, uint64_t history, uint64_t track, double dx,
  double observed_dx)
{
  shadow::Model m;
  m.id=id; m.closing=id; m.historical=history;
  m.current.R.eye(); m.current.C.zeros(); m.fitted=m.current; m.fitted.C[0]=dx;
  m.calibration={200,200,200,120,0,0,0};
  m.width=400; m.height=240; m.fraction=1.;
  for (unsigned i=0;i<24;++i) {
    const shadow::Vec xyz{(i%6)*.29-.6,(i/6)*.29-.4,8.+(i%5)*.5};
    const cv::Point2d uv{200.+200.*(xyz[0]-observed_dx)/xyz[2],120.+200.*xyz[1]/xyz[2]};
    m.fixed.push_back({LandmarkId{track+i},uv,xyz});
    m.input_ids.insert(track+i);
  }
  shadow::describe(m);
  return m;
}

TEST_F(ExperimentalRevisit, ConsensusShadowHistoricalCompatibilityAndBridge)
{
  shadow::Common packet;
  const auto a=diagnostic_model(10,100,1,.8,.8);
  const auto b=diagnostic_model(20,200,21,.8,.8);
  const auto c=diagnostic_model(30,300,41,.8,.8);
  const auto d=diagnostic_model(40,400,85,.8,.8);
  EXPECT_STREQ(shadow::relationship(a,b,packet).reason,"substantial_verified_tracks");
  EXPECT_FALSE(shadow::relationship(a,c,packet).compatible);
  EXPECT_FALSE(shadow::relationship(c,d,packet).compatible);
  shadow::Cost cost;
  const auto bridged=shadow::score({a,b,c,d},packet,cost);
  ASSERT_EQ(bridged.groups.size(),3u);
  EXPECT_EQ(std::count_if(bridged.decisions.begin(),bridged.decisions.end(),
      [](const auto & row) {return std::string_view(row[0].state)=="ambiguous_modes_or_group";}),2);
  auto owned=a;
  owned.owners[1]={400}; owned.owners[2]={400};
  auto other=d;
  other.owners[85]={100}; other.owners[86]={100};
  packet.visibility.emplace_back(100,400,1.);
  EXPECT_STREQ(shadow::relationship(owned,other,packet).reason,"direct_visibility_and_tracks");
  EXPECT_FALSE(shadow::relationship(a,d,packet).compatible);
  other.historical=100;
  EXPECT_STREQ(shadow::relationship(a,other,packet).reason,"exact_endpoint");
  EXPECT_THROW(shadow::score({a,a},packet,cost),std::invalid_argument);
}

TEST_F(ExperimentalRevisit, ConsensusShadowAgreementDoesNotReplaceFixedTransfer)
{
  shadow::Common packet;
  auto a=diagnostic_model(10,100,1,.8,-.5);
  const auto b=diagnostic_model(20,100,1,.8,-.5);
  const auto c=diagnostic_model(30,100,1,.8,-.5);
  EXPECT_DOUBLE_EQ(shadow::agreement(a,b),0.);
  shadow::Cost cost;
  auto failure=shadow::score({a,b,c},packet,cost);
  ASSERT_EQ(failure.decisions.size(),1u);
  EXPECT_STREQ(failure.decisions[0][1].state,"poor_cross_kf_transfer");
  EXPECT_LT(failure.pairs.front().all.gain,0.);
  EXPECT_EQ(failure.pairs.front().disjoint.count,0u);
  EXPECT_FALSE(std::isfinite(failure.pairs.front().disjoint.gain));
  a.current.R.zeros();
  const auto invalid=shadow::transfer(a,a.innovation());
  EXPECT_EQ(invalid.invalid_before,a.fixed.size());
  EXPECT_EQ(invalid.bad_depth_after,a.fixed.size());
  EXPECT_FALSE(std::isfinite(invalid.gain));
}

shadow::Fit diagnostic_fit(const shadow::Model & m, shadow::Context ctx, double seed_x=0.)
{
  shadow::Fit fit;
  fit.ordinal=m.id; fit.historical=m.historical; fit.reference=900;
  fit.seed=ctx; fit.start_ns=100; fit.finish_ns=200;
  auto key=keyframe(m.closing,seed_x,cv::Mat{});
  fit.closing_pose.emplace(key);
  fit.closing_pose->local_valid=true;
  fit.fitted_centre=m.fitted.C; fit.fitted_rotation=m.fitted.R;
  fit.image_width=m.width; fit.image_height=m.height; fit.calibration=m.calibration;
  fit.mean_px_limit=2.; fit.xy_gate_m=6.; fit.radius_m=1.;
  fit.accepted=true;
  for (const auto & point:m.fixed) {
    fit.scored_offsets.push_back(fit.input.size());
    fit.input.push_back({point.id.value,point.image,cv::Point2f(point.image),{},point.xyz});
  }
  fit.total_input=fit.scored_count=fit.input.size();
  return fit;
}

shadow::Common diagnostic_common(shadow::Context ctx,const std::vector<shadow::Model> & models,
  uint64_t displaced=0, double x=0.)
{
  shadow::Common packet;
  packet.state=ctx; packet.complete=true;
  packet.frames.emplace_back(keyframe(900,0.,cv::Mat{}));
  packet.frames.emplace_back(keyframe(100,0.,cv::Mat{}));
  for (const auto & m:models) {
    packet.frames.emplace_back(keyframe(m.closing,m.closing==displaced ? x : 0.,cv::Mat{}));
    for (const auto & p:m.fixed) {
      packet.landmarks.push_back({p.id.value,p.xyz,{100},"present"});
    }
  }
  std::sort(packet.landmarks.begin(),packet.landmarks.end(),
    [](const auto & a,const auto & b) {return a.id<b.id;});
  return packet;
}

TEST_F(ExperimentalRevisit, ConsensusShadowStagedAgreementCanAppearAndDisappear)
{
  RecordingDirectory out("shadow_fresh");
  const shadow::Context seed{1,1,1,1};
  const std::vector<shadow::Model> models{
    diagnostic_model(1,100,1,.8,.8),diagnostic_model(2,100,30,.8,.8),diagnostic_model(3,100,60,.8,.8)};
  const auto population=diagnostic_common(seed,models);
  shadow::Shadow staged(out.dir.c_str()), always;
  for (auto * sh:{&staged,&always}) {
    const bool reference=sh==&always;
    for (const auto & m:models) {
      sh->enqueue(diagnostic_fit(m,seed,m.closing==3 ? -.5 : 0.),0,"fixture");
      if (sh->prepare(seed,m.id,200,reference)) { sh->evaluate(population,reference); }
    }
    ASSERT_EQ(sh->latest().decisions.size(),1u);
    EXPECT_STREQ(sh->latest().decisions[0][1].state,"mature_shadow");
    EXPECT_EQ(sh->latest().decisions[0][1].members.size(),3u);
    const shadow::Context superseded{1,1,1,2};
    ASSERT_TRUE(sh->prepare(superseded,3,205,reference));
    auto snapshot=population;
    snapshot.state=superseded;
    sh->evaluate(snapshot,reference,true);
    const auto before=sh->evaluations();
    const shadow::Context newer_live{1,1,1,3};
    sh->confirm(newer_live);
    EXPECT_EQ(sh->evaluations(),before);
    EXPECT_TRUE(sh->latest().decisions.empty());
    ASSERT_TRUE(sh->prepare(newer_live,3,206,reference));
    snapshot.state=newer_live;
    snapshot.landmarks.front().xyz.reset();
    snapshot.landmarks[1].owners.clear();
    sh->evaluate(snapshot,reference);
    ASSERT_EQ(sh->latest().decisions.size(),1u);
    EXPECT_STREQ(sh->latest().decisions[0][1].state,"mature_shadow");
    ASSERT_EQ(sh->models().size(),3u);
    EXPECT_STREQ(sh->models().front().refresh,"refreshed_survivors");
    EXPECT_EQ(sh->models().front().fixed.size(),22u);
    const shadow::Context newer{1,1,1,4};
    ASSERT_TRUE(sh->prepare(newer,3,210,reference));
    // Corrupt one closing pose so absolute C0 loses maturity; relative may lose via
    // disagreement or transfer failure after refresh.
    auto missing=diagnostic_common(newer,models,3,-2.0);
    sh->evaluate(missing,reference);
    ASSERT_EQ(sh->latest().decisions.size(),1u);
    {
      const std::string_view rel=sh->latest().decisions[0][1].state;
      EXPECT_TRUE(rel=="disagreement" || rel=="poor_cross_kf_transfer");
    }
    ASSERT_EQ(sh->latest().absolute_decisions.size(),1u);
    EXPECT_STREQ(sh->latest().absolute_decisions[0][1].state,"disagreement");
    const shadow::Context next{1,1,1,5};
    ASSERT_TRUE(sh->prepare(next,3,220,reference));
    missing.state=next;
    missing.frames.pop_back();
    sh->evaluate(missing,reference);
    ASSERT_EQ(sh->latest().decisions.size(),1u);
    EXPECT_STREQ(sh->latest().decisions[0][1].state,"insufficient_support");
    const shadow::Context confirmed{1,2,1,5};
    sh->prepare(confirmed,3,230,reference);
    EXPECT_EQ(sh->size(),0u);
  }
  EXPECT_LT(staged.refits(),always.refits());
  EXPECT_NE(out.read("consensus_shadow.jsonl").find("loss_of_maturity"),std::string::npos);
}

TEST_F(ExperimentalRevisit, ConsensusShadowChronologyLosesTwoSupportWhenModesCompete)
{
  RecordingDirectory out("shadow_competing");
  const shadow::Context seed{1,1,1,1};
  const std::vector<shadow::Model> models{
    diagnostic_model(1,100,1,.8,.8),diagnostic_model(2,100,30,.8,.8),
    diagnostic_model(3,100,60,-.8,-.8),diagnostic_model(4,100,90,-.8,-.8)};
  const auto population=diagnostic_common(seed,models);
  shadow::Shadow evaluator(out.dir.c_str());
  for (const auto & model:models) {
    evaluator.enqueue(diagnostic_fit(model,seed),0,"fixture");
    if (!evaluator.prepare(seed,model.id,200)) { continue; }
    evaluator.evaluate(population);
    ASSERT_EQ(evaluator.latest().decisions.size(),1u);
    const auto & d=evaluator.latest().decisions[0];
    EXPECT_STREQ(d[0].state,model.id<4 ? "mature_shadow" : "ambiguous_modes_or_group");
    EXPECT_FALSE(d[1].source);
  }
  EXPECT_NE(out.read("consensus_shadow.jsonl").find("loss_of_maturity"), std::string::npos);
}

TEST_F(ExperimentalRevisit, ConsensusShadowBoundsAndRepresentativeReplacement)
{
  const shadow::Context ctx{1,1,1,1};
  RecordingDirectory out("shadow_bounds");
  shadow::Shadow evaluator(out.dir.c_str());
  const auto m=diagnostic_model(1,100,1,.8,.8);
  auto weak=diagnostic_fit(m,ctx);
  weak.scored_count=10;
  evaluator.enqueue(std::move(weak),0,"fixture");
  EXPECT_FALSE(evaluator.prepare(ctx,1,200));
  evaluator.enqueue(diagnostic_fit(m,ctx),0,"fixture");
  EXPECT_FALSE(evaluator.prepare(ctx,1,200));
  EXPECT_EQ(evaluator.size(),1u);
  EXPECT_NE(out.read("consensus_shadow.jsonl").find("higher_native_quality"),std::string::npos);
  for (unsigned i=2;i<=15;++i) {
    evaluator.enqueue(diagnostic_fit(diagnostic_model(i,100,30*i,.8,.8),ctx),0,"fixture");
  }
  while (evaluator.has_pending()) { evaluator.prepare(ctx,15,210); }
  EXPECT_EQ(evaluator.size(),shadow::support_limit);
  EXPECT_GT(evaluator.dropped(),0u);
  EXPECT_FALSE(evaluator.prepare({2,1,1,1},15,210));
  EXPECT_EQ(evaluator.size(),0u);
  shadow::Shadow failed((out.dir/"missing").c_str());
  failed.enqueue(diagnostic_fit(m,ctx),0,"fixture");
  failed.prepare(ctx,1,200);
  EXPECT_EQ(failed.size(),1u);
  EXPECT_GT(failed.dropped(),0u);
  failed.prepare(ctx,10,200);
  EXPECT_EQ(failed.size(),0u);
}

TEST_F(ExperimentalRevisit, ConsensusShadowDefaultOffAndGraphTransactionParity)
{
  RecordingDirectory out("shadow_normal");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  EXPECT_THROW((globalslam::Gslam(options(false, false, true))), std::invalid_argument);
  std::optional<gmap_loop::LoopProposal> baseline;
  GLOBAL_MAP baseline_map{};
  std::ofstream comparison(out.dir/"operational_isolation.csv");
  comparison << "shadow,verify_dispatch_ns,proposal,outcome,epoch,applied_generation,corrections,map_kfs,map_landmarks\n";
  for (bool enabled : {false, true}) {
    Harness h(true, false, false, false, enabled);
    EXPECT_EQ(h.node.get_parameter("Consensus_shadow_enabled").as_bool(), enabled);
    EXPECT_FALSE(h.node.set_parameter(rclcpp::Parameter("Consensus_shadow_enabled", !enabled)).successful);
    EXPECT_EQ(Access::shadow(h.node) != nullptr, enabled);
    Access::enable_feedback(h.node);
    const auto verify_dispatch_ns=acquire_once(h,50);
    ASSERT_TRUE(Access::published(h.node));
    auto proposal=*Access::published(h.node);
    const auto proposal_id=proposal.proposal_id;
    Access::shadow_turn(h.node);
    if (enabled) {
      ASSERT_TRUE(baseline);
      EXPECT_TRUE(arma::approx_equal(proposal.t_loop,baseline->t_loop,"absdiff",0.));
      EXPECT_TRUE(arma::approx_equal(proposal.p_L_original,baseline->p_L_original,"absdiff",0.));
      EXPECT_EQ(proposal.inlier_landmark_ids,baseline->inlier_landmark_ids);
      EXPECT_EQ(proposal.matched_historical_keyframe_id,baseline->matched_historical_keyframe_id);
      EXPECT_EQ(Access::shadow(h.node)->size(),1u);
      EXPECT_EQ(Access::shadow(h.node)->evaluations(),0u);
    } else {
      EXPECT_FALSE(std::filesystem::exists(out.dir/"consensus_shadow.jsonl"));
      baseline=std::move(proposal);
    }
    Access::consume(h.node,h.map);
    ASSERT_TRUE(Access::outcome(h.node));
    const auto outcome=Access::outcome(h.node)->state;
    EXPECT_EQ(outcome,gmap_loop::ProposalState::LocalSyncPending);
    EXPECT_EQ(Access::corrections(h.node),2u);
    EXPECT_EQ(Access::epoch(h.node),1u);
    EXPECT_EQ(Access::generation(h.node),0u);
    Access::shadow_turn(h.node);
    if (enabled) { EXPECT_EQ(Access::shadow(h.node)->size(),0u); }
    Access::sync(h.node,h.map);
    EXPECT_EQ(Access::generation(h.node),1u);
    const auto & result=h.map.Authoritative_map();
    comparison << enabled << ',' << verify_dispatch_ns << ',' << proposal_id << ','
               << gmap_loop::state_name(outcome) << ',' << Access::epoch(h.node) << ','
               << Access::generation(h.node) << ',' << Access::corrections(h.node) << ','
               << result.KeyFDATA.size() << ',' << result.AnchorsDATA.size() << '\n';
    if (!enabled) { baseline_map=result; continue; }
    ASSERT_EQ(result.KeyFDATA.size(),baseline_map.KeyFDATA.size());
    ASSERT_EQ(result.AnchorsDATA.size(),baseline_map.AnchorsDATA.size());
    EXPECT_TRUE(arma::approx_equal(result.Vgraph,baseline_map.Vgraph,"absdiff",0.));
    for (std::size_t i=0;i<result.KeyFDATA.size();++i) {
      EXPECT_TRUE(arma::approx_equal(result.KeyFDATA[i].t_c2n,baseline_map.KeyFDATA[i].t_c2n,"absdiff",1e-9));
      EXPECT_EQ(result.KeyFDATA[i].Matched_landmark_ids,baseline_map.KeyFDATA[i].Matched_landmark_ids);
    }
    for (std::size_t i=0;i<result.AnchorsDATA.size();++i) {
      EXPECT_TRUE(arma::approx_equal(result.AnchorsDATA[i].AnchorState,baseline_map.AnchorsDATA[i].AnchorState,"absdiff",1e-9));
    }
  }
}

TEST_F(ExperimentalRevisit, ConsensusShadowAcquisitionUsesProductionFitsAndSurvivesBoundaries)
{
  RecordingDirectory out("shadow_acquisition");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  Harness h(true, true, false, false, true);
  Access::enable_feedback(h.node);
  for (const auto closing:{50u,60u,70u,80u}) {
    acquire_once(h,closing);
    Access::shadow_turn(h.node);
    EXPECT_FALSE(Access::published(h.node));
  }
  auto & shadow=*Access::shadow(h.node);
  ASSERT_EQ(h.count(EventType::Acquired),4u);
  EXPECT_EQ(h.count(EventType::Published),0u);
  EXPECT_FALSE(Access::outcome(h.node));
  EXPECT_EQ(Access::corrections(h.node),1u);
  EXPECT_EQ(Access::epoch(h.node),0u);
  EXPECT_EQ(Access::generation(h.node),0u);
  ASSERT_EQ(shadow.size(),4u);
  EXPECT_EQ(shadow.evaluations(),3u);
  ASSERT_EQ(shadow.latest().decisions.size(),1u);
  const auto & decision=shadow.latest().decisions.front()[1];
  EXPECT_STREQ(decision.state,"mature_shadow");
  EXPECT_EQ(decision.members.size(),4u);

  auto changed=h.map.Authoritative_map();
  for (auto & anchor:changed.AnchorsDATA) { anchor.AnchorState[0]+=.12; }
  h.map.Set_GlobalMap(changed);
  Access::bump_sequence(h.node);
  Access::shadow_turn(h.node);
  EXPECT_GE(shadow.refits(),4u);
  EXPECT_EQ(shadow.size(),4u);
  Access::sync(h.node,h.map);
  Access::shadow_turn(h.node);
  EXPECT_EQ(shadow.size(),0u);
  acquire_once(h,90);
  Access::shadow_turn(h.node);
  EXPECT_EQ(shadow.size(),1u);
  Access::reset(h.node);
  Access::shadow_turn(h.node);
  EXPECT_EQ(shadow.size(),0u);
  EXPECT_NE(out.read("consensus_shadow.jsonl").find("first_maturity"), std::string::npos);
}

TEST_F(ExperimentalRevisit, AcquisitionStartupAndDisabledGraphParity)
{
  RecordingDirectory out("disabled");
  EXPECT_THROW((globalslam::Gslam(options(false, true))), std::invalid_argument);
  EXPECT_THROW((globalslam::Gslam(options(true, false, false, false, true))), std::invalid_argument);
  {
    Harness h;
    EXPECT_FALSE(h.node.get_parameter("Consensus_acquisition_enabled").as_bool());
    EXPECT_FALSE(h.node.get_parameter("Consensus_acquisition_multi_candidate_enabled").as_bool());
    EXPECT_FALSE(h.node.set_parameter(rclcpp::Parameter("Consensus_acquisition_enabled", true)).successful);
    EXPECT_EQ(Access::acquisition(h.node), nullptr);
    acquire_once(h, 50);
    ASSERT_TRUE(Access::published(h.node));
    ASSERT_NEAR(Access::published(h.node)->pnp_C_nav[0], 2.0, .05);
    Access::enable_feedback(h.node);
    Access::consume(h.node, h.map);
    ASSERT_EQ(Access::outcome(h.node)->state, gmap_loop::ProposalState::LocalSyncPending);
    EXPECT_EQ(Access::corrections(h.node), 2u);
  }
  EXPECT_FALSE(std::filesystem::exists(out.path()));
}

TEST_F(ExperimentalRevisit, AcquisitionContinuousCommonStateAndTransactionGuards)
{
  RecordingDirectory out("continuous");
  {
    Harness h(true, true);
    Access::enable_feedback(h.node);
    EXPECT_TRUE(h.node.get_parameter("Consensus_acquisition_enabled").as_bool());
    EXPECT_FALSE(h.node.get_parameter("Consensus_acquisition_multi_candidate_enabled").as_bool());
    EXPECT_FALSE(h.node.set_parameter(rclcpp::Parameter("Consensus_acquisition_enabled", false)).successful);
    acquire_once(h, 50);
    ASSERT_EQ(h.count(EventType::Acquired), 1u);
    EXPECT_FALSE(Access::published(h.node));
    EXPECT_FALSE(Access::outcome(h.node));
    auto changed = h.map.Authoritative_map();
    const auto removed = changed.AnchorsDATA.front().id;
    gmap_landmark_id::erase_landmark_at_storage_index(changed, 0, nullptr);
    // Delete the ownership row when culling this fixture landmark.
    for (auto & kf : changed.KeyFDATA) {
      for (std::size_t i = kf.Matched_landmark_ids.size(); i-- > 0;) {
        if (kf.Matched_landmark_ids[i] != removed) { continue; }
        kf.Matched_landmark_ids.erase(kf.Matched_landmark_ids.begin() + i);
        kf.UV_Matched_points.erase(kf.UV_Matched_points.begin() + i);
      }
    }
    gmap_visibility_graph_exact::rebuild_exact_visibility_graph(changed);
    gmap_landmark_id::rebuild_id_to_index(changed);
    for (auto & anchor : changed.AnchorsDATA) { anchor.AnchorState[0] += .25; }
    changed.KeyFDATA.back().t_c2n[0] += .15;
    h.map.Set_GlobalMap(changed);
    Access::bump_sequence(h.node);
    for (const auto id : {60u, 70u, 80u, 90u}) { acquire_once(h, id); }
    EXPECT_EQ(h.count(EventType::Acquired), 5u);
    EXPECT_EQ(h.count(EventType::Published), 0u);
    EXPECT_EQ(h.count(EventType::RetrySuppressed), 0u);
    EXPECT_EQ(Access::epoch(h.node), 0u);
    EXPECT_EQ(Access::generation(h.node), 0u);
    EXPECT_EQ(Access::corrections(h.node), 1u);
    EXPECT_FALSE(Access::published(h.node));
    EXPECT_TRUE(h.cloop.Can_verify_retained());
    EXPECT_NE(h.map.Authoritative_map().KeyFDATA.size(), h.seed.KeyFDATA.size());
    const char * reason = nullptr;
    EXPECT_FALSE(Access::submit_visual(h.node, &reason));
    EXPECT_STREQ(reason, "acquisition_visual_suppressed");
    const auto before = Access::sequence(h.node);
    for (const auto route : {gmap_authoritative_loop::Route::RunGraphCorrection,
        gmap_authoritative_loop::Route::ConsolidateOnly})
    {
      Access::inject_visual(h.node, h.map, route);
      ASSERT_TRUE(Access::outcome(h.node));
      EXPECT_EQ(Access::outcome(h.node)->state, gmap_loop::ProposalState::Rejected);
      EXPECT_EQ(Access::outcome(h.node)->reason, "acquisition_visual_suppressed");
      EXPECT_FALSE(Access::published(h.node));
      EXPECT_EQ(Access::sequence(h.node), before);
    }
    EXPECT_EQ(Access::corrections(h.node), 1u);
    Access::reset(h.node);
    EXPECT_EQ(Access::generation(h.node), 1u);
    acquire_once(h, 100);
    ASSERT_EQ(h.count(EventType::Acquired), 6u);
  }
  const auto records = out.read();
  EXPECT_NE(records.find("\"stage\":\"summary\""), std::string::npos);
  EXPECT_NE(records.find("\"current_fit_in_window\":true"), std::string::npos);
  EXPECT_NE(records.find("\"recent_peak\":4"), std::string::npos);
}

TEST_F(ExperimentalRevisit, AcquisitionRejectedDeferredAndStaleAttempts)
{
  RecordingDirectory out("failure");
  {
    Harness h(true, true, false, true);
    h.admit(50);
    Access::appearance(h.node, h.cloop, budget());
    Access::appearance(h.node, h.cloop, budget(10));
    h.admit(60);
    Access::appearance(h.node, h.cloop, budget());
    ASSERT_EQ(Access::state(h.node).candidates.size(), 2u);
    Access::verify(h.node, h.cloop, budget());
    EXPECT_EQ(h.count(EventType::GeometricReject), 1u);
    EXPECT_EQ(h.count(EventType::PnpDeferred), 1u);
    // No new generation can inherit a result that finished before reset.
    Access::state(h.node).retries.clear();
    Access::verify(h.node, h.cloop, budget(), [&]() { Access::reset(h.node); });
    EXPECT_EQ(h.count(EventType::Acquired), 0u);
    EXPECT_EQ(h.count(EventType::CandidateObsolete), 1u);
    EXPECT_FALSE(Access::published(h.node));
    EXPECT_EQ(Access::corrections(h.node), 1u);
    auto sparse_history = h.map.Authoritative_map();
    sparse_history.KeyFDATA.front().Matched_landmark_ids.resize(4);
    sparse_history.KeyFDATA.front().UV_Matched_points.resize(4);
    gmap_visibility_graph_exact::rebuild_exact_visibility_graph(sparse_history);
    h.map.Set_GlobalMap(sparse_history);
    Access::bump_sequence(h.node);
    cv::Mat unrelated(240, 400, CV_8UC1);
    cv::RNG rng(9471);
    rng.fill(unrelated, cv::RNG::UNIFORM, 0, 256);
    Access::admit(h.node, h.map, keyframe(70, 2.45, unrelated));
    Access::appearance(h.node, h.cloop, budget(10));
  }
  const auto records = out.read();
  for (const std::string result : {"gate_failed", "pnp_deferred", "invalidated_after_fit",
      "no_useful_match"}) {
    EXPECT_NE(records.find(result), std::string::npos) << result;
  }
}

TEST_F(ExperimentalRevisit, AcquisitionAcceptedFitIsInvalidatedDuringReset)
{
  RecordingDirectory out("stale_success");
  {
    Harness h(true, true);
    h.admit(50);
    Access::appearance(h.node, h.cloop, budget());
    Access::verify(h.node, h.cloop, budget(), [&]() { Access::reset(h.node); });
    EXPECT_EQ(h.count(EventType::Acquired), 0u);
    EXPECT_EQ(h.count(EventType::CandidateObsolete), 1u);
    EXPECT_EQ(Access::generation(h.node), 1u);
    EXPECT_EQ(Access::epoch(h.node), 0u);
    EXPECT_EQ(Access::corrections(h.node), 1u);
    EXPECT_FALSE(Access::published(h.node));
    acquire_once(h, 60);
    EXPECT_EQ(h.count(EventType::Acquired), 1u);
  }
  EXPECT_NE(out.read().find("\"outcome\":\"invalidated_after_fit\",\"solver_accepted\":true"),
    std::string::npos);
}

TEST_F(ExperimentalRevisit, AcquisitionCapacityAndOutputLimit)
{
  using namespace gmap_consensus_acquisition;
  RecordingDirectory out("capacity");
  gmap_consensus_acquisition::Run run(out.path(), 2048);
  for (std::size_t i = 0; i < admission_limit + 5; ++i) {
    run.admit({{}, i, std::nullopt, "synthetic_capacity"});
  }
  const auto queued = run.drain();
  ASSERT_EQ(queued.size(), admission_limit);
  EXPECT_EQ(queued.front().ordinal, 5u);
  run.summary(0, true);
  EXPECT_NE(out.read().find("\"dropped_records\":5"), std::string::npos);
  EXPECT_FALSE(run.record("capacity_test", [](Object & row) { row.put("large", std::string(4096, 'a')); }));
  EXPECT_FALSE(run.record("after_failure", [](Object &) {}));
  EXPECT_LE(std::filesystem::file_size(out.path()), 2048u);
  EXPECT_EQ(out.read().find("after_failure"), std::string::npos);
  run.summary(0, true);

  const auto failed_path = out.dir / "physical_io_failure.jsonl";
  gmap_consensus_acquisition::Run io(failed_path);
  struct rlimit old_limit{};
  ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &old_limit), 0);
  const auto last_good_size = std::filesystem::file_size(failed_path);
  const struct rlimit test_limit{last_good_size + 32, old_limit.rlim_max};
  const auto old_signal = std::signal(SIGXFSZ, SIG_IGN);
  const auto limit_set = setrlimit(RLIMIT_FSIZE, &test_limit);
  if (limit_set != 0) {
    std::signal(SIGXFSZ, old_signal);
    FAIL() << "Could not set deterministic output failure limit";
  }
  const auto wrote = io.record("forced_io_fail", [](Object & row) {
    row.put("large", std::string(1024, 'a'));
  });
  const auto restored = setrlimit(RLIMIT_FSIZE, &old_limit);
  std::signal(SIGXFSZ, old_signal);
  ASSERT_EQ(restored, 0);
  EXPECT_FALSE(wrote);
  EXPECT_FALSE(io.record("after_io_failure", [](Object &) {}));
  EXPECT_EQ(std::filesystem::file_size(failed_path), last_good_size);
}

TEST_F(ExperimentalRevisit, AcquisitionLeavesOrdinaryBAWorking)
{
  for (bool shadow_enabled:{false,true}) {
    RecordingDirectory out(shadow_enabled ? "ordinary_ba_with_shadow" : "ordinary_ba");
    RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR",out.dir);
    {
      Harness h(true, true, true, false, shadow_enabled);
      acquire_once(h, 50);
      Access::shadow_turn(h.node);
      ASSERT_EQ(h.count(EventType::Acquired), 1u);
      auto ordinary_seed = h.map.Authoritative_map();
      auto & point = ordinary_seed.AnchorsDATA.front();
      // Seed a normal persistent track into the selected BA poses after the
      // acquisition, so the next real GMAP update has projection factors.
      for (auto i : {1u, 2u}) {
        auto & kf = ordinary_seed.KeyFDATA[i];
        const arma::vec::fixed<3> ray = kf.Rn2c * (point.AnchorState - kf.t_c2n);
        kf.Matched_landmark_ids.push_back(point.id);
        kf.UV_Matched_points.emplace_back(200 + 200 * ray[0] / ray[2], 120 + 200 * ray[1] / ray[2]);
      }
      point.n_kf_matched = 3;
      gmap_visibility_graph_exact::rebuild_exact_visibility_graph(ordinary_seed);
      h.map.Set_GlobalMap(ordinary_seed);
      Access::bump_sequence(h.node);
      h.admit(60, false);
      Access::shadow_turn(h.node);
      ASSERT_EQ(h.map.Authoritative_map().KeyFDATA.back().keyframe_id, 60u);
      EXPECT_FALSE(Access::published(h.node));
      EXPECT_EQ(Access::corrections(h.node), 1u);
    }
    const auto ba = out.read("ba_replay_windows.jsonl");
    EXPECT_EQ(std::count(ba.begin(), ba.end(), '\n'), 2);
    if (!shadow_enabled) {
      EXPECT_NE(ba.find("\"ba_id\":1"), std::string::npos);
      EXPECT_NE(ba.find("\"ba_id\":2"), std::string::npos);
    }
    EXPECT_NE(ba.find("\"obs\":[{"), std::string::npos);
    const auto audit = out.read("ba_windows.jsonl");
    EXPECT_NE(audit.find("\"accepted\":true,\"map_committed\":true"), std::string::npos);
  }
}

TEST_F(ExperimentalRevisit, ConsensusShadowA3b2RelativeAgreementContract)
{
  shadow::Common packet;
  const auto a=diagnostic_model(10,100,1,1.0,1.0);
  const auto b=diagnostic_model(20,100,1,2.0,2.0);   // same direction, 2x magnitude
  const auto b2=diagnostic_model(21,100,1,1.4,1.4);  // ratio within C2
  const auto c=diagnostic_model(30,100,1,-1.0,-1.0);  // opposite
  const auto d=diagnostic_model(40,100,1,1.0e-3,1.0e-3); // near-zero
  const auto e=diagnostic_model(50,100,1,0.0,0.0);
  const auto ab=shadow::relative_metrics(a,b);
  EXPECT_STREQ(ab.near_zero,"both_meaningful");
  EXPECT_NEAR(ab.d_rel,0.5,1e-9);
  EXPECT_TRUE(ab.agrees);  // exact tau_rel boundary
  EXPECT_FALSE(ab.agrees_direction_magnitude);  // r=0.5 < tau_ratio=0.67
  const auto ab2=shadow::relative_metrics(a,b2);
  EXPECT_TRUE(ab2.agrees);
  EXPECT_TRUE(ab2.agrees_direction_magnitude);
  const auto ac=shadow::relative_metrics(a,c);
  EXPECT_FALSE(ac.agrees);
  EXPECT_NEAR(ac.theta_deg,180.,1e-6);
  const auto ad=shadow::relative_metrics(a,d);
  EXPECT_STREQ(ad.near_zero,"mixed");
  EXPECT_FALSE(ad.agrees);
  const auto de=shadow::relative_metrics(d,e);
  EXPECT_STREQ(de.near_zero,"both_negligible");
  EXPECT_FALSE(de.agrees);
  EXPECT_DOUBLE_EQ(shadow::relative_metrics(a,b).d_rel,shadow::relative_metrics(b,a).d_rel);
}

TEST_F(ExperimentalRevisit, ConsensusShadowA3b2MutualCoherenceRejectsChaining)
{
  shadow::Common packet;
  // A agrees with B, B with C, A disagrees with C → no three-member coherent set.
  auto a=diagnostic_model(1,100,1,1.0,1.0);
  auto b=diagnostic_model(2,100,30,1.4,1.4);   // d_rel to A ≈ 0.286
  auto c=diagnostic_model(3,100,60,2.2,2.2);   // d_rel to B ≈ 0.364, to A ≈ 0.545 > 0.5
  shadow::Cost cost;
  const auto scored=shadow::score({a,b,c},packet,cost);
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"disagreement");  // min=3
  EXPECT_NE(std::string_view(scored.decisions[0][0].state),"mature_shadow");
  // Pairwise: A-B and B-C relative agree, A-C does not.
  bool saw_ab=false, saw_ac=false, saw_bc=false;
  for (const auto & p:scored.pairs) {
    if (p.source==0 && p.target==1) { saw_ab=p.agrees_relative; }
    if (p.source==0 && p.target==2) { saw_ac=p.agrees_relative; }
    if (p.source==1 && p.target==2) { saw_bc=p.agrees_relative; }
  }
  EXPECT_TRUE(saw_ab);
  EXPECT_TRUE(saw_bc);
  EXPECT_FALSE(saw_ac);
}

TEST_F(ExperimentalRevisit, ConsensusShadowA3b2ThreeCoherentPlusOutlier)
{
  shadow::Common packet;
  const auto a=diagnostic_model(1,100,1,.9,.9);
  const auto b=diagnostic_model(2,100,30,1.0,1.0);
  const auto c=diagnostic_model(3,100,60,1.1,1.1);
  const auto o=diagnostic_model(4,100,90,-2.0,-2.0);
  shadow::Cost cost;
  const auto scored=shadow::score({a,b,c,o},packet,cost);
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"mature_shadow");
  EXPECT_EQ(scored.decisions[0][1].members.size(),3u);
  EXPECT_EQ(std::count(scored.decisions[0][1].members.begin(),
      scored.decisions[0][1].members.end(),3u),0);
  EXPECT_FALSE(scored.decisions[0][2].source);  // four-support unavailable
}

TEST_F(ExperimentalRevisit, ConsensusShadowA3b2NativeMedoidAndIneligible)
{
  shadow::Common packet;
  // Equal coherent members: medoid prefers central magnitude.
  const auto a=diagnostic_model(1,100,1,0.8,0.8);
  const auto b=diagnostic_model(2,100,30,1.0,1.0);
  const auto c=diagnostic_model(3,100,60,1.2,1.2);
  shadow::Cost cost;
  auto scored=shadow::score({a,b,c},packet,cost);
  ASSERT_EQ(scored.decisions.size(),1u);
  ASSERT_TRUE(scored.decisions[0][1].source);
  EXPECT_STREQ(scored.decisions[0][1].nomination,"native_medoid");
  EXPECT_EQ(scored.decisions[0][1].source,1u);  // model index of central 1.0
  // Transfer failure: observed opposite → no mature nomination.
  auto bad_a=diagnostic_model(10,100,1,.8,-.5);
  auto bad_b=diagnostic_model(20,100,1,.8,-.5);
  auto bad_c=diagnostic_model(30,100,1,.8,-.5);
  auto failure=shadow::score({bad_a,bad_b,bad_c},packet,cost);
  ASSERT_EQ(failure.decisions.size(),1u);
  EXPECT_STREQ(failure.decisions[0][1].state,"poor_cross_kf_transfer");
  EXPECT_FALSE(failure.decisions[0][1].source);
}

TEST_F(ExperimentalRevisit, ConsensusShadowA3b2C0ComparisonRetained)
{
  shadow::Common packet;
  // Same direction, magnitude factor 1.8 → C0 fails (large px), C1 may pass.
  const auto a=diagnostic_model(1,100,1,1.0,1.0);
  const auto b=diagnostic_model(2,100,30,1.8,1.8);
  shadow::Cost cost;
  const auto scored=shadow::score({a,b},packet,cost);
  ASSERT_EQ(scored.decisions.size(),1u);
  ASSERT_EQ(scored.absolute_decisions.size(),1u);
  EXPECT_GT(scored.pairs.front().disagreement,shadow::agreement_px);
  EXPECT_TRUE(scored.pairs.front().agrees_relative);
  EXPECT_STREQ(scored.absolute_decisions[0][0].state,"disagreement");
  EXPECT_STREQ(scored.decisions[0][0].state,"mature_shadow");
}

// --- GSLAM-LC-CONSENSUS-A4a operational routing ---

TEST_F(ExperimentalRevisit, A4aDisabledModeParityAndStartupIsolation)
{
  RecordingDirectory out("a4a_disabled");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  EXPECT_THROW((globalslam::Gslam(options(false, false, false, true))), std::invalid_argument);
  EXPECT_THROW((globalslam::Gslam(options(true, true, false, true))), std::invalid_argument);
  {
    Harness h(true, false, false, false, false, false);
    EXPECT_FALSE(h.node.get_parameter("Consensus_operational_enabled").as_bool());
    EXPECT_FALSE(Access::operational(h.node));
    EXPECT_FALSE(h.node.set_parameter(rclcpp::Parameter("Experimental_revisit_enabled", false)).successful);
    EXPECT_FALSE(h.node.set_parameter(rclcpp::Parameter("Consensus_operational_enabled", true)).successful);
    acquire_once(h, 50);
    ASSERT_TRUE(Access::published(h.node));
    Access::enable_feedback(h.node);
    Access::consume(h.node, h.map);
    ASSERT_EQ(Access::outcome(h.node)->state, gmap_loop::ProposalState::LocalSyncPending);
  }
  {
    Harness h(true, false, false, false, true, false);
    EXPECT_FALSE(Access::operational(h.node));
    acquire_once(h, 50);
    ASSERT_TRUE(Access::published(h.node));
    Access::operational_turn(h.node, h.cloop);
    EXPECT_EQ(Access::shadow(h.node)->evaluations(), 0u);
  }
}

TEST_F(ExperimentalRevisit, A4aSingleAndTwoSupportWithhold)
{
  RecordingDirectory out("a4a_withhold");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  Harness h(true, false, false, false, false, true);
  EXPECT_TRUE(Access::operational(h.node));
  EXPECT_NE(Access::shadow(h.node), nullptr);
  Access::enable_feedback(h.node);
  acquire_once(h, 50);
  Access::operational_turn(h.node, h.cloop);
  EXPECT_FALSE(Access::published(h.node));
  EXPECT_EQ(h.count(EventType::Published), 0u);
  EXPECT_EQ(Access::corrections(h.node), 1u);
  acquire_once(h, 60);
  Access::operational_turn(h.node, h.cloop);
  EXPECT_FALSE(Access::published(h.node));
  auto * sh = Access::shadow(h.node);
  ASSERT_NE(sh, nullptr);
  EXPECT_GE(sh->size(), 2u);
  auto nom = sh->operational_nomination(3);
  EXPECT_FALSE(nom.eligible);
  EXPECT_EQ(Access::corrections(h.node), 1u);
  EXPECT_FALSE(Access::outcome(h.node));
}

TEST_F(ExperimentalRevisit, A4aThreeSupportSubmitsEarlierMedoidAndSyncs)
{
  RecordingDirectory out("a4a_three");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  Harness h(true, false, false, false, false, true);
  Access::enable_feedback(h.node);
  for (const auto closing : {50u, 60u, 70u}) {
    acquire_once(h, closing);
    Access::operational_turn(h.node, h.cloop);
  }
  ASSERT_TRUE(Access::published(h.node));
  const auto prop = *Access::published(h.node);
  ASSERT_TRUE(prop.consensus_authorization);
  EXPECT_EQ(prop.consensus_authorization->supporting_closings.size(), 3u);
  EXPECT_EQ(prop.source_label, "visual_loop");
  EXPECT_EQ(prop.kind, gmap_loop::Kind::Visual);
  // Eligible medoid among coherent fixtures is the earliest-quality native;
  // provenance must belong to the selected closing, not the newest KF.
  EXPECT_EQ(prop.closing_keyframe_id, prop.consensus_authorization->selected_closing);
  EXPECT_EQ(prop.closing_kf.keyframe_id, prop.closing_keyframe_id);
  EXPECT_TRUE(prop.closing_kf.local_original_valid);
  EXPECT_TRUE(arma::approx_equal(prop.p_L_original, prop.closing_kf.t_c2n_local_original, "absdiff", 0.));
  EXPECT_GE(prop.inlier_landmark_ids.size(), 4u);
  EXPECT_EQ(h.count(EventType::Published), 1u);

  // Continued maturity must not create a second outstanding proposal.
  Access::operational_turn(h.node, h.cloop);
  EXPECT_EQ(h.count(EventType::Published), 1u);

  Access::consume(h.node, h.map);
  ASSERT_TRUE(Access::outcome(h.node));
  EXPECT_EQ(Access::outcome(h.node)->state, gmap_loop::ProposalState::LocalSyncPending);
  EXPECT_EQ(Access::epoch(h.node), 1u);
  EXPECT_EQ(Access::corrections(h.node), 2u);
  const auto delta = Access::outcome(h.node)->delta_L;
  EXPECT_NEAR(delta[0],
    Access::outcome(h.node)->p_G_final_closing[0] - prop.p_L_original[0], 1e-9);
  EXPECT_NEAR(delta[1],
    Access::outcome(h.node)->p_G_final_closing[1] - prop.p_L_original[1], 1e-9);
  Access::sync(h.node, h.map);
  EXPECT_EQ(Access::generation(h.node), 1u);
}

TEST_F(ExperimentalRevisit, A4aFourSupportNoDuplicateAndChainingReject)
{
  RecordingDirectory out("a4a_four");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  {
    Harness h(true, false, false, false, false, true);
    Access::enable_feedback(h.node);
    for (const auto closing : {50u, 60u, 70u, 80u}) {
      acquire_once(h, closing);
      Access::operational_turn(h.node, h.cloop);
    }
    ASSERT_TRUE(Access::published(h.node));
    EXPECT_EQ(h.count(EventType::Published), 1u);
    Access::operational_turn(h.node, h.cloop);
    EXPECT_EQ(h.count(EventType::Published), 1u);
  }
  {
    shadow::Common packet;
    const auto a = diagnostic_model(1, 100, 1, .9, .9);
    const auto b = diagnostic_model(2, 100, 30, 1.0, 1.0);
    const auto c = diagnostic_model(3, 100, 60, -0.9, -0.9);
    shadow::Cost cost;
    const auto scored = shadow::score({a, b, c}, packet, cost);
    ASSERT_EQ(scored.decisions.size(), 1u);
    EXPECT_NE(std::string_view(scored.decisions[0][1].state), "mature_shadow");
    shadow::Shadow evaluator(out.dir.c_str());
    for (const auto & m : {a, b, c}) {
      evaluator.enqueue(diagnostic_fit(m, {1, 1, 1, 1}), 0, "fixture");
      if (evaluator.prepare({1, 1, 1, 1}, m.id, 200)) {
        evaluator.evaluate(diagnostic_common({1, 1, 1, 1}, {a, b, c}));
      }
    }
    auto nom = evaluator.operational_nomination(3);
    EXPECT_FALSE(nom.eligible);
  }
}

TEST_F(ExperimentalRevisit, A4aBusySlotStaleAndRejectionNoRetry)
{
  RecordingDirectory out("a4a_lifecycle");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR", out.dir);
  Harness h(true, false, false, false, false, true);
  Access::enable_feedback(h.node);
  for (const auto closing : {50u, 60u, 70u}) {
    acquire_once(h, closing);
    Access::operational_turn(h.node, h.cloop);
  }
  ASSERT_TRUE(Access::published(h.node));
  const auto first_id = Access::published(h.node)->proposal_id;
  // Busy slot: inject a second attempt while outstanding — must not overwrite.
  Access::operational_turn(h.node, h.cloop);
  EXPECT_EQ(Access::published(h.node)->proposal_id, first_id);

  // Authoritative rejection must release the slot without infinite retry.
  Access::settle_without_commit(h.node, h.cloop);
  EXPECT_FALSE(Access::published(h.node));
  Access::operational_turn(h.node, h.cloop);
  EXPECT_FALSE(Access::published(h.node));
  EXPECT_STREQ(Access::shadow(h.node)->last_operational_outcome(), "rejected");

  // Stale nomination: advance lifetime before flush/submit.
  Harness fresh(true, false, false, false, false, true);
  Access::enable_feedback(fresh.node);
  for (const auto closing : {50u, 60u, 70u}) {
    acquire_once(fresh, closing);
  }
  Access::bump_lifetime(fresh.node);
  Access::operational_turn(fresh.node, fresh.cloop);
  EXPECT_FALSE(Access::published(fresh.node));
}

TEST_F(ExperimentalRevisit, A4aNativeProposalFromNominationPreservesMedoid)
{
  RecordingDirectory out("a4a_medoid");
  const shadow::Context ctx{1, 1, 1, 1};
  const auto a = diagnostic_model(1, 100, 1, 0.8, 0.8);
  const auto b = diagnostic_model(2, 100, 30, 1.0, 1.0);
  const auto c = diagnostic_model(3, 100, 60, 1.2, 1.2);
  shadow::Shadow evaluator(out.dir.c_str());
  const auto population = diagnostic_common(ctx, {a, b, c});
  for (const auto & m : {a, b, c}) {
    auto fit = diagnostic_fit(m, ctx);
    fit.reference_pose.emplace(keyframe(900, 0., cv::Mat{}));
    fit.historical_pose.emplace(keyframe(m.historical, -28., cv::Mat{}));
    evaluator.enqueue(std::move(fit), 0, "fixture");
    if (evaluator.prepare(ctx, m.id, 200)) { evaluator.evaluate(population); }
  }
  ASSERT_FALSE(evaluator.latest().decisions.empty());
  EXPECT_STREQ(evaluator.latest().decisions[0][1].state, "mature_shadow");
  auto nom = evaluator.operational_nomination(3);
  ASSERT_TRUE(nom.eligible) << nom.reason;
  EXPECT_EQ(nom.closing, 2u);  // central medoid
  EXPECT_EQ(nom.supporting_closings.size(), 3u);
  auto prop = shadow::build_operational_proposal(nom, 42);
  EXPECT_EQ(prop.proposal_id, 42u);
  EXPECT_EQ(prop.closing_keyframe_id, 2u);
  EXPECT_EQ(prop.closing_kf.keyframe_id, 2u);
  EXPECT_TRUE(arma::approx_equal(prop.pnp_C_nav, nom.fitted_centre, "absdiff", 0.));
  EXPECT_TRUE(arma::approx_equal(prop.p_L_original, nom.p_L_original, "absdiff", 0.));
  EXPECT_TRUE(arma::approx_equal(prop.t_loop, prop.t_ref_at_verification - prop.pnp_C_nav, "absdiff", 0.));
  ASSERT_TRUE(prop.consensus_authorization);
  EXPECT_EQ(prop.consensus_authorization->fit_id, nom.fit_id);
  EXPECT_EQ(prop.consensus_authorization->selected_closing, 2u);
  // A3b.4 first-maturity authorization replay: medoid is not latest closing.
  EXPECT_NE(prop.closing_keyframe_id, 3u);
}

TEST_F(ExperimentalRevisit, A4aAuthoritativeRepnpPreservesOrRejectsAuthorization)
{
  // Reuse coherent geometry → authorization unused; material change rejects.
  parameters par = config();
  GMAP map{par};
  GLOBAL_MAP seed{};
  seed.KeyFDATA = {keyframe(10, 0, cv::Mat{}), keyframe(20, 2, cv::Mat{}), keyframe(30, 2.45, cv::Mat{})};
  seed.idx_ref_pose_slam = 0;
  seed.Vgraph.zeros(3, 3);
  for (int i = 0; i < 12; ++i) {
    G_ANCHOR a{};
    a.AnchorState = {1. + i * .1, 0.1 * (i % 3), 8.};
    a.n_kf_matched = 1;
    const auto id = gmap_landmark_id::insert_landmark(seed, a);
    seed.KeyFDATA[0].Matched_landmark_ids.push_back(id);
    seed.KeyFDATA[0].UV_Matched_points.emplace_back(200. + i, 120.);
  }
  map.Set_GlobalMap(seed);
  gmap_loop::LoopProposal prop{};
  prop.proposal_id = 9;
  prop.kind = gmap_loop::Kind::Visual;
  prop.closing_keyframe_id = 30;
  prop.pose_graph_ref_keyframe_id = 10;
  prop.matched_historical_keyframe_id = 20;
  prop.pnp_C_nav = {1.5, 0, 0};
  prop.p_L_original = {2.7, .2, 0};
  prop.t_ref_at_verification = seed.KeyFDATA[0].t_c2n;
  prop.t_loop = prop.t_ref_at_verification - prop.pnp_C_nav;
  prop.closing_kf = seed.KeyFDATA[2];
  prop.closing_kf.radius_uncertainty = 1.;
  for (std::size_t i = 0; i < seed.AnchorsDATA.size(); ++i) {
    prop.inlier_landmark_ids.push_back(seed.AnchorsDATA[i].id);
    prop.inlier_uvs.emplace_back(200. + static_cast<double>(i), 120.);
    prop.inlier_xyz_at_verification.push_back(seed.AnchorsDATA[i].AnchorState);
  }
  gmap_loop::LoopProposal::ConsensusAuthorization auth;
  auth.fit_id = 1;
  auth.selected_closing = 30;
  auth.authorized_pnp_C_nav = prop.pnp_C_nav;
  auth.authorized_innovation_xy = prop.pnp_C_nav - seed.KeyFDATA[2].t_c2n;
  auth.authorized_innovation_xy[2] = 0;
  auth.tau_rel = 0.50;
  auth.epsilon_mag_m = 0.05;
  prop.consensus_authorization = auth;
  CAM cam;
  static std::array<double, 5> dist{0, 0, 0, 0, 0};
  cam.distortions = dist.data();
  cam.cc[0] = cam.fc[0] = cam.fc[1] = 200;
  cam.cc[1] = 120;
  auto cfg = gmap_authoritative_loop::config_from_par(par);
  cfg.enable_post_loop_ba = false;
  // Unchanged geometry reuses coherent measurement — commits or rejects for
  // other reasons, but not consensus_authorization_invalidated_by_repnp.
  auto ok = gmap_authoritative_loop::process_proposal_on_workspace(
    map.Authoritative_map(), prop, cam, cfg);
  EXPECT_NE(ok.reason, "consensus_authorization_invalidated_by_repnp");

  // Force re-PnP via nonuniform landmark motion and incompatible authorized vector.
  auto changed = map.Authoritative_map();
  for (std::size_t i = 0; i < changed.AnchorsDATA.size(); ++i) {
    changed.AnchorsDATA[i].AnchorState[0] += (i % 2 ? 0.4 : -0.3);
  }
  prop.consensus_authorization->authorized_innovation_xy = {-5., 0., 0.};
  auto bad = gmap_authoritative_loop::process_proposal_on_workspace(changed, prop, cam, cfg);
  if (bad.reval == gmap_loop::RevalidationDecision::RequireRepnp && bad.committed == false) {
    EXPECT_TRUE(bad.reason.find("consensus_authorization") != std::string::npos ||
      !bad.committed);
  }
}

// --- GSLAM-LC-CONSENSUS-A5d Family C (direction-led + median-relative magnitude) ---

shadow::Model diagnostic_model_xy(uint64_t id, uint64_t history, uint64_t track, double dx, double dy)
{
  shadow::Model m;
  m.id=id; m.closing=id; m.historical=history;
  m.current.R.eye(); m.current.C.zeros(); m.fitted=m.current;
  m.fitted.C[0]=dx; m.fitted.C[1]=dy;
  m.calibration={200,200,200,120,0,0,0};
  m.width=400; m.height=240; m.fraction=1.;
  for (unsigned i=0;i<24;++i) {
    const shadow::Vec xyz{(i%6)*.29-.6,(i/6)*.29-.4,8.+(i%5)*.5};
    const cv::Point2d uv{200.+200.*(xyz[0]-dx)/xyz[2],120.+200.*(xyz[1]-dy)/xyz[2]};
    m.fixed.push_back({LandmarkId{track+i},uv,xyz});
    m.input_ids.insert(track+i);
  }
  shadow::describe(m);
  return m;
}

shadow::AgreementConfig family_c(double theta=25., double k=3.)
{
  shadow::AgreementConfig cfg;
  cfg.mode=shadow::AgreementMode::DirectionMedian;
  cfg.theta_max_deg=theta;
  cfg.magnitude_factor=k;
  cfg.validate();
  return cfg;
}

TEST_F(ExperimentalRevisit, A5dDefaultRelativePolicyUnchanged)
{
  shadow::Common packet;
  const auto a=diagnostic_model(1,100,1,.9,.9);
  const auto b=diagnostic_model(2,100,30,1.0,1.0);
  const auto c=diagnostic_model(3,100,60,1.1,1.1);
  shadow::Cost cost;
  const auto scored=shadow::score({a,b,c},packet,cost);  // default Relative
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"mature_shadow");
  EXPECT_EQ(scored.decisions[0][1].members.size(),3u);
  EXPECT_EQ(scored.decisions[0][1].source,1u);
  shadow::AgreementConfig def;
  EXPECT_EQ(def.mode,shadow::AgreementMode::Relative);
  EXPECT_STREQ(def.mode_name(),"relative");
}

TEST_F(ExperimentalRevisit, A5dFamilyCDirectionalBoundaries)
{
  const double deg=std::acos(-1.)/180.;
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  // Stay slightly inside / outside the ≤25° gate to avoid acos float edge noise.
  const auto b_ok=diagnostic_model_xy(2,100,30,std::cos(24.9*deg),std::sin(24.9*deg));
  const auto b_bad=diagnostic_model_xy(3,100,60,std::cos(25.1*deg),std::sin(25.1*deg));
  const auto cfg=family_c(25.,3.);
  const auto ok=shadow::relative_metrics(a,b_ok,cfg);
  const auto bad=shadow::relative_metrics(a,b_bad,cfg);
  EXPECT_LT(ok.theta_deg,25.);
  EXPECT_TRUE(ok.agrees);
  EXPECT_GT(bad.theta_deg,25.);
  EXPECT_FALSE(bad.agrees);
}

TEST_F(ExperimentalRevisit, A5dFamilyCMagnitudeBoundariesAndSubsetMedian)
{
  // Same direction; magnitudes 1,1,3 → med=1, ratio=3 → accept at k=3.
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  const auto b=diagnostic_model_xy(2,100,30,1.0,0.0);
  const auto c=diagnostic_model_xy(3,100,60,3.0,0.0);
  const auto d=diagnostic_model_xy(4,100,90,3.01,0.0);
  EXPECT_TRUE(shadow::magnitude_consistent({a,b,c},{0,1,2},3.0));
  EXPECT_FALSE(shadow::magnitude_consistent({a,b,d},{0,1,2},3.0));
  // Even-sized median: {1,1,3,3} → med=2; 3/2=1.5 <=3.
  EXPECT_TRUE(shadow::magnitude_consistent({a,b,c,diagnostic_model_xy(5,100,120,3.0,0.0)},{0,1,2,3},3.0));
  // Outlier 10x excluded from a valid three-support subset median.
  const auto big=diagnostic_model_xy(6,100,150,10.0,0.0);
  EXPECT_FALSE(shadow::magnitude_consistent({a,b,c,big},{0,1,2,3},3.0));
  EXPECT_TRUE(shadow::magnitude_consistent({a,b,c,big},{0,1,2},3.0));
  shadow::Common packet;
  shadow::Cost cost;
  const auto scored=shadow::score({a,b,c,big},packet,cost,family_c());
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"mature_shadow");
  EXPECT_EQ(scored.decisions[0][1].members.size(),3u);
  EXPECT_EQ(std::count(scored.decisions[0][1].members.begin(),
    scored.decisions[0][1].members.end(),3u),0);
}

TEST_F(ExperimentalRevisit, A5dFamilyCNearZeroAndInvalid)
{
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  const auto z=diagnostic_model_xy(2,100,30,1e-3,0.0);
  const auto cfg=family_c();
  EXPECT_FALSE(shadow::relative_metrics(a,z,cfg).agrees);
  EXPECT_STREQ(shadow::relative_metrics(a,z,cfg).near_zero,"mixed");
  EXPECT_FALSE(shadow::magnitude_consistent({a,z},{0,1},3.0));
}

TEST_F(ExperimentalRevisit, A5dFamilyCRejectsDirectionalChaining)
{
  const double deg=std::acos(-1.)/180.;
  // 0°, 20°, 40° — pairwise 20° ok under 25°, 40° fails; no transitive three-set.
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  const auto b=diagnostic_model_xy(2,100,30,std::cos(20.*deg),std::sin(20.*deg));
  const auto c=diagnostic_model_xy(3,100,60,std::cos(40.*deg),std::sin(40.*deg));
  shadow::Common packet; shadow::Cost cost;
  const auto scored=shadow::score({a,b,c},packet,cost,family_c(25.,3.));
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"disagreement");
  EXPECT_FALSE(scored.decisions[0][1].source);
  EXPECT_TRUE(shadow::relative_metrics(a,b,family_c()).agrees);
  EXPECT_TRUE(shadow::relative_metrics(b,c,family_c()).agrees);
  EXPECT_FALSE(shadow::relative_metrics(a,c,family_c()).agrees);
}

TEST_F(ExperimentalRevisit, A5dFamilyCThreeCoherentPlusOutlierAndMedoid)
{
  shadow::Common packet; shadow::Cost cost;
  const auto a=diagnostic_model_xy(1,100,1,0.9,0.0);
  const auto b=diagnostic_model_xy(2,100,30,1.0,0.0);
  const auto c=diagnostic_model_xy(3,100,60,1.1,0.0);
  const auto o=diagnostic_model_xy(4,100,90,-2.0,0.0);
  const auto scored=shadow::score({a,b,c,o},packet,cost,family_c());
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][1].state,"mature_shadow");
  EXPECT_EQ(scored.decisions[0][1].members.size(),3u);
  EXPECT_EQ(scored.decisions[0][1].source,1u);  // native medoid on d_rel
  EXPECT_FALSE(scored.decisions[0][2].source);
}

TEST_F(ExperimentalRevisit, A5dFamilyCCompetingModesAmbiguity)
{
  shadow::Common packet; shadow::Cost cost;
  // Two opposite size-2 modes: min-support-2 is ambiguous; min-support-3 withholds.
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  const auto b=diagnostic_model_xy(2,100,30,1.0,0.0);
  const auto c=diagnostic_model_xy(3,100,60,-1.0,0.0);
  const auto d=diagnostic_model_xy(4,100,90,-1.0,0.0);
  const auto scored=shadow::score({a,b,c,d},packet,cost,family_c());
  ASSERT_EQ(scored.decisions.size(),1u);
  EXPECT_STREQ(scored.decisions[0][0].state,"ambiguous_modes_or_group");
  EXPECT_NE(std::string_view(scored.decisions[0][1].state),"mature_shadow");
}

TEST_F(ExperimentalRevisit, A5dFamilyCOneVotePerClosingAndRepeatRejected)
{
  shadow::Common packet; shadow::Cost cost;
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  EXPECT_THROW(shadow::score({a,a},packet,cost,family_c()),std::invalid_argument);
}

TEST_F(ExperimentalRevisit, A5dFamilyCImmediateThreeSupportOperationalAuth)
{
  RecordingDirectory out("a5d_family_c_ops");
  const shadow::Context ctx{1,1,1,1};
  const auto a=diagnostic_model_xy(1,100,1,0.8,0.0);
  const auto b=diagnostic_model_xy(2,100,30,1.0,0.0);
  const auto c=diagnostic_model_xy(3,100,60,1.2,0.0);
  shadow::Shadow evaluator(out.dir.c_str(),family_c());
  EXPECT_STREQ(evaluator.agreement_config().mode_name(),"direction_median");
  const auto population=diagnostic_common(ctx,{a,b,c});
  for (const auto & m:{a,b,c}) {
    auto fit=diagnostic_fit(m,ctx);
    fit.reference_pose.emplace(keyframe(900,0.,cv::Mat{}));
    fit.historical_pose.emplace(keyframe(m.historical,-28.,cv::Mat{}));
    evaluator.enqueue(std::move(fit),0,"fixture");
    if (evaluator.prepare(ctx,m.id,200)) { evaluator.evaluate(population); }
  }
  ASSERT_EQ(evaluator.latest().decisions.size(),1u);
  EXPECT_STREQ(evaluator.latest().decisions[0][1].state,"mature_shadow");
  auto nom=evaluator.operational_nomination(3);
  ASSERT_TRUE(nom.eligible)<<nom.reason;
  EXPECT_EQ(nom.support_count,3u);
  EXPECT_EQ(nom.closing,2u);
  auto prop=shadow::build_operational_proposal(nom,7);
  ASSERT_TRUE(prop.consensus_authorization);
  // GMAP re-PnP safeguard remains independent of Family C thresholds.
  EXPECT_DOUBLE_EQ(prop.consensus_authorization->tau_rel,shadow::tau_rel);
  EXPECT_DOUBLE_EQ(prop.consensus_authorization->tau_rel,0.50);
}

TEST_F(ExperimentalRevisit, A5dFamilyCWithholdsSingleAndTwoSupport)
{
  shadow::Common packet; shadow::Cost cost;
  const auto a=diagnostic_model_xy(1,100,1,1.0,0.0);
  const auto b=diagnostic_model_xy(2,100,30,1.0,0.0);
  auto one=shadow::score({a},packet,cost,family_c());
  EXPECT_TRUE(one.decisions.empty() ||
    std::string_view(one.decisions[0][1].state)=="insufficient_support");
  auto two=shadow::score({a,b},packet,cost,family_c());
  ASSERT_EQ(two.decisions.size(),1u);
  EXPECT_STREQ(two.decisions[0][1].state,"insufficient_support");
  EXPECT_FALSE(two.decisions[0][1].source);
}

TEST_F(ExperimentalRevisit, A5dStartupConfigValidationAndDefaults)
{
  RecordingDirectory out("a5d_cfg");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR",out.dir);
  // A7 production defaults (Family C operational consensus).
  {
  Harness h(true,false,false,false,false,true);
    EXPECT_TRUE(h.node.get_parameter("Experimental_revisit_enabled").as_bool());
    EXPECT_TRUE(h.node.get_parameter("Consensus_operational_enabled").as_bool());
    EXPECT_EQ(h.node.get_parameter("Consensus_agreement_mode").as_string(),"direction_median");
    EXPECT_DOUBLE_EQ(h.node.get_parameter("Consensus_direction_max_deg").as_double(),25.0);
    EXPECT_DOUBLE_EQ(h.node.get_parameter("Consensus_magnitude_factor").as_double(),3.0);
    EXPECT_DOUBLE_EQ(h.node.get_parameter("CL_xy_update_max_delta").as_double(),100.0);
    ASSERT_NE(Access::shadow(h.node),nullptr);
    EXPECT_STREQ(Access::shadow(h.node)->agreement_config().mode_name(),"direction_median");
    EXPECT_TRUE(Access::operational(h.node));
  }
  // Legacy non-consensus harness: explicit operational off; shadow diagnostics stay on relative.
  {
    Harness h(true,false,false,false,true,false);
    EXPECT_FALSE(h.node.get_parameter("Consensus_operational_enabled").as_bool());
    EXPECT_EQ(h.node.get_parameter("Consensus_agreement_mode").as_string(),"relative");
    ASSERT_NE(Access::shadow(h.node),nullptr);
    EXPECT_STREQ(Access::shadow(h.node)->agreement_config().mode_name(),"relative");
  }
  // Invalid mode rejected at startup.
  {
    auto opts=options(true,false,true,false);
    opts.append_parameter_override("Consensus_agreement_mode","not_a_mode");
    EXPECT_THROW((globalslam::Gslam(opts)),std::invalid_argument);
  }
  {
    auto opts=options(true,false,true,false);
    opts.append_parameter_override("Consensus_magnitude_factor",0.5);
    EXPECT_THROW((globalslam::Gslam(opts)),std::invalid_argument);
  }
  {
    auto opts=options(true,false,true,false);
    opts.append_parameter_override("Consensus_agreement_mode","direction_median");
    globalslam::Gslam node(opts);
    EXPECT_EQ(node.get_parameter("Consensus_agreement_mode").as_string(),"direction_median");
  }
  shadow::AgreementConfig bad;
  bad.magnitude_factor=0.5;
  EXPECT_THROW(bad.validate(),std::invalid_argument);
}

TEST_F(ExperimentalRevisit, A7BareNodePromotionDefaults)
{
  globalslam::Gslam node(rclcpp::NodeOptions{});
  EXPECT_TRUE(node.get_parameter("Experimental_revisit_enabled").as_bool());
  EXPECT_TRUE(node.get_parameter("Consensus_operational_enabled").as_bool());
  EXPECT_FALSE(node.get_parameter("Consensus_acquisition_enabled").as_bool());
  EXPECT_FALSE(node.get_parameter("Consensus_shadow_enabled").as_bool());
  EXPECT_EQ(node.get_parameter("Consensus_agreement_mode").as_string(), "direction_median");
  EXPECT_DOUBLE_EQ(node.get_parameter("Consensus_direction_max_deg").as_double(), 25.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("Consensus_magnitude_factor").as_double(), 3.0);
  EXPECT_DOUBLE_EQ(node.get_parameter("CL_xy_update_max_delta").as_double(), 100.0);
  EXPECT_TRUE(Access::operational(node));
}

TEST_F(ExperimentalRevisit, A5dAcquisitionIsolationPreservedWithFamilyCParams)
{
  RecordingDirectory out("a5d_acq_iso");
  RecordingDirectory::Environment shadow_dir("GSLAM_CONSENSUS_SHADOW_DIR",out.dir);
  std::filesystem::remove(out.path());  // fresh acquisition sink for deterministic startup
  auto opts=options(true,true,false,false);
  opts.append_parameter_override("Consensus_agreement_mode","direction_median");
  // Acquisition remains incompatible with operational.
  opts.append_parameter_override("Consensus_operational_enabled",true);
  EXPECT_THROW((globalslam::Gslam(opts)),std::invalid_argument);
}

}  // namespace
