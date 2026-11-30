#include <gtest/gtest.h>

#include <opencv2/features2d.hpp>

#include <cstdlib>
#include <fstream>
#include <string>

#include "cloop_visual_retrieve.hpp"
#include "globalslam_component.hpp"
#include "gmap_landmark_identity.hpp"

void matchFeatures4(
  const cv::Mat & query, const cv::Mat & target, std::vector<cv::DMatch> & good_matches);

namespace globalslam
{

struct ClosingQueryTestAccess
{
  static void prepare(Gslam & node, const parameters & par, GMAP & map, const KEYFRAME & kf)
  {
    node.stop_workers();
    node.PAR = par;
    node.auth_gmap_ = &map;
    node.run_ctrl_.set_processing_enabled(true);
    node.run_ctrl_.sources.enable_visual_loop_closure = true;
    node.run_ctrl_.sources.apply_visual_loop_corrections = true;
    node.active_ref_.valid = true;
    node.active_ref_.session_id = kf.session_id;
    node.active_ref_.epoch_id = kf.epoch_id;
  }

  // Supply an eligibility record at the production FIFO boundary. Actual worker
  // pop, install, geometric verification, publication and consume follow.
  static void admit(Gslam & node, const KEYFRAME & kf)
  {
    gmap_admitted_cloop::Eligibility e;
    e.keyframe_id = kf.keyframe_id;
    e.map_lifetime = node.map_lifetime_;
    e.closing_query_generation = node.closing_query_generation_;
    e.p_L_original = kf.t_c2n_local_original;
    e.p_L_original_valid = kf.local_original_valid;
    ASSERT_TRUE(node.admitted_cloop_q_.push(e));
  }

  static auto pop(Gslam & node) { return node.Pop_visual_query(node.map_lifetime_); }
  static bool install(Gslam & node, CLOOP & cloop, const gmap_admitted_cloop::Eligibility & e)
  {
    return node.Install_detection_for_query(cloop, node.map_lifetime_, node.correction_epoch_, &e);
  }
  static bool publish(Gslam & node, CLOOP & cloop)
  {
    return node.Publish_detection_result(cloop);
  }
  static auto & published(Gslam & node) { return node.proposal_slot_; }
  static auto & outcome(Gslam & node) { return node.proposal_outcome_slot_; }
  static uint64_t generation(const Gslam & node) { return node.closing_query_generation_; }
  static uint64_t sequence(const Gslam & node) { return node.auth_map_seq_; }
  static uint64_t correction_sequence(const Gslam & node) { return node.next_correction_seq_; }
  static std::size_t processed(const Gslam & node)
  {
    return node.cloop_processed_closing_ids_.size();
  }

  static void consume(Gslam & node, GMAP & map, gmap_authoritative_loop::Route route)
  {
    node.Process_authoritative_proposals(map, node.run_ctrl_.reset_generation, route);
  }

  static void drain(Gslam & node, GMAP & map)
  {
    std::lock_guard<std::mutex> lock(node.mutex_get_gm);
    node.Drain_visual_sync_cmd(map);
  }

  static void apply(Gslam & node, GMAP & map)
  {
    Gslam::VisualSyncCmd cmd;
    cmd.kind = Gslam::VisualSyncCmdKind::Applied;
    cmd.dx = 2;
    cmd.dy = -1;
    cmd.watermark = 50;
    cmd.correction_id = 1;
    node.Queue_visual_sync_cmd(cmd);
    drain(node, map);
  }

  static void suspend(Gslam & node, GMAP & map)
  {
    Gslam::VisualSyncCmd cmd;
    cmd.kind = Gslam::VisualSyncCmdKind::Suspend;
    node.Queue_visual_sync_cmd(cmd);
    drain(node, map);
  }

  static void non_applied(Gslam & node, GMAP & map)
  {
    Gslam::VisualSyncCmd cmd;
    cmd.kind = Gslam::VisualSyncCmdKind::Open;
    node.Queue_visual_sync_cmd(cmd);
    drain(node, map);
  }

  static void reset(Gslam & node) { node.request_reset(); }
};

}  // namespace globalslam

namespace
{

using Access = globalslam::ClosingQueryTestAccess;
using gmap_authoritative_loop::Route;

TEST(MatcherSafety, MixedListsPreserveValidOrderAndStrictComparison)
{
  // Empty, one, pass, fail, equal to threshold, pass.
  const std::vector<std::vector<cv::DMatch>> neighbors{
    {}, {{1, 9, 0.f}}, {{2, 11, 84.f}, {2, 12, 100.f}},
    {{3, 15, 86.f}, {3, 16, 100.f}}, {{4, 17, 85.f}, {4, 18, 100.f}},
    {{5, 21, 10.f}, {5, 22, 20.f}}};
  std::vector<cv::DMatch> output{{8, 30, 4.f}};
  globalslam::cloop_visual_retrieve::append_ratio_matches(neighbors, output);
  ASSERT_EQ(output.size(), 3u);
  EXPECT_EQ(output[0].queryIdx, 8);
  EXPECT_EQ(output[1].queryIdx, 2);
  EXPECT_EQ(output[1].trainIdx, 11);
  EXPECT_EQ(output[2].queryIdx, 5);
  EXPECT_EQ(output[2].trainIdx, 21);
}

TEST(MatcherSafety, OpenCvOneNeighborIsNotAcceptedByProductionMatcher)
{
  cv::Mat target(32, 32, CV_8UC1);
  cv::RNG rng(702);
  rng.fill(target, cv::RNG::UNIFORM, 0, 256);
  const auto query = target.row(0).clone();
  cv::setRNGSeed(42);
  cv::FlannBasedMatcher matcher(cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
  std::vector<std::vector<cv::DMatch>> neighbors;
  matcher.knnMatch(query, target, neighbors, 2);
  ASSERT_EQ(neighbors.size(), 1u);
  ASSERT_EQ(neighbors[0].size(), 1u) << "fixture must reproduce incomplete OpenCV output";
  cv::setRNGSeed(42);
  std::vector<cv::DMatch> accepted;
  matchFeatures4(query, target, accepted);
  EXPECT_TRUE(accepted.empty());
}

TEST(MatcherSafety, OpenCvTwoNeighborsPreserveTheLegacyMatch)
{
  cv::Mat target(32, 32, CV_8UC1);
  cv::RNG rng(708);
  rng.fill(target, cv::RNG::UNIFORM, 0, 256);
  target.row(0).copyTo(target.row(1));
  target.at<unsigned char>(1, 0) ^= 1;
  const auto query = target.row(0).clone();
  cv::setRNGSeed(42);
  cv::FlannBasedMatcher matcher(cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
  std::vector<std::vector<cv::DMatch>> neighbors;
  matcher.knnMatch(query, target, neighbors, 2);
  ASSERT_EQ(neighbors.size(), 1u);
  ASSERT_EQ(neighbors[0].size(), 2u);
  ASSERT_LT(neighbors[0][0].distance, neighbors[0][1].distance * .85);

  cv::setRNGSeed(42);
  std::vector<cv::DMatch> accepted;
  matchFeatures4(query, target, accepted);
  ASSERT_EQ(accepted.size(), 1u);
  EXPECT_EQ(accepted[0].queryIdx, neighbors[0][0].queryIdx);
  EXPECT_EQ(accepted[0].trainIdx, neighbors[0][0].trainIdx);
  EXPECT_EQ(accepted[0].distance, neighbors[0][0].distance);
}

parameters fixture_parameters()
{
  parameters par{};
  par.Init_number_candidate_points_per_kf = 90;
  par.Mono_cam_img_cols = 400;
  par.Mono_cam_img_rows = 240;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  par.Mono_cam_cc_u = 200;
  par.Mono_cam_cc_v = 120;
  par.Mono_cam_fc_u = 200;
  par.Mono_cam_fc_v = 200;
  par.CL_min_n_matches = 8;
  par.CL_min_n_not_vl_kf = 0;
  par.CL_min_historical_travel_m = 0;
  par.CL_visual_max_pnp_attempts = 3;
  par.CL_xy_update_max_delta = 6;
  par.CL_min_mean_reprojection_error = 70;
  par.BA_max_n_kf_optimized = 1;
  return par;
}

KEYFRAME frame(uint64_t id, double x, const cv::Mat & image)
{
  KEYFRAME kf{};
  kf.keyframe_id = id;
  kf.session_id[0] = 7;
  kf.epoch_id = 1;
  kf.t_c2n = kf.r_N = {x, 0, 0};
  kf.t_c2n_local_original = {x + 0.3, 0.2, 0};
  kf.local_original_valid = true;
  kf.Rn2c.eye();
  kf.Rr2c.eye();
  kf.Rn2r.eye();
  kf.t_c2r.zeros();
  kf.frame = image;
  return kf;
}

GLOBAL_MAP fixture_map(const parameters & par)
{
  GLOBAL_MAP map{};
  map.idx_ref_pose_slam = 0;
  cv::Mat image(240, 400, CV_8UC1);
  cv::RNG rng(1797);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  map.KeyFDATA = {frame(10, 0, image), frame(20, 12, image), frame(60, 14, image)};
  map.Vgraph.zeros(3, 3);

  auto orb = cv::ORB::create(
    par.Init_number_candidate_points_per_kf * 4, 1.2f, 8, 16, 0, 2,
    cv::ORB::FAST_SCORE, 31, 5);
  std::vector<cv::KeyPoint> pixels;
  cv::Mat descriptors;
  orb->detectAndCompute(image, cv::noArray(), pixels, descriptors);
  for (std::size_t j = 0; j < pixels.size() && j < 70; ++j) {
    const auto uv = pixels[j].pt;
    const double z = 8.0 + (j % 11) * .2;
    G_ANCHOR lm{};
    lm.AnchorState = {12 + (uv.x - 200) * z / 200, (uv.y - 120) * z / 200, z};
    lm.Descriptor = descriptors.row(static_cast<int>(j)).clone();
    lm.n_kf_matched = 1;
    lm.init_KF = 0;
    map.KeyFDATA[0].Matched_landmark_ids.push_back(gmap_landmark_id::insert_landmark(map, lm));
    map.KeyFDATA[0].UV_Matched_points.emplace_back(uv.x, uv.y);
  }
  return map;
}

struct Harness
{
  parameters par{fixture_parameters()};
  globalslam::Gslam node{rclcpp::NodeOptions{}};
  GMAP map{par};
  CLOOP cloop{par};
  GLOBAL_MAP seed{fixture_map(par)};

  Harness()
  {
    Access::prepare(node, par, map, seed.KeyFDATA[1]);
    map.Set_GlobalMap(seed);
  }

  auto admit_and_pop(int slot = 1)
  {
    Access::admit(node, seed.KeyFDATA[slot]);
    return Access::pop(node);
  }

  void verify(const gmap_admitted_cloop::Eligibility & e)
  {
    KEYFRAME query{};
    query.keyframe_id = e.keyframe_id;
    query.t_c2n_local_original = e.p_L_original;
    query.local_original_valid = e.p_L_original_valid;
    cv::setRNGSeed(321);
    cloop.Step(query);
  }

  void expect_untouched()
  {
    EXPECT_EQ(Access::sequence(node), 0u);
    EXPECT_EQ(Access::correction_sequence(node), 1u);
    const auto & actual = map.Authoritative_map();
    ASSERT_EQ(actual.KeyFDATA.size(), seed.KeyFDATA.size());
    ASSERT_EQ(actual.AnchorsDATA.size(), seed.AnchorsDATA.size());
    EXPECT_EQ(actual.next_landmark_id, seed.next_landmark_id);
    EXPECT_TRUE(arma::approx_equal(actual.Vgraph, seed.Vgraph, "absdiff", 0));
    for (std::size_t i = 0; i < seed.KeyFDATA.size(); ++i) {
      EXPECT_TRUE(arma::approx_equal(actual.KeyFDATA[i].t_c2n, seed.KeyFDATA[i].t_c2n, "absdiff", 0));
      EXPECT_EQ(actual.KeyFDATA[i].Matched_landmark_ids, seed.KeyFDATA[i].Matched_landmark_ids);
    }
  }
};

void record(const char * which, uint64_t original, uint64_t install_current,
  uint64_t terminal_current, const std::string & installed, const std::string & published,
  const char * status, const char * reason)
{
  if (const char * path = std::getenv("GSLAM_CLOSING_QUERY_TEST_CSV")) {
    std::ofstream out(path, std::ios::app);
    out << which << ',' << original << ',' << install_current << ',' << terminal_current
        << ',' << installed << ',' << published << ',' << status << ',' << reason << ",0,0\n";
  }
}

class ImmutableClosingQuery : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); cv::setNumThreads(1); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ImmutableClosingQuery, B1NormalVerificationAndPublication)
{
  Harness h;
  const auto e = h.admit_and_pop();
  ASSERT_TRUE(e);
  ASSERT_TRUE(Access::install(h.node, h.cloop, *e));
  EXPECT_EQ(h.cloop.Closing_query_generation(), e->closing_query_generation);
  h.verify(*e);
  ASSERT_TRUE(Access::publish(h.node, h.cloop));
  ASSERT_TRUE(Access::published(h.node));
  const auto & proposal = *Access::published(h.node);
  EXPECT_EQ(proposal.closing_query_generation, e->closing_query_generation);
  EXPECT_EQ(proposal.map_lifetime, e->map_lifetime);
  EXPECT_TRUE(arma::approx_equal(proposal.p_L_original, e->p_L_original, "absdiff", 0));
  h.expect_untouched();
  record("B1", 0, 0, 0, "0", "0", "published", "normal");
}

TEST_F(ImmutableClosingQuery, B2ApplyBetweenPopAndInstall)
{
  Harness h;
  const auto e = h.admit_and_pop();
  ASSERT_TRUE(e);
  Access::apply(h.node, h.map);
  ASSERT_EQ(Access::generation(h.node), 1u);
  EXPECT_EQ(e->closing_query_generation, 0u);
  EXPECT_FALSE(Access::install(h.node, h.cloop, *e));
  EXPECT_FALSE(h.cloop.Has_detection_extract());
  EXPECT_EQ(Access::processed(h.node), 0u);
  EXPECT_FALSE(Access::published(h.node));
  h.expect_untouched();
  record("B2", 0, 1, 1, "", "", "rejected", "obsolete_before_install");
}

TEST_F(ImmutableClosingQuery, B3ApplyWithInstalledWorkAndB5Recovery)
{
  Harness h;
  const auto e = h.admit_and_pop();
  ASSERT_TRUE(e);
  ASSERT_TRUE(Access::install(h.node, h.cloop, *e));
  Access::admit(h.node, h.seed.KeyFDATA[2]);  // Old queued work must also be invalidated.
  Access::apply(h.node, h.map);
  EXPECT_FALSE(Access::pop(h.node));
  h.verify(*e);
  EXPECT_EQ(h.cloop.Diag_verified_proposals(), 1u);
  EXPECT_EQ(h.cloop.Closing_query_generation(), e->closing_query_generation);
  EXPECT_FALSE(Access::publish(h.node, h.cloop));
  EXPECT_FALSE(h.cloop.Has_detection_extract());
  EXPECT_FALSE(Access::published(h.node));
  h.expect_untouched();
  record("B3", 0, 0, 1, "0", "", "rejected", "obsolete_at_publication");

  const auto fresh = h.admit_and_pop(2);
  ASSERT_TRUE(fresh);
  ASSERT_EQ(fresh->closing_query_generation, 1u);
  ASSERT_TRUE(Access::install(h.node, h.cloop, *fresh));
  h.verify(*fresh);
  ASSERT_TRUE(Access::publish(h.node, h.cloop));
  ASSERT_TRUE(Access::published(h.node));
  EXPECT_EQ(Access::published(h.node)->closing_query_generation, 1u);
  EXPECT_EQ(Access::published(h.node)->closing_keyframe_id, 60u);
  EXPECT_TRUE(arma::approx_equal(
    Access::published(h.node)->p_L_original, fresh->p_L_original, "absdiff", 0));
  h.expect_untouched();
  record("B5", 1, 1, 1, "1", "1", "published", "new_generation");
}

TEST_F(ImmutableClosingQuery, B3ApplyAfterFitBeforePublication)
{
  Harness h;
  const auto e = h.admit_and_pop();
  ASSERT_TRUE(e);
  ASSERT_TRUE(Access::install(h.node, h.cloop, *e));
  h.verify(*e);
  ASSERT_EQ(h.cloop.Diag_verified_proposals(), 1u);
  Access::apply(h.node, h.map);
  EXPECT_FALSE(Access::publish(h.node, h.cloop));
  EXPECT_FALSE(Access::published(h.node));
  EXPECT_FALSE(h.cloop.Has_detection_extract());
  h.expect_untouched();
  record("B3_post_fit", 0, 0, 1, "0", "", "rejected", "obsolete_at_publication");
}

TEST_F(ImmutableClosingQuery, B4ApplyBetweenPublicationAndAuthoritativeConsume)
{
  for (const auto route : {Route::RunGraphCorrection, Route::ConsolidateOnly}) {
    Harness h;
    const auto e = h.admit_and_pop();
    ASSERT_TRUE(e);
    ASSERT_TRUE(Access::install(h.node, h.cloop, *e));
    h.verify(*e);
    ASSERT_TRUE(Access::publish(h.node, h.cloop));
    Access::apply(h.node, h.map);
    ASSERT_TRUE(Access::published(h.node));
    EXPECT_EQ(Access::published(h.node)->closing_query_generation, 0u);
    Access::consume(h.node, h.map, route);
    ASSERT_TRUE(Access::outcome(h.node));
    EXPECT_EQ(Access::outcome(h.node)->reason, "obsolete_closing_query_generation");
    EXPECT_FALSE(Access::published(h.node));
    h.expect_untouched();
    record(route == Route::RunGraphCorrection ? "B4_graph" : "B4_consolidation",
      0, 0, 1, "0", "0", "rejected", "obsolete_closing_query_generation");
  }
}

TEST_F(ImmutableClosingQuery, B6SyncCommandSemantics)
{
  Harness h;
  // Use ordinary first-KF admission to seed the existing Local reference.
  h.map.InitGmap();
  auto admitted = h.seed.KeyFDATA[0];
  h.map.Add_Kf(admitted);
  h.map.Update();
  ASSERT_TRUE(h.map.Have_prev_ekf_cam_pose());
  const auto before = h.map.Prev_ekf_cam_pose().t_c2n;
  Access::suspend(h.node, h.map);
  Access::drain(h.node, h.map);  // Unresolved callback supplies no completion command.
  EXPECT_EQ(h.map.Sync_admit_mode(), gmap_visual_sync::AdmitMode::Suspend);
  EXPECT_EQ(h.map.Sync_boundary_keyframe_id(), 0u);
  EXPECT_EQ(Access::generation(h.node), 0u);
  EXPECT_TRUE(arma::approx_equal(h.map.Prev_ekf_cam_pose().t_c2n, before, "absdiff", 0));
  record("B6_unknown", 0, 0, 0, "", "", "suspend", "no_definitive_result");

  Access::non_applied(h.node, h.map);
  EXPECT_EQ(h.map.Sync_admit_mode(), gmap_visual_sync::AdmitMode::Open);
  EXPECT_EQ(h.map.Sync_boundary_keyframe_id(), 0u);
  EXPECT_EQ(Access::generation(h.node), 0u);
  EXPECT_TRUE(arma::approx_equal(h.map.Prev_ekf_cam_pose().t_c2n, before, "absdiff", 0));
  record("B6_non_applied", 0, 0, 0, "", "", "open", "not_applied");

  Access::apply(h.node, h.map);
  Access::drain(h.node, h.map);  // Draining an empty slot does not apply twice.
  EXPECT_EQ(h.map.Sync_admit_mode(), gmap_visual_sync::AdmitMode::Bound);
  EXPECT_EQ(h.map.Sync_boundary_keyframe_id(), 50u);
  EXPECT_EQ(Access::generation(h.node), 1u);
  const arma::vec::fixed<3> delta{2, -1, 0};
  EXPECT_TRUE(arma::approx_equal(h.map.Prev_ekf_cam_pose().t_c2n, before + delta, "absdiff", 0));
  record("B6_applied", 0, 0, 1, "", "", "bound", "single_reference_rebase");
}

TEST_F(ImmutableClosingQuery, ResetRejectsPoppedProvenance)
{
  Harness h;
  const auto e = h.admit_and_pop();
  ASSERT_TRUE(e);
  Access::reset(h.node);
  EXPECT_EQ(Access::generation(h.node), 1u);
  EXPECT_FALSE(Access::install(h.node, h.cloop, *e));
  EXPECT_FALSE(Access::published(h.node));
  EXPECT_EQ(Access::processed(h.node), 0u);
  EXPECT_EQ(Access::correction_sequence(h.node), 1u);
}

}  // namespace
