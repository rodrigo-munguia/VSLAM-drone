#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <unordered_set>

#include "cloop_visual_pnp.hpp"
#include "globalslam_component.hpp"
#include "gmap_landmark_identity.hpp"
#include "gmap_ordinary_ba_problem.hpp"
#include "gmap_revisit_shadow.hpp"
#include "gmap_visibility_graph_exact.hpp"

using gmap_authoritative_loop::Route;
using gmap_loop::ProposalState;
using gmap_visibility_graph_exact::InsertObservationResult;

struct GmapConsolidationTestAccess
{
  static const GLOBAL_MAP & map(const GMAP & gmap) { return gmap.Gmap; }
  static void ba(GMAP & gmap) { gmap.Bundle_adjustment(); }
  static void set_previous(GMAP & gmap, const KEYFRAME & kf)
  {
    gmap.have_prev_ekf_cam_pose_ = true;
    gmap.prev_ekf_cam_pose_ = gmap_relative_kf_init::from_keyframe(kf);
  }
  static std::size_t pending(const GMAP & gmap) { return gmap.Kf_buffer.size(); }
  static void set_cloop_wait(CLOOP & cloop)
  {
    cloop.travel_dis = 21;
    cloop.n_cloop_intents = 3;
    cloop.await_proposal_outcome_ = true;
  }
  static void expect_terminal(const CLOOP & cloop)
  {
    EXPECT_FALSE(cloop.await_proposal_outcome_);
    EXPECT_EQ(cloop.travel_dis, 21);
    EXPECT_EQ(cloop.n_cloop_intents, 3);
    EXPECT_EQ(cloop.correction_epoch_, 0u);
  }
};

namespace globalslam
{
struct GslamConsolidationTestAccess
{
  static void prepare(Gslam & node, const parameters & params, const KEYFRAME & closing)
  {
    node.stop_workers();
    node.PAR = params;
    node.run_ctrl_.set_processing_enabled(true);
    node.run_ctrl_.sources.enable_visual_loop_closure = true;
    node.run_ctrl_.sources.apply_visual_loop_corrections = true;
    node.active_ref_.valid = true;
    node.active_ref_.session_id = closing.session_id;
    node.active_ref_.epoch_id = closing.epoch_id;
  }
  static void process(Gslam & node, GMAP & map,
    gmap_authoritative_loop::ConsolidationStageCheck check = nullptr)
  {
    node.Process_authoritative_proposals(map,node.run_ctrl_.reset_generation,
      Route::ConsolidateOnly,check);
  }
  static void process_graph(Gslam & node, GMAP & map)
  {
    node.Process_authoritative_proposals(map, node.run_ctrl_.reset_generation);
  }
  static auto outcome(const Gslam & node) { return node.proposal_outcome_slot_; }
  static auto correction_sequence(const Gslam & node) { return node.next_correction_seq_.load(); }
  static auto & buffer(Gslam & node) { return node.Kf_buffer; }
  static void submit(Gslam & node, const gmap_loop::LoopProposal & proposal)
  {
    auto copy = proposal;
    ASSERT_TRUE(node.Try_submit_proposal(std::move(copy)));
  }
  static void expect_terminal(Gslam & node, CLOOP & cloop, ProposalState expected)
  {
    ASSERT_TRUE(node.proposal_outcome_slot_.has_value());
    EXPECT_EQ(node.proposal_outcome_slot_->state, expected);
    EXPECT_EQ(arma::norm(node.proposal_outcome_slot_->delta_L), 0.0);
    EXPECT_FALSE(node.proposal_slot_);
    EXPECT_FALSE(node.deferred_proposal_);
    GmapConsolidationTestAccess::set_cloop_wait(cloop);
    node.Deliver_proposal_outcomes(cloop);
    EXPECT_FALSE(node.proposal_outcome_slot_);
    GmapConsolidationTestAccess::expect_terminal(cloop);
  }
  static void expect_no_sync(const Gslam & node, uint64_t generation = 0)
  {
    EXPECT_EQ(node.next_correction_seq_, 1u);
    EXPECT_EQ(node.visual_sync_cmd_.kind, Gslam::VisualSyncCmdKind::None);
    EXPECT_EQ(node.closing_query_generation_, generation);
    EXPECT_EQ(node.run_ctrl_.sources.map_revision, 0u);
    EXPECT_EQ(node.correction_epoch_, 0u);
  }
  static uint64_t sequence(const Gslam & node) { return node.auth_map_seq_; }
  static void bump_sequence(Gslam & node) { ++node.auth_map_seq_; }
  static void bump_query_generation(Gslam & node) { ++node.closing_query_generation_; }
  static void bump_lifetime(Gslam & node) { ++node.map_lifetime_; }
};
}  // namespace globalslam

namespace
{

using Access = globalslam::GslamConsolidationTestAccess;
using MapAccess = GmapConsolidationTestAccess;
using Vec3 = arma::vec::fixed<3>;

parameters params()
{
  parameters p{};
  p.Mono_cam_distortions = std::vector<double>(5, 0.0);
  p.Mono_cam_fc_u = p.Mono_cam_fc_v = p.Mono_cam_cc_u = 200;
  p.Mono_cam_cc_v = 120;
  p.Mono_cam_img_cols = 400;
  p.Mono_cam_img_rows = 240;
  p.VM_max_inov_error = 30;
  p.CL_xy_update_max_delta = 6;
  p.CL_min_mean_reprojection_error = 70;
  p.BA_max_n_previous_kf_for_search_matches = 1;
  p.BA_max_n_kf_optimized = 4;
  p.BA_min_n_latest_kf_to_optimize = 2;
  p.BA_sigma_kf_att = .001;
  p.BA_sigma_kf_xy = .5;
  p.BA_sigma_kf_z = .05;
  p.BA_sigma_kf_pt = .3;
  p.BA_sigma_uv = 1;
  p.BA_max_delta_kf_pos = 1.75;
  p.BA_update_kf_pos = true;
  p.BA_update_kf_att = true;
  p.BA_update_map = true;
  p.Init_min_depth_to_consider = 1e6;  // pending-admission fixture only needs matching

  p.Init_number_candidate_points_per_kf = 20;
  return p;
}

double distortion[] = {0,0,0,0,0};
const CAM camera{distortion,{200,120},{200,200},0};
const Vec3 true_closing{1.5,0,0};
const Vec3 true_outside{.6,0,0};

KEYFRAME keyframe(uint64_t id, const Vec3 & centre)
{
  KEYFRAME kf{};
  kf.keyframe_id = id;
  kf.session_id[0] = 1;
  kf.epoch_id = 1;
  kf.source_stamp_valid = true;
  kf.source_time_ms = id * 100;
  kf.t_c2n = kf.r_N = kf.t_c2n_local_original = centre;
  kf.local_original_valid = true;
  kf.t_c2r.zeros();
  kf.Rn2c.eye();
  kf.Rn2r.eye();
  kf.Rr2c.eye();
  return kf;
}

cv::Point2d uv(const Vec3 & point, const Vec3 & centre)
{
  arma::mat::fixed<2,3> unused;
  return Projection_model(point-centre,1,false,camera,unused);
}

void observe(GLOBAL_MAP & map, int slot, LandmarkId lid, const cv::Point2d & pixel)
{
  ASSERT_EQ(gmap_visibility_graph_exact::try_insert_kf_observation(map,slot,lid,pixel,true),
    InsertObservationResult::Inserted);
}

GLOBAL_MAP scene(int frames = 6, int tracks = 24)
{
  GLOBAL_MAP map{};
  map.idx_ref_pose_slam = 0;
  map.next_landmark_id = 101;
  for (int i=0; i<frames; ++i) {
    const double x = i == frames-1 ? 1.54 : i == 2 ? .65 : i * .3;
    map.KeyFDATA.push_back(keyframe(100+i,{x,0,0}));
  }
  for (int side=0;side<2;++side) {
    for (int i=0;i<tracks;++i) {
      G_ANCHOR anchor{};
      anchor.init_KF = side==0 ? 0 : frames-3;
      anchor.n_tries_matchs = 1;
      anchor.AnchorState = {-2.8+.8*(i%8), (side==0 ? -2.4 : .45)+.42*((i/8)%3),
        9.+.18*((i*5)%9)};
      const auto lid = gmap_landmark_id::insert_landmark(map, anchor);
      const int first = anchor.init_KF;
      const int last = side==0 ? 1 : frames-1;
      for (int k=first;k<=last;++k) {
        observe(map,k,lid,uv(anchor.AnchorState,map.KeyFDATA[k].t_c2n));
      }
    }
  }
  gmap_visibility_graph_exact::rebuild_exact_visibility_graph(map);
  return map;
}

gmap_loop::LoopProposal proposal(const GLOBAL_MAP & map, uint64_t id = 1,
  const Vec3 & fit_centre = true_closing)
{
  gmap_loop::LoopProposal p;
  p.proposal_id = id;
  p.closing_kf = map.KeyFDATA.back();
  p.closing_keyframe_id = p.closing_kf.keyframe_id;
  p.matched_historical_keyframe_id = map.KeyFDATA.front().keyframe_id;
  p.pose_graph_ref_keyframe_id = map.KeyFDATA.front().keyframe_id;
  p.t_ref_at_verification = map.KeyFDATA.front().t_c2n;
  p.p_L_original = p.closing_kf.t_c2n_local_original;
  p.pnp_C_nav = fit_centre;
  p.t_loop = p.t_ref_at_verification-fit_centre;
  const auto & history = map.KeyFDATA.front();
  for (const auto lid : history.Matched_landmark_ids) {
    const auto & xyz = map.AnchorsDATA.at(map.id_to_index.at(lid)).AnchorState;
    p.inlier_landmark_ids.push_back(lid);
    p.inlier_uvs.push_back(uv(xyz,fit_centre));
    p.inlier_xyz_at_verification.push_back(xyz);
  }
  return p;
}

auto stage(const GLOBAL_MAP & map, const gmap_loop::LoopProposal & p,
  gmap_authoritative_loop::ConsolidationStageCheck check = nullptr)
{
  const auto par = params();
  auto cfg = gmap_authoritative_loop::config_from_par(par);
  cfg.route = Route::ConsolidateOnly;
  cfg.consolidation_stage_check = check;
  return gmap_authoritative_loop::process_proposal_on_workspace(map,p,camera,cfg);
}

void expect_exact_graph(const GLOBAL_MAP & map, const char * name)
{
  const auto comparison = gmap_visibility_graph_exact::validate_map_against_reference(map);
  EXPECT_TRUE(comparison.ok);
  EXPECT_EQ(comparison.max_abs_error,0);
  const auto ref = gmap_visibility_graph_exact::build_reference_vgraph(map);
  std::cout << "A41_GRAPH," << name << ',' << map.KeyFDATA.size() << ','
            << arma::accu(ref)/2 << ',' << comparison.max_abs_error << '\n';
  std::vector<int> counts(map.AnchorsDATA.size(),0);
  for (const auto & kf : map.KeyFDATA) {
    for (const auto lid : kf.Matched_landmark_ids) {
      ++counts[map.id_to_index.at(lid)];
    }
  }
  for (std::size_t i=0;i<counts.size();++i) {
    EXPECT_EQ(map.AnchorsDATA[i].n_kf_matched,counts[i]);
  }
}

void expect_preserved(const GLOBAL_MAP & before, const GLOBAL_MAP & after,
  std::size_t new_obs, const char * label)
{
  ASSERT_EQ(before.KeyFDATA.size(),after.KeyFDATA.size());
  ASSERT_EQ(before.AnchorsDATA.size(),after.AnchorsDATA.size());
  EXPECT_EQ(before.next_landmark_id,after.next_landmark_id);
  EXPECT_EQ(before.idx_ref_pose_slam,after.idx_ref_pose_slam);
  EXPECT_EQ(before.id_to_index,after.id_to_index);
  for (std::size_t i=0;i<before.KeyFDATA.size();++i) {
    const auto & a=before.KeyFDATA[i], & b=after.KeyFDATA[i];
    EXPECT_EQ(a.keyframe_id,b.keyframe_id);
    EXPECT_EQ(a.session_id,b.session_id);
    EXPECT_EQ(a.epoch_id,b.epoch_id);
    EXPECT_EQ(a.source_time_ms,b.source_time_ms);
    EXPECT_EQ(a.local_original_valid,b.local_original_valid);
    EXPECT_TRUE(arma::approx_equal(a.t_c2n,b.t_c2n,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.Rn2c,b.Rn2c,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.t_c2r,b.t_c2r,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.Rr2c,b.Rr2c,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.r_N,b.r_N,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.Rn2r,b.Rn2r,"absdiff",0));
    EXPECT_TRUE(arma::approx_equal(a.t_c2n_local_original,b.t_c2n_local_original,"absdiff",0));
    ASSERT_EQ(b.Matched_landmark_ids.size(),a.Matched_landmark_ids.size()+
      (i+1==before.KeyFDATA.size() ? new_obs : 0));
    ASSERT_EQ(b.UV_Matched_points.size(),b.Matched_landmark_ids.size());
    EXPECT_TRUE(std::equal(a.Matched_landmark_ids.begin(),a.Matched_landmark_ids.end(),b.Matched_landmark_ids.begin()));
    EXPECT_TRUE(std::equal(a.UV_Matched_points.begin(),a.UV_Matched_points.end(),b.UV_Matched_points.begin()));
  }
  for (std::size_t i=0;i<before.AnchorsDATA.size();++i) {
    const auto & a=before.AnchorsDATA[i], & b=after.AnchorsDATA[i];
    EXPECT_EQ(a.id,b.id);
    EXPECT_EQ(a.audit_id,b.audit_id);
    EXPECT_EQ(a.init_KF,b.init_KF);
    EXPECT_EQ(a.n_tries_matchs,b.n_tries_matchs);
    EXPECT_TRUE(arma::approx_equal(a.AnchorState,b.AnchorState,"absdiff",0));
  }
  if (new_obs == 0) { EXPECT_TRUE(arma::approx_equal(before.Vgraph,after.Vgraph,"absdiff",0)); }
  std::cout << "A41_GEOM," << label << ',' << before.KeyFDATA.size() << ','
            << before.AnchorsDATA.size() << ',' << new_obs << ',' << before.next_landmark_id
            << ',' << after.next_landmark_id << '\n';
}

void log_stage(const char * name, const gmap_authoritative_loop::CorrectionResult & result)
{
  const auto & s=result.consolidation;
  std::cout << "A41_RESULT," << name << ',' << gmap_loop::state_name(result.state) << ','
            << gmap_loop::revalidation_name(result.reval) << ',' << s.proposed << ',' << s.candidates
            << ',' << s.inserted << ',' << s.rejected_geometry << ',' << s.already_present << ','
            << s.conflict_uv << ',' << s.cross_identity << ',' << s.invalid_identity << ','
            << s.invalid_observation << ',' << s.missing_before_revalidation << ','
            << s.excluded_by_repnp << ',' << s.direct_before << ',' << s.direct_after << '\n';
}

TEST(RevisitConsolidation, StableSafeSubsetConflictsAndExactGraph)
{
  auto map = scene();
  // An unrelated deletion compacts form/storage while the surviving IDs stay unchanged.
  const auto displaced_lid = map.KeyFDATA[0].Matched_landmark_ids[1];
  gmap_landmark_id::erase_landmark_at_storage_index(map,0,nullptr);
  gmap_landmark_id::rebuild_id_to_index(map);
  EXPECT_EQ(map.AnchorsDATA.front().id,displaced_lid);
  auto p = proposal(map);
  p.inlier_uvs[1].y += 20;
  observe(map,5,p.inlier_landmark_ids[2],p.inlier_uvs[2]);
  observe(map,5,p.inlier_landmark_ids[3],p.inlier_uvs[3]+cv::Point2d{0,3});
  // Active, but not a stable observation of the matched historical endpoint.
  const auto recent = map.AnchorsDATA.back().id;
  p.inlier_landmark_ids[4] = recent;
  p.inlier_xyz_at_verification[4] = map.AnchorsDATA.back().AnchorState;
  p.inlier_uvs[5].x = std::numeric_limits<double>::quiet_NaN();
  auto & closing = map.KeyFDATA.back();
  const auto xy_conflict = p.inlier_uvs[6];
  closing.UV_Matched_points.front() = xy_conflict;
  // Two separately verified IDs at the same pixel are both deferred.
  const auto first = p.inlier_landmark_ids[7], second = p.inlier_landmark_ids[8];
  const Vec3 same = map.AnchorsDATA[map.id_to_index.at(first)].AnchorState;
  map.AnchorsDATA[map.id_to_index.at(second)].AnchorState = same;
  p.inlier_xyz_at_verification[8] = same;
  p.inlier_uvs[8] = p.inlier_uvs[7];
  gmap_visibility_graph_exact::rebuild_exact_visibility_graph(map);

  const auto result=stage(map,p);
  log_stage("mixed_compacted",result);
  ASSERT_EQ(result.state,ProposalState::ConsolidationStaged) << result.reason;
  const auto & stats=result.consolidation;
  EXPECT_EQ(stats.inserted,p.inlier_landmark_ids.size()-8);
  EXPECT_EQ(stats.rejected_geometry,1u);
  EXPECT_EQ(stats.already_present,1u);
  EXPECT_EQ(stats.conflict_uv,1u);
  EXPECT_EQ(stats.cross_identity,3u);
  EXPECT_EQ(stats.invalid_identity,1u);
  EXPECT_EQ(stats.invalid_observation,1u);
  expect_preserved(map,*result.workspace,stats.inserted,"mixed_compacted");
  expect_exact_graph(*result.workspace,"mixed_compacted");
  const auto repeated = stage(*result.workspace,p);
  EXPECT_EQ(repeated.state,ProposalState::ConsolidationNoChange);
  EXPECT_FALSE(repeated.workspace);
  log_stage("mixed_repeated",repeated);
}

TEST(RevisitConsolidation, AcceptedPnpCannotSubstituteForObservingGeometry)
{
  auto map=scene();
  const auto p=proposal(map,1,Vec3{2.2,0,0});
  std::vector<cv::Point3f> points;
  std::vector<cv::Point2f> pixels;
  for (std::size_t i=0;i<p.inlier_uvs.size();++i) {
    const auto & v=p.inlier_xyz_at_verification[i];
    points.emplace_back(v[0],v[1],v[2]);
    pixels.emplace_back(p.inlier_uvs[i]);
  }
  cv::setRNGSeed(913);
  const auto verified=globalslam::cloop_visual_pnp::solve_and_accept(
    points,pixels,p.closing_kf.Rn2c,p.closing_kf.t_c2n,camera,0,6,70);
  ASSERT_TRUE(verified.accepted);
  ASSERT_EQ(verified.inlier_indices.size(),p.inlier_uvs.size());
  const auto result=stage(map,p);
  log_stage("pnp_valid_current_invalid",result);
  EXPECT_EQ(result.state,ProposalState::ConsolidationNoChange);
  EXPECT_FALSE(result.workspace);
  EXPECT_EQ(result.consolidation.rejected_geometry,p.inlier_uvs.size());

  auto invalid_depth=proposal(map);
  const auto lid=invalid_depth.inlier_landmark_ids.front();
  map.AnchorsDATA[map.id_to_index.at(lid)].AnchorState[2] = -1;
  invalid_depth.inlier_xyz_at_verification.front()[2] = -1;
  const auto subset=stage(map,invalid_depth);
  ASSERT_EQ(subset.state,ProposalState::ConsolidationStaged);
  EXPECT_EQ(subset.consolidation.rejected_geometry,1u);
  log_stage("behind_camera",subset);
}

TEST(RevisitConsolidation, CommonTranslationAndSelectiveRepnp)
{
  auto map=scene();
  auto p=proposal(map);
  const Vec3 common{.25,.12,-.1};
  for (auto & kf : map.KeyFDATA) { kf.t_c2n += common; }
  for (auto & lm : map.AnchorsDATA) { lm.AnchorState += common; }
  auto shared=stage(map,p);
  ASSERT_EQ(shared.reval,gmap_loop::RevalidationDecision::CommonTranslationReuse);
  ASSERT_EQ(shared.state,ProposalState::ConsolidationStaged);
  log_stage("common_translation",shared);
  map=scene();
  const auto dead=p.inlier_landmark_ids.front();
  gmap_landmark_id::erase_landmark_at_storage_index(map,map.id_to_index.at(dead),nullptr);
  gmap_landmark_id::rebuild_id_to_index(map);
  // Retain an additional outlying original pair so final remapping must remove it.
  p.inlier_uvs[1].x += 60;
  const auto bad=p.inlier_landmark_ids[1];
  gmap_visibility_graph_exact::rebuild_exact_visibility_graph(map);
  cv::setRNGSeed(420);
  const auto refreshed=stage(map,p);
  log_stage("repnp_deleted_and_outlier",refreshed);
  ASSERT_EQ(refreshed.reval,gmap_loop::RevalidationDecision::RequireRepnp);
  ASSERT_EQ(refreshed.state,ProposalState::ConsolidationStaged) << refreshed.reason;
  EXPECT_EQ(refreshed.consolidation.missing_before_revalidation,1u);
  EXPECT_EQ(refreshed.consolidation.excluded_by_repnp,2u);
  EXPECT_FALSE(gmap_visibility_graph_exact::kf_observes_landmark(refreshed.workspace->KeyFDATA.back(),bad));
  EXPECT_EQ(refreshed.consolidation.inserted,p.inlier_uvs.size()-2);
  expect_exact_graph(*refreshed.workspace,"repnp_deleted_and_outlier");
}

class ConsolidationComponent : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0,nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

globalslam::Gslam * stale_node = nullptr;
bool obsolete_before_commit(const GLOBAL_MAP &)
{
  Access::bump_sequence(*stale_node);
  return true;
}

TEST_F(ConsolidationComponent, ActualRouteAtomicFailureStalenessAndLocalIsolation)
{
  auto par=params();
  globalslam::Gslam node(rclcpp::NodeOptions{});
  GMAP gmap(par);
  CLOOP cloop(par);
  auto original=scene(12);
  auto & previous = original.KeyFDATA.back();
  previous.frame = cv::Mat(240,400,CV_8UC1);
  cv::RNG rng(1073);
  rng.fill(previous.frame,cv::RNG::UNIFORM,0,256);
  auto orb=cv::ORB::create(par.Init_number_candidate_points_per_kf*4,1.2f,8,16,0,2,
    cv::ORB::FAST_SCORE,31,5);
  orb->detectAndCompute(previous.frame,cv::noArray(),previous.keyPoints_all,previous.Descriptors_all);
  gmap.Set_GlobalMap(original);
  Access::prepare(node,par,original.KeyFDATA.back());
  MapAccess::set_previous(gmap,original.KeyFDATA.back());
  gmap.Sync_on_local_applied(.2,.3,99);  // preexisting nonzero alignment and watermark
  const auto prev=gmap.Prev_ekf_cam_pose();
  auto pending=keyframe(200,{2,0,0});
  pending.frame=previous.frame.clone();
  Access::buffer(node).push_back(pending);
  gmap.Add_Kf(pending);

  auto p=proposal(original);
  Access::submit(node,p);
  Access::process(node,gmap,[](const GLOBAL_MAP & staged) {
    EXPECT_GT(staged.Vgraph(0,staged.KeyFDATA.size()-1),0);
    return false;
  });
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationFailed);
  EXPECT_EQ(Access::sequence(node),0u);
  expect_preserved(original,MapAccess::map(gmap),0,"post_stage_failure");
  std::cout << "A41_FAILURE,post_stage_failure,0,0\n";

  p.proposal_id++;
  Access::submit(node,p);
  stale_node=&node;
  Access::process(node,gmap,obsolete_before_commit);
  stale_node=nullptr;
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedObsolete);
  expect_preserved(original,MapAccess::map(gmap),0,"obsolete_content_sequence");
  std::cout << "A41_FAILURE,obsolete_content_sequence,0,0\n";

  p.proposal_id++;
  Access::submit(node,p);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationCommitted);
  EXPECT_EQ(Access::sequence(node),2u);
  expect_preserved(original,MapAccess::map(gmap),p.inlier_uvs.size(),"component_commit");
  expect_exact_graph(MapAccess::map(gmap),"component_commit");
  const auto committed=MapAccess::map(gmap);

  p.proposal_id++;
  Access::submit(node,p);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationNoChange);
  EXPECT_EQ(Access::sequence(node),2u);
  expect_preserved(committed,MapAccess::map(gmap),0,"component_repeat");

  p.proposal_id++;
  p.matched_historical_keyframe_id=99999;
  Access::submit(node,p);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedObsolete);
  p=proposal(original,p.proposal_id+1);
  p.inlier_uvs.clear();
  Access::submit(node,p);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedGeometry);

  p=proposal(original,p.proposal_id+1);
  p.closing_keyframe_id=98; // behind existing Local watermark
  Access::submit(node,p);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedObsolete);

  p=proposal(original,p.proposal_id+1);
  Access::submit(node,p);
  Access::bump_lifetime(node);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedObsolete);

  p.proposal_id++;
  p.map_lifetime++;
  Access::submit(node,p);
  Access::bump_query_generation(node);
  Access::process(node,gmap);
  Access::expect_terminal(node,cloop,ProposalState::ConsolidationRejectedObsolete);

  Access::expect_no_sync(node,1);
  EXPECT_EQ(gmap.Sync_admit_mode(),gmap_visual_sync::AdmitMode::Bound);
  EXPECT_EQ(gmap.Sync_boundary_keyframe_id(),99u);
  EXPECT_TRUE(arma::approx_equal(prev.t_c2n,gmap.Prev_ekf_cam_pose().t_c2n,"absdiff",0));
  EXPECT_EQ(Access::buffer(node).size(),1u);
  EXPECT_EQ(MapAccess::pending(gmap),1u);
  gmap.Update();
  EXPECT_EQ(gmap.Take_newly_admitted_keyframe_ids(),std::vector<uint64_t>{pending.keyframe_id});
  EXPECT_EQ(MapAccess::map(gmap).KeyFDATA.back().keyframe_id,pending.keyframe_id);
  std::cout << "A41_SYNC,component,committed_noop_and_rejections,0,0,0,0,1,1\n";
}

std::size_t shared_factors(const GLOBAL_MAP & map, const parameters & par)
{
  const auto ba=gmap_ordinary_ba::describe(map,par);
  std::set<uint64_t> historical, recent;
  for (const auto & pose : ba.poses) {
    for (const auto & observation : pose.observations) {
      if (pose.slot==0 || pose.slot==1) { historical.insert(observation.landmark_id.value); }
      if (pose.slot==static_cast<int>(map.KeyFDATA.size())-1) {
        recent.insert(observation.landmark_id.value);
      }
    }
  }
  std::vector<uint64_t> cross;
  std::set_intersection(historical.begin(),historical.end(),recent.begin(),recent.end(),
    std::back_inserter(cross));
  return cross.size();
}

TEST(RevisitConsolidation, ExistingOrdinaryBaCanExploitAndStillRejectOrOmit)
{
  auto pristine=scene();
  const auto staged=stage(pristine,proposal(pristine));
  ASSERT_EQ(staged.state,ProposalState::ConsolidationStaged);
  auto consolidated=*staged.workspace;
  auto par=params();
  EXPECT_EQ(shared_factors(pristine,par),0u);
  EXPECT_EQ(shared_factors(consolidated,par),24u);
  auto narrow=par;
  narrow.BA_max_n_kf_optimized=narrow.BA_min_n_latest_kf_to_optimize=2;
  EXPECT_EQ(shared_factors(consolidated,narrow),0u);
  std::cout << "A41_BA_COVERAGE,normal,0,24,0,1\n"
            << "A41_BA_COVERAGE,latest_only,0,0,0,1\n";

  for (const auto * which : {"baseline","consolidated","legacy_gate_reject","latest_only"}) {
    const std::string name=which;
    auto settings=name=="latest_only" ? narrow : par;
    if (name=="legacy_gate_reject") { settings.BA_max_delta_kf_pos=1e-10; }
    auto initial=name=="baseline" ? pristine : consolidated;
    GMAP solver(settings);
    solver.Set_GlobalMap(initial);
    MapAccess::ba(solver);
    const auto & result=MapAccess::map(solver);
    const double closing=arma::norm(result.KeyFDATA.back().t_c2n-true_closing);
    const double relative=arma::norm(
      (result.KeyFDATA.back().t_c2n-result.KeyFDATA.front().t_c2n)-true_closing);
    const double outside=arma::norm(result.KeyFDATA[2].t_c2n-true_outside);
    double landmark_squared=0;
    for (std::size_t j=0;j<initial.AnchorsDATA.size();++j) {
      const Vec3 difference=result.AnchorsDATA[j].AnchorState-pristine.AnchorsDATA[j].AnchorState;
      landmark_squared+=arma::dot(difference,difference);
      EXPECT_EQ(result.AnchorsDATA[j].init_KF,pristine.AnchorsDATA[j].init_KF);
    }
    if (name=="consolidated") { EXPECT_LT(closing,.039); }
    if (name=="legacy_gate_reject") { EXPECT_NEAR(closing,.04,1e-12); }
    EXPECT_NEAR(outside,.05,1e-12);
    std::cout << std::setprecision(14) << "A41_BA," << name << ',' << shared_factors(initial,settings)
              << ',' << closing << ',' << relative << ','
              << std::sqrt(landmark_squared/initial.AnchorsDATA.size()) << ',' << outside << '\n';
  }
}

TEST(RevisitConsolidation, HighDegreeAndEmptyBatches)
{
  auto map=scene(33);
  const auto lid=map.KeyFDATA.front().Matched_landmark_ids.front();
  const Vec3 point=map.AnchorsDATA[map.id_to_index.at(lid)].AnchorState;
  for (int i=2;i<32;++i) {
    observe(map,i,lid,uv(point,map.KeyFDATA[i].t_c2n));
  }
  gmap_visibility_graph_exact::rebuild_exact_visibility_graph(map);
  const auto p=proposal(map);
  const auto added=stage(map,p);
  ASSERT_EQ(added.state,ProposalState::ConsolidationStaged);
  EXPECT_EQ(added.workspace->AnchorsDATA[map.id_to_index.at(lid)].n_kf_matched,33);
  expect_exact_graph(*added.workspace,"high_degree");
  const auto repeated=stage(*added.workspace,p);
  EXPECT_EQ(repeated.state,ProposalState::ConsolidationNoChange);
  EXPECT_EQ(repeated.consolidation.already_present,p.inlier_uvs.size());
  log_stage("high_degree_repeat",repeated);

  auto empty=p;
  empty.inlier_uvs.clear();
  empty.inlier_landmark_ids.clear();
  empty.inlier_xyz_at_verification.clear();
  const auto rejected=stage(map,empty);
  EXPECT_EQ(rejected.state,ProposalState::ConsolidationRejectedGeometry);
  EXPECT_FALSE(rejected.workspace);
  log_stage("empty_verified_batch",rejected);
}

TEST(RevisitConsolidation, StagingTimingSamples)
{
  for (const int n : {6,135}) {
    const auto map=scene(n,72);
    const auto p=proposal(map);
    for (int repeat=0;repeat<36;++repeat) {
      const auto begin=std::chrono::steady_clock::now();
      const auto result=stage(map,p);
      const double total=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
      ASSERT_EQ(result.state,ProposalState::ConsolidationStaged);
      const auto & d=result.consolidation;
      std::cout << "A41_TIME," << n << ',' << d.candidates << ',' << d.inserted << ','
                << d.workspace_ms << ',' << d.candidates_ms << ',' << d.rebuild_ms << ',' << total << '\n';
    }
  }
}

parameters adaptive_parameters()
{
  auto par = params();
  par.Adaptive_revisit_shadow_enabled = true;
  par.CL_odo_sigma_kf_att = .0001;
  par.CL_odo_sigma_kf_xy = par.CL_odo_sigma_kf_z = .05;
  par.CL_clo_sigma_kf_att = .00001;
  par.CL_clo_sigma_kf_xy = par.CL_clo_sigma_kf_z = .005;
  return par;
}

void add_fit(gmap_loop::LoopProposal & p)
{
  gmap_loop::VisualFit fit;
  fit.nav_to_camera.eye();
  fit.input_count = fit.ransac_count = fit.scored_count = p.inlier_landmark_ids.size();
  p.visual_fit = fit;
}

TEST(AdaptiveShadowIntegration, FeasibilityMatchesStagingAndOverlay)
{
  auto map = scene();
  auto p = proposal(map, 1, map.KeyFDATA.back().t_c2n);
  // Two distinct historical IDs claim one raw pixel; another fails geometry.
  p.inlier_uvs[0] = p.inlier_uvs[1];
  p.inlier_uvs[2].x += 60;
  add_fit(p);
  const auto before = map;
  const auto staged = stage(map, p);
  ASSERT_TRUE(staged.workspace);
  auto par = adaptive_parameters();
  auto cfg = gmap_authoritative_loop::config_from_par(par);
  const gmap_adaptive_shadow::Progress progress;
  cfg.shadow_parameters = &par;
  cfg.adaptive_progress = &progress;
  gmap_authoritative_loop::CorrectionResult result;
  result.reval = gmap_loop::RevalidationDecision::ReuseCoherent;
  gmap_authoritative_loop::assess_revalidated_visual(map,p,camera,cfg,
    map.KeyFDATA.size()-1,p.pnp_C_nav,{},result);
  ASSERT_TRUE(result.adaptive_feasibility);
  const auto & plan = *result.adaptive_feasibility;
  EXPECT_EQ(plan.inserted, staged.consolidation.inserted);
  EXPECT_EQ(plan.rejected_geometry, staged.consolidation.rejected_geometry);
  EXPECT_EQ(plan.cross_identity, staged.consolidation.cross_identity);
  EXPECT_EQ(plan.conflict_uv, staged.consolidation.conflict_uv);
  const auto & ids = staged.workspace->KeyFDATA.back().Matched_landmark_ids;
  const auto start = map.KeyFDATA.back().Matched_landmark_ids.size();
  EXPECT_EQ(plan.insertable_ids, (std::vector<LandmarkId>(ids.begin()+start, ids.end())));
  const gmap_ordinary_ba::AddedObservations added{int(map.KeyFDATA.size()-1),plan.insertable_ids};
  const auto projected = gmap_ordinary_ba::describe(map, par, [](LandmarkId){}, &added);
  const auto exact = gmap_ordinary_ba::describe(*staged.workspace,par);
  ASSERT_EQ(projected.poses.size(),exact.poses.size());
  EXPECT_EQ(projected.visibility_added,exact.visibility_added);
  EXPECT_EQ(projected.landmark_slots,exact.landmark_slots);
  for (std::size_t i=0;i<exact.poses.size();++i) {
    const auto & a=projected.poses[i];
    const auto & b=exact.poses[i];
    EXPECT_EQ(a.slot,b.slot);
    ASSERT_EQ(a.observations.size(),b.observations.size());
    for (std::size_t j=0;j<a.observations.size();++j) {
      EXPECT_EQ(a.observations[j].landmark_id,b.observations[j].landmark_id);
      EXPECT_EQ(a.observations[j].uv_index,b.observations[j].uv_index);
    }
  }
  expect_preserved(before,map,0,"adaptive_no_mutation");
}

TEST_F(ConsolidationComponent, AdaptiveRecommendationsLeaveGraphAndLocalRequestUnchanged)
{
  using gmap_adaptive_shadow::Category;
  for (const auto category : {Category::Graph,Category::Consolidation,Category::NoOp,Category::Undetermined}) {
    auto initial=scene();
    const bool significant=category == Category::Graph || category == Category::Undetermined;
    auto p=proposal(initial,1,significant ? true_closing : initial.KeyFDATA.back().t_c2n);
    if (category == Category::NoOp) {
      for (std::size_t i=0;i<p.inlier_landmark_ids.size();++i) {
        observe(initial, initial.KeyFDATA.size()-1,p.inlier_landmark_ids[i],p.inlier_uvs[i]);
      }
      gmap_visibility_graph_exact::rebuild_exact_visibility_graph(initial);
    }
    if (category != Category::Undetermined) { add_fit(p); }
    auto par=adaptive_parameters();
    auto cfg=gmap_authoritative_loop::config_from_par(par);
    const gmap_adaptive_shadow::Progress progress;
    cfg.adaptive_progress=&progress;
    cfg.shadow_parameters=&par;
    const auto result=gmap_authoritative_loop::process_proposal_on_workspace(initial,p,camera,cfg);
    ASSERT_TRUE(result.adaptive_decision);
    EXPECT_EQ(result.adaptive_decision->category,category);
    ASSERT_TRUE(result.committed);
    std::optional<GLOBAL_MAP> baseline;
    std::optional<gmap_loop::ProposalOutcome> baseline_outcome;
    for (bool enabled : {false,true}) {
      par.Adaptive_revisit_shadow_enabled=enabled;
      rclcpp::NodeOptions options;
      if (enabled) {
        options.parameter_overrides({rclcpp::Parameter("Adaptive_revisit_shadow_enabled", true)});
      }
      globalslam::Gslam node(options);
      EXPECT_EQ(node.get_parameter("Adaptive_revisit_shadow_enabled").as_bool(), enabled);
      GMAP map(par);
      map.Set_GlobalMap(initial);
      Access::prepare(node,par,p.closing_kf);
      EXPECT_EQ(map.Adaptive_progress()!=nullptr,enabled);
      Access::submit(node,p);
      Access::process_graph(node,map);
      auto outcome=Access::outcome(node);
      ASSERT_TRUE(outcome);
      EXPECT_EQ(outcome->state,ProposalState::LocalSyncPending);
      EXPECT_EQ(Access::correction_sequence(node),2u);
      if (!enabled) {
        baseline=map.Authoritative_map();
        baseline_outcome=outcome;
      } else {
        EXPECT_EQ(map.Adaptive_progress()->graph.size(),1u);
        expect_preserved(*baseline,map.Authoritative_map(),0,"adaptive_graph_route");
        EXPECT_EQ(outcome->reason,baseline_outcome->reason);
        EXPECT_EQ(outcome->match_ba_refine_ran,baseline_outcome->match_ba_refine_ran);
        EXPECT_TRUE(arma::approx_equal(outcome->delta_L,baseline_outcome->delta_L,"absdiff",0));
      }
    }
  }
}

TEST_F(ConsolidationComponent, AdaptiveProgressTracksOnlyActuallyCommittedFactors)
{
  auto seed=scene();
  const auto p=proposal(seed);
  for (bool accept : {false,true}) {
    auto par=adaptive_parameters();
    if (!accept) { par.BA_max_delta_kf_pos=1e-10; }
    globalslam::Gslam node(rclcpp::NodeOptions{});
    GMAP gmap(par);
    gmap.Set_GlobalMap(seed);
    Access::prepare(node,par,p.closing_kf);
    Access::submit(node,p);
    Access::process(node,gmap);
    auto & progress=*gmap.Adaptive_progress();
    ASSERT_EQ(progress.consolidated.size(),1u);
    auto & entry=progress.consolidated.front();
    EXPECT_EQ(entry.ids.size(),24u);
    EXPECT_TRUE(entry.executed.empty());
    EXPECT_TRUE(entry.accepted.empty());
    MapAccess::ba(gmap);
    EXPECT_EQ(entry.executed.size(),24u);
    EXPECT_EQ(entry.last_accepted,accept);
    EXPECT_EQ(entry.accepted.size(),accept ? 24u : 0u);
  }
}

TEST(AdaptiveShadowIntegration, RevalidationRefreshesPairPopulationAndScope)
{
  auto map=scene();
  auto p=proposal(map);
  add_fit(p);
  const auto dead=p.inlier_landmark_ids.front();
  const auto bad=p.inlier_landmark_ids[1];
  gmap_landmark_id::erase_landmark_at_storage_index(map,map.id_to_index.at(dead),nullptr);
  gmap_landmark_id::rebuild_id_to_index(map);
  p.inlier_uvs[1].x += 60;
  gmap_visibility_graph_exact::rebuild_exact_visibility_graph(map);
  auto par=adaptive_parameters();
  const gmap_adaptive_shadow::Progress progress;
  auto cfg=gmap_authoritative_loop::config_from_par(par);
  cfg.shadow_parameters=&par;
  cfg.adaptive_progress=&progress;
  cv::setRNGSeed(420);
  const auto result=gmap_authoritative_loop::process_proposal_on_workspace(map,p,camera,cfg);
  ASSERT_TRUE(result.committed) << result.reason;
  ASSERT_EQ(result.reval,gmap_loop::RevalidationDecision::RequireRepnp);
  ASSERT_TRUE(result.adaptive_feasibility);
  const auto & feasible=*result.adaptive_feasibility;
  EXPECT_EQ(feasible.candidates,p.inlier_uvs.size()-2);
  EXPECT_EQ(feasible.inserted,p.inlier_uvs.size()-2);
  EXPECT_EQ(std::count(feasible.insertable_ids.begin(),feasible.insertable_ids.end(),dead),0);
  EXPECT_EQ(std::count(feasible.insertable_ids.begin(),feasible.insertable_ids.end(),bad),0);
}

}  // namespace
