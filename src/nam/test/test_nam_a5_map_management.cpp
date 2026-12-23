/**
 * NAM-A5 — bounded map management: removal ranking, grouped replacement
 * transaction, management table, soft motion priority, node-level mapping.
 */

#include "landmark_init_orchestrator.hpp"
#include "map_management.hpp"
#include "nam_config.hpp"
#include "nam_node.hpp"
#include "navigation_filter.hpp"
#include "quaternion_math.hpp"
#include "visual/detection_mask.hpp"
#include "visual/feature_detector.hpp"
#include "visual/image_motion.hpp"
#include "visual_measurements.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace nam;  // NOLINT
using nam::visual::CandidateTrackRegistry;
using nam::visual::ExclusionMask;
using nam::visual::ImageMotionEstimate;
using nam::visual::MappedLandmarkProjection;
using nam::visual::MappedProjectionBatch;
using nam::visual::MappedVisibility;

namespace
{

constexpr Timestamp kSec = 1000000000LL;
constexpr Timestamp kNow = 100 * kSec;

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

NavigationState nav_at(const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(quat_identity());
  s.set_position_world(p);
  return s;
}

// Old enough to be replaceable, last tracked just now, never corrected.
LandmarkUtilitySnapshot snap(LandmarkId id, LandmarkVisibilityStatus vis, bool tracked)
{
  LandmarkUtilitySnapshot s;
  s.id = id;
  s.rec.id = id;
  s.rec.init_stamp = kNow - 50 * kSec;
  s.rec.last_correction_stamp = s.rec.init_stamp;
  s.rec.last_track_stamp = kNow;
  s.rec.successful_observations = 10;
  s.rec.visibility = vis;
  s.rec.currently_tracked = tracked;
  return s;
}

LandmarkUtilitySnapshot established(LandmarkId id)
{
  auto s = snap(id, LandmarkVisibilityStatus::Inside, true);
  s.rec.last_correction_stamp = kNow;
  return s;
}

MappedLandmarkProjection projection(
  LandmarkId id, MappedVisibility vis, double u = 200.0, double v = 120.0)
{
  MappedLandmarkProjection p;
  p.landmark_id = id;
  p.visibility = vis;
  p.u = u;
  p.v = v;
  return p;
}

// Filter with n_existing landmarks (ids 1..n) and candidates seen from two
// poses, ready to triangulate at stamp t1. With expired_birth the candidates
// also carry an older birth observation whose pose is no longer stored.
struct ReplacementFixture
{
  static constexpr std::size_t kMax = 6;

  explicit ReplacementFixture(
    std::size_t n_existing, std::size_t n_candidates = 3, bool expired_birth = false)
  : camera(make_default_slam_payload_camera_model()),
    filter(MotionModelConfig{}, AccelerationNoiseConfig{}, kMax),
    table(kMax)
  {
    init_cfg.Landmark_init_enable = true;
    init_cfg.triangulation.min_baseline_m = 0.1;
    init_cfg.triangulation.min_parallax_rad = 0.01;

    const NavigationState nav0 = nav_at(v3(0.0, 0.0, 8.0));
    const NavigationState nav1 = nav_at(v3(0.5, 0.0, 8.0));
    add_pose(t0, 0, nav0);
    add_pose(t1, 1, nav1);
    EXPECT_TRUE(filter.initialize(nav1, arma::eye(kNavStateDim, kNavStateDim) * 0.02));

    for (std::size_t i = 0; i < n_existing; ++i) {
      const auto id = static_cast<LandmarkId>(i + 1);
      EXPECT_EQ(
        filter.augment_landmark(
          id, v3(0.3 * static_cast<double>(i), 1.0, 0.5),
          arma::zeros(filter.augmented_state().n_elem, 3), arma::eye(3, 3) * 0.1)
        .status,
        LandmarkAugmentStatus::Accepted);
      table.upsert_on_birth(id, t1 - 50 * kSec);
      table.note_track_success(id, t1 - 10 * kSec);
      table.note_out_of_view(id);
    }
    next_id = static_cast<LandmarkId>(n_existing + 1);

    std::vector<visual::DetectedFeature> det;
    visual::TrackingBatchResult batch;
    for (std::size_t i = 0; i < n_candidates; ++i) {
      const auto m = v3(0.8 * static_cast<double>(i) - 0.5, -0.6, 0.0);
      LandmarkProjection p0;
      LandmarkProjection p1;
      EXPECT_TRUE(project_landmark(nav0, m, camera, p0));
      EXPECT_TRUE(project_landmark(nav1, m, camera, p1));
      visual::DetectedFeature d;
      d.u = p0.pixel(0);
      d.v = p0.pixel(1);
      det.push_back(d);
      visual::FeatureTrackingResult r;
      r.u_prev = d.u;
      r.v_prev = d.v;
      r.u_curr = p1.pixel(0);
      r.v_curr = p1.pixel(1);
      r.reason = visual::TrackingRejectionReason::Accepted;
      batch.features.push_back(r);
    }
    const auto ids = registry.admit_detections(
      det, expired_birth ? t0 - 10 * kSec : t0, camera.generation, camera.optical_frame);
    EXPECT_EQ(ids.size(), n_candidates);
    registry.promote_new_tracks();
    for (std::size_t i = 0; i < ids.size(); ++i) {
      batch.features[i].id = ids[i];
    }
    if (expired_birth) {
      visual::TrackingBatchResult at_t0 = batch;
      for (auto & f : at_t0.features) {
        f.u_curr = f.u_prev;
        f.v_curr = f.v_prev;
      }
      registry.apply_tracking_results(at_t0, t0, camera.generation);
    }
    registry.apply_tracking_results(batch, t1, camera.generation);
  }

  void add_pose(Timestamp stamp, std::uint64_t seq, const NavigationState & nav)
  {
    CameraPoseRecord r;
    r.acquisition_stamp = stamp;
    r.frame_sequence = seq;
    r.calibration_generation = camera.generation;
    EXPECT_TRUE(compute_camera_pose(nav, camera, r.pose));
    r.P_RR = arma::eye<arma::mat>(13, 13) * 0.01;
    r.has_P_RR = true;
    EXPECT_TRUE(poses.insert(r));
  }

  // Tracked and corrected now: a hovering camera's map.
  void establish(LandmarkId id)
  {
    for (int k = 0; k < 5; ++k) {
      table.note_track_success(id, t1);
    }
    table.note_correction_accept(id, t1);
  }

  std::size_t run(bool with_management = true)
  {
    MapManagementContext ctx{mgmt_cfg, table, diag, nullptr, {}};
    return run_autonomous_landmark_initialization(
      filter, registry, poses, camera, t1, init_cfg, next_id, init_diag, nullptr,
      with_management ? &ctx : nullptr);
  }

  Timestamp t0 = 100 * kSec;
  Timestamp t1 = 100 * kSec + kSec / 10;
  CameraModelConfig camera;
  NavigationFilter filter;
  LandmarkManagementTable table;
  CandidateTrackRegistry registry;
  CameraPoseHistory poses;
  LandmarkInitializationConfig init_cfg;
  MapManagementConfig mgmt_cfg;
  MapManagementDiagnostics diag;
  LandmarkInitDiagnostics init_diag;
  LandmarkId next_id = 1;
};

cv::Mat textured(int w, int h, int seed, int blobs)
{
  cv::Mat img(h, w, CV_8UC1);
  cv::RNG rng(seed);
  rng.fill(img, cv::RNG::UNIFORM, 90, 130);
  for (int i = 0; i < blobs; ++i) {
    cv::circle(
      img, cv::Point(rng.uniform(0, w), rng.uniform(0, h)),
      rng.uniform(4, 12), cv::Scalar(rng.uniform(0, 255)), -1);
  }
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0.8);
  return img;
}

FeatureManagementConfig detector_cfg()
{
  FeatureManagementConfig c;
  c.Feature_frontend_enable = true;
  c.Feature_target_active_tracks = 20;
  c.Feature_replenishment_threshold = 15;
  c.Feature_max_active_tracks = 20;
  c.Feature_max_new_per_frame = 20;
  return c;
}

}  // namespace

// --- Ranking -------------------------------------------------------------

TEST(NamA5Selection, LexicographicTierOrder)
{
  MapManagementConfig cfg;
  cfg.Max_replacements_per_frame = 10;

  auto invalid = snap(16, LandmarkVisibilityStatus::Invalid, false);
  auto lost = snap(15, LandmarkVisibilityStatus::Inside, false);
  lost.rec.consec_track_fail_when_expected_visible = 8;
  auto old_oov = snap(14, LandmarkVisibilityStatus::Outside, false);
  old_oov.rec.last_track_stamp = kNow - 10 * kSec;
  auto weak = snap(13, LandmarkVisibilityStatus::Inside, true);
  weak.rec.consec_correction_rejects = 8;
  auto recent_oov = snap(12, LandmarkVisibilityStatus::Behind, false);
  auto keep = established(11);

  std::vector<LandmarkUtilitySnapshot> in = {keep, recent_oov, weak, old_oov, lost, invalid};
  std::vector<LandmarkRemovalReason> reasons;
  const std::vector<LandmarkId> expected = {16, 15, 14, 13, 12};
  EXPECT_EQ(select_landmarks_for_removal(in, 6, cfg, kNow, &reasons), expected);
  EXPECT_EQ(
    reasons,
    (std::vector<LandmarkRemovalReason>{
      LandmarkRemovalReason::InvalidGeometry,
      LandmarkRemovalReason::PersistentlyLostVisible,
      LandmarkRemovalReason::OldOutOfView,
      LandmarkRemovalReason::PersistentlyWeak,
      LandmarkRemovalReason::CapacityReplacement}));

  // Input order must not matter.
  std::reverse(in.begin(), in.end());
  EXPECT_EQ(select_landmarks_for_removal(in, 6, cfg, kNow), expected);
}

TEST(NamA5Selection, TieBreaksAndLimits)
{
  MapManagementConfig cfg;
  cfg.Max_replacements_per_frame = 2;
  std::vector<LandmarkUtilitySnapshot> in;
  for (LandmarkId id : {5, 3, 4}) {
    in.push_back(snap(id, LandmarkVisibilityStatus::Outside, false));
    in.back().rec.last_track_stamp = kNow - 10 * kSec;
  }
  in[2].rec.last_track_stamp -= kSec;  // id 4 unseen the longest

  EXPECT_EQ(
    select_landmarks_for_removal(in, 3, cfg, kNow), (std::vector<LandmarkId>{4, 3}));
  EXPECT_EQ(select_landmarks_for_removal(in, 1, cfg, kNow), (std::vector<LandmarkId>{4}));
  EXPECT_TRUE(select_landmarks_for_removal(in, 0, cfg, kNow).empty());
  cfg.Map_management_enable = false;
  EXPECT_TRUE(select_landmarks_for_removal(in, 3, cfg, kNow).empty());
}

TEST(NamA5Selection, HoverAndYoungLandmarksProtected)
{
  const MapManagementConfig cfg;
  auto young = snap(2, LandmarkVisibilityStatus::Outside, false);
  young.rec.init_stamp = kNow - kSec / 2;
  EXPECT_TRUE(landmark_is_protected(young, cfg, kNow));

  // Established landmarks stay protected even when about to leave the image.
  auto exiting = established(3);
  exiting.rec.visibility = LandmarkVisibilityStatus::NearBoundary;
  exiting.expected_exit_s = 0.1;

  EXPECT_TRUE(
    select_landmarks_for_removal({established(1), young, exiting}, 3, cfg, kNow).empty());
}

// --- Table ---------------------------------------------------------------

TEST(NamA5Table, BoundedAndSynced)
{
  LandmarkManagementTable t(3);
  EXPECT_FALSE(t.upsert_on_birth(0, kNow));
  for (LandmarkId id = 1; id <= 3; ++id) {
    EXPECT_TRUE(t.upsert_on_birth(id, kNow));
  }
  EXPECT_FALSE(t.upsert_on_birth(4, kNow));
  EXPECT_EQ(t.size(), 3u);

  t.sync({2, 7, 8, 9}, kNow);
  EXPECT_LE(t.size(), 3u);
  EXPECT_NE(t.find(2), nullptr);
  EXPECT_EQ(t.find(1), nullptr);

  t.retain_only({2});
  EXPECT_EQ(t.ids(), (std::vector<LandmarkId>{2}));
  EXPECT_TRUE(t.erase(2));
  EXPECT_FALSE(t.erase(2));
}

TEST(NamA5Table, CountersResetOnSuccess)
{
  LandmarkManagementTable t(2);
  t.upsert_on_birth(1, kNow);
  t.note_track_fail_expected_visible(1);
  t.note_track_fail_expected_visible(1);
  EXPECT_EQ(t.find(1)->consec_track_fail_when_expected_visible, 2u);
  t.note_track_success(1, kNow + 1);
  EXPECT_EQ(t.find(1)->consec_track_fail_when_expected_visible, 0u);
  EXPECT_TRUE(t.find(1)->currently_tracked);
  t.note_correction_reject(1);
  EXPECT_EQ(t.find(1)->consec_correction_rejects, 1u);
  t.note_correction_accept(1, kNow + 2);
  EXPECT_EQ(t.find(1)->consec_correction_rejects, 0u);
  EXPECT_EQ(t.find(1)->last_correction_stamp, kNow + 2);
  t.note_out_of_view(1);
  EXPECT_FALSE(t.find(1)->currently_tracked);
}

TEST(NamA5Table, FrontendUpdateClassifiesVisibility)
{
  const auto cam = make_default_slam_payload_camera_model();
  LandmarkManagementTable t(8);
  MappedProjectionBatch batch;
  const std::vector<MappedVisibility> vis = {
    MappedVisibility::ValidInsideImage, MappedVisibility::ValidOutsideImage,
    MappedVisibility::BehindCamera, MappedVisibility::InvalidDistortionDomain,
    MappedVisibility::Nonfinite};
  for (std::size_t i = 0; i < vis.size(); ++i) {
    const auto id = static_cast<LandmarkId>(i + 1);
    t.upsert_on_birth(id, kNow - kSec);
    batch.projections.push_back(projection(id, vis[i]));
  }
  // Id 6 is inside but hidden by the target exclusion mask.
  t.upsert_on_birth(6, kNow - kSec);
  batch.projections.push_back(
    projection(6, MappedVisibility::ValidInsideImage, 60.0, 60.0));
  ExclusionMask target;
  target.present = true;
  target.mask = cv::Mat(
    cam.intrinsics.height, cam.intrinsics.width, CV_8UC1, cv::Scalar(255));
  cv::rectangle(target.mask, cv::Rect(40, 40, 40, 40), cv::Scalar(0), cv::FILLED);

  update_landmark_management_from_frontend(
    t, batch, ImageMotionEstimate{}, CandidateTrackRegistry{}, target, cam.intrinsics,
    MapManagementConfig{}, kNow);

  EXPECT_EQ(t.find(1)->visibility, LandmarkVisibilityStatus::Inside);
  EXPECT_EQ(t.find(1)->consec_track_fail_when_expected_visible, 1u);
  EXPECT_EQ(t.find(2)->visibility, LandmarkVisibilityStatus::Outside);
  EXPECT_EQ(t.find(3)->visibility, LandmarkVisibilityStatus::Behind);
  EXPECT_EQ(t.find(4)->visibility, LandmarkVisibilityStatus::Outside);
  EXPECT_EQ(t.find(5)->visibility, LandmarkVisibilityStatus::Invalid);
  for (LandmarkId id = 2; id <= 6; ++id) {
    EXPECT_EQ(t.find(id)->consec_track_fail_when_expected_visible, 0u) << id;
  }
  EXPECT_EQ(t.find(6)->visibility, LandmarkVisibilityStatus::Unknown);
}

// Regression: the projection step used to report every failed projection as
// InvalidGeometry, which would make ordinary out-of-view landmarks look broken.
TEST(NamA5Table, BehindCameraIsNotInvalidGeometry)
{
  const auto cam = make_default_slam_payload_camera_model();
  CameraPriorResult prior;
  prior.status = CameraPriorStatus::Ok;
  prior.nav = nav_at(v3(0.0, 0.0, 8.0));
  const auto batch =
    visual::project_mapped_landmarks(prior, cam, {1}, {v3(0.0, 0.0, 20.0)});
  ASSERT_EQ(batch.projections.size(), 1u);
  EXPECT_NE(batch.projections[0].visibility, MappedVisibility::InvalidGeometry);
  EXPECT_NE(batch.projections[0].visibility, MappedVisibility::ValidInsideImage);
}

// --- Replacement transaction ---------------------------------------------

TEST(NamA5Replacement, FullMapReplacedAsOneTransaction)
{
  ReplacementFixture f(ReplacementFixture::kMax);
  f.establish(1);
  f.establish(2);
  const auto nav_before = f.filter.state();
  const arma::mat P_nav_before = f.filter.covariance();

  EXPECT_EQ(f.run(), 3u);

  EXPECT_EQ(f.filter.landmark_count(), ReplacementFixture::kMax);
  EXPECT_EQ(f.table.size(), ReplacementFixture::kMax);
  EXPECT_EQ(f.diag.removals, 3u);
  EXPECT_EQ(f.diag.births_after_replace, 3u);
  EXPECT_EQ(f.diag.capacity_deferred, 0u);
  EXPECT_EQ(f.diag.transaction_failures, 0u);
  EXPECT_EQ(
    f.diag.removals_by_reason[static_cast<std::size_t>(
      LandmarkRemovalReason::OldOutOfView)], 3u);
  EXPECT_TRUE(f.filter.landmark_position(1).has_value());
  EXPECT_TRUE(f.filter.landmark_position(2).has_value());
  for (LandmarkId id : {3, 4, 5}) {
    EXPECT_FALSE(f.filter.landmark_position(id).has_value()) << id;
    EXPECT_EQ(f.table.find(id), nullptr) << id;
  }
  for (LandmarkId id : {7, 8, 9}) {
    EXPECT_TRUE(f.filter.landmark_position(id).has_value()) << id;
    EXPECT_NE(f.table.find(id), nullptr) << id;
    EXPECT_NE(f.registry.find_mapped_by_landmark(id), nullptr) << id;
  }
  EXPECT_EQ(f.registry.active_mapped_count(), 3u);

  // The navigation marginal is untouched by replacement.
  EXPECT_LT(arma::abs(f.filter.state().x - nav_before.x).max(), 1e-12);
  EXPECT_LT(arma::abs(f.filter.covariance() - P_nav_before).max(), 1e-12);
}

TEST(NamA5Replacement, HoverMapIsKeptAndBirthsDeferred)
{
  ReplacementFixture f(ReplacementFixture::kMax);
  for (LandmarkId id = 1; id <= ReplacementFixture::kMax; ++id) {
    f.establish(id);
  }
  EXPECT_EQ(f.run(), 0u);
  EXPECT_EQ(f.diag.removals, 0u);
  EXPECT_EQ(f.diag.capacity_deferred, 3u);
  EXPECT_EQ(f.diag.protected_skips, ReplacementFixture::kMax);
  EXPECT_EQ(f.next_id, ReplacementFixture::kMax + 1);
  for (LandmarkId id = 1; id <= ReplacementFixture::kMax; ++id) {
    EXPECT_TRUE(f.filter.landmark_position(id).has_value());
  }
}

TEST(NamA5Replacement, BirthsShrinkToFreeableSlots)
{
  // One free slot plus one replaceable landmark for three births.
  ReplacementFixture f(ReplacementFixture::kMax - 1);
  for (LandmarkId id = 1; id < ReplacementFixture::kMax - 1; ++id) {
    f.establish(id);
  }
  EXPECT_EQ(f.run(), 2u);
  EXPECT_EQ(f.filter.landmark_count(), ReplacementFixture::kMax);
  EXPECT_EQ(f.diag.removals, 1u);
  EXPECT_EQ(f.diag.capacity_deferred, 1u);
  EXPECT_EQ(f.next_id, ReplacementFixture::kMax + 2);
}

TEST(NamA5Replacement, DisabledKeepsA4CapacityBlock)
{
  for (const bool pass_context : {false, true}) {
    ReplacementFixture f(ReplacementFixture::kMax);
    f.mgmt_cfg.Map_management_enable = false;
    EXPECT_EQ(f.run(pass_context), 0u);
    EXPECT_EQ(f.init_diag.attempts, 0u);
    EXPECT_EQ(f.init_diag.capacity_blocks, 1u);
    EXPECT_EQ(f.filter.landmark_count(), ReplacementFixture::kMax);
    EXPECT_EQ(f.diag.removals, 0u);
  }
}

TEST(NamA5Replacement, NoBirthWithoutMappedTrackRoom)
{
  ReplacementFixture f(ReplacementFixture::kMax);
  FeatureManagementConfig fm = f.registry.config();
  fm.Feature_max_mapped_tracks = 2;
  f.registry.set_config(fm);
  EXPECT_EQ(f.run(), 2u);
  EXPECT_EQ(f.diag.removals, 2u);
  EXPECT_EQ(f.registry.active_mapped_count(), 2u);
}

// Regression: long-lived tracks outlast the pose history. They used to fail on
// every frame and, being oldest, exhausted the bounded attempts.
TEST(NamA5Replacement, TrackOlderThanPoseHistoryStillInitializes)
{
  ReplacementFixture f(ReplacementFixture::kMax, 3, true);
  EXPECT_EQ(f.run(), 3u);
  EXPECT_EQ(f.init_diag.rejected_other, 0u);
  EXPECT_EQ(f.filter.landmark_count(), ReplacementFixture::kMax);
}

// --- Soft image motion ---------------------------------------------------

TEST(NamA5Motion, EstimateFromTracks)
{
  std::vector<cv::Point2f> prev = {{10, 10}, {50, 20}, {90, 60}, {120, 80}};
  std::vector<cv::Point2f> curr = prev;
  for (auto & p : curr) {
    p.x -= 4.0f;
  }
  curr[3] = {500, 500};
  const std::vector<uchar> status = {1, 1, 1, 0};
  const auto m = visual::estimate_image_motion_from_tracks(prev, curr, status, 0.04);
  ASSERT_TRUE(m.valid);
  EXPECT_NEAR(m.mean_du, -100.0, 1e-3);
  EXPECT_NEAR(m.mean_dv, 0.0, 1e-3);
  EXPECT_EQ(m.sample_count, 3.0);
  EXPECT_FALSE(visual::estimate_image_motion_from_tracks(prev, curr, status, 0.0).valid);
  EXPECT_FALSE(visual::estimate_image_motion_from_tracks(prev, curr, {1}, 0.04).valid);
}

TEST(NamA5Motion, CellPrioritiesLeftwardVsRightward)
{
  ImageMotionEstimate m;
  m.valid = true;
  m.sample_count = 10;
  std::vector<float> left;
  std::vector<float> right;
  m.mean_du = -100.0;
  visual::compute_motion_cell_priorities(3, 5, 400, 240, m, left);
  m.mean_du = 100.0;
  visual::compute_motion_cell_priorities(3, 5, 400, 240, m, right);
  ASSERT_EQ(left.size(), 15u);
  ASSERT_EQ(right.size(), 15u);
  for (int r = 0; r < 3; ++r) {
    // Leftward flow exposes the right edge, rightward flow the left edge.
    for (int c = 1; c < 5; ++c) {
      EXPECT_GT(left[r * 5 + c], left[r * 5 + c - 1]);
      EXPECT_LT(right[r * 5 + c], right[r * 5 + c - 1]);
    }
  }
  for (const float p : left) {
    EXPECT_GE(p, 0.0f);
    EXPECT_LE(p, 1.0f);
  }

  std::vector<float> none;
  visual::compute_motion_cell_priorities(3, 5, 400, 240, ImageMotionEstimate{}, none);
  EXPECT_EQ(none, std::vector<float>(15, 0.5f));
}

TEST(NamA5Detector, PrioritiesBiasButNeverViolateMask)
{
  const cv::Mat img = textured(400, 240, 7, 250);
  cv::Mat eligibility(240, 400, CV_8UC1, cv::Scalar(255));
  // Prohibit part of the most favored (right) side.
  cv::rectangle(eligibility, cv::Rect(330, 0, 70, 120), cv::Scalar(0), cv::FILLED);

  ImageMotionEstimate m;
  m.valid = true;
  m.sample_count = 10;
  const auto cfg = detector_cfg();
  const auto detect = [&](double du) {
      m.mean_du = du;
      std::vector<float> prio;
      visual::compute_motion_cell_priorities(
        cfg.Feature_grid_rows, cfg.Feature_grid_columns, img.cols, img.rows, m, prio);
      return visual::detect_and_select_features(
        img, eligibility, {}, cfg, visual::DetectorKind::Gftt, &prio);
    };
  const auto stats = [](const visual::FeatureDetectionResult & r) {
      int right = 0;
      std::vector<bool> column(5, false);
      for (const auto & f : r.features) {
        right += f.u >= 200.0 ? 1 : 0;
        column[std::min(4, static_cast<int>(f.u / 80.0))] = true;
      }
      return std::make_pair(right, std::count(column.begin(), column.end(), true));
    };

  const auto leftward = detect(-100.0);
  const auto rightward = detect(100.0);
  for (const auto * r : {&leftward, &rightward}) {
    ASSERT_EQ(r->status, visual::DetectionStatus::Ok);
    ASSERT_GE(r->features.size(), 15u);
    for (const auto & f : r->features) {
      EXPECT_TRUE(visual::pixel_eligible(eligibility, f.u, f.v));
    }
    EXPECT_GE(stats(*r).second, 4);  // still spread over the image
  }
  EXPECT_GT(stats(leftward).first, stats(rightward).first);
}

TEST(NamA5Detector, UnusablePrioritiesKeepExistingSelection)
{
  const cv::Mat img = textured(400, 240, 7, 250);
  const cv::Mat eligibility(240, 400, CV_8UC1, cv::Scalar(255));
  const auto cfg = detector_cfg();
  const auto base = visual::detect_and_select_features(
    img, eligibility, {}, cfg, visual::DetectorKind::Gftt);
  std::vector<float> nan_prio(15, 0.5f);
  nan_prio[3] = std::numeric_limits<float>::quiet_NaN();
  for (const auto & prio : {std::vector<float>{}, std::vector<float>(4, 1.0f), nan_prio}) {
    const auto r = visual::detect_and_select_features(
      img, eligibility, {}, cfg, visual::DetectorKind::Gftt, &prio);
    ASSERT_EQ(r.features.size(), base.features.size());
    for (std::size_t i = 0; i < r.features.size(); ++i) {
      EXPECT_EQ(r.features[i].u, base.features[i].u);
      EXPECT_EQ(r.features[i].v, base.features[i].v);
    }
  }
}

// --- Configuration -------------------------------------------------------

TEST(NamA5Config, DefaultsOffAndInvalidRejected)
{
  const NamConfig c;
  EXPECT_FALSE(c.map_management.Map_management_enable);
  EXPECT_FALSE(c.map_management.Motion_priority_enable);
  EXPECT_TRUE(c.map_management.is_valid());

  const auto rejected = [](auto && mutate) {
      MapManagementFileConfig m;
      mutate(m);
      return !m.is_valid();
    };
  using M = MapManagementFileConfig;
  EXPECT_TRUE(rejected([](M & m) {m.Map_visibility_horizon_s = -0.1;}));
  EXPECT_TRUE(rejected([](M & m) {m.Map_track_fail_tolerance = 0;}));
  EXPECT_TRUE(rejected([](M & m) {m.Map_recent_observe_retain_s = -1.0;}));
  EXPECT_TRUE(rejected([](M & m) {m.Map_max_replacements_per_frame = -1;}));
  EXPECT_TRUE(rejected([](M & m) {m.Map_min_replacement_lifetime_s = std::nan("");}));
}

// --- Node: translating camera over textured ground -----------------------

namespace
{

struct MappingRun
{
  std::size_t max_count = 0;
  bool table_matches_map = true;
  std::size_t frames_tracked_late = 0;  // last quarter, >= 1 active mapped track
  std::size_t frames_late = 0;
  double max_landmark_x = -1e9;
  std::uint64_t births = 0;
  MapManagementDiagnostics diag;
  std::size_t table_capacity = 0;
  std::size_t descriptor_capacity = 0;
  bool motion_seen = false;
};

constexpr int kNodeMaxLandmarks = 12;

MappingRun run_node_mapping(
  bool management, const std::string & overlay = "nam_sim_params_a5_mapping.yaml",
  const std::string & birth_log = "")
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  const std::string dir = NAM_SOURCE_CONFIG_DIR;
  const std::string flag = management ? "true" : "false";
  rclcpp::NodeOptions opt;
  opt.arguments({
    "--ros-args", "--params-file", dir + "/nam_params.yaml",
    "--params-file", dir + "/" + overlay,
    "-p", "Altitude_source:=point_stamped",
    "-p", "Max_landmarks:=" + std::to_string(kNodeMaxLandmarks),
    "-p", "Map_management_enable:=" + flag,
    "-p", "Motion_priority_enable:=" + flag,
    "-p", "Landmark_init_birth_log:='" + birth_log + "'"});
  auto node = std::make_shared<NamNode>(opt);

  sensor_msgs::msg::CameraInfo info;
  info.width = 400;
  info.height = 240;
  info.distortion_model = "plumb_bob";
  info.header.frame_id = "payload_camera_optical";
  info.k = {200, 0, 199.5, 0, 200, 119.5, 0, 0, 1};
  info.d = {0, 0, 0, 0, 0};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {200, 0, 199.5, 0, 0, 200, 119.5, 0, 0, 0, 1, 0};
  node->handle_camera_info(info);
  const CameraModelConfig cam = node->calibration_lifecycle().calibration;

  // Ground plane z = 0 covering x in [-20, 80], y in [-20, 20] at 5 cm/px.
  const cv::Mat ground = textured(2000, 800, 11, 5000);
  constexpr double kAltitude = 10.0;
  constexpr double kSpeed = 4.0;
  constexpr double kDt = 0.02;
  constexpr int kStart = 75;
  constexpr int kSteps = 575;
  const auto x_at = [](double t) {return kSpeed * std::max(0.0, t - kDt * kStart);};

  MappingRun out;
  out.table_capacity = node->landmark_management_table().capacity();
  out.descriptor_capacity = node->visual_frontend().descriptor_store().capacity();
  for (int i = 0; i <= kSteps; ++i) {
    const Timestamp ns = static_cast<Timestamp>(i) * 20000000LL;
    const double t = kDt * i;
    const auto stamp = [&](auto & header, Timestamp s, const char * frame) {
        header.stamp.sec = static_cast<std::int32_t>(s / kSec);
        header.stamp.nanosec = static_cast<std::uint32_t>(s % kSec);
        header.frame_id = frame;
      };
    sensor_msgs::msg::Imu imu;
    stamp(imu.header, ns, "base_link");
    imu.orientation.w = 1.0;
    node->handle_imu(imu);
    geometry_msgs::msg::PointStamped p;
    stamp(p.header, ns, "odom");
    p.point.x = x_at(t);
    node->handle_position_xy(p);
    p.point.x = 0.0;
    p.point.z = kAltitude;
    node->handle_altitude_point(p);

    if (i == kStart) {
      (void)node->request_activation_for_test();
    }
    if (i <= kStart || i % 2 != 0) {
      continue;
    }

    std::vector<cv::Point2f> tex;
    std::vector<cv::Point2f> px;
    for (const auto & o : {cv::Point2d(-3, -2), cv::Point2d(3, -2), cv::Point2d(3, 2),
        cv::Point2d(-3, 2)})
    {
      LandmarkProjection proj;
      EXPECT_TRUE(
        project_landmark(
          nav_at(v3(x_at(t), 0.0, kAltitude)), v3(x_at(t) + o.x, o.y, 0.0), cam, proj));
      tex.emplace_back((x_at(t) + o.x + 20.0) * 20.0, (o.y + 20.0) * 20.0);
      px.emplace_back(proj.pixel(0), proj.pixel(1));
    }
    cv::Mat view;
    cv::warpPerspective(
      ground, view, cv::getPerspectiveTransform(tex, px), cv::Size(400, 240));
    sensor_msgs::msg::Image img;
    stamp(img.header, ns + 1, "payload_camera_optical");
    img.height = 240;
    img.width = 400;
    img.encoding = "mono8";
    img.step = 400;
    img.data.assign(view.datastart, view.dataend);
    node->handle_image(img);

    const auto & filter = node->lifecycle().processor().filter();
    out.max_count = std::max(out.max_count, filter.landmark_count());
    if (management) {
      out.table_matches_map &=
        node->landmark_management_table().size() == filter.landmark_count();
    }
    out.motion_seen |= node->last_frontend_result().image_motion.valid;
    if (i > kSteps * 3 / 4) {
      ++out.frames_late;
      out.frames_tracked_late +=
        node->visual_frontend().registry().active_mapped_count() > 0 ? 1 : 0;
    }
  }
  EXPECT_EQ(node->lifecycle().phase(), LifecyclePhase::Initialized);
  const auto & filter = node->lifecycle().processor().filter();
  for (const auto & slot : filter.landmark_slots()) {
    out.max_landmark_x =
      std::max(out.max_landmark_x, (*filter.landmark_position(slot.id))(0));
    // Landmark ids are issued in birth order.
    out.births = std::max<std::uint64_t>(out.births, slot.id);
  }
  out.diag = node->map_management_diagnostics();
  return out;
}

}  // namespace

TEST(NamA5Node, ContinuousMappingBeyondCapacity)
{
  const MappingRun a5 = run_node_mapping(true);
  EXPECT_EQ(a5.table_capacity, static_cast<std::size_t>(kNodeMaxLandmarks));
  EXPECT_EQ(a5.descriptor_capacity, static_cast<std::size_t>(kNodeMaxLandmarks));
  EXPECT_EQ(a5.max_count, static_cast<std::size_t>(kNodeMaxLandmarks));
  EXPECT_TRUE(a5.table_matches_map);
  EXPECT_TRUE(a5.motion_seen);
  EXPECT_GT(a5.diag.removals, static_cast<std::uint64_t>(kNodeMaxLandmarks));
  EXPECT_EQ(a5.diag.transaction_failures, 0u);
  EXPECT_GT(a5.births, static_cast<std::uint64_t>(2 * kNodeMaxLandmarks));
  // The vehicle ends at x = 40 m; the map must have followed it.
  EXPECT_GT(a5.max_landmark_x, 30.0);
  ASSERT_GT(a5.frames_late, 0u);
  // NAM-QA-BASELINE: progressive + correspondence gates reduce late birth density
  // vs the pre-baseline A5 fixture; still require strong late mapped tracking.
  EXPECT_GT(a5.frames_tracked_late, a5.frames_late * 3 / 4);

  // Same flight with management off reproduces the A4 starvation.
  const MappingRun a4 = run_node_mapping(false);
  EXPECT_EQ(a4.max_count, static_cast<std::size_t>(kNodeMaxLandmarks));
  EXPECT_EQ(a4.diag.removals, 0u);
  EXPECT_LT(a4.max_landmark_x, 20.0);
  EXPECT_EQ(a4.frames_tracked_late, 0u);
}

// NAM-QA-A1: with every visual correction off, the progressive profile still
// maps along the flight, and each logged birth passed the filter gates.
TEST(NamQaA1Node, InitOnlyProfileCreatesFilteredBirths)
{
  const std::string log = ::testing::TempDir() + "nam_qa_a1_births.csv";
  std::remove(log.c_str());
  const MappingRun run =
    run_node_mapping(true, "nam_sim_params_qa_init_only.yaml", log);
  EXPECT_TRUE(run.table_matches_map);
  EXPECT_GT(run.births, static_cast<std::uint64_t>(kNodeMaxLandmarks));
  EXPECT_GT(run.max_landmark_x, 30.0);

  std::ifstream in(log);
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  EXPECT_EQ(
    line,
    "stamp_ns,track_id,lm_id,mx,my,mz,rho_f,alpha_f,valid_count,parallax_raw,"
    "depth_cur,reproj_rmse,v_h_mps,tilt_rate_radps,"
    "stamp_anchor_ns,u_anchor,v_anchor,u_curr,v_curr");
  std::size_t rows = 0;
  std::size_t settled = 0;
  while (std::getline(in, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    for (std::string cell; std::getline(ss, cell, ',');) {
      v.push_back(std::stod(cell));
    }
    ASSERT_EQ(v.size(), 19u) << line;
    EXPECT_GE(v[7], 0.045);
    EXPECT_GE(v[8], 3.0);
    // Ground plane at z = 0. The flight starts with a velocity step, so the
    // estimated baseline (hence depth) is only meaningful once that settled.
    if (v[0] > 1.5e9 + 1.5e9) {
      EXPECT_NEAR(v[5], 0.0, 1.0) << line;
      ++settled;
    }
    ++rows;
  }
  EXPECT_GE(rows, run.births);
  EXPECT_GT(settled, 0u);
}
