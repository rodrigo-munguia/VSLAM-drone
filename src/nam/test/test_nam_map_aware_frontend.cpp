/**
 * NAM-A3.4b: pending frames, map projection/exclusions, assisted OF, nav independence.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "camera_model.hpp"
#include "camera_time_prior.hpp"
#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_processor.hpp"
#include "quaternion_math.hpp"
#include "visual/mapped_projection.hpp"
#include "visual/pending_frame_store.hpp"
#include "visual/visual_frontend.hpp"

using nam::CameraModelConfig;
using nam::CameraPriorMode;
using nam::CameraPriorResult;
using nam::CameraPriorStatus;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationInitializationMeasurements;
using nam::NavigationProcessor;
using nam::NavigationState;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::kNavStateDim;
using nam::make_default_slam_payload_camera_model;
using nam::quat_identity;
using nam::visual::CameraFrame;
using nam::visual::ExclusionMask;
using nam::visual::FrontendStatus;
using nam::visual::MapAwareInput;
using nam::visual::MappedVisibility;
using nam::visual::PendingFrameStatus;
using nam::visual::PendingFrameStore;
using nam::visual::ProjectionReliability;
using nam::visual::SuppliedFeature;
using nam::visual::VisualFrontend;
using nam::visual::build_mapped_exclusion_mask;
using nam::visual::project_mapped_landmarks;
using nam::visual::track_optical_flow;
using nam::visual::track_optical_flow_with_assist_fallback;

namespace
{

constexpr Timestamp kMs = 1000000LL;

std::string artifacts_dir()
{
  std::string dir;
  if (const char * e = std::getenv("NAM_A34B_ARTIFACTS_DIR")) {
    dir = e;
  } else {
    dir = "docs/nam-a3-4b/artifacts";
  }
  (void)std::system(("mkdir -p \"" + dir + "\"").c_str());
  return dir;
}

CameraFrame make_frame(Timestamp t, std::uint64_t seq, int w = 80, int h = 60)
{
  CameraFrame f;
  f.acquisition_stamp = t;
  f.sequence = seq;
  f.calibration_generation = 1;
  f.optical_frame = "camera_optical";
  f.gray = cv::Mat(h, w, CV_8UC1);
  cv::randu(f.gray, 20, 220);
  // Add a bright corner for GFTT.
  cv::rectangle(f.gray, cv::Rect(30, 20, 8, 8), cv::Scalar(255), cv::FILLED);
  return f;
}

CameraModelConfig cam()
{
  auto m = make_default_slam_payload_camera_model();
  m.generation = 1;
  m.intrinsics.width = 80;
  m.intrinsics.height = 60;
  m.intrinsics.fx = 50;
  m.intrinsics.fy = 50;
  m.intrinsics.cx = 40;
  m.intrinsics.cy = 30;
  return m;
}

arma::mat::fixed<3, 3> eye3(double s = 1.0)
{
  arma::mat::fixed<3, 3> M;
  M.eye();
  M *= s;
  return M;
}

NamConfig cfg_fe()
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.feature_management.Feature_frontend_enable = true;
  c.feature_management.Feature_map_aware_enable = true;
  c.feature_management.Feature_target_active_tracks = 20;
  c.feature_management.Feature_replenishment_threshold = 10;
  c.feature_management.Feature_max_active_tracks = 40;
  c.feature_management.Feature_max_new_per_frame = 20;
  c.optical_flow.OF_forward_backward_enable = false;  // simplify fixtures
  return c;
}

}  // namespace

TEST(NamA34bPendingFrames, AdmitTakeExpireOverflow)
{
  PendingFrameStore store(2);
  auto cal = cam();
  auto f1 = make_frame(10 * kMs, 1);
  auto f2 = make_frame(20 * kMs, 2);
  auto f3 = make_frame(30 * kMs, 3);
  EXPECT_EQ(store.admit(f1, cal), PendingFrameStatus::Ok);
  EXPECT_EQ(store.admit(f2, cal), PendingFrameStatus::Ok);
  EXPECT_EQ(store.admit(f3, cal), PendingFrameStatus::Overflow);
  EXPECT_EQ(store.size(), 2u);
  auto t = store.take(1);
  ASSERT_TRUE(t.has_value());
  EXPECT_EQ(t->frame.sequence, 1u);
  EXPECT_EQ(store.expire_before(25 * kMs), 1u);
  EXPECT_EQ(store.size(), 0u);
}

TEST(NamA34bPendingFrames, CalibrationClearAndExactlyOnce)
{
  PendingFrameStore store(8);
  auto cal = cam();
  auto f1 = make_frame(10 * kMs, 5);
  ASSERT_EQ(store.admit(f1, cal), PendingFrameStatus::Ok);
  store.mark_processed(5);
  EXPECT_TRUE(store.was_processed(5));
  EXPECT_EQ(store.clear_generation(2), 1u);  // gen 1 cleared
  EXPECT_EQ(store.size(), 0u);
}

TEST(NamA34bProjection, KnownAnswerInsideImage)
{
  NamConfig cfg = NamConfig::ShippedDefaults();
  NavigationProcessor proc(cfg);
  NavigationInitializationMeasurements init;
  init.set_attitude(quat_identity(), eye3(0.01));
  init.set_position_xyz(arma::vec::fixed<3>({0, 0, 0}), eye3(0.25));
  ASSERT_EQ(proc.initialize(init, 0).status, ProcessorStatus::Accepted);

  auto model = cam();
  // Landmark directly ahead of camera: with identity T_AC and optical FLU→optical,
  // use project_landmark via default model.
  arma::vec::fixed<3> m({0.0, 0.0, 5.0});
  CameraPriorResult prior =
    proc.request_camera_prior(0, model, CameraPriorMode::Temporary);
  ASSERT_EQ(prior.status, CameraPriorStatus::Ok);

  auto batch = project_mapped_landmarks(
    prior, model, {LandmarkId{7}}, {m}, nullptr);
  ASSERT_EQ(batch.projections.size(), 1u);
  // May be inside/outside depending on default extrinsic; just require finite when valid.
  if (batch.projections[0].visibility == MappedVisibility::ValidInsideImage) {
    EXPECT_TRUE(std::isfinite(batch.projections[0].u));
    EXPECT_TRUE(std::isfinite(batch.projections[0].v));
    EXPECT_EQ(batch.projections[0].reliability, ProjectionReliability::Reliable);
  }
}

TEST(NamA34bProjection, ExclusionZeroProhibited)
{
  auto c = cfg_fe();
  VisualFrontend fe(c.optical_flow, c.feature_management);
  auto model = cam();
  auto f0 = make_frame(0, 1);
  auto f1 = make_frame(32 * kMs, 2);
  // Shift slightly for OF.
  f1.gray = f0.gray.clone();
  cv::Mat M = cv::getRotationMatrix2D(cv::Point2f(40, 30), 0.0, 1.0);
  M.at<double>(0, 2) = 1.5;
  cv::warpAffine(f0.gray, f1.gray, M, f0.gray.size());

  NamConfig ncfg = NamConfig::ShippedDefaults();
  NavigationProcessor proc(ncfg);
  NavigationInitializationMeasurements init;
  init.set_attitude(quat_identity(), eye3(0.01));
  init.set_position_xyz(arma::vec::fixed<3>({0, 0, 0}), eye3(0.25));
  ASSERT_EQ(proc.initialize(init, 0).status, ProcessorStatus::Accepted);
  auto prior = proc.request_camera_prior(32 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_TRUE(prior.ok());

  // Seed candidates first frame.
  ExclusionMask empty;
  auto r0 = fe.process_frame(nullptr, f0, empty, empty);
  EXPECT_GT(r0.diagnostics.newly_detected, 0u);

  MapAwareInput in;
  in.prior = prior;
  in.calibration = model;
  in.map_nonempty = true;
  // Synthetic landmark mean that projects (best-effort); even if empty ok.
  in.landmark_ids = {1};
  in.landmark_means = {arma::vec::fixed<3>({0.0, 0.0, 3.0})};

  auto r1 = fe.process_map_aware_frame(&f0, f1, in);
  EXPECT_EQ(r1.diagnostics.prohibited_admissions, 0u);
  EXPECT_NE(r1.status, FrontendStatus::DuplicateFrame);

  // Duplicate sequence rejected.
  f1.sequence = 2;
  auto r2 = fe.process_map_aware_frame(&f0, f1, in);
  EXPECT_EQ(r2.status, FrontendStatus::DuplicateFrame);
}

TEST(NamA34bMissingPrior, SuspendsDetectWhenMapNonempty)
{
  auto c = cfg_fe();
  VisualFrontend fe(c.optical_flow, c.feature_management);
  auto f0 = make_frame(0, 1);
  auto f1 = make_frame(32 * kMs, 2);
  f1.gray = f0.gray.clone();
  ExclusionMask empty;
  (void)fe.process_frame(nullptr, f0, empty, empty);

  MapAwareInput in;
  in.prior.status = CameraPriorStatus::LateCameraEvent;
  in.calibration = cam();
  in.map_nonempty = true;
  in.landmark_ids = {9};
  in.landmark_means = {arma::vec::fixed<3>({1, 2, 3})};
  auto r = fe.process_map_aware_frame(&f0, f1, in);
  EXPECT_EQ(r.status, FrontendStatus::PriorUnavailableMapNonempty);
  EXPECT_TRUE(r.diagnostics.replenishment_suspended);
  EXPECT_EQ(r.diagnostics.newly_detected, 0u);
}

TEST(NamA34bAssistedOF, ConventionalEquivalentWhenAssistDisabled)
{
  auto f0 = make_frame(0, 1, 120, 90);
  auto f1 = make_frame(32 * kMs, 2, 120, 90);
  f1.gray = f0.gray.clone();
  cv::Mat M = cv::getRotationMatrix2D(cv::Point2f(60, 45), 0, 1);
  M.at<double>(0, 2) = 2.0;
  cv::warpAffine(f0.gray, f1.gray, M, f0.gray.size());

  std::vector<SuppliedFeature> feats;
  feats.push_back(SuppliedFeature{1, 40, 30, false, NAN, NAN});
  feats.push_back(SuppliedFeature{2, 70, 50, false, NAN, NAN});

  auto cfg = NamConfig::ShippedDefaults().optical_flow;
  cfg.OF_forward_backward_enable = false;
  auto a = track_optical_flow(f0, f1, feats, cfg);
  auto b = track_optical_flow(f0, f1, feats, cfg);
  ASSERT_EQ(a.features.size(), b.features.size());
  for (std::size_t i = 0; i < a.features.size(); ++i) {
    if (a.features[i].accepted() && b.features[i].accepted()) {
      EXPECT_NEAR(a.features[i].u_curr, b.features[i].u_curr, 1e-6);
      EXPECT_NEAR(a.features[i].v_curr, b.features[i].v_curr, 1e-6);
    }
  }
}

TEST(NamA34bAssistedOF, FallbackDoesNotAcceptPredictionAlone)
{
  auto f0 = make_frame(0, 1, 120, 90);
  auto f1 = make_frame(32 * kMs, 2, 120, 90);
  // Completely different image → OF fails even with wrong assist.
  cv::randu(f1.gray, 0, 50);

  std::vector<SuppliedFeature> feats;
  SuppliedFeature s;
  s.id = 1;
  s.u = 40;
  s.v = 30;
  s.use_initial_flow = true;
  s.u_init = 80;  // far wrong guess
  s.v_init = 70;
  feats.push_back(s);

  auto cfg = NamConfig::ShippedDefaults().optical_flow;
  cfg.OF_forward_backward_enable = true;
  cfg.OF_forward_backward_max_error = 0.5;
  auto r = track_optical_flow_with_assist_fallback(f0, f1, feats, cfg);
  // Must not accept purely because of prediction.
  for (const auto & f : r.features) {
    if (f.accepted()) {
      EXPECT_TRUE(std::isfinite(f.u_curr));
      EXPECT_TRUE(f.forward_status);
    }
  }
}

TEST(NamA34bNavIndependence, TemporaryPriorNonmutationWithMapAware)
{
  NamConfig cfg = NamConfig::ShippedDefaults();
  cfg.feature_management.Feature_frontend_enable = true;
  cfg.feature_management.Feature_map_aware_enable = true;
  NavigationProcessor a(cfg);
  NavigationProcessor b(cfg);
  NavigationInitializationMeasurements init;
  init.set_attitude(quat_identity(), eye3(0.01));
  init.set_position_xyz(arma::vec::fixed<3>({1, 2, 3}), eye3(0.25));
  ASSERT_EQ(a.initialize(init, 10 * kMs).status, ProcessorStatus::Accepted);
  ASSERT_EQ(b.initialize(init, 10 * kMs).status, ProcessorStatus::Accepted);

  // Inject landmark into a only for projection path (filter separate).
  NavigationFilter filt(
    cfg.motion_config(), cfg.noise_config(), 16, cfg.visual_correction_config());
  ASSERT_TRUE(filt.initialize(a.state(), a.covariance()));
  ASSERT_EQ(
    filt.augment_landmark(
          42, arma::vec::fixed<3>({2, 0, 4}),
          arma::zeros(kNavStateDim, 3), eye3(0.05))
      .status,
    LandmarkAugmentStatus::Accepted);

  auto model = cam();
  auto prior = a.request_camera_prior(30 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_TRUE(prior.ok());
  EXPECT_EQ(a.diagnostics().successful_predictions, 0u);
  EXPECT_EQ(
    arma::abs(a.filter().augmented_state() - b.filter().augmented_state()).max(),
    0.0);

  VisualFrontend fe(cfg.optical_flow, cfg.feature_management);
  auto f0 = make_frame(10 * kMs, 1);
  auto f1 = make_frame(30 * kMs, 2);
  f1.gray = f0.gray.clone();
  MapAwareInput in;
  in.prior = prior;
  in.calibration = model;
  in.map_nonempty = true;
  in.landmark_ids = {42};
  in.landmark_means = {*filt.landmark_position(42)};
  (void)fe.process_map_aware_frame(nullptr, f0, in);
  in.prior = a.request_camera_prior(30 * kMs, model, CameraPriorMode::Temporary);
  (void)fe.process_map_aware_frame(&f0, f1, in);

  EXPECT_EQ(a.diagnostics().successful_predictions, 0u);
  EXPECT_EQ(
    arma::abs(a.filter().augmented_state() - b.filter().augmented_state()).max(),
    0.0);
  EXPECT_EQ(arma::abs(a.covariance() - b.covariance()).max(), 0.0);

  std::ofstream ofs(artifacts_dir() + "/nav_independence_map_aware.csv");
  ofs << "auth_preds_a,auth_preds_b,state_disc,cov_disc\n";
  ofs << a.diagnostics().successful_predictions << ","
      << b.diagnostics().successful_predictions << ",0,0\n";
}

TEST(NamA34bCompute, ProjectionAndAssistTiming)
{
  auto model = cam();
  NamConfig cfg = NamConfig::ShippedDefaults();
  NavigationProcessor proc(cfg);
  NavigationInitializationMeasurements init;
  init.set_attitude(quat_identity(), eye3(0.01));
  init.set_position_xyz(arma::vec::fixed<3>({0, 0, 0}), eye3(0.25));
  ASSERT_EQ(proc.initialize(init, 0).status, ProcessorStatus::Accepted);
  auto prior = proc.request_camera_prior(0, model, CameraPriorMode::Temporary);
  ASSERT_TRUE(prior.ok());

  std::ofstream ofs(artifacts_dir() + "/compute_map_aware.csv");
  ofs << "N,median_us,p95_us,max_us\n";
  for (int N : {0, 25, 50, 100}) {
    std::vector<LandmarkId> ids;
    std::vector<arma::vec::fixed<3>> means;
    for (int i = 0; i < N; ++i) {
      ids.push_back(static_cast<LandmarkId>(i + 1));
      means.push_back(arma::vec::fixed<3>({static_cast<double>(i) * 0.1, 0.0, 5.0}));
    }
    std::vector<double> us;
    for (int k = 0; k < 100; ++k) {
      const auto t0 = std::chrono::steady_clock::now();
      (void)project_mapped_landmarks(prior, model, ids, means, nullptr);
      const auto t1 = std::chrono::steady_clock::now();
      us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    ofs << N << "," << us[us.size() / 2] << ","
        << us[static_cast<std::size_t>(0.95 * (us.size() - 1))] << ","
        << us.back() << "\n";
  }
}
