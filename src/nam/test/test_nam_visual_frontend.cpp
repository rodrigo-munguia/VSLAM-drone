/**
 * NAM-A3.3 Gates A/B/C — mask-aware detection, registry, VisualFrontend.
 */

#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "nam_config.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/detection_mask.hpp"
#include "visual/feature_detector.hpp"
#include "visual/visual_frontend.hpp"

using nam::FeatureManagementConfig;
using nam::OpticalFlowConfig;
using nam::visual::CameraFrame;
using nam::visual::CandidateTrackRegistry;
using nam::visual::DetectorKind;
using nam::visual::ExclusionMask;
using nam::visual::MaskCompositionConfig;
using nam::visual::MaskStatus;
using nam::visual::VisualFrontend;
using nam::visual::compose_detection_mask;
using nam::visual::detect_and_select_features;
using nam::visual::make_point_exclusion_mask;
using nam::visual::make_valid_region_mask;
using nam::visual::pixel_eligible;

#ifndef NAM_A33_ARTIFACTS_DIR
#define NAM_A33_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-3/artifacts"
#endif

namespace
{

cv::Mat textured(int w = 400, int h = 240, int seed = 7)
{
  cv::Mat img(h, w, CV_8UC1);
  cv::RNG rng(seed);
  rng.fill(img, cv::RNG::UNIFORM, 40, 200);
  for (int i = 0; i < 60; ++i) {
    cv::circle(
      img, cv::Point(rng.uniform(20, w - 20), rng.uniform(20, h - 20)),
      rng.uniform(4, 14), cv::Scalar(rng.uniform(0, 255)), -1);
  }
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0.8);
  return img;
}

CameraFrame make_frame(const cv::Mat & g, std::int64_t stamp, std::uint64_t gen = 1)
{
  CameraFrame f;
  f.gray = g;
  f.acquisition_stamp = stamp;
  f.calibration_generation = gen;
  f.optical_frame = "cam";
  return f;
}

FeatureManagementConfig fm_cfg()
{
  FeatureManagementConfig c;
  c.Feature_frontend_enable = true;
  c.Feature_target_active_tracks = 40;
  c.Feature_replenishment_threshold = 25;
  c.Feature_max_active_tracks = 60;
  c.Feature_max_new_per_frame = 40;
  return c;
}

}  // namespace

TEST(NamA33GateA, MaskCompositionAndCompliance)
{
  auto img = textured();
  auto frame = make_frame(img, 1);
  MaskCompositionConfig cfg;
  cfg.border_margin_px = 5;
  cfg.candidate_exclusion_radius_px = 10;
  cfg.mapped_exclusion_radius_px = 20;

  std::vector<cv::Point2f> cands = {{100, 100}, {200, 120}};
  ExclusionMask mapped;
  mapped.present = true;
  mapped.acquisition_stamp = 1;
  mapped.calibration_generation = 1;
  mapped.optical_frame = "cam";
  mapped.mask = make_point_exclusion_mask(
    img.cols, img.rows, {cv::Point2f(300, 80)}, 25);

  ExclusionMask target;
  target.present = true;
  target.acquisition_stamp = 1;
  target.calibration_generation = 1;
  target.optical_frame = "cam";
  target.mask = cv::Mat(img.rows, img.cols, CV_8UC1, cv::Scalar(255));
  cv::rectangle(target.mask, cv::Rect(50, 50, 80, 60), cv::Scalar(0), cv::FILLED);

  auto composed = compose_detection_mask(frame, cands, mapped, target, cfg);
  ASSERT_EQ(composed.status, MaskStatus::Ok);
  EXPECT_GT(composed.diagnostics.eligible_area_fraction, 0.0);
  EXPECT_GT(composed.diagnostics.target_excluded_fraction, 0.0);
  EXPECT_GT(composed.diagnostics.mapped_excluded_fraction, 0.0);

  auto det = detect_and_select_features(
    img, composed.eligibility, cands, fm_cfg(), DetectorKind::Gftt);
  EXPECT_EQ(det.status, nam::visual::DetectionStatus::Ok);
  for (const auto & f : det.features) {
    EXPECT_TRUE(pixel_eligible(composed.eligibility, f.u, f.v));
    // Not inside target rect
    EXPECT_FALSE(f.u >= 50 && f.u < 130 && f.v >= 50 && f.v < 110);
  }

  std::ofstream csv(std::string(NAM_A33_ARTIFACTS_DIR) + "/mask_composition.csv");
  csv << "fixture,candidate,mapped,target,eligible,prohibited\n";
  csv << "combined,1,1,1," << composed.diagnostics.eligible_area_fraction << ",0\n";
}

TEST(NamA33GateA, FullyExcludedAndInvalidMask)
{
  auto img = textured();
  auto frame = make_frame(img, 5);
  MaskCompositionConfig cfg;

  ExclusionMask target;
  target.present = true;
  target.acquisition_stamp = 5;
  target.calibration_generation = 1;
  target.optical_frame = "cam";
  target.mask = cv::Mat(img.rows, img.cols, CV_8UC1, cv::Scalar(0));  // full exclude

  auto composed = compose_detection_mask(frame, {}, {}, target, cfg);
  ASSERT_EQ(composed.status, MaskStatus::Ok);
  EXPECT_NEAR(composed.diagnostics.eligible_area_fraction, 0.0, 1e-9);
  auto det = detect_and_select_features(
    img, composed.eligibility, {}, fm_cfg(), DetectorKind::Gftt);
  EXPECT_TRUE(
    det.status == nam::visual::DetectionStatus::NoEligibleArea ||
    det.features.empty());

  // Invalid dimensions → suspend
  ExclusionMask bad = target;
  bad.mask = cv::Mat(10, 10, CV_8UC1, cv::Scalar(255));
  auto badc = compose_detection_mask(frame, {}, {}, bad, cfg);
  EXPECT_EQ(badc.status, MaskStatus::InvalidDimensions);

  // Stamp mismatch
  ExclusionMask stale = target;
  stale.mask = cv::Mat(img.rows, img.cols, CV_8UC1, cv::Scalar(255));
  stale.acquisition_stamp = 99;
  auto stalec = compose_detection_mask(frame, {}, {}, stale, cfg);
  EXPECT_EQ(stalec.status, MaskStatus::TimestampIncompatible);
}

TEST(NamA33GateA, MinimumDistanceAndCapacity)
{
  auto img = textured();
  auto mask = make_valid_region_mask(img.cols, img.rows, 5);
  FeatureManagementConfig c = fm_cfg();
  c.Feature_min_distance_px = 15;
  c.Feature_max_new_per_frame = 5;
  auto det = detect_and_select_features(img, mask, {}, c, DetectorKind::Gftt);
  ASSERT_LE(det.features.size(), 5u);
  for (std::size_t i = 0; i < det.features.size(); ++i) {
    for (std::size_t j = i + 1; j < det.features.size(); ++j) {
      const double d = std::hypot(
        det.features[i].u - det.features[j].u,
        det.features[i].v - det.features[j].v);
      EXPECT_GE(d, 15.0 - 1e-3);
    }
  }
}

TEST(NamA33GateA, DetectorComparison)
{
  auto img = textured(400, 240, 11);
  auto mask = make_valid_region_mask(img.cols, img.rows, 5);
  FeatureManagementConfig c = fm_cfg();
  c.Feature_max_new_per_frame = 50;
  auto gftt = detect_and_select_features(img, mask, {}, c, DetectorKind::Gftt);
  auto fast = detect_and_select_features(img, mask, {}, c, DetectorKind::Fast);
  std::ofstream csv(std::string(NAM_A33_ARTIFACTS_DIR) + "/detector_compare.csv");
  csv << "detector,admitted,detect_ms,select_ms\n";
  csv << "GFTT," << gftt.features.size() << ','
      << (gftt.diagnostics.detection_time_s * 1e3) << ','
      << (gftt.diagnostics.selection_time_s * 1e3) << '\n';
  csv << "FAST," << fast.features.size() << ','
      << (fast.diagnostics.detection_time_s * 1e3) << ','
      << (fast.diagnostics.selection_time_s * 1e3) << '\n';
  EXPECT_GT(gftt.features.size(), 0u);
  // Prefer GFTT as production default; FAST is comparison only.
}

TEST(NamA33GateB, RegistryLifecycleAndHistory)
{
  CandidateTrackRegistry reg(fm_cfg());
  auto img = textured();
  auto mask = make_valid_region_mask(img.cols, img.rows, 5);
  auto det = detect_and_select_features(img, mask, {}, fm_cfg(), DetectorKind::Gftt);
  auto ids = reg.admit_detections(det.features, 1000, 1, "cam");
  ASSERT_FALSE(ids.empty());
  EXPECT_EQ(reg.find(ids[0])->state, nam::visual::CandidateTrackState::NewlyDetected);
  EXPECT_EQ(reg.find(ids[0])->history.size(), 1u);
  const auto id0 = ids[0];

  reg.promote_new_tracks();
  EXPECT_EQ(reg.find(id0)->state, nam::visual::CandidateTrackState::ActiveCandidate);

  // Simulate successful OF update
  nam::visual::TrackingBatchResult batch;
  batch.status = nam::visual::TrackingBatchStatus::Ok;
  for (nam::visual::TrackId id : ids) {
    nam::visual::FeatureTrackingResult f;
    f.id = id;
    f.u_prev = reg.find(id)->u;
    f.v_prev = reg.find(id)->v;
    f.u_curr = f.u_prev + 0.5;
    f.v_curr = f.v_prev - 0.25;
    f.forward_status = true;
    f.reason = nam::visual::TrackingRejectionReason::Accepted;
    batch.features.push_back(f);
  }
  reg.apply_tracking_results(batch, 2000, 1);
  EXPECT_EQ(reg.find(id0)->successful_observations, 2u);
  EXPECT_EQ(reg.find(id0)->history.size(), 2u);
  EXPECT_EQ(reg.find(id0)->history.front().acquisition_stamp, 1000u);
  EXPECT_EQ(reg.find(id0)->history.back().acquisition_stamp, 2000u);

  // Fail one track
  nam::visual::TrackingBatchResult fail;
  fail.status = nam::visual::TrackingBatchStatus::Ok;
  nam::visual::FeatureTrackingResult fr;
  fr.id = id0;
  fr.reason = nam::visual::TrackingRejectionReason::ForwardTrackingFailed;
  fail.features.push_back(fr);
  reg.apply_tracking_results(fail, 3000, 1);
  EXPECT_EQ(reg.find(id0), nullptr);

  // No ID reuse
  auto ids2 = reg.admit_detections(det.features, 4000, 1, "cam");
  for (auto id : ids2) {
    EXPECT_NE(id, id0);
  }

  // History capacity
  FeatureManagementConfig small = fm_cfg();
  small.Feature_history_max_observations = 3;
  CandidateTrackRegistry reg2(small);
  auto id_h = reg2.admit_detections({{100, 100, 1.f}}, 1, 1, "cam")[0];
  reg2.promote_new_tracks();
  for (int i = 2; i <= 10; ++i) {
    nam::visual::TrackingBatchResult b;
    b.status = nam::visual::TrackingBatchStatus::Ok;
    nam::visual::FeatureTrackingResult f;
    f.id = id_h;
    f.u_prev = 100;
    f.v_prev = 100;
    f.u_curr = 100 + i;
    f.v_curr = 100;
    f.forward_status = true;
    f.reason = nam::visual::TrackingRejectionReason::Accepted;
    b.features.push_back(f);
    reg2.apply_tracking_results(b, static_cast<nam::Timestamp>(i), 1);
  }
  ASSERT_NE(reg2.find(id_h), nullptr);
  EXPECT_LE(reg2.find(id_h)->history.size(), 3u);
  EXPECT_EQ(reg2.find(id_h)->history.front().acquisition_stamp, 1u);
}

TEST(NamA33GateB, CalibrationReset)
{
  CandidateTrackRegistry reg(fm_cfg());
  reg.admit_detections({{50, 50, 1.f}}, 1, 1, "cam");
  EXPECT_EQ(reg.active_count(), 1u);
  reg.retire_incompatible(2, "cam");
  EXPECT_EQ(reg.active_count(), 0u);
}

TEST(NamA33GateC, VisualFrontendContinuous)
{
  FeatureManagementConfig fm = fm_cfg();
  VisualFrontend fe(OpticalFlowConfig{}, fm);
  auto img0 = textured(400, 240, 21);
  auto img1 = img0.clone();
  cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, 1.0, 0, 1, -0.5);
  cv::warpAffine(img0, img1, M, img0.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

  auto f0 = make_frame(img0, 1'000'000);
  auto f1 = make_frame(img1, 2'000'000);

  auto r0 = fe.process_frame(nullptr, f0);
  EXPECT_TRUE(
    r0.status == nam::visual::FrontendStatus::FirstFrameSeeded ||
    r0.status == nam::visual::FrontendStatus::Ok);
  EXPECT_GT(r0.diagnostics.newly_detected, 0u);
  EXPECT_EQ(r0.diagnostics.prohibited_admissions, 0u);

  auto r1 = fe.process_frame(&f0, f1);
  EXPECT_EQ(r1.status, nam::visual::FrontendStatus::Ok);
  EXPECT_EQ(r1.diagnostics.prohibited_admissions, 0u);
  EXPECT_GT(fe.registry().active_count(), 0u);

  cv::Mat ov = fe.render_frontend_overlay(f1, r1, true, false);
  ASSERT_FALSE(ov.empty());
  cv::imwrite(std::string(NAM_A33_ARTIFACTS_DIR) + "/frontend_overlay.png", ov);
}

TEST(NamA33GateC, MappedSaturationNoOverride)
{
  FeatureManagementConfig fm = fm_cfg();
  fm.Feature_target_active_tracks = 100;
  fm.Feature_replenishment_threshold = 80;
  VisualFrontend fe(OpticalFlowConfig{}, fm);
  auto img = textured();
  auto frame = make_frame(img, 1);

  ExclusionMask mapped;
  mapped.present = true;
  mapped.acquisition_stamp = 1;
  mapped.calibration_generation = 1;
  mapped.optical_frame = "cam";
  // Exclude almost everything except a thin band.
  mapped.mask = cv::Mat(img.rows, img.cols, CV_8UC1, cv::Scalar(0));
  mapped.mask(cv::Rect(180, 100, 40, 40)).setTo(255);

  auto r = fe.process_frame(nullptr, frame, mapped, {});
  EXPECT_EQ(r.diagnostics.prohibited_admissions, 0u);
  // Population may stay well below target.
  EXPECT_LT(fe.registry().active_count(), 100u);
  for (const auto * t : fe.registry().active_tracks()) {
    EXPECT_TRUE(pixel_eligible(r.masks.eligibility, t->u, t->v));
  }
}

TEST(NamA33GateC, ConfigKeysPresent)
{
  std::ifstream in(
    "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/src/nam/config/nam_params.yaml");
  ASSERT_TRUE(in.good());
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_TRUE(nam::nam_params_yaml_contains_required_keys(text));
  EXPECT_TRUE(FeatureManagementConfig{}.is_valid());
}
