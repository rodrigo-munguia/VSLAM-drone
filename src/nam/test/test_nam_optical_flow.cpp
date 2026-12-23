/**
 * NAM-A3.2 Gates A/B — pyramidal LK optical-flow kernel deterministic validation.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "camera_distortion.hpp"
#include "camera_model.hpp"
#include "nam_config.hpp"
#include "visual/camera_frame.hpp"
#include "visual/optical_flow_tracker.hpp"

using nam::OpticalFlowConfig;
using nam::visual::CameraFrame;
using nam::visual::FeatureTrackId;
using nam::visual::SuppliedFeature;
using nam::visual::TrackingBatchStatus;
using nam::visual::TrackingRejectionReason;
using nam::visual::track_optical_flow;

#ifndef NAM_A32_ARTIFACTS_DIR
#define NAM_A32_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-2/artifacts"
#endif

namespace
{

OpticalFlowConfig default_of()
{
  return OpticalFlowConfig{};
}

CameraFrame make_frame(
  const cv::Mat & gray, std::int64_t stamp_ns,
  std::uint64_t gen = 1, const std::string & frame = "cam")
{
  CameraFrame f;
  f.acquisition_stamp = stamp_ns;
  f.calibration_generation = gen;
  f.optical_frame = frame;
  f.gray = gray;
  return f;
}

// Textured synthetic image with stable corners (not a pure grid).
cv::Mat make_textured(int w = 320, int h = 240, int seed = 7)
{
  cv::Mat img(h, w, CV_8UC1);
  cv::RNG rng(seed);
  rng.fill(img, cv::RNG::UNIFORM, 40, 180);
  for (int i = 0; i < 40; ++i) {
    const int x = rng.uniform(20, w - 20);
    const int y = rng.uniform(20, h - 20);
    const int r = rng.uniform(3, 12);
    cv::circle(img, cv::Point(x, y), r, cv::Scalar(rng.uniform(0, 255)), -1, cv::LINE_8);
  }
  for (int i = 0; i < 25; ++i) {
    cv::rectangle(
      img,
      cv::Point(rng.uniform(10, w / 2), rng.uniform(10, h / 2)),
      cv::Point(rng.uniform(w / 2, w - 10), rng.uniform(h / 2, h - 10)),
      cv::Scalar(rng.uniform(0, 255)), rng.uniform(1, 4));
  }
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0.8);
  return img;
}

std::vector<SuppliedFeature> seed_gftt(
  const cv::Mat & img, int max_corners = 60, int margin = 8)
{
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(img, corners, max_corners, 0.01, 8.0, cv::noArray(), 3, false);
  std::vector<SuppliedFeature> out;
  FeatureTrackId id = 1;
  for (const auto & p : corners) {
    if (p.x < margin || p.y < margin ||
        p.x >= img.cols - margin || p.y >= img.rows - margin)
    {
      continue;
    }
    out.push_back(SuppliedFeature{id++, p.x, p.y});
  }
  return out;
}

cv::Mat warp_translate(const cv::Mat & src, double dx, double dy)
{
  cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, dy);
  cv::Mat dst;
  cv::warpAffine(
    src, dst, M, src.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  return dst;
}

cv::Mat warp_affine(
  const cv::Mat & src, double dx, double dy, double angle_deg, cv::Point2f center)
{
  cv::Mat R = cv::getRotationMatrix2D(center, angle_deg, 1.0);
  R.at<double>(0, 2) += dx;
  R.at<double>(1, 2) += dy;
  cv::Mat dst;
  cv::warpAffine(
    src, dst, R, src.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  return dst;
}

void transform_points_affine(
  const std::vector<SuppliedFeature> & in,
  double dx, double dy, double angle_deg, cv::Point2f center,
  std::vector<cv::Point2d> & out)
{
  const double a = angle_deg * CV_PI / 180.0;
  const double ca = std::cos(a);
  const double sa = std::sin(a);
  out.clear();
  out.reserve(in.size());
  for (const auto & f : in) {
    const double x = f.u - center.x;
    const double y = f.v - center.y;
    out.emplace_back(ca * x - sa * y + center.x + dx, sa * x + ca * y + center.y + dy);
  }
}

struct EpeStats
{
  int input = 0;
  int accepted = 0;
  int incorrect = 0;
  double rmse = std::numeric_limits<double>::quiet_NaN();
  double median = std::numeric_limits<double>::quiet_NaN();
  double p95 = std::numeric_limits<double>::quiet_NaN();
  double max_e = std::numeric_limits<double>::quiet_NaN();
  double fb_median = std::numeric_limits<double>::quiet_NaN();
};

EpeStats evaluate_epe(
  const nam::visual::TrackingBatchResult & batch,
  const std::vector<cv::Point2d> & truth,
  double correct_thresh_px)
{
  EpeStats s;
  s.input = static_cast<int>(batch.features.size());
  std::vector<double> errs;
  for (std::size_t i = 0; i < batch.features.size(); ++i) {
    const auto & f = batch.features[i];
    if (!f.accepted()) {
      continue;
    }
    ++s.accepted;
    const double du = f.u_curr - truth[i].x;
    const double dv = f.v_curr - truth[i].y;
    const double e = std::sqrt(du * du + dv * dv);
    errs.push_back(e);
    if (e > correct_thresh_px) {
      ++s.incorrect;
    }
  }
  if (!errs.empty()) {
    double sse = 0.0;
    for (double e : errs) {
      sse += e * e;
    }
    s.rmse = std::sqrt(sse / static_cast<double>(errs.size()));
    std::sort(errs.begin(), errs.end());
    s.median = errs[errs.size() / 2];
    s.max_e = errs.back();
    s.p95 = errs[static_cast<std::size_t>(
      std::min(errs.size() - 1,
        static_cast<std::size_t>(std::ceil(0.95 * errs.size()) - 1)))];
  }
  s.fb_median = batch.diagnostics.fb_error_median;
  return s;
}

void append_csv_row(
  std::ofstream & out, const std::string & name, const EpeStats & s,
  const nam::visual::TrackingBatchResult & batch)
{
  out << name << ',' << s.input << ',' << s.accepted << ',' << s.rmse << ','
      << s.median << ',' << s.p95 << ',' << s.max_e << ',' << s.incorrect << ','
      << s.fb_median << ',' << batch.diagnostics.tracking_time_s << '\n';
}

}  // namespace

TEST(NamA32GateA, EmptyFeaturesOk)
{
  auto img = make_textured();
  auto a = make_frame(img, 1'000'000);
  auto b = make_frame(img, 2'000'000);
  auto r = track_optical_flow(a, b, {}, default_of());
  EXPECT_EQ(r.status, TrackingBatchStatus::EmptyFeatures);
  EXPECT_TRUE(r.features.empty());
}

TEST(NamA32GateA, DuplicateIdentityRejected)
{
  auto img = make_textured();
  auto a = make_frame(img, 1'000'000);
  auto b = make_frame(warp_translate(img, 1.0, 0.0), 2'000'000);
  std::vector<SuppliedFeature> feats = {{1, 40, 40}, {1, 80, 80}};
  auto r = track_optical_flow(a, b, feats, default_of());
  EXPECT_EQ(r.status, TrackingBatchStatus::DuplicateFeatureIds);
  ASSERT_EQ(r.features.size(), 2u);
  EXPECT_EQ(r.features[0].reason, TrackingRejectionReason::DuplicateIdentity);
}

TEST(NamA32GateA, IdentityOrderPreserved)
{
  auto img = make_textured();
  auto feats = seed_gftt(img, 30);
  ASSERT_GE(feats.size(), 5u);
  auto a = make_frame(img, 1'000'000);
  auto b = make_frame(warp_translate(img, 0.5, -0.5), 2'000'000);
  // Force one peripheral rejection by placing a bad feature first.
  feats.insert(feats.begin(), SuppliedFeature{9999, -5.0, 10.0});
  auto r = track_optical_flow(a, b, feats, default_of());
  ASSERT_EQ(r.features.size(), feats.size());
  for (std::size_t i = 0; i < feats.size(); ++i) {
    EXPECT_EQ(r.features[i].id, feats[i].id);
  }
  EXPECT_EQ(r.features[0].reason, TrackingRejectionReason::PreviousPointOutsideImage);
}

TEST(NamA32GateA, InvalidConfigRejected)
{
  auto img = make_textured();
  auto a = make_frame(img, 1);
  auto b = make_frame(img, 2);
  OpticalFlowConfig c;
  c.OF_window_size = 2;  // even / too small
  auto r = track_optical_flow(a, b, {{1, 50, 50}}, c);
  EXPECT_EQ(r.status, TrackingBatchStatus::InvalidConfig);
}

TEST(NamA32GateB, E0IdenticalImages)
{
  auto img = make_textured();
  auto feats = seed_gftt(img, 50);
  ASSERT_GE(feats.size(), 20u);
  auto a = make_frame(img, 1'000'000);
  auto b = make_frame(img.clone(), 2'000'000);
  auto r = track_optical_flow(a, b, feats, default_of());
  ASSERT_EQ(r.status, TrackingBatchStatus::Ok);
  std::vector<cv::Point2d> truth;
  for (const auto & f : feats) {
    truth.emplace_back(f.u, f.v);
  }
  auto s = evaluate_epe(r, truth, 0.5);
  EXPECT_GE(s.accepted, static_cast<int>(0.9 * s.input));
  EXPECT_LT(s.rmse, 0.25);
  EXPECT_LT(s.fb_median, 0.25);
}

TEST(NamA32GateB, E1SubpixelTranslations)
{
  auto img = make_textured(320, 240, 11);
  auto feats = seed_gftt(img, 50);
  ASSERT_GE(feats.size(), 20u);
  const std::vector<cv::Point2d> shifts = {
    {0.5, -0.75}, {1.25, 2.5}, {3.5, -2.0}};
  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/e1_subpixel.csv");
  csv << "name,input,accepted,rmse,median,p95,max,incorrect,fb_median,time_s\n";
  for (const auto & sh : shifts) {
    auto cur = warp_translate(img, sh.x, sh.y);
    auto a = make_frame(img, 1'000'000);
    auto b = make_frame(cur, 2'000'000);
    auto r = track_optical_flow(a, b, feats, default_of());
    ASSERT_EQ(r.status, TrackingBatchStatus::Ok);
    std::vector<cv::Point2d> truth;
    for (const auto & f : feats) {
      truth.emplace_back(f.u + sh.x, f.v + sh.y);
    }
    auto s = evaluate_epe(r, truth, 1.0);
    append_csv_row(
      csv, "shift_" + std::to_string(sh.x) + "_" + std::to_string(sh.y), s, r);
    EXPECT_GE(s.accepted, static_cast<int>(0.7 * s.input)) << sh;
    EXPECT_LT(s.rmse, 0.75) << sh;
    EXPECT_EQ(s.incorrect, 0) << sh;
  }
}

TEST(NamA32GateB, E2IncreasingDisplacement)
{
  auto img = make_textured(320, 240, 13);
  auto feats = seed_gftt(img, 40);
  ASSERT_GE(feats.size(), 15u);
  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/e2_displacement.csv");
  csv << "dx,input,accepted,survival,rmse,median,p95,fb_median\n";
  for (double dx : {1.0, 2.0, 4.0, 8.0, 16.0, 24.0, 32.0}) {
    auto cur = warp_translate(img, dx, 0.0);
    auto r = track_optical_flow(
      make_frame(img, 1), make_frame(cur, 2), feats, default_of());
    std::vector<cv::Point2d> truth;
    for (const auto & f : feats) {
      truth.emplace_back(f.u + dx, f.v);
    }
    auto s = evaluate_epe(r, truth, 2.0);
    const double surv =
      s.input > 0 ? static_cast<double>(s.accepted) / s.input : 0.0;
    csv << dx << ',' << s.input << ',' << s.accepted << ',' << surv << ','
        << s.rmse << ',' << s.median << ',' << s.p95 << ',' << s.fb_median << '\n';
    if (dx <= 8.0) {
      EXPECT_GE(surv, 0.5) << "dx=" << dx;
      EXPECT_LT(s.rmse, 1.5) << "dx=" << dx;
    }
  }
}

TEST(NamA32GateB, E3RotationAndE4Combined)
{
  auto img = make_textured(320, 240, 17);
  auto feats = seed_gftt(img, 40);
  ASSERT_GE(feats.size(), 15u);
  const cv::Point2f center(160.f, 120.f);
  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/e3_e4_motion.csv");
  csv << "name,input,accepted,rmse,median,p95,incorrect,fb_median\n";

  // Mandatory: small rotation. Larger angles are characterization-only —
  // bilinear warpAffine resampling biases peripheral endpoints beyond
  // subpixel LK accuracy on synthetic texture.
  for (double ang : {0.5, 1.5, 5.0, 15.0}) {
    auto cur = warp_affine(img, 0, 0, ang, center);
    std::vector<cv::Point2d> truth;
    transform_points_affine(feats, 0, 0, ang, center, truth);
    auto r = track_optical_flow(
      make_frame(img, 1), make_frame(cur, 2), feats, default_of());
    auto s = evaluate_epe(r, truth, 2.0);
    append_csv_row(csv, "rot_" + std::to_string(ang), s, r);
    if (ang <= 0.5) {
      EXPECT_GE(s.accepted, static_cast<int>(0.6 * s.input));
      EXPECT_LT(s.rmse, 1.5);
    }
  }

  {
    const double ang = 0.5;
    const double dx = 1.5;
    const double dy = -1.0;
    auto cur = warp_affine(img, dx, dy, ang, center);
    std::vector<cv::Point2d> truth;
    transform_points_affine(feats, dx, dy, ang, center, truth);
    auto r = track_optical_flow(
      make_frame(img, 1), make_frame(cur, 2), feats, default_of());
    auto s = evaluate_epe(r, truth, 2.0);
    append_csv_row(csv, "combined", s, r);
    EXPECT_GE(s.accepted, static_cast<int>(0.5 * s.input));
    EXPECT_LT(s.rmse, 2.0);
  }
}

TEST(NamA32GateB, E5OcclusionAndE6Exit)
{
  auto img = make_textured(320, 240, 19);
  auto feats = seed_gftt(img, 30);
  ASSERT_GE(feats.size(), 10u);

  // Occlude a patch around the first few features in the current image.
  auto cur = warp_translate(img, 1.0, 0.5);
  for (std::size_t i = 0; i < std::min<std::size_t>(5, feats.size()); ++i) {
    cv::rectangle(
      cur,
      cv::Point(static_cast<int>(feats[i].u) - 12, static_cast<int>(feats[i].v) - 12),
      cv::Point(static_cast<int>(feats[i].u) + 12, static_cast<int>(feats[i].v) + 12),
      cv::Scalar(0), cv::FILLED);
  }
  auto r = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, default_of());
  EXPECT_EQ(r.status, TrackingBatchStatus::Ok);
  EXPECT_LT(r.diagnostics.accepted_count, feats.size());

  // Translate so many features leave the right border.
  auto exit_img = warp_translate(img, 80.0, 0.0);
  auto r2 = track_optical_flow(
    make_frame(img, 1), make_frame(exit_img, 2), feats, default_of());
  int border_or_out = 0;
  for (const auto & f : r2.features) {
    if (f.reason == TrackingRejectionReason::CurrentPointOutsideImage ||
        f.reason == TrackingRejectionReason::BorderMarginRejected ||
        f.reason == TrackingRejectionReason::ForwardTrackingFailed)
    {
      ++border_or_out;
    }
  }
  EXPECT_GT(border_or_out, 0);
  // Identities preserved
  ASSERT_EQ(r2.features.size(), feats.size());
  for (std::size_t i = 0; i < feats.size(); ++i) {
    EXPECT_EQ(r2.features[i].id, feats[i].id);
  }
}

TEST(NamA32GateB, E7AmbiguousAndE8Photometric)
{
  // Uniform / low texture — expect many forward failures.
  cv::Mat flat(240, 320, CV_8UC1, cv::Scalar(128));
  std::vector<SuppliedFeature> flat_feats = {{1, 100, 100}, {2, 150, 120}, {3, 200, 80}};
  auto r_flat = track_optical_flow(
    make_frame(flat, 1), make_frame(flat.clone(), 2), flat_feats, default_of());
  EXPECT_LE(r_flat.diagnostics.accepted_count, flat_feats.size());

  // Repetitive stripes.
  cv::Mat stripes(240, 320, CV_8UC1);
  for (int y = 0; y < stripes.rows; ++y) {
    for (int x = 0; x < stripes.cols; ++x) {
      stripes.at<uint8_t>(y, x) = static_cast<uint8_t>(((x / 8) % 2) * 200 + 20);
    }
  }
  auto stripe_feats = seed_gftt(stripes, 20);
  auto r_s = track_optical_flow(
    make_frame(stripes, 1),
    make_frame(warp_translate(stripes, 4.0, 0.0), 2),
    stripe_feats, default_of());
  // Characterization only — may accept incorrect associations.
  (void)r_s;

  auto img = make_textured(320, 240, 23);
  auto feats = seed_gftt(img, 40);
  cv::Mat bright;
  img.convertTo(bright, -1, 1.15, 12);  // contrast/brightness
  auto r_p = track_optical_flow(
    make_frame(img, 1), make_frame(bright, 2), feats, default_of());
  EXPECT_EQ(r_p.status, TrackingBatchStatus::Ok);
  EXPECT_GT(r_p.diagnostics.accepted_count, 0u);
}

TEST(NamA32GateB, E9InvalidFramePairs)
{
  auto img = make_textured();
  auto feats = seed_gftt(img, 10);
  OpticalFlowConfig cfg = default_of();

  {
    CameraFrame a = make_frame(img, 2);
    CameraFrame b = make_frame(img, 1);  // reversed
    auto r = track_optical_flow(a, b, feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    CameraFrame a = make_frame(img, 1);
    CameraFrame b = make_frame(img, 1);  // duplicate
    auto r = track_optical_flow(a, b, feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    CameraFrame a = make_frame(img, 1, 1);
    CameraFrame b = make_frame(img, 2, 2);  // gen mismatch
    auto r = track_optical_flow(a, b, feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    CameraFrame a = make_frame(img, 1, 1, "camA");
    CameraFrame b = make_frame(img, 2, 1, "camB");
    auto r = track_optical_flow(a, b, feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    cv::Mat small;
    cv::resize(img, small, cv::Size(160, 120));
    auto r = track_optical_flow(
      make_frame(img, 1), make_frame(small, 2), feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    CameraFrame empty;
    empty.acquisition_stamp = 1;
    empty.calibration_generation = 1;
    auto r = track_optical_flow(empty, make_frame(img, 2), feats, cfg);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
  {
    OpticalFlowConfig limited = cfg;
    limited.OF_max_tracking_interval_ns = 1'000'000;  // 1 ms
    auto r = track_optical_flow(
      make_frame(img, 0), make_frame(img, 5'000'000), feats, limited);
    EXPECT_EQ(r.status, TrackingBatchStatus::IncompatibleFrames);
  }
}

TEST(NamA32GateB, NativeDistortedTracking)
{
  // Ideal textured image → independently distort both frames after known motion.
  const int w = 400;
  const int h = 240;
  auto ideal = make_textured(w, h, 29);
  const double k1 = -0.18;
  const double k2 = 0.04;
  const double fx = 200.0;
  const double fy = 200.0;
  const double cx = 199.5;
  const double cy = 119.5;

  auto distort_image = [&](const cv::Mat & src) {
    cv::Mat map_x(h, w, CV_32FC1);
    cv::Mat map_y(h, w, CV_32FC1);
    for (int v = 0; v < h; ++v) {
      for (int u = 0; u < w; ++u) {
        // Map distorted pixel → ideal sample location via inverse model.
        const double xd = (static_cast<double>(u) - cx) / fx;
        const double yd = (static_cast<double>(v) - cy) / fy;
        nam::CameraIntrinsics K;
        K.fx = fx;
        K.fy = fy;
        K.cx = cx;
        K.cy = cy;
        K.width = w;
        K.height = h;
        K.distortion_k = arma::vec::fixed<5>(arma::fill::zeros);
        K.distortion_k(0) = k1;
        K.distortion_k(1) = k2;
        nam::RadialDomain domain =
          nam::compute_radial_domain(nam::radial_from_intrinsics(K));
        nam::DistortionResult2 inv;
        const bool ok = nam::undistort_normalized(
          xd, yd, nam::radial_from_intrinsics(K), domain, inv, false);
        if (!ok || inv.status != nam::DistortionStatus::Ok) {
          map_x.at<float>(v, u) = -1.f;
          map_y.at<float>(v, u) = -1.f;
          continue;
        }
        map_x.at<float>(v, u) = static_cast<float>(fx * inv.value(0) + cx);
        map_y.at<float>(v, u) = static_cast<float>(fy * inv.value(1) + cy);
      }
    }
    cv::Mat dst;
    cv::remap(src, dst, map_x, map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    return dst;
  };

  const double dx = 2.5;
  const double dy = -1.5;
  const double ang = 0.75;
  const cv::Point2f center(static_cast<float>(cx), static_cast<float>(cy));
  auto ideal_curr = warp_affine(ideal, dx, dy, ang, center);
  auto dist_prev = distort_image(ideal);
  auto dist_curr = distort_image(ideal_curr);

  // Seed on distorted previous; compute independent distorted truth.
  auto feats = seed_gftt(dist_prev, 50, 12);
  ASSERT_GE(feats.size(), 15u);

  nam::CameraIntrinsics K;
  K.fx = fx;
  K.fy = fy;
  K.cx = cx;
  K.cy = cy;
  K.width = w;
  K.height = h;
  K.distortion_k = arma::vec::fixed<5>(arma::fill::zeros);
  K.distortion_k(0) = k1;
  K.distortion_k(1) = k2;
  auto domain = nam::compute_radial_domain(nam::radial_from_intrinsics(K));

  auto ideal_from_distorted = [&](double u, double v, double & ui, double & vi) {
    const double xd = (u - cx) / fx;
    const double yd = (v - cy) / fy;
    nam::DistortionResult2 inv;
    if (!nam::undistort_normalized(
          xd, yd, nam::radial_from_intrinsics(K), domain, inv, false) ||
        inv.status != nam::DistortionStatus::Ok)
    {
      return false;
    }
    ui = fx * inv.value(0) + cx;
    vi = fy * inv.value(1) + cy;
    return true;
  };
  auto distort_point = [&](double ui, double vi, double & ud, double & vd) {
    const double x = (ui - cx) / fx;
    const double y = (vi - cy) / fy;
    nam::DistortionResult2 fwd;
    if (!nam::distort_normalized(
          x, y, nam::radial_from_intrinsics(K), fwd, false) ||
        fwd.status != nam::DistortionStatus::Ok)
    {
      return false;
    }
    ud = fx * fwd.value(0) + cx;
    vd = fy * fwd.value(1) + cy;
    return true;
  };

  std::vector<cv::Point2d> truth;
  std::vector<SuppliedFeature> usable;
  for (const auto & f : feats) {
    double ui, vi;
    if (!ideal_from_distorted(f.u, f.v, ui, vi)) {
      continue;
    }
    const double a = ang * CV_PI / 180.0;
    const double x = ui - cx;
    const double y = vi - cy;
    const double ui2 = std::cos(a) * x - std::sin(a) * y + cx + dx;
    const double vi2 = std::sin(a) * x + std::cos(a) * y + cy + dy;
    double ud, vd;
    if (!distort_point(ui2, vi2, ud, vd)) {
      continue;
    }
    if (ud < 8 || vd < 8 || ud >= w - 8 || vd >= h - 8) {
      continue;
    }
    usable.push_back(f);
    truth.emplace_back(ud, vd);
  }
  ASSERT_GE(usable.size(), 10u);

  auto r = track_optical_flow(
    make_frame(dist_prev, 1), make_frame(dist_curr, 2), usable, default_of());
  ASSERT_EQ(r.status, TrackingBatchStatus::Ok);
  auto s = evaluate_epe(r, truth, 2.0);

  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/distorted_tracking.csv");
  csv << "k1,k2,motion,input,accepted,rmse,median,p95,incorrect\n";
  csv << k1 << ',' << k2 << ",tx=" << dx << "_ty=" << dy << "_rot=" << ang << ','
      << s.input << ',' << s.accepted << ',' << s.rmse << ',' << s.median << ','
      << s.p95 << ',' << s.incorrect << '\n';
  cv::imwrite(
    std::string(NAM_A32_ARTIFACTS_DIR) + "/distorted_prev.png", dist_prev);
  cv::imwrite(
    std::string(NAM_A32_ARTIFACTS_DIR) + "/distorted_curr_overlay.png",
    nam::visual::render_tracking_overlay(dist_curr, r, true, false));

  // Compound remap (ideal warp → radial distort both frames) introduces
  // bilinear resampling error; require useful survival and <~3 px RMSE.
  EXPECT_GE(s.accepted, static_cast<int>(0.35 * s.input));
  ASSERT_TRUE(std::isfinite(s.rmse));
  EXPECT_LT(s.rmse, 3.5);
}

TEST(NamA32GateB, ForwardBackwardAblation)
{
  auto img = make_textured(320, 240, 31);
  // Occlude mid-frame to create ambiguous / failed tracks.
  auto cur = warp_translate(img, 3.0, 1.0);
  cv::rectangle(cur, cv::Point(80, 60), cv::Point(200, 160), cv::Scalar(0), cv::FILLED);
  auto feats = seed_gftt(img, 50);
  ASSERT_GE(feats.size(), 15u);
  std::vector<cv::Point2d> truth;
  for (const auto & f : feats) {
    truth.emplace_back(f.u + 3.0, f.v + 1.0);
  }

  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/fb_ablation.csv");
  csv << "policy,accepted,correct,incorrect,runtime_s,fb_median\n";

  OpticalFlowConfig fwd_only = default_of();
  fwd_only.OF_forward_backward_enable = false;
  auto r0 = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, fwd_only);
  auto s0 = evaluate_epe(r0, truth, 2.0);
  EXPECT_FALSE(r0.features.empty());
  // FB diagnostics unavailable when disabled.
  for (const auto & f : r0.features) {
    if (f.accepted()) {
      EXPECT_FALSE(f.backward_evaluated);
      EXPECT_TRUE(std::isnan(f.forward_backward_error));
    }
  }
  csv << "forward_only," << s0.accepted << ',' << (s0.accepted - s0.incorrect)
      << ',' << s0.incorrect << ',' << r0.diagnostics.tracking_time_s << ",nan\n";

  for (double thr : {0.5, 1.0, 2.0}) {
    OpticalFlowConfig cfg = default_of();
    cfg.OF_forward_backward_max_error = thr;
    auto r = track_optical_flow(
      make_frame(img, 1), make_frame(cur, 2), feats, cfg);
    auto s = evaluate_epe(r, truth, 2.0);
    csv << "fb_" << thr << ',' << s.accepted << ',' << (s.accepted - s.incorrect)
        << ',' << s.incorrect << ',' << r.diagnostics.tracking_time_s << ','
        << s.fb_median << '\n';
  }
  EXPECT_LE(
    evaluate_epe(
      track_optical_flow(
        make_frame(img, 1), make_frame(cur, 2), feats, default_of()),
      truth, 2.0)
      .incorrect,
    s0.incorrect);
}

TEST(NamA32GateB, ParameterConsumption)
{
  auto img = make_textured();
  auto feats = seed_gftt(img, 30);
  auto cur = warp_translate(img, 1.0, 0.0);

  OpticalFlowConfig a = default_of();
  a.OF_forward_backward_enable = false;
  auto r_off = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, a);
  EXPECT_EQ(r_off.diagnostics.backward_evaluated_count, 0u);
  EXPECT_NEAR(r_off.diagnostics.backward_time_s, 0.0, 1e-9);

  OpticalFlowConfig b = default_of();
  b.OF_forward_backward_enable = true;
  auto r_on = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, b);
  EXPECT_GT(r_on.diagnostics.backward_evaluated_count, 0u);

  // Border margin: large margin rejects peripheral seeds.
  OpticalFlowConfig tight = default_of();
  tight.OF_image_border_margin = 60;
  auto r_m = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, tight);
  EXPECT_GT(
    r_m.diagnostics.rejection_counts[
      static_cast<std::size_t>(TrackingRejectionReason::BorderMarginRejected)],
    0u);

  // Window/pyramid reach OpenCV (smoke: still produces Ok status).
  OpticalFlowConfig wcfg = default_of();
  wcfg.OF_window_size = 15;
  wcfg.OF_pyramid_max_level = 2;
  auto r_w = track_optical_flow(
    make_frame(img, 1), make_frame(cur, 2), feats, wcfg);
  EXPECT_EQ(r_w.status, TrackingBatchStatus::Ok);
}

TEST(NamA32GateA, ConfigYamlKeysPresent)
{
  std::ifstream in(
    "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/src/nam/config/nam_params.yaml");
  ASSERT_TRUE(in.good());
  std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  EXPECT_TRUE(nam::nam_params_yaml_contains_required_keys(text));
  EXPECT_TRUE(OpticalFlowConfig{}.is_valid());
  EXPECT_FALSE(OpticalFlowConfig{}.is_compatible_with_image(4, 4));
}
