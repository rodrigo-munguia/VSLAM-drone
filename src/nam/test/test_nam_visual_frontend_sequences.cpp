/**
 * NAM-A3.3 Gate D — continuous frontend on A3.1b Webots sequences + mask campaign.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "nam_config.hpp"
#include "visual/detection_mask.hpp"
#include "visual/visual_frontend.hpp"

using nam::FeatureManagementConfig;
using nam::OpticalFlowConfig;
using nam::visual::CameraFrame;
using nam::visual::ExclusionMask;
using nam::visual::VisualFrontend;
using nam::visual::make_point_exclusion_mask;
using nam::visual::pixel_eligible;

#ifndef NAM_A33_ARTIFACTS_DIR
#define NAM_A33_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-3/artifacts"
#endif
#ifndef NAM_A31B_LIVE_DIR
#define NAM_A31B_LIVE_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-1b/artifacts/live"
#endif

namespace
{

std::string pad6(int n)
{
  char b[16];
  std::snprintf(b, sizeof(b), "%06d", n);
  return b;
}

std::vector<std::string> list_frames(const std::string & dir, int max_n = 5000)
{
  std::vector<std::string> out;
  for (int i = 0; i < max_n; ++i) {
    const std::string p = dir + "/camera-" + pad6(i) + ".png";
    std::ifstream f(p);
    if (!f.good()) {
      break;
    }
    out.push_back(p);
  }
  return out;
}

FeatureManagementConfig fm()
{
  FeatureManagementConfig c;
  c.Feature_frontend_enable = true;
  c.Feature_target_active_tracks = 80;
  c.Feature_replenishment_threshold = 50;
  c.Feature_max_active_tracks = 120;
  c.Feature_max_new_per_frame = 30;
  return c;
}

}  // namespace

TEST(NamA33GateD, FourMountingContinuousFrontend)
{
  struct Case { const char * key; const char * label; int start; };
  const Case cases[] = {
    {"mc_r", "MC-R", 400}, {"mc_s", "MC-S", 400},
    {"fw_r", "FW-R", 300}, {"fw_s", "FW-S", 300},
  };
  const int len = 80;
  std::ofstream summary(std::string(NAM_A33_ARTIFACTS_DIR) + "/population_summary.csv");
  summary << "vehicle,frames,mean_active,min_active,new_total,retired_total,"
             "mean_disp,fb_reject_rate,prohibited,median_ms\n";

  for (const auto & c : cases) {
    const std::string dir =
      std::string(NAM_A31B_LIVE_DIR) + "/" + c.key + "/mission.log.sensors";
    auto paths = list_frames(dir);
    ASSERT_GT(static_cast<int>(paths.size()), c.start + len) << dir;

    VisualFrontend fe(OpticalFlowConfig{}, fm());
    std::ofstream pop(
      std::string(NAM_A33_ARTIFACTS_DIR) + "/population_" + c.label + ".csv");
    pop << "frame,active,new,retired,elig,track_ms,total_ms\n";

    double sum_active = 0, min_active = 1e9;
    std::uint64_t new_tot = 0, ret_tot = 0, prohib = 0;
    std::vector<double> times, disps;
    std::uint64_t fb_rej = 0, attempts = 0;

    cv::Mat prev_gray;
    CameraFrame prev_frame;
    bool have_prev = false;

    for (int k = 0; k < len; ++k) {
      cv::Mat gray = cv::imread(paths[c.start + k], cv::IMREAD_GRAYSCALE);
      ASSERT_FALSE(gray.empty());
      CameraFrame cur;
      cur.gray = gray;
      cur.acquisition_stamp = static_cast<std::int64_t>(k + 1) * 32'000'000;
      cur.calibration_generation = 1;
      cur.optical_frame = "payload_camera_optical";

      auto r = fe.process_frame(
        have_prev ? &prev_frame : nullptr, cur);
      EXPECT_EQ(r.diagnostics.prohibited_admissions, 0u);
      prohib += r.diagnostics.prohibited_admissions;
      sum_active += r.diagnostics.active_after;
      min_active = std::min(min_active, static_cast<double>(r.diagnostics.active_after));
      new_tot += r.diagnostics.newly_detected;
      ret_tot += r.diagnostics.retired;
      times.push_back(r.diagnostics.total_time_s * 1e3);

      for (const auto & f : r.tracking.features) {
        ++attempts;
        if (f.reason == nam::visual::TrackingRejectionReason::ForwardBackwardRejected) {
          ++fb_rej;
        }
        if (f.accepted()) {
          disps.push_back(std::hypot(f.u_curr - f.u_prev, f.v_curr - f.v_prev));
        }
      }

      pop << (c.start + k) << ',' << r.diagnostics.active_after << ','
          << r.diagnostics.newly_detected << ',' << r.diagnostics.retired << ','
          << r.diagnostics.eligible_area_fraction << ','
          << (r.diagnostics.of_time_s * 1e3) << ','
          << (r.diagnostics.total_time_s * 1e3) << '\n';

      if (k == 0 || k == len / 2 || k == len - 1) {
        cv::imwrite(
          std::string(NAM_A33_ARTIFACTS_DIR) + "/overlay_" + c.label + "_f" +
            std::to_string(c.start + k) + ".png",
          fe.render_frontend_overlay(cur, r, true, false));
      }

      prev_gray = gray;
      prev_frame = cur;
      prev_frame.gray = prev_gray;  // own mat
      have_prev = true;
    }

    double mean_disp = 0;
    if (!disps.empty()) {
      std::sort(disps.begin(), disps.end());
      mean_disp = disps[disps.size() / 2];
    }
    std::sort(times.begin(), times.end());
    summary << c.label << ',' << len << ',' << (sum_active / len) << ','
            << min_active << ',' << new_tot << ',' << ret_tot << ','
            << mean_disp << ','
            << (attempts ? static_cast<double>(fb_rej) / attempts : 0.0) << ','
            << prohib << ',' << times[times.size() / 2] << '\n';
  }
}

TEST(NamA33GateD, MaskCampaignM0toM3)
{
  const std::string dir =
    std::string(NAM_A31B_LIVE_DIR) + "/mc_r/mission.log.sensors";
  auto paths = list_frames(dir);
  ASSERT_GE(paths.size(), 450u);

  std::ofstream csv(std::string(NAM_A33_ARTIFACTS_DIR) + "/mask_campaign.csv");
  csv << "config,eligible,new_candidates,active,prohibited\n";

  auto run = [&](const char * name, const ExclusionMask & mapped,
                 const ExclusionMask & target) {
    VisualFrontend fe(OpticalFlowConfig{}, fm());
    cv::Mat g0 = cv::imread(paths[410], cv::IMREAD_GRAYSCALE);
    cv::Mat g1 = cv::imread(paths[411], cv::IMREAD_GRAYSCALE);
    CameraFrame f0 = [&] {
      CameraFrame f; f.gray = g0; f.acquisition_stamp = 1;
      f.calibration_generation = 1; f.optical_frame = "cam"; return f;
    }();
    CameraFrame f1 = f0;
    f1.gray = g1;
    f1.acquisition_stamp = 32'000'000;
    auto r0 = fe.process_frame(nullptr, f0, mapped, target);
    ExclusionMask m1 = mapped;
    ExclusionMask t1 = target;
    if (m1.present) {
      m1.acquisition_stamp = f1.acquisition_stamp;
    }
    if (t1.present) {
      t1.acquisition_stamp = f1.acquisition_stamp;
      // Move target mask over time.
      if (!t1.mask.empty()) {
        t1.mask = cv::Mat(g1.rows, g1.cols, CV_8UC1, cv::Scalar(255));
        cv::rectangle(t1.mask, cv::Rect(120, 80, 70, 50), cv::Scalar(0), cv::FILLED);
      }
    }
    auto r1 = fe.process_frame(&f0, f1, m1, t1);
    EXPECT_EQ(r1.diagnostics.prohibited_admissions, 0u);
    csv << name << ',' << r1.diagnostics.eligible_area_fraction << ','
        << r1.diagnostics.newly_detected << ',' << r1.diagnostics.active_after
        << ',' << r1.diagnostics.prohibited_admissions << '\n';
    cv::imwrite(
      std::string(NAM_A33_ARTIFACTS_DIR) + "/mask_" + name + ".png",
      fe.render_frontend_overlay(f1, r1, true, false));
  };

  ExclusionMask none;
  run("M0", none, none);

  ExclusionMask mapped;
  mapped.present = true;
  mapped.acquisition_stamp = 1;
  mapped.calibration_generation = 1;
  mapped.optical_frame = "cam";
  mapped.mask = make_point_exclusion_mask(
    400, 240,
    {cv::Point2f(80, 60), cv::Point2f(200, 100), cv::Point2f(320, 140)}, 22);
  run("M1", mapped, none);

  ExclusionMask target;
  target.present = true;
  target.acquisition_stamp = 1;
  target.calibration_generation = 1;
  target.optical_frame = "cam";
  target.mask = cv::Mat(240, 400, CV_8UC1, cv::Scalar(255));
  cv::rectangle(target.mask, cv::Rect(40, 40, 90, 70), cv::Scalar(0), cv::FILLED);
  run("M2", none, target);
  run("M3", mapped, target);
}

TEST(NamA33GateD, ComputationalCharacterization)
{
  const std::string dir =
    std::string(NAM_A31B_LIVE_DIR) + "/fw_r/mission.log.sensors";
  auto paths = list_frames(dir);
  ASSERT_GE(paths.size(), 350u);
  cv::Mat a = cv::imread(paths[320], cv::IMREAD_GRAYSCALE);
  cv::Mat b = cv::imread(paths[321], cv::IMREAD_GRAYSCALE);

  char host[256] = "unknown";
  gethostname(host, sizeof(host));
  std::ofstream meta(std::string(NAM_A33_ARTIFACTS_DIR) + "/compute_meta.txt");
  meta << "host=" << host << "\nopencv=" << CV_VERSION
       << "\nimage=" << a.cols << "x" << a.rows
       << "\nnote=desktop; not Raspberry Pi 5\n";

  VisualFrontend fe(OpticalFlowConfig{}, fm());
  CameraFrame fa; fa.gray = a; fa.acquisition_stamp = 1;
  fa.calibration_generation = 1; fa.optical_frame = "cam";
  CameraFrame fb = fa; fb.gray = b; fb.acquisition_stamp = 32'000'000;

  // Warm-up seed
  fe.process_frame(nullptr, fa);
  std::vector<double> total, of, mask, det;
  for (int i = 0; i < 30; ++i) {
    // Re-seed periodically to include replenishment frames.
    if (i % 10 == 0) {
      fe.reset();
      fe.process_frame(nullptr, fa);
    }
    auto r = fe.process_frame(&fa, fb);
    total.push_back(r.diagnostics.total_time_s * 1e3);
    of.push_back(r.diagnostics.of_time_s * 1e3);
    mask.push_back(r.diagnostics.mask_time_s * 1e3);
    det.push_back(r.diagnostics.detect_time_s * 1e3);
  }
  auto med = [](std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };
  auto p95 = [](std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<std::size_t>(std::ceil(0.95 * v.size()) - 1))];
  };
  std::ofstream csv(std::string(NAM_A33_ARTIFACTS_DIR) + "/compute_timing.csv");
  csv << "operation,median_ms,p95_ms\n";
  csv << "optical_flow," << med(of) << ',' << p95(of) << '\n';
  csv << "mask," << med(mask) << ',' << p95(mask) << '\n';
  csv << "detect," << med(det) << ',' << p95(det) << '\n';
  csv << "total," << med(total) << ',' << p95(total) << '\n';
  EXPECT_LT(med(total), 32.0);
}
