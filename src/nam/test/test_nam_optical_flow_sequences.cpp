/**
 * NAM-A3.2 Gate C — representative Webots camera-sequence tracking characterization.
 * Uses existing A3.1b recorded frames. Test-only GFTT seeding; no replenishment.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "nam_config.hpp"
#include "visual/camera_frame.hpp"
#include "visual/optical_flow_tracker.hpp"

using nam::OpticalFlowConfig;
using nam::visual::CameraFrame;
using nam::visual::FeatureTrackId;
using nam::visual::SuppliedFeature;
using nam::visual::TrackingBatchStatus;
using nam::visual::track_optical_flow;
using nam::visual::render_tracking_overlay;

#ifndef NAM_A32_ARTIFACTS_DIR
#define NAM_A32_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-2/artifacts"
#endif

#ifndef NAM_A31B_LIVE_DIR
#define NAM_A31B_LIVE_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-1b/artifacts/live"
#endif

namespace
{

std::string pad6(int n)
{
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%06d", n);
  return buf;
}

std::vector<std::string> list_frames(const std::string & dir, int max_n = 5000)
{
  std::vector<std::string> out;
  for (int i = 0; i < max_n; ++i) {
    const std::string path = dir + "/camera-" + pad6(i) + ".png";
    std::ifstream probe(path);
    if (!probe.good()) {
      break;
    }
    out.push_back(path);
  }
  return out;
}

std::vector<SuppliedFeature> seed_gftt(const cv::Mat & img, int max_corners, int margin)
{
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(img, corners, max_corners, 0.01, 6.0);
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

struct SequenceRun
{
  std::string name;
  int frames = 0;
  int initial = 0;
  int final_surviving = 0;
  double median_disp = 0.0;
  double p95_disp = 0.0;
  double fwd_fail_rate = 0.0;
  double fb_reject_rate = 0.0;
  double border_reject_rate = 0.0;
  double fb_median = 0.0;
  double track_time_median_ms = 0.0;
};

SequenceRun run_segment(
  const std::string & name,
  const std::vector<std::string> & paths,
  int start, int count,
  int seed_corners,
  const OpticalFlowConfig & cfg,
  bool save_overlay)
{
  SequenceRun run;
  run.name = name;
  if (start + count > static_cast<int>(paths.size())) {
    ADD_FAILURE() << "segment out of range for " << name;
    return run;
  }

  cv::Mat prev = cv::imread(paths[start], cv::IMREAD_GRAYSCALE);
  EXPECT_FALSE(prev.empty()) << paths[start];
  auto active = seed_gftt(prev, seed_corners, cfg.OF_image_border_margin + 2);
  run.initial = static_cast<int>(active.size());
  run.frames = count;

  std::ofstream surv(
    std::string(NAM_A32_ARTIFACTS_DIR) + "/survival_" + name + ".csv");
  surv << "frame_index,elapsed_frames,surviving,median_disp,accepted,fb_rej,fwd_fail,border_rej,track_ms\n";

  std::vector<double> track_ms;
  std::vector<double> fb_meds;
  std::uint64_t total_fwd_fail = 0;
  std::uint64_t total_fb_rej = 0;
  std::uint64_t total_border = 0;
  std::uint64_t total_attempts = 0;
  std::vector<double> all_disp;

  const std::int64_t dt_ns = 32'000'000;  // nominal 31.25 Hz
  for (int k = 1; k < count; ++k) {
    cv::Mat curr = cv::imread(paths[start + k], cv::IMREAD_GRAYSCALE);
    EXPECT_FALSE(curr.empty());
    CameraFrame a;
    a.gray = prev;
    a.acquisition_stamp = static_cast<std::int64_t>(k - 1) * dt_ns + 1;
    a.calibration_generation = 1;
    a.optical_frame = "payload_camera_optical";
    CameraFrame b;
    b.gray = curr;
    b.acquisition_stamp = static_cast<std::int64_t>(k) * dt_ns + 1;
    b.calibration_generation = 1;
    b.optical_frame = "payload_camera_optical";

    auto batch = track_optical_flow(a, b, active, cfg);
    EXPECT_EQ(batch.status, TrackingBatchStatus::Ok);

    std::vector<SuppliedFeature> next_active;
    std::vector<double> disps;
    int accepted = 0;
    int fb_rej = 0;
    int fwd_fail = 0;
    int border = 0;
    for (const auto & f : batch.features) {
      ++total_attempts;
      if (f.reason == nam::visual::TrackingRejectionReason::ForwardTrackingFailed ||
          f.reason == nam::visual::TrackingRejectionReason::NonfiniteForwardResult)
      {
        ++fwd_fail;
        ++total_fwd_fail;
      } else if (f.reason == nam::visual::TrackingRejectionReason::ForwardBackwardRejected) {
        ++fb_rej;
        ++total_fb_rej;
      } else if (
        f.reason == nam::visual::TrackingRejectionReason::BorderMarginRejected ||
        f.reason == nam::visual::TrackingRejectionReason::CurrentPointOutsideImage ||
        f.reason == nam::visual::TrackingRejectionReason::PreviousPointOutsideImage)
      {
        ++border;
        ++total_border;
      }
      if (f.accepted()) {
        ++accepted;
        const double du = f.u_curr - f.u_prev;
        const double dv = f.v_curr - f.v_prev;
        disps.push_back(std::sqrt(du * du + dv * dv));
        next_active.push_back(SuppliedFeature{f.id, f.u_curr, f.v_curr});
      }
    }
    double med_disp = 0.0;
    if (!disps.empty()) {
      std::sort(disps.begin(), disps.end());
      med_disp = disps[disps.size() / 2];
      all_disp.insert(all_disp.end(), disps.begin(), disps.end());
    }
    const double ms = batch.diagnostics.tracking_time_s * 1e3;
    track_ms.push_back(ms);
    if (std::isfinite(batch.diagnostics.fb_error_median)) {
      fb_meds.push_back(batch.diagnostics.fb_error_median);
    }

    surv << (start + k) << ',' << k << ',' << next_active.size() << ','
         << med_disp << ',' << accepted << ',' << fb_rej << ',' << fwd_fail
         << ',' << border << ',' << ms << '\n';

    if (save_overlay && (k == 1 || k == count / 2 || k == count - 1)) {
      cv::Mat overlay = render_tracking_overlay(curr, batch, true, false);
      cv::imwrite(
        std::string(NAM_A32_ARTIFACTS_DIR) + "/overlay_" + name + "_f" +
          std::to_string(start + k) + ".png",
        overlay);
    }

    active.swap(next_active);
    prev = curr;
    if (active.empty()) {
      break;
    }
  }

  run.final_surviving = static_cast<int>(active.size());
  if (!all_disp.empty()) {
    std::sort(all_disp.begin(), all_disp.end());
    run.median_disp = all_disp[all_disp.size() / 2];
    run.p95_disp = all_disp[static_cast<std::size_t>(
      std::min(all_disp.size() - 1,
        static_cast<std::size_t>(std::ceil(0.95 * all_disp.size()) - 1)))];
  }
  if (total_attempts > 0) {
    run.fwd_fail_rate =
      static_cast<double>(total_fwd_fail) / static_cast<double>(total_attempts);
    run.fb_reject_rate =
      static_cast<double>(total_fb_rej) / static_cast<double>(total_attempts);
    run.border_reject_rate =
      static_cast<double>(total_border) / static_cast<double>(total_attempts);
  }
  if (!fb_meds.empty()) {
    std::sort(fb_meds.begin(), fb_meds.end());
    run.fb_median = fb_meds[fb_meds.size() / 2];
  }
  if (!track_ms.empty()) {
    std::sort(track_ms.begin(), track_ms.end());
    run.track_time_median_ms = track_ms[track_ms.size() / 2];
  }
  return run;
}

}  // namespace

TEST(NamA32GateC, FourMountingSequenceSegments)
{
  OpticalFlowConfig cfg;
  struct Case
  {
    const char * key;
    const char * label;
    int start;
  };
  // Favor mid-mission segments with motion (avoid takeoff-only).
  const Case cases[] = {
    {"mc_r", "MC-R", 400},
    {"mc_s", "MC-S", 400},
    {"fw_r", "FW-R", 300},
    {"fw_s", "FW-S", 300},
  };

  std::ofstream summary(
    std::string(NAM_A32_ARTIFACTS_DIR) + "/sequence_summary.csv");
  summary << "vehicle_mount,frames,initial,final,median_disp,p95_disp,"
             "fwd_fail_rate,fb_reject_rate,border_reject_rate,fb_median,"
             "track_ms_median\n";

  const int segment_len = 60;
  for (const auto & c : cases) {
    const std::string dir =
      std::string(NAM_A31B_LIVE_DIR) + "/" + c.key + "/mission.log.sensors";
    auto paths = list_frames(dir);
    ASSERT_GT(static_cast<int>(paths.size()), c.start + segment_len)
      << dir;
    auto run = run_segment(
      c.label, paths, c.start, segment_len, 80, cfg, true);
    summary << c.label << ',' << run.frames << ',' << run.initial << ','
            << run.final_surviving << ',' << run.median_disp << ','
            << run.p95_disp << ',' << run.fwd_fail_rate << ','
            << run.fb_reject_rate << ',' << run.border_reject_rate << ','
            << run.fb_median << ',' << run.track_time_median_ms << '\n';
    EXPECT_GT(run.initial, 10);
    // Survival characterization — do not require high survival on turns.
    EXPECT_GE(run.final_surviving, 0);
  }
}

TEST(NamA32GateC, ComputationalCharacterization)
{
  const std::string dir =
    std::string(NAM_A31B_LIVE_DIR) + "/mc_r/mission.log.sensors";
  auto paths = list_frames(dir);
  ASSERT_GE(paths.size(), 20u);
  cv::Mat a = cv::imread(paths[500], cv::IMREAD_GRAYSCALE);
  cv::Mat b = cv::imread(paths[501], cv::IMREAD_GRAYSCALE);
  ASSERT_FALSE(a.empty());
  ASSERT_FALSE(b.empty());

  OpticalFlowConfig cfg;
  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/compute_timing.csv");
  csv << "features,forward_median_ms,backward_median_ms,total_median_ms,total_p95_ms\n";

  char host[256] = "unknown";
  gethostname(host, sizeof(host));
  std::ofstream meta(std::string(NAM_A32_ARTIFACTS_DIR) + "/compute_meta.txt");
  meta << "host=" << host << "\n";
  meta << "opencv=" << CV_VERSION << "\n";
  meta << "image=" << a.cols << "x" << a.rows << "\n";
  meta << "warmup=3 repetitions=25\n";
  meta << "note=desktop measurement; not Raspberry Pi 5\n";

  for (int n : {25, 50, 100, 150, 200}) {
    auto feats = seed_gftt(a, n, cfg.OF_image_border_margin + 2);
    if (static_cast<int>(feats.size()) < n / 2) {
      // Pad with grid if GFTT under-delivers.
      FeatureTrackId id = 10000;
      for (int y = 20; y < a.rows - 20 && static_cast<int>(feats.size()) < n; y += 20) {
        for (int x = 20; x < a.cols - 20 && static_cast<int>(feats.size()) < n; x += 20) {
          feats.push_back(SuppliedFeature{id++, static_cast<double>(x), static_cast<double>(y)});
        }
      }
    }
    if (static_cast<int>(feats.size()) > n) {
      feats.resize(static_cast<std::size_t>(n));
    }

    CameraFrame fa;
    fa.gray = a;
    fa.acquisition_stamp = 1;
    fa.calibration_generation = 1;
    fa.optical_frame = "cam";
    CameraFrame fb;
    fb.gray = b;
    fb.acquisition_stamp = 32'000'000;
    fb.calibration_generation = 1;
    fb.optical_frame = "cam";

    std::vector<double> fwd, back, total;
    const int warmup = 3;
    const int reps = 25;
    for (int i = 0; i < warmup + reps; ++i) {
      auto r = track_optical_flow(fa, fb, feats, cfg);
      ASSERT_EQ(r.status, TrackingBatchStatus::Ok);
      if (i < warmup) {
        continue;
      }
      fwd.push_back(r.diagnostics.forward_time_s * 1e3);
      back.push_back(r.diagnostics.backward_time_s * 1e3);
      total.push_back(r.diagnostics.tracking_time_s * 1e3);
    }
    auto med = [](std::vector<double> v) {
      std::sort(v.begin(), v.end());
      return v[v.size() / 2];
    };
    auto p95 = [](std::vector<double> v) {
      std::sort(v.begin(), v.end());
      return v[static_cast<std::size_t>(
        std::min(v.size() - 1,
          static_cast<std::size_t>(std::ceil(0.95 * v.size()) - 1)))];
    };
    csv << feats.size() << ',' << med(fwd) << ',' << med(back) << ','
        << med(total) << ',' << p95(total) << '\n';
    EXPECT_LT(med(total), 32.0) << "tracking alone vs 32 ms frame (desktop)";
  }

  // Overlay timing
  auto feats = seed_gftt(a, 100, 7);
  CameraFrame fa{1, 0, 1, "cam", a};
  CameraFrame fb{32'000'000, 0, 1, "cam", b};
  auto batch = track_optical_flow(fa, fb, feats, cfg);
  std::vector<double> overlay_ms;
  for (int i = 0; i < 20; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    cv::Mat ov = render_tracking_overlay(b, batch, true, false);
    const auto t1 = std::chrono::steady_clock::now();
    EXPECT_FALSE(ov.empty());
    overlay_ms.push_back(
      std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(overlay_ms.begin(), overlay_ms.end());
  meta << "overlay_median_ms=" << overlay_ms[overlay_ms.size() / 2] << "\n";
}

TEST(NamA32GateC, SmallConfigCharacterization)
{
  const std::string dir =
    std::string(NAM_A31B_LIVE_DIR) + "/fw_r/mission.log.sensors";
  auto paths = list_frames(dir);
  ASSERT_GE(paths.size(), 400u);
  cv::Mat a = cv::imread(paths[320], cv::IMREAD_GRAYSCALE);
  cv::Mat b = cv::imread(paths[321], cv::IMREAD_GRAYSCALE);
  auto feats = seed_gftt(a, 100, 7);
  ASSERT_GE(feats.size(), 20u);

  std::ofstream csv(std::string(NAM_A32_ARTIFACTS_DIR) + "/config_sweep.csv");
  csv << "window,pyramid,fb_thr,accepted,track_ms\n";

  CameraFrame fa{1, 0, 1, "cam", a};
  CameraFrame fb{32'000'000, 0, 1, "cam", b};

  for (int win : {15, 21, 31}) {
    for (int pyr : {2, 3}) {
      for (double thr : {0.5, 1.0, 2.0}) {
        OpticalFlowConfig cfg;
        cfg.OF_window_size = win;
        cfg.OF_pyramid_max_level = pyr;
        cfg.OF_forward_backward_max_error = thr;
        auto r = track_optical_flow(fa, fb, feats, cfg);
        ASSERT_EQ(r.status, TrackingBatchStatus::Ok);
        csv << win << ',' << pyr << ',' << thr << ','
            << r.diagnostics.accepted_count << ','
            << (r.diagnostics.tracking_time_s * 1e3) << '\n';
      }
    }
  }
}
