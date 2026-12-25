// LSLAM-PERF-I4c: F0 vs integrated F1-T front-end latency on I3a C1 images.
// OPENCV_NUM_THREADS=1
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "anms/anms.h"
#include "f1t_downselect.hpp"

namespace fs = std::filesystem;
using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0};
};
static Stats summarize(std::vector<double> v)
{
  Stats s;
  if (v.empty()) {
    return s;
  }
  std::sort(v.begin(), v.end());
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  return s;
}

static cv::Ptr<cv::ORB> make_orb(int n)
{
  return cv::ORB::create(n, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
}

static void f0_init(
  const cv::Mat & img, std::vector<cv::KeyPoint> & kps, cv::Mat & desc, double * orb_ms,
  double * sel_ms)
{
  auto orb = make_orb(2000);
  std::vector<cv::KeyPoint> raw;
  auto t0 = clock_t_::now();
  orb->detect(img, raw);
  const double dms = ms_since(t0);
  t0 = clock_t_::now();
  std::sort(raw.begin(), raw.end(), [](const cv::KeyPoint & a, const cv::KeyPoint & b) {
    return a.response > b.response;
  });
  auto ssc = Ssc(raw, 50, 0.6f, img.cols, img.rows);
  const int e_b = 21;
  kps.clear();
  for (const auto & k : ssc) {
    if (k.pt.x >= e_b && k.pt.y >= e_b && k.pt.x <= img.cols - e_b &&
        k.pt.y <= img.rows - e_b) {
      kps.push_back(k);
    }
  }
  const double sms = ms_since(t0);
  t0 = clock_t_::now();
  orb->compute(img, kps, desc);
  if (orb_ms) {
    *orb_ms = dms + ms_since(t0);
  }
  if (sel_ms) {
    *sel_ms = sms;
  }
}

static void f0_match(
  const cv::Mat & img, std::vector<cv::KeyPoint> & kps, cv::Mat & desc, double * orb_ms)
{
  auto t0 = clock_t_::now();
  make_orb(1000)->detectAndCompute(img, cv::Mat(), kps, desc);
  if (orb_ms) {
    *orb_ms = ms_since(t0);
  }
}

static void f1_shared(
  const cv::Mat & img,
  std::vector<cv::KeyPoint> & init_kps,
  cv::Mat & init_desc,
  std::vector<cv::KeyPoint> & match_kps,
  cv::Mat & match_desc,
  double * orb_ms,
  double * init_sel_ms,
  double * match_sel_ms)
{
  std::vector<cv::KeyPoint> pool_kps;
  cv::Mat pool_desc;
  auto t0 = clock_t_::now();
  make_orb(2000)->detectAndCompute(img, cv::Mat(), pool_kps, pool_desc);
  if (orb_ms) {
    *orb_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  std::vector<int> order(pool_kps.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return pool_kps[static_cast<size_t>(a)].response >
           pool_kps[static_cast<size_t>(b)].response;
  });
  std::vector<cv::KeyPoint> sorted;
  for (int i : order) {
    cv::KeyPoint kp = pool_kps[static_cast<size_t>(i)];
    kp.class_id = i;
    sorted.push_back(kp);
  }
  auto ssc = Ssc(sorted, 50, 0.6f, img.cols, img.rows);
  const int e_b = 21;
  init_kps.clear();
  std::vector<int> rows;
  for (const auto & sk : ssc) {
    if (sk.pt.x < e_b || sk.pt.y < e_b || sk.pt.x > img.cols - e_b ||
        sk.pt.y > img.rows - e_b) {
      continue;
    }
    const int best = sk.class_id;
    if (best < 0 || best >= static_cast<int>(pool_kps.size())) {
      continue;
    }
    init_kps.push_back(pool_kps[static_cast<size_t>(best)]);
    rows.push_back(best);
  }
  init_desc.create(static_cast<int>(rows.size()), pool_desc.cols, pool_desc.type());
  for (size_t i = 0; i < rows.size(); ++i) {
    pool_desc.row(rows[i]).copyTo(init_desc.row(static_cast<int>(i)));
  }
  if (init_sel_ms) {
    *init_sel_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  auto midx = lslam_evidence::select_match_indices_f1t(pool_kps, 1000);
  match_kps.clear();
  match_desc.create(static_cast<int>(midx.size()), pool_desc.cols, pool_desc.type());
  for (size_t i = 0; i < midx.size(); ++i) {
    match_kps.push_back(pool_kps[static_cast<size_t>(midx[i])]);
    pool_desc.row(midx[i]).copyTo(match_desc.row(static_cast<int>(i)));
  }
  if (match_sel_ms) {
    *match_sel_ms = ms_since(t0);
  }
}

static double flann_ms(const cv::Mat & query, const cv::Mat & train)
{
  if (query.empty() || train.empty()) {
    return 0.0;
  }
  cv::FlannBasedMatcher matcher(
    cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2),
    cv::makePtr<cv::flann::SearchParams>(32));
  std::vector<std::vector<cv::DMatch>> knn;
  auto t0 = clock_t_::now();
  matcher.knnMatch(query, train, knn, 2);
  return ms_since(t0);
}

int main(int argc, char ** argv)
{
  const char * img_dir =
    argc > 1 ? argv[1]
             : "artifacts/experiments/lslam-perf-i3a/C1-QUAD/dataset/flight.jsonl.sensors";
  const char * out_csv =
    argc > 2 ? argv[2] : "docs/evidence/lslam-perf-i4c/tables/frontend_benchmarks.csv";
  const int max_imgs = argc > 3 ? std::atoi(argv[3]) : 30;
  const int warm = 2;
  const int reps = 4;

  std::vector<std::string> files;
  for (const auto & e : fs::directory_iterator(img_dir)) {
    if (!e.is_regular_file()) {
      continue;
    }
    const auto ext = e.path().extension().string();
    if (ext == ".png" || ext == ".jpg") {
      files.push_back(e.path().string());
    }
  }
  std::sort(files.begin(), files.end());
  std::vector<std::string> paths;
  const size_t stride = std::max<size_t>(1, files.size() / static_cast<size_t>(max_imgs));
  for (size_t i = 0; i < files.size() && static_cast<int>(paths.size()) < max_imgs;
       i += stride) {
    paths.push_back(files[i]);
  }

  std::vector<double> f0_orb, f0_init_sel, f0_match_orb, f0_flann, f0_comb, f0_match_only;
  std::vector<double> f1_orb, f1_init_sel, f1_match_sel, f1_flann, f1_comb, f1_match_only;
  int n = 0;

  for (const auto & p : paths) {
    cv::Mat img = cv::imread(p, cv::IMREAD_UNCHANGED);
    if (img.empty()) {
      continue;
    }
    cv::Mat gray;
    if (img.channels() == 4) {
      cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
    } else if (img.channels() == 3) {
      cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    } else {
      gray = img;
    }

    // Build a small landmark-like query set from F0 init descriptors.
    std::vector<cv::KeyPoint> qk;
    cv::Mat qdesc;
    f0_init(gray, qk, qdesc, nullptr, nullptr);
    if (qdesc.empty()) {
      continue;
    }
    cv::Mat query = qdesc.rowRange(0, std::min(40, qdesc.rows)).clone();

    for (int r = 0; r < warm + reps; ++r) {
      std::vector<cv::KeyPoint> ik, mk;
      cv::Mat id, md;
      double o = 0, s = 0, mo = 0;
      f0_init(gray, ik, id, &o, &s);
      f0_match(gray, mk, md, &mo);
      const double fl = flann_ms(query, md);
      if (r >= warm) {
        f0_orb.push_back(o);
        f0_init_sel.push_back(s);
        f0_match_orb.push_back(mo);
        f0_flann.push_back(fl);
        f0_comb.push_back(o + s + mo + fl);
        f0_match_only.push_back(mo + fl);
      }

      double o1 = 0, is1 = 0, ms1 = 0;
      f1_shared(gray, ik, id, mk, md, &o1, &is1, &ms1);
      const double fl1 = flann_ms(query, md);
      // Match-only F1 path keeps ORB1000
      double mo1 = 0;
      f0_match(gray, mk, md, &mo1);
      const double fl_mo = flann_ms(query, md);
      if (r >= warm) {
        f1_orb.push_back(o1);
        f1_init_sel.push_back(is1);
        f1_match_sel.push_back(ms1);
        f1_flann.push_back(fl1);
        f1_comb.push_back(o1 + is1 + ms1 + fl1);
        f1_match_only.push_back(mo1 + fl_mo);
      }
    }
    ++n;
  }

  auto emit = [&](std::ostream & out, const char * var, const char * metric,
                  const std::vector<double> & v) {
    auto s = summarize(v);
    out << var << ',' << metric << ',' << n << ',' << s.med << ',' << s.p95 << '\n';
  };

  fs::create_directories(fs::path(out_csv).parent_path());
  std::ofstream out(out_csv);
  out << "variant,metric,n_images,median_ms,p95_ms\n";
  emit(out, "F0", "orb_init_plus_compute", f0_orb);
  emit(out, "F0", "init_select", f0_init_sel);
  emit(out, "F0", "orb_match", f0_match_orb);
  emit(out, "F0", "flann", f0_flann);
  emit(out, "F0", "combined_frontend", f0_comb);
  emit(out, "F0", "match_only", f0_match_only);
  emit(out, "F1_T", "orb_shared2000", f1_orb);
  emit(out, "F1_T", "init_select", f1_init_sel);
  emit(out, "F1_T", "match_downselect", f1_match_sel);
  emit(out, "F1_T", "flann", f1_flann);
  emit(out, "F1_T", "combined_frontend", f1_comb);
  emit(out, "F1_T", "match_only_orb1000", f1_match_only);

  auto s0 = summarize(f0_comb);
  auto s1 = summarize(f1_comb);
  std::printf(
    "images=%d F0_comb med/p95=%.3f/%.3f F1T_comb med/p95=%.3f/%.3f delta=%.3f\n", n,
    s0.med, s0.p95, s1.med, s1.p95, s1.med - s0.med);
  return 0;
}
