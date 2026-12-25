// LSLAM-PERF-I4a: isolated ORB / match / init front-end microbenchmarks.
// Mirrors production parameterizations from:
//   ekf_visual_aux_methods.cpp  ORB(2000,...) detect + SSC + compute
//   ekf_visual_match_feats.cpp  ORB(1000,...) detectAndCompute + FLANN-LSH knn
//
// Build:
//   g++ -O2 -DNDEBUG -std=c++17 \
//     docs/evidence/lslam-perf-i4a/scripts/orb_frontend_bench.cpp \
//     src/common/anms/anms.cpp \
//     -I src/common -I /usr/include/opencv4 \
//     -o artifacts/tmp/lslam-perf-i4a/orb_frontend_bench \
//     $(pkg-config --libs opencv4)
//
// Run with OPENCV_NUM_THREADS=1.

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

#include "anms/anms.h"

using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0};
};

static Stats summarize(std::vector<double> & v)
{
  std::sort(v.begin(), v.end());
  Stats s;
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  return s;
}

// Production SSC settings: Images_number_candidate_points_detected=50, tol=0.6
static void production_init_orb(
  const cv::Mat & img,
  std::vector<cv::KeyPoint> & out_pts,
  cv::Mat & out_desc,
  double * detect_ms,
  double * select_ms,
  double * compute_ms)
{
  auto t0 = clock_t_::now();
  cv::Ptr<cv::ORB> det =
    cv::ORB::create(2000, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
  std::vector<cv::KeyPoint> kps;
  det->detect(img, kps);
  if (detect_ms) {
    *detect_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  std::vector<cv::KeyPoint> sorted = kps;
  std::sort(sorted.begin(), sorted.end(),
            [](const cv::KeyPoint & a, const cv::KeyPoint & b) {
              return a.response > b.response;
            });
  std::vector<cv::KeyPoint> ssc = Ssc(sorted, 50, 0.6f, img.cols, img.rows);
  // Border filter only (no mapped-feature exclusion in isolated bench).
  const int e_b = 21;
  out_pts.clear();
  for (const auto & k : ssc) {
    if (k.pt.x >= e_b && k.pt.y >= e_b && k.pt.x <= img.cols - e_b &&
        k.pt.y <= img.rows - e_b) {
      out_pts.push_back(k);
    }
  }
  if (select_ms) {
    *select_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  det->compute(img, out_pts, out_desc);
  if (compute_ms) {
    *compute_ms = ms_since(t0);
  }
}

static void production_match_orb(
  const cv::Mat & img,
  std::vector<cv::KeyPoint> & out_pts,
  cv::Mat & out_desc,
  double * dac_ms)
{
  auto t0 = clock_t_::now();
  cv::Ptr<cv::ORB> det =
    cv::ORB::create(1000, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
  det->detectAndCompute(img, cv::Mat(), out_pts, out_desc);
  if (dac_ms) {
    *dac_ms = ms_since(t0);
  }
}

static void flann_knn(
  const cv::Mat & query,
  const cv::Mat & target,
  std::vector<cv::DMatch> & good,
  double * ms)
{
  auto t0 = clock_t_::now();
  std::vector<std::vector<cv::DMatch>> matches;
  cv::FlannBasedMatcher matcher(
    cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
  matcher.knnMatch(query, target, matches, 2);
  good.clear();
  for (auto & m : matches) {
    if (!m.empty() && m.size() > 1 && m[0].distance < m[1].distance * 0.75f) {
      good.push_back(m[0]);
    } else if (!m.empty() && m.size() == 1) {
      // production only accepts when !empty then ratio with [1] — skip singles
    }
  }
  // Match production ratio test exactly:
  good.clear();
  for (auto & m : matches) {
    if (!m.empty() && m.size() >= 2 &&
        m[0].distance < m[1].distance * 0.75f) {
      good.push_back(m[0]);
    }
  }
  if (ms) {
    *ms = ms_since(t0);
  }
}

// Candidate: one ORB(2000) detectAndCompute; init uses SSC on those kps
// (descriptors already present — subset rows); match uses full set.
static void candidate_shared_orb2000(
  const cv::Mat & img,
  std::vector<cv::KeyPoint> & init_pts,
  cv::Mat & init_desc,
  std::vector<cv::KeyPoint> & match_pts,
  cv::Mat & match_desc,
  double * dac_ms,
  double * select_ms)
{
  auto t0 = clock_t_::now();
  cv::Ptr<cv::ORB> det =
    cv::ORB::create(2000, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
  det->detectAndCompute(img, cv::Mat(), match_pts, match_desc);
  if (dac_ms) {
    *dac_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  std::vector<int> sorted_idx(match_pts.size());
  std::iota(sorted_idx.begin(), sorted_idx.end(), 0);
  std::sort(sorted_idx.begin(), sorted_idx.end(), [&](int a, int b) {
    return match_pts[a].response > match_pts[b].response;
  });
  std::vector<cv::KeyPoint> sorted;
  sorted.reserve(match_pts.size());
  for (int i : sorted_idx) {
    sorted.push_back(match_pts[i]);
  }
  // SSC on keypoints — then map back to original indices for descriptor rows.
  // Approximate: re-run SSC and match by position (Class C / not exact).
  std::vector<cv::KeyPoint> ssc = Ssc(sorted, 50, 0.6f, img.cols, img.rows);
  const int e_b = 21;
  init_pts.clear();
  std::vector<int> rows;
  for (const auto & sk : ssc) {
    if (sk.pt.x < e_b || sk.pt.y < e_b || sk.pt.x > img.cols - e_b ||
        sk.pt.y > img.rows - e_b) {
      continue;
    }
    // find original index by nearest among sorted
    int best = -1;
    float bd = 1e9f;
    for (size_t j = 0; j < sorted.size(); ++j) {
      float d = std::hypot(sorted[j].pt.x - sk.pt.x, sorted[j].pt.y - sk.pt.y);
      if (d < bd) {
        bd = d;
        best = sorted_idx[j];
      }
    }
    if (best >= 0 && bd < 0.5f) {
      init_pts.push_back(match_pts[best]);
      rows.push_back(best);
    }
  }
  if (!rows.empty()) {
    init_desc.create(static_cast<int>(rows.size()), match_desc.cols, match_desc.type());
    for (size_t i = 0; i < rows.size(); ++i) {
      match_desc.row(rows[i]).copyTo(init_desc.row(static_cast<int>(i)));
    }
  } else {
    init_desc.release();
  }
  if (select_ms) {
    *select_ms = ms_since(t0);
  }
}

static int kp_exact_overlap(
  const std::vector<cv::KeyPoint> & a, const std::vector<cv::KeyPoint> & b, float tol)
{
  int n = 0;
  for (const auto & ka : a) {
    for (const auto & kb : b) {
      if (std::hypot(ka.pt.x - kb.pt.x, ka.pt.y - kb.pt.y) <= tol &&
          ka.octave == kb.octave) {
        ++n;
        break;
      }
    }
  }
  return n;
}

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <image_glob_or_dir> <out.csv> [reps]\n", argv[0]);
    return 2;
  }
  cv::setNumThreads(1);
  const int reps = (argc > 3) ? std::atoi(argv[3]) : 40;
  const int warmup = 4;

  std::vector<cv::String> files;
  cv::glob(argv[1], files, false);
  if (files.empty()) {
    std::fprintf(stderr, "no images\n");
    return 1;
  }
  // Cap to a representative subset.
  std::vector<cv::String> pick;
  const size_t stride = std::max<size_t>(1, files.size() / 12);
  for (size_t i = 0; i < files.size() && pick.size() < 12; i += stride) {
    pick.push_back(files[i]);
  }

  std::ofstream out(argv[2]);
  out << "image,op,med_ms,p95_ms,n_kp,extra\n";

  std::vector<double> init_total, match_total, both_total, shared_total;
  std::vector<double> init_det, init_sel, init_comp, match_dac, flann_ms, gray_ms;
  std::vector<double> shared_dac, shared_sel;
  int equiv_init_overlap_sum = 0, equiv_init_n = 0;
  int equiv_match_same_n = 0, equiv_match_cases = 0;

  for (const auto & path : pick) {
    cv::Mat bgra = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (bgra.empty()) {
      continue;
    }
    cv::Mat gray;
    auto tg = clock_t_::now();
    if (bgra.channels() == 4) {
      cv::cvtColor(bgra, gray, cv::COLOR_BGRA2GRAY);
    } else if (bgra.channels() == 3) {
      cv::cvtColor(bgra, gray, cv::COLOR_BGR2GRAY);
    } else {
      gray = bgra;
    }
    const double gms = ms_since(tg);
    // Production passes frame->image directly (often BGRA) — bench both.
    cv::Mat img = bgra;  // match production input

    auto run_samples = [&](auto && fn) {
      std::vector<double> s;
      for (int w = 0; w < warmup + reps; ++w) {
        double ms = 0;
        fn(&ms);
        if (w >= warmup) {
          s.push_back(ms);
        }
      }
      return summarize(s);
    };

    // Init path
    {
      std::vector<double> tot, det, sel, comp;
      int nkp = 0;
      for (int w = 0; w < warmup + reps; ++w) {
        std::vector<cv::KeyPoint> pts;
        cv::Mat desc;
        double d = 0, s = 0, c = 0;
        auto t0 = clock_t_::now();
        production_init_orb(img, pts, desc, &d, &s, &c);
        double t = ms_since(t0);
        if (w >= warmup) {
          tot.push_back(t);
          det.push_back(d);
          sel.push_back(s);
          comp.push_back(c);
          nkp = static_cast<int>(pts.size());
        }
      }
      auto St = summarize(tot), Sd = summarize(det), Ss = summarize(sel),
           Sc = summarize(comp);
      out << path << ",init_total," << St.med << ',' << St.p95 << ',' << nkp << ",\n";
      out << path << ",init_detect," << Sd.med << ',' << Sd.p95 << ',' << nkp << ",\n";
      out << path << ",init_select," << Ss.med << ',' << Ss.p95 << ',' << nkp << ",\n";
      out << path << ",init_compute," << Sc.med << ',' << Sc.p95 << ',' << nkp << ",\n";
      init_total.push_back(St.med);
      init_det.push_back(Sd.med);
      init_sel.push_back(Ss.med);
      init_comp.push_back(Sc.med);
    }

    // Match path
    {
      std::vector<double> tot;
      int nkp = 0;
      for (int w = 0; w < warmup + reps; ++w) {
        std::vector<cv::KeyPoint> pts;
        cv::Mat desc;
        double d = 0;
        auto t0 = clock_t_::now();
        production_match_orb(img, pts, desc, &d);
        double t = ms_since(t0);
        if (w >= warmup) {
          tot.push_back(t);
          nkp = static_cast<int>(pts.size());
        }
      }
      auto St = summarize(tot);
      out << path << ",match_detectAndCompute," << St.med << ',' << St.p95 << ','
          << nkp << ",\n";
      match_total.push_back(St.med);
      match_dac.push_back(St.med);
    }

    // Combined sequential (production order)
    {
      std::vector<double> tot;
      for (int w = 0; w < warmup + reps; ++w) {
        std::vector<cv::KeyPoint> ip, mp;
        cv::Mat id, md;
        auto t0 = clock_t_::now();
        production_init_orb(img, ip, id, nullptr, nullptr, nullptr);
        production_match_orb(img, mp, md, nullptr);
        double t = ms_since(t0);
        if (w >= warmup) {
          tot.push_back(t);
        }
      }
      auto St = summarize(tot);
      out << path << ",both_sequential," << St.med << ',' << St.p95 << ",0,\n";
      both_total.push_back(St.med);
    }

    // Shared candidate (Class C / experimental)
    {
      std::vector<double> tot;
      for (int w = 0; w < warmup + reps; ++w) {
        std::vector<cv::KeyPoint> ip, mp;
        cv::Mat id, md;
        double d = 0, s = 0;
        auto t0 = clock_t_::now();
        candidate_shared_orb2000(img, ip, id, mp, md, &d, &s);
        double t = ms_since(t0);
        if (w >= warmup) {
          tot.push_back(t);
        }
      }
      auto St = summarize(tot);
      out << path << ",shared_orb2000," << St.med << ',' << St.p95 << ",0,\n";
      shared_total.push_back(St.med);
    }

    // FLANN cost with synthetic landmark descriptors = match candidates subset
    {
      std::vector<cv::KeyPoint> mp;
      cv::Mat md;
      production_match_orb(img, mp, md, nullptr);
      if (!md.empty() && md.rows >= 20) {
        cv::Mat query = md.rowRange(0, std::min(80, md.rows)).clone();
        std::vector<double> fs;
        for (int w = 0; w < warmup + reps; ++w) {
          std::vector<cv::DMatch> good;
          double m = 0;
          flann_knn(query, md, good, &m);
          if (w >= warmup) {
            fs.push_back(m);
          }
        }
        auto Sf = summarize(fs);
        out << path << ",flann_knn," << Sf.med << ',' << Sf.p95 << ',' << query.rows
            << ",\n";
        flann_ms.push_back(Sf.med);
      }
    }

    // Equivalence: init kps from production vs shared
    {
      std::vector<cv::KeyPoint> ip0, ip1, mp0, mp1;
      cv::Mat id0, id1, md0, md1;
      production_init_orb(img, ip0, id0, nullptr, nullptr, nullptr);
      production_match_orb(img, mp0, md0, nullptr);
      candidate_shared_orb2000(img, ip1, id1, mp1, md1, nullptr, nullptr);
      int ov = kp_exact_overlap(ip0, ip1, 1.0f);
      equiv_init_overlap_sum += ov;
      equiv_init_n += static_cast<int>(ip0.size());
      out << path << ",equiv_init_overlap," << ov << ',' << ip0.size() << ','
          << ip1.size() << ",\n";
      // Match sets: ORB(1000) vs ORB(2000) full — count overlap of mp0 in mp1
      int mov = kp_exact_overlap(mp0, mp1, 0.5f);
      equiv_match_cases++;
      if (mov == static_cast<int>(mp0.size()) && mp0.size() == mp1.size()) {
        equiv_match_same_n++;
      }
      out << path << ",equiv_match_in_shared," << mov << ',' << mp0.size() << ','
          << mp1.size() << ",\n";
    }

    gray_ms.push_back(gms);
    std::fprintf(stderr, "done %s\n", path.c_str());
  }

  auto med = [](std::vector<double> v) {
    if (v.empty()) {
      return 0.0;
    }
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };
  out << "AGG,init_total_med," << med(init_total) << ",0,0,\n";
  out << "AGG,match_dac_med," << med(match_total) << ",0,0,\n";
  out << "AGG,both_seq_med," << med(both_total) << ",0,0,\n";
  out << "AGG,shared_med," << med(shared_total) << ",0,0,\n";
  out << "AGG,flann_med," << med(flann_ms) << ",0,0,\n";
  out << "AGG,gray_cvt_med," << med(gray_ms) << ",0,0,\n";
  out << "AGG,init_detect_med," << med(init_det) << ",0,0,\n";
  out << "AGG,init_select_med," << med(init_sel) << ",0,0,\n";
  out << "AGG,init_compute_med," << med(init_comp) << ",0,0,\n";
  if (equiv_init_n > 0) {
    out << "AGG,init_overlap_frac,"
        << (double)equiv_init_overlap_sum / (double)equiv_init_n << ",0,0,\n";
  }
  std::fprintf(
    stderr,
    "AGG init=%.3f match=%.3f both=%.3f shared=%.3f flann=%.3f\n",
    med(init_total),
    med(match_total),
    med(both_total),
    med(shared_total),
    med(flann_ms));
  return 0;
}
