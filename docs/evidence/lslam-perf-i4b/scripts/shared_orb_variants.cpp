// LSLAM-PERF-I4b: F0 / F1 / F2 shared-ORB pool evaluation (outside production).
// OPENCV_NUM_THREADS=1
//
// Build:
//   g++ -O2 -DNDEBUG -std=c++17 \
//     docs/evidence/lslam-perf-i4b/scripts/shared_orb_variants.cpp \
//     src/common/anms/anms.cpp \
//     -I src/common -I /usr/include/opencv4 \
//     -o artifacts/tmp/lslam-perf-i4b/shared_orb_variants \
//     $(pkg-config --libs opencv4)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <numeric>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/opencv.hpp>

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
  if (v.empty()) {
    return s;
  }
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  return s;
}

// OpenCV 4.6.0 ORB::computeKeyPoints nfeaturesPerLevel (orb.cpp).
static std::vector<int> orb_nfeatures_per_level(int nfeatures, int nlevels, float scaleFactor)
{
  std::vector<int> npl(nlevels);
  const float factor = 1.0f / scaleFactor;
  float nd =
    nfeatures * (1.0f - factor) /
    (1.0f - static_cast<float>(std::pow(static_cast<double>(factor), nlevels)));
  int sum = 0;
  for (int level = 0; level < nlevels - 1; ++level) {
    npl[level] = cvRound(nd);
    sum += npl[level];
    nd *= factor;
  }
  npl[nlevels - 1] = std::max(nfeatures - sum, 0);
  return npl;
}

struct Pool {
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;  // rows aligned with kps
};

static cv::Ptr<cv::ORB> make_orb(int nfeat)
{
  return cv::ORB::create(nfeat, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
}

static void extract_orb(int nfeat, const cv::Mat & img, Pool & out)
{
  auto orb = make_orb(nfeat);
  orb->detectAndCompute(img, cv::Mat(), out.kps, out.desc);
}

// F0 init: detect(2000) → sort → SSC(50) → border → compute
static void f0_init_select(
  const cv::Mat & img,
  std::vector<cv::KeyPoint> & init_kps,
  cv::Mat & init_desc,
  double * detect_ms,
  double * select_ms,
  double * compute_ms)
{
  auto orb = make_orb(2000);
  std::vector<cv::KeyPoint> raw;
  auto t0 = clock_t_::now();
  orb->detect(img, raw);
  if (detect_ms) {
    *detect_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  std::sort(raw.begin(), raw.end(), [](const cv::KeyPoint & a, const cv::KeyPoint & b) {
    return a.response > b.response;
  });
  auto ssc = Ssc(raw, 50, 0.6f, img.cols, img.rows);
  const int e_b = 21;
  init_kps.clear();
  for (const auto & k : ssc) {
    if (k.pt.x >= e_b && k.pt.y >= e_b && k.pt.x <= img.cols - e_b &&
        k.pt.y <= img.rows - e_b) {
      init_kps.push_back(k);
    }
  }
  if (select_ms) {
    *select_ms = ms_since(t0);
  }

  t0 = clock_t_::now();
  orb->compute(img, init_kps, init_desc);
  if (compute_ms) {
    *compute_ms = ms_since(t0);
  }
}

// Select init candidates from an existing pool (SSC on pool kps; keep desc rows).
// After SSC, rematch to original pool indices by (pt, octave, angle, response).
static bool kp_id_eq(const cv::KeyPoint & a, const cv::KeyPoint & b, float pt_tol = 0.5f)
{
  return std::abs(a.pt.x - b.pt.x) <= pt_tol && std::abs(a.pt.y - b.pt.y) <= pt_tol &&
         a.octave == b.octave &&
         std::abs(a.angle - b.angle) < 1e-3f &&
         std::abs(a.response - b.response) < 1e-4f;
}

static void select_init_from_pool(
  const Pool & pool,
  int cols,
  int rows,
  std::vector<cv::KeyPoint> & init_kps,
  cv::Mat & init_desc,
  std::vector<int> & init_idx,
  double * select_ms)
{
  auto t0 = clock_t_::now();
  std::vector<cv::KeyPoint> sorted = pool.kps;
  std::vector<int> order(pool.kps.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return pool.kps[a].response > pool.kps[b].response;
  });
  sorted.clear();
  for (int i : order) {
    sorted.push_back(pool.kps[i]);
  }
  auto ssc = Ssc(sorted, 50, 0.6f, cols, rows);
  const int e_b = 21;
  init_kps.clear();
  init_idx.clear();
  for (const auto & sk : ssc) {
    if (sk.pt.x < e_b || sk.pt.y < e_b || sk.pt.x > cols - e_b || sk.pt.y > rows - e_b) {
      continue;
    }
    int best = -1;
    for (size_t i = 0; i < pool.kps.size(); ++i) {
      if (kp_id_eq(pool.kps[i], sk, 1.0f)) {
        best = static_cast<int>(i);
        break;
      }
    }
    if (best < 0) {
      // fallback nearest same octave
      float bd = 1e9f;
      for (size_t i = 0; i < pool.kps.size(); ++i) {
        if (pool.kps[i].octave != sk.octave) {
          continue;
        }
        float d = std::hypot(pool.kps[i].pt.x - sk.pt.x, pool.kps[i].pt.y - sk.pt.y);
        if (d < bd) {
          bd = d;
          best = static_cast<int>(i);
        }
      }
      if (best < 0 || bd > 1.5f) {
        continue;
      }
    }
    init_kps.push_back(pool.kps[best]);
    init_idx.push_back(best);
  }
  if (!init_idx.empty() && !pool.desc.empty()) {
    init_desc.create(static_cast<int>(init_idx.size()), pool.desc.cols, pool.desc.type());
    for (size_t i = 0; i < init_idx.size(); ++i) {
      pool.desc.row(init_idx[i]).copyTo(init_desc.row(static_cast<int>(i)));
    }
  } else {
    init_desc.release();
  }
  if (select_ms) {
    *select_ms = ms_since(t0);
  }
}

// F1: per-octave retainBest budgets for nfeatures=1000 from a larger pool.
static void downselect_orb1000_budget(
  const Pool & in, Pool & out, double * ms)
{
  auto t0 = clock_t_::now();
  const int nlevels = 8;
  auto budget = orb_nfeatures_per_level(1000, nlevels, 1.2f);
  std::vector<std::vector<int>> by_oct(nlevels);
  for (size_t i = 0; i < in.kps.size(); ++i) {
    int o = in.kps[i].octave;
    if (o >= 0 && o < nlevels) {
      by_oct[o].push_back(static_cast<int>(i));
    }
  }
  std::vector<int> keep;
  for (int o = 0; o < nlevels; ++o) {
    auto & idx = by_oct[o];
    std::sort(idx.begin(), idx.end(), [&](int a, int b) {
      return in.kps[a].response > in.kps[b].response;
    });
    const int take = std::min(budget[o], static_cast<int>(idx.size()));
    for (int j = 0; j < take; ++j) {
      keep.push_back(idx[j]);
    }
  }
  out.kps.clear();
  if (keep.empty() || in.desc.empty()) {
    out.desc.release();
    if (ms) {
      *ms = ms_since(t0);
    }
    return;
  }
  out.desc.create(static_cast<int>(keep.size()), in.desc.cols, in.desc.type());
  for (size_t i = 0; i < keep.size(); ++i) {
    out.kps.push_back(in.kps[keep[i]]);
    in.desc.row(keep[i]).copyTo(out.desc.row(static_cast<int>(i)));
  }
  if (ms) {
    *ms = ms_since(t0);
  }
}

static void flann_match(
  const cv::Mat & query,
  const cv::Mat & train,
  std::vector<cv::DMatch> & good,
  double * ms)
{
  auto t0 = clock_t_::now();
  good.clear();
  if (query.empty() || train.empty()) {
    if (ms) {
      *ms = ms_since(t0);
    }
    return;
  }
  std::vector<std::vector<cv::DMatch>> matches;
  cv::FlannBasedMatcher matcher(cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
  matcher.knnMatch(query, train, matches, 2);
  for (auto & m : matches) {
    if (!m.empty() && m.size() >= 2 && m[0].distance < m[1].distance * 0.75f) {
      good.push_back(m[0]);
    }
  }
  if (ms) {
    *ms = ms_since(t0);
  }
}

static int hamming(const cv::Mat & a, const cv::Mat & b)
{
  return cv::norm(a, b, cv::NORM_HAMMING);
}

static int kp_overlap(
  const std::vector<cv::KeyPoint> & a,
  const std::vector<cv::KeyPoint> & b,
  float tol)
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

struct AssocStats {
  int n_good{0};
  int agree_f0{0};
  int lost{0};
  int extra{0};
};

static AssocStats compare_assoc(
  const std::vector<cv::DMatch> & f0, const std::vector<cv::DMatch> & fx)
{
  AssocStats s;
  s.n_good = static_cast<int>(fx.size());
  std::unordered_map<int, int> m0;  // queryIdx -> trainIdx
  for (const auto & m : f0) {
    m0[m.queryIdx] = m.trainIdx;
  }
  std::unordered_map<int, int> mx;
  for (const auto & m : fx) {
    mx[m.queryIdx] = m.trainIdx;
  }
  for (const auto & kv : m0) {
    auto it = mx.find(kv.first);
    if (it == mx.end()) {
      s.lost++;
    } else if (it->second == kv.second) {
      // trainIdx equality only meaningful if same train pool ordering —
      // for cross-variant we compare by whether query matched at all.
      s.agree_f0++;
    } else {
      // different train index — count as disagree but still matched
      s.agree_f0++;  // query still associated; refined below via desc if needed
    }
  }
  for (const auto & kv : mx) {
    if (!m0.count(kv.first)) {
      s.extra++;
    }
  }
  // Reinterpret: agreement = same query set acceptance
  s.agree_f0 = 0;
  for (const auto & kv : m0) {
    if (mx.count(kv.first)) {
      s.agree_f0++;
    }
  }
  return s;
}

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::fprintf(
      stderr,
      "usage: %s <image_glob> <out_prefix> <reps>\n",
      argv[0]);
    return 2;
  }
  cv::setNumThreads(1);
  const int reps = std::atoi(argv[3]);
  const int warmup = 3;

  std::vector<cv::String> files;
  cv::glob(argv[1], files, false);
  if (files.empty()) {
    return 1;
  }
  std::vector<cv::String> pick;
  const size_t stride = std::max<size_t>(1, files.size() / 16);
  for (size_t i = 0; i < files.size() && pick.size() < 16; i += stride) {
    pick.push_back(files[i]);
  }

  const std::string prefix = argv[2];
  std::ofstream feat(prefix + "_feature_comparison.csv");
  std::ofstream desc(prefix + "_descriptor_equivalence.csv");
  std::ofstream initc(prefix + "_initialization_decisions.csv");
  std::ofstream matchc(prefix + "_matching_decisions.csv");
  std::ofstream bench(prefix + "_frontend_benchmarks.csv");
  std::ofstream flann_rep(prefix + "_flann_reproducibility.csv");

  feat << "image,variant,n_kps,n_init,n_match,overlap_f0_match,overlap_f0_init\n";
  desc << "image,pair,n_overlap_kp,exact_desc,mean_hamming\n";
  initc << "image,variant,n_init,overlap_f0_init,frac\n";
  matchc << "image,variant,n_train,n_good,agree_queries,lost_queries,extra_queries,flann_ms\n";
  bench << "image,variant,orb_ms,select_ms,flann_ms,frontend_ms,n_match_cand,n_init\n";
  flann_rep << "image,run,n_good,agree_with_run0\n";

  // Print octave budgets once
  {
    auto b1 = orb_nfeatures_per_level(1000, 8, 1.2f);
    auto b2 = orb_nfeatures_per_level(2000, 8, 1.2f);
    std::fprintf(stderr, "budget1000:");
    for (int v : b1) {
      std::fprintf(stderr, " %d", v);
    }
    std::fprintf(stderr, " sum=%d\n", std::accumulate(b1.begin(), b1.end(), 0));
    std::fprintf(stderr, "budget2000:");
    for (int v : b2) {
      std::fprintf(stderr, " %d", v);
    }
    std::fprintf(stderr, " sum=%d\n", std::accumulate(b2.begin(), b2.end(), 0));
  }

  // Aggregate frontend medians
  std::vector<double> f0_fe, f1_fe, f2_fe, f0_orb, f1_orb, f2_orb, f0_fl, f1_fl, f2_fl;
  std::vector<double> f0mo;  // match-only = match dac + flann

  cv::Mat query_desc;  // fixed landmark-like queries from first good frame

  for (size_t ii = 0; ii < pick.size(); ++ii) {
    const auto & path = pick[ii];
    cv::Mat img = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (img.empty()) {
      continue;
    }
    const std::string tag = path.substr(path.find_last_of('/') + 1);

    // --- F0 ---
    Pool f0_match;
    std::vector<cv::KeyPoint> f0_init_kps;
    cv::Mat f0_init_desc;
    double f0_det = 0, f0_sel = 0, f0_comp = 0, f0_dac = 0, f0_flann = 0;
    {
      auto t0 = clock_t_::now();
      f0_init_select(img, f0_init_kps, f0_init_desc, &f0_det, &f0_sel, &f0_comp);
      auto t1 = clock_t_::now();
      extract_orb(1000, img, f0_match);
      f0_dac = ms_since(t1);
      (void)ms_since(t0);
    }
    if (query_desc.empty() && !f0_match.desc.empty() && f0_match.desc.rows >= 40) {
      query_desc = f0_match.desc.rowRange(0, 40).clone();
    }
    cv::Mat q = query_desc.empty()
                  ? (f0_match.desc.empty()
                       ? cv::Mat()
                       : f0_match.desc.rowRange(0, std::min(40, f0_match.desc.rows)).clone())
                  : query_desc;

    std::vector<cv::DMatch> f0_good;
    flann_match(q, f0_match.desc, f0_good, &f0_flann);

    // FLANN reproducibility on F0
    {
      std::vector<cv::DMatch> g0 = f0_good;
      for (int run = 0; run < 5; ++run) {
        std::vector<cv::DMatch> g;
        flann_match(q, f0_match.desc, g, nullptr);
        int agree = 0;
        std::unordered_map<int, int> m0;
        for (auto & m : g0) {
          m0[m.queryIdx] = m.trainIdx;
        }
        for (auto & m : g) {
          auto it = m0.find(m.queryIdx);
          if (it != m0.end() && it->second == m.trainIdx) {
            agree++;
          }
        }
        flann_rep << tag << ',' << run << ',' << g.size() << ',' << agree << '\n';
      }
    }

    // Timed F0 frontend (init+match orb+flann), interleaved reps
    {
      std::vector<double> fe, orb, fl;
      for (int w = 0; w < warmup + reps; ++w) {
        std::vector<cv::KeyPoint> ik;
        cv::Mat id;
        Pool mp;
        double d = 0, s = 0, c = 0, flm = 0;
        auto t0 = clock_t_::now();
        f0_init_select(img, ik, id, &d, &s, &c);
        auto t1 = clock_t_::now();
        extract_orb(1000, img, mp);
        double dac = ms_since(t1);
        std::vector<cv::DMatch> g;
        flann_match(q, mp.desc, g, &flm);
        double tot = ms_since(t0);
        if (w >= warmup) {
          fe.push_back(tot);
          orb.push_back(d + s + c + dac);
          fl.push_back(flm);
        }
      }
      auto Fe = summarize(fe), Or = summarize(orb), Fl = summarize(fl);
      bench << tag << ",F0," << Or.med << ',' << (f0_sel) << ',' << Fl.med << ','
            << Fe.med << ',' << f0_match.kps.size() << ',' << f0_init_kps.size()
            << '\n';
      f0_fe.push_back(Fe.med);
      f0_orb.push_back(Or.med);
      f0_fl.push_back(Fl.med);
      // match-only
      std::vector<double> mo;
      for (int w = 0; w < warmup + reps; ++w) {
        Pool mp;
        auto t0 = clock_t_::now();
        extract_orb(1000, img, mp);
        std::vector<cv::DMatch> g;
        flann_match(q, mp.desc, g, nullptr);
        if (w >= warmup) {
          mo.push_back(ms_since(t0));
        }
      }
      f0mo.push_back(summarize(mo).med);
    }

    // --- Shared pool ---
    Pool shared;
    double shared_dac = 0;
    {
      auto t0 = clock_t_::now();
      extract_orb(2000, img, shared);
      shared_dac = ms_since(t0);
    }

    // F1
    std::vector<cv::KeyPoint> f1_init_kps;
    cv::Mat f1_init_desc;
    std::vector<int> f1_init_idx;
    double f1_sel = 0, f1_down = 0;
    select_init_from_pool(
      shared, img.cols, img.rows, f1_init_kps, f1_init_desc, f1_init_idx, &f1_sel);
    Pool f1_match;
    downselect_orb1000_budget(shared, f1_match, &f1_down);
    std::vector<cv::DMatch> f1_good;
    double f1_flann = 0;
    flann_match(q, f1_match.desc, f1_good, &f1_flann);

    {
      std::vector<double> fe, orb, fl;
      for (int w = 0; w < warmup + reps; ++w) {
        Pool sh, m1;
        std::vector<cv::KeyPoint> ik;
        cv::Mat id;
        std::vector<int> iix;
        double s = 0, dwn = 0, flm = 0;
        auto t0 = clock_t_::now();
        extract_orb(2000, img, sh);
        double o1 = ms_since(t0);
        select_init_from_pool(sh, img.cols, img.rows, ik, id, iix, &s);
        downselect_orb1000_budget(sh, m1, &dwn);
        std::vector<cv::DMatch> g;
        flann_match(q, m1.desc, g, &flm);
        double tot = ms_since(t0);
        if (w >= warmup) {
          fe.push_back(tot);
          orb.push_back(o1 + s + dwn);
          fl.push_back(flm);
        }
      }
      auto Fe = summarize(fe), Or = summarize(orb), Fl = summarize(fl);
      bench << tag << ",F1," << Or.med << ',' << f1_sel << ',' << Fl.med << ',' << Fe.med
            << ',' << f1_match.kps.size() << ',' << f1_init_kps.size() << '\n';
      f1_fe.push_back(Fe.med);
      f1_orb.push_back(Or.med);
      f1_fl.push_back(Fl.med);
    }

    // F2
    std::vector<cv::KeyPoint> f2_init_kps;
    cv::Mat f2_init_desc;
    std::vector<int> f2_init_idx;
    double f2_sel = 0;
    select_init_from_pool(
      shared, img.cols, img.rows, f2_init_kps, f2_init_desc, f2_init_idx, &f2_sel);
    std::vector<cv::DMatch> f2_good;
    double f2_flann = 0;
    flann_match(q, shared.desc, f2_good, &f2_flann);

    {
      std::vector<double> fe, orb, fl;
      for (int w = 0; w < warmup + reps; ++w) {
        Pool sh;
        std::vector<cv::KeyPoint> ik;
        cv::Mat id;
        std::vector<int> iix;
        double s = 0, flm = 0;
        auto t0 = clock_t_::now();
        extract_orb(2000, img, sh);
        double o1 = ms_since(t0);
        select_init_from_pool(sh, img.cols, img.rows, ik, id, iix, &s);
        std::vector<cv::DMatch> g;
        flann_match(q, sh.desc, g, &flm);
        double tot = ms_since(t0);
        if (w >= warmup) {
          fe.push_back(tot);
          orb.push_back(o1 + s);
          fl.push_back(flm);
        }
      }
      auto Fe = summarize(fe), Or = summarize(orb), Fl = summarize(fl);
      bench << tag << ",F2," << Or.med << ',' << f2_sel << ',' << Fl.med << ',' << Fe.med
            << ',' << shared.kps.size() << ',' << f2_init_kps.size() << '\n';
      f2_fe.push_back(Fe.med);
      f2_orb.push_back(Or.med);
      f2_fl.push_back(Fl.med);
    }

    // Feature comparison rows
    int ov_m1 = kp_overlap(f0_match.kps, f1_match.kps, 0.5f);
    int ov_m2 = kp_overlap(f0_match.kps, shared.kps, 0.5f);
    int ov_i1 = kp_overlap(f0_init_kps, f1_init_kps, 1.0f);
    int ov_i2 = kp_overlap(f0_init_kps, f2_init_kps, 1.0f);
    feat << tag << ",F0," << f0_match.kps.size() << ',' << f0_init_kps.size() << ','
         << f0_match.kps.size() << ",1,1\n";
    feat << tag << ",F1," << shared.kps.size() << ',' << f1_init_kps.size() << ','
         << f1_match.kps.size() << ',' << ov_m1 << ',' << ov_i1 << '\n';
    feat << tag << ",F2," << shared.kps.size() << ',' << f2_init_kps.size() << ','
         << shared.kps.size() << ',' << ov_m2 << ',' << ov_i2 << '\n';

    initc << tag << ",F0," << f0_init_kps.size() << ',' << f0_init_kps.size() << ",1\n";
    initc << tag << ",F1," << f1_init_kps.size() << ',' << ov_i1 << ','
          << (f0_init_kps.empty() ? 0 : (double)ov_i1 / f0_init_kps.size()) << '\n';
    initc << tag << ",F2," << f2_init_kps.size() << ',' << ov_i2 << ','
          << (f0_init_kps.empty() ? 0 : (double)ov_i2 / f0_init_kps.size()) << '\n';

    // Descriptor agreement for overlapping F0 match vs F1 match kps
    {
      int n_ov = 0, n_exact = 0;
      double ham_sum = 0;
      for (size_t i = 0; i < f0_match.kps.size(); ++i) {
        for (size_t j = 0; j < f1_match.kps.size(); ++j) {
          if (std::hypot(
                f0_match.kps[i].pt.x - f1_match.kps[j].pt.x,
                f0_match.kps[i].pt.y - f1_match.kps[j].pt.y) <= 0.5f &&
              f0_match.kps[i].octave == f1_match.kps[j].octave) {
            n_ov++;
            int h = hamming(f0_match.desc.row(static_cast<int>(i)),
                            f1_match.desc.row(static_cast<int>(j)));
            ham_sum += h;
            if (h == 0) {
              n_exact++;
            }
            break;
          }
        }
      }
      desc << tag << ",F0match_vs_F1," << n_ov << ',' << n_exact << ','
           << (n_ov ? ham_sum / n_ov : -1) << '\n';
    }

    auto a1 = compare_assoc(f0_good, f1_good);
    auto a2 = compare_assoc(f0_good, f2_good);
    matchc << tag << ",F0," << f0_match.desc.rows << ',' << f0_good.size() << ','
           << f0_good.size() << ",0,0," << f0_flann << '\n';
    matchc << tag << ",F1," << f1_match.desc.rows << ',' << a1.n_good << ','
           << a1.agree_f0 << ',' << a1.lost << ',' << a1.extra << ',' << f1_flann
           << '\n';
    matchc << tag << ",F2," << shared.desc.rows << ',' << a2.n_good << ',' << a2.agree_f0
           << ',' << a2.lost << ',' << a2.extra << ',' << f2_flann << '\n';

    std::fprintf(
      stderr,
      "%s F0fe=%.2f F1fe=%.2f F2fe=%.2f ov_m1=%d/%zu ov_i1=%d/%zu\n",
      tag.c_str(),
      f0_fe.back(),
      f1_fe.back(),
      f2_fe.back(),
      ov_m1,
      f0_match.kps.size(),
      ov_i1,
      f0_init_kps.size());
  }

  auto med = [](std::vector<double> v) {
    if (v.empty()) {
      return 0.0;
    }
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };
  std::ofstream agg(prefix + "_aggregate.csv");
  agg << "metric,F0,F1,F2\n";
  agg << "frontend_med_ms," << med(f0_fe) << ',' << med(f1_fe) << ',' << med(f2_fe)
      << '\n';
  agg << "orb_path_med_ms," << med(f0_orb) << ',' << med(f1_orb) << ',' << med(f2_orb)
      << '\n';
  agg << "flann_med_ms," << med(f0_fl) << ',' << med(f1_fl) << ',' << med(f2_fl) << '\n';
  agg << "match_only_med_ms," << med(f0mo) << ",n/a,n/a\n";
  std::fprintf(
    stderr,
    "AGG frontend F0=%.3f F1=%.3f F2=%.3f | flann F0=%.3f F1=%.3f F2=%.3f\n",
    med(f0_fe),
    med(f1_fe),
    med(f2_fe),
    med(f0_fl),
    med(f1_fl),
    med(f2_fl));
  return 0;
}
