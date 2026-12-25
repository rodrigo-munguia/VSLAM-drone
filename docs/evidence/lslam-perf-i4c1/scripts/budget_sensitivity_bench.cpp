// LSLAM-PERF-I4c.1: shared ORB feature-budget sensitivity (B0–B5).
// OPENCV_NUM_THREADS=1. Isolated investigation — does not modify production.
//
// Build:
//   g++ -O2 -DNDEBUG -std=c++17 \
//     docs/evidence/lslam-perf-i4c1/scripts/budget_sensitivity_bench.cpp \
//     src/localslam/src/ekf_visual_shared_orb.cpp \
//     src/common/anms/anms.cpp \
//     -I src/localslam/src -I src/common -I /usr/include/opencv4 \
//     -o artifacts/tmp/lslam-perf-i4c1/budget_sensitivity_bench \
//     $(pkg-config --libs opencv4)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/opencv.hpp>

#include "anms/anms.h"
#include "../../lslam-perf-i4c/scripts/f1t_downselect.hpp"

namespace fs = std::filesystem;
using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0}, mean{0};
};
static Stats summarize(std::vector<double> v)
{
  Stats s;
  if (v.empty()) {
    return s;
  }
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  std::sort(v.begin(), v.end());
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  return s;
}

static cv::Ptr<cv::ORB> make_orb(int nfeat)
{
  return cv::ORB::create(nfeat, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
}

static cv::Mat to_gray(const cv::Mat & img)
{
  cv::Mat gray;
  if (img.channels() == 4) {
    cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
  } else if (img.channels() == 3) {
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = img;
  }
  return gray;
}

static uint64_t kp_key(const cv::KeyPoint & k)
{
  const int x = static_cast<int>(std::lround(k.pt.x * 2.0f));
  const int y = static_cast<int>(std::lround(k.pt.y * 2.0f));
  return (static_cast<uint64_t>(k.octave & 0xff) << 48) |
         (static_cast<uint64_t>(static_cast<uint32_t>(x) & 0xffffff) << 24) |
         (static_cast<uint64_t>(static_cast<uint32_t>(y) & 0xffffff));
}

static double set_overlap(
  const std::vector<cv::KeyPoint> & a, const std::vector<cv::KeyPoint> & b)
{
  if (a.empty()) {
    return b.empty() ? 1.0 : 0.0;
  }
  std::vector<uint64_t> kb;
  kb.reserve(b.size());
  for (const auto & k : b) {
    kb.push_back(kp_key(k));
  }
  std::sort(kb.begin(), kb.end());
  int hit = 0;
  for (const auto & k : a) {
    if (std::binary_search(kb.begin(), kb.end(), kp_key(k))) {
      ++hit;
    }
  }
  return static_cast<double>(hit) / static_cast<double>(a.size());
}

enum class MatchPolicy { F1T1000, F1T750, FullPool };

struct Variant {
  const char * id;
  int shared_nfeat;
  MatchPolicy match_pol;
  const char * note;
};

static const Variant kVariants[] = {
  {"B0", 2000, MatchPolicy::F1T1000, "F1-T ref 2000/1000+ties"},
  {"B1", 1500, MatchPolicy::F1T1000, "1500/1000+ties"},
  {"B2", 1200, MatchPolicy::F1T1000, "1200/1000+ties"},
  {"B3", 1000, MatchPolicy::FullPool, "1000/all (no downselect)"},
  {"B4", 1000, MatchPolicy::F1T750, "1000/750+ties"},
  {"B5", 750, MatchPolicy::FullPool, "750/all"},
};

struct Pool {
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
};

struct InitResult {
  std::vector<cv::KeyPoint> before_ssc;
  std::vector<cv::KeyPoint> after_ssc;
  std::vector<cv::KeyPoint> after_border;
  std::vector<cv::KeyPoint> after_exclude;
  cv::Mat desc_after_exclude;
  std::vector<int> pool_rows;
};

struct Spatial {
  int occupied_cells{0};
  int total_cells{0};
  double frac_cells{0};
  double med_nn{0};
  double min_nn{0};
  int quadrants[4]{0, 0, 0, 0};
};

static Spatial spatial_metrics(
  const std::vector<cv::KeyPoint> & kps, int cols, int rows, int grid = 8)
{
  Spatial s;
  s.total_cells = grid * grid;
  std::vector<char> occ(static_cast<size_t>(s.total_cells), 0);
  const float gw = static_cast<float>(cols) / grid;
  const float gh = static_cast<float>(rows) / grid;
  for (const auto & k : kps) {
    int cx = std::min(grid - 1, std::max(0, static_cast<int>(k.pt.x / gw)));
    int cy = std::min(grid - 1, std::max(0, static_cast<int>(k.pt.y / gh)));
    occ[static_cast<size_t>(cy * grid + cx)] = 1;
    int qx = (k.pt.x < cols * 0.5f) ? 0 : 1;
    int qy = (k.pt.y < rows * 0.5f) ? 0 : 1;
    s.quadrants[qy * 2 + qx]++;
  }
  s.occupied_cells = static_cast<int>(std::count(occ.begin(), occ.end(), 1));
  s.frac_cells = static_cast<double>(s.occupied_cells) / s.total_cells;

  std::vector<double> nns;
  for (size_t i = 0; i < kps.size(); ++i) {
    double best = 1e9;
    for (size_t j = 0; j < kps.size(); ++j) {
      if (i == j) {
        continue;
      }
      best = std::min(
        best,
        static_cast<double>(
          std::hypot(kps[i].pt.x - kps[j].pt.x, kps[i].pt.y - kps[j].pt.y)));
    }
    if (best < 1e8) {
      nns.push_back(best);
    }
  }
  if (!nns.empty()) {
    s.min_nn = *std::min_element(nns.begin(), nns.end());
    std::sort(nns.begin(), nns.end());
    s.med_nn = nns[nns.size() / 2];
  }
  return s;
}

static void extract(int nfeat, const cv::Mat & gray, Pool & out, double * orb_ms)
{
  auto t0 = clock_t_::now();
  make_orb(nfeat)->detectAndCompute(gray, cv::Mat(), out.kps, out.desc);
  if (orb_ms) {
    *orb_ms = ms_since(t0);
  }
}

static void select_match(
  const Pool & pool, MatchPolicy pol, std::vector<cv::KeyPoint> & mk,
  cv::Mat & md, double * down_ms)
{
  auto t0 = clock_t_::now();
  std::vector<int> idx;
  if (pol == MatchPolicy::FullPool) {
    idx.resize(pool.kps.size());
    std::iota(idx.begin(), idx.end(), 0);
  } else {
    const int target = (pol == MatchPolicy::F1T750) ? 750 : 1000;
    idx = lslam_evidence::select_match_indices_f1t(pool.kps, target);
  }
  mk.clear();
  if (idx.empty() || pool.desc.empty()) {
    md.release();
  } else {
    md.create(static_cast<int>(idx.size()), pool.desc.cols, pool.desc.type());
    for (size_t i = 0; i < idx.size(); ++i) {
      mk.push_back(pool.kps[static_cast<size_t>(idx[i])]);
      pool.desc.row(idx[i]).copyTo(md.row(static_cast<int>(i)));
    }
  }
  if (down_ms) {
    *down_ms = ms_since(t0);
  }
}

// Production-like init: response sort → SSC(50,0.6) → border → exclude near mapped.
static InitResult select_init(
  const Pool & pool, int cols, int rows,
  const std::vector<cv::Point2f> & mapped, double min_dist, double * sel_ms)
{
  InitResult r;
  auto t0 = clock_t_::now();
  std::vector<int> order(pool.kps.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](int a, int b) {
    return pool.kps[static_cast<size_t>(a)].response >
           pool.kps[static_cast<size_t>(b)].response;
  });
  for (int i : order) {
    cv::KeyPoint kp = pool.kps[static_cast<size_t>(i)];
    kp.class_id = i;
    r.before_ssc.push_back(kp);
  }
  auto ssc = Ssc(r.before_ssc, 50, 0.6f, cols, rows);
  r.after_ssc = ssc;
  const int e_b = 21;  // Images_half_patch_size_when_initialized(20)+1
  for (const auto & k : ssc) {
    if (k.pt.x >= e_b && k.pt.y >= e_b && k.pt.x <= cols - e_b &&
        k.pt.y <= rows - e_b) {
      r.after_border.push_back(k);
    }
  }
  for (const auto & k : r.after_border) {
    bool ok = true;
    for (const auto & m : mapped) {
      if (std::hypot(k.pt.x - m.x, k.pt.y - m.y) < min_dist) {
        ok = false;
        break;
      }
    }
    if (ok) {
      r.after_exclude.push_back(pool.kps[static_cast<size_t>(k.class_id)]);
      r.pool_rows.push_back(k.class_id);
    }
  }
  if (!r.pool_rows.empty() && !pool.desc.empty()) {
    r.desc_after_exclude.create(
      static_cast<int>(r.pool_rows.size()), pool.desc.cols, pool.desc.type());
    for (size_t i = 0; i < r.pool_rows.size(); ++i) {
      pool.desc.row(r.pool_rows[i]).copyTo(r.desc_after_exclude.row(static_cast<int>(i)));
    }
  }
  if (sel_ms) {
    *sel_ms = ms_since(t0);
  }
  return r;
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

static int ratio_accept(
  const std::vector<std::vector<cv::DMatch>> & knn, double ratio,
  std::vector<cv::DMatch> & out)
{
  out.clear();
  for (const auto & m : knn) {
    if (m.size() < 2) {
      continue;
    }
    if (m[0].distance < ratio * m[1].distance) {
      out.push_back(m[0]);
    }
  }
  return static_cast<int>(out.size());
}

struct Acc {
  std::vector<double> n_extract, n_match, n_ssc, n_border, n_excl;
  std::vector<double> insuff;  // 1 if after_exclude < 5
  std::vector<double> occ_frac, med_nn;
  std::vector<double> orb_ms, down_ms, sel_ms, flann_ms, comb_ms;
  std::vector<double> overlap_orb1000, agree_cross;
  std::vector<double> accept_assoc, lost_vs_b0, extra_vs_b0;
  std::vector<double> persist_next;  // fraction of excl cand near next-frame excl
};

static void load_corpus(
  const fs::path & dir, int max_pick, std::vector<std::string> & out,
  const char * label)
{
  if (!fs::exists(dir)) {
    std::fprintf(stderr, "missing corpus %s (%s)\n", label, dir.c_str());
    return;
  }
  std::vector<std::string> files;
  for (const auto & e : fs::directory_iterator(dir)) {
    if (!e.is_regular_file()) {
      continue;
    }
    auto ext = e.path().extension().string();
    if (ext == ".png" || ext == ".jpg") {
      files.push_back(e.path().string());
    }
  }
  std::sort(files.begin(), files.end());
  if (files.empty()) {
    return;
  }
  const size_t stride = std::max<size_t>(1, files.size() / static_cast<size_t>(max_pick));
  size_t before = out.size();
  for (size_t i = 0; i < files.size() && static_cast<int>(out.size() - before) < max_pick;
       i += stride) {
    out.push_back(files[i]);
  }
  std::fprintf(stderr, "corpus %s: picked %zu / %zu\n", label, out.size() - before,
               files.size());
}

int main(int argc, char ** argv)
{
  const fs::path out_dir =
    argc > 1 ? argv[1] : fs::path("docs/evidence/lslam-perf-i4c1");
  const fs::path plot_dir = out_dir / "plots";
  const fs::path tab_dir = out_dir / "tables";
  fs::create_directories(plot_dir);
  fs::create_directories(tab_dir);

  std::vector<std::string> paths;
  load_corpus(
    "artifacts/experiments/lslam-perf-i3a/C1-QUAD/dataset/flight.jsonl.sensors", 24,
    paths, "I3a-C1-QUAD");
  load_corpus(
    "artifacts/experiments/lslam-perf-i2/QUAD-B1/dataset/flight.jsonl.sensors", 12,
    paths, "I2-QUAD-B1");
  load_corpus(
    "artifacts/experiments/lslam-perf-i2/FW-B1/dataset/flight.jsonl.sensors", 16,
    paths, "I2-FW-B1");
  load_corpus(
    "artifacts/experiments/.fw-a6a-data/fixed.jsonl.sensors", 8, paths, "FW-a6a");

  // Prefer frames with texture: filter those with ORB1000 empty later.
  const int warm = 2;
  const int reps = 3;
  const double min_dist = 10.0;  // Images_minimun_distance_new_points

  Acc acc[6];
  int n_frames = 0;
  int overlay_saved = 0;

  // Independent ORB1000 reference identity check for B3.
  std::vector<double> b3_vs_orb1000_overlap, b3_vs_orb1000_exact_desc;
  std::vector<double> b3_vs_orb1000_count_delta;

  for (size_t fi = 0; fi < paths.size(); ++fi) {
    cv::Mat img = cv::imread(paths[fi], cv::IMREAD_UNCHANGED);
    if (img.empty()) {
      continue;
    }
    cv::Mat gray = to_gray(img);
    Pool ref1000;
    extract(1000, gray, ref1000, nullptr);
    if (ref1000.kps.size() < 50) {
      continue;  // startup / blank
    }

    // Simulated mapped features: prior-frame B0 init candidates if available,
    // else a scattered subset of current ORB1000 (steady-map proxy).
    std::vector<cv::Point2f> mapped;
    if (fi > 0) {
      cv::Mat prev = cv::imread(paths[fi - 1], cv::IMREAD_UNCHANGED);
      if (!prev.empty()) {
        Pool prev_pool;
        extract(2000, to_gray(prev), prev_pool, nullptr);
        auto prev_init =
          select_init(prev_pool, prev.cols, prev.rows, {}, min_dist, nullptr);
        for (const auto & k : prev_init.after_exclude) {
          mapped.push_back(k.pt);
        }
      }
    }
    if (mapped.empty()) {
      for (size_t i = 0; i < ref1000.kps.size(); i += std::max<size_t>(1, ref1000.kps.size() / 40)) {
        mapped.push_back(ref1000.kps[i].pt);
      }
    }

    // Cross-image query: descriptors from previous B0 init (or current ref subset).
    cv::Mat query;
    {
      Pool qpool;
      extract(2000, gray, qpool, nullptr);
      auto qi = select_init(qpool, gray.cols, gray.rows, {}, min_dist, nullptr);
      if (!qi.desc_after_exclude.empty()) {
        const int nq = std::min(40, qi.desc_after_exclude.rows);
        query = qi.desc_after_exclude.rowRange(0, nq).clone();
      } else if (!ref1000.desc.empty()) {
        query = ref1000.desc.rowRange(0, std::min(40, ref1000.desc.rows)).clone();
      }
    }

    // Next-frame persistence proxy
    std::vector<cv::KeyPoint> next_excl_b0;
    if (fi + 1 < paths.size()) {
      cv::Mat nxt = cv::imread(paths[fi + 1], cv::IMREAD_UNCHANGED);
      if (!nxt.empty()) {
        Pool np;
        extract(2000, to_gray(nxt), np, nullptr);
        auto ni = select_init(np, nxt.cols, nxt.rows, {}, min_dist, nullptr);
        next_excl_b0 = ni.after_exclude;
      }
    }

    std::vector<cv::DMatch> b0_matches;
    Pool pools[6];
    InitResult inits[6];
    std::vector<cv::KeyPoint> match_kps[6];
    cv::Mat match_desc[6];

    for (int v = 0; v < 6; ++v) {
      const Variant & var = kVariants[v];
      for (int r = 0; r < warm + reps; ++r) {
        double oms = 0, dms = 0, sms = 0;
        extract(var.shared_nfeat, gray, pools[v], &oms);
        inits[v] =
          select_init(pools[v], gray.cols, gray.rows, mapped, min_dist, &sms);
        select_match(pools[v], var.match_pol, match_kps[v], match_desc[v], &dms);
        const double fms = flann_ms(query, match_desc[v]);
        if (r >= warm) {
          acc[v].orb_ms.push_back(oms);
          acc[v].down_ms.push_back(dms);
          acc[v].sel_ms.push_back(sms);
          acc[v].flann_ms.push_back(fms);
          acc[v].comb_ms.push_back(oms + sms + dms + fms);
        }
      }
      // quality metrics once per frame (last extract)
      acc[v].n_extract.push_back(static_cast<double>(pools[v].kps.size()));
      acc[v].n_match.push_back(static_cast<double>(match_kps[v].size()));
      acc[v].n_ssc.push_back(static_cast<double>(inits[v].after_ssc.size()));
      acc[v].n_border.push_back(static_cast<double>(inits[v].after_border.size()));
      acc[v].n_excl.push_back(static_cast<double>(inits[v].after_exclude.size()));
      acc[v].insuff.push_back(inits[v].after_exclude.size() < 5 ? 1.0 : 0.0);
      auto sp = spatial_metrics(inits[v].after_exclude, gray.cols, gray.rows);
      acc[v].occ_frac.push_back(sp.frac_cells);
      acc[v].med_nn.push_back(sp.med_nn);
      acc[v].overlap_orb1000.push_back(set_overlap(ref1000.kps, match_kps[v]));

      // FLANN association vs query
      if (!query.empty() && !match_desc[v].empty()) {
        cv::FlannBasedMatcher matcher(
          cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2),
          cv::makePtr<cv::flann::SearchParams>(32));
        std::vector<std::vector<cv::DMatch>> knn;
        matcher.knnMatch(query, match_desc[v], knn, 2);
        std::vector<cv::DMatch> good;
        ratio_accept(knn, 0.75, good);
        acc[v].accept_assoc.push_back(static_cast<double>(good.size()));
        if (v == 0) {
          b0_matches = good;
        } else {
          // compare accepted query indices vs B0
          std::vector<char> b0q(static_cast<size_t>(query.rows), 0);
          std::vector<char> vq(static_cast<size_t>(query.rows), 0);
          for (const auto & m : b0_matches) {
            if (m.queryIdx >= 0 && m.queryIdx < query.rows) {
              b0q[static_cast<size_t>(m.queryIdx)] = 1;
            }
          }
          for (const auto & m : good) {
            if (m.queryIdx >= 0 && m.queryIdx < query.rows) {
              vq[static_cast<size_t>(m.queryIdx)] = 1;
            }
          }
          int lost = 0, extra = 0;
          for (int i = 0; i < query.rows; ++i) {
            if (b0q[static_cast<size_t>(i)] && !vq[static_cast<size_t>(i)]) {
              ++lost;
            }
            if (!b0q[static_cast<size_t>(i)] && vq[static_cast<size_t>(i)]) {
              ++extra;
            }
          }
          acc[v].lost_vs_b0.push_back(static_cast<double>(lost));
          acc[v].extra_vs_b0.push_back(static_cast<double>(extra));
        }
      }

      // Persistence: fraction of current excl within 15px of a next-frame B0 excl
      if (!next_excl_b0.empty() && !inits[v].after_exclude.empty()) {
        int hit = 0;
        for (const auto & k : inits[v].after_exclude) {
          for (const auto & n : next_excl_b0) {
            if (std::hypot(k.pt.x - n.pt.x, k.pt.y - n.pt.y) < 15.0) {
              ++hit;
              break;
            }
          }
        }
        acc[v].persist_next.push_back(
          static_cast<double>(hit) /
          static_cast<double>(inits[v].after_exclude.size()));
      }
    }

    // B3 vs independent ORB1000 identity
    {
      const auto & b3m = match_kps[3];
      const auto & b3d = match_desc[3];
      b3_vs_orb1000_overlap.push_back(set_overlap(ref1000.kps, b3m));
      b3_vs_orb1000_count_delta.push_back(
        static_cast<double>(b3m.size()) - static_cast<double>(ref1000.kps.size()));
      // exact descriptor agree on overlapping keys
      std::unordered_map<uint64_t, int> row;
      for (int i = 0; i < static_cast<int>(b3m.size()); ++i) {
        row[kp_key(b3m[static_cast<size_t>(i)])] = i;
      }
      int checked = 0, agree = 0;
      for (int i = 0; i < static_cast<int>(ref1000.kps.size()); ++i) {
        auto it = row.find(kp_key(ref1000.kps[static_cast<size_t>(i)]));
        if (it == row.end()) {
          continue;
        }
        ++checked;
        if (cv::norm(ref1000.desc.row(i), b3d.row(it->second), cv::NORM_HAMMING) ==
            0.0) {
          ++agree;
        }
      }
      b3_vs_orb1000_exact_desc.push_back(
        checked ? static_cast<double>(agree) / checked : 0.0);
    }

    // Overlays for first few textured frames: B0 / B2 / B3 init after exclusion
    if (overlay_saved < 6 && inits[0].after_exclude.size() >= 10) {
      cv::Mat vis;
      if (img.channels() == 1) {
        cv::cvtColor(img, vis, cv::COLOR_GRAY2BGR);
      } else if (img.channels() == 4) {
        cv::cvtColor(img, vis, cv::COLOR_BGRA2BGR);
      } else {
        vis = img.clone();
      }
      auto draw = [&](const std::vector<cv::KeyPoint> & kps, cv::Scalar col) {
        for (const auto & k : kps) {
          cv::circle(vis, k.pt, 3, col, 1, cv::LINE_AA);
        }
      };
      draw(inits[0].after_exclude, {0, 200, 0});    // B0 green
      draw(inits[2].after_exclude, {0, 165, 255});  // B2 orange
      draw(inits[3].after_exclude, {0, 0, 255});    // B3 red
      // mapped exclusion markers
      for (const auto & m : mapped) {
        cv::drawMarker(vis, m, {255, 255, 0}, cv::MARKER_CROSS, 8, 1);
      }
      char buf[256];
      std::snprintf(
        buf, sizeof(buf), "B0=%zu B2=%zu B3=%zu mapped=%zu",
        inits[0].after_exclude.size(), inits[2].after_exclude.size(),
        inits[3].after_exclude.size(), mapped.size());
      cv::putText(vis, buf, {8, 16}, cv::FONT_HERSHEY_SIMPLEX, 0.4, {255, 255, 255}, 1);
      std::snprintf(buf, sizeof(buf), "overlay_%02d.png", overlay_saved);
      cv::imwrite((plot_dir / buf).string(), vis);
      ++overlay_saved;
    }

    ++n_frames;
  }

  auto mean = [](const std::vector<double> & v) {
    return v.empty()
             ? 0.0
             : std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  };

  // --- Write tables ---
  {
    std::ofstream f(tab_dir / "variant_configuration.csv");
    f << "variant,shared_orb_nfeatures,match_policy,ssc_budget,note\n";
    for (const auto & v : kVariants) {
      const char * pol =
        v.match_pol == MatchPolicy::FullPool
          ? "full_pool"
          : (v.match_pol == MatchPolicy::F1T750 ? "f1t_750" : "f1t_1000");
      f << v.id << ',' << v.shared_nfeat << ',' << pol << ",50," << v.note << '\n';
    }
  }
  {
    std::ofstream f(tab_dir / "feature_counts.csv");
    f << "variant,n_frames,mean_extracted,mean_match_pool,mean_overlap_orb1000,"
         "mean_b3_exact_desc_vs_orb1000\n";
    for (int v = 0; v < 6; ++v) {
      f << kVariants[v].id << ',' << n_frames << ',' << mean(acc[v].n_extract) << ','
        << mean(acc[v].n_match) << ',' << mean(acc[v].overlap_orb1000) << ',';
      if (v == 3) {
        f << mean(b3_vs_orb1000_exact_desc);
      }
      f << '\n';
    }
    f << "ORB1000_ref," << n_frames << ",(independent),,,\n";
    f << "B3_count_delta_vs_orb1000_mean," << mean(b3_vs_orb1000_count_delta) << "\n";
    f << "B3_overlap_vs_orb1000_mean," << mean(b3_vs_orb1000_overlap) << "\n";
  }
  {
    std::ofstream f(tab_dir / "initialization_candidate_comparison.csv");
    f << "variant,mean_before_ssc,mean_after_ssc,mean_after_border,mean_after_exclude,"
         "frac_insufficient_lt5,mean_persist_proxy\n";
    for (int v = 0; v < 6; ++v) {
      f << kVariants[v].id << ',' << mean(acc[v].n_extract) << ','
        << mean(acc[v].n_ssc) << ',' << mean(acc[v].n_border) << ','
        << mean(acc[v].n_excl) << ',' << mean(acc[v].insuff) << ','
        << mean(acc[v].persist_next) << '\n';
    }
  }
  {
    std::ofstream f(tab_dir / "spatial_coverage.csv");
    f << "variant,mean_occupied_frac_8x8,mean_med_nn_px\n";
    for (int v = 0; v < 6; ++v) {
      f << kVariants[v].id << ',' << mean(acc[v].occ_frac) << ','
        << mean(acc[v].med_nn) << '\n';
    }
  }
  {
    std::ofstream f(tab_dir / "matching_comparison.csv");
    f << "variant,mean_accepted_assoc,mean_lost_vs_b0,mean_extra_vs_b0,"
         "mean_overlap_orb1000\n";
    for (int v = 0; v < 6; ++v) {
      f << kVariants[v].id << ',' << mean(acc[v].accept_assoc) << ','
        << mean(acc[v].lost_vs_b0) << ',' << mean(acc[v].extra_vs_b0) << ','
        << mean(acc[v].overlap_orb1000) << '\n';
    }
  }
  {
    std::ofstream f(tab_dir / "frontend_latency.csv");
    f << "variant,metric,median_ms,p95_ms,mean_ms\n";
    for (int v = 0; v < 6; ++v) {
      auto emit = [&](const char * m, const std::vector<double> & x) {
        auto s = summarize(x);
        f << kVariants[v].id << ',' << m << ',' << s.med << ',' << s.p95 << ','
          << s.mean << '\n';
      };
      emit("orb", acc[v].orb_ms);
      emit("init_select", acc[v].sel_ms);
      emit("match_downselect", acc[v].down_ms);
      emit("flann", acc[v].flann_ms);
      emit("combined_frontend", acc[v].comb_ms);
    }
  }
  {
    std::ofstream f(tab_dir / "candidate_assessment.csv");
    f << "variant,init_availability,spatial_coverage,matching_robustness,"
         "combined_latency_med,complexity,recommendation_score,notes\n";
    // scores filled after computing — write quantitative columns for report
    for (int v = 0; v < 6; ++v) {
      auto lat = summarize(acc[v].comb_ms);
      f << kVariants[v].id << ',' << mean(acc[v].n_excl) << ','
        << mean(acc[v].occ_frac) << ',' << mean(acc[v].accept_assoc) << ','
        << lat.med << ',';
      const char * cx =
        (v == 3 || v == 5) ? "low_full_pool" : (v == 0 ? "baseline_f1t" : "f1t_reduced");
      f << cx << ",,";
      f << kVariants[v].note << '\n';
    }
  }

  // Console summary
  std::printf("frames_used=%d overlays=%d\n", n_frames, overlay_saved);
  std::printf(
    "%-4s %8s %8s %8s %8s %8s %8s %8s\n", "var", "extract", "match", "excl",
    "occFrac", "assoc", "combMed", "orb1000ov");
  for (int v = 0; v < 6; ++v) {
    auto lat = summarize(acc[v].comb_ms);
    std::printf(
      "%-4s %8.1f %8.1f %8.2f %8.3f %8.2f %8.3f %8.3f\n", kVariants[v].id,
      mean(acc[v].n_extract), mean(acc[v].n_match), mean(acc[v].n_excl),
      mean(acc[v].occ_frac), mean(acc[v].accept_assoc), lat.med,
      mean(acc[v].overlap_orb1000));
  }
  std::printf(
    "B3 vs ORB1000: overlap=%.4f exact_desc=%.4f count_delta=%.2f\n",
    mean(b3_vs_orb1000_overlap), mean(b3_vs_orb1000_exact_desc),
    mean(b3_vs_orb1000_count_delta));
  return 0;
}
