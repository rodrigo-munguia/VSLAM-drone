// LSLAM-PERF-I4c: F1 (strict) vs F1-T (boundary ties) on I3a C1 images.
// OPENCV_NUM_THREADS=1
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

#include "f1t_downselect.hpp"

namespace fs = std::filesystem;
using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

static cv::Ptr<cv::ORB> make_orb(int n)
{
  return cv::ORB::create(n, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
}

static uint64_t kp_key(const cv::KeyPoint & k)
{
  // Quantize for overlap (same scheme as I4b).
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
    const uint64_t key = kp_key(k);
    if (std::binary_search(kb.begin(), kb.end(), key)) {
      ++hit;
    }
  }
  return static_cast<double>(hit) / static_cast<double>(a.size());
}

static double exact_desc_agree(
  const std::vector<cv::KeyPoint> & ref_kps,
  const cv::Mat & ref_desc,
  const std::vector<cv::KeyPoint> & cand_kps,
  const cv::Mat & cand_desc)
{
  if (ref_kps.empty() || cand_kps.empty()) {
    return 0.0;
  }
  std::unordered_map<uint64_t, int> cand_row;
  for (int i = 0; i < static_cast<int>(cand_kps.size()); ++i) {
    cand_row[kp_key(cand_kps[static_cast<size_t>(i)])] = i;
  }
  int checked = 0, agree = 0;
  for (int i = 0; i < static_cast<int>(ref_kps.size()); ++i) {
    auto it = cand_row.find(kp_key(ref_kps[static_cast<size_t>(i)]));
    if (it == cand_row.end()) {
      continue;
    }
    ++checked;
    if (cv::norm(ref_desc.row(i), cand_desc.row(it->second), cv::NORM_HAMMING) == 0.0) {
      ++agree;
    }
  }
  return checked == 0 ? 0.0 : static_cast<double>(agree) / static_cast<double>(checked);
}

int main(int argc, char ** argv)
{
  const char * img_dir =
    argc > 1 ? argv[1]
             : "artifacts/experiments/lslam-perf-i3a/C1-QUAD/dataset/flight.jsonl.sensors";
  const char * out_csv =
    argc > 2 ? argv[2] : "docs/evidence/lslam-perf-i4c/tables/downselection_comparison.csv";
  const int max_imgs = argc > 3 ? std::atoi(argv[3]) : 40;
  const int warm = 3;
  const int reps = 5;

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
  if (paths.empty()) {
    std::fprintf(stderr, "no images in %s\n", img_dir);
    return 1;
  }

  std::vector<double> t_f1, t_f1t, t_flann_f1, t_flann_f1t, t_comb_f1, t_comb_f1t;
  double sum_ov_f1 = 0, sum_ov_f1t = 0, sum_desc_f1 = 0, sum_desc_f1t = 0;
  double sum_n_f1 = 0, sum_n_f1t = 0, sum_n_ref = 0, sum_n_pool = 0;
  int n_frames = 0;

  auto flann = [](const cv::Mat & train) {
    return cv::FlannBasedMatcher(
      cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2),
      cv::makePtr<cv::flann::SearchParams>(32));
  };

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

    std::vector<cv::KeyPoint> ref_kps, pool_kps;
    cv::Mat ref_desc, pool_desc;
    make_orb(1000)->detectAndCompute(gray, cv::Mat(), ref_kps, ref_desc);
    make_orb(2000)->detectAndCompute(gray, cv::Mat(), pool_kps, pool_desc);
    if (pool_kps.empty() || ref_kps.empty()) {
      continue;
    }

    auto idx_f1 = lslam_evidence::select_match_indices_f1(pool_kps, 1000, false);
    auto idx_f1t = lslam_evidence::select_match_indices_f1t(pool_kps, 1000);

    auto gather = [&](const std::vector<int> & idx, std::vector<cv::KeyPoint> & kps,
                      cv::Mat & desc) {
      kps.clear();
      desc.create(static_cast<int>(idx.size()), pool_desc.cols, pool_desc.type());
      for (size_t i = 0; i < idx.size(); ++i) {
        kps.push_back(pool_kps[static_cast<size_t>(idx[i])]);
        pool_desc.row(idx[i]).copyTo(desc.row(static_cast<int>(i)));
      }
    };
    std::vector<cv::KeyPoint> f1_kps, f1t_kps;
    cv::Mat f1_desc, f1t_desc;
    gather(idx_f1, f1_kps, f1_desc);
    gather(idx_f1t, f1t_kps, f1t_desc);

    sum_ov_f1 += set_overlap(ref_kps, f1_kps);
    sum_ov_f1t += set_overlap(ref_kps, f1t_kps);
    sum_desc_f1 += exact_desc_agree(ref_kps, ref_desc, f1_kps, f1_desc);
    sum_desc_f1t += exact_desc_agree(ref_kps, ref_desc, f1t_kps, f1t_desc);
    sum_n_f1 += f1_kps.size();
    sum_n_f1t += f1t_kps.size();
    sum_n_ref += ref_kps.size();
    sum_n_pool += pool_kps.size();
    ++n_frames;

    // Timing: down-select + FLANN knn with self queries (subset of ref descriptors).
    cv::Mat q = ref_desc.rowRange(0, std::min(50, ref_desc.rows)).clone();
    for (int r = 0; r < warm + reps; ++r) {
      auto t0 = clock_t_::now();
      auto i1 = lslam_evidence::select_match_indices_f1(pool_kps, 1000, false);
      const double ds1 = ms_since(t0);
      t0 = clock_t_::now();
      auto i1t = lslam_evidence::select_match_indices_f1t(pool_kps, 1000);
      const double ds1t = ms_since(t0);

      std::vector<cv::KeyPoint> tmp;
      cv::Mat d1, d1t;
      gather(i1, tmp, d1);
      gather(i1t, tmp, d1t);

      std::vector<std::vector<cv::DMatch>> m1, m1t;
      t0 = clock_t_::now();
      flann(d1).knnMatch(q, d1, m1, 2);
      const double fl1 = ms_since(t0);
      t0 = clock_t_::now();
      flann(d1t).knnMatch(q, d1t, m1t, 2);
      const double fl1t = ms_since(t0);

      if (r >= warm) {
        t_f1.push_back(ds1);
        t_f1t.push_back(ds1t);
        t_flann_f1.push_back(fl1);
        t_flann_f1t.push_back(fl1t);
        t_comb_f1.push_back(ds1 + fl1);
        t_comb_f1t.push_back(ds1t + fl1t);
      }
    }
  }

  auto med = [](std::vector<double> v) {
    if (v.empty()) {
      return 0.0;
    }
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };

  fs::create_directories(fs::path(out_csv).parent_path());
  std::ofstream out(out_csv);
  out << "variant,n_frames,mean_n_cands,mean_ref_n,mean_pool_n,"
         "mean_ref_overlap,mean_exact_desc_agree,"
         "downselect_med_ms,flann_med_ms,down_plus_flann_med_ms\n";
  const double inv = n_frames ? 1.0 / n_frames : 0.0;
  out << "F1_strict," << n_frames << ',' << sum_n_f1 * inv << ',' << sum_n_ref * inv << ','
      << sum_n_pool * inv << ',' << sum_ov_f1 * inv << ',' << sum_desc_f1 * inv << ','
      << med(t_f1) << ',' << med(t_flann_f1) << ',' << med(t_comb_f1) << '\n';
  out << "F1_T," << n_frames << ',' << sum_n_f1t * inv << ',' << sum_n_ref * inv << ','
      << sum_n_pool * inv << ',' << sum_ov_f1t * inv << ',' << sum_desc_f1t * inv << ','
      << med(t_f1t) << ',' << med(t_flann_f1t) << ',' << med(t_comb_f1t) << '\n';
  out << "ORB1000_ref," << n_frames << ',' << sum_n_ref * inv << ',' << sum_n_ref * inv
      << ',' << sum_n_pool * inv << ",1.0,1.0,,,," << '\n';

  std::printf(
    "frames=%d F1_ov=%.4f F1T_ov=%.4f F1_n=%.1f F1T_n=%.1f ref_n=%.1f "
    "ds_med F1=%.4f F1T=%.4f flann F1=%.3f F1T=%.3f\n",
    n_frames, sum_ov_f1 * inv, sum_ov_f1t * inv, sum_n_f1 * inv, sum_n_f1t * inv,
    sum_n_ref * inv, med(t_f1), med(t_f1t), med(t_flann_f1), med(t_flann_f1t));
  return 0;
}
