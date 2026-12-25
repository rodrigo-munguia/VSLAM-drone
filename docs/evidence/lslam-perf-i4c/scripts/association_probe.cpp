// LSLAM-PERF-I4c: same-image F0 vs F1-T FLANN association agreement (I4b-style).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "f1t_downselect.hpp"

namespace fs = std::filesystem;

static cv::Ptr<cv::ORB> make_orb(int n)
{
  return cv::ORB::create(n, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
}

static int ratio_accept(
  const std::vector<std::vector<cv::DMatch>> & knn, double ratio, std::vector<cv::DMatch> & out)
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

int main(int argc, char ** argv)
{
  const char * img_dir =
    argc > 1 ? argv[1]
             : "artifacts/experiments/lslam-perf-i3a/C1-QUAD/dataset/flight.jsonl.sensors";
  const char * out_csv =
    argc > 2 ? argv[2] : "docs/evidence/lslam-perf-i4c/tables/association_comparison.csv";
  const int max_imgs = argc > 3 ? std::atoi(argv[3]) : 40;

  std::vector<std::string> files;
  for (const auto & e : fs::directory_iterator(img_dir)) {
    if (!e.is_regular_file()) {
      continue;
    }
    auto ext = e.path().extension().string();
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

  int n = 0, agree = 0, lost = 0, extra = 0, f0_n = 0, f1_n = 0;
  std::vector<double> f0_dist, f1_dist, f0_ratio, f1_ratio;

  fs::create_directories(fs::path(out_csv).parent_path());
  std::ofstream detail(std::string(out_csv) + ".detail.csv");
  detail << "image,f0_accept,f1_accept,agree,lost,extra,mean_f0_dist,mean_f1_dist\n";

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

    std::vector<cv::KeyPoint> f0_kps, pool_kps;
    cv::Mat f0_desc, pool_desc;
    make_orb(1000)->detectAndCompute(gray, cv::Mat(), f0_kps, f0_desc);
    make_orb(2000)->detectAndCompute(gray, cv::Mat(), pool_kps, pool_desc);
    if (f0_desc.empty() || pool_desc.empty()) {
      continue;
    }
    auto idx = lslam_evidence::select_match_indices_f1t(pool_kps, 1000);
    cv::Mat f1_desc(static_cast<int>(idx.size()), pool_desc.cols, pool_desc.type());
    for (size_t i = 0; i < idx.size(); ++i) {
      pool_desc.row(idx[i]).copyTo(f1_desc.row(static_cast<int>(i)));
    }

    // Self-descriptor queries: first min(80) F0 rows as landmark stand-ins.
    const int nq = std::min(80, f0_desc.rows);
    cv::Mat query = f0_desc.rowRange(0, nq).clone();

    cv::FlannBasedMatcher m0(
      cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2),
      cv::makePtr<cv::flann::SearchParams>(32));
    cv::FlannBasedMatcher m1(
      cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2),
      cv::makePtr<cv::flann::SearchParams>(32));
    std::vector<std::vector<cv::DMatch>> k0, k1;
    m0.knnMatch(query, f0_desc, k0, 2);
    m1.knnMatch(query, f1_desc, k1, 2);
    std::vector<cv::DMatch> a0, a1;
    ratio_accept(k0, 0.75, a0);
    ratio_accept(k1, 0.75, a1);

    std::vector<int> map0(nq, -1), map1(nq, -1);
    double sd0 = 0, sd1 = 0;
    for (const auto & m : a0) {
      map0[m.queryIdx] = m.trainIdx;
      sd0 += m.distance;
      f0_dist.push_back(m.distance);
      if (k0[static_cast<size_t>(m.queryIdx)].size() >= 2) {
        f0_ratio.push_back(
          k0[static_cast<size_t>(m.queryIdx)][0].distance /
          std::max(1e-6f, k0[static_cast<size_t>(m.queryIdx)][1].distance));
      }
    }
    for (const auto & m : a1) {
      map1[m.queryIdx] = m.trainIdx;
      sd1 += m.distance;
      f1_dist.push_back(m.distance);
      if (k1[static_cast<size_t>(m.queryIdx)].size() >= 2) {
        f1_ratio.push_back(
          k1[static_cast<size_t>(m.queryIdx)][0].distance /
          std::max(1e-6f, k1[static_cast<size_t>(m.queryIdx)][1].distance));
      }
    }

    int ag = 0, lo = 0, ex = 0;
    for (int i = 0; i < nq; ++i) {
      const bool h0 = map0[static_cast<size_t>(i)] >= 0;
      const bool h1 = map1[static_cast<size_t>(i)] >= 0;
      if (h0 && h1) {
        // Same-image self probe: both accepted for same query counts as agree
        // (train indices differ by construction of pools).
        ++ag;
      } else if (h0 && !h1) {
        ++lo;
      } else if (!h0 && h1) {
        ++ex;
      }
    }
    agree += ag;
    lost += lo;
    extra += ex;
    f0_n += static_cast<int>(a0.size());
    f1_n += static_cast<int>(a1.size());
    ++n;
    detail << fs::path(p).filename().string() << ',' << a0.size() << ',' << a1.size() << ','
           << ag << ',' << lo << ',' << ex << ','
           << (a0.empty() ? 0.0 : sd0 / a0.size()) << ','
           << (a1.empty() ? 0.0 : sd1 / a1.size()) << '\n';
  }

  auto mean = [](const std::vector<double> & v) {
    if (v.empty()) {
      return 0.0;
    }
    return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  };

  std::ofstream out(out_csv);
  out << "metric,value,note\n";
  out << "n_images," << n << ",\n";
  out << "f0_accepted_total," << f0_n << ",\n";
  out << "f1t_accepted_total," << f1_n << ",\n";
  out << "query_both_accepted," << agree << ",same-image self-descriptor\n";
  out << "lost_vs_f0," << lost << ",\n";
  out << "extra_vs_f0," << extra << ",\n";
  out << "mean_f0_hamming," << mean(f0_dist) << ",\n";
  out << "mean_f1t_hamming," << mean(f1_dist) << ",\n";
  out << "mean_f0_ratio," << mean(f0_ratio) << ",\n";
  out << "mean_f1t_ratio," << mean(f1_ratio) << ",\n";
  out << "limitation,1,historical landmark descriptors not recovered; "
         "self-descriptor probe + live smoke used\n";

  std::printf(
    "images=%d f0_acc=%d f1t_acc=%d both=%d lost=%d extra=%d\n", n, f0_n, f1_n, agree,
    lost, extra);
  return 0;
}
