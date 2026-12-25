// Same-image association probe: F0 vs F1 vs F2 train pools + FLANN vs BF Hamming.
#include <algorithm>
#include <chrono>
#include <cstdio>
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

static std::vector<int> orb_budget(int nfeatures)
{
  const int nlevels = 8;
  const float scaleFactor = 1.2f;
  std::vector<int> npl(nlevels);
  float factor = 1.0f / scaleFactor;
  float nd = nfeatures * (1 - factor) /
             (1 - static_cast<float>(std::pow(static_cast<double>(factor), nlevels)));
  int sum = 0;
  for (int l = 0; l < nlevels - 1; ++l) {
    npl[l] = cvRound(nd);
    sum += npl[l];
    nd *= factor;
  }
  npl[nlevels - 1] = std::max(nfeatures - sum, 0);
  return npl;
}

struct Pool {
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
};

static void extract(int n, const cv::Mat & img, Pool & p)
{
  auto orb = cv::ORB::create(n, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5);
  orb->detectAndCompute(img, cv::Mat(), p.kps, p.desc);
}

static void down1000(const Pool & in, Pool & out)
{
  auto budget = orb_budget(1000);
  std::vector<std::vector<int>> by(8);
  for (size_t i = 0; i < in.kps.size(); ++i) {
    int o = in.kps[i].octave;
    if (o >= 0 && o < 8) {
      by[o].push_back(static_cast<int>(i));
    }
  }
  std::vector<int> keep;
  for (int o = 0; o < 8; ++o) {
    auto & idx = by[o];
    std::sort(idx.begin(), idx.end(), [&](int a, int b) {
      return in.kps[a].response > in.kps[b].response;
    });
    int take = std::min(budget[o], static_cast<int>(idx.size()));
    for (int j = 0; j < take; ++j) {
      keep.push_back(idx[j]);
    }
  }
  out.kps.clear();
  out.desc.create(static_cast<int>(keep.size()), in.desc.cols, in.desc.type());
  for (size_t i = 0; i < keep.size(); ++i) {
    out.kps.push_back(in.kps[keep[i]]);
    in.desc.row(keep[i]).copyTo(out.desc.row(static_cast<int>(i)));
  }
}

static void flann_knn(
  const cv::Mat & q, const cv::Mat & t, std::vector<cv::DMatch> & good)
{
  good.clear();
  if (q.empty() || t.empty()) {
    return;
  }
  std::vector<std::vector<cv::DMatch>> matches;
  cv::FlannBasedMatcher matcher(cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2));
  matcher.knnMatch(q, t, matches, 2);
  for (auto & m : matches) {
    if (!m.empty() && m.size() >= 2 && m[0].distance < m[1].distance * 0.75f) {
      good.push_back(m[0]);
    }
  }
}

static void bf_knn(
  const cv::Mat & q, const cv::Mat & t, std::vector<cv::DMatch> & good)
{
  good.clear();
  if (q.empty() || t.empty()) {
    return;
  }
  cv::BFMatcher bf(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> matches;
  bf.knnMatch(q, t, matches, 2);
  for (auto & m : matches) {
    if (!m.empty() && m.size() >= 2 && m[0].distance < m[1].distance * 0.75f) {
      good.push_back(m[0]);
    }
  }
}

// Map queryIdx -> matched keypoint identity (pt+octave) via train index into pool.
static std::unordered_map<int, std::string> to_ids(
  const std::vector<cv::DMatch> & g, const Pool & train)
{
  std::unordered_map<int, std::string> m;
  for (auto & d : g) {
    if (d.trainIdx < 0 || d.trainIdx >= static_cast<int>(train.kps.size())) {
      continue;
    }
    const auto & k = train.kps[d.trainIdx];
    char buf[64];
    std::snprintf(
      buf, sizeof(buf), "%.1f:%.1f:%d", k.pt.x, k.pt.y, k.octave);
    m[d.queryIdx] = buf;
  }
  return m;
}

static void compare_ids(
  const std::unordered_map<int, std::string> & a,
  const std::unordered_map<int, std::string> & b,
  int & agree,
  int & only_a,
  int & only_b,
  int & disagree)
{
  agree = only_a = only_b = disagree = 0;
  for (auto & kv : a) {
    auto it = b.find(kv.first);
    if (it == b.end()) {
      only_a++;
    } else if (it->second == kv.second) {
      agree++;
    } else {
      disagree++;
    }
  }
  for (auto & kv : b) {
    if (!a.count(kv.first)) {
      only_b++;
    }
  }
}

int main(int argc, char ** argv)
{
  if (argc < 3) {
    return 2;
  }
  cv::setNumThreads(1);
  std::vector<cv::String> files;
  cv::glob(argv[1], files, false);
  std::ofstream out(argv[2]);
  out << "image,matcher,variant,n_train,n_good,agree_f0,only_f0,only_var,disagree,"
         "flann_self_agree,n_query\n";

  size_t stride = std::max<size_t>(1, files.size() / 12);
  int nimg = 0;
  for (size_t i = 0; i < files.size() && nimg < 12; i += stride) {
    cv::Mat img = cv::imread(files[i], cv::IMREAD_UNCHANGED);
    if (img.empty()) {
      continue;
    }
    ++nimg;
    std::string tag = files[i].substr(files[i].find_last_of('/') + 1);

    Pool f0, sh, f1;
    extract(1000, img, f0);
    extract(2000, img, sh);
    down1000(sh, f1);

    // Queries: every 5th descriptor from F0 (stable subset present in F0 train)
    std::vector<int> qidx;
    for (int r = 0; r < f0.desc.rows; r += 5) {
      qidx.push_back(r);
    }
    cv::Mat q(static_cast<int>(qidx.size()), f0.desc.cols, f0.desc.type());
    for (size_t j = 0; j < qidx.size(); ++j) {
      f0.desc.row(qidx[j]).copyTo(q.row(static_cast<int>(j)));
    }

    // FLANN self-repro on F0
    std::vector<cv::DMatch> g0a, g0b;
    flann_knn(q, f0.desc, g0a);
    flann_knn(q, f0.desc, g0b);
    auto id0a = to_ids(g0a, f0);
    auto id0b = to_ids(g0b, f0);
    int a, oa, ob, d;
    compare_ids(id0a, id0b, a, oa, ob, d);
    int self_agree = a;

    auto run = [&](const char * matcher, const char * var, const Pool & train,
                   const std::vector<cv::DMatch> & g0_ref) {
      std::vector<cv::DMatch> g;
      if (std::string(matcher) == "flann") {
        flann_knn(q, train.desc, g);
      } else {
        bf_knn(q, train.desc, g);
      }
      auto id0 = to_ids(g0_ref, f0);
      auto idx = to_ids(g, train);
      int ag, oa2, ob2, dg;
      compare_ids(id0, idx, ag, oa2, ob2, dg);
      out << tag << ',' << matcher << ',' << var << ',' << train.desc.rows << ','
          << g.size() << ',' << ag << ',' << oa2 << ',' << ob2 << ',' << dg << ','
          << self_agree << ',' << q.rows << '\n';
    };

    // BF reference associations on F0
    std::vector<cv::DMatch> bf0, fl0;
    bf_knn(q, f0.desc, bf0);
    flann_knn(q, f0.desc, fl0);

    run("bf", "F0", f0, bf0);
    run("bf", "F1", f1, bf0);
    run("bf", "F2", sh, bf0);
    run("flann", "F0", f0, fl0);
    run("flann", "F1", f1, fl0);
    run("flann", "F2", sh, fl0);

    std::fprintf(
      stderr,
      "%s q=%d f0=%zu f1=%zu sh=%zu bf0=%zu fl0=%zu flann_self_agree=%d\n",
      tag.c_str(),
      q.rows,
      f0.kps.size(),
      f1.kps.size(),
      sh.kps.size(),
      bf0.size(),
      fl0.size(),
      self_agree);
  }
  return 0;
}
