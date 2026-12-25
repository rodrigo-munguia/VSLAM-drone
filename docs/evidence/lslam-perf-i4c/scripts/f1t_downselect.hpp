#pragma once
// Historical F1-T helpers preserved for I4b/I4c/I4c.1 standalone benches.
// Removed from LocalSLAM production after I4-CLOSE (B3 shared ORB1000).

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/core.hpp>

namespace lslam_evidence {

inline std::vector<int> orb_nfeatures_per_level(
  int nfeatures, int nlevels = 8, float scale_factor = 1.2f)
{
  std::vector<int> npl(static_cast<size_t>(nlevels), 0);
  if (nlevels <= 0 || nfeatures <= 0) {
    return npl;
  }
  const float factor = 1.0f / scale_factor;
  float nd = static_cast<float>(nfeatures) * (1.0f - factor) /
             (1.0f -
              static_cast<float>(
                std::pow(static_cast<double>(factor), static_cast<double>(nlevels))));
  int sum = 0;
  for (int level = 0; level < nlevels - 1; ++level) {
    npl[static_cast<size_t>(level)] = cvRound(nd);
    sum += npl[static_cast<size_t>(level)];
    nd *= factor;
  }
  npl[static_cast<size_t>(nlevels - 1)] = std::max(nfeatures - sum, 0);
  return npl;
}

inline std::vector<int> select_match_indices_f1(
  const std::vector<cv::KeyPoint> & kps,
  int target_nfeatures = 1000,
  bool keep_boundary_ties = false)
{
  constexpr int kLevels = 8;
  const auto budget = orb_nfeatures_per_level(target_nfeatures, kLevels, 1.2f);
  std::vector<std::vector<int>> by_oct(kLevels);
  for (int i = 0; i < static_cast<int>(kps.size()); ++i) {
    const int o = kps[static_cast<size_t>(i)].octave;
    if (o >= 0 && o < kLevels) {
      by_oct[static_cast<size_t>(o)].push_back(i);
    }
  }
  std::vector<int> keep;
  keep.reserve(static_cast<size_t>(target_nfeatures) + 64);
  for (int o = 0; o < kLevels; ++o) {
    auto & idx = by_oct[static_cast<size_t>(o)];
    std::sort(idx.begin(), idx.end(), [&](int a, int b) {
      const float ra = kps[static_cast<size_t>(a)].response;
      const float rb = kps[static_cast<size_t>(b)].response;
      if (ra != rb) {
        return ra > rb;
      }
      return a < b;
    });
    int take = std::min(budget[static_cast<size_t>(o)], static_cast<int>(idx.size()));
    if (take <= 0) {
      continue;
    }
    if (keep_boundary_ties && take < static_cast<int>(idx.size())) {
      const float thr = kps[static_cast<size_t>(idx[static_cast<size_t>(take - 1)])].response;
      while (take < static_cast<int>(idx.size()) &&
             std::abs(kps[static_cast<size_t>(idx[static_cast<size_t>(take)])].response -
                      thr) < 1e-12f) {
        ++take;
      }
    }
    for (int j = 0; j < take; ++j) {
      keep.push_back(idx[static_cast<size_t>(j)]);
    }
  }
  return keep;
}

inline std::vector<int> select_match_indices_f1t(
  const std::vector<cv::KeyPoint> & kps, int target_nfeatures = 1000)
{
  return select_match_indices_f1(kps, target_nfeatures, true);
}

}  // namespace lslam_evidence
