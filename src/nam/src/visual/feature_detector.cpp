#include "visual/feature_detector.hpp"

#include "visual/detection_mask.hpp"

#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace nam
{
namespace visual
{

const char * to_string(DetectionStatus s)
{
  switch (s) {
    case DetectionStatus::Ok: return "Ok";
    case DetectionStatus::InvalidInput: return "InvalidInput";
    case DetectionStatus::MaskSuspend: return "MaskSuspend";
    case DetectionStatus::NoEligibleArea: return "NoEligibleArea";
    case DetectionStatus::CapacitySaturated: return "CapacitySaturated";
  }
  return "Unknown";
}

const char * to_string(DetectorKind k)
{
  switch (k) {
    case DetectorKind::Gftt: return "GFTT";
    case DetectorKind::Fast: return "FAST";
  }
  return "Unknown";
}

namespace
{

bool too_close(
  double u, double v, const std::vector<cv::Point2f> & pts, double min_dist)
{
  const double md2 = min_dist * min_dist;
  for (const auto & p : pts) {
    const double du = u - p.x;
    const double dv = v - p.y;
    if (du * du + dv * dv < md2) {
      return true;
    }
  }
  return false;
}

int cell_index(double u, double v, int w, int h, int cols, int rows)
{
  const int c = std::min(cols - 1, std::max(0, static_cast<int>(u * cols / w)));
  const int r = std::min(rows - 1, std::max(0, static_cast<int>(v * rows / h)));
  return r * cols + c;
}

bool cell_priorities_usable(const std::vector<float> * priorities, int ncells)
{
  return priorities != nullptr &&
         priorities->size() == static_cast<std::size_t>(ncells) &&
         std::all_of(priorities->begin(), priorities->end(), [](float p) {
             return std::isfinite(p) && p >= 0.0f && p <= 1.0f;
           });
}

}  // namespace

FeatureDetectionResult detect_and_select_features(
  const cv::Mat & gray,
  const cv::Mat & eligibility_mask,
  const std::vector<cv::Point2f> & existing_points,
  const FeatureManagementConfig & config,
  DetectorKind kind,
  const std::vector<float> * cell_priorities)
{
  FeatureDetectionResult out;
  if (!config.is_valid() || gray.empty() || gray.type() != CV_8UC1 ||
      eligibility_mask.empty() || eligibility_mask.type() != CV_8UC1 ||
      eligibility_mask.size() != gray.size())
  {
    out.status = DetectionStatus::InvalidInput;
    out.diagnostics.limit_reason = "invalid input";
    return out;
  }

  const int eligible_px = cv::countNonZero(eligibility_mask);
  if (eligible_px <= 0) {
    out.status = DetectionStatus::NoEligibleArea;
    out.diagnostics.limit_reason = "no eligible pixels";
    return out;
  }

  const int room =
    config.Feature_max_active_tracks - static_cast<int>(existing_points.size());
  if (room <= 0) {
    out.status = DetectionStatus::CapacitySaturated;
    out.diagnostics.limit_reason = "active capacity saturated";
    return out;
  }
  const int admit_cap =
    std::min({room, config.Feature_max_new_per_frame,
      config.Feature_max_detector_candidates});

  const auto t0 = std::chrono::steady_clock::now();
  std::vector<cv::Point2f> raw;
  std::vector<float> responses;

  if (kind == DetectorKind::Gftt) {
    cv::goodFeaturesToTrack(
      gray, raw, config.Feature_max_detector_candidates,
      config.Feature_quality_level, config.Feature_min_distance_px,
      eligibility_mask, 3, false);
    responses.assign(raw.size(), 1.0f);
  } else {
    std::vector<cv::KeyPoint> kps;
    cv::FAST(gray, kps, 20, true);
    std::sort(kps.begin(), kps.end(),
      [](const cv::KeyPoint & a, const cv::KeyPoint & b) {
        return a.response > b.response;
      });
    for (const auto & kp : kps) {
      if (!pixel_eligible(eligibility_mask, kp.pt.x, kp.pt.y)) {
        continue;
      }
      raw.push_back(kp.pt);
      responses.push_back(kp.response);
      if (static_cast<int>(raw.size()) >= config.Feature_max_detector_candidates) {
        break;
      }
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  out.diagnostics.detection_time_s =
    std::chrono::duration<double>(t1 - t0).count();
  out.diagnostics.raw_detector_count = raw.size();

  // Grid occupancy of existing points (eligible cells only).
  const int cols = config.Feature_grid_columns;
  const int rows = config.Feature_grid_rows;
  const int ncells = cols * rows;
  std::vector<int> occupancy(static_cast<std::size_t>(ncells), 0);
  std::vector<bool> cell_eligible(static_cast<std::size_t>(ncells), false);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int x0 = c * gray.cols / cols;
      const int x1 = (c + 1) * gray.cols / cols;
      const int y0 = r * gray.rows / rows;
      const int y1 = (r + 1) * gray.rows / rows;
      cv::Mat roi = eligibility_mask(cv::Rect(x0, y0, x1 - x0, y1 - y0));
      cell_eligible[static_cast<std::size_t>(r * cols + c)] =
        cv::countNonZero(roi) > 0;
    }
  }
  for (const auto & p : existing_points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    const int idx = cell_index(p.x, p.y, gray.cols, gray.rows, cols, rows);
    ++occupancy[static_cast<std::size_t>(idx)];
  }
  int eligible_cells = 0;
  for (bool e : cell_eligible) {
    if (e) {
      ++eligible_cells;
    }
  }
  out.diagnostics.eligible_grid_cells = eligible_cells;

  // Score candidates: prefer underrepresented eligible cells, then response.
  struct Cand
  {
    cv::Point2f p;
    float response;
    int cell;
    int occ;
  };
  std::vector<Cand> cands;
  cands.reserve(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const auto & p = raw[i];
    if (!pixel_eligible(eligibility_mask, p.x, p.y)) {
      ++out.diagnostics.rejected_mask;
      continue;
    }
    const int idx = cell_index(p.x, p.y, gray.cols, gray.rows, cols, rows);
    cands.push_back(
      Cand{p, responses[i], idx, occupancy[static_cast<std::size_t>(idx)]});
  }
  std::stable_sort(cands.begin(), cands.end(), [](const Cand & a, const Cand & b) {
    if (a.occ != b.occ) {
      return a.occ < b.occ;
    }
    return a.response > b.response;
  });

  if (cell_priorities_usable(cell_priorities, ncells)) {
    // Weighted round-robin: the k-th feature of a cell costs k / weight, so
    // exposed cells are served first and get up to 3x the share of outgoing
    // ones, while every under-occupied cell is still visited.
    std::vector<int> planned = occupancy;
    std::vector<double> cost(cands.size(), 0.0);
    std::vector<std::size_t> order(cands.size());
    for (std::size_t i = 0; i < cands.size(); ++i) {
      const std::size_t cell = static_cast<std::size_t>(cands[i].cell);
      cost[i] = ++planned[cell] / (0.5 + (*cell_priorities)[cell]);
      order[i] = i;
    }
    std::stable_sort(
      order.begin(), order.end(),
      [&cost](std::size_t a, std::size_t b) {return cost[a] < cost[b];});
    std::vector<Cand> reordered;
    reordered.reserve(cands.size());
    for (std::size_t i : order) {
      reordered.push_back(cands[i]);
    }
    cands.swap(reordered);
  }

  std::vector<cv::Point2f> accepted_pts = existing_points;
  for (const auto & c : cands) {
    if (static_cast<int>(out.features.size()) >= admit_cap) {
      ++out.diagnostics.rejected_capacity;
      break;
    }
    if (too_close(
          c.p.x, c.p.y, accepted_pts,
          static_cast<double>(config.Feature_min_distance_px)))
    {
      ++out.diagnostics.rejected_separation;
      continue;
    }
    if (!pixel_eligible(eligibility_mask, c.p.x, c.p.y)) {
      ++out.diagnostics.rejected_mask;
      continue;
    }
    DetectedFeature f;
    f.u = c.p.x;
    f.v = c.p.y;
    f.response = c.response;
    out.features.push_back(f);
    accepted_pts.emplace_back(c.p);
    ++occupancy[static_cast<std::size_t>(c.cell)];
  }

  int occupied = 0;
  for (std::size_t i = 0; i < occupancy.size(); ++i) {
    if (cell_eligible[i] && occupancy[i] > 0) {
      ++occupied;
    }
  }
  out.diagnostics.occupied_grid_cells = occupied;
  out.diagnostics.admitted_count = out.features.size();
  const auto t2 = std::chrono::steady_clock::now();
  out.diagnostics.selection_time_s =
    std::chrono::duration<double>(t2 - t1).count();

  if (out.features.empty() && out.diagnostics.raw_detector_count == 0) {
    out.status = DetectionStatus::NoEligibleArea;
    out.diagnostics.limit_reason = "detector found nothing in eligible mask";
  } else {
    out.status = DetectionStatus::Ok;
    if (out.features.empty()) {
      out.diagnostics.limit_reason = "selection rejected all candidates";
    }
  }
  return out;
}

}  // namespace visual
}  // namespace nam
