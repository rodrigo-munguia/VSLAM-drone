#include "aruco_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace vmt
{
namespace
{

bool is_empty_image(const cv::Mat & image)
{
  return image.empty() || image.rows <= 0 || image.cols <= 0;
}

bool prepare_grayscale(const cv::Mat & image, cv::Mat & gray_out)
{
  if (image.type() == CV_8UC1) {
    gray_out = image;  // no copy; detectMarkers does not require mutable gray
    return true;
  }
  if (image.type() == CV_8UC3) {
    cv::cvtColor(image, gray_out, cv::COLOR_BGR2GRAY);
    return true;
  }
  return false;
}

}  // namespace

int adaptive_refinement_window(
  const std::array<cv::Point2f, 4> & corners, int modules_per_side,
  const ArucoDetectorConfig & config)
{
  if (modules_per_side <= 0 || !std::isfinite(config.adaptive_window_beta) ||
    config.adaptive_window_beta <= 0.0 || config.adaptive_window_min < 1 ||
    config.adaptive_window_max < config.adaptive_window_min)
  {
    return 0;
  }
  // Shortest edge: under perspective it bounds the nearest unrelated edge.
  double shortest = cv::norm(corners[0] - corners[3]);
  for (std::size_t i = 0; i < 3; ++i) {
    shortest = std::min(shortest, cv::norm(corners[i + 1] - corners[i]));
  }
  if (!std::isfinite(shortest) || shortest <= 0.0) {
    return 0;
  }
  const double w =
    std::floor(config.adaptive_window_beta * shortest / modules_per_side);
  return static_cast<int>(std::clamp(
    w, static_cast<double>(config.adaptive_window_min),
    static_cast<double>(config.adaptive_window_max)));
}

bool refined_corners_acceptable(
  const std::array<cv::Point2f, 4> & original,
  const std::array<cv::Point2f, 4> & refined,
  int window, const cv::Size & image_size)
{
  for (std::size_t i = 0; i < 4; ++i) {
    const cv::Point2f & p = refined[i];
    // Written so that NaN fails every comparison.
    if (!(p.x >= 0.f && p.y >= 0.f &&
      p.x <= static_cast<float>(image_size.width - 1) &&
      p.y <= static_cast<float>(image_size.height - 1) &&
      std::abs(p.x - original[i].x) <= static_cast<float>(window) &&
      std::abs(p.y - original[i].y) <= static_cast<float>(window)))
    {
      return false;
    }
  }
  const auto turn = [](const std::array<cv::Point2f, 4> & q, std::size_t i) {
      const cv::Point2f a = q[(i + 1) % 4] - q[i];
      const cv::Point2f b = q[(i + 2) % 4] - q[(i + 1) % 4];
      return a.cross(b);
    };
  for (std::size_t i = 0; i < 4; ++i) {
    if (!(turn(original, i) * turn(refined, i) > 0.0)) {
      return false;
    }
  }
  return true;
}

void refine_corners_adaptive(
  const cv::Mat & gray, int modules_per_side,
  const ArucoDetectorConfig & config, MarkerObservation & obs)
{
  obs.refinement = CornerRefinement::FellBack;
  obs.refinement_window_px = 0;
  const int w = adaptive_refinement_window(obs.corners, modules_per_side, config);
  // cornerSubPix requires at least 2w+5 pixels in each dimension.
  if (w == 0 || gray.cols < 2 * w + 5 || gray.rows < 2 * w + 5) {
    return;
  }
  std::vector<cv::Point2f> pts(obs.corners.begin(), obs.corners.end());
  try {
    cv::cornerSubPix(
      gray, pts, cv::Size(w, w), cv::Size(-1, -1),
      cv::TermCriteria(
        cv::TermCriteria::MAX_ITER | cv::TermCriteria::EPS,
        config.corner_refinement_max_iterations,
        config.corner_refinement_min_accuracy));
  } catch (const cv::Exception &) {
    return;
  }
  std::array<cv::Point2f, 4> refined;
  std::copy_n(pts.begin(), 4, refined.begin());
  if (!refined_corners_acceptable(obs.corners, refined, w, gray.size())) {
    return;
  }
  obs.corners = refined;
  obs.refinement = CornerRefinement::Refined;
  obs.refinement_window_px = w;
}

ArucoDetector::ArucoDetector(const ArucoDetectorConfig & config)
: config_(config)
{
  rebuild_opencv_state();
}

void ArucoDetector::set_config(const ArucoDetectorConfig & config)
{
  config_ = config;
  rebuild_opencv_state();
}

void ArucoDetector::rebuild_opencv_state()
{
  dictionary_ = cv::aruco::getPredefinedDictionary(config_.dictionary_id);
  parameters_ = cv::aruco::DetectorParameters::create();
  parameters_->cornerRefinementMethod =
    config_.corner_refine == ArucoCornerRefine::AdaptiveSubpix ?
    static_cast<int>(cv::aruco::CORNER_REFINE_NONE) :
    static_cast<int>(config_.corner_refine);
  parameters_->cornerRefinementWinSize = config_.corner_refinement_win_size;
  parameters_->cornerRefinementMaxIterations =
    config_.corner_refinement_max_iterations;
  parameters_->cornerRefinementMinAccuracy =
    config_.corner_refinement_min_accuracy;
}

DetectStatus ArucoDetector::detect(
  const cv::Mat & image,
  MarkerObservationList & observations,
  std::vector<std::vector<cv::Point2f>> * rejected_corners) const
{
  observations.clear();
  if (rejected_corners != nullptr) {
    rejected_corners->clear();
  }

  if (is_empty_image(image)) {
    return DetectStatus::EmptyImage;
  }

  cv::Mat gray;
  if (!prepare_grayscale(image, gray)) {
    return DetectStatus::UnsupportedFormat;
  }

  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;

  if (rejected_corners != nullptr) {
    cv::aruco::detectMarkers(
      gray, dictionary_, corners, ids, parameters_, *rejected_corners);
  } else {
    cv::aruco::detectMarkers(gray, dictionary_, corners, ids, parameters_);
  }

  // Preserve every OpenCV detection, including duplicate IDs in one image.
  // Do not reorder corners; do not sort by image position.
  const std::size_t n = std::min(corners.size(), ids.size());
  observations.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (corners[i].size() != 4) {
      continue;
    }
    MarkerObservation obs;
    obs.id = ids[i];
    for (int c = 0; c < 4; ++c) {
      obs.corners[static_cast<std::size_t>(c)] = corners[i][static_cast<std::size_t>(c)];
    }
    if (config_.corner_refine == ArucoCornerRefine::AdaptiveSubpix) {
      refine_corners_adaptive(
        gray, dictionary_->markerSize + 2 * parameters_->markerBorderBits,
        config_, obs);
    }
    observations.push_back(obs);
  }

  return DetectStatus::Ok;
}

}  // namespace vmt
