#include "aruco_detector.hpp"

#include <opencv2/imgproc.hpp>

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
    observations.push_back(obs);
  }

  return DetectStatus::Ok;
}

}  // namespace vmt
