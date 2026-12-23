// Deterministic synthetic ArUco detection tests (VMT-IMPL-A2).
// Uses OpenCV 4.6 contrib drawMarker + geometric warps; no ROS.

#include "aruco_detector.hpp"
#include "aruco_diagnostics.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace
{

cv::Ptr<cv::aruco::Dictionary> test_dictionary()
{
  return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
}

// Canonical marker (black/white) with surrounding white margin on a gray canvas.
cv::Mat make_marker_patch(int id, int side_px, int margin_px)
{
  cv::Mat marker;
  cv::aruco::drawMarker(test_dictionary(), id, side_px, marker, 1);
  cv::Mat patch(
    side_px + 2 * margin_px, side_px + 2 * margin_px, CV_8UC1, cv::Scalar(255));
  marker.copyTo(patch(cv::Rect(margin_px, margin_px, side_px, side_px)));
  return patch;
}

void paste_gray(
  cv::Mat & canvas, const cv::Mat & patch, int x, int y)
{
  ASSERT_EQ(canvas.type(), CV_8UC1);
  ASSERT_EQ(patch.type(), CV_8UC1);
  ASSERT_GE(x, 0);
  ASSERT_GE(y, 0);
  ASSERT_LE(x + patch.cols, canvas.cols);
  ASSERT_LE(y + patch.rows, canvas.rows);
  patch.copyTo(canvas(cv::Rect(x, y, patch.cols, patch.rows)));
}

const vmt::MarkerObservation * find_id(
  const vmt::MarkerObservationList & obs, int id)
{
  for (const auto & o : obs) {
    if (o.id == id) {
      return &o;
    }
  }
  return nullptr;
}

int count_id(const vmt::MarkerObservationList & obs, int id)
{
  return static_cast<int>(std::count_if(
    obs.begin(), obs.end(),
    [id](const vmt::MarkerObservation & o) { return o.id == id; }));
}

bool all_corners_finite(const vmt::MarkerObservation & o)
{
  for (const cv::Point2f & p : o.corners) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return false;
    }
  }
  return true;
}

cv::Point2f centroid(const vmt::MarkerObservation & o)
{
  cv::Point2f c(0.f, 0.f);
  for (const cv::Point2f & p : o.corners) {
    c += p;
  }
  return c * (1.f / 4.f);
}

float max_abs_delta(
  const std::array<cv::Point2f, 4> & a,
  const std::array<cv::Point2f, 4> & b)
{
  float m = 0.f;
  for (int i = 0; i < 4; ++i) {
    m = std::max(m, std::abs(a[static_cast<std::size_t>(i)].x -
      b[static_cast<std::size_t>(i)].x));
    m = std::max(m, std::abs(a[static_cast<std::size_t>(i)].y -
      b[static_cast<std::size_t>(i)].y));
  }
  return m;
}

#ifdef VMT_EVIDENCE_DIR
void save_evidence(const std::string & name, const cv::Mat & bgr)
{
  const std::string path = std::string(VMT_EVIDENCE_DIR) + "/" + name;
  ASSERT_TRUE(cv::imwrite(path, bgr)) << "failed to write " << path;
}
#else
void save_evidence(const std::string &, const cv::Mat &) {}
#endif

}  // namespace

TEST(VmtArucoDetect, A_SingleMarker)
{
  constexpr int kId = 7;
  constexpr int kSide = 120;
  constexpr int kMargin = 40;
  cv::Mat canvas(400, 400, CV_8UC1, cv::Scalar(255));
  const cv::Mat patch = make_marker_patch(kId, kSide, kMargin);
  const int ox = 80;
  const int oy = 60;
  paste_gray(canvas, patch, ox, oy);

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(canvas, obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].id, kId);
  EXPECT_TRUE(all_corners_finite(obs[0]));

  // Corners should lie near the pasted marker interior (not image-sorted).
  const cv::Point2f c = centroid(obs[0]);
  const float expected_cx = static_cast<float>(ox + kMargin + kSide / 2);
  const float expected_cy = static_cast<float>(oy + kMargin + kSide / 2);
  EXPECT_NEAR(c.x, expected_cx, 25.f);
  EXPECT_NEAR(c.y, expected_cy, 25.f);

  cv::Mat bgr_in;
  cv::cvtColor(canvas, bgr_in, cv::COLOR_GRAY2BGR);
  save_evidence("single_marker_input.png", bgr_in);
  cv::Mat bgr = bgr_in.clone();
  ASSERT_TRUE(vmt::draw_marker_observations(bgr, obs));
  save_evidence("single_marker_annotated.png", bgr);
}

TEST(VmtArucoDetect, B_MultipleMarkers)
{
  cv::Mat canvas(720, 960, CV_8UC1, cv::Scalar(255));
  struct Placement { int id; int side; int x; int y; };
  const Placement places[] = {
    {3, 100, 40, 40},
    {12, 140, 360, 80},
    {41, 80, 700, 400},
  };
  for (const Placement & p : places) {
    paste_gray(canvas, make_marker_patch(p.id, p.side, 30), p.x, p.y);
  }

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(canvas, obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(obs.size(), 3u);

  for (const Placement & p : places) {
    const vmt::MarkerObservation * found = find_id(obs, p.id);
    ASSERT_NE(found, nullptr) << "missing id " << p.id;
    EXPECT_TRUE(all_corners_finite(*found));
    const cv::Point2f c = centroid(*found);
    const float ex = static_cast<float>(p.x + 30 + p.side / 2);
    const float ey = static_cast<float>(p.y + 30 + p.side / 2);
    EXPECT_NEAR(c.x, ex, 40.f) << "id " << p.id;
    EXPECT_NEAR(c.y, ey, 40.f) << "id " << p.id;
  }

  cv::Mat bgr_in;
  cv::cvtColor(canvas, bgr_in, cv::COLOR_GRAY2BGR);
  save_evidence("multi_marker_input.png", bgr_in);
  cv::Mat bgr = bgr_in.clone();
  ASSERT_TRUE(vmt::draw_marker_observations(bgr, obs));
  save_evidence("multi_marker_annotated.png", bgr);
}

TEST(VmtArucoDetect, C_RotatedMarkerCornerOrder)
{
  constexpr int kId = 5;
  constexpr int kSide = 150;
  cv::Mat patch = make_marker_patch(kId, kSide, 50);

  // Detect upright reference.
  vmt::ArucoDetector detector;
  vmt::MarkerObservationList upright_obs;
  ASSERT_EQ(detector.detect(patch, upright_obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(upright_obs.size(), 1u);

  // Rotate 90° CW about patch center and detect again.
  const cv::Point2f center(
    0.5f * static_cast<float>(patch.cols - 1),
    0.5f * static_cast<float>(patch.rows - 1));
  cv::Mat rot_m = cv::getRotationMatrix2D(center, -90.0, 1.0);
  cv::Mat rotated;
  cv::warpAffine(
    patch, rotated, rot_m, patch.size(), cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(255));

  vmt::MarkerObservationList rot_obs;
  ASSERT_EQ(detector.detect(rotated, rot_obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(rot_obs.size(), 1u);
  EXPECT_EQ(rot_obs[0].id, kId);
  EXPECT_TRUE(all_corners_finite(rot_obs[0]));

  // Transform upright corners by the same rotation; OpenCV corner index i must
  // still correspond to the same physical marker corner (not image-sorted).
  auto transform_pt = [&](cv::Point2f p) {
    return cv::Point2f(
      static_cast<float>(rot_m.at<double>(0, 0) * p.x +
        rot_m.at<double>(0, 1) * p.y + rot_m.at<double>(0, 2)),
      static_cast<float>(rot_m.at<double>(1, 0) * p.x +
        rot_m.at<double>(1, 1) * p.y + rot_m.at<double>(1, 2)));
  };

  for (int i = 0; i < 4; ++i) {
    const cv::Point2f expected =
      transform_pt(upright_obs[0].corners[static_cast<std::size_t>(i)]);
    const cv::Point2f got = rot_obs[0].corners[static_cast<std::size_t>(i)];
    EXPECT_NEAR(got.x, expected.x, 8.f) << "corner " << i;
    EXPECT_NEAR(got.y, expected.y, 8.f) << "corner " << i;
  }

  // Corners must not be sorted by image y then x (that would break IPPE).
  std::array<cv::Point2f, 4> sorted = rot_obs[0].corners;
  std::sort(sorted.begin(), sorted.end(), [](const cv::Point2f & a,
      const cv::Point2f & b) {
    if (a.y != b.y) {
      return a.y < b.y;
    }
    return a.x < b.x;
  });
  EXPECT_GT(max_abs_delta(sorted, rot_obs[0].corners), 1.f)
    << "corners unexpectedly match image-position sort order";

  cv::Mat bgr_in;
  cv::cvtColor(rotated, bgr_in, cv::COLOR_GRAY2BGR);
  save_evidence("rotated_marker_input.png", bgr_in);
  cv::Mat bgr = bgr_in.clone();
  ASSERT_TRUE(vmt::draw_marker_observations(bgr, rot_obs));
  save_evidence("rotated_marker_annotated.png", bgr);
}

TEST(VmtArucoDetect, D_PerspectiveDistortedMarker)
{
  constexpr int kId = 9;
  constexpr int kSide = 160;
  cv::Mat patch = make_marker_patch(kId, kSide, 60);
  const int w = patch.cols;
  const int h = patch.rows;

  // Mild perspective: pull top edge inward.
  const cv::Point2f src[4] = {
    {0.f, 0.f},
    {static_cast<float>(w - 1), 0.f},
    {static_cast<float>(w - 1), static_cast<float>(h - 1)},
    {0.f, static_cast<float>(h - 1)},
  };
  const float inset = 0.18f * static_cast<float>(w);
  const cv::Point2f dst[4] = {
    {inset, 10.f},
    {static_cast<float>(w - 1) - inset, 10.f},
    {static_cast<float>(w - 1) - 5.f, static_cast<float>(h - 1)},
    {5.f, static_cast<float>(h - 1)},
  };
  cv::Mat H = cv::getPerspectiveTransform(src, dst);
  cv::Mat warped;
  cv::warpPerspective(
    patch, warped, H, patch.size(), cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(255));

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(warped, obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].id, kId);
  EXPECT_TRUE(all_corners_finite(obs[0]));

  // Centroid should remain near the warped marker centre.
  const cv::Point2f c = centroid(obs[0]);
  EXPECT_GT(c.x, 0.2f * static_cast<float>(w));
  EXPECT_LT(c.x, 0.8f * static_cast<float>(w));
  EXPECT_GT(c.y, 0.2f * static_cast<float>(h));
  EXPECT_LT(c.y, 0.9f * static_cast<float>(h));

  cv::Mat bgr_in;
  cv::cvtColor(warped, bgr_in, cv::COLOR_GRAY2BGR);
  save_evidence("perspective_marker_input.png", bgr_in);
  cv::Mat bgr = bgr_in.clone();
  ASSERT_TRUE(vmt::draw_marker_observations(bgr, obs));
  save_evidence("perspective_marker_annotated.png", bgr);
}

TEST(VmtArucoDetect, E_ImageFormatsGrayAndBgr)
{
  constexpr int kId = 2;
  cv::Mat gray(360, 360, CV_8UC1, cv::Scalar(255));
  paste_gray(gray, make_marker_patch(kId, 120, 40), 70, 70);

  cv::Mat bgr;
  cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs_gray;
  vmt::MarkerObservationList obs_bgr;
  ASSERT_EQ(detector.detect(gray, obs_gray), vmt::DetectStatus::Ok);
  ASSERT_EQ(detector.detect(bgr, obs_bgr), vmt::DetectStatus::Ok);
  ASSERT_EQ(obs_gray.size(), 1u);
  ASSERT_EQ(obs_bgr.size(), 1u);
  EXPECT_EQ(obs_gray[0].id, kId);
  EXPECT_EQ(obs_bgr[0].id, kId);
  EXPECT_LT(max_abs_delta(obs_gray[0].corners, obs_bgr[0].corners), 1.5f);
}

TEST(VmtArucoDetect, F_NoMarkers)
{
  cv::Mat blank(240, 320, CV_8UC1, cv::Scalar(200));
  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(blank, obs), vmt::DetectStatus::Ok);
  EXPECT_TRUE(obs.empty());
}

TEST(VmtArucoDetect, G_InvalidInput)
{
  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;

  cv::Mat empty;
  EXPECT_EQ(detector.detect(empty, obs), vmt::DetectStatus::EmptyImage);
  EXPECT_TRUE(obs.empty());

  cv::Mat zero_size(0, 10, CV_8UC1);
  EXPECT_EQ(detector.detect(zero_size, obs), vmt::DetectStatus::EmptyImage);

  cv::Mat f32(100, 100, CV_32FC1, cv::Scalar(0.5f));
  EXPECT_EQ(detector.detect(f32, obs), vmt::DetectStatus::UnsupportedFormat);

  cv::Mat bgra(100, 100, CV_8UC4, cv::Scalar(0, 0, 0, 255));
  EXPECT_EQ(detector.detect(bgra, obs), vmt::DetectStatus::UnsupportedFormat);
}

TEST(VmtArucoDetect, H_InputPreservation)
{
  cv::Mat image(400, 400, CV_8UC1, cv::Scalar(255));
  paste_gray(image, make_marker_patch(11, 100, 30), 50, 50);
  const cv::Mat before = image.clone();

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(image, obs), vmt::DetectStatus::Ok);
  ASSERT_FALSE(obs.empty());

  ASSERT_EQ(image.size(), before.size());
  ASSERT_EQ(image.type(), before.type());
  EXPECT_EQ(cv::norm(image, before, cv::NORM_INF), 0.0);
}

TEST(VmtArucoDetect, I_DuplicateIdsPreserved)
{
  constexpr int kId = 17;
  cv::Mat canvas(500, 700, CV_8UC1, cv::Scalar(255));
  paste_gray(canvas, make_marker_patch(kId, 110, 35), 40, 60);
  paste_gray(canvas, make_marker_patch(kId, 110, 35), 380, 200);

  vmt::ArucoDetector detector;
  vmt::MarkerObservationList obs;
  ASSERT_EQ(detector.detect(canvas, obs), vmt::DetectStatus::Ok);
  EXPECT_EQ(count_id(obs, kId), 2)
    << "duplicate decoded IDs must not be collapsed";

  // Distinct spatial locations.
  std::vector<cv::Point2f> centres;
  for (const auto & o : obs) {
    if (o.id == kId) {
      centres.push_back(centroid(o));
    }
  }
  ASSERT_EQ(centres.size(), 2u);
  const float dx = centres[0].x - centres[1].x;
  const float dy = centres[0].y - centres[1].y;
  EXPECT_GT(std::sqrt(dx * dx + dy * dy), 100.f);
}
