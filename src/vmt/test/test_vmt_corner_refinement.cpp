// Adaptive corner refinement tests with exact subpixel corners (VMT-IMPL-A8b5b0a).

#include "aruco_detector.hpp"
#include "pnp_covariance.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace
{

using Quad = std::array<cv::Point2f, 4>;
using vmt::ArucoCornerRefine;
using vmt::CornerRefinement;

constexpr int kSs = 8;         // supersampling per image pixel
constexpr int kModulePx = 40;  // texture pixels per module

// Margins of 1+ modules are used where a test needs every marker decoded: below
// that OpenCV may merge the board and marker outlines (minMarkerDistanceRate).
//
// Supersampled scene. Pixel centres are integers, so image coordinate g maps to
// supersampled coordinate kSs * (g + 0.5) - 0.5.
class Scene
{
public:
  Scene(int w, int h)
  : size_(w, h), big_(h * kSs, w * kSs, CV_8UC1, cv::Scalar(105)) {}

  void add(int id, const Quad & gt, double margin_modules, int dict = cv::aruco::DICT_4X4_50)
  {
    const auto d = cv::aruco::getPredefinedDictionary(dict);
    const int side = (d->markerSize + 2) * kModulePx;
    const int m = static_cast<int>(margin_modules * kModulePx);
    cv::Mat bits;
    cv::aruco::drawMarker(d, id, side, bits, 1);
    bits = bits * (205.0 / 255.0);
    cv::Mat tex(side + 2 * m, side + 2 * m, CV_8UC1, cv::Scalar(205));
    bits.copyTo(tex(cv::Rect(m, m, side, side)));
    const float a = static_cast<float>(m) - 0.5f;
    const float b = a + static_cast<float>(side);
    const std::vector<cv::Point2f> src{{a, a}, {b, a}, {b, b}, {a, b}};
    std::vector<cv::Point2f> dst;
    for (const auto & g : gt) {
      dst.emplace_back(kSs * (g.x + 0.5f) - 0.5f, kSs * (g.y + 0.5f) - 0.5f);
    }
    cv::warpPerspective(
      tex, big_, cv::getPerspectiveTransform(src, dst), big_.size(),
      cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
  }

  cv::Mat render() const
  {
    cv::Mat img;
    cv::resize(big_, img, size_, 0, 0, cv::INTER_AREA);
    return img;
  }

private:
  cv::Size size_;
  cv::Mat big_;
};

Quad square(double cx, double cy, double side, double deg)
{
  const double t = deg * CV_PI / 180.0;
  const double s[4][2] = {{-.5, -.5}, {.5, -.5}, {.5, .5}, {-.5, .5}};
  Quad q;
  for (int i = 0; i < 4; ++i) {
    const double x = s[i][0] * side, y = s[i][1] * side;
    q[i] = cv::Point2f(
      static_cast<float>(cx + x * std::cos(t) - y * std::sin(t)),
      static_cast<float>(cy + x * std::sin(t) + y * std::cos(t)));
  }
  return q;
}

vmt::ArucoDetectorConfig mode(ArucoCornerRefine r)
{
  vmt::ArucoDetectorConfig c;
  c.corner_refine = r;
  return c;
}

vmt::MarkerObservationList detect(
  const cv::Mat & img, const vmt::ArucoDetectorConfig & c)
{
  vmt::MarkerObservationList obs;
  EXPECT_EQ(vmt::ArucoDetector(c).detect(img, obs), vmt::DetectStatus::Ok);
  return obs;
}

struct Stats
{
  double sq = 0, out = 0;
  int n = 0;
  void add(const Quad & got, const Quad & gt)
  {
    const cv::Point2f c = (gt[0] + gt[1] + gt[2] + gt[3]) * 0.25f;
    for (int i = 0; i < 4; ++i) {
      const cv::Point2f e = got[i] - gt[i], u = gt[i] - c;
      sq += e.dot(e);
      out += e.dot(u) / cv::norm(u);
      ++n;
    }
  }
  double rmse() const {return std::sqrt(sq / n);}
  double outward() const {return out / n;}
};

// Accuracy over a deterministic sweep of rotations and subpixel offsets.
Stats sweep(double side, double margin, ArucoCornerRefine r)
{
  Stats s;
  int seen = 0;
  const int w = static_cast<int>(side * 2.6) + 40;
  for (int k = 0; k < 18; ++k) {
    const Quad gt = square(
      w / 2.0 + 0.13 * (k % 7), w / 2.0 + 0.19 * (k % 5), side, 3.0 + 20.0 * k);
    Scene scene(w, w);
    scene.add(k, gt, margin);
    const auto obs = detect(scene.render(), mode(r));
    if (obs.size() == 1 && obs[0].id == k) {
      s.add(obs[0].corners, gt);
      ++seen;
    }
  }
  EXPECT_GE(seen, 14) << "side " << side;
  return s;
}

}  // namespace

TEST(VmtCornerRefinement, AdaptiveIsTheProductionDefault)
{
  const vmt::ArucoDetectorConfig def;
  EXPECT_EQ(def.corner_refine, ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_DOUBLE_EQ(def.adaptive_window_beta, 0.40);
  EXPECT_EQ(def.adaptive_window_min, 2);
  EXPECT_EQ(def.adaptive_window_max, 5);
  Scene scene(140, 140);
  scene.add(7, square(70.4, 70.2, 40, 25), 0.75);
  vmt::MarkerObservationList obs;
  ASSERT_EQ(vmt::ArucoDetector().detect(scene.render(), obs), vmt::DetectStatus::Ok);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].refinement, CornerRefinement::Refined);
  EXPECT_EQ(obs[0].refinement_window_px, 2);
}

TEST(VmtCornerRefinement, A_WindowFollowsMarkerSize)
{
  const auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  // floor(0.4 * side / 6)
  EXPECT_EQ(vmt::adaptive_refinement_window(square(200, 200, 40, 10), 6, c), 2);
  EXPECT_EQ(vmt::adaptive_refinement_window(square(200, 200, 50, 10), 6, c), 3);
  EXPECT_EQ(vmt::adaptive_refinement_window(square(200, 200, 65, 10), 6, c), 4);
}

TEST(VmtCornerRefinement, B_ModuleCountComesFromDictionary)
{
  const Quad gt = square(120.2, 120.4, 100, 12);
  auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  c.adaptive_window_max = 20;
  for (const auto & [dict, window] : {std::pair{cv::aruco::DICT_4X4_50, 6},
      std::pair{cv::aruco::DICT_6X6_50, 4}})
  {
    Scene scene(240, 240);
    scene.add(5, gt, 2.0, dict);
    c.dictionary_id = dict;
    const auto obs = detect(scene.render(), c);
    ASSERT_EQ(obs.size(), 1u);
    // 100 px / 6 modules -> 6; 100 px / 8 modules -> 4 (contour is ~1 px small).
    EXPECT_EQ(obs[0].refinement_window_px, window);
  }
}

TEST(VmtCornerRefinement, C_WindowBoundsAndInvalidInputs)
{
  auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_EQ(vmt::adaptive_refinement_window(square(50, 50, 12, 0), 6, c), 2);
  EXPECT_EQ(vmt::adaptive_refinement_window(square(500, 500, 600, 0), 6, c), 5);
  EXPECT_EQ(vmt::adaptive_refinement_window(square(50, 50, 40, 0), 0, c), 0);
  EXPECT_EQ(vmt::adaptive_refinement_window(Quad{}, 6, c), 0);
  c.adaptive_window_beta = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(vmt::adaptive_refinement_window(square(50, 50, 40, 0), 6, c), 0);
  c = mode(ArucoCornerRefine::AdaptiveSubpix);
  c.adaptive_window_min = 6;
  EXPECT_EQ(vmt::adaptive_refinement_window(square(50, 50, 40, 0), 6, c), 0);
}

TEST(VmtCornerRefinement, D_PerspectiveUsesShortestEdge)
{
  // Strong foreshortening: long edges ~100 px, short edge 45 px.
  const Quad gt{{{60.3f, 60.2f}, {120.7f, 75.4f}, {120.7f, 120.9f}, {60.3f, 160.6f}}};
  const auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_EQ(vmt::adaptive_refinement_window(gt, 6, c), 3);
  Scene scene(200, 220);
  scene.add(9, gt, 0.75);
  const cv::Mat img = scene.render();
  const auto a = detect(img, c), n = detect(img, mode(ArucoCornerRefine::None));
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_EQ(a[0].refinement, CornerRefinement::Refined);
  Stats sa, sn;
  sa.add(a[0].corners, gt);
  sn.add(n[0].corners, gt);
  EXPECT_LT(sa.rmse(), sn.rmse());
  EXPECT_LT(sa.rmse(), 0.6);
}

TEST(VmtCornerRefinement, E_SmallMarkers)
{
  const double a = sweep(24, 0.75, ArucoCornerRefine::AdaptiveSubpix).rmse();
  EXPECT_LT(a, sweep(24, 0.75, ArucoCornerRefine::None).rmse());
  EXPECT_LT(a, 0.7);
}

TEST(VmtCornerRefinement, F_LargeMarkers)
{
  const double a = sweep(180, 1.0, ArucoCornerRefine::AdaptiveSubpix).rmse();
  EXPECT_LT(a, sweep(180, 1.0, ArucoCornerRefine::None).rmse());
  EXPECT_LT(a, 0.4);
}

// Regression for the A8b5b0 finding. The only change between the two fixed-5
// sweeps is the white margin, which isolates the outer edge as the attractor.
TEST(VmtCornerRefinement, FixedWindowOutwardBiasIsReproducedAndRemoved)
{
  const Stats narrow = sweep(32, 0.75, ArucoCornerRefine::Subpix);
  const Stats wide = sweep(32, 2.0, ArucoCornerRefine::Subpix);
  const Stats adaptive = sweep(32, 0.75, ArucoCornerRefine::AdaptiveSubpix);
  EXPECT_GT(narrow.outward(), 0.4);
  EXPECT_LT(wide.outward(), 0.1);
  EXPECT_LT(std::abs(adaptive.outward()), 0.4);
  EXPECT_LT(adaptive.rmse(), 0.5 * narrow.rmse());
}

TEST(VmtCornerRefinement, G_NearImageBoundary)
{
  // Black corner 5 px from the left/top edges; the board is partly cropped.
  const Quad gt = square(5.4 + 30, 5.6 + 30, 60, 0);
  Scene scene(160, 160);
  scene.add(4, gt, 0.75);
  const auto obs = detect(scene.render(), mode(ArucoCornerRefine::AdaptiveSubpix));
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].refinement, CornerRefinement::Refined);
  Stats s;
  s.add(obs[0].corners, gt);
  EXPECT_LT(s.rmse(), 0.6);
}

TEST(VmtCornerRefinement, H_FallbackKeepsOriginalCorners)
{
  const cv::Size size(100, 100);
  const Quad q = square(50, 50, 40, 0);
  EXPECT_TRUE(vmt::refined_corners_acceptable(q, q, 2, size));
  Quad r = q;
  r[1].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(vmt::refined_corners_acceptable(q, r, 2, size));
  r = q;
  r[2].x += 2.5f;  // more than the window
  EXPECT_FALSE(vmt::refined_corners_acceptable(q, r, 2, size));
  const Quad edge = square(20.5, 50, 40, 0);
  r = edge;
  r[0].x = -0.5f;  // outside the image
  EXPECT_FALSE(vmt::refined_corners_acceptable(edge, r, 2, size));
  const Quad tiny = square(50, 50, 3, 0);
  r = tiny;
  std::swap(r[0], r[1]);  // crossed quad, within the displacement limit
  EXPECT_FALSE(vmt::refined_corners_acceptable(tiny, r, 5, size));
  r = tiny;
  r[1] = r[0];  // collapsed edge
  EXPECT_FALSE(vmt::refined_corners_acceptable(tiny, r, 5, size));

  // cornerSubPix cannot run on an image this small.
  vmt::MarkerObservation obs;
  obs.id = 8;
  obs.corners = square(4, 4, 4, 0);
  const Quad before = obs.corners;
  const auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  vmt::refine_corners_adaptive(cv::Mat(8, 8, CV_8UC1, cv::Scalar(0)), 6, c, obs);
  EXPECT_EQ(obs.refinement, CornerRefinement::FellBack);
  EXPECT_EQ(obs.corners, before);

  // OpenCV exception: a corner outside the image trips its input assertion.
  obs.corners = square(98, 50, 20, 0);
  const Quad outside = obs.corners;
  vmt::refine_corners_adaptive(cv::Mat(100, 100, CV_8UC1, cv::Scalar(0)), 6, c, obs);
  EXPECT_EQ(obs.refinement, CornerRefinement::FellBack);
  EXPECT_EQ(obs.corners, outside);

  // Through the detector: an unusable config still yields the decoded marker.
  Scene scene(120, 120);
  scene.add(6, square(60.3, 60.1, 50, 15), 0.75);
  auto bad = c;
  bad.adaptive_window_beta = -1.0;
  const auto fb = detect(scene.render(), bad);
  const auto raw = detect(scene.render(), mode(ArucoCornerRefine::None));
  ASSERT_EQ(fb.size(), 1u);
  ASSERT_EQ(raw.size(), 1u);
  EXPECT_EQ(fb[0].id, 6);
  EXPECT_EQ(fb[0].refinement, CornerRefinement::FellBack);
  EXPECT_EQ(fb[0].corners, raw[0].corners);
}

TEST(VmtCornerRefinement, I_IdentityAndCornerOrder)
{
  for (int deg : {0, 45, 90, 135, 180, 225, 270, 315}) {
    const Quad gt = square(70.3, 70.6, 48, deg);
    Scene scene(140, 140);
    scene.add(23, gt, 1.0);
    const auto obs = detect(scene.render(), mode(ArucoCornerRefine::AdaptiveSubpix));
    ASSERT_EQ(obs.size(), 1u) << deg;
    EXPECT_EQ(obs[0].id, 23);
    for (int i = 0; i < 4; ++i) {
      EXPECT_LT(cv::norm(obs[0].corners[i] - gt[i]), 1.5) << deg << " corner " << i;
    }
  }
}

TEST(VmtCornerRefinement, J_MarkersProcessedIndependently)
{
  const std::vector<std::pair<int, Quad>> m{
    {3, square(60.2, 80.1, 32, 20)},
    {12, square(170.4, 80.7, 60, 50)},
    {42, square(340.3, 110.2, 120, 5)}};
  Scene all(460, 220);
  for (const auto & [id, q] : m) {all.add(id, q, 1.0);}
  const auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  const auto obs = detect(all.render(), c);
  ASSERT_EQ(obs.size(), 3u);
  std::vector<int> windows(3, 0);
  for (std::size_t k = 0; k < 3; ++k) {
    Scene one(460, 220);
    one.add(m[k].first, m[k].second, 1.0);
    const auto alone = detect(one.render(), c);
    ASSERT_EQ(alone.size(), 1u);
    for (const auto & o : obs) {
      if (o.id == m[k].first) {
        windows[k] = o.refinement_window_px;
        EXPECT_EQ(o.corners, alone[0].corners) << o.id;
      }
    }
  }
  EXPECT_EQ(windows, (std::vector<int>{2, 3, 5}));
}

TEST(VmtCornerRefinement, K_GrayAndBgrAgree)
{
  Scene scene(140, 140);
  scene.add(18, square(70.4, 70.2, 50, 33), 0.75);
  const cv::Mat gray = scene.render();
  cv::Mat bgr;
  cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
  const auto c = mode(ArucoCornerRefine::AdaptiveSubpix);
  const auto a = detect(gray, c), b = detect(bgr, c);
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_EQ(a[0].corners, b[0].corners);
}

TEST(VmtCornerRefinement, L_PnpAndCovarianceAcceptRefinedCorners)
{
  // Fronto-parallel 1.5 m marker, 32 px wide with f = 320 px: depth is 15 m.
  vmt::CameraCalibration cal;
  cal.K = cv::Matx33d(320, 0, 119.5, 0, 320, 119.5, 0, 0, 1);
  cal.image_width = cal.image_height = 240;
  double err[2] = {0, 0};
  const ArucoCornerRefine modes[2] = {
    ArucoCornerRefine::Subpix, ArucoCornerRefine::AdaptiveSubpix};
  for (int k = 0; k < 9; ++k) {
    Scene scene(240, 240);
    scene.add(3, square(119.5 + 0.1 * k, 119.5, 32, 5 + 10 * k), 0.75);
    const cv::Mat img = scene.render();
    for (int j = 0; j < 2; ++j) {
      const auto obs = detect(img, mode(modes[j]));
      ASSERT_EQ(obs.size(), 1u);
      vmt::MarkerPoseResult pose;
      ASSERT_EQ(
        vmt::SquareMarkerPnp().localize(obs[0], cal, 1.5, pose),
        vmt::LocalizeStatus::Ok);
      ASSERT_FALSE(pose.candidates.empty());
      vmt::PnpCovarianceResult cov;
      vmt::PnpCovarianceEstimator().estimate(
        pose.candidates[0], cal, 1.5, vmt::ImageNoiseModel{}, cov);
      EXPECT_TRUE(cov.covariance_valid);
      err[j] += std::abs(pose.candidates[0].tvec[2] - 15.0) / 9;
    }
  }
  EXPECT_LT(err[1], 0.5 * err[0]);
}

TEST(VmtCornerRefinement, M_HistoricalFixedModeUnchanged)
{
  const auto fixed = mode(ArucoCornerRefine::Subpix);
  EXPECT_EQ(fixed.corner_refinement_win_size, 5);
  Scene scene(140, 140);
  scene.add(7, square(70.4, 70.2, 40, 25), 0.75);
  const cv::Mat img = scene.render();
  auto p = cv::aruco::DetectorParameters::create();
  p->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(
    img, cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), corners, ids, p);
  const auto obs = detect(img, fixed);
  ASSERT_EQ(obs.size(), 1u);
  ASSERT_EQ(corners.size(), 1u);
  EXPECT_EQ(obs[0].refinement, CornerRefinement::NotApplied);
  for (int i = 0; i < 4; ++i) {EXPECT_EQ(obs[0].corners[i], corners[0][i]);}
}
