/**
 * NAM-A4 — pose history, delayed triangulation, init covariance, grouped augment.
 */

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "delayed_triangulation.hpp"
#include "landmark_initialization.hpp"
#include "navigation_filter.hpp"
#include "quaternion_math.hpp"
#include "visual_measurements.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

using nam::CameraModelConfig;
using nam::CameraPoseHistory;
using nam::CameraPoseRecord;
using nam::GroupedLandmarkBirth;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::LandmarkInitCandidate;
using nam::LandmarkInitializationConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::TriangulationConfig;
using nam::TriangulationStatus;
using nam::TriangulationView;
using nam::kNavStateDim;
using nam::make_default_slam_payload_camera_model;
using nam::quat_identity;

#ifndef NAM_A4_ARTIFACTS_DIR
#define NAM_A4_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a4/artifacts"
#endif

namespace
{

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

NavigationState nav_at(const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(quat_identity());
  s.set_position_world(p);
  return s;
}

CameraPoseRecord make_pose_rec(
  std::int64_t stamp, std::uint64_t seq, const NavigationState & nav,
  const CameraModelConfig & cam)
{
  CameraPoseRecord r;
  r.acquisition_stamp = stamp;
  r.frame_sequence = seq;
  r.calibration_generation = cam.generation;
  EXPECT_TRUE(nam::compute_camera_pose(nav, cam, r.pose));
  r.P_RR = arma::eye<arma::mat>(13, 13) * 0.01;
  r.has_P_RR = true;
  return r;
}

TriangulationView make_view(
  std::int64_t stamp, std::uint64_t seq, double u, double vv,
  std::uint64_t cal)
{
  TriangulationView out;
  out.acquisition_stamp = stamp;
  out.frame_sequence = seq;
  out.calibration_generation = cal;
  out.u = u;
  out.v = vv;
  return out;
}

}  // namespace

TEST(NamA4PoseHistory, InsertFindExpire)
{
  CameraPoseHistory hist(nam::CameraPoseHistoryConfig{4, 0});
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  for (int i = 0; i < 6; ++i) {
    ASSERT_TRUE(hist.insert(
      make_pose_rec(1000 * (i + 1), i, nav_at(v3(0.1 * i, 0, 10)), cam)));
  }
  EXPECT_EQ(hist.size(), 4u);
  EXPECT_FALSE(hist.find(1000).has_value());
  EXPECT_TRUE(hist.find(6000).has_value());
}

TEST(NamA4Triangulation, TwoViewTranslation)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(2.0, 0.5, 1.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;

  for (int i = 0; i < 2; ++i) {
    const auto nav = nav_at(v3(0.5 * i, 0.0, 8.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    ASSERT_TRUE(nam::projection_is_geometrically_valid(proj.status));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }

  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.1;
  tcfg.min_parallax_rad = 0.01;
  tcfg.max_reprojection_error_px = 2.0;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  ASSERT_EQ(r.status, TriangulationStatus::Eligible) << static_cast<int>(r.status);
  EXPECT_LT(arma::norm(r.position_world - m_true), 0.05);
  EXPECT_LT(r.reprojection_rmse_px, 1.0);

  std::ofstream ofs(std::string(NAM_A4_ARTIFACTS_DIR) + "/triangulation_fixtures.csv",
                    std::ios::app);
  ofs << "two_view," << r.parallax_rad << ","
      << arma::norm(r.position_world - m_true) << "," << r.reprojection_rmse_px
      << ",PASS\n";
}

TEST(NamA4Triangulation, PureRotationRejected)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(1.0, 0.0, 2.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  // Same camera center, rotated attitude — insufficient baseline.
  for (int i = 0; i < 2; ++i) {
    NavigationState nav = nav_at(v3(0.0, 0.0, 8.0));
    if (i == 1) {
      // Small yaw via quaternion about Z — still same position.
      nav.set_quaternion(arma::vec::fixed<4>({0.99875, 0.0, 0.0, 0.049979}));
    }
    ASSERT_TRUE(hist.insert(make_pose_rec(1000 * (i + 1), i, nav, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav, m_true, cam, proj));
    views.push_back(make_view(
      1000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }
  TriangulationConfig tcfg;
  tcfg.min_baseline_m = 0.15;
  auto r = nam::triangulate_candidate(views, hist, cam, tcfg);
  EXPECT_EQ(r.status, TriangulationStatus::InsufficientBaseline);
}

TEST(NamA4InitCov, NavigationCrossNonzero)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_true = v3(1.5, 0.2, 2.0);
  CameraPoseHistory hist;
  std::vector<TriangulationView> views;
  NavigationState nav_cur;
  for (int i = 0; i < 2; ++i) {
    nav_cur = nav_at(v3(0.4 * i, 0.0, 9.0));
    ASSERT_TRUE(hist.insert(make_pose_rec(2000 * (i + 1), i, nav_cur, cam)));
    nam::LandmarkProjection proj;
    ASSERT_TRUE(nam::project_landmark(nav_cur, m_true, cam, proj));
    views.push_back(make_view(
      2000 * (i + 1), i, proj.pixel(0), proj.pixel(1), cam.generation));
  }

  NavigationFilter filt(
    nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 100);
  ASSERT_TRUE(filt.initialize(nav_cur, arma::eye(kNavStateDim, kNavStateDim) * 0.05));

  LandmarkInitCandidate cand;
  cand.proposed_id = 42;
  cand.views = views;
  LandmarkInitializationConfig icfg;
  icfg.Landmark_init_enable = true;
  auto prod = nam::evaluate_landmark_initialization(
    cand, hist, filt.augmented_covariance(), nav_cur, cam, icfg);
  ASSERT_EQ(prod.status, TriangulationStatus::Eligible) << static_cast<int>(prod.status);
  EXPECT_GT(arma::abs(prod.cross_covariance).max(), 0.0);
  EXPECT_TRUE(prod.landmark_covariance.is_finite());

  GroupedLandmarkBirth birth;
  birth.id = prod.landmark_id;
  birth.position = prod.position_world;
  birth.J_R = prod.J_R;
  birth.R_cond = prod.R_cond;
  ASSERT_EQ(
    filt.augment_landmarks_grouped({birth}, true).status,
    LandmarkAugmentStatus::Accepted);
  EXPECT_EQ(filt.landmark_count(), 1u);
  // MappingOnly nav marginal preserved by augment (mean nav unchanged).
  EXPECT_NEAR(
    arma::norm(filt.state().position_world() - nav_cur.position_world()), 0.0,
    1e-12);
}

TEST(NamA4GroupedAugment, FasterThanSequential)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  NavigationFilter base(
    nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 100);
  ASSERT_TRUE(base.initialize(
    nav_at(v3(0, 0, 10)), arma::eye(kNavStateDim, kNavStateDim) * 0.02));

  // Seed existing landmarks so D is nontrivial.
  for (int i = 0; i < 25; ++i) {
    ASSERT_EQ(
      base.augment_landmark(
           static_cast<LandmarkId>(100 + i), v3(i * 0.1, 0, 1),
           arma::zeros(base.augmented_state().n_elem, 3),
           arma::eye(3, 3) * 0.1)
        .status,
      LandmarkAugmentStatus::Accepted);
  }

  std::vector<GroupedLandmarkBirth> births;
  for (int i = 0; i < 3; ++i) {
    GroupedLandmarkBirth b;
    b.id = static_cast<LandmarkId>(1000 + i);
    b.position = v3(5 + i, 1, 2);
    b.J_R = arma::zeros(3, kNavStateDim);
    b.J_R.cols(7, 9) = arma::eye(3, 3);
    b.R_cond = arma::eye(3, 3) * 0.5;
    births.push_back(b);
  }

  NavigationFilter g = base;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(
    g.augment_landmarks_grouped(births, true).status,
    LandmarkAugmentStatus::Accepted);
  const auto t1 = std::chrono::steady_clock::now();

  NavigationFilter s = base;
  const auto t2 = std::chrono::steady_clock::now();
  for (const auto & b : births) {
    ASSERT_EQ(
      s.augment_landmark_from_navigation(b.id, b.position, b.J_R, b.R_cond)
        .status,
      LandmarkAugmentStatus::Accepted);
  }
  const auto t3 = std::chrono::steady_clock::now();

  const double g_ms =
    std::chrono::duration<double, std::milli>(t1 - t0).count();
  const double s_ms =
    std::chrono::duration<double, std::milli>(t3 - t2).count();
  std::ofstream ofs(std::string(NAM_A4_ARTIFACTS_DIR) + "/augment_perf.csv");
  ofs << "N_existing,L,grouped_ms,sequential_ms,speedup\n";
  ofs << "25,3," << g_ms << "," << s_ms << ","
      << ((g_ms > 0) ? s_ms / g_ms : 0) << "\n";
  EXPECT_EQ(g.landmark_count(), s.landmark_count());
  // Grouped fast path should beat sequential (which does full eig each time).
  EXPECT_LT(g_ms, s_ms);
}
