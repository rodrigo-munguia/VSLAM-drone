/**
 * NAM-A2b.4 Gate A — camera geometry, projection, multi-mount fixtures.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"
#include "visual_measurements.hpp"

using nam::CameraExtrinsics;
using nam::CameraIntrinsics;
using nam::CameraModelConfig;
using nam::CameraPose;
using nam::LandmarkProjection;
using nam::NavigationState;
using nam::ProjectionStatus;
using nam::camera_to_ahrs_rotation;
using nam::compute_camera_pose;
using nam::make_default_slam_payload_camera_model;
using nam::project_camera_point;
using nam::project_landmark;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::quaternion_from_ros_xyzw;
using nam::rotation_matrix_WB;
using nam::validate_camera_model;
using nam::world_point_to_camera;

namespace
{

constexpr double kGeomTol = 1e-12;
constexpr double kPixelTol = 1e-10;

double g_max_tf_err = 0.0;
double g_max_pixel_err = 0.0;
double g_max_fixture_err = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

NavigationState make_nav(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(v3(0.1, -0.2, 0.05));
  s.set_position_world(p);
  s.set_velocity_world(v3(1.0, 0.5, -0.1));
  return s;
}

CameraModelConfig synthetic_identity_camera()
{
  CameraModelConfig m;
  m.intrinsics.width = 640;
  m.intrinsics.height = 480;
  m.intrinsics.fx = 500.0;
  m.intrinsics.fy = 480.0;
  m.intrinsics.cx = 320.0;
  m.intrinsics.cy = 240.0;
  m.intrinsics.distortion_k.zeros();
  m.extrinsics.p_AC.zeros();
  m.extrinsics.q_AC = quat_identity();
  m.min_depth_m = 0.1;
  return m;
}

// Independent R from unit Hamilton quaternion (same formula as NAM docs).
arma::mat::fixed<3, 3> independent_R(const arma::vec::fixed<4> & q_in)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(quat_normalize(q_in, q));
  const double w = q(0), x = q(1), y = q(2), z = q(3);
  arma::mat::fixed<3, 3> R;
  R(0, 0) = 1.0 - 2.0 * (y * y + z * z);
  R(0, 1) = 2.0 * (x * y - w * z);
  R(0, 2) = 2.0 * (x * z + w * y);
  R(1, 0) = 2.0 * (x * y + w * z);
  R(1, 1) = 1.0 - 2.0 * (x * x + z * z);
  R(1, 2) = 2.0 * (y * z - w * x);
  R(2, 0) = 2.0 * (x * z - w * y);
  R(2, 1) = 2.0 * (y * z + w * x);
  R(2, 2) = 1.0 - 2.0 * (x * x + y * y);
  return R;
}

}  // namespace

TEST(NamA2b4GateA, DefaultCalibrationMatchesPackagedPinhole)
{
  const CameraModelConfig m = make_default_slam_payload_camera_model();
  ASSERT_TRUE(validate_camera_model(m));
  EXPECT_EQ(m.intrinsics.width, 400);
  EXPECT_EQ(m.intrinsics.height, 240);
  EXPECT_NEAR(m.intrinsics.fx, 200.15932880629782, 1e-9);
  EXPECT_NEAR(m.intrinsics.fy, 200.15932880629782, 1e-9);
  EXPECT_NEAR(m.intrinsics.cx, 199.5, 1e-12);
  EXPECT_NEAR(m.intrinsics.cy, 119.5, 1e-12);
  EXPECT_NEAR(m.extrinsics.p_AC(0), 0.1, 1e-15);
  EXPECT_NEAR(arma::norm(m.extrinsics.p_AC), 0.1, 1e-15);
  EXPECT_NEAR(m.min_depth_m, 0.1, 1e-15);
  for (arma::uword i = 0; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(m.intrinsics.distortion_k(i), 0.0);
  }
}

TEST(NamA2b4GateA, KnownAxisExtrinsicOpticalAxesInAhrs)
{
  const CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::mat::fixed<3, 3> R_AC;
  ASSERT_TRUE(camera_to_ahrs_rotation(m.extrinsics, R_AC));

  // slam-default q_xyzw = [√½, −√½, 0, 0] → NAM [0, √½, −√½, 0]
  // R_AC ≈ [[0,-1,0],[-1,0,0],[0,0,-1]]
  const arma::mat::fixed<3, 3> R_ref = {
    {0.0, -1.0, 0.0},
    {-1.0, 0.0, 0.0},
    {0.0, 0.0, -1.0}};
  const double err = arma::abs(R_AC - R_ref).max();
  EXPECT_LT(err, 1e-12);

  const arma::vec::fixed<3> x_A = R_AC * v3(1, 0, 0);
  const arma::vec::fixed<3> y_A = R_AC * v3(0, 1, 0);
  const arma::vec::fixed<3> z_A = R_AC * v3(0, 0, 1);
  EXPECT_LT(arma::norm(x_A - v3(0, -1, 0)), 1e-12);
  EXPECT_LT(arma::norm(y_A - v3(-1, 0, 0)), 1e-12);
  EXPECT_LT(arma::norm(z_A - v3(0, 0, -1)), 1e-12);

  // Level payload: world point below AHRS maps to +Z_C (in front of camera).
  NavigationState nav = make_nav(quat_identity(), v3(0, 0, 10));
  arma::vec::fixed<3> m_C;
  ASSERT_TRUE(world_point_to_camera(nav, v3(0.1, 0, 0), m, m_C));
  EXPECT_GT(m_C(2), 0.0);
  EXPECT_NEAR(m_C(0), 0.0, 1e-12);
  EXPECT_NEAR(m_C(1), 0.0, 1e-12);
  EXPECT_NEAR(m_C(2), 10.0, 1e-12);
}

TEST(NamA2b4GateA, OpticalAxisProjectsToPrincipalPoint)
{
  CameraModelConfig m = synthetic_identity_camera();
  NavigationState nav = make_nav(quat_identity(), v3(0, 0, 0));
  LandmarkProjection proj;
  ASSERT_TRUE(project_landmark(nav, v3(0, 0, 5), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::ValidInsideImage);
  EXPECT_NEAR(proj.pixel(0), m.intrinsics.cx, kPixelTol);
  EXPECT_NEAR(proj.pixel(1), m.intrinsics.cy, kPixelTol);
}

TEST(NamA2b4GateA, KnownAnswerPinholeDisplacements)
{
  CameraModelConfig m = synthetic_identity_camera();
  NavigationState nav = make_nav(quat_identity(), v3(0, 0, 0));
  // m_C = [1, -2, 4] → u = 500*1/4+320, v = 480*(-2)/4+240
  LandmarkProjection proj;
  ASSERT_TRUE(project_landmark(nav, v3(1, -2, 4), m, proj));
  EXPECT_NEAR(proj.pixel(0), 500.0 * 0.25 + 320.0, kPixelTol);
  EXPECT_NEAR(proj.pixel(1), 480.0 * (-0.5) + 240.0, kPixelTol);
  g_max_pixel_err = std::max(
    g_max_pixel_err,
    std::max(
      std::abs(proj.pixel(0) - (500.0 * 0.25 + 320.0)),
      std::abs(proj.pixel(1) - (480.0 * (-0.5) + 240.0))));
}

TEST(NamA2b4GateA, NonzeroLeverArmAndNontrivialPose)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.2, -0.15, 0.4), q));
  NavigationState nav = make_nav(q, v3(3.0, -1.5, 12.0));
  const arma::vec::fixed<3> m_W = v3(4.0, -2.0, 2.0);

  CameraPose pose;
  ASSERT_TRUE(compute_camera_pose(nav, m, pose));
  const arma::mat::fixed<3, 3> R_WA = independent_R(q);
  arma::mat::fixed<3, 3> R_AC;
  ASSERT_TRUE(camera_to_ahrs_rotation(m.extrinsics, R_AC));
  const arma::mat::fixed<3, 3> R_WC_ref = R_WA * R_AC;
  const arma::vec::fixed<3> p_WC_ref = nav.position_world() + R_WA * m.extrinsics.p_AC;
  EXPECT_LT(arma::abs(pose.R_WC - R_WC_ref).max(), kGeomTol);
  EXPECT_LT(arma::norm(pose.p_WC - p_WC_ref), kGeomTol);

  arma::vec::fixed<3> m_C_a, m_C_b;
  ASSERT_TRUE(world_point_to_camera(nav, m_W, m, m_C_a));
  m_C_b = pose.R_WC.t() * (m_W - pose.p_WC);
  const double tf_err = arma::norm(m_C_a - m_C_b);
  g_max_tf_err = std::max(g_max_tf_err, tf_err);
  EXPECT_LT(tf_err, kGeomTol);

  // Alternate chain: R_AC^T (R_WA^T (m_W - p_WA) - p_AC)
  const arma::vec::fixed<3> m_C_alt =
    R_AC.t() * (R_WA.t() * (m_W - nav.position_world()) - m.extrinsics.p_AC);
  EXPECT_LT(arma::norm(m_C_a - m_C_alt), kGeomTol);

  LandmarkProjection proj;
  ASSERT_TRUE(project_landmark(nav, m_W, m, proj));
  ASSERT_TRUE(nam::projection_is_geometrically_valid(proj.status));
  const double u_ref =
    m.intrinsics.fx * (m_C_alt(0) / m_C_alt(2)) + m.intrinsics.cx;
  const double v_ref =
    m.intrinsics.fy * (m_C_alt(1) / m_C_alt(2)) + m.intrinsics.cy;
  EXPECT_NEAR(proj.pixel(0), u_ref, kPixelTol);
  EXPECT_NEAR(proj.pixel(1), v_ref, kPixelTol);
}

TEST(NamA2b4GateA, ImageBoundaryAndDepthValidity)
{
  CameraModelConfig m = synthetic_identity_camera();
  NavigationState nav = make_nav(quat_identity(), v3(0, 0, 0));
  LandmarkProjection proj;

  ASSERT_TRUE(project_landmark(nav, v3(0, 0, 2), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::ValidInsideImage);

  // Far off-axis → outside image but geometrically valid.
  ASSERT_TRUE(project_landmark(nav, v3(50, 0, 2), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::ValidOutsideImage);

  EXPECT_FALSE(project_landmark(nav, v3(0, 0, -1), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::InvalidDepth);

  EXPECT_FALSE(project_landmark(nav, v3(0, 0, 0), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::InvalidDepth);

  EXPECT_FALSE(project_landmark(nav, v3(0, 0, 0.05), m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::InvalidDepth);

  ASSERT_TRUE(project_landmark(nav, v3(0, 0, 0.1000001), m, proj));
  EXPECT_TRUE(nam::projection_is_geometrically_valid(proj.status));

  arma::vec::fixed<3> bad = v3(0, 0, 2);
  bad(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(project_landmark(nav, bad, m, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::InvalidInput);

  CameraModelConfig bad_cam = m;
  bad_cam.intrinsics.fx = -1.0;
  EXPECT_FALSE(validate_camera_model(bad_cam));
  EXPECT_FALSE(project_landmark(nav, v3(0, 0, 2), bad_cam, proj));
  EXPECT_EQ(proj.status, ProjectionStatus::InvalidCameraModel);

  bad_cam = m;
  bad_cam.intrinsics.distortion_k(0) = 0.01;  // k1 allowed (NAM-A3.1a.1)
  EXPECT_TRUE(validate_camera_model(bad_cam));
  bad_cam.intrinsics.distortion_k(2) = 0.01;  // p1 unsupported
  EXPECT_FALSE(validate_camera_model(bad_cam));
}

TEST(NamA2b4GateA, MountingModeInvariance)
{
  // Same actual payload AHRS pose → identical camera pose / projection
  // regardless of conceptual rigid vs stabilized aircraft story.
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.05, -0.08, 1.2), q));
  const arma::vec::fixed<3> p = v3(10.0, 4.0, 15.0);
  const arma::vec::fixed<3> m_W = v3(11.0, 3.5, 5.0);

  NavigationState rigid = make_nav(q, p);
  rigid.set_omega_body(v3(0.3, 0, 0));
  NavigationState stab = make_nav(q, p);
  stab.set_omega_body(v3(-0.5, 0.2, 0.1));
  stab.set_velocity_world(v3(5, -2, 0));

  CameraPose a, b;
  ASSERT_TRUE(compute_camera_pose(rigid, m, a));
  ASSERT_TRUE(compute_camera_pose(stab, m, b));
  EXPECT_LT(arma::abs(a.R_WC - b.R_WC).max(), kGeomTol);
  EXPECT_LT(arma::norm(a.p_WC - b.p_WC), kGeomTol);

  LandmarkProjection pr, ps;
  ASSERT_TRUE(project_landmark(rigid, m_W, m, pr));
  ASSERT_TRUE(project_landmark(stab, m_W, m, ps));
  EXPECT_EQ(pr.status, ps.status);
  EXPECT_LT(arma::norm(pr.pixel - ps.pixel), kPixelTol);
}

namespace
{

struct MountFixture
{
  const char * name;
  arma::vec::fixed<4> q_WA;
  arma::vec::fixed<3> p_WA;
  arma::vec::fixed<3> m_W;
};

bool build_fixtures(std::vector<MountFixture> & out)
{
  out.clear();
  arma::vec::fixed<4> q;
  // MC-R: nontrivial roll/pitch/yaw, rigid (payload = aircraft story irrelevant).
  if (!quat_exp_map(v3(0.18, -0.12, 0.55), q)) {
    return false;
  }
  out.push_back({"MC-R", q, v3(5.0, -2.0, 12.0), v3(6.5, -1.0, 1.0)});

  // MC-S: residual roll/pitch after imperfect stabilization + yaw.
  if (!quat_exp_map(v3(0.04, -0.06, 0.55), q)) {
    return false;
  }
  out.push_back({"MC-S", q, v3(5.1, -1.9, 11.8), v3(6.5, -1.0, 1.0)});

  // FW-R: banked turn.
  if (!quat_exp_map(v3(0.45, 0.08, 1.1), q)) {
    return false;
  }
  out.push_back({"FW-R", q, v3(20.0, 8.0, 40.0), v3(25.0, 5.0, 5.0)});

  // FW-S: banked aircraft conceptually; residual-stabilized payload attitude.
  if (!quat_exp_map(v3(0.07, -0.05, 1.1), q)) {
    return false;
  }
  out.push_back({"FW-S", q, v3(20.2, 7.8, 39.5), v3(25.0, 5.0, 5.0)});
  return true;
}

}  // namespace

TEST(NamA2b4GateA, FourVehicleMountingFixtures)
{
  const CameraModelConfig m = make_default_slam_payload_camera_model();
  std::vector<MountFixture> fixtures;
  ASSERT_TRUE(build_fixtures(fixtures));
  ASSERT_EQ(fixtures.size(), 4u);

  for (const auto & f : fixtures) {
    NavigationState nav = make_nav(f.q_WA, f.p_WA);
    CameraPose pose;
    ASSERT_TRUE(compute_camera_pose(nav, m, pose)) << f.name;
    const arma::mat::fixed<3, 3> R_WA = independent_R(f.q_WA);
    arma::mat::fixed<3, 3> R_AC;
    ASSERT_TRUE(camera_to_ahrs_rotation(m.extrinsics, R_AC));
    const arma::mat::fixed<3, 3> R_WC = R_WA * R_AC;
    const arma::vec::fixed<3> p_WC = f.p_WA + R_WA * m.extrinsics.p_AC;
    EXPECT_LT(arma::abs(pose.R_WC - R_WC).max(), kGeomTol) << f.name;
    EXPECT_LT(arma::norm(pose.p_WC - p_WC), kGeomTol) << f.name;

    const arma::vec::fixed<3> m_C_ref = R_WC.t() * (f.m_W - p_WC);
    arma::vec::fixed<3> m_C;
    ASSERT_TRUE(world_point_to_camera(nav, f.m_W, m, m_C)) << f.name;
    const double e = arma::norm(m_C - m_C_ref);
    g_max_fixture_err = std::max(g_max_fixture_err, e);
    EXPECT_LT(e, kGeomTol) << f.name;
    ASSERT_GT(m_C(2), m.min_depth_m) << f.name;

    LandmarkProjection proj;
    ASSERT_TRUE(project_landmark(nav, f.m_W, m, proj)) << f.name;
    const double u =
      m.intrinsics.fx * (m_C_ref(0) / m_C_ref(2)) + m.intrinsics.cx;
    const double v =
      m.intrinsics.fy * (m_C_ref(1) / m_C_ref(2)) + m.intrinsics.cy;
    EXPECT_NEAR(proj.pixel(0), u, kPixelTol) << f.name;
    EXPECT_NEAR(proj.pixel(1), v, kPixelTol) << f.name;
    std::cout << "NAM_A2B4_GATEA_" << f.name
              << " pixel=[" << proj.pixel(0) << "," << proj.pixel(1)
              << "] m_C_err=" << e << std::endl;
  }
}

TEST(NamA2b4GateA, NegativeControlReversedExtrinsic)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, 0.2, 0.3), q));
  NavigationState nav = make_nav(q, v3(1, 2, 10));
  const arma::vec::fixed<3> m_W = v3(2, 1, 2);

  LandmarkProjection good;
  ASSERT_TRUE(project_landmark(nav, m_W, m, good));

  // Incorrect composition order R_AC R_WA (vs correct R_WA R_AC).
  // Note: conjugating this particular slam-default q_AC is a no-op on R
  // because R_AC = R_AC^T; use composition-order error instead.
  arma::mat::fixed<3, 3> R_WA, R_AC;
  ASSERT_TRUE(rotation_matrix_WB(nav.quaternion(), R_WA));
  ASSERT_TRUE(camera_to_ahrs_rotation(m.extrinsics, R_AC));
  const arma::mat::fixed<3, 3> R_WC_wrong = R_AC * R_WA;
  const arma::vec::fixed<3> p_WC_wrong =
    nav.position_world() + R_WA * m.extrinsics.p_AC;
  const arma::vec::fixed<3> m_C_wrong = R_WC_wrong.t() * (m_W - p_WC_wrong);
  LandmarkProjection wrong;
  ASSERT_TRUE(project_camera_point(
    m_C_wrong, m.intrinsics, m.min_depth_m, wrong));
  EXPECT_GT(arma::norm(good.pixel - wrong.pixel), 1.0);

  // Zero lever arm negative control.
  CameraModelConfig bad = m;
  bad.extrinsics.p_AC.zeros();
  ASSERT_TRUE(project_landmark(nav, m_W, bad, wrong));
  EXPECT_GT(arma::norm(good.pixel - wrong.pixel), 0.5);
}

TEST(NamA2b4GateA, ReportSummary)
{
  std::cout << "NAM_A2B4_GATEA_MAX_TF_ERR=" << g_max_tf_err
            << " MAX_PIXEL_ERR=" << g_max_pixel_err
            << " MAX_FIXTURE_ERR=" << g_max_fixture_err << std::endl;
  EXPECT_LT(g_max_tf_err, kGeomTol);
  EXPECT_LT(g_max_fixture_err, kGeomTol);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
