/**
 * NAM-A2b.4 Gate B — analytical visual Jacobians + finite-difference verification.
 */

#include <cmath>
#include <iostream>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "quaternion_math.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

using nam::CameraModelConfig;
using nam::LandmarkId;
using nam::LandmarkProjection;
using nam::LandmarkProjectionJacobians;
using nam::LandmarkSlot;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationState;
using nam::ProjectionStatus;
using nam::compute_landmark_projection_jacobians;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::kOmegaIdx0;
using nam::kPosIdx0;
using nam::kQuatIdx0;
using nam::kVelIdx0;
using nam::landmark_state_index0;
using nam::make_default_slam_payload_camera_model;
using nam::pinhole_projection_jacobian;
using nam::project_camera_point;
using nam::project_landmark;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_normalize;
using nam::rotated_vector_quaternion_jacobian;
using nam::rotation_matrix_WB;
using nam::state_dim_from_landmark_count;
using nam::world_point_to_camera;

namespace
{

// Pixel-valued FD: absolute ~1e-5 observed under eps_q=1e-8; relative ≪ 1e-7.
constexpr double kFdAbsTol = 2e-5;
constexpr double kFdRelTol = 5e-5;
constexpr double kStructTol = 1e-9;

double g_max_jpi = 0.0;
double g_max_jrot = 0.0;
double g_max_hq = 0.0;
double g_max_hp = 0.0;
double g_max_hm = 0.0;
double g_max_hr = 0.0;
double g_max_haug = 0.0;
double g_max_rand_abs = 0.0;
double g_max_rand_rel = 0.0;
int g_rand_count = 0;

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
  s.set_omega_body(v3(0.2, -0.1, 0.05));
  s.set_position_world(p);
  s.set_velocity_world(v3(0.5, -0.3, 0.1));
  return s;
}

CameraModelConfig synthetic_camera()
{
  CameraModelConfig m;
  m.intrinsics.width = 400;
  m.intrinsics.height = 240;
  m.intrinsics.fx = 210.0;
  m.intrinsics.fy = 195.0;
  m.intrinsics.cx = 190.0;
  m.intrinsics.cy = 115.0;
  m.intrinsics.distortion_k.zeros();
  m.extrinsics.p_AC = v3(0.12, -0.03, 0.02);
  arma::vec::fixed<4> q;
  EXPECT_TRUE(quat_exp_map(v3(0.0, arma::datum::pi / 2.0, 0.0), q));
  // Tip camera forward-ish then compose with downward-ish later as needed.
  m.extrinsics.q_AC = make_default_slam_payload_camera_model().extrinsics.q_AC;
  m.min_depth_m = 0.1;
  return m;
}

double abs_err(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double scaled_rel(const arma::mat & A, const arma::mat & B)
{
  const double n = std::max(1.0, arma::abs(A).max());
  return abs_err(A, B) / n;
}

bool fd_pinhole(
  const arma::vec::fixed<3> & m_C,
  const nam::CameraIntrinsics & K,
  double eps,
  arma::mat::fixed<2, 3> & J_fd)
{
  J_fd.zeros();
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> mp = m_C;
    arma::vec::fixed<3> mm = m_C;
    mp(j) += eps;
    mm(j) -= eps;
    LandmarkProjection rp, rm;
    if (!project_camera_point(mp, K, 1e-9, rp) ||
        !project_camera_point(mm, K, 1e-9, rm)) {
      return false;
    }
    if (!nam::projection_is_geometrically_valid(rp.status) ||
        !nam::projection_is_geometrically_valid(rm.status)) {
      return false;
    }
    J_fd.col(j) = (rp.pixel - rm.pixel) / (2.0 * eps);
  }
  return true;
}

bool fd_rotated_vector(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & d,
  double eps,
  arma::mat::fixed<3, 4> & J_fd)
{
  J_fd.zeros();
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> qp = q;
    arma::vec::fixed<4> qm = q;
    qp(j) += eps;
    qm(j) -= eps;
    arma::mat::fixed<3, 3> Rp, Rm;
    if (!rotation_matrix_WB(qp, Rp) || !rotation_matrix_WB(qm, Rm)) {
      return false;
    }
    const arma::vec::fixed<3> yp = Rp.t() * d;
    const arma::vec::fixed<3> ym = Rm.t() * d;
    J_fd.col(j) = (yp - ym) / (2.0 * eps);
  }
  return true;
}

bool fd_projection_wrt_nav(
  const NavigationState & nav0,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  double eps_q,
  double eps_p,
  arma::mat & H_fd)
{
  H_fd = arma::zeros(2, kNavStateDim);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState np = nav0;
    NavigationState nm = nav0;
    const double eps = (j < 4) ? eps_q : eps_p;
    np.x(j) += eps;
    nm.x(j) -= eps;
    LandmarkProjection rp, rm;
    if (!project_landmark(np, m_W, model, rp) ||
        !project_landmark(nm, m_W, model, rm)) {
      return false;
    }
    if (!nam::projection_is_geometrically_valid(rp.status) ||
        !nam::projection_is_geometrically_valid(rm.status)) {
      return false;
    }
    H_fd.col(j) = (rp.pixel - rm.pixel) / (2.0 * eps);
  }
  return true;
}

bool fd_projection_wrt_landmark(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  double eps,
  arma::mat::fixed<2, 3> & H_fd)
{
  H_fd.zeros();
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> mp = m_W;
    arma::vec::fixed<3> mm = m_W;
    mp(j) += eps;
    mm(j) -= eps;
    LandmarkProjection rp, rm;
    if (!project_landmark(nav, mp, model, rp) ||
        !project_landmark(nav, mm, model, rm)) {
      return false;
    }
    if (!nam::projection_is_geometrically_valid(rp.status) ||
        !nam::projection_is_geometrically_valid(rm.status)) {
      return false;
    }
    H_fd.col(j) = (rp.pixel - rm.pixel) / (2.0 * eps);
  }
  return true;
}

struct MountCase
{
  const char * name;
  arma::vec::fixed<4> q;
  arma::vec::fixed<3> p;
  arma::vec::fixed<3> m_W;
};

bool mount_cases(std::vector<MountCase> & out)
{
  out.clear();
  arma::vec::fixed<4> q;
  if (!quat_exp_map(v3(0.18, -0.12, 0.55), q)) {
    return false;
  }
  out.push_back({"MC-R", q, v3(5.0, -2.0, 12.0), v3(6.5, -1.0, 1.0)});
  if (!quat_exp_map(v3(0.04, -0.06, 0.55), q)) {
    return false;
  }
  out.push_back({"MC-S", q, v3(5.1, -1.9, 11.8), v3(6.5, -1.0, 1.0)});
  if (!quat_exp_map(v3(0.45, 0.08, 1.1), q)) {
    return false;
  }
  out.push_back({"FW-R", q, v3(20.0, 8.0, 40.0), v3(25.0, 5.0, 5.0)});
  if (!quat_exp_map(v3(0.07, -0.05, 1.1), q)) {
    return false;
  }
  out.push_back({"FW-S", q, v3(20.2, 7.8, 39.5), v3(25.0, 5.0, 5.0)});
  return true;
}

}  // namespace

TEST(NamA2b4GateB, PinholeJacobianFiniteDifference)
{
  CameraModelConfig m = synthetic_camera();
  const std::vector<arma::vec::fixed<3>> pts = {
    v3(0, 0, 3), v3(0.5, -0.4, 2), v3(-1.2, 0.8, 5), v3(0.1, 0.2, 0.5),
    v3(2.5, -1.5, 4)};
  for (const auto & m_C : pts) {
    arma::mat::fixed<2, 3> J_an, J_fd;
    ASSERT_TRUE(pinhole_projection_jacobian(m_C, m.intrinsics, J_an));
    ASSERT_TRUE(fd_pinhole(m_C, m.intrinsics, 1e-6, J_fd));
    const double e = abs_err(J_an, J_fd);
    g_max_jpi = std::max(g_max_jpi, e);
    EXPECT_LT(e, kFdAbsTol);
    EXPECT_LT(scaled_rel(J_an, J_fd), kFdRelTol);
    // Viewing-ray property: J_pi m_C ≈ 0
    EXPECT_LT(arma::norm(J_an * m_C), 1e-9);
  }
}

TEST(NamA2b4GateB, QuaternionRotationJacobianFiniteDifference)
{
  const std::vector<arma::vec::fixed<3>> phis = {
    v3(0, 0, 0), v3(0.3, -0.2, 0.5), v3(-0.8, 0.1, 1.2), v3(0.05, -0.04, 0.55)};
  const std::vector<arma::vec::fixed<3>> ds = {
    v3(1, 0, 0), v3(0.5, -1.2, 2.0), v3(-3, 0.5, 1)};
  for (const auto & phi : phis) {
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    for (const auto & d : ds) {
      arma::mat::fixed<3, 4> J_an, J_fd;
      ASSERT_TRUE(rotated_vector_quaternion_jacobian(q, d, J_an));
      ASSERT_TRUE(fd_rotated_vector(q, d, 1e-7, J_fd));
      const double e = abs_err(J_an, J_fd);
      g_max_jrot = std::max(g_max_jrot, e);
      EXPECT_LT(e, 1e-5) << "phi=" << phi.t() << " d=" << d.t();
    }
    // Nonunit input
    arma::vec::fixed<4> qn = 1.7 * q;
    arma::mat::fixed<3, 4> J_an, J_fd;
    ASSERT_TRUE(rotated_vector_quaternion_jacobian(qn, ds[1], J_an));
    ASSERT_TRUE(fd_rotated_vector(qn, ds[1], 1e-7, J_fd));
    EXPECT_LT(abs_err(J_an, J_fd), 1e-5);
  }
}

TEST(NamA2b4GateB, CompleteNavigationAndLandmarkJacobians)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  std::vector<MountCase> cases;
  ASSERT_TRUE(mount_cases(cases));

  for (const auto & c : cases) {
    NavigationState nav = make_nav(c.q, c.p);
    LandmarkProjectionJacobians jac;
    ASSERT_TRUE(compute_landmark_projection_jacobians(nav, c.m_W, m, jac))
      << c.name;
    ASSERT_TRUE(nam::projection_is_geometrically_valid(jac.status)) << c.name;

    arma::mat H_fd;
    ASSERT_TRUE(fd_projection_wrt_nav(nav, c.m_W, m, 1e-8, 1e-5, H_fd)) << c.name;
    arma::mat::fixed<2, 3> Hm_fd;
    ASSERT_TRUE(fd_projection_wrt_landmark(nav, c.m_W, m, 1e-5, Hm_fd)) << c.name;

    const double eq = abs_err(jac.H_q, H_fd.cols(0, 3));
    const double ep = abs_err(jac.H_p, H_fd.cols(kPosIdx0, kPosIdx0 + 2));
    const double em = abs_err(jac.H_m, Hm_fd);
    const double er = abs_err(jac.H_R, H_fd);
    g_max_hq = std::max(g_max_hq, eq);
    g_max_hp = std::max(g_max_hp, ep);
    g_max_hm = std::max(g_max_hm, em);
    g_max_hr = std::max(g_max_hr, er);

    EXPECT_LT(eq, kFdAbsTol) << c.name;
    EXPECT_LT(ep, kFdAbsTol) << c.name;
    EXPECT_LT(em, kFdAbsTol) << c.name;
    EXPECT_LT(er, kFdAbsTol) << c.name;

    // Exact analytical zeros for omega / velocity.
    EXPECT_LT(arma::abs(jac.H_R.cols(kOmegaIdx0, kOmegaIdx0 + 2)).max(), 1e-15);
    EXPECT_LT(arma::abs(jac.H_R.cols(kVelIdx0, kVelIdx0 + 2)).max(), 1e-15);
    EXPECT_LT(arma::abs(H_fd.cols(kOmegaIdx0, kOmegaIdx0 + 2)).max(), 1e-8);
    EXPECT_LT(arma::abs(H_fd.cols(kVelIdx0, kVelIdx0 + 2)).max(), 1e-8);

    // H_p = -H_m
    EXPECT_LT(arma::abs(jac.H_p + jac.H_m).max(), kStructTol) << c.name;

    std::cout << "NAM_A2B4_GATEB_" << c.name
              << " dHq=" << eq << " dHp=" << ep << " dHm=" << em
              << " dHR=" << er << std::endl;
  }
}

TEST(NamA2b4GateB, StructuralDerivativeProperties)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.25, -0.15, 0.7), q));
  NavigationState nav = make_nav(q, v3(2, -3, 15));
  const arma::vec::fixed<3> m_W = v3(3.5, -2.5, 3.0);

  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, m, jac));

  // Radial: H_q q ≈ 0
  EXPECT_LT(arma::norm(jac.H_q * nav.quaternion()), 1e-8);

  // Sign equivalence
  NavigationState nav_neg = nav;
  nav_neg.set_quaternion(-nav.quaternion());
  LandmarkProjectionJacobians jac_neg;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav_neg, m_W, m, jac_neg));
  LandmarkProjection p0, pn;
  ASSERT_TRUE(project_landmark(nav, m_W, m, p0));
  ASSERT_TRUE(project_landmark(nav_neg, m_W, m, pn));
  EXPECT_LT(arma::norm(p0.pixel - pn.pixel), 1e-12);
  EXPECT_LT(arma::abs(jac_neg.H_q + jac.H_q).max(), 1e-10);
  EXPECT_LT(arma::abs(jac_neg.H_p - jac.H_p).max(), 1e-12);
  EXPECT_LT(arma::abs(jac_neg.H_m - jac.H_m).max(), 1e-12);

  // Translation invariance
  const arma::vec::fixed<3> delta = v3(1.5, -2.0, 0.75);
  NavigationState nav2 = nav;
  nav2.set_position_world(nav.position_world() + delta);
  LandmarkProjection p2;
  ASSERT_TRUE(project_landmark(nav2, m_W + delta, m, p2));
  EXPECT_LT(arma::norm(p0.pixel - p2.pixel), 1e-12);

  // Mounting-mode Jacobian invariance (same AHRS pose)
  NavigationState other = nav;
  other.set_omega_body(v3(-1, 2, -0.5));
  other.set_velocity_world(v3(9, -4, 1));
  LandmarkProjectionJacobians jac2;
  ASSERT_TRUE(compute_landmark_projection_jacobians(other, m_W, m, jac2));
  EXPECT_LT(abs_err(jac.H_R, jac2.H_R), 1e-14);
  EXPECT_LT(abs_err(jac.H_m, jac2.H_m), 1e-14);
}

TEST(NamA2b4GateB, NormalizationChainRuleNegativeControl)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q_unit;
  ASSERT_TRUE(quat_exp_map(v3(0.2, -0.3, 0.4), q_unit));
  const arma::vec::fixed<4> q = 2.3 * q_unit;
  NavigationState nav = make_nav(q, v3(1, 0, 10));
  const arma::vec::fixed<3> m_W = v3(1.5, 0.2, 2.0);

  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, m, jac));
  arma::mat H_fd;
  ASSERT_TRUE(fd_projection_wrt_nav(nav, m_W, m, 1e-8, 1e-5, H_fd));
  EXPECT_LT(abs_err(jac.H_q, H_fd.cols(0, 3)), kFdAbsTol);

  // Incorrect: unit-polynomial Jacobian without J_norm at nonunit q.
  arma::mat::fixed<3, 4> J_unit_only;
  {
    arma::vec::fixed<4> qh;
    ASSERT_TRUE(quat_normalize(q, qh));
    const double s = qh(0);
    const arma::vec::fixed<3> r({qh(1), qh(2), qh(3)});
    const arma::vec::fixed<3> d = m_W - nav.position_world();
    const arma::vec::fixed<3> dy_ds = 2.0 * s * d - 2.0 * arma::cross(r, d);
    arma::mat::fixed<3, 3> dy_dr =
      -2.0 * d * r.t() + 2.0 * arma::dot(r, d) * arma::eye(3, 3) +
      2.0 * r * d.t() + 2.0 * s * nam::skew3(d);
    J_unit_only.col(0) = dy_ds;
    J_unit_only.cols(1, 3) = dy_dr;
  }
  arma::mat::fixed<3, 3> R_AC;
  ASSERT_TRUE(nam::camera_to_ahrs_rotation(m.extrinsics, R_AC));
  const arma::mat::fixed<2, 4> H_q_wrong = jac.J_pi * R_AC.t() * J_unit_only;
  EXPECT_GT(abs_err(H_q_wrong, H_fd.cols(0, 3)), 1e-3);
}

TEST(NamA2b4GateB, AugmentedJacobianStructure)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.2, 0.3), q));
  NavigationState nav = make_nav(q, v3(0, 0, 12));

  // Three landmarks; observe middle one.
  const arma::vec::fixed<3> m0 = v3(1, 0, 1);
  const arma::vec::fixed<3> m1 = v3(0.5, -0.4, 2);
  const arma::vec::fixed<3> m2 = v3(-1, 0.5, 0.5);
  const LandmarkId id0 = 101, id1 = 202, id2 = 303;

  NavigationFilter filt(nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 10);
  ASSERT_TRUE(filt.initialize(nav, arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  auto ok = [&](LandmarkId id, const arma::vec::fixed<3> & lm) {
    const arma::uword D = filt.augmented_state().n_elem;
    arma::mat C = arma::zeros(D, 3);
    arma::mat Pm = arma::eye(3, 3) * 0.05;
    return filt.augment_landmark(id, lm, C, Pm).status ==
           nam::LandmarkAugmentStatus::Accepted;
  };
  ASSERT_TRUE(ok(id0, m0));
  ASSERT_TRUE(ok(id1, m1));
  ASSERT_TRUE(ok(id2, m2));

  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m1, m, jac));
  const auto slot = filt.landmark_slot_index(id1);
  ASSERT_TRUE(slot.has_value());
  const std::size_t i0 = landmark_state_index0(*slot);
  const std::size_t D = state_dim_from_landmark_count(filt.landmark_count());
  arma::mat H_aug = arma::zeros(2, D);
  H_aug.cols(0, kNavStateDim - 1) = jac.H_R;
  H_aug.cols(static_cast<arma::uword>(i0), static_cast<arma::uword>(i0 + 2)) = jac.H_m;

  // FD: for nav columns perturb nav and project m1; for observed landmark
  // columns perturb that landmark; other landmark columns remain zero.
  arma::vec x = filt.augmented_state();
  arma::mat H_fd = arma::zeros(2, D);
  const double eps_q = 1e-8;
  const double eps_x = 1e-5;
  for (arma::uword j = 0; j < D; ++j) {
    arma::vec xp = x;
    arma::vec xm = x;
    const double eps = (j < 4) ? eps_q : eps_x;
    xp(j) += eps;
    xm(j) -= eps;

    NavigationState np = nav;
    NavigationState nm = nav;
    arma::vec::fixed<3> mp = m1;
    arma::vec::fixed<3> mm = m1;
    if (j < static_cast<arma::uword>(kNavStateDim)) {
      arma::vec nv_p = xp.subvec(0, kNavStateDim - 1);
      arma::vec nv_m = xm.subvec(0, kNavStateDim - 1);
      np = NavigationState(nv_p);
      nm = NavigationState(nv_m);
    } else if (j >= static_cast<arma::uword>(i0) &&
               j < static_cast<arma::uword>(i0 + 3)) {
      mp = arma::vec::fixed<3>({xp(i0), xp(i0 + 1), xp(i0 + 2)});
      mm = arma::vec::fixed<3>({xm(i0), xm(i0 + 1), xm(i0 + 2)});
    } else {
      // Unobserved landmark: projection independent of this coordinate.
      continue;
    }
    LandmarkProjection rp, rm;
    ASSERT_TRUE(project_landmark(np, mp, m, rp));
    ASSERT_TRUE(project_landmark(nm, mm, m, rm));
    H_fd.col(j) = (rp.pixel - rm.pixel) / (2.0 * eps);
  }

  const double e = abs_err(H_aug, H_fd);
  g_max_haug = std::max(g_max_haug, e);
  EXPECT_LT(e, kFdAbsTol);

  // Zero columns for unobserved landmarks.
  const std::size_t i0a = landmark_state_index0(0);
  const std::size_t i0c = landmark_state_index0(2);
  EXPECT_LT(
    arma::abs(H_aug.cols(i0a, i0a + 2)).max(), 1e-15);
  EXPECT_LT(
    arma::abs(H_aug.cols(i0c, i0c + 2)).max(), 1e-15);

  // After removing landmark 0, observed id1 shifts to slot 0.
  ASSERT_EQ(
    filt.remove_landmark(id0).status, nam::LandmarkRemoveStatus::Accepted);
  ASSERT_EQ(*filt.landmark_slot_index(id1), 0u);
  const std::size_t i1_new = *filt.landmark_state_index(id1);
  EXPECT_EQ(i1_new, landmark_state_index0(0));
}

TEST(NamA2b4GateB, NegativeControls)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.15, -0.1, 0.4), q));
  NavigationState nav = make_nav(q, v3(1, -1, 11));
  const arma::vec::fixed<3> m_W = v3(2, -0.5, 2);

  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, m, jac));
  arma::mat H_fd;
  ASSERT_TRUE(fd_projection_wrt_nav(nav, m_W, m, 1e-8, 1e-5, H_fd));

  // Position sign flip
  EXPECT_GT(abs_err(-jac.H_p, H_fd.cols(kPosIdx0, kPosIdx0 + 2)), 1e-2);

  // Quaternion component ordering swap (treat as XYZW stored in WXYZ slots)
  arma::vec::fixed<4> q_wrong({q(1), q(2), q(3), q(0)});
  NavigationState bad = nav;
  bad.set_quaternion(q_wrong);
  LandmarkProjectionJacobians jbad;
  if (compute_landmark_projection_jacobians(bad, m_W, m, jbad)) {
    EXPECT_GT(abs_err(jbad.H_q, jac.H_q), 1e-2);
  }

  // Ignored lever arm
  CameraModelConfig mz = m;
  mz.extrinsics.p_AC.zeros();
  LandmarkProjectionJacobians jz;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, mz, jz));
  EXPECT_GT(abs_err(jz.H_R, jac.H_R), 1e-3);
}

TEST(NamA2b4GateB, SeededRandomizedDerivativeCampaign)
{
  CameraModelConfig base = make_default_slam_payload_camera_model();
  arma::arma_rng::set_seed(20261218);
  constexpr int N = 40;
  for (int i = 0; i < N; ++i) {
    arma::vec phi = arma::randn(3) * 0.4;
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>(phi), q));
    const arma::vec::fixed<3> p({
      arma::as_scalar(arma::randn()) * 5.0,
      arma::as_scalar(arma::randn()) * 5.0,
      8.0 + std::abs(arma::as_scalar(arma::randn()) * 10.0)});
    NavigationState nav = make_nav(q, p);

    CameraModelConfig model = base;
    if (i % 5 == 0) {
      model.extrinsics.p_AC += arma::vec::fixed<3>(arma::randn(3) * 0.02);
    }

    // Landmark roughly below / in front for downward camera.
    arma::vec::fixed<3> m_W = p + v3(
      arma::as_scalar(arma::randn()) * 2.0,
      arma::as_scalar(arma::randn()) * 2.0,
      - (3.0 + std::abs(arma::as_scalar(arma::randn()) * 8.0)));

    LandmarkProjectionJacobians jac;
    if (!compute_landmark_projection_jacobians(nav, m_W, model, jac)) {
      continue;
    }
    if (!nam::projection_is_geometrically_valid(jac.status)) {
      continue;
    }

    arma::mat H_fd;
    if (!fd_projection_wrt_nav(nav, m_W, model, 1e-8, 1e-5, H_fd)) {
      continue;
    }
    arma::mat::fixed<2, 3> Hm_fd;
    if (!fd_projection_wrt_landmark(nav, m_W, model, 1e-5, Hm_fd)) {
      continue;
    }

    const double ea = abs_err(jac.H_R, H_fd);
    const double er = scaled_rel(jac.H_R, H_fd);
    const double em = abs_err(jac.H_m, Hm_fd);
    g_max_rand_abs = std::max(g_max_rand_abs, std::max(ea, em));
    g_max_rand_rel = std::max(g_max_rand_rel, er);
    ++g_rand_count;
    EXPECT_LT(ea, kFdAbsTol);
    EXPECT_LT(em, kFdAbsTol);
    EXPECT_LT(er, kFdRelTol);
  }
  EXPECT_GE(g_rand_count, 25);
  std::cout << "NAM_A2B4_RAND_N=" << g_rand_count
            << " MAX_ABS=" << g_max_rand_abs
            << " MAX_REL=" << g_max_rand_rel << std::endl;
}

TEST(NamA2b4GateB, ReportSummary)
{
  std::cout << "NAM_A2B4_GATEB_MAX"
            << " Jpi=" << g_max_jpi
            << " Jrot=" << g_max_jrot
            << " Hq=" << g_max_hq
            << " Hp=" << g_max_hp
            << " Hm=" << g_max_hm
            << " HR=" << g_max_hr
            << " Haug=" << g_max_haug << std::endl;
  EXPECT_LT(g_max_jpi, kFdAbsTol);
  EXPECT_LT(g_max_hq, kFdAbsTol);
  EXPECT_LT(g_max_haug, kFdAbsTol);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
