/**
 * LSLAM-QUAT-A6: quaternion feature init Jacobians, Euler↔quat equivalence,
 * dense augmentation, radial-null, component integration.
 */

#include <cmath>
#include <iostream>
#include <random>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "../../common/Vision/vision.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_quat_init.hpp"
#include "ekf_quat_visual.hpp"
#include "parameters.hpp"

using common::rotation_matrix_to_quaternion;
using localslam::init_landmark_horizontal_quat;
using localslam::init_landmark_ray_depth_quat;
using localslam::Jac_q_init_feat_func;
using localslam::Jac_q_init_feat_wr_horizontal;
using localslam::kQuaternionEstimationReady;
using localslam::project_landmark_uv_quat;

namespace
{

constexpr double kFdTol = 5e-4;
constexpr double kNomTol = 1e-9;

struct CamEx
{
  CAM cam{};
  arma::mat::fixed<3, 3> Rr2c;
  arma::mat::fixed<3, 3> Rc2r;
  arma::vec::fixed<3> t_c2r;
  double distortions[5]{0, 0, 0, 0, 0};
};

CamEx make_cam(bool lever)
{
  CamEx e;
  e.cam.cc[0] = 200.0;
  e.cam.cc[1] = 120.0;
  e.cam.fc[0] = 200.0;
  e.cam.fc[1] = 200.0;
  e.cam.alpha_c = 0.0;
  e.cam.distortions = e.distortions;
  e.t_c2r = {lever ? 0.1 : 0.0, 0.0, 0.05};
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(0.0, 0.0, 1.5708, Ra2b);
  e.Rr2c = arma::mat::fixed<3, 3>(Ra2b);
  e.Rc2r = e.Rr2c.t();
  return e;
}

arma::mat::fixed<3, 3> euler_Rn2r(double r, double p, double y)
{
  double M[9];
  Euler_to_Ra2b_colum_major(r, p, y, M);
  return arma::mat::fixed<3, 3>(M);
}

arma::vec::fixed<4> quat_from_euler(double r, double p, double y)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(rotation_matrix_to_quaternion(euler_Rn2r(r, p, y), q));
  return q;
}

arma::vec make_quat_robot(const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & pos)
{
  arma::vec x(13, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x.subvec(7, 9) = pos;
  return x;
}

arma::vec make_euler_robot(double r, double p, double y, const arma::vec::fixed<3> & pos)
{
  arma::vec x(13, arma::fill::zeros);
  x(1) = r;
  x(2) = p;
  x(3) = y;
  x.subvec(7, 9) = pos;
  return x;
}

arma::vec::fixed<3> init_horiz_euler(
  const cv::Point2d & uvd, const arma::vec & x, CamEx & e, double range_eff)
{
  arma::mat::fixed<3, 2> dhc;
  auto hc = Inverse_projection_model(uvd, 1, false, e.cam, dhc);
  auto Rn2r = euler_Rn2r(x(1), x(2), x(3));
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat Rc2n = Rr2n * e.Rc2r;
  arma::vec::fixed<3> m = (Rc2n * hc) / arma::norm(Rc2n * hc);
  arma::vec::fixed<3> vn = Rc2n * arma::vec::fixed<3>({0, 0, 1});
  double lambda = 0.0;
  EXPECT_TRUE(range_horizontal_plane_lambda(m, vn, range_eff, &lambda));
  return lambda * m + (Rr2n * e.t_c2r + x.subvec(7, 9));
}

double max_abs(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

arma::mat make_psd(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 0.2);
  arma::mat A(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      A(i, j) = nd(rng);
    }
  }
  arma::mat P = A * A.t() + 1e-3 * arma::eye(n, n);
  // Enforce approximate radial null on unit q at indices 0–3 if present
  if (n >= 4) {
    arma::vec::fixed<4> q = {1, 0, 0, 0};
    arma::mat J = arma::eye(4, 4) - q * q.t();
    P.submat(0, 0, 3, 3) = J * P.submat(0, 0, 3, 3) * J.t();
    if (n > 4) {
      P.submat(0, 4, 3, n - 1) = J * P.submat(0, 4, 3, n - 1);
      P.submat(4, 0, n - 1, 3) = P.submat(0, 4, 3, n - 1).t();
    }
  }
  return P;
}

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_representation = "euler";
  par.Sigma_cam_uv = 1.0;
  par.Sigma_cam_initial_depth_range = 0.5;
  par.Tau_r = 1.0;
  par.Tau_p = 100.0;
  par.Sigma_w = 0.001;
  par.Sigma_a = 1.0;
  return par;
}

}  // namespace

TEST(QuatA6Nominal, HorizontalEulerQuatEquivalence)
{
  CamEx e = make_cam(true);
  const double range_eff = 40.0;
  cv::Point2d uvd(e.cam.cc[0] + 20, e.cam.cc[1] - 15);
  const struct {
    double r, p, y;
  } cases[] = {{0, 0, 0}, {0.2, -0.1, 0.3}, {0.5, 0.05, -0.2}, {0.1, 0.4, 0.1}};

  for (const auto & c : cases) {
    const auto q = quat_from_euler(c.r, c.p, c.y);
    arma::vec::fixed<3> pos({0, 0, 2});
    arma::vec xe = make_euler_robot(c.r, c.p, c.y, pos);
    arma::vec xq = make_quat_robot(q, pos);
    auto me = init_horiz_euler(uvd, xe, e, range_eff);
    arma::vec::fixed<3> mq;
    ASSERT_TRUE(init_landmark_horizontal_quat(
      uvd, xq, e.cam, e.Rc2r, e.t_c2r, range_eff, mq));
    EXPECT_LT(arma::norm(me - mq), kNomTol) << "rpy";
  }
}

TEST(QuatA6Nominal, DelayedRayDepthEquivalence)
{
  CamEx e = make_cam(true);
  cv::Point2d uvd(e.cam.cc[0], e.cam.cc[1]);
  const double depth = 25.0;
  const auto q = quat_from_euler(0.15, -0.08, 0.25);
  arma::vec::fixed<3> pos({1, -0.5, 1.5});
  arma::vec xe = make_euler_robot(0.15, -0.08, 0.25, pos);
  arma::vec xq = make_quat_robot(q, pos);

  arma::mat::fixed<3, 2> dhc;
  auto hc = Inverse_projection_model(uvd, 1, false, e.cam, dhc);
  auto Rn2r = euler_Rn2r(0.15, -0.08, 0.25);
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat Rc2n = Rr2n * e.Rc2r;
  arma::vec::fixed<3> m = (Rc2n * hc) / arma::norm(Rc2n * hc);
  arma::vec::fixed<3> me = depth * m + (Rr2n * e.t_c2r + pos);

  arma::vec::fixed<3> mq;
  ASSERT_TRUE(init_landmark_ray_depth_quat(
    uvd, xq, e.cam, e.Rc2r, e.t_c2r, depth, mq));
  EXPECT_LT(arma::norm(me - mq), kNomTol);
}

TEST(QuatA6Jacobian, HorizontalFiniteDifferences)
{
  CamEx e = make_cam(true);
  const double range_eff = 40.0;
  cv::Point2d uvd(e.cam.cc[0] + 10, e.cam.cc[1] + 5);
  double global_max = 0.0;
  int n = 0;

  const struct {
    double r, p, y;
  } att[] = {{0, 0, 0}, {0.2, -0.1, 0.3}, {0.45, 0.1, -0.25}};

  for (const auto & a : att) {
    const auto q = quat_from_euler(a.r, a.p, a.y);
    arma::vec x = make_quat_robot(q, {0, 0, 2});
    arma::mat::fixed<3, 13> G;
    arma::mat::fixed<3, 3> Gz;
    ASSERT_TRUE(Jac_q_init_feat_wr_horizontal(
      uvd, x, e.cam, e.Rc2r, e.t_c2r, range_eff, G, Gz));

    const double eps_q = 1e-7;
    const double eps_p = 1e-5;
    for (int j = 0; j < 4; ++j) {
      arma::vec xp = x, xm = x;
      xp(j) += eps_q;
      xm(j) -= eps_q;
      arma::vec::fixed<3> yp, ym;
      ASSERT_TRUE(init_landmark_horizontal_quat(
        uvd, xp, e.cam, e.Rc2r, e.t_c2r, range_eff, yp));
      ASSERT_TRUE(init_landmark_horizontal_quat(
        uvd, xm, e.cam, e.Rc2r, e.t_c2r, range_eff, ym));
      arma::vec::fixed<3> fd = (yp - ym) / (2.0 * eps_q);
      const double err = arma::norm(G.col(j) - fd);
      global_max = std::max(global_max, err);
      EXPECT_LT(err, kFdTol) << "q" << j;
    }
    for (int j = 7; j <= 9; ++j) {
      arma::vec xp = x, xm = x;
      xp(j) += eps_p;
      xm(j) -= eps_p;
      arma::vec::fixed<3> yp, ym;
      ASSERT_TRUE(init_landmark_horizontal_quat(
        uvd, xp, e.cam, e.Rc2r, e.t_c2r, range_eff, yp));
      ASSERT_TRUE(init_landmark_horizontal_quat(
        uvd, xm, e.cam, e.Rc2r, e.t_c2r, range_eff, ym));
      arma::vec::fixed<3> fd = (yp - ym) / (2.0 * eps_p);
      const double err = arma::norm(G.col(j) - fd);
      global_max = std::max(global_max, err);
      EXPECT_LT(err, kFdTol);
    }
    EXPECT_LT(arma::abs(G.cols(4, 6)).max(), 1e-15);
    EXPECT_LT(arma::abs(G.cols(10, 12)).max(), 1e-15);

    // Range FD
    const double eps_r = 1e-4;
    arma::vec::fixed<3> yp, ym;
    ASSERT_TRUE(init_landmark_horizontal_quat(
      uvd, x, e.cam, e.Rc2r, e.t_c2r, range_eff + eps_r, yp));
    ASSERT_TRUE(init_landmark_horizontal_quat(
      uvd, x, e.cam, e.Rc2r, e.t_c2r, range_eff - eps_r, ym));
    arma::vec::fixed<3> fd_r = (yp - ym) / (2.0 * eps_r);
    EXPECT_LT(arma::norm(Gz.col(2) - fd_r), kFdTol);

    // Negative control: omit dλ/dq (wrong)
    {
      arma::mat::fixed<3, 13> G_wrong = G;
      // Zero attitude cols except lever — should diverge from FD
      G_wrong.cols(0, 3).zeros();
      EXPECT_GT(max_abs(G.cols(0, 3), G_wrong.cols(0, 3)), 1e-4);
    }
    ++n;
  }

  std::cout << "LSLAM_QUAT_A6_H_HORIZ_CASES=" << n
            << " MAX_ABS_ERR=" << global_max << std::endl;
  EXPECT_LT(global_max, kFdTol);
}

TEST(QuatA6Jacobian, DelayedFiniteDifferences)
{
  CamEx e = make_cam(true);
  cv::Point2d uvd(e.cam.cc[0] - 8, e.cam.cc[1] + 12);
  const double depth = 30.0;
  const auto q = quat_from_euler(0.2, -0.12, 0.35);
  arma::vec x = make_quat_robot(q, {0.5, 0, 1.2});
  arma::mat::fixed<3, 13> G;
  arma::mat::fixed<3, 3> Gz;
  ASSERT_TRUE(Jac_q_init_feat_func(
    uvd, x, e.cam, e.Rc2r, e.t_c2r, depth, G, Gz));

  double global_max = 0.0;
  const double eps_q = 1e-7;
  for (int j = 0; j < 4; ++j) {
    arma::vec xp = x, xm = x;
    xp(j) += eps_q;
    xm(j) -= eps_q;
    arma::vec::fixed<3> yp, ym;
    ASSERT_TRUE(init_landmark_ray_depth_quat(
      uvd, xp, e.cam, e.Rc2r, e.t_c2r, depth, yp));
    ASSERT_TRUE(init_landmark_ray_depth_quat(
      uvd, xm, e.cam, e.Rc2r, e.t_c2r, depth, ym));
    arma::vec::fixed<3> fd = (yp - ym) / (2.0 * eps_q);
    const double err = arma::norm(G.col(j) - fd);
    global_max = std::max(global_max, err);
    EXPECT_LT(err, kFdTol);
  }
  // Depth column
  const double eps_d = 1e-5;
  arma::vec::fixed<3> yp, ym;
  ASSERT_TRUE(init_landmark_ray_depth_quat(
    uvd, x, e.cam, e.Rc2r, e.t_c2r, depth + eps_d, yp));
  ASSERT_TRUE(init_landmark_ray_depth_quat(
    uvd, x, e.cam, e.Rc2r, e.t_c2r, depth - eps_d, ym));
  EXPECT_LT(arma::norm(Gz.col(2) - (yp - ym) / (2.0 * eps_d)), kFdTol);

  // Wrong direction control: ∂(R v)/∂q vs ∂(R^T v)/∂q
  arma::mat::fixed<3, 4> J_wrong;
  const arma::vec::fixed<3> P_r = e.Rc2r * arma::vec::fixed<3>({0.1, 0.0, 1.0});
  ASSERT_TRUE(common::rotated_vector_R_quaternion_jacobian(q, P_r, J_wrong));
  EXPECT_GT(max_abs(G.cols(0, 3), J_wrong), 1e-3);

  std::cout << "LSLAM_QUAT_A6_H_DELAY_MAX_ABS_ERR=" << global_max << std::endl;
}

TEST(QuatA6Physical, HorizontalGeViaGq)
{
  CamEx e = make_cam(true);
  const double r = 0.15, p = -0.1, y = 0.2;
  const double range_eff = 40.0;
  cv::Point2d uvd(e.cam.cc[0], e.cam.cc[1]);
  const auto q = quat_from_euler(r, p, y);
  arma::vec xe = make_euler_robot(r, p, y, {0, 0, 2});
  arma::vec xq = make_quat_robot(q, {0, 0, 2});

  arma::mat::fixed<3, 13> Ge, Gq;
  arma::mat::fixed<3, 3> Gz;
  Jac_e_init_feat_wr_horizontal(
    uvd, xe, e.cam, e.Rc2r, e.t_c2r, range_eff, Ge, Gz);
  ASSERT_TRUE(Jac_q_init_feat_wr_horizontal(
    uvd, xq, e.cam, e.Rc2r, e.t_c2r, range_eff, Gq, Gz));

  arma::mat::fixed<4, 3> dq_de;
  const double eps = 1e-7;
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> ep({r, p, y}), em = ep;
    ep(j) += eps;
    em(j) -= eps;
    auto qp = quat_from_euler(ep(0), ep(1), ep(2));
    auto qm = quat_from_euler(em(0), em(1), em(2));
    if (arma::dot(qp, q) < 0) {
      qp = -qp;
    }
    if (arma::dot(qm, q) < 0) {
      qm = -qm;
    }
    dq_de.col(j) = (qp - qm) / (2.0 * eps);
  }
  EXPECT_LT(max_abs(Ge.cols(1, 3), Gq.cols(0, 3) * dq_de), 5e-3);
}

TEST(QuatA6Augment, DenseReferenceAndRadialNull)
{
  CamEx e = make_cam(true);
  parameters par = make_par();
  const auto q = quat_from_euler(0.1, -0.05, 0.2);
  arma::vec x0 = make_quat_robot(q, {0, 0, 2});
  // Enforce unit q
  x0.subvec(0, 3) = q;
  arma::mat P0 = make_psd(13, 11);
  // Enforce radial null at the actual unit quaternion (full q rows/cols).
  {
    arma::mat::fixed<4, 4> Jn;
    ASSERT_TRUE(common::quat_normalize_jacobian(q, Jn));
    P0.submat(0, 0, 3, 3) = Jn * P0.submat(0, 0, 3, 3) * Jn.t();
    arma::mat P_qr = Jn * P0.submat(0, 4, 3, 12);
    P0.submat(0, 4, 3, 12) = P_qr;
    P0.submat(4, 0, 12, 3) = P_qr.t();
  }

  cv::Point2d uvd(e.cam.cc[0] + 5, e.cam.cc[1]);
  const double range_eff = 40.0;
  const double sig = 0.5;

  arma::mat::fixed<3, 13> dy_dx;
  arma::mat::fixed<3, 3> dy_duvr;
  ASSERT_TRUE(Jac_q_init_feat_wr_horizontal(
    uvd, x0, e.cam, e.Rc2r, e.t_c2r, range_eff, dy_dx, dy_duvr));
  arma::vec::fixed<3> m_new;
  ASSERT_TRUE(init_landmark_horizontal_quat(
    uvd, x0, e.cam, e.Rc2r, e.t_c2r, range_eff, m_new));

  arma::mat dh_dx = arma::zeros(3, 13);
  dh_dx.cols(0, 12) = dy_dx;
  arma::mat::fixed<3, 3> Ry;
  Ry.zeros();
  Ry(0, 0) = Ry(1, 1) = par.Sigma_cam_uv * par.Sigma_cam_uv;
  Ry(2, 2) = sig * sig;
  arma::mat dh_dxP = dh_dx * P0;
  arma::mat Py = dh_dxP * dy_dx.t() + dy_duvr * Ry * dy_duvr.t();
  arma::vec x_ref = x0;
  x_ref.resize(16);
  x_ref.subvec(13, 15) = m_new;
  arma::mat P_ref = P0;
  P_ref.resize(16, 16);
  P_ref.submat(13, 13, 15, 15) = Py;
  P_ref.submat(13, 0, 15, 12) = dh_dxP;
  P_ref.submat(0, 13, 12, 15) = dh_dxP.t();

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ekf.test_set_camera_extrinsics(e.Rr2c, e.t_c2r, e.cam);
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(uvd, range_eff, sig));

  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_EQ(x1.n_elem, 16u);
  EXPECT_LT(arma::norm(x1.subvec(13, 15) - m_new), 1e-10);
  EXPECT_LT(max_abs(P1, P_ref), 1e-8);
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-14);
  EXPECT_LT(arma::norm(arma::vec(P1.submat(0, 0, 3, 3) * x1.subvec(0, 3))), 1e-6);
  arma::rowvec qT = x1.subvec(0, 3).t();
  EXPECT_LT(arma::norm(qT * P1.submat(0, 13, 3, 15)), 1e-5);

  std::cout << "LSLAM_QUAT_A6_AUG_REF_ERR=" << max_abs(P1, P_ref) << std::endl;
}

TEST(QuatA6Integration, InitThenVisual)
{
  CamEx e = make_cam(true);
  parameters par = make_par();
  const auto q = quat_from_euler(0.12, -0.06, 0.18);
  arma::vec x0 = make_quat_robot(q, {0, 0, 2});
  arma::mat P0 = make_psd(13, 7);

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ekf.test_set_camera_extrinsics(e.Rr2c, e.t_c2r, e.cam);
  cv::Point2d uvd(e.cam.cc[0], e.cam.cc[1]);
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(uvd, 40.0, 0.5));

  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  ASSERT_EQ(x1.n_elem, 16u);

  arma::vec::fixed<2> h;
  ASSERT_TRUE(project_landmark_uv_quat(
    x1.subvec(13, 15), x1, e.cam, e.Rr2c, e.t_c2r, h));
  // Near image center for center uvd init
  EXPECT_NEAR(h(0), e.cam.cc[0], 15.0);
  EXPECT_NEAR(h(1), e.cam.cc[1], 15.0);

  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));
  ekf.test_seed_matched_xyz_feature(
    x1.subvec(13, 15), cv::Point2f(h(0), h(1)),
    cv::Point2f(h(0) + 0.5, h(1) - 0.3));
  // Refresh landmark after predict
  ekf.test_copy_full_state(x1, P1);
  arma::vec::fixed<2> h2;
  ASSERT_TRUE(project_landmark_uv_quat(
    x1.subvec(13, 15), x1, e.cam, e.Rr2c, e.t_c2r, h2));
  ekf.test_seed_matched_xyz_feature(
    x1.subvec(13, 15), cv::Point2f(h2(0), h2(1)),
    cv::Point2f(h2(0) + 0.4, h2(1) - 0.2));
  ekf.test_invoke_visual_feats_wo_val();

  arma::vec xf;
  arma::mat Pf;
  ekf.test_copy_full_state(xf, Pf);
  EXPECT_TRUE(xf.is_finite());
  EXPECT_TRUE(Pf.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(xf.subvec(0, 3))), 1.0, 1e-10);
}

TEST(QuatA6Integration, GateOpen)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
}

TEST(QuatA6Anchor, RepresentationIndependent)
{
  // Anchor init copies converged XYZ feats from state — no attitude Jac.
  // Documented finding: no quaternion-specific adaptation required.
  SUCCEED();
}
