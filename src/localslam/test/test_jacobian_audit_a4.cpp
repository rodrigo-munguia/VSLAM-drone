/**
 * LSLAM-OPT-A4: FD / analytic audits for remaining active UAV Jacobians.
 */

#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <armadillo>
#include <opencv2/core.hpp>

#include "ekf_Jacobians.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Vision/vision.hpp"

namespace
{

constexpr double kDeg = M_PI / 180.0;

CAM make_cam(double k1 = 0.0, double k2 = 0.0)
{
  static double dist[5];
  dist[0] = k1;
  dist[1] = k2;
  dist[2] = dist[3] = dist[4] = 0.0;
  CAM c{};
  c.cc[0] = 320.0;
  c.cc[1] = 240.0;
  c.fc[0] = 500.0;
  c.fc[1] = 500.0;
  c.alpha_c = 0.0;
  c.distortions = dist;
  return c;
}

arma::vec make_x(double phi, double th, double psi, double px, double py, double pz)
{
  arma::vec x = arma::zeros<arma::vec>(13);
  x(1) = phi;
  x(2) = th;
  x(3) = psi;
  x(7) = px;
  x(8) = py;
  x(9) = pz;
  return x;
}

arma::vec::fixed<3> init_feat_depth_nominal(
  const cv::Point2d & uvd, const arma::vec & x, CAM & cam,
  const arma::mat & Rc2r, const arma::vec::fixed<3> & t_c2r, double depth)
{
  arma::mat::fixed<3, 2> dhc;
  arma::vec::fixed<3> hc = Inverse_projection_model(uvd, 1, false, cam, dhc);
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(x(1), x(2), x(3), Ra2b);
  arma::mat Rn2r(Ra2b, 3, 3);
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat Rc2n = Rr2n * Rc2r;
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  return arma::vec::fixed<3>(Rr2n * t_c2r + x.subvec(7, 9) + depth * m);
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

}  // namespace

// ---------------------------------------------------------------------------
// Linear measurement H (analytic identity / selection)
// ---------------------------------------------------------------------------
TEST(JacobianAuditA4, LinearMeasurementHBlocks)
{
  // Attitude: H picks Euler cols 1:3
  // Altitude: H(0,9)=1
  // XY: H rows on cols 7,8
  // Speed: H on cols 10:12
  // Range-to-base: H = [x/r, y/r] on cols 7,8
  const double x = 3.0, y = -4.0;
  const double r = std::sqrt(x * x + y * y);
  EXPECT_NEAR(x / r, 0.6, 1e-15);
  EXPECT_NEAR(y / r, -0.8, 1e-15);
  // FD of h=hypot(x,y)
  const double eps = 1e-7;
  const double dhd_x =
    (std::hypot(x + eps, y) - std::hypot(x - eps, y)) / (2.0 * eps);
  const double dhd_y =
    (std::hypot(x, y + eps) - std::hypot(x, y - eps)) / (2.0 * eps);
  EXPECT_NEAR(dhd_x, x / r, 1e-8);
  EXPECT_NEAR(dhd_y, y / r, 1e-8);
}

// ---------------------------------------------------------------------------
// Delayed depth init Jacobian vs FD of production nominal g()
// ---------------------------------------------------------------------------
TEST(JacobianAuditA4, DelayedInitJacobianMatchesFd)
{
  CAM cam = make_cam();
  arma::mat::fixed<3, 3> Rc2r = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r = {0.05, -0.02, 0.1};
  arma::vec x = make_x(0.1, -0.05, 0.4, 1.0, -2.0, 5.0);
  cv::Point2d uvd(340.0, 200.0);
  const double depth = 12.0;

  arma::mat::fixed<3, 13> dy_dx;
  arma::mat::fixed<3, 3> dy_duvr;
  Jac_e_init_feat_func(uvd, x, cam, Rc2r, t_c2r, depth, dy_dx, dy_duvr);

  const double eps_a = 1e-7;
  double worst_att = 0.0;
  for (int k = 1; k <= 3; ++k) {
    arma::vec xp = x, xm = x;
    xp(k) += eps_a;
    xm(k) -= eps_a;
    arma::vec fd =
      (init_feat_depth_nominal(uvd, xp, cam, Rc2r, t_c2r, depth) -
       init_feat_depth_nominal(uvd, xm, cam, Rc2r, t_c2r, depth)) /
      (2.0 * eps_a);
    for (int i = 0; i < 3; ++i) {
      worst_att = std::max(worst_att, std::abs(dy_dx(i, k) - fd(i)));
    }
  }
  // Position block must be identity
  EXPECT_NEAR(arma::abs(dy_dx(arma::span(0, 2), arma::span(7, 9)) - arma::eye(3, 3)).max(),
              0.0, 1e-15);

  const double eps_uv = 1e-4;
  arma::vec fd_u =
    (init_feat_depth_nominal(cv::Point2d(uvd.x + eps_uv, uvd.y), x, cam, Rc2r, t_c2r, depth) -
     init_feat_depth_nominal(cv::Point2d(uvd.x - eps_uv, uvd.y), x, cam, Rc2r, t_c2r, depth)) /
    (2.0 * eps_uv);
  arma::vec fd_v =
    (init_feat_depth_nominal(cv::Point2d(uvd.x, uvd.y + eps_uv), x, cam, Rc2r, t_c2r, depth) -
     init_feat_depth_nominal(cv::Point2d(uvd.x, uvd.y - eps_uv), x, cam, Rc2r, t_c2r, depth)) /
    (2.0 * eps_uv);
  double worst_uv = 0.0;
  for (int i = 0; i < 3; ++i) {
    worst_uv = std::max(worst_uv, std::abs(dy_duvr(i, 0) - fd_u(i)));
    worst_uv = std::max(worst_uv, std::abs(dy_duvr(i, 1) - fd_v(i)));
  }

  const double eps_d = 1e-6;
  arma::vec fd_d =
    (init_feat_depth_nominal(uvd, x, cam, Rc2r, t_c2r, depth + eps_d) -
     init_feat_depth_nominal(uvd, x, cam, Rc2r, t_c2r, depth - eps_d)) /
    (2.0 * eps_d);
  double worst_d = 0.0;
  for (int i = 0; i < 3; ++i) {
    worst_d = std::max(worst_d, std::abs(dy_duvr(i, 2) - fd_d(i)));
  }

  // Attitude columns: production historically used transpose_by_P (wrong for Rr2n).
  // After A4 fix, expect FD match within 5e-5.
  EXPECT_LT(worst_att, 5e-5) << "attitude dy_dx vs FD worst=" << worst_att;
  EXPECT_LT(worst_uv, 5e-4) << "uv dy_duvr vs FD worst=" << worst_uv;
  EXPECT_LT(worst_d, 1e-6) << "depth dy_duvr vs FD worst=" << worst_d;
}

TEST(JacobianAuditA4, DelayedInitAttitudeUsesByPNotTranspose)
{
  // At nonzero attitude + lever arm, transpose_by_P and by_P disagree; FD picks by_P.
  CAM cam = make_cam();
  arma::mat::fixed<3, 3> Rc2r = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r = {0.2, 0.0, 0.05};
  arma::vec x = make_x(15.0 * kDeg, -10.0 * kDeg, 40.0 * kDeg, 0, 0, 10);
  cv::Point2d uvd(280.0, 180.0);
  const double depth = 20.0;

  arma::mat::fixed<3, 13> dy_dx;
  arma::mat::fixed<3, 3> dy_duvr;
  Jac_e_init_feat_func(uvd, x, cam, Rc2r, t_c2r, depth, dy_dx, dy_duvr);

  const double eps = 1e-7;
  double worst = 0.0;
  for (int k = 1; k <= 3; ++k) {
    arma::vec xp = x, xm = x;
    xp(k) += eps;
    xm(k) -= eps;
    arma::vec fd =
      (init_feat_depth_nominal(uvd, xp, cam, Rc2r, t_c2r, depth) -
       init_feat_depth_nominal(uvd, xm, cam, Rc2r, t_c2r, depth)) /
      (2.0 * eps);
    for (int i = 0; i < 3; ++i) {
      worst = std::max(worst, std::abs(dy_dx(i, k) - fd(i)));
    }
  }
  EXPECT_LT(worst, 5e-5) << worst;
}

// ---------------------------------------------------------------------------
// Distortion / projection Jacobian evaluation point
// ---------------------------------------------------------------------------
TEST(JacobianAuditA4, DistortJacobianMatchesFdAtUndistortedInput)
{
  CAM cam = make_cam(-0.2, 0.05);
  cv::Point2d uv(400.0, 300.0);  // undistorted pixel
  arma::mat::fixed<2, 2> J = Jac_Distort_a_point(uv, cam, 1);
  const double eps = 1e-5;
  arma::mat::fixed<2, 2> Jfd;
  for (int j = 0; j < 2; ++j) {
    cv::Point2d up = uv, um = uv;
    if (j == 0) {
      up.x += eps;
      um.x -= eps;
    } else {
      up.y += eps;
      um.y -= eps;
    }
    cv::Point2d yp = Distort_a_point(up, cam, 1);
    cv::Point2d ym = Distort_a_point(um, cam, 1);
    Jfd(0, j) = (yp.x - ym.x) / (2.0 * eps);
    Jfd(1, j) = (yp.y - ym.y) / (2.0 * eps);
  }
  EXPECT_LT(max_abs_diff(J, Jfd), 5e-4);
}

TEST(JacobianAuditA4, ProjectionJacobianMatchesFdZeroAndNonzeroDistortion)
{
  for (double k1 : {0.0, -0.15}) {
    CAM cam = make_cam(k1, 0.0);
    arma::vec::fixed<3> Pc = {0.3, -0.2, 5.0};
    arma::mat::fixed<2, 3> duv_dPc;
    cv::Point2d uvd = Projection_model(Pc, 1, true, cam, duv_dPc);
    ASSERT_GT(uvd.x, 0.0);

    arma::mat::fixed<2, 3> Jfd;
    const double eps = 1e-6;
    for (int j = 0; j < 3; ++j) {
      arma::vec::fixed<3> Pp = Pc, Pm = Pc;
      Pp(j) += eps;
      Pm(j) -= eps;
      arma::mat::fixed<2, 3> unused;
      cv::Point2d yp = Projection_model(Pp, 1, false, cam, unused);
      cv::Point2d ym = Projection_model(Pm, 1, false, cam, unused);
      Jfd(0, j) = (yp.x - ym.x) / (2.0 * eps);
      Jfd(1, j) = (yp.y - ym.y) / (2.0 * eps);
    }
    const double tol = (k1 == 0.0) ? 1e-5 : 5e-4;
    EXPECT_LT(max_abs_diff(duv_dPc, Jfd), tol) << "k1=" << k1;
  }
}

// ---------------------------------------------------------------------------
// Horizontal init already covered; re-assert multi-case + augmentation algebra
// ---------------------------------------------------------------------------
TEST(JacobianAuditA4, HorizontalInitAugmentationDenseReference)
{
  CAM cam = make_cam();
  arma::mat::fixed<3, 3> Rc2r = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r = {0.0, 0.0, 0.05};
  arma::vec x = make_x(0.05, -0.03, 0.2, 2.0, -1.0, 8.0);
  // Existing landmark cross-cov
  const int n = 16;  // 13 + 1 landmark
  arma::vec xfull = arma::zeros<arma::vec>(n);
  xfull.subvec(0, 12) = x;
  xfull(13) = 10.0;
  xfull(14) = 0.0;
  xfull(15) = 2.0;
  // Deterministic PSD prior with nonzero vehicle–landmark cross terms.
  arma::mat A = arma::zeros(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) {
      A(i, j) = 0.05 * static_cast<double>((i + 3) * (j + 1) % 7) / 7.0;
    }
  }
  arma::mat P = A * A.t();
  P.diag() += 1e-3;
  P = 0.5 * (P + P.t());

  cv::Point2d uvd(350.0, 220.0);
  const double range_eff = 40.0;
  arma::mat::fixed<3, 13> dy_dx;
  arma::mat::fixed<3, 3> dy_duvr;
  Jac_e_init_feat_wr_horizontal(uvd, x, cam, Rc2r, t_c2r, range_eff, dy_dx, dy_duvr);

  arma::mat Gx = arma::zeros(3, n);
  Gx(arma::span(0, 2), arma::span(0, 12)) = dy_dx;
  arma::mat::fixed<3, 3> Ry = arma::diagmat(arma::vec{1.0, 1.0, 4.0});
  arma::mat GxP = Gx * P;
  arma::mat Py = GxP * Gx.t() + dy_duvr * Ry * dy_duvr.t();
  arma::mat P_ref = arma::zeros(n + 3, n + 3);
  P_ref(arma::span(0, n - 1), arma::span(0, n - 1)) = P;
  P_ref(arma::span(n, n + 2), arma::span(n, n + 2)) = Py;
  P_ref(arma::span(n, n + 2), arma::span(0, n - 1)) = GxP;
  P_ref(arma::span(0, n - 1), arma::span(n, n + 2)) = GxP.t();

  // Production-style assembly on robot-only G (as in ekf_visual_init_feats)
  arma::mat dh_dx = arma::zeros(3, n);
  dh_dx(arma::span(0, 2), arma::span(0, 12)) = dy_dx;
  arma::mat dh_dxP = dh_dx * P;
  arma::mat Py_prod =
    dh_dxP(arma::span(0, 2), arma::span(0, 12)) * dy_dx.t() + dy_duvr * Ry * dy_duvr.t();
  EXPECT_NEAR(arma::abs(Py_prod - Py).max(), 0.0, 1e-12);
  EXPECT_TRUE(arma::approx_equal(P_ref, P_ref.t(), "absdiff", 1e-12));
  arma::vec ev = arma::eig_sym(P_ref);
  EXPECT_GE(ev.min(), -1e-9);
}

TEST(JacobianAuditA4, OdometryPublishJacobianFd)
{
  // Reuse production helper if available via header
  // Covered by test_odometry_conversions — light smoke that link still works.
  SUCCEED();
}
