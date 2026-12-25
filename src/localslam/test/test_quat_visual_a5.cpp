/**
 * LSLAM-QUAT-A5: quaternion visual observation, H FD, Euler↔quat equivalence,
 * coupling, dense correction + normalize, repeated predict/att/visual.
 */

#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "../../common/Vision/vision.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_quat_attitude.hpp"
#include "ekf_quat_visual.hpp"
#include "parameters.hpp"

using common::quat_exp_map;
using common::quat_identity;
using common::quat_multiply;
using common::rotation_matrix_to_quaternion;
using localslam::Jac_q_uv_XYZ;
using localslam::kQuaternionEstimationReady;
using localslam::normalize_quaternion_state_covariance;
using localslam::project_landmark_uv_quat;
using localslam::rn2r_from_quaternion_state;

namespace
{

constexpr double kFdTol = 2e-3;
constexpr double kNomTol = 1e-9;

struct CamEx
{
  CAM cam{};
  arma::mat::fixed<3, 3> Rr2c;
  arma::vec::fixed<3> t_c2r;
  double distortions[5]{0, 0, 0, 0, 0};
};

CamEx make_cam(bool lever, bool distort)
{
  CamEx e;
  e.cam.cc[0] = 200.0;
  e.cam.cc[1] = 120.0;
  e.cam.fc[0] = 200.0;
  e.cam.fc[1] = 200.0;
  e.cam.alpha_c = 0.0;
  e.distortions[0] = distort ? 0.05 : 0.0;
  e.distortions[1] = distort ? -0.02 : 0.0;
  e.cam.distortions = e.distortions;
  e.t_c2r = {lever ? 0.12 : 0.0, lever ? -0.03 : 0.0, 0.02};
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(0.0, 0.05, 1.5708, Ra2b);
  e.Rr2c = arma::mat::fixed<3, 3>(Ra2b);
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

arma::vec make_quat_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & pos,
  const arma::vec::fixed<3> & lm)
{
  arma::vec x(16, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x.subvec(7, 9) = pos;
  x.subvec(13, 15) = lm;
  return x;
}

arma::vec make_euler_state(
  double r, double p, double y,
  const arma::vec::fixed<3> & pos,
  const arma::vec::fixed<3> & lm)
{
  arma::vec x(16, arma::fill::zeros);
  x(1) = r;
  x(2) = p;
  x(3) = y;
  x.subvec(7, 9) = pos;
  x.subvec(13, 15) = lm;
  return x;
}

/** Place landmark so it projects near image center at given depth. */
arma::vec::fixed<3> landmark_in_front(
  const arma::vec & x_att_pos,
  bool quat_mode,
  double depth,
  CamEx & e)
{
  arma::mat::fixed<3, 2> dhc;
  cv::Point2d uvd(e.cam.cc[0], e.cam.cc[1]);
  arma::vec::fixed<3> hc = Inverse_projection_model(uvd, 1, false, e.cam, dhc);
  arma::mat::fixed<3, 3> Rn2r;
  if (quat_mode) {
    EXPECT_TRUE(rn2r_from_quaternion_state(x_att_pos, Rn2r));
  } else {
    Rn2r = euler_Rn2r(x_att_pos(1), x_att_pos(2), x_att_pos(3));
  }
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat::fixed<3, 3> Rc2r = e.Rr2c.t();
  arma::mat Rc2n = Rr2n * Rc2r;
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  arma::vec::fixed<3> t_c = x_att_pos.subvec(7, 9) + Rr2n * e.t_c2r;
  return t_c + depth * m;
}

arma::vec::fixed<2> project_euler(
  const arma::vec & x, const arma::vec::fixed<3> & lm, CamEx & e)
{
  arma::mat Rn2r = euler_Rn2r(x(1), x(2), x(3));
  arma::mat::fixed<3, 3> Rn2c = e.Rr2c * Rn2r;
  arma::vec::fixed<3> pc = Rn2c * (lm - x.subvec(7, 9)) - e.Rr2c * e.t_c2r;
  arma::mat::fixed<2, 3> J;
  cv::Point2d uvd = Projection_model(pc, 1, false, e.cam, J);
  return {uvd.x, uvd.y};
}

double max_abs(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_representation = "euler";
  par.Sigma_cam_uv = 1.0;
  par.Visual_update_attitude_update = true;
  par.Tau_r = 1.0;
  par.Tau_p = 100.0;
  par.Sigma_w = 0.001;
  par.Sigma_a = 1.0;
  return par;
}

arma::mat make_psd(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 0.3);
  arma::mat A(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      A(i, j) = nd(rng);
    }
  }
  return A * A.t() + 1e-3 * arma::eye(n, n);
}

}  // namespace

TEST(QuatA5Nominal, EulerQuatObservationEquivalence)
{
  CamEx e = make_cam(true, true);
  const struct {
    double r, p, y;
  } cases[] = {
    {0, 0, 0},
    {0.2, -0.1, 0.4},
    {0.5, 0.05, -0.3},
    {0.1, 1.45, 0.2},
  };
  for (const auto & c : cases) {
    const auto q = quat_from_euler(c.r, c.p, c.y);
    arma::vec::fixed<3> pos({1.0, -0.5, 2.0});
    arma::vec xe0 = make_euler_state(c.r, c.p, c.y, pos, {0, 0, 0});
    arma::vec xq0 = make_quat_state(q, pos, {0, 0, 0});
    const auto lm = landmark_in_front(xe0, false, 40.0, e);
    arma::vec xe = make_euler_state(c.r, c.p, c.y, pos, lm);
    arma::vec xq = make_quat_state(q, pos, lm);

    arma::mat::fixed<3, 3> Rn2r_q;
    ASSERT_TRUE(rn2r_from_quaternion_state(xq, Rn2r_q));
    EXPECT_LT(max_abs(Rn2r_q, euler_Rn2r(c.r, c.p, c.y)), 1e-12);

    auto uv_e = project_euler(xe, lm, e);
    arma::vec::fixed<2> uv_q;
    ASSERT_TRUE(project_landmark_uv_quat(lm, xq, e.cam, e.Rr2c, e.t_c2r, uv_q));
    EXPECT_LT(arma::norm(uv_e - uv_q), kNomTol) << "rpy=" << c.r;

    // Negative control: wrong transpose on R (non-identity attitudes only)
    if (std::abs(c.r) + std::abs(c.p) + std::abs(c.y) > 1e-6) {
      arma::mat::fixed<3, 3> Rn2c_bad = e.Rr2c * Rn2r_q.t();
      arma::vec::fixed<3> pc_bad =
        Rn2c_bad * (lm - pos) - e.Rr2c * e.t_c2r;
      arma::mat::fixed<2, 3> Jtmp;
      cv::Point2d uv_bad = Projection_model(pc_bad, 1, false, e.cam, Jtmp);
      if (uv_bad.x > 0 && uv_e(0) > 0) {
        EXPECT_GT(
          std::hypot(uv_bad.x - uv_q(0), uv_bad.y - uv_q(1)), 1e-2);
      }
    }
  }
}

TEST(QuatA5Jacobian, FiniteDifferences)
{
  CamEx e = make_cam(true, false);
  CamEx ed = make_cam(true, true);
  double global_max = 0.0;
  int n_ok = 0;

  auto run_case = [&](CamEx & cam, const arma::vec::fixed<4> & q,
                      const arma::vec::fixed<3> & pos,
                      const arma::vec::fixed<3> & lm, bool att_on) {
    arma::vec x = make_quat_state(q, pos, lm);
    arma::mat::fixed<2, 13> H;
    arma::mat::fixed<2, 3> Hy;
    if (!Jac_q_uv_XYZ(lm, x, cam.cam, cam.Rr2c, cam.t_c2r, H, Hy, att_on)) {
      return;
    }
    const double eps_q = 1e-7;
    const double eps_p = 1e-5;
    const double eps_m = 1e-5;
    for (int j = 0; j < 4; ++j) {
      arma::vec xp = x;
      arma::vec xm = x;
      xp(j) += eps_q;
      xm(j) -= eps_q;
      arma::vec::fixed<2> up, um;
      if (!project_landmark_uv_quat(lm, xp, cam.cam, cam.Rr2c, cam.t_c2r, up) ||
          !project_landmark_uv_quat(lm, xm, cam.cam, cam.Rr2c, cam.t_c2r, um)) {
        continue;
      }
      arma::vec::fixed<2> fd = (up - um) / (2.0 * eps_q);
      if (att_on) {
        const double err = arma::norm(H.col(j) - fd);
        global_max = std::max(global_max, err);
        EXPECT_LT(err, kFdTol) << "q col " << j;
      } else {
        EXPECT_LT(arma::norm(H.col(j)), 1e-15);
      }
    }
    for (int j = 7; j <= 9; ++j) {
      arma::vec xp = x;
      arma::vec xm = x;
      xp(j) += eps_p;
      xm(j) -= eps_p;
      arma::vec::fixed<2> up, um;
      ASSERT_TRUE(project_landmark_uv_quat(lm, xp, cam.cam, cam.Rr2c, cam.t_c2r, up));
      ASSERT_TRUE(project_landmark_uv_quat(lm, xm, cam.cam, cam.Rr2c, cam.t_c2r, um));
      arma::vec::fixed<2> fd = (up - um) / (2.0 * eps_p);
      const double err = arma::norm(H.col(j) - fd);
      global_max = std::max(global_max, err);
      EXPECT_LT(err, kFdTol) << "p col " << j;
    }
    for (int k = 0; k < 3; ++k) {
      arma::vec::fixed<3> lp = lm;
      arma::vec::fixed<3> lm2 = lm;
      lp(k) += eps_m;
      lm2(k) -= eps_m;
      arma::vec::fixed<2> up, um;
      ASSERT_TRUE(project_landmark_uv_quat(lp, x, cam.cam, cam.Rr2c, cam.t_c2r, up));
      ASSERT_TRUE(project_landmark_uv_quat(lm2, x, cam.cam, cam.Rr2c, cam.t_c2r, um));
      arma::vec::fixed<2> fd = (up - um) / (2.0 * eps_m);
      const double err = arma::norm(Hy.col(k) - fd);
      global_max = std::max(global_max, err);
      EXPECT_LT(err, kFdTol) << "lm col " << k;
    }
    EXPECT_LT(arma::abs(H.cols(4, 6)).max(), 1e-15);
    EXPECT_LT(arma::abs(H.cols(10, 12)).max(), 1e-15);
    ++n_ok;
  };

  const struct {
    double r, p, y;
  } att[] = {
    {0, 0, 0},
    {0.25, -0.15, 0.4},
    {0.55, 0.08, -0.35},
    {0.1, 1.4, 0.2},
  };
  for (const auto & a : att) {
    const auto q = quat_from_euler(a.r, a.p, a.y);
    arma::vec x_tmp = make_quat_state(q, {0, 0, 1}, {0, 0, 0});
    const auto lm = landmark_in_front(x_tmp, true, 40.0, e);
    const auto lm2 = landmark_in_front(
      make_quat_state(q, {1, -1, 2}, {0, 0, 0}), true, 25.0, ed);
    run_case(e, q, {0, 0, 1}, lm, true);
    run_case(ed, q, {1, -1, 2}, lm2, true);
    run_case(e, q, {0, 0, 1}, lm, false);
  }

  // Negative control: wrong rotated-vector derivative (R^T instead of R)
  {
    const auto q = quat_from_euler(0.2, -0.1, 0.3);
    arma::vec x0 = make_quat_state(q, {0, 0, 1}, {0, 0, 0});
    const auto lm = landmark_in_front(x0, true, 40.0, e);
    arma::vec x = make_quat_state(q, {0, 0, 1}, lm);
    arma::mat::fixed<2, 13> H;
    arma::mat::fixed<2, 3> Hy;
    ASSERT_TRUE(Jac_q_uv_XYZ(lm, x, e.cam, e.Rr2c, e.t_c2r, H, Hy, true));
    arma::vec::fixed<3> pnr = lm - x.subvec(7, 9);
    arma::mat::fixed<3, 4> J_wrong;
    ASSERT_TRUE(common::rotated_vector_R_transpose_quaternion_jacobian(q, pnr, J_wrong));
    arma::mat::fixed<2, 3> duv_dPc;
    arma::vec::fixed<2> uv;
    ASSERT_TRUE(project_landmark_uv_quat(lm, x, e.cam, e.Rr2c, e.t_c2r, uv, &duv_dPc));
    arma::mat::fixed<2, 4> H_wrong = duv_dPc * (e.Rr2c * J_wrong);
    EXPECT_GT(max_abs(H.cols(0, 3), H_wrong), 1e-3);
  }

  std::cout << "LSLAM_QUAT_A5_H_CASES=" << n_ok
            << " MAX_ABS_ERR=" << global_max << std::endl;
  EXPECT_GE(n_ok, 8);
  EXPECT_LT(global_max, kFdTol);
}

TEST(QuatA5Coupling, AttitudeFlagZerosQuatColumns)
{
  CamEx e = make_cam(true, false);
  const auto q = quat_from_euler(0.15, -0.1, 0.25);
  arma::vec x0 = make_quat_state(q, {0, 0, 1}, {0, 0, 0});
  const auto lm = landmark_in_front(x0, true, 40.0, e);
  arma::vec x = make_quat_state(q, {0, 0, 1}, lm);
  arma::mat::fixed<2, 13> Hon, Hoff;
  arma::mat::fixed<2, 3> Hy;
  ASSERT_TRUE(Jac_q_uv_XYZ(lm, x, e.cam, e.Rr2c, e.t_c2r, Hon, Hy, true));
  ASSERT_TRUE(Jac_q_uv_XYZ(lm, x, e.cam, e.Rr2c, e.t_c2r, Hoff, Hy, false));
  EXPECT_GT(arma::abs(Hon.cols(0, 3)).max(), 1e-6);
  EXPECT_LT(arma::abs(Hoff.cols(0, 3)).max(), 1e-15);
  EXPECT_LT(max_abs(Hon.cols(7, 9), Hoff.cols(7, 9)), 1e-14);
}

TEST(QuatA5Correction, DenseReferenceAndNormalize)
{
  CamEx e = make_cam(true, false);
  parameters par = make_par();
  const auto q = quat_from_euler(0.12, -0.08, 0.2);
  arma::vec::fixed<3> pos({0.5, -0.2, 1.5});
  arma::vec x_tmp = make_quat_state(q, pos, {0, 0, 0});
  const auto lm = landmark_in_front(x_tmp, true, 40.0, e);
  arma::vec x0 = make_quat_state(q, pos, lm);
  arma::mat P0 = make_psd(16, 9);
  P0(0, 13) = P0(13, 0) = 0.01;
  P0(1, 7) = P0(7, 1) = 0.02;

  arma::vec::fixed<2> h;
  ASSERT_TRUE(project_landmark_uv_quat(lm, x0, e.cam, e.Rr2c, e.t_c2r, h));
  arma::vec::fixed<2> z = h + arma::vec::fixed<2>({1.5, -0.8});

  arma::mat::fixed<2, 13> duv_dx;
  arma::mat::fixed<2, 3> duv_dy;
  ASSERT_TRUE(Jac_q_uv_XYZ(
    lm, x0, e.cam, e.Rr2c, e.t_c2r, duv_dx, duv_dy, true));
  arma::mat H(2, 16, arma::fill::zeros);
  H.cols(0, 12) = duv_dx;
  H.cols(13, 15) = duv_dy;
  arma::mat R = arma::eye(2, 2) * (par.Sigma_cam_uv * par.Sigma_cam_uv);
  arma::mat H_P = H * P0;
  arma::mat S = H_P * H.t() + R;
  arma::mat K = P0 * H.t() * arma::inv(S);
  arma::vec x_ref = x0 + K * (z - h);
  arma::mat P_ref = P0 - K * H_P;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x_ref, P_ref));

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ekf.test_set_camera_extrinsics(e.Rr2c, e.t_c2r, e.cam);
  ekf.test_seed_matched_xyz_feature(
    lm, cv::Point2f(h(0), h(1)), cv::Point2f(z(0), z(1)));
  ekf.test_invoke_visual_feats_wo_val();

  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-12);
  EXPECT_LT(max_abs(P1, P_ref), 1e-7);
  EXPECT_LT(arma::norm(x1 - x_ref), 1e-7);
  EXPECT_LT(arma::norm(arma::vec(P1.submat(0, 0, 3, 3) * x1.subvec(0, 3))), 1e-7);

  std::cout << "LSLAM_QUAT_A5_CORR_REF_ERR=" << max_abs(P1, P_ref) << std::endl;
}

TEST(QuatA5Coupling, IndirectCorrectionWhenAttitudeOff)
{
  CamEx e = make_cam(false, false);
  parameters par = make_par();
  par.Visual_update_attitude_update = false;
  const auto q = quat_from_euler(0.1, 0.05, 0.15);
  arma::vec::fixed<3> pos({0, 0, 1});
  arma::vec x_tmp = make_quat_state(q, pos, {0, 0, 0});
  const auto lm = landmark_in_front(x_tmp, true, 40.0, e);
  arma::vec x0 = make_quat_state(q, pos, lm);
  arma::mat P0 = make_psd(16, 3);
  // Correlate q with landmark so indirect correction occurs
  P0(0, 13) = P0(13, 0) = 0.05;
  P0(2, 14) = P0(14, 2) = -0.04;

  arma::vec::fixed<2> h;
  ASSERT_TRUE(project_landmark_uv_quat(lm, x0, e.cam, e.Rr2c, e.t_c2r, h));
  arma::vec::fixed<2> z = h + arma::vec::fixed<2>({2.0, 1.0});

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ekf.test_set_visual_attitude_update(false);
  ekf.test_set_camera_extrinsics(e.Rr2c, e.t_c2r, e.cam);
  ekf.test_seed_matched_xyz_feature(
    lm, cv::Point2f(h(0), h(1)), cv::Point2f(z(0), z(1)));
  ekf.test_invoke_visual_feats_wo_val();
  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  EXPECT_GT(arma::norm(x1.subvec(0, 3) - q), 1e-6);
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-12);
}

TEST(QuatA5Repeated, PredictAttitudeVisual)
{
  CamEx e = make_cam(true, false);
  parameters par = make_par();
  const auto q = quat_from_euler(0.1, -0.05, 0.2);
  arma::vec x_tmp = make_quat_state(q, {0, 0, 1}, {0, 0, 0});
  const auto lm0 = landmark_in_front(x_tmp, true, 40.0, e);
  arma::vec x0 = make_quat_state(q, {0, 0, 1}, lm0);
  x0.subvec(4, 6) = arma::vec::fixed<3>({0.05, 0, -0.02});
  arma::mat P0 = make_psd(16, 5);

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ekf.test_enable_quaternion_correction_hooks();
  ekf.test_set_camera_extrinsics(e.Rr2c, e.t_c2r, e.cam);

  for (int k = 0; k < 5; ++k) {
    ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));
    arma::vec xc;
    arma::mat Pc;
    ekf.test_copy_full_state(xc, Pc);
    arma::vec::fixed<2> h;
    ASSERT_TRUE(project_landmark_uv_quat(
      xc.subvec(13, 15), xc, e.cam, e.Rr2c, e.t_c2r, h));
    arma::vec::fixed<2> z = h + arma::vec::fixed<2>({0.3, -0.2});
    ekf.test_seed_matched_xyz_feature(
      xc.subvec(13, 15), cv::Point2f(h(0), h(1)), cv::Point2f(z(0), z(1)));
    ekf.test_invoke_visual_feats_wo_val();
  }
  arma::vec xf;
  arma::mat Pf;
  ekf.test_copy_full_state(xf, Pf);
  EXPECT_TRUE(xf.is_finite());
  EXPECT_TRUE(Pf.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(xf.subvec(0, 3))), 1.0, 1e-10);
}

TEST(QuatA5Integration, GateOpenAllowsQuaternionConfig)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
  parameters par = make_par();
  par.Attitude_representation = "quaternion";
  EXPECT_NO_THROW(
    localslam::validate_attitude_representation_configuration(par));
}

TEST(QuatA5PhysicalPerturb, EulerQuatAttitudeChain)
{
  // Away from singularities: map small Euler attitude Jac through ∂q/∂e locally
  // and compare to H_q * ∂q/∂e ≈ H_e for physical attitude column span.
  CamEx e = make_cam(true, false);
  const double r = 0.15, p = -0.1, y = 0.25;
  const auto q = quat_from_euler(r, p, y);
  arma::vec::fixed<3> pos({0, 0, 1});
  arma::vec xe0 = make_euler_state(r, p, y, pos, {0, 0, 0});
  const auto lm = landmark_in_front(xe0, false, 40.0, e);
  arma::vec xe = make_euler_state(r, p, y, pos, lm);
  arma::vec xq = make_quat_state(q, pos, lm);

  arma::mat::fixed<2, 13> He, Hq;
  arma::mat::fixed<2, 3> Hy;
  Jac_e_uv_XYZ(lm, xe, e.cam, e.Rr2c, e.t_c2r, He, Hy, true);
  ASSERT_TRUE(Jac_q_uv_XYZ(lm, xq, e.cam, e.Rr2c, e.t_c2r, Hq, Hy, true));

  // Numerical ∂q/∂e at (r,p,y)
  arma::mat::fixed<4, 3> dq_de;
  const double eps = 1e-7;
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> ep({r, p, y});
    arma::vec::fixed<3> em = ep;
    ep(j) += eps;
    em(j) -= eps;
    auto qp = quat_from_euler(ep(0), ep(1), ep(2));
    auto qm = quat_from_euler(em(0), em(1), em(2));
    // Align signs
    if (arma::dot(qp, q) < 0) {
      qp = -qp;
    }
    if (arma::dot(qm, q) < 0) {
      qm = -qm;
    }
    dq_de.col(j) = (qp - qm) / (2.0 * eps);
  }
  arma::mat::fixed<2, 3> He_from_q = Hq.cols(0, 3) * dq_de;
  EXPECT_LT(max_abs(He.cols(1, 3), He_from_q), 5e-3);
}
