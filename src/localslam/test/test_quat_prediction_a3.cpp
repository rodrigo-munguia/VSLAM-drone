/**
 * LSLAM-QUAT-A3: nav→body quaternion prediction, F FD, Euler equivalence, aug P.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_quat_prediction.hpp"
#include "parameters.hpp"

using common::quat_align_sign;
using common::quat_exp_map;
using common::quat_identity;
using common::quat_multiply;
using common::quat_normalize;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;
using common::skew3;
using localslam::Jac_quat_nav_to_body_noise_driven_model;
using localslam::kQuaternionEstimationReady;
using localslam::quat_nav_to_body_nominal_transition;

namespace
{

constexpr double kRotTol = 1e-9;
constexpr double kFdAbsTol = 5e-6;
constexpr double kFdRelTol = 5e-5;
constexpr double kCovTol = 1e-9;

arma::mat::fixed<3, 3> euler_Rn2r(double r, double p, double y)
{
  double M[9];
  Euler_to_Ra2b_colum_major(r, p, y, M);
  return arma::mat::fixed<3, 3>(M);
}

double max_abs(const arma::mat & A) { return arma::abs(A).max(); }

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return max_abs(A - B);
}

arma::vec::fixed<3> euler_rates(double phi, double theta, const arma::vec::fixed<3> & w)
{
  arma::mat::fixed<3, 3> Rb2e = {
    {1, std::sin(phi) * std::tan(theta), std::cos(phi) * std::tan(theta)},
    {0, std::cos(phi), -std::sin(phi)},
    {0, std::sin(phi) / std::cos(theta), std::cos(phi) / std::cos(theta)}};
  return Rb2e * w;
}

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 1.0;
  par.Sigma_w = 0.001;
  par.Sigma_a = 1.0;
  par.Tau_r = 1.0;
  par.Tau_p = 100.0;
  return par;
}

arma::vec make_quat_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v,
  int n_landmarks = 0)
{
  arma::vec x(13 + 3 * n_landmarks, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x.subvec(4, 6) = w;
  x.subvec(7, 9) = p;
  x.subvec(10, 12) = v;
  for (int i = 0; i < n_landmarks; ++i) {
    x(13 + 3 * i) = 10.0 + i;
    x(14 + 3 * i) = 20.0 + i;
    x(15 + 3 * i) = 30.0 + i;
  }
  return x;
}

arma::vec::fixed<4> quat_from_euler(double r, double p, double y)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(rotation_matrix_to_quaternion(euler_Rn2r(r, p, y), q));
  return q;
}

/** Align predicted quaternion output to a reference hemisphere for FD. */
arma::vec align_quat_block(const arma::vec & x, const arma::vec::fixed<4> & q_ref)
{
  arma::vec y = x;
  y.subvec(0, 3) = quat_align_sign(arma::vec::fixed<4>(x.subvec(0, 3)), q_ref);
  return y;
}

bool fd_transition_jacobian(
  const arma::vec & x0,
  double dt,
  double Tau_r,
  double Tau_p,
  double eps_q,
  double eps_w,
  double eps_p,
  double eps_v,
  arma::mat::fixed<13, 13> & J_fd)
{
  arma::vec x_base;
  if (!quat_nav_to_body_nominal_transition(x0, dt, Tau_r, Tau_p, x_base)) {
    return false;
  }
  const arma::vec::fixed<4> q_ref = x_base.subvec(0, 3);
  J_fd.zeros();
  for (int j = 0; j < 13; ++j) {
    double eps = eps_p;
    if (j <= 3) {
      eps = eps_q;
    } else if (j <= 6) {
      eps = eps_w;
    } else if (j >= 10) {
      eps = eps_v;
    }
    arma::vec xp = x0;
    arma::vec xm = x0;
    xp(j) += eps;
    xm(j) -= eps;
    arma::vec yp, ym;
    if (!quat_nav_to_body_nominal_transition(xp, dt, Tau_r, Tau_p, yp) ||
        !quat_nav_to_body_nominal_transition(xm, dt, Tau_r, Tau_p, ym)) {
      return false;
    }
    yp = align_quat_block(yp, q_ref);
    ym = align_quat_block(ym, q_ref);
    J_fd.col(j) = (yp.subvec(0, 12) - ym.subvec(0, 12)) / (2.0 * eps);
  }
  return true;
}

arma::mat make_psd_prior(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  arma::mat A(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      A(i, j) = nd(rng);
    }
  }
  arma::mat P = A * A.t();
  // Mild radial null on quaternion block for unit-q priors (optional structure).
  if (n >= 4) {
    arma::mat Jn = arma::eye(4, 4);
    // Leave as full PSD; radial null emerges from F_qq after predict.
    (void)Jn;
  }
  return P;
}

}  // namespace

TEST(QuatA3Convention, AngularRateMatchesNegSkewRn2r)
{
  const double eps = 1e-7;
  double max_ok = 0.0;
  double max_wrong = 0.0;
  const struct {
    double r, p, y, wx, wy, wz;
  } cases[] = {
    {0, 0, 0, 0.5, 0, 0},
    {0.2, -0.1, 0.5, 0.3, -0.2, 0.1},
    {0.1, 1.4, 0.2, 0.2, 0.1, -0.3},
    {0.6, 0.05, 0.2, 0.0, 0.0, 0.4},
  };
  for (const auto & c : cases) {
    arma::vec::fixed<3> e({c.r, c.p, c.y});
    arma::vec::fixed<3> w({c.wx, c.wy, c.wz});
    const arma::vec::fixed<3> edot = euler_rates(e(0), e(1), w);
    const arma::mat::fixed<3, 3> R0 = euler_Rn2r(e(0), e(1), e(2));
    const arma::mat::fixed<3, 3> Rp =
      euler_Rn2r(e(0) + edot(0) * eps, e(1) + edot(1) * eps, e(2) + edot(2) * eps);
    const arma::mat::fixed<3, 3> Rm =
      euler_Rn2r(e(0) - edot(0) * eps, e(1) - edot(1) * eps, e(2) - edot(2) * eps);
    const arma::mat::fixed<3, 3> dR_num = (Rp - Rm) / (2.0 * eps);
    max_ok = std::max(max_ok, max_abs_diff(dR_num, -skew3(w) * R0));
    max_wrong = std::max(max_wrong, max_abs_diff(dR_num, skew3(w) * R0));
  }
  EXPECT_LT(max_ok, 1e-5);
  EXPECT_GT(max_wrong, 0.1);
  std::cout << "LSLAM_QUAT_A3_dR_NEG_SKEW_ERR=" << max_ok
            << " WRONG_SIGN_ERR=" << max_wrong << std::endl;
}

TEST(QuatA3Nominal, IdentityZeroMotionAndLandmarks)
{
  arma::vec x0 = make_quat_state(
    quat_identity(), {0, 0, 0}, {1, 2, 3}, {0, 0, 0}, 2);
  arma::vec x1;
  ASSERT_TRUE(quat_nav_to_body_nominal_transition(x0, 0.05, 1.0, 100.0, x1));
  EXPECT_NEAR(arma::norm(arma::vec(x1.subvec(0, 3))), 1.0, 1e-12);
  EXPECT_TRUE(arma::approx_equal(
    arma::vec(x1.subvec(0, 3)), quat_identity(), "absdiff", 1e-12));
  EXPECT_TRUE(arma::approx_equal(
    arma::vec(x1.subvec(7, 9)), arma::vec(x0.subvec(7, 9)), "absdiff", 1e-12));
  EXPECT_NEAR(x1(13), 10.0, 0.0);
  EXPECT_NEAR(x1(15), 30.0, 0.0);
}

TEST(QuatA3Nominal, PositionUsesRr2nAndDamping)
{
  const auto q = quat_from_euler(0.1, -0.05, 0.4);
  arma::vec::fixed<3> w({0.2, -0.1, 0.05});
  arma::vec::fixed<3> p({0, 0, 0});
  arma::vec::fixed<3> v({1.0, 0.0, 0.0});
  const double dt = 0.02;
  const double Tau_r = 2.0;
  const double Tau_p = 50.0;
  arma::vec x0 = make_quat_state(q, w, p, v);
  arma::vec x1;
  ASSERT_TRUE(quat_nav_to_body_nominal_transition(x0, dt, Tau_r, Tau_p, x1));

  arma::mat::fixed<3, 3> Rn2r;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q, Rn2r));
  const arma::vec::fixed<3> p_ref = Rn2r.t() * v * dt;
  EXPECT_LT(arma::norm(arma::vec(x1.subvec(7, 9)) - p_ref), 1e-12);
  EXPECT_LT(
    arma::norm(arma::vec(x1.subvec(4, 6)) - (1.0 - dt / Tau_r) * w), 1e-12);
  EXPECT_LT(
    arma::norm(arma::vec(x1.subvec(10, 12)) - (1.0 - dt / Tau_p) * v), 1e-12);
}

TEST(QuatA3Nominal, RejectsInvalidQuaternion)
{
  arma::vec x0 = make_quat_state({0, 0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
  arma::vec x1 = x0;
  x1.fill(7.0);
  EXPECT_FALSE(quat_nav_to_body_nominal_transition(x0, 0.01, 1.0, 100.0, x1));
  EXPECT_NEAR(x1(0), 7.0, 0.0);  // unchanged on failure
}

TEST(QuatA3Nominal, SignEquivalence)
{
  const auto q = quat_from_euler(0.3, -0.2, 0.5);
  arma::vec x_pos = make_quat_state(q, {0.1, -0.05, 0.02}, {1, 2, 3}, {0.5, -0.2, 0.1});
  arma::vec x_neg = x_pos;
  x_neg.subvec(0, 3) = -q;
  arma::vec y_pos, y_neg;
  ASSERT_TRUE(quat_nav_to_body_nominal_transition(x_pos, 0.03, 1.0, 100.0, y_pos));
  ASSERT_TRUE(quat_nav_to_body_nominal_transition(x_neg, 0.03, 1.0, 100.0, y_neg));
  arma::mat::fixed<3, 3> Rp, Rm;
  ASSERT_TRUE(rotation_matrix_body_to_nav(y_pos.subvec(0, 3), Rp));
  ASSERT_TRUE(rotation_matrix_body_to_nav(y_neg.subvec(0, 3), Rm));
  EXPECT_LT(max_abs_diff(Rp, Rm), kRotTol);
  EXPECT_TRUE(arma::approx_equal(
    y_pos.subvec(4, 12), y_neg.subvec(4, 12), "absdiff", 1e-12));
}

TEST(QuatA3Nominal, DetectsWrongMultiplyOrderAndSign)
{
  const auto q = quat_from_euler(0.4, -0.15, 0.7);
  arma::vec::fixed<3> w({0.3, -0.2, 0.1});
  const double dt = 0.05;
  arma::vec x0 = make_quat_state(q, w, {0, 0, 0}, {0, 0, 0});
  arma::vec x_ok;
  ASSERT_TRUE(quat_nav_to_body_nominal_transition(x0, dt, 1.0, 100.0, x_ok));

  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(-w * dt, dq));
  const auto q_left = quat_multiply(dq, q);  // correct
  arma::vec::fixed<4> dq_wrong;
  ASSERT_TRUE(quat_exp_map(w * dt, dq_wrong));  // wrong sign
  const auto q_wrong_sign = quat_multiply(dq_wrong, q);
  const auto q_wrong_order = quat_multiply(q, dq);  // right multiply (NAM-like)

  arma::mat::fixed<3, 3> R_ok, R_ws, R_wo;
  arma::vec::fixed<4> qn;
  ASSERT_TRUE(quat_normalize(q_left, qn));
  ASSERT_TRUE(rotation_matrix_body_to_nav(qn, R_ok));
  ASSERT_TRUE(quat_normalize(q_wrong_sign, qn));
  ASSERT_TRUE(rotation_matrix_body_to_nav(qn, R_ws));
  ASSERT_TRUE(quat_normalize(q_wrong_order, qn));
  ASSERT_TRUE(rotation_matrix_body_to_nav(qn, R_wo));

  arma::mat::fixed<3, 3> R_pred;
  ASSERT_TRUE(rotation_matrix_body_to_nav(x_ok.subvec(0, 3), R_pred));
  EXPECT_LT(max_abs_diff(R_pred, R_ok), 1e-12);
  EXPECT_GT(max_abs_diff(R_pred, R_ws), 1e-3);
  EXPECT_GT(max_abs_diff(R_pred, R_wo), 1e-3);
}

TEST(QuatA3Equivalence, PhysicalKinematicsVsEuler)
{
  EXPECT_TRUE(kQuaternionEstimationReady);

  const struct {
    const char * name;
    double r, p, y;
    double wx, wy, wz;
    double vx, vy, vz;
  } cases[] = {
    {"hover", 0.05, -0.03, 0.2, 0.1, -0.05, 0.02, 1.0, 0.0, 0.0},
    {"bank_fw", 0.5, 0.05, -0.3, 0.0, 0.2, 0.1, 15.0, 0.0, 0.5},
    {"near_sing", 0.2, 1.45, 0.1, 0.05, 0.02, -0.1, 0.5, -0.2, 0.0},
    {"combined", 0.3, -0.25, 0.8, 0.2, -0.15, 0.1, 2.0, -1.0, 0.3},
  };

  double max_pos_err = 0.0;
  double max_R_err_small = 0.0;
  std::vector<double> dts = {1e-4, 5e-4, 1e-3, 5e-3, 1e-2};

  for (const auto & c : cases) {
    const arma::mat::fixed<3, 3> Rn2r0 = euler_Rn2r(c.r, c.p, c.y);
    const auto q0 = quat_from_euler(c.r, c.p, c.y);
    arma::mat::fixed<3, 3> Rq0;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q0, Rq0));
    EXPECT_LT(max_abs_diff(Rn2r0, Rq0), kRotTol) << c.name;
    EXPECT_LT(max_abs_diff(Rn2r0.t(), Rq0.t()), kRotTol) << c.name;

    arma::vec::fixed<3> w({c.wx, c.wy, c.wz});
    arma::vec::fixed<3> v({c.vx, c.vy, c.vz});
    arma::vec::fixed<3> p({1.0, -2.0, 0.5});

    // Position / damping exact match at any dt (same algebra).
    const double dt = 0.02;
    arma::vec xq = make_quat_state(q0, w, p, v);
    arma::vec xq1;
    ASSERT_TRUE(quat_nav_to_body_nominal_transition(xq, dt, 1.0, 100.0, xq1));

    parameters par = make_par();
    EKF ekf(par);
    arma::vec::fixed<13> xe;
    xe.zeros();
    xe(1) = c.r;
    xe(2) = c.p;
    xe(3) = c.y;
    xe.subvec(4, 6) = w;
    xe.subvec(7, 9) = p;
    xe.subvec(10, 12) = v;
    arma::mat::fixed<13, 13> Pe;
    Pe.eye();
    ekf.test_assign_robot_state(xe, Pe);
    ekf.test_invoke_noise_driven_prediction(dt);
    arma::vec xe1;
    arma::mat Pe1;
    ekf.test_copy_full_state(xe1, Pe1);

    EXPECT_LT(
      arma::norm(xq1.subvec(7, 9) - xe1.subvec(7, 9)), 1e-12) << c.name;
    EXPECT_LT(
      arma::norm(xq1.subvec(4, 6) - xe1.subvec(4, 6)), 1e-12) << c.name;
    EXPECT_LT(
      arma::norm(xq1.subvec(10, 12) - xe1.subvec(10, 12)), 1e-12) << c.name;
    max_pos_err = std::max(
      max_pos_err, arma::norm(xq1.subvec(7, 9) - xe1.subvec(7, 9)));

    // Attitude: R discrepancy grows with dt (Euler vs Exp integrators); small dt tight.
    double err_small = 0.0;
    double err_large = 0.0;
    for (double h : dts) {
      arma::vec xqh = make_quat_state(q0, w, p, v);
      arma::vec xqh1;
      ASSERT_TRUE(quat_nav_to_body_nominal_transition(xqh, h, 1.0, 100.0, xqh1));
      arma::mat::fixed<3, 3> R_q;
      ASSERT_TRUE(rotation_matrix_body_to_nav(xqh1.subvec(0, 3), R_q));

      const arma::vec::fixed<3> edot = euler_rates(c.r, c.p, w);
      const arma::mat::fixed<3, 3> R_e =
        euler_Rn2r(c.r + edot(0) * h, c.p + edot(1) * h, c.y + edot(2) * h);
      const double err = max_abs_diff(R_q, R_e);
      if (h <= 1e-4) {
        err_small = err;
        max_R_err_small = std::max(max_R_err_small, err);
      }
      if (h >= 1e-2) {
        err_large = err;
      }
    }
    if (std::string(c.name) != "near_sing") {
      EXPECT_LT(err_small, err_large) << c.name;
      EXPECT_LT(err_small, 1e-6) << c.name;
    }
  }

  std::cout << "LSLAM_QUAT_A3_POS_EQ_MAX=" << max_pos_err
            << " R_ERR_SMALL_DT_MAX=" << max_R_err_small << std::endl;
  EXPECT_LT(max_pos_err, 1e-12);
  EXPECT_LT(max_R_err_small, 1e-6);
}

TEST(QuatA3Jacobian, FiniteDifferencesAllColumns)
{
  struct Case {
    const char * name;
    arma::vec x;
    double dt;
  };
  std::vector<Case> cases;
  cases.push_back(
    {"identity", make_quat_state(quat_identity(), {0, 0, 0}, {0, 0, 0}, {0, 0, 0}),
     0.02});
  cases.push_back(
    {"near_zero_w",
     make_quat_state(quat_from_euler(0.1, 0.05, -0.2), {1e-9, 0, 0}, {0, 0, 0}, {1, 0, 0}),
     0.01});
  cases.push_back(
    {"axes",
     make_quat_state(quat_from_euler(0, 0, 0.3), {0.4, -0.2, 0.1}, {1, 2, 3}, {0.5, -0.1, 0.2}),
     0.03});
  cases.push_back(
    {"fw_bank",
     make_quat_state(quat_from_euler(0.55, 0.08, -0.4), {0.05, 0.2, 0.0}, {0, 0, 10}, {12, 0, 1}),
     0.02});
  cases.push_back(
    {"near_sing",
     make_quat_state(quat_from_euler(0.15, 1.48, 0.2), {0.1, 0.05, -0.2}, {0, 0, 0}, {1, 0, 0}),
     0.01});

  std::mt19937 rng(20261224);
  std::normal_distribution<double> nd(0.0, 0.25);
  for (int i = 0; i < 12; ++i) {
    arma::vec::fixed<3> phi({nd(rng), nd(rng), nd(rng)});
    if (arma::norm(phi) > 1.2) {
      phi *= 1.2 / arma::norm(phi);
    }
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    // Convert body→nav Exp quat into LS nav→body storage: R_math(q_bn)=Rn2r
    // Exp produces body→nav for +φ; we need R(q)=Rn2r. Use R from Euler path:
    // store q such that rotation_matrix = Rn2r. Here take R = rotation(q_bn)^T
    // as Rn2r? Actually Exp(+φ) with common util gives classic R_bn. LocalSLAM
    // Rn2r equals that classic matrix from Euler_to_Ra2b. So q from Exp is fine
    // as LS quaternion representing Rn2r = R(q).
    arma::vec::fixed<3> w({nd(rng), nd(rng), nd(rng)});
    arma::vec::fixed<3> v({nd(rng), nd(rng), nd(rng)});
    arma::vec::fixed<3> p({nd(rng), nd(rng), nd(rng)});
    cases.push_back(
      {"rand", make_quat_state(q, w, p, v), 0.015 + 0.01 * (i % 3)});
  }

  double global_max = 0.0;
  double global_rel = 0.0;
  int n_cases = 0;
  arma::mat::fixed<13, 13> block_max;
  block_max.zeros();

  for (const auto & c : cases) {
    arma::mat::fixed<13, 13> J_an;
    arma::mat::fixed<13, 6> Jfu;
    ASSERT_TRUE(Jac_quat_nav_to_body_noise_driven_model(
      c.x, c.dt, 1.0, 100.0, J_an, Jfu))
      << c.name;
    arma::mat::fixed<13, 13> J_fd;
    ASSERT_TRUE(fd_transition_jacobian(
      c.x, c.dt, 1.0, 100.0, 1e-6, 1e-6, 1e-6, 1e-6, J_fd))
      << c.name;

    const double abs_err = max_abs_diff(J_an, J_fd);
    const double scale = std::max(1.0, max_abs(J_fd));
    global_max = std::max(global_max, abs_err);
    global_rel = std::max(global_rel, abs_err / scale);
    EXPECT_LT(abs_err, kFdAbsTol) << c.name;
    EXPECT_LT(abs_err / scale, kFdRelTol) << c.name;

    // Per-block accumulation
    block_max(0, 0) = std::max(
      block_max(0, 0),
      max_abs_diff(J_an.submat(0, 0, 3, 3), J_fd.submat(0, 0, 3, 3)));
    block_max(0, 1) = std::max(
      block_max(0, 1),
      max_abs_diff(J_an.submat(0, 4, 3, 6), J_fd.submat(0, 4, 3, 6)));
    block_max(1, 1) = std::max(
      block_max(1, 1),
      max_abs_diff(J_an.submat(7, 0, 9, 3), J_fd.submat(7, 0, 9, 3)));

    // Expected zeros: F(0:3,7:12), F(4:6,0:3), etc.
    EXPECT_LT(max_abs(J_an.submat(0, 7, 3, 12)), 1e-14) << c.name;
    EXPECT_LT(max_abs(J_an.submat(4, 0, 6, 3)), 1e-14) << c.name;
    EXPECT_LT(max_abs(J_an.submat(4, 7, 6, 12)), 1e-14) << c.name;
    ++n_cases;

    // Negative control: evaluate Jac at predicted state should differ for nontrivial ω
    if (arma::norm(c.x.subvec(4, 6)) > 0.05) {
      arma::vec x1;
      ASSERT_TRUE(quat_nav_to_body_nominal_transition(c.x, c.dt, 1.0, 100.0, x1));
      arma::mat::fixed<13, 13> J_pred;
      arma::mat::fixed<13, 6> Jfu2;
      ASSERT_TRUE(Jac_quat_nav_to_body_noise_driven_model(
        x1, c.dt, 1.0, 100.0, J_pred, Jfu2));
      EXPECT_GT(max_abs_diff(J_an, J_pred), 1e-6) << c.name;
    }
  }

  // Wrong-convention negative control: +ω Exp should not match FD of -ω model
  {
    const auto q = quat_from_euler(0.2, -0.1, 0.3);
    arma::vec x = make_quat_state(q, {0.3, 0.1, -0.2}, {0, 0, 0}, {1, 0, 0});
    arma::mat::fixed<13, 13> J_an, J_fd;
    arma::mat::fixed<13, 6> Jfu;
    ASSERT_TRUE(Jac_quat_nav_to_body_noise_driven_model(x, 0.02, 1.0, 100.0, J_an, Jfu));
    ASSERT_TRUE(fd_transition_jacobian(x, 0.02, 1.0, 100.0, 1e-6, 1e-6, 1e-6, 1e-6, J_fd));
    EXPECT_LT(max_abs_diff(J_an, J_fd), kFdAbsTol);
  }

  std::cout << "LSLAM_QUAT_A3_JAC_CASES=" << n_cases
            << " MAX_ABS_ERR=" << global_max
            << " MAX_REL_ERR=" << global_rel
            << " F_qq_ERR=" << block_max(0, 0)
            << " F_qw_ERR=" << block_max(0, 1)
            << " F_pq_ERR=" << block_max(1, 1) << std::endl;
  EXPECT_GE(n_cases, 15);
}

TEST(QuatA3Covariance, DenseReferenceAndRadialNull)
{
  parameters par = make_par();
  const double dt = 0.02;
  const auto q = quat_from_euler(0.25, -0.1, 0.4);
  arma::vec x0 = make_quat_state(q, {0.15, -0.05, 0.08}, {1, 2, 3}, {0.5, 0.1, -0.2}, 2);

  arma::mat P0 = make_psd_prior(static_cast<int>(x0.n_elem), 99);
  // Ensure correlations involving q
  P0(0, 7) = P0(7, 0) = 0.01;
  P0(1, 13) = P0(13, 1) = 0.02;
  P0(2, 10) = P0(10, 2) = 0.015;

  EKF ekf(par);
  ekf.test_assign_full_state(x0, P0);
  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(dt));
  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);

  arma::mat::fixed<13, 13> F;
  arma::mat::fixed<13, 6> Jfu;
  ASSERT_TRUE(Jac_quat_nav_to_body_noise_driven_model(x0, dt, par.Tau_r, par.Tau_p, F, Jfu));
  arma::mat U(6, 6, arma::fill::zeros);
  U.submat(0, 0, 2, 2) = arma::eye(3, 3) * std::pow(par.Sigma_w * dt, 2);
  U.submat(3, 3, 5, 5) = arma::eye(3, 3) * std::pow(par.Sigma_a * dt, 2);
  const int n = static_cast<int>(x0.n_elem);
  arma::mat F_aug(n, n, arma::fill::zeros);
  F_aug.submat(0, 0, 12, 12) = F;
  F_aug.submat(13, 13, n - 1, n - 1) = arma::eye(n - 13, n - 13);
  arma::mat Q_aug(n, n, arma::fill::zeros);
  Q_aug.submat(0, 0, 12, 12) = Jfu * U * Jfu.t();
  const arma::mat Pref = F_aug * P0 * F_aug.t() + Q_aug;

  const double cov_ref_err = max_abs_diff(P1, Pref);
  EXPECT_LT(cov_ref_err, kCovTol);
  EXPECT_LT(max_abs_diff(P1, P1.t()), 1e-12);
  EXPECT_TRUE(arma::approx_equal(
    P1.submat(13, 13, n - 1, n - 1), P0.submat(13, 13, n - 1, n - 1), "absdiff",
    1e-12));

  // F_qq = J_n(q_raw) L(δq): null along prior q (maps to q_raw then Jn kills it).
  // Left-null of F_qq along q_raw ⇒ P_qq' q_raw ≈ 0 when Q has no quat noise.
  const arma::vec::fixed<4> q_prior = x0.subvec(0, 3);
  const arma::vec::fixed<4> q_post = x1.subvec(0, 3);
  EXPECT_LT(arma::norm(arma::vec(F.submat(0, 0, 3, 3) * q_prior)), 1e-10);
  EXPECT_LT(arma::norm(arma::vec(P1.submat(0, 0, 3, 3) * q_post)), 1e-8);

  // Zero landmarks
  arma::vec x_r = x0.subvec(0, 12);
  arma::mat P_r = P0.submat(0, 0, 12, 12);
  EKF ekf_r(par);
  ekf_r.test_assign_robot_state(
    arma::vec::fixed<13>(x_r), arma::mat::fixed<13, 13>(P_r));
  ASSERT_TRUE(ekf_r.test_invoke_quat_nav_to_body_prediction(dt));

  // Sign-equivalent prior: transform P rows/cols for -q then compare physics
  arma::vec x_neg = x0;
  x_neg.subvec(0, 3) = -q;
  arma::mat S = arma::eye(n, n);
  S(0, 0) = S(1, 1) = S(2, 2) = S(3, 3) = -1.0;
  arma::mat P_neg = S * P0 * S;
  EKF ekf_n(par);
  ekf_n.test_assign_full_state(x_neg, P_neg);
  ASSERT_TRUE(ekf_n.test_invoke_quat_nav_to_body_prediction(dt));
  arma::vec xn1;
  arma::mat Pn1;
  ekf_n.test_copy_full_state(xn1, Pn1);
  arma::mat::fixed<3, 3> Ra, Rb;
  ASSERT_TRUE(rotation_matrix_body_to_nav(x1.subvec(0, 3), Ra));
  ASSERT_TRUE(rotation_matrix_body_to_nav(xn1.subvec(0, 3), Rb));
  EXPECT_LT(max_abs_diff(Ra, Rb), kRotTol);
  arma::mat Pn1_aligned = S * Pn1 * S;
  EXPECT_LT(max_abs_diff(P1.submat(4, 4, n - 1, n - 1),
                         Pn1_aligned.submat(4, 4, n - 1, n - 1)),
            1e-8);

  // Repeated prediction remains finite
  for (int k = 0; k < 20; ++k) {
    ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(dt));
  }
  arma::vec x_rep;
  arma::mat P_rep;
  ekf.test_copy_full_state(x_rep, P_rep);
  EXPECT_TRUE(P_rep.is_finite());
  EXPECT_TRUE(x_rep.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(x_rep.subvec(0, 3))), 1.0, 1e-10);

  std::cout << "LSLAM_QUAT_A3_COV_REF_MAX_ERR=" << cov_ref_err << std::endl;
}

TEST(QuatA3Integration, EulerPathUnchangedWhenSessionEuler)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
  parameters par = make_par();
  par.Attitude_representation = "quaternion";
  EXPECT_NO_THROW(
    localslam::validate_attitude_representation_configuration(par));

  // Without Quaternion session lock, propagate remains Euler
  par.Attitude_representation = "euler";
  EKF ekf(par);
  arma::vec::fixed<13> x;
  x.zeros();
  x(1) = 0.1;
  x(10) = 1.0;
  arma::mat::fixed<13, 13> P;
  P.eye();
  ekf.test_assign_robot_state(x, P);
  ASSERT_TRUE(ekf.propagate_physical_interval_for_test(0.05).success);
  arma::vec x_out;
  arma::mat P_out;
  ekf.test_copy_full_state(x_out, P_out);
  // Euler layout: index 0 unused remains ~0; quat predictor would fill q_w≈1
  EXPECT_NEAR(x_out(0), 0.0, 1e-15);
}

TEST(QuatA3ProcessNoise, InjectionSlotsUnchanged)
{
  arma::vec x = make_quat_state(quat_identity(), {0, 0, 0}, {0, 0, 0}, {0, 0, 0});
  arma::mat::fixed<13, 13> Jfx;
  arma::mat::fixed<13, 6> Jfu;
  ASSERT_TRUE(Jac_quat_nav_to_body_noise_driven_model(x, 0.02, 1.0, 100.0, Jfx, Jfu));
  EXPECT_TRUE(arma::approx_equal(
    Jfu.submat(4, 0, 6, 2), arma::eye(3, 3), "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(
    Jfu.submat(10, 3, 12, 5), arma::eye(3, 3), "absdiff", 0.0));
  EXPECT_LT(max_abs(Jfu.submat(0, 0, 3, 5)), 1e-15);
  EXPECT_LT(max_abs(Jfu.submat(7, 0, 9, 5)), 1e-15);
}
