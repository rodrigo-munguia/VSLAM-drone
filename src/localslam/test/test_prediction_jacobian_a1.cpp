/**
 * LSLAM-OPT-A1: discrete prediction Jacobian FD verification and
 * augmented covariance reference comparison.
 */

#include <cmath>
#include <cstdio>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf.hpp"
#include "ekf_Jacobians.hpp"
#include "parameters.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"

namespace
{

constexpr double kFdAbsTol = 5e-6;
constexpr double kCovAbsTol = 1e-9;
constexpr double kStructTol = 1e-12;

parameters make_par(double tau_r = 0.5, double tau_p = 1.0e12)
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 1.0;
  par.Pred_meas_max_gap_s = 60.0;
  par.Mono_cam_frame_period = 0.0333;
  par.Max_freq_output = 100;
  par.Data_origin = "test";
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Tau_r = tau_r;
  par.Tau_p = tau_p;
  par.CL_Compute_Cp_from_start = false;
  return par;
}

arma::vec::fixed<13> make_x(
  double phi, double th, double psi,
  double wx, double wy, double wz,
  double px, double py, double pz,
  double vx, double vy, double vz)
{
  arma::vec::fixed<13> x{};
  x.zeros();
  x(1) = phi; x(2) = th; x(3) = psi;
  x(4) = wx; x(5) = wy; x(6) = wz;
  x(7) = px; x(8) = py; x(9) = pz;
  x(10) = vx; x(11) = vy; x(12) = vz;
  return x;
}

/** Pre-fix (broken) Jacobian assembly for defect detection. */
void F_legacy_broken(
  const arma::vec::fixed<13> & x, double dt, double tau_r, double tau_p,
  arma::mat::fixed<13, 13> & J)
{
  const double kr = 1.0 / tau_r, kp = 1.0 / tau_p;
  const double phi = x(1), theta = x(2), psi = x(3);
  const double q = x(5), r = x(6);
  const double u = x(10), v = x(11), w = x(12);
  arma::mat::fixed<3, 3> R_b2e = {
    {1, std::sin(phi) * std::tan(theta), std::cos(phi) * std::tan(theta)},
    {0, std::cos(phi), -std::sin(phi)},
    {0, std::sin(phi) / std::cos(theta), std::cos(phi) / std::cos(theta)}};
  arma::mat::fixed<3, 3> dfe_de = {
    {q * std::cos(phi) * std::tan(theta) - r * std::sin(phi) * std::tan(theta),
     r * std::cos(phi) * (std::tan(theta) * std::tan(theta) + 1) +
       q * std::sin(phi) * (std::tan(theta) * std::tan(theta) + 1), 0},
    {-r * std::cos(phi) - q * std::sin(phi), 0, 0},
    {(q * std::cos(phi)) / std::cos(theta) - (r * std::sin(phi)) / std::cos(theta),
     (r * std::cos(phi) * std::sin(theta)) / (std::cos(theta) * std::cos(theta)) +
       (q * std::sin(phi) * std::sin(theta)) / (std::cos(theta) * std::cos(theta)), 0}};
  arma::mat::fixed<3, 3> dfp_de = {
    {v * (std::sin(phi) * std::sin(psi) + std::cos(phi) * std::cos(psi) * std::sin(theta)) +
       w * (std::cos(phi) * std::sin(psi) - std::cos(psi) * std::sin(phi) * std::sin(theta)),
     w * std::cos(phi) * std::cos(psi) * std::cos(theta) - u * std::cos(psi) * std::sin(theta) +
       v * std::cos(psi) * std::cos(theta) * std::sin(phi),
     w * (std::cos(psi) * std::sin(phi) - std::cos(phi) * std::sin(psi) * std::sin(theta)) -
       v * (std::cos(phi) * std::cos(psi) + std::sin(phi) * std::sin(psi) * std::sin(theta)) -
       u * std::cos(theta) * std::sin(psi)},
    {-v * (std::cos(psi) * std::sin(phi) - std::cos(phi) * std::sin(psi) * std::sin(theta)) -
       w * (std::cos(phi) * std::cos(psi) + std::sin(phi) * std::sin(psi) * std::sin(theta)),
     w * std::cos(phi) * std::cos(theta) * std::sin(psi) - u * std::sin(psi) * std::sin(theta) +
       v * std::cos(theta) * std::sin(phi) * std::sin(psi),
     w * (std::sin(phi) * std::sin(psi) + std::cos(phi) * std::cos(psi) * std::sin(theta)) -
       v * (std::cos(phi) * std::sin(psi) - std::cos(psi) * std::sin(phi) * std::sin(theta)) +
       u * std::cos(psi) * std::cos(theta)},
    {v * std::cos(phi) * std::cos(theta) - w * std::cos(theta) * std::sin(phi),
     -u * std::cos(theta) - w * std::cos(phi) * std::sin(theta) -
       v * std::sin(phi) * std::sin(theta),
     0}};
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(phi, theta, psi, Ra2b);
  arma::mat Rn2r(Ra2b, 3, 3);
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  J.zeros();
  J(arma::span(1, 3), arma::span(1, 3)) = dfe_de;
  J(arma::span(1, 3), arma::span(4, 6)) = R_b2e;
  J(arma::span(4, 6), arma::span(4, 6)) = arma::eye(3, 3) * (1.0 - kr * dt);
  J(arma::span(7, 9), arma::span(1, 3)) = dfp_de;
  J(arma::span(7, 9), arma::span(10, 12)) = Rr2n;
  J(arma::span(10, 12), arma::span(10, 12)) = arma::eye(3, 3) * (1.0 - kp * dt);
}

double eps_for(int j)
{
  if (j <= 6) {return 1e-7;}
  return 1e-6;
}

arma::mat::fixed<13, 13> fd_production(
  EKF & ekf, const arma::vec::fixed<13> & x0, double dt, double scale = 1.0)
{
  arma::mat::fixed<13, 13> P0 = arma::eye(13, 13) * 1e-12;
  arma::mat::fixed<13, 13> F;
  F.zeros();
  for (int j = 1; j <= 12; ++j) {
    const double eps = eps_for(j) * scale;
    arma::vec::fixed<13> xp = x0; xp(j) += eps;
    arma::vec::fixed<13> xm = x0; xm(j) -= eps;
    arma::vec::fixed<13> yp, ym;
    arma::mat::fixed<13, 13> Pp, Pm;
    ekf.test_assign_robot_state(xp, P0);
    ekf.test_invoke_noise_driven_prediction(dt);
    ekf.copy_robot_state_and_cov(yp, Pp);
    ekf.test_assign_robot_state(xm, P0);
    ekf.test_invoke_noise_driven_prediction(dt);
    ekf.copy_robot_state_and_cov(ym, Pm);
    F.col(j) = (yp - ym) / (2.0 * eps);
  }
  return F;
}

arma::mat::fixed<13, 13> production_jac(
  const arma::vec::fixed<13> & x0, double dt, double tau_r, double tau_p)
{
  arma::mat::fixed<13, 13> J;
  arma::mat::fixed<13, 6> Ju;
  arma::vec xv = arma::conv_to<arma::vec>::from(x0);
  Jac_euler_noise_driven_model(xv, dt, tau_r, tau_p, J, Ju);
  return J;
}

arma::mat make_psd(int n, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) {
      A(i, j) = N(rng);
    }
  }
  arma::mat P = A * A.t();
  P.diag() += 1e-3;
  return 0.5 * (P + P.t());
}

bool is_sym_psd(const arma::mat & P, double tol = 1e-9)
{
  if (arma::norm(P - P.t(), "inf") > tol) {
    return false;
  }
  arma::vec ev;
  if (!arma::eig_sym(ev, P)) {
    return false;
  }
  return arma::min(ev) >= -tol;
}

}  // namespace

TEST(PredictionJacobianA1, FdMatchesProductionAcrossCases)
{
  const double tau_r = 0.5;
  std::vector<std::pair<std::string, arma::vec::fixed<13>>> states = {
    {"stationary", make_x(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)},
    {"v_only", make_x(0.05, -0.03, 0.4, 0, 0, 0, 2, -1, 3, 0.3, -0.2, 0.05)},
    {"w_only", make_x(0.05, -0.03, 0.4, 0.2, -0.1, 0.05, 2, -1, 3, 0, 0, 0)},
    {"combined", make_x(0.05, -0.03, 0.4, 0.02, -0.01, 0.005, 2, -1, 3, 0.3, -0.2, 0.05)},
    {"large_att", make_x(0.4, -0.35, 1.2, 0.1, -0.05, 0.2, 1, 2, 5, 1.0, -0.5, 0.2)},
    {"fw_like", make_x(0.02, 0.08, 0.3, 0.0, 0.05, 0.1, 10, 20, 50, 15.0, 0.0, 0.5)},
    {"mc_like", make_x(0.1, -0.05, -0.7, 0.3, -0.2, 0.4, 1, -2, 4, 0.5, -0.3, 0.8)},
  };
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> U(-0.5, 0.5);
  for (int i = 0; i < 8; ++i) {
    states.push_back({
        "rand" + std::to_string(i),
        make_x(0.5 * U(rng), 0.4 * U(rng), 3.0 * U(rng),
               0.5 * U(rng), 0.5 * U(rng), 0.5 * U(rng),
               5 * U(rng), 5 * U(rng), 3 + 2 * U(rng),
               U(rng), U(rng), U(rng))});
  }

  double worst = 0.0;
  int n = 0;
  for (const auto & st : states) {
    for (double dt : {1e-3, 0.02, 0.05}) {
      for (double tau_p : {1.0e12, 1.0}) {
        parameters par = make_par(tau_r, tau_p);
        EKF ekf(par);
        const auto F_fd = fd_production(ekf, st.second, dt);
        const auto J = production_jac(st.second, dt, tau_r, tau_p);
        const double err = arma::abs(F_fd - J).max();
        worst = std::max(worst, err);
        ++n;
        EXPECT_LT(err, kFdAbsTol) << st.first << " dt=" << dt << " tau_p=" << tau_p;
        // Unused index stays zero.
        EXPECT_NEAR(arma::norm(J.row(0), "inf"), 0.0, kStructTol);
        EXPECT_NEAR(arma::norm(J.col(0), "inf"), 0.0, kStructTol);
      }
    }
  }
  EXPECT_GT(n, 50);
  EXPECT_LT(worst, kFdAbsTol);
  RecordProperty("fd_cases", n);
  {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6e", worst);
    RecordProperty("fd_worst_abs", buf);
    std::cout << "LSLAM-OPT-A1 FD cases=" << n
              << " worst_abs=" << buf << " tol=" << kFdAbsTol << "\n";
  }
}

TEST(PredictionJacobianA1, FdStepSensitivity)
{
  parameters par = make_par();
  EKF ekf(par);
  const auto x0 = make_x(0.05, -0.03, 0.4, 0.02, -0.01, 0.005, 2, -1, 3, 0.3, -0.2, 0.05);
  const auto J = production_jac(x0, 0.02, par.Tau_r, par.Tau_p);
  for (double s : {0.1, 1.0, 10.0}) {
    const auto F_fd = fd_production(ekf, x0, 0.02, s);
    EXPECT_LT(arma::abs(F_fd - J).max(), kFdAbsTol) << "scale=" << s;
  }
}

TEST(PredictionJacobianA1, LegacyBrokenJacobianDetectedByFd)
{
  parameters par = make_par();
  EKF ekf(par);
  const auto x0 = make_x(0.05, -0.03, 0.4, 0.02, -0.01, 0.005, 2, -1, 3, 0.3, -0.2, 0.05);
  const double dt = 0.02;
  const auto F_fd = fd_production(ekf, x0, dt);

  arma::mat::fixed<13, 13> J_broken_prior, J_broken_pred;
  F_legacy_broken(x0, dt, par.Tau_r, par.Tau_p, J_broken_prior);
  // Current call-site pattern before the fix: evaluate after nominal step.
  ekf.test_assign_robot_state(x0, arma::eye(13, 13) * 1e-12);
  ekf.test_invoke_noise_driven_prediction(dt);
  arma::vec::fixed<13> x_pred;
  arma::mat::fixed<13, 13> P_pred;
  ekf.copy_robot_state_and_cov(x_pred, P_pred);
  F_legacy_broken(x_pred, dt, par.Tau_r, par.Tau_p, J_broken_pred);

  EXPECT_GT(arma::abs(F_fd - J_broken_prior).max(), 0.1);
  EXPECT_GT(arma::abs(F_fd - J_broken_pred).max(), 0.1);
  // Production Jac agrees with FD.
  EXPECT_LT(arma::abs(F_fd - production_jac(x0, dt, par.Tau_r, par.Tau_p)).max(), kFdAbsTol);
}

TEST(PredictionJacobianA1, ZeroDtIdentityLimit)
{
  const auto x0 = make_x(0.1, -0.05, 0.2, 0.3, -0.1, 0.05, 1, 2, 3, 0.4, -0.2, 0.1);
  const auto J = production_jac(x0, 0.0, 0.5, 1.0);
  arma::mat::fixed<13, 13> I;
  I.zeros();
  I(arma::span(1, 12), arma::span(1, 12)) = arma::eye(12, 12);
  EXPECT_NEAR(arma::abs(J - I).max(), 0.0, kStructTol);
}

TEST(PredictionJacobianA1, NominalStateUnchangedByJacFix)
{
  // Same prior ⇒ same mean trajectory (covariance will differ).
  parameters par = make_par();
  EKF ekf(par);
  const auto x0 = make_x(0.05, -0.03, 0.4, 0.02, -0.01, 0.005, 2, -1, 3, 0.3, -0.2, 0.05);
  ekf.test_assign_robot_state(x0, arma::eye(13, 13) * 1e-4);
  ekf.test_invoke_noise_driven_prediction(0.02);
  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);

  // Independent discrete step
  const double kr = 1.0 / par.Tau_r, kp = 1.0 / par.Tau_p, dt = 0.02;
  const double phi = x0(1), theta = x0(2), psi = x0(3);
  arma::mat::fixed<3, 3> R_b2e = {
    {1, std::sin(phi) * std::tan(theta), std::cos(phi) * std::tan(theta)},
    {0, std::cos(phi), -std::sin(phi)},
    {0, std::sin(phi) / std::cos(theta), std::cos(phi) / std::cos(theta)}};
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(phi, theta, psi, Ra2b);
  arma::mat Rn2r(Ra2b, 3, 3);
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::vec::fixed<13> xref = x0;
  xref.subvec(1, 3) += (R_b2e * x0.subvec(4, 6)) * dt;
  xref.subvec(4, 6) += (-kr * x0.subvec(4, 6)) * dt;
  xref.subvec(7, 9) += Rr2n * x0.subvec(10, 12) * dt;
  xref.subvec(10, 12) += (-kp * x0.subvec(10, 12)) * dt;
  EXPECT_NEAR(arma::norm(x1 - xref, "inf"), 0.0, 1e-14);
}

TEST(PredictionJacobianA1, AugmentedCovarianceMatchesDenseReference)
{
  std::mt19937 rng(123);
  for (int n_lm : {0, 1, 3}) {
    const int n = 13 + 3 * n_lm;
    parameters par = make_par(0.5, 1.0);
    EKF ekf(par);
    arma::vec x0(n, arma::fill::zeros);
    x0.subvec(0, 12) = make_x(0.05, -0.03, 0.4, 0.1, -0.05, 0.02, 1, -2, 3, 0.4, -0.2, 0.1);
    for (int i = 0; i < n_lm; ++i) {
      x0(13 + 3 * i) = 10.0 + i;
      x0(13 + 3 * i + 1) = -5.0 + i;
      x0(13 + 3 * i + 2) = 2.0;
    }
    arma::mat P0 = make_psd(n, rng);
    // Ensure nonzero vehicle–landmark cross terms when landmarks exist.
    if (n_lm > 0) {
      P0(arma::span(1, 12), arma::span(13, n - 1)).fill(0.01);
      P0(arma::span(13, n - 1), arma::span(1, 12)) =
        P0(arma::span(1, 12), arma::span(13, n - 1)).t();
      P0 = 0.5 * (P0 + P0.t());
      P0.diag() += 1e-3;
    }

    const double dt = 0.02;
    ekf.test_assign_full_state(x0, P0);
    ekf.test_invoke_noise_driven_prediction(dt);
    arma::vec x1;
    arma::mat P1;
    ekf.test_copy_full_state(x1, P1);

    const auto F = production_jac(
      arma::vec::fixed<13>(x0.subvec(0, 12)), dt, par.Tau_r, par.Tau_p);
    arma::mat F_aug = arma::eye(n, n);
    F_aug(arma::span(0, 12), arma::span(0, 12)) = F;

    arma::mat GQG = arma::zeros(n, n);
    const double qw = std::pow(par.Sigma_w * dt, 2);
    const double qa = std::pow(par.Sigma_a * dt, 2);
    GQG(arma::span(4, 6), arma::span(4, 6)) = arma::eye(3, 3) * qw;
    GQG(arma::span(10, 12), arma::span(10, 12)) = arma::eye(3, 3) * qa;

    arma::mat P_ref = F_aug * P0 * F_aug.t() + GQG;
    EXPECT_NEAR(arma::abs(P1 - P_ref).max(), 0.0, kCovAbsTol) << "n_lm=" << n_lm;
    EXPECT_TRUE(is_sym_psd(P1));
    if (n_lm > 0) {
      EXPECT_NEAR(
        arma::abs(P1(arma::span(13, n - 1), arma::span(13, n - 1)) -
                  P0(arma::span(13, n - 1), arma::span(13, n - 1))).max(),
        0.0, kCovAbsTol);
    }
  }
}

TEST(PredictionJacobianA1, RepeatedPropagationComposition)
{
  parameters par = make_par();
  par.Pred_dt_max = 0.01;
  EKF ekf_multi(par);
  const auto x0 = make_x(0.05, -0.03, 0.4, 0.02, -0.01, 0.005, 2, -1, 3, 0.3, -0.2, 0.05);
  arma::mat::fixed<13, 13> P0 = arma::eye(13, 13) * 1e-4;
  ekf_multi.test_assign_robot_state(x0, P0);
  const double T = 0.05;
  EXPECT_TRUE(ekf_multi.propagate_physical_interval_for_test(T).success);
  // Single-step with Pred_dt_max >= T
  parameters par_s = make_par();
  par_s.Pred_dt_max = 1.0;
  EKF ekf_one(par_s);
  ekf_one.test_assign_robot_state(x0, P0);
  EXPECT_TRUE(ekf_one.propagate_physical_interval_for_test(T).success);

  arma::vec::fixed<13> xm, xs;
  arma::mat::fixed<13, 13> Pm, Ps;
  ekf_multi.copy_robot_state_and_cov(xm, Pm);
  ekf_one.copy_robot_state_and_cov(xs, Ps);
  // Means from identical substep composition vs one step differ by O(dt^2) truncation
  // of the nonlinear model; both must remain finite and PSD.
  EXPECT_TRUE(is_sym_psd(Pm));
  EXPECT_TRUE(is_sym_psd(Ps));
  for (int i = 0; i < 13; ++i) {
    EXPECT_TRUE(std::isfinite(xm(i)));
    EXPECT_TRUE(std::isfinite(xs(i)));
  }
}
