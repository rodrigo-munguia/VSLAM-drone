/**
 * LSLAM-TIME-B2 Gate A: noise-driven prediction over variable intervals.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf.hpp"
#include "parameters.hpp"
#include "timestamp.hpp"

namespace
{

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.02;
  par.Pred_meas_max_gap_s = 60.0;
  par.Mono_cam_frame_period = 0.0333;
  par.Max_freq_output = 100;
  par.Data_origin = "test";
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Tau_r = 0.5;
  par.Tau_p = 1.0e12;
  par.CL_Compute_Cp_from_start = false;
  return par;
}

arma::vec::fixed<13> nominal_state()
{
  arma::vec::fixed<13> x{};
  x.zeros();
  x(1) = 0.05;
  x(2) = -0.03;
  x(3) = 0.4;
  x(4) = 0.02;
  x(5) = -0.01;
  x(6) = 0.005;
  x(7) = 2.0;
  x(8) = -1.0;
  x(9) = 3.0;
  x(10) = 0.3;
  x(11) = -0.2;
  x(12) = 0.05;
  return x;
}

arma::mat::fixed<13, 13> nominal_cov()
{
  arma::vec::fixed<13> p_ini =
  {0, .01, .01, .01, .01, .01, .01, 1e-6, 1e-6, 1e-6, .0001, .0001, .0001};
  return arma::diagmat(p_ini);
}

bool is_symmetric_psd(const arma::mat::fixed<13, 13> & P)
{
  const arma::mat diff = P - P.t();
  if (arma::norm(diff, "inf") > 1e-9) {
    return false;
  }
  arma::vec eval = arma::eig_sym(P);
  return arma::min(eval) >= -1e-9;
}

}  // namespace

TEST(PredictionB2Math, ZeroDurationNoOp)
{
  parameters par = make_par();
  EKF ekf(par);
  ekf.test_assign_robot_state(nominal_state(), nominal_cov());
  arma::vec::fixed<13> x0;
  arma::mat::fixed<13, 13> P0;
  ekf.copy_robot_state_and_cov(x0, P0);
  const auto rpt = ekf.propagate_physical_interval_for_test(0.0);
  EXPECT_TRUE(rpt.success);
  EXPECT_NEAR(rpt.integrated_s, 0.0, 1e-15);
  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);
  EXPECT_NEAR(arma::norm(x1 - x0), 0.0, 1e-15);
  EXPECT_NEAR(arma::norm(P1 - P0), 0.0, 1e-15);
}

TEST(PredictionB2Math, ShortAndLongSingleStepFinite)
{
  parameters par = make_par();
  EKF ekf_short(par);
  EKF ekf_long(par);
  ekf_short.test_assign_robot_state(nominal_state(), nominal_cov());
  ekf_long.test_assign_robot_state(nominal_state(), nominal_cov());
  const auto r_s = ekf_short.propagate_physical_interval_for_test(0.01);
  const auto r_l = ekf_long.propagate_physical_interval_for_test(0.2);
  EXPECT_TRUE(r_s.success);
  EXPECT_TRUE(r_l.success);
  EXPECT_NEAR(r_s.unaccounted_s, 0.0, 1e-12);
  EXPECT_NEAR(r_l.unaccounted_s, 0.0, 1e-12);
  arma::mat::fixed<13, 13> P;
  arma::vec::fixed<13> x;
  ekf_long.copy_robot_state_and_cov(x, P);
  EXPECT_TRUE(is_symmetric_psd(P));
}

TEST(PredictionB2Math, SubstepsCoverFullInterval)
{
  constexpr double kTotal = 0.15;
  parameters par = make_par();
  par.Pred_dt_max = 0.04;
  EKF ekf_multi(par);
  EKF ekf_single(par);
  ekf_multi.test_assign_robot_state(nominal_state(), nominal_cov());
  ekf_single.test_assign_robot_state(nominal_state(), nominal_cov());

  const auto r_multi = ekf_multi.propagate_physical_interval_for_test(kTotal);
  const auto r_single = ekf_single.propagate_physical_interval_for_test(kTotal);
  EXPECT_TRUE(r_multi.success);
  EXPECT_TRUE(r_single.success);
  EXPECT_NEAR(r_multi.integrated_s, kTotal, 1e-10);
  EXPECT_GE(r_multi.substeps, 3);
  EXPECT_NEAR(r_multi.max_substep_s, par.Pred_dt_max, 1e-12);

  arma::vec::fixed<13> x_m;
  arma::mat::fixed<13, 13> P_m;
  arma::vec::fixed<13> x_s;
  arma::mat::fixed<13, 13> P_s;
  ekf_multi.copy_robot_state_and_cov(x_m, P_m);
  ekf_single.copy_robot_state_and_cov(x_s, P_s);
  EXPECT_TRUE(is_symmetric_psd(P_m));
  EXPECT_TRUE(is_symmetric_psd(P_s));
  // Discrete noise: covariance should grow; state need not differ for short intervals.
  EXPECT_GE(arma::trace(P_m), arma::trace(P_s));
}

TEST(PredictionB2Math, DifferentSubstepSizesIntegratedEqually)
{
  constexpr double kTotal = 0.12;
  parameters par_a = make_par();
  par_a.Pred_dt_max = 0.03;
  parameters par_b = make_par();
  par_b.Pred_dt_max = 0.06;
  EKF ekf_a(par_a);
  EKF ekf_b(par_b);
  ekf_a.test_assign_robot_state(nominal_state(), nominal_cov());
  ekf_b.test_assign_robot_state(nominal_state(), nominal_cov());
  const auto ra = ekf_a.propagate_physical_interval_for_test(kTotal);
  const auto rb = ekf_b.propagate_physical_interval_for_test(kTotal);
  EXPECT_TRUE(ra.success);
  EXPECT_TRUE(rb.success);
  EXPECT_NEAR(ra.integrated_s, kTotal, 1e-10);
  EXPECT_NEAR(rb.integrated_s, kTotal, 1e-10);
  EXPECT_GE(ra.substeps, rb.substeps);
}

TEST(PredictionB2Math, StationaryStateRemainsBounded)
{
  parameters par = make_par();
  EKF ekf(par);
  arma::vec::fixed<13> x0 = nominal_state();
  x0.zeros();
  ekf.test_assign_robot_state(x0, nominal_cov());
  const auto r = ekf.propagate_physical_interval_for_test(0.5);
  EXPECT_TRUE(r.success);
  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);
  for (arma::uword i = 0; i < 13; ++i) {
    EXPECT_TRUE(std::isfinite(x1(i)));
  }
  EXPECT_TRUE(is_symmetric_psd(P1));
}