/**
 * NAM-A2a.4b: NavigationFilter integrated state + covariance prediction.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "covariance_math.hpp"
#include "navigation_filter.hpp"
#include "navigation_jacobians.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::compute_acceleration_noise_covariance;
using nam::compute_navigation_noise_jacobian;
using nam::compute_navigation_process_covariance;
using nam::compute_navigation_transition_jacobian;
using nam::kNavStateDim;
using nam::kUnitQuatTol;
using nam::normalize_quaternion_state_covariance;
using nam::predict_navigation_state;
using nam::predict_navigation_state_with_acceleration;
using nam::quat_identity;
using nam::quat_normalize;
using nam::rotation_matrix_WB;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kFdAbsTol = 5e-7;
constexpr double kRadialTol = 1e-10;
constexpr double kSymTol = 1e-12;

double g_max_state_err = 0.0;
double g_max_cov_err = 0.0;
double g_max_fd_cov_err = 0.0;
double g_max_prior_ok = 0.0;
double g_max_prior_wrong = 0.0;
double g_max_q_norm = 0.0;
double g_max_radial = 0.0;
double g_max_cross_tang = 0.0;
double g_max_asym = 0.0;
double g_min_eig = 1e300;
double g_max_trans_cov = 0.0;
double g_max_substep = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<4> q4(double w, double x, double y, double z)
{
  return arma::vec::fixed<4>({w, x, y, z});
}

NavigationState make_state(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p,
  const arma::vec::fixed<3> & v)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(w);
  s.set_position_world(p);
  s.set_velocity_world(v);
  return s;
}

double max_abs_mat(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double max_abs_vec(const arma::vec & a, const arma::vec & b)
{
  return arma::abs(a - b).max();
}

double min_eig(const arma::mat & P)
{
  arma::vec e;
  arma::eig_sym(e, 0.5 * (P + P.t()));
  return e.min();
}

double cov_asymmetry(const arma::mat & P)
{
  return arma::abs(P - P.t()).max();
}

double quat_radial_var(const arma::vec & q, const arma::mat & P)
{
  return arma::as_scalar(q.t() * P.submat(0, 0, 3, 3) * q);
}

double quat_cross_tangent(const arma::vec & q, const arma::mat & P)
{
  return arma::norm(q.t() * P.submat(0, 4, 3, 12));
}

arma::mat make_correlated_psd(unsigned seed)
{
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(kNavStateDim, kNavStateDim) * 0.05;
  A(arma::span(0, 3), arma::span(4, 12)) *= 1.5;
  arma::mat P = A * A.t();
  return 0.5 * (P + P.t());
}

double attitude_error(const arma::vec::fixed<4> & a, const arma::vec::fixed<4> & b)
{
  arma::mat::fixed<3, 3> Ra, Rb;
  EXPECT_TRUE(rotation_matrix_WB(a, Ra));
  EXPECT_TRUE(rotation_matrix_WB(b, Rb));
  return arma::norm(Ra - Rb, "fro") / std::sqrt(2.0);
}

bool fd_F(
  const NavigationState & prior, double dt, const MotionModelConfig & cfg,
  arma::mat & F_out)
{
  F_out.set_size(kNavStateDim, kNavStateDim);
  F_out.zeros();
  auto eps_for = [](int j) {
    if (j < 4) {
      return 1e-8;
    }
    if (j < 7) {
      return 1e-7;
    }
    return 1e-6;
  };
  for (int j = 0; j < kNavStateDim; ++j) {
    const double eps = eps_for(j);
    NavigationState xp = prior;
    NavigationState xm = prior;
    xp.x(j) += eps;
    xm.x(j) -= eps;
    NavigationState fp, fm;
    if (!predict_navigation_state(xp, dt, cfg, fp) ||
        !predict_navigation_state(xm, dt, cfg, fm)) {
      return false;
    }
    F_out.col(j) = (fp.x - fm.x) / (2.0 * eps);
  }
  return true;
}

bool fd_G(
  const NavigationState & prior, double dt, const MotionModelConfig & cfg,
  arma::mat & G_out)
{
  G_out.set_size(kNavStateDim, 6);
  G_out.zeros();
  for (int j = 0; j < 6; ++j) {
    const double eps = (j < 3) ? 1e-6 : 1e-5;
    nam::AccelerationDisturbance np, nm;
    np.n(j) = eps;
    nm.n(j) = -eps;
    NavigationState fp, fm;
    if (!predict_navigation_state_with_acceleration(prior, np, dt, cfg, fp) ||
        !predict_navigation_state_with_acceleration(prior, nm, dt, cfg, fm)) {
      return false;
    }
    G_out.col(j) = (fp.x - fm.x) / (2.0 * eps);
  }
  return true;
}

void track_quat_metrics(const NavigationState & s, const arma::mat & P)
{
  g_max_q_norm = std::max(g_max_q_norm, std::abs(arma::norm(s.quaternion()) - 1.0));
  g_max_radial = std::max(g_max_radial, std::abs(quat_radial_var(s.quaternion(), P)));
  g_max_cross_tang =
    std::max(g_max_cross_tang, quat_cross_tangent(s.quaternion(), P));
  g_max_asym = std::max(g_max_asym, cov_asymmetry(P));
  g_min_eig = std::min(g_min_eig, min_eig(P));
}

}  // namespace

// ---------------------------------------------------------------------------
TEST(NamNavFilter, Initialization)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise{0.1, 0.2};
  NavigationFilter filt(motion, noise);
  EXPECT_FALSE(filt.is_initialized());

  arma::vec::fixed<4> q_nu = q4(2.0, -0.5, 1.0, 0.25);
  const auto st = make_state(q_nu, v3(0.1, 0, 0), v3(1, 2, 3), v3(0, 0, 1));
  arma::mat P = make_correlated_psd(42);

  // Dense normalization reference
  arma::vec x_ref = st.x;
  arma::mat P_ref = P;
  arma::mat::fixed<4, 4> Jq;
  ASSERT_TRUE(nam::quat_normalize_jacobian(q_nu, Jq));
  arma::mat Jf = arma::eye(kNavStateDim, kNavStateDim);
  Jf.submat(0, 0, 3, 3) = Jq;
  P_ref = Jf * P * Jf.t();
  arma::vec::fixed<4> q_unit;
  ASSERT_TRUE(quat_normalize(q_nu, q_unit));
  x_ref.subvec(0, 3) = q_unit;

  ASSERT_TRUE(filt.initialize(st, P));
  EXPECT_TRUE(filt.is_initialized());
  EXPECT_NEAR(arma::norm(filt.state().quaternion()), 1.0, kUnitQuatTol);
  EXPECT_LT(max_abs_mat(filt.covariance(), P_ref), 1e-12);
  EXPECT_NEAR(quat_radial_var(filt.state().quaternion(), filt.covariance()), 0.0,
    kRadialTol);

  // Zero covariance OK
  NavigationFilter f0(motion, noise);
  ASSERT_TRUE(f0.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    arma::zeros(kNavStateDim, kNavStateDim)));

  // Reject bad dim
  EXPECT_FALSE(filt.initialize(st, arma::eye(10, 10)));
  EXPECT_TRUE(filt.is_initialized());  // previous retained

  // Reject nonfinite
  arma::mat Pnan = P;
  Pnan(2, 2) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(filt.initialize(st, Pnan));

  // Reject near-zero quat
  auto bad_q = st;
  bad_q.set_quaternion(q4(0, 0, 0, 0));
  EXPECT_FALSE(filt.initialize(bad_q, P));

  // Reject asymmetric
  arma::mat Pasym = arma::eye(kNavStateDim, kNavStateDim);
  Pasym(0, 5) = 1.0;
  EXPECT_FALSE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), Pasym));

  // Reject indefinite
  arma::mat Pneg = -arma::eye(kNavStateDim, kNavStateDim);
  EXPECT_FALSE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)), Pneg));

  // Atomic reinit failure retains previous
  const auto saved_x = filt.state().x;
  const arma::mat saved_P = filt.covariance();
  EXPECT_FALSE(filt.initialize(bad_q, P));
  EXPECT_LT(max_abs_vec(filt.state().x, saved_x), 0.0 + 1e-15);
  EXPECT_LT(max_abs_mat(filt.covariance(), saved_P), 0.0 + 1e-15);
}

TEST(NamNavFilter, SingleStepReference)
{
  MotionModelConfig motion{0.3, 0.5};
  AccelerationNoiseConfig noise{0.2, 0.4};
  const double dt = 0.08;

  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.3, -0.4, 0.2), q));
  const auto prior =
    make_state(q, v3(0.4, -0.2, 0.3), v3(1.0, -0.5, 0.2), v3(0.2, 0.1, -0.15));
  const arma::mat P0 = make_correlated_psd(7);

  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat P_init = filt.covariance();

  ASSERT_TRUE(filt.predict(dt));

  // Independent reference from verified kernels at original prior
  NavigationState x_ref;
  ASSERT_TRUE(predict_navigation_state(x0, dt, motion, x_ref));
  arma::mat F, G, Qn;
  ASSERT_TRUE(compute_navigation_transition_jacobian(x0, dt, motion, F));
  ASSERT_TRUE(compute_navigation_noise_jacobian(x0, dt, motion, G));
  ASSERT_TRUE(compute_acceleration_noise_covariance(noise, Qn));
  arma::mat P_ref = F * P_init * F.t() + G * Qn * G.t();
  P_ref = 0.5 * (P_ref + P_ref.t());

  const double se = max_abs_vec(filt.state().x, x_ref.x);
  const double ce = max_abs_mat(filt.covariance(), P_ref);
  g_max_state_err = std::max(g_max_state_err, se);
  g_max_cov_err = std::max(g_max_cov_err, ce);
  EXPECT_LT(se, kAbsTol);
  EXPECT_LT(ce, kAbsTol);
  track_quat_metrics(filt.state(), filt.covariance());

  // Undamped configuration
  NavigationFilter fu({0, 0}, noise);
  ASSERT_TRUE(fu.initialize(prior, P0));
  const NavigationState x0u = fu.state();
  const arma::mat P0u = fu.covariance();
  ASSERT_TRUE(fu.predict(dt));
  NavigationState xru;
  ASSERT_TRUE(predict_navigation_state(x0u, dt, {0, 0}, xru));
  arma::mat Fu, Gu, Qnu;
  ASSERT_TRUE(compute_navigation_transition_jacobian(x0u, dt, {0, 0}, Fu));
  ASSERT_TRUE(compute_navigation_noise_jacobian(x0u, dt, {0, 0}, Gu));
  ASSERT_TRUE(compute_acceleration_noise_covariance(noise, Qnu));
  arma::mat Pru = Fu * P0u * Fu.t() + Gu * Qnu * Gu.t();
  Pru = 0.5 * (Pru + Pru.t());
  EXPECT_LT(max_abs_vec(fu.state().x, xru.x), kAbsTol);
  EXPECT_LT(max_abs_mat(fu.covariance(), Pru), kAbsTol);
}

TEST(NamNavFilter, FiniteDifferenceCovarianceReference)
{
  MotionModelConfig motion{0.2, 0.3};
  AccelerationNoiseConfig noise{0.15, 0.25};
  const double dt = 0.05;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, -0.2, 0.3, 0.4), q));
  const auto prior =
    make_state(q, v3(0.3, 0.1, -0.2), v3(0.5, 0, -0.5), v3(0.1, 0.2, 0));
  const arma::mat P0 = make_correlated_psd(11);

  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();
  ASSERT_TRUE(filt.predict(dt));

  arma::mat F_fd, G_fd, Qn;
  ASSERT_TRUE(fd_F(x0, dt, motion, F_fd));
  ASSERT_TRUE(fd_G(x0, dt, motion, G_fd));
  ASSERT_TRUE(compute_acceleration_noise_covariance(noise, Qn));
  arma::mat P_fd = F_fd * Pi * F_fd.t() + G_fd * Qn * G_fd.t();
  P_fd = 0.5 * (P_fd + P_fd.t());

  const double err = max_abs_mat(filt.covariance(), P_fd);
  g_max_fd_cov_err = std::max(g_max_fd_cov_err, err);
  EXPECT_LT(err, kFdAbsTol) << "fd_cov_err=" << err;
}

TEST(NamNavFilter, PriorStateEvaluationRegression)
{
  MotionModelConfig motion{0.7, 0.0};
  AccelerationNoiseConfig noise{0.3, 0.1};
  const double dt = 0.15;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.2, 0.5, -0.4, 0.3), q));
  const auto prior =
    make_state(q, v3(0.9, -0.5, 0.6), v3(1, 2, 3), v3(0.1, 0.2, 0.3));
  const arma::mat P0 = make_correlated_psd(99);

  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(filt.initialize(prior, P0));
  const NavigationState x0 = filt.state();
  const arma::mat Pi = filt.covariance();
  ASSERT_TRUE(filt.predict(dt));

  arma::mat F_ok, G_ok, Qn, F_bad, G_bad;
  ASSERT_TRUE(compute_navigation_transition_jacobian(x0, dt, motion, F_ok));
  ASSERT_TRUE(compute_navigation_noise_jacobian(x0, dt, motion, G_ok));
  ASSERT_TRUE(compute_acceleration_noise_covariance(noise, Qn));
  arma::mat P_ok = F_ok * Pi * F_ok.t() + G_ok * Qn * G_ok.t();
  P_ok = 0.5 * (P_ok + P_ok.t());

  ASSERT_TRUE(
    compute_navigation_transition_jacobian(filt.state(), dt, motion, F_bad));
  ASSERT_TRUE(compute_navigation_noise_jacobian(filt.state(), dt, motion, G_bad));
  arma::mat P_bad = F_bad * Pi * F_bad.t() + G_bad * Qn * G_bad.t();
  P_bad = 0.5 * (P_bad + P_bad.t());

  g_max_prior_ok = max_abs_mat(filt.covariance(), P_ok);
  g_max_prior_wrong = max_abs_mat(filt.covariance(), P_bad);
  EXPECT_LT(g_max_prior_ok, kAbsTol);
  EXPECT_GT(g_max_prior_wrong, 1e-4);

  std::cout << "NAM_A2A4B_PRIOR_OK=" << g_max_prior_ok << std::endl;
  std::cout << "NAM_A2A4B_PRIOR_WRONG=" << g_max_prior_wrong << std::endl;
  std::cout << "NAM_A2A4B_PRIOR_WRONG_PQQ="
            << max_abs_mat(
                 filt.covariance().submat(0, 0, 3, 3), P_bad.submat(0, 0, 3, 3))
            << std::endl;
}

TEST(NamNavFilter, ZeroProcessNoiseAndZeroPriorCov)
{
  MotionModelConfig motion{0.2, 0.4};
  const double dt = 0.1;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q));
  const auto prior =
    make_state(q, v3(0.2, 0.1, 0), v3(0, 1, 0), v3(0.5, 0, 0));
  const arma::mat P0 = make_correlated_psd(3);

  NavigationFilter fz(motion, AccelerationNoiseConfig{0, 0});
  ASSERT_TRUE(fz.initialize(prior, P0));
  const NavigationState x0 = fz.state();
  const arma::mat Pi = fz.covariance();
  ASSERT_TRUE(fz.predict(dt));
  arma::mat F;
  ASSERT_TRUE(compute_navigation_transition_jacobian(x0, dt, motion, F));
  arma::mat Pref = F * Pi * F.t();
  Pref = 0.5 * (Pref + Pref.t());
  EXPECT_LT(max_abs_mat(fz.covariance(), Pref), kAbsTol);

  AccelerationNoiseConfig noise{0.25, 0.5};
  NavigationFilter f0(motion, noise);
  ASSERT_TRUE(f0.initialize(prior, arma::zeros(kNavStateDim, kNavStateDim)));
  const NavigationState x_unit = f0.state();
  ASSERT_TRUE(f0.predict(dt));
  arma::mat Qd_ref;
  ASSERT_TRUE(compute_navigation_process_covariance(
    x_unit, dt, motion, noise, Qd_ref));
  Qd_ref = 0.5 * (Qd_ref + Qd_ref.t());
  EXPECT_LT(max_abs_mat(f0.covariance(), Qd_ref), kAbsTol);
}

TEST(NamNavFilter, ZeroIntervalNoOp)
{
  NavigationFilter filt({0.1, 0.2}, {0.1, 0.1});
  EXPECT_FALSE(filt.predict(0.0));  // before init

  const auto prior =
    make_state(quat_identity(), v3(0.1, 0, 0), v3(1, 0, 0), v3(0, 1, 0));
  ASSERT_TRUE(filt.initialize(prior, make_correlated_psd(5)));
  const auto x_saved = filt.state().x;
  const arma::mat P_saved = filt.covariance();
  ASSERT_TRUE(filt.predict(0.0));
  EXPECT_TRUE(arma::approx_equal(filt.state().x, x_saved, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(filt.covariance(), P_saved, "absdiff", 0.0));
  EXPECT_TRUE(filt.is_initialized());
}

TEST(NamNavFilter, QuaternionSignEquivalence)
{
  MotionModelConfig motion{0.2, 0.3};
  AccelerationNoiseConfig noise{0.2, 0.3};
  const double dt = 0.07;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.4, -0.3, 0.5, 0.2), q));
  const auto w = v3(0.3, 0.1, -0.2);
  const auto p = v3(1, -1, 0.5);
  const auto v = v3(0.2, 0, 0.1);
  arma::mat Ppos = make_correlated_psd(17);

  arma::mat D = arma::eye(kNavStateDim, kNavStateDim);
  D.submat(0, 0, 3, 3) = -arma::eye(4, 4);
  arma::mat Pneg = D * Ppos * D.t();
  Pneg = 0.5 * (Pneg + Pneg.t());

  NavigationFilter fp(motion, noise);
  NavigationFilter fn(motion, noise);
  ASSERT_TRUE(fp.initialize(make_state(q, w, p, v), Ppos));
  ASSERT_TRUE(fn.initialize(make_state(-q, w, p, v), Pneg));
  ASSERT_TRUE(fp.predict(dt));
  ASSERT_TRUE(fn.predict(dt));

  EXPECT_LT(attitude_error(fp.state().quaternion(), fn.state().quaternion()), 1e-12);
  EXPECT_LT(max_abs_vec(fp.state().omega_body(), fn.state().omega_body()), 1e-12);
  EXPECT_LT(
    max_abs_vec(fp.state().position_world(), fn.state().position_world()), 1e-12);
  EXPECT_LT(
    max_abs_vec(fp.state().velocity_world(), fn.state().velocity_world()), 1e-12);

  arma::mat Pneg_exp = D * fp.covariance() * D.t();
  Pneg_exp = 0.5 * (Pneg_exp + Pneg_exp.t());
  EXPECT_LT(max_abs_mat(fn.covariance(), Pneg_exp), 1e-10);
}

TEST(NamNavFilter, RepeatedPredictionStability)
{
  MotionModelConfig motion{0.15, 0.25};
  AccelerationNoiseConfig noise{0.1, 0.2};
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.2, -0.3, 0.4), q));
  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(filt.initialize(
    make_state(q, v3(0.3, -0.1, 0.2), v3(0, 0, 1), v3(0.2, 0.1, 0)),
    make_correlated_psd(21)));

  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(filt.predict(0.02));
    track_quat_metrics(filt.state(), filt.covariance());
    EXPECT_TRUE(filt.state().is_finite());
    EXPECT_TRUE(nam::is_finite_mat(filt.covariance()));
    EXPECT_LT(std::abs(arma::norm(filt.state().quaternion()) - 1.0), 1e-9);
    EXPECT_LT(cov_asymmetry(filt.covariance()), 1e-12);
    EXPECT_GE(min_eig(filt.covariance()), -1e-10);
  }
}

TEST(NamNavFilter, MultistepTranslationalCovariance)
{
  MotionModelConfig undamped;
  AccelerationNoiseConfig noise{0.0, 0.5};
  const double dt = 0.05;
  const int N = 4;
  const double T = dt * N;
  const double sa2 = 0.25;

  NavigationFilter filt(undamped, noise);
  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    arma::zeros(kNavStateDim, kNavStateDim)));

  // Independent 2×2 recursion per axis: [p;v]
  arma::mat::fixed<2, 2> A;
  A(0, 0) = 1.0;
  A(0, 1) = dt;
  A(1, 0) = 0.0;
  A(1, 1) = 1.0;
  arma::mat::fixed<2, 2> Q;
  Q(0, 0) = sa2 * dt * dt * dt * dt / 4.0;
  Q(0, 1) = sa2 * dt * dt * dt / 2.0;
  Q(1, 0) = Q(0, 1);
  Q(1, 1) = sa2 * dt * dt;
  arma::mat::fixed<2, 2> P2;
  P2.zeros();

  for (int i = 0; i < N; ++i) {
    ASSERT_TRUE(filt.predict(dt));
    P2 = A * P2 * A.t() + Q;
  }

  // Compare x-axis blocks (pos idx 7, vel idx 10)
  arma::mat::fixed<2, 2> P_est;
  P_est(0, 0) = filt.covariance()(7, 7);
  P_est(0, 1) = filt.covariance()(7, 10);
  P_est(1, 0) = filt.covariance()(10, 7);
  P_est(1, 1) = filt.covariance()(10, 10);
  const double err = max_abs_mat(P_est, P2);
  g_max_trans_cov = std::max(g_max_trans_cov, err);
  EXPECT_LT(err, 1e-12);

  EXPECT_NEAR(filt.covariance()(10, 10), sa2 * T * dt, 1e-12);
}

TEST(NamNavFilter, ZeroNoiseDeterministicSubstep)
{
  MotionModelConfig motion{0.4, 0.6};
  AccelerationNoiseConfig zero_noise;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, -0.2, 0.4, 0.3), q));
  const auto prior =
    make_state(q, v3(0.3, 0.2, -0.1), v3(1, 0, 0), v3(0.1, 0.2, 0));
  const arma::mat P0 = make_correlated_psd(31);

  NavigationFilter full(motion, zero_noise);
  ASSERT_TRUE(full.initialize(prior, P0));
  ASSERT_TRUE(full.predict(0.12));

  NavigationFilter steps(motion, zero_noise);
  ASSERT_TRUE(steps.initialize(prior, P0));
  ASSERT_TRUE(steps.predict(0.05));
  ASSERT_TRUE(steps.predict(0.03));
  ASSERT_TRUE(steps.predict(0.04));

  const double se = max_abs_vec(full.state().x, steps.state().x);
  // Quaternion sign-invariant for state comparison of attitude components
  const double ae =
    attitude_error(full.state().quaternion(), steps.state().quaternion());
  const double ce = max_abs_mat(full.covariance(), steps.covariance());
  g_max_substep = std::max(g_max_substep, std::max(se, ce));
  EXPECT_LT(ae, 1e-10);
  EXPECT_LT(
    max_abs_vec(full.state().omega_body(), steps.state().omega_body()), 1e-10);
  EXPECT_LT(
    max_abs_vec(full.state().position_world(), steps.state().position_world()),
    1e-10);
  EXPECT_LT(
    max_abs_vec(full.state().velocity_world(), steps.state().velocity_world()),
    1e-10);
  EXPECT_LT(ce, 1e-9);
}

TEST(NamNavFilter, InvalidPredictionAtomicity)
{
  NavigationFilter filt({0.1, 0.1}, {0.1, 0.1});
  EXPECT_FALSE(filt.predict(0.1));

  ASSERT_TRUE(filt.initialize(
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  const auto xs = filt.state().x;
  const arma::mat Ps = filt.covariance();

  EXPECT_FALSE(filt.predict(-0.1));
  EXPECT_FALSE(
    filt.predict(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(
    filt.predict(std::numeric_limits<double>::infinity()));

  EXPECT_TRUE(arma::approx_equal(filt.state().x, xs, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(filt.covariance(), Ps, "absdiff", 0.0));
  EXPECT_TRUE(filt.is_initialized());
}

TEST(NamNavFilter, ReportMeasuredMaxima)
{
  std::cout << "NAM_A2A4B_MAX_STATE_ERR=" << g_max_state_err << std::endl;
  std::cout << "NAM_A2A4B_MAX_COV_ERR=" << g_max_cov_err << std::endl;
  std::cout << "NAM_A2A4B_MAX_FD_COV_ERR=" << g_max_fd_cov_err << std::endl;
  std::cout << "NAM_A2A4B_MAX_Q_NORM=" << g_max_q_norm << std::endl;
  std::cout << "NAM_A2A4B_MAX_RADIAL=" << g_max_radial << std::endl;
  std::cout << "NAM_A2A4B_MAX_CROSS_TANG=" << g_max_cross_tang << std::endl;
  std::cout << "NAM_A2A4B_MAX_ASYM=" << g_max_asym << std::endl;
  std::cout << "NAM_A2A4B_MIN_EIG=" << g_min_eig << std::endl;
  std::cout << "NAM_A2A4B_MAX_TRANS_COV=" << g_max_trans_cov << std::endl;
  std::cout << "NAM_A2A4B_MAX_SUBSTEP=" << g_max_substep << std::endl;
  EXPECT_GE(g_max_cov_err, 0.0);
}
