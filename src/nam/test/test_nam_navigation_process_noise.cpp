/**
 * NAM-A2a.4a: acceleration-driven transition, G, Q_n, Q_d and characterizations.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "navigation_jacobians.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationDisturbance;
using nam::AccelerationNoiseConfig;
using nam::MotionModelConfig;
using nam::NavigationState;
using nam::compute_acceleration_noise_covariance;
using nam::compute_navigation_noise_jacobian;
using nam::compute_navigation_process_covariance;
using nam::compute_navigation_transition_jacobian;
using nam::decay;
using nam::integrated_decay;
using nam::kNavStateDim;
using nam::kNoiseDim;
using nam::kSecondDecaySmallZ;
using nam::predict_navigation_state;
using nam::predict_navigation_state_with_acceleration;
using nam::quat_align_sign;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::rotation_matrix_WB;
using nam::second_integrated_decay;

namespace
{

constexpr double kAbsTol = 1e-12;
constexpr double kFdEpsAlpha = 1e-6;
constexpr double kFdEpsAccel = 1e-5;
constexpr double kFdAbsTol = 5e-8;
constexpr double kFdRelTol = 5e-7;
constexpr double kStructTol = 1e-12;
constexpr double kMcTol = 5e-2;  // relative to Q_d scale, sampling uncertainty

double g_max_b_err = 0.0;
double g_max_G = 0.0;
double g_max_G_qalpha = 0.0;
double g_max_G_walpha = 0.0;
double g_max_G_paccel = 0.0;
double g_max_G_vaccel = 0.0;
double g_max_F_reg = 0.0;
double g_max_G_prior_ok = 0.0;
double g_max_G_prior_wrong = 0.0;
double g_max_zero_dist = 0.0;
double g_max_const_axis_att = 0.0;
double g_max_qd_err = 0.0;
double g_max_mc_rel = 0.0;
double g_max_tangent = 0.0;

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

AccelerationDisturbance make_n(
  const arma::vec::fixed<3> & alpha, const arma::vec::fixed<3> & accel)
{
  AccelerationDisturbance d;
  d.set_alpha_body(alpha);
  d.set_accel_world(accel);
  return d;
}

double max_abs_mat(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double max_abs_vec(const arma::vec & a, const arma::vec & b)
{
  return arma::abs(a - b).max();
}

double scaled_rel(const arma::mat & A, const arma::mat & B)
{
  return max_abs_mat(A, B) / std::max(1.0, arma::abs(B).max());
}

double attitude_error(const arma::vec::fixed<4> & qa, const arma::vec::fixed<4> & qb)
{
  arma::mat::fixed<3, 3> Ra, Rb;
  EXPECT_TRUE(rotation_matrix_WB(qa, Ra));
  EXPECT_TRUE(rotation_matrix_WB(qb, Rb));
  return arma::norm(Ra - Rb, "fro") / std::sqrt(2.0);
}

// Independent series reference for b: dt² Σ (-1)^k z^k / (k+2)!
double b_series_ref(double lambda, double dt, int terms = 12)
{
  if (dt == 0.0) {
    return 0.0;
  }
  if (lambda == 0.0) {
    return 0.5 * dt * dt;
  }
  const double z = lambda * dt;
  double sum = 0.0;
  double zk = 1.0;  // z^0
  double fact = 2.0;  // 2!
  for (int k = 0; k < terms; ++k) {
    // term = (-1)^k z^k / (k+2)!
    sum += ((k % 2 == 0) ? 1.0 : -1.0) * zk / fact;
    zk *= z;
    fact *= static_cast<double>(k + 3);
  }
  return dt * dt * sum;
}

bool fd_noise_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & cfg,
  arma::mat & G_out)
{
  G_out.set_size(kNavStateDim, kNoiseDim);
  G_out.zeros();
  for (int j = 0; j < kNoiseDim; ++j) {
    const double eps = (j < 3) ? kFdEpsAlpha : kFdEpsAccel;
    AccelerationDisturbance np = AccelerationDisturbance::Zero();
    AccelerationDisturbance nm = AccelerationDisturbance::Zero();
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

bool fd_state_jacobian_accel_zero(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & cfg,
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
    if (j < 10) {
      return 1e-6;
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
    if (!predict_navigation_state_with_acceleration(
          xp, AccelerationDisturbance::Zero(), dt, cfg, fp) ||
        !predict_navigation_state_with_acceleration(
          xm, AccelerationDisturbance::Zero(), dt, cfg, fm)) {
      return false;
    }
    F_out.col(j) = (fp.x - fm.x) / (2.0 * eps);
  }
  return true;
}

// Continuous RHS with constant α, a over the interval.
void continuous_rhs_accel(
  const arma::vec & x,
  const MotionModelConfig & cfg,
  const arma::vec::fixed<3> & alpha,
  const arma::vec::fixed<3> & accel,
  arma::vec & xdot)
{
  xdot.set_size(kNavStateDim);
  xdot.zeros();
  // Explicit assignment: constructing fixed<> from a subview is unsafe.
  arma::vec::fixed<4> q;
  arma::vec::fixed<3> w;
  arma::vec::fixed<3> v;
  q = x.subvec(0, 3);
  w = x.subvec(4, 6);
  v = x.subvec(10, 12);
  const arma::vec::fixed<4> wq({0.0, w(0), w(1), w(2)});
  xdot.subvec(0, 3) = 0.5 * quat_multiply(q, wq);
  xdot.subvec(4, 6) = -cfg.lambda_omega * w + alpha;
  xdot.subvec(7, 9) = v;
  xdot.subvec(10, 12) = -cfg.lambda_v * v + accel;
}

NavigationState rk4_accel(
  const NavigationState & x0,
  const arma::vec::fixed<3> & alpha,
  const arma::vec::fixed<3> & accel,
  double dt,
  const MotionModelConfig & cfg,
  int steps)
{
  arma::vec x = x0.x;
  arma::vec::fixed<4> qn;
  if (quat_normalize(x0.quaternion(), qn)) {
    x.subvec(0, 3) = qn;
  }
  const double h = dt / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    arma::vec k1, k2, k3, k4;
    continuous_rhs_accel(x, cfg, alpha, accel, k1);
    arma::vec x2 = x + 0.5 * h * k1;
    continuous_rhs_accel(x2, cfg, alpha, accel, k2);
    arma::vec x3 = x + 0.5 * h * k2;
    continuous_rhs_accel(x3, cfg, alpha, accel, k3);
    arma::vec x4 = x + h * k3;
    continuous_rhs_accel(x4, cfg, alpha, accel, k4);
    x += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    arma::vec::fixed<4> q;
    q = x.subvec(0, 3);
    arma::vec::fixed<4> q_u;
    if (quat_normalize(q, q_u)) {
      x.subvec(0, 3) = q_u;
    }
  }
  return NavigationState(x);
}

bool check_G_vs_fd(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & cfg,
  const char * label)
{
  arma::mat Ga, Gn;
  if (!compute_navigation_noise_jacobian(prior, dt, cfg, Ga)) {
    ADD_FAILURE() << "G analytical failed: " << label;
    return false;
  }
  if (!fd_noise_jacobian(prior, dt, cfg, Gn)) {
    ADD_FAILURE() << "G FD failed: " << label;
    return false;
  }
  const double abs_err = max_abs_mat(Ga, Gn);
  g_max_G = std::max(g_max_G, abs_err);
  g_max_G_qalpha =
    std::max(g_max_G_qalpha, max_abs_mat(Ga.submat(0, 0, 3, 2), Gn.submat(0, 0, 3, 2)));
  g_max_G_walpha =
    std::max(g_max_G_walpha, max_abs_mat(Ga.submat(4, 0, 6, 2), Gn.submat(4, 0, 6, 2)));
  g_max_G_paccel =
    std::max(g_max_G_paccel, max_abs_mat(Ga.submat(7, 3, 9, 5), Gn.submat(7, 3, 9, 5)));
  g_max_G_vaccel =
    std::max(g_max_G_vaccel, max_abs_mat(Ga.submat(10, 3, 12, 5), Gn.submat(10, 3, 12, 5)));
  EXPECT_LT(abs_err, kFdAbsTol) << label << " abs=" << abs_err;
  EXPECT_LT(scaled_rel(Ga, Gn), kFdRelTol) << label;
  return abs_err < kFdAbsTol;
}

}  // namespace

// ---------------------------------------------------------------------------
// second_integrated_decay
// ---------------------------------------------------------------------------

TEST(NamSecondDecay, KnownLimitsAndContinuity)
{
  EXPECT_NEAR(second_integrated_decay(0.0, 0.0), 0.0, 0.0);
  EXPECT_NEAR(second_integrated_decay(1.5, 0.0), 0.0, 0.0);
  EXPECT_NEAR(second_integrated_decay(0.0, 0.2), 0.5 * 0.04, kAbsTol);

  // Exact reference for λ > 0 away from branch: (dt − a)/λ
  const double lam = 0.8;
  const double dt = 0.15;
  const double a = integrated_decay(lam, dt);
  const double b_exact = (dt - a) / lam;
  EXPECT_NEAR(second_integrated_decay(lam, dt), b_exact, 1e-14);
  EXPECT_GE(second_integrated_decay(lam, dt), 0.0);

  // Small-z: series reference. Moderate/large z: exact (dt − a)/λ.
  const double dts[] = {0.0, 1e-8, 1e-4, 0.01, 0.1, 0.5};
  const double lams[] = {0.0, 1e-12, 1e-8, 1e-6, 0.01, 0.5, 2.0, 10.0};
  for (double dti : dts) {
    for (double li : lams) {
      const double b = second_integrated_decay(li, dti);
      double bref = 0.0;
      if (li == 0.0) {
        bref = 0.5 * dti * dti;
      } else if (std::abs(li * dti) < 0.05) {
        bref = b_series_ref(li, dti);
      } else {
        bref = (dti - integrated_decay(li, dti)) / li;
      }
      const double err = std::abs(b - bref);
      g_max_b_err = std::max(g_max_b_err, err);
      EXPECT_LT(err, 1e-12) << "lam=" << li << " dt=" << dti;
      EXPECT_GE(b, -1e-15);
      EXPECT_TRUE(std::isfinite(b));
    }
  }

  // Near branch threshold
  const double z_thr = kSecondDecaySmallZ;
  const double dt_b = 0.1;
  const double lam_lo = (0.5 * z_thr) / dt_b;
  const double lam_hi = (2.0 * z_thr) / dt_b;
  EXPECT_NEAR(
    second_integrated_decay(lam_lo, dt_b), b_series_ref(lam_lo, dt_b), 1e-14);
  EXPECT_NEAR(
    second_integrated_decay(lam_hi, dt_b), (dt_b - integrated_decay(lam_hi, dt_b)) / lam_hi,
    1e-14);

  // Continuity λ → 0
  const double b0 = second_integrated_decay(0.0, 0.2);
  EXPECT_NEAR(second_integrated_decay(1e-14, 0.2), b0, 1e-12);
}

// ---------------------------------------------------------------------------
// Zero-disturbance equivalence
// ---------------------------------------------------------------------------

TEST(NamAccelTransition, ZeroDisturbanceMatchesNominal)
{
  MotionModelConfig configs[] = {{0, 0}, {0.7, 0}, {0, 1.1}, {0.5, 0.8}};
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.2, -0.3, 0.4), q));
  const auto prior =
    make_state(q, v3(0.4, -0.2, 0.5), v3(1.0, -2.0, 0.5), v3(0.3, 0.1, -0.2));
  const double dts[] = {0.0, 0.01, 0.05, 0.2};

  for (const auto & cfg : configs) {
    for (double dt : dts) {
      NavigationState n0, na;
      ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, n0));
      ASSERT_TRUE(predict_navigation_state_with_acceleration(
        prior, AccelerationDisturbance::Zero(), dt, cfg, na));
      const double err = max_abs_vec(n0.x, na.x);
      g_max_zero_dist = std::max(g_max_zero_dist, err);
      EXPECT_LT(err, 1e-14) << "dt=" << dt;
    }
  }

  // Nonunit and −q
  const auto nu = make_state(q4(1.4, 0.4, -0.6, 0.8), v3(0.1, 0, 0), v3(0, 0, 0), v3(1, 0, 0));
  NavigationState n0, na;
  ASSERT_TRUE(predict_navigation_state(nu, 0.1, {0.2, 0.3}, n0));
  ASSERT_TRUE(predict_navigation_state_with_acceleration(
    nu, AccelerationDisturbance::Zero(), 0.1, {0.2, 0.3}, na));
  EXPECT_LT(max_abs_vec(n0.x, na.x), 1e-14);

  const auto neg = make_state(-q, v3(0.2, 0.1, -0.1), v3(0, 1, 0), v3(0, 0, 1));
  ASSERT_TRUE(predict_navigation_state(neg, 0.08, {0, 0}, n0));
  ASSERT_TRUE(predict_navigation_state_with_acceleration(
    neg, AccelerationDisturbance::Zero(), 0.08, {0, 0}, na));
  EXPECT_LT(max_abs_vec(n0.x, na.x), 1e-14);
}

// ---------------------------------------------------------------------------
// Translational / angular exact solutions
// ---------------------------------------------------------------------------

TEST(NamAccelTransition, UndampedTranslational)
{
  MotionModelConfig cfg;
  const double dt = 0.25;
  const auto prior =
    make_state(quat_identity(), v3(0, 0, 0), v3(1, 2, 3), v3(0.5, -0.2, 0.1));
  const auto n = make_n(v3(0, 0, 0), v3(0.3, -0.4, 0.2));
  NavigationState out;
  ASSERT_TRUE(
    predict_navigation_state_with_acceleration(prior, n, dt, cfg, out));

  const auto a = n.accel_world();
  const auto v0 = prior.velocity_world();
  const auto p0 = prior.position_world();
  const arma::vec::fixed<3> v_exp = v0 + dt * a;
  const arma::vec::fixed<3> p_exp = p0 + dt * v0 + 0.5 * dt * dt * a;
  // Would fail if using v_next in position: p0 + dt*v_exp
  const arma::vec::fixed<3> p_wrong = p0 + dt * v_exp;
  EXPECT_LT(max_abs_vec(out.velocity_world(), v_exp), 1e-14);
  EXPECT_LT(max_abs_vec(out.position_world(), p_exp), 1e-14);
  EXPECT_GT(max_abs_vec(out.position_world(), p_wrong), 1e-6);
}

TEST(NamAccelTransition, DampedTranslationalVsRk4)
{
  MotionModelConfig cfg;
  cfg.lambda_v = 0.9;
  const double dt = 0.2;
  const auto prior =
    make_state(quat_identity(), v3(0, 0, 0), v3(0.5, -1.0, 0.2), v3(0.8, 0.1, -0.3));
  const auto alpha0 = v3(0, 0, 0);
  const auto accel = v3(0.4, -0.2, 0.5);
  NavigationState closed;
  ASSERT_TRUE(predict_navigation_state_with_acceleration(
    prior, make_n(alpha0, accel), dt, cfg, closed));
  const NavigationState rk = rk4_accel(prior, alpha0, accel, dt, cfg, 400);
  EXPECT_LT(max_abs_vec(closed.position_world(), rk.position_world()), 1e-8);
  EXPECT_LT(max_abs_vec(closed.velocity_world(), rk.velocity_world()), 1e-8);

  // Closed-form check
  const double dv = decay(cfg.lambda_v, dt);
  const double av = integrated_decay(cfg.lambda_v, dt);
  const double bv = second_integrated_decay(cfg.lambda_v, dt);
  // Explicit types: Armadillo expression templates must not bind to auto.
  const arma::vec::fixed<3> v_exp =
    dv * prior.velocity_world() + av * accel;
  const arma::vec::fixed<3> p_exp =
    prior.position_world() + av * prior.velocity_world() + bv * accel;
  EXPECT_LT(max_abs_vec(closed.velocity_world(), v_exp), 1e-14);
  EXPECT_LT(max_abs_vec(closed.position_world(), p_exp), 1e-14);
}

TEST(NamAccelTransition, AngularVelocityExact)
{
  for (double lam : {0.0, 0.6}) {
    MotionModelConfig cfg;
    cfg.lambda_omega = lam;
    const double dt = 0.12;
    const auto w0 = v3(0.5, -0.3, 0.2);
    const auto alpha = v3(0.1, 0.4, -0.2);
    const auto prior = make_state(quat_identity(), w0, v3(0, 0, 0), v3(0, 0, 0));
    NavigationState out;
    ASSERT_TRUE(predict_navigation_state_with_acceleration(
      prior, make_n(alpha, v3(0, 0, 0)), dt, cfg, out));
    const double d = decay(lam, dt);
    const double a = integrated_decay(lam, dt);
    EXPECT_LT(max_abs_vec(out.omega_body(), d * w0 + a * alpha), 1e-14);
  }
}

TEST(NamAccelTransition, ConstantAxisAttitude)
{
  MotionModelConfig undamped;
  MotionModelConfig damped;
  damped.lambda_omega = 0.5;

  struct Case {
    const char * name;
    MotionModelConfig cfg;
    arma::vec::fixed<3> w0;
    arma::vec::fixed<3> alpha;
    double dt;
  };
  const arma::vec::fixed<3> e({0.0, 0.0, 1.0});
  const Case cases[] = {
    {"zero_w_undamped", undamped, v3(0, 0, 0), 1.2 * e, 0.1},
    {"parallel_undamped", undamped, 0.5 * e, 0.8 * e, 0.08},
    {"opposite", undamped, 1.0 * e, -2.0 * e, 0.15},
    {"reversal", undamped, 0.4 * e, -1.5 * e, 0.2},
    {"damped_parallel", damped, 0.6 * e, 0.3 * e, 0.1},
  };

  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.2, -0.3, 0.4), q0));

  for (const Case & c : cases) {
    const auto prior = make_state(q0, c.w0, v3(0, 0, 0), v3(0, 0, 0));
    NavigationState out;
    ASSERT_TRUE(predict_navigation_state_with_acceleration(
      prior, make_n(c.alpha, v3(0, 0, 0)), c.dt, c.cfg, out));

    // Exact constant-axis: integrate ω(t)=damped+const α along same axis → φ
    const double a_w = integrated_decay(c.cfg.lambda_omega, c.dt);
    const double b_w = second_integrated_decay(c.cfg.lambda_omega, c.dt);
    const arma::vec::fixed<3> phi = a_w * c.w0 + b_w * c.alpha;
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(phi, dq));
    arma::vec::fixed<4> q_exp;
    ASSERT_TRUE(quat_normalize(quat_multiply(q0, dq), q_exp));
    const double err = attitude_error(out.quaternion(), q_exp);
    g_max_const_axis_att = std::max(g_max_const_axis_att, err);
    EXPECT_LT(err, 1e-12) << c.name;

    // RK4 continuous should agree for parallel case
    const NavigationState rk =
      rk4_accel(prior, c.alpha, v3(0, 0, 0), c.dt, c.cfg, 800);
    EXPECT_LT(attitude_error(out.quaternion(), rk.quaternion()), 5e-8)
      << c.name;
  }
}

// ---------------------------------------------------------------------------
// Nonparallel rotational characterization
// ---------------------------------------------------------------------------

TEST(NamAccelTransition, NonparallelRotationalCharacterization)
{
  MotionModelConfig undamped;
  MotionModelConfig damped;
  damped.lambda_omega = 0.4;

  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.3, -0.2, 0.4), q0));
  const auto w0 = v3(0.8, 0.1, -0.2);
  const auto alpha = v3(0.1, 0.9, 0.2);  // nonparallel
  const double dts[] = {0.005, 0.01, 0.02, 0.05, 0.1, 0.2};

  std::cout << "NAM_A2A4A_NONPARALLEL_ATT_ERR:" << std::endl;
  for (const MotionModelConfig & cfg : {undamped, damped}) {
    for (double dt : dts) {
      const auto prior = make_state(q0, w0, v3(0, 0, 0), v3(0, 0, 0));
      NavigationState approx;
      ASSERT_TRUE(predict_navigation_state_with_acceleration(
        prior, make_n(alpha, v3(0, 0, 0)), dt, cfg, approx));
      // Convergence check: refine RK4
      const NavigationState rk_c =
        rk4_accel(prior, alpha, v3(0, 0, 0), dt, cfg, 200);
      const NavigationState rk_f =
        rk4_accel(prior, alpha, v3(0, 0, 0), dt, cfg, 800);
      EXPECT_LT(attitude_error(rk_c.quaternion(), rk_f.quaternion()), 1e-6);

      const double err = attitude_error(approx.quaternion(), rk_f.quaternion());
      std::cout << "  lam_w=" << cfg.lambda_omega << " dt=" << dt
                << " att_err=" << err << std::endl;
      // Characterization: short intervals should be small; longer may grow.
      if (dt <= 0.02) {
        EXPECT_LT(err, 5e-4) << "short-interval approximation degraded";
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Physical G_q_alpha sensitivity vs continuous
// ---------------------------------------------------------------------------

TEST(NamNoiseJacobian, PhysicalSensitivityCharacterization)
{
  MotionModelConfig cfg;
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_normalize(q4(0.6, -0.2, 0.3, 0.4), q0));
  const auto w0 = v3(0.5, -0.3, 0.2);
  const auto prior = make_state(q0, w0, v3(0, 0, 0), v3(0, 0, 0));
  const double eps = 1e-5;
  const double dts[] = {0.01, 0.02, 0.05, 0.1};

  std::cout << "NAM_A2A4A_PHYS_SENS_GQALPHA:" << std::endl;
  for (double dt : dts) {
    arma::mat G;
    ASSERT_TRUE(compute_navigation_noise_jacobian(prior, dt, cfg, G));
    arma::mat::fixed<4, 3> Gq = G.submat(0, 0, 3, 2);

    arma::mat::fixed<4, 3> G_phys;
    for (int j = 0; j < 3; ++j) {
      arma::vec::fixed<3> ap = v3(0, 0, 0);
      arma::vec::fixed<3> am = v3(0, 0, 0);
      ap(j) = eps;
      am(j) = -eps;
      NavigationState rp = rk4_accel(prior, ap, v3(0, 0, 0), dt, cfg, 800);
      NavigationState rm = rk4_accel(prior, am, v3(0, 0, 0), dt, cfg, 800);
      // Align signs to discrete nominal prediction for component FD.
      NavigationState nom;
      ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, nom));
      arma::vec::fixed<4> qp = quat_align_sign(rp.quaternion(), nom.quaternion());
      arma::vec::fixed<4> qm = quat_align_sign(rm.quaternion(), nom.quaternion());
      G_phys.col(j) = (qp - qm) / (2.0 * eps);
    }
    const double disc = max_abs_mat(Gq, G_phys);
    std::cout << "  dt=" << dt << " Gq_alpha_phys_disc=" << disc << std::endl;
  }
}

// ---------------------------------------------------------------------------
// Complete G FD verification
// ---------------------------------------------------------------------------

TEST(NamNoiseJacobian, CompleteGFiniteDifferences)
{
  MotionModelConfig undamped;
  MotionModelConfig ang{0.7, 0};
  MotionModelConfig lin{0, 1.0};
  MotionModelConfig both{0.4, 0.6};
  MotionModelConfig tiny{1e-10, 1e-10};

  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.4, -0.3, 0.2), q));
  const auto prior =
    make_state(q, v3(0.3, -0.2, 0.5), v3(1, -1, 0.5), v3(0.2, 0.1, -0.3));

  check_G_vs_fd(make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0)),
    0.1, undamped, "identity_zero");
  check_G_vs_fd(prior, 0.05, undamped, "full_undamped");
  check_G_vs_fd(prior, 0.1, ang, "ang_damp");
  check_G_vs_fd(prior, 0.1, lin, "lin_damp");
  check_G_vs_fd(prior, 0.1, both, "combined");
  check_G_vs_fd(prior, 0.08, tiny, "tiny_damp");
  check_G_vs_fd(prior, 0.0, both, "zero_dt");
  check_G_vs_fd(
    make_state(q4(1.5, 0.3, -0.6, 0.9), v3(0.2, 0, 0.1), v3(0, 0, 1), v3(0, 1, 0)),
    0.07, both, "nonunit");
  check_G_vs_fd(make_state(-q, v3(0.2, 0.1, 0), v3(0, 0, 0), v3(1, 0, 0)), 0.06,
    undamped, "neg_q");

  // Structural zeros
  arma::mat G;
  ASSERT_TRUE(compute_navigation_noise_jacobian(prior, 0.1, both, G));
  EXPECT_LT(arma::abs(G.submat(0, 3, 3, 5)).max(), kStructTol);  // G_q_accel
  EXPECT_LT(arma::abs(G.submat(4, 3, 6, 5)).max(), kStructTol);  // G_w_accel
  EXPECT_LT(arma::abs(G.submat(7, 0, 9, 2)).max(), kStructTol);  // G_p_alpha
  EXPECT_LT(arma::abs(G.submat(10, 0, 12, 2)).max(), kStructTol);

  std::mt19937 rng(20261220);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (int i = 0; i < 20; ++i) {
    arma::vec::fixed<4> qr({u(rng), u(rng), u(rng), u(rng)});
    if (arma::norm(qr) < 0.2) {
      qr(0) = 1.0;
    }
    MotionModelConfig cfg{std::abs(u(rng)), std::abs(u(rng))};
    check_G_vs_fd(
      make_state(qr, v3(u(rng), u(rng), u(rng)), v3(u(rng), u(rng), u(rng)),
        v3(u(rng), u(rng), u(rng))),
      0.02 + 0.1 * std::abs(u(rng)), cfg, "random");
  }
}

TEST(NamNoiseJacobian, ExistingFRegression)
{
  MotionModelConfig cfg{0.5, 0.7};
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.4, 0.5, -0.2, 0.3), q));
  const auto prior =
    make_state(q, v3(0.4, -0.3, 0.2), v3(1, 0, -1), v3(0.2, 0.5, 0));
  const double dt = 0.12;

  arma::mat F_an, F_fd;
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, cfg, F_an));
  ASSERT_TRUE(fd_state_jacobian_accel_zero(prior, dt, cfg, F_fd));
  g_max_F_reg = max_abs_mat(F_an, F_fd);
  EXPECT_LT(g_max_F_reg, kFdAbsTol);
}

TEST(NamNoiseJacobian, PriorStateEvaluationRegression)
{
  MotionModelConfig cfg{0.8, 0.0};
  const double dt = 0.18;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.2, 0.5, -0.4, 0.3), q));
  const auto prior =
    make_state(q, v3(0.9, -0.4, 0.5), v3(1, 2, 3), v3(0.1, 0.2, 0.3));
  NavigationState predicted;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, predicted));

  arma::mat Gc, Gw, Gn;
  ASSERT_TRUE(compute_navigation_noise_jacobian(prior, dt, cfg, Gc));
  ASSERT_TRUE(compute_navigation_noise_jacobian(predicted, dt, cfg, Gw));
  ASSERT_TRUE(fd_noise_jacobian(prior, dt, cfg, Gn));

  g_max_G_prior_ok = max_abs_mat(Gc, Gn);
  g_max_G_prior_wrong = max_abs_mat(Gw, Gn);
  EXPECT_LT(g_max_G_prior_ok, kFdAbsTol);
  EXPECT_GT(g_max_G_prior_wrong, 1e-4);

  std::cout << "NAM_A2A4A_G_PRIOR_OK=" << g_max_G_prior_ok << std::endl;
  std::cout << "NAM_A2A4A_G_PRIOR_WRONG=" << g_max_G_prior_wrong << std::endl;
}

TEST(NamNoiseJacobian, TangentAndSign)
{
  MotionModelConfig cfg{0.3, 0.4};
  const double dt = 0.1;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, -0.3, 0.4, 0.2), q));
  const auto prior = make_state(q, v3(0.3, 0.2, -0.1), v3(0, 0, 0), v3(0, 0, 0));
  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));

  arma::mat Gp, Gn;
  ASSERT_TRUE(compute_navigation_noise_jacobian(prior, dt, cfg, Gp));
  ASSERT_TRUE(compute_navigation_noise_jacobian(
    make_state(-q, prior.omega_body(), prior.position_world(),
      prior.velocity_world()),
    dt, cfg, Gn));

  const arma::vec qn = pred.quaternion();
  const double tang = arma::norm(Gp.submat(0, 0, 3, 2).t() * qn);
  g_max_tangent = std::max(g_max_tangent, tang);
  EXPECT_LT(tang, 1e-9);

  EXPECT_LT(max_abs_mat(Gp.submat(0, 0, 3, 2), -Gn.submat(0, 0, 3, 2)), 1e-12);
  EXPECT_LT(max_abs_mat(Gp.submat(4, 0, 12, 5), Gn.submat(4, 0, 12, 5)), 1e-12);
}

// ---------------------------------------------------------------------------
// Q_n and Q_d
// ---------------------------------------------------------------------------

TEST(NamProcessCovariance, NoiseCovarianceConstruction)
{
  AccelerationNoiseConfig cfg{0.5, 2.0};
  arma::mat Qn;
  ASSERT_TRUE(compute_acceleration_noise_covariance(cfg, Qn));
  EXPECT_EQ(Qn.n_rows, 6u);
  EXPECT_EQ(Qn.n_cols, 6u);
  EXPECT_NEAR(Qn(0, 0), 0.25, 0.0);
  EXPECT_NEAR(Qn(3, 3), 4.0, 0.0);
  EXPECT_LT(arma::abs(Qn.submat(0, 3, 2, 5)).max(), 0.0 + 1e-15);
  EXPECT_LT(arma::abs(Qn.submat(3, 0, 5, 2)).max(), 0.0 + 1e-15);

  AccelerationNoiseConfig zero;
  ASSERT_TRUE(compute_acceleration_noise_covariance(zero, Qn));
  EXPECT_LT(arma::abs(Qn).max(), 0.0 + 1e-15);

  arma::mat sentinel(6, 6, arma::fill::ones);
  arma::mat bad = sentinel;
  AccelerationNoiseConfig neg;
  neg.sigma_alpha = -0.1;
  EXPECT_FALSE(compute_acceleration_noise_covariance(neg, bad));
  EXPECT_TRUE(arma::approx_equal(bad, sentinel, "absdiff", 0.0));
}

TEST(NamProcessCovariance, InducedQdBlocks)
{
  MotionModelConfig undamped;
  MotionModelConfig damped;
  damped.lambda_v = 0.8;
  AccelerationNoiseConfig noise{0.0, 1.5};
  const double dt = 0.2;
  const double sa2 = 1.5 * 1.5;
  const auto prior =
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));

  arma::mat Qd;
  ASSERT_TRUE(compute_navigation_process_covariance(
    prior, dt, undamped, noise, Qd));
  arma::mat::fixed<3, 3> I3;
  I3.eye();
  EXPECT_LT(
    max_abs_mat(Qd.submat(7, 7, 9, 9), sa2 * (dt * dt * dt * dt / 4.0) * I3),
    1e-12);
  EXPECT_LT(
    max_abs_mat(Qd.submat(7, 10, 9, 12), sa2 * (dt * dt * dt / 2.0) * I3),
    1e-12);
  EXPECT_LT(max_abs_mat(Qd.submat(10, 10, 12, 12), sa2 * (dt * dt) * I3), 1e-12);
  g_max_qd_err = 0.0;

  const double av = integrated_decay(damped.lambda_v, dt);
  const double bv = second_integrated_decay(damped.lambda_v, dt);
  ASSERT_TRUE(compute_navigation_process_covariance(
    prior, dt, damped, noise, Qd));
  EXPECT_LT(max_abs_mat(Qd.submat(7, 7, 9, 9), sa2 * bv * bv * I3), 1e-12);
  EXPECT_LT(max_abs_mat(Qd.submat(7, 10, 9, 12), sa2 * bv * av * I3), 1e-12);
  EXPECT_LT(max_abs_mat(Qd.submat(10, 10, 12, 12), sa2 * av * av * I3), 1e-12);

  // Symmetry, PSD, zero noise / zero dt
  EXPECT_LT(max_abs_mat(Qd, Qd.t()), 1e-14);
  arma::vec eig = arma::eig_sym(Qd);
  EXPECT_GE(eig.min(), -1e-12);

  AccelerationNoiseConfig znoise;
  ASSERT_TRUE(compute_navigation_process_covariance(
    prior, dt, undamped, znoise, Qd));
  EXPECT_LT(arma::abs(Qd).max(), 1e-15);
  ASSERT_TRUE(compute_navigation_process_covariance(
    prior, 0.0, undamped, noise, Qd));
  EXPECT_LT(arma::abs(Qd).max(), 1e-15);

  // Angular / translational independence with only angular noise
  AccelerationNoiseConfig ang_only{0.4, 0.0};
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, 0.2, 0.3, -0.4), q));
  const auto pri2 = make_state(q, v3(0.2, 0.1, 0), v3(1, 0, 0), v3(0, 1, 0));
  ASSERT_TRUE(compute_navigation_process_covariance(
    pri2, 0.1, {0.2, 0.3}, ang_only, Qd));
  EXPECT_LT(arma::abs(Qd.submat(7, 7, 12, 12)).max(), 1e-15);

  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(pri2, 0.1, {0.2, 0.3}, pred));
  const double rad = arma::as_scalar(
    pred.quaternion().t() * Qd.submat(0, 0, 3, 3) * pred.quaternion());
  EXPECT_NEAR(rad, 0.0, 1e-12);

  // Rank ≤ 6
  arma::mat Qdf;
  AccelerationNoiseConfig both{0.5, 1.0};
  ASSERT_TRUE(compute_navigation_process_covariance(
    pri2, 0.1, {0.0, 0.0}, both, Qdf));
  const arma::vec ev = arma::eig_sym(Qdf);
  int rank = 0;
  const double thr = 1e-10 * std::max(1.0, ev.max());
  for (arma::uword i = 0; i < ev.n_elem; ++i) {
    if (ev(i) > thr) {
      ++rank;
    }
  }
  EXPECT_LE(rank, 6);
}

TEST(NamProcessCovariance, SmallNoiseMonteCarlo)
{
  MotionModelConfig cfg{0.2, 0.3};
  AccelerationNoiseConfig noise{0.05, 0.1};
  const double dt = 0.05;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.1, -0.3, 0.4), q));
  const auto prior =
    make_state(q, v3(0.2, -0.1, 0.3), v3(0.5, -0.2, 0.1), v3(0.1, 0.05, -0.02));

  arma::mat Qd;
  ASSERT_TRUE(compute_navigation_process_covariance(prior, dt, cfg, noise, Qd));
  NavigationState nom;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, nom));

  const int N = 4000;
  std::mt19937 rng(20261221);
  std::normal_distribution<double> n_alpha(0.0, noise.sigma_alpha);
  std::normal_distribution<double> n_accel(0.0, noise.sigma_accel);

  arma::mat sum_outer(kNavStateDim, kNavStateDim, arma::fill::zeros);
  for (int i = 0; i < N; ++i) {
    AccelerationDisturbance d;
    for (int k = 0; k < 3; ++k) {
      d.n(k) = n_alpha(rng);
      d.n(3 + k) = n_accel(rng);
    }
    NavigationState out;
    ASSERT_TRUE(
      predict_navigation_state_with_acceleration(prior, d, dt, cfg, out));
    arma::vec dx = out.x - nom.x;
    // Align quaternion hemisphere to the nominal prediction for component cov.
    if (arma::dot(out.quaternion(), nom.quaternion()) < 0.0) {
      dx.subvec(0, 3) = (-out.quaternion()) - nom.quaternion();
    }
    sum_outer += dx * dx.t();
  }
  const arma::mat Q_emp = sum_outer / static_cast<double>(N);
  const double scale = std::max(1e-12, arma::abs(Qd).max());
  const double rel = max_abs_mat(Q_emp, Qd) / scale;
  g_max_mc_rel = rel;
  // Sampling uncertainty ~ O(1/√N) ≈ 0.016; allow generous first-order band.
  EXPECT_LT(rel, kMcTol) << "mc_rel=" << rel;
  std::cout << "NAM_A2A4A_MC_N=" << N << " rel_err=" << rel
            << " scale=" << scale << std::endl;
}

TEST(NamProcessCovariance, PropagationFrequencyCharacterization)
{
  const double T = 0.2;
  const double sigma = 0.5;
  const double var_a = sigma * sigma;
  std::cout << "NAM_A2A4A_PROP_FREQ:" << std::endl;
  for (double dt : {0.2, 0.1, 0.05, 0.025}) {
    // Equal intervals covering T; per-interval independent accel noise.
    // Undamped velocity: each step adds Var += σ² dt²; N = T/dt steps → σ² T dt
    const int N = static_cast<int>(std::lround(T / dt));
    const double var_v_expected = var_a * T * dt;
    const double var_v_accum = static_cast<double>(N) * var_a * dt * dt;
    EXPECT_NEAR(var_v_accum, var_v_expected, 1e-12);
    std::cout << "  T=" << T << " dt=" << dt << " var_a=" << var_a
              << " Var(delta_v)=" << var_v_accum << std::endl;
  }
}

TEST(NamProcessNoise, InvalidInputsNoPartialMutation)
{
  arma::mat Gsent(kNavStateDim, kNoiseDim, arma::fill::ones);
  arma::mat G = Gsent;
  const auto ok =
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
  MotionModelConfig cfg;

  EXPECT_FALSE(compute_navigation_noise_jacobian(ok, -0.1, cfg, G));
  EXPECT_TRUE(arma::approx_equal(G, Gsent, "absdiff", 0.0));

  NavigationState out = ok;
  out.x.fill(9.0);
  AccelerationDisturbance bad_n(arma::vec(5, arma::fill::zeros));
  EXPECT_FALSE(predict_navigation_state_with_acceleration(
    ok, bad_n, 0.1, cfg, out));
  EXPECT_NEAR(out.x(0), 9.0, 0.0);

  arma::mat Qsent(kNavStateDim, kNavStateDim, arma::fill::ones);
  arma::mat Qd = Qsent;
  AccelerationNoiseConfig ncfg;
  ncfg.sigma_accel = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(
    compute_navigation_process_covariance(ok, 0.1, cfg, ncfg, Qd));
  EXPECT_TRUE(arma::approx_equal(Qd, Qsent, "absdiff", 0.0));
}

TEST(NamProcessNoise, ReportMeasuredMaxima)
{
  std::cout << "NAM_A2A4A_MAX_B_ERR=" << g_max_b_err << std::endl;
  std::cout << "NAM_A2A4A_MAX_ZERO_DIST=" << g_max_zero_dist << std::endl;
  std::cout << "NAM_A2A4A_MAX_CONST_AXIS_ATT=" << g_max_const_axis_att
            << std::endl;
  std::cout << "NAM_A2A4A_MAX_G=" << g_max_G << std::endl;
  std::cout << "NAM_A2A4A_MAX_G_QALPHA=" << g_max_G_qalpha << std::endl;
  std::cout << "NAM_A2A4A_MAX_G_WALPHA=" << g_max_G_walpha << std::endl;
  std::cout << "NAM_A2A4A_MAX_G_PACCEL=" << g_max_G_paccel << std::endl;
  std::cout << "NAM_A2A4A_MAX_G_VACCEL=" << g_max_G_vaccel << std::endl;
  std::cout << "NAM_A2A4A_MAX_F_REG=" << g_max_F_reg << std::endl;
  std::cout << "NAM_A2A4A_MAX_TANGENT=" << g_max_tangent << std::endl;
  std::cout << "NAM_A2A4A_MAX_MC_REL=" << g_max_mc_rel << std::endl;
  EXPECT_GE(g_max_G, 0.0);
}
