/**
 * NAM-A2a.2: closed-form nominal free-motion navigation transition.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "navigation_model.hpp"
#include "quaternion_math.hpp"

using nam::MotionModelConfig;
using nam::NavigationState;
using nam::decay;
using nam::integrated_decay;
using nam::kNavStateDim;
using nam::predict_navigation_state;
using nam::quat_align_sign;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::rotation_matrix_WB;

namespace
{

constexpr double kAbsTol = 1e-12;
constexpr double kPosTol = 1e-11;
constexpr double kVelTol = 1e-12;
constexpr double kAttTol = 1e-10;
constexpr double kNormTol = 1e-12;
constexpr double kSubstepTol = 1e-9;
constexpr double kRk4Tol = 5e-7;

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

double max_abs_vec(const arma::vec & a, const arma::vec & b)
{
  return arma::abs(a - b).max();
}

// Sign-invariant attitude error via rotation matrices: ||R_a − R_b||_F / √2.
double attitude_error(const arma::vec::fixed<4> & qa, const arma::vec::fixed<4> & qb)
{
  arma::mat::fixed<3, 3> Ra, Rb;
  EXPECT_TRUE(rotation_matrix_WB(qa, Ra));
  EXPECT_TRUE(rotation_matrix_WB(qb, Rb));
  return arma::norm(Ra - Rb, "fro") / std::sqrt(2.0);
}

// Independent Rodrigues body→world incremental rotation: R_delta for phi.
bool rodrigues_R(const arma::vec::fixed<3> & phi, arma::mat::fixed<3, 3> & R)
{
  const double th = arma::norm(phi);
  arma::mat::fixed<3, 3> I;
  I.eye();
  if (th < 1e-14) {
    R = I;
    return true;
  }
  const arma::vec::fixed<3> u = phi / th;
  const arma::mat::fixed<3, 3> K = nam::skew3(u);
  R = I + std::sin(th) * K + (1.0 - std::cos(th)) * (K * K);
  return true;
}

// Continuous-time right-hand side for test-only RK4 reference.
void continuous_rhs(
  const arma::vec & x, const MotionModelConfig & cfg, arma::vec & xdot)
{
  xdot.set_size(kNavStateDim);
  xdot.zeros();
  const arma::vec::fixed<4> q = x.subvec(0, 3);
  const arma::vec::fixed<3> w = x.subvec(4, 6);
  const arma::vec::fixed<3> v = x.subvec(10, 12);

  // q_dot = 0.5 * q ⊗ [0, w]
  const arma::vec::fixed<4> w_quat({0.0, w(0), w(1), w(2)});
  const arma::vec::fixed<4> qdot = 0.5 * quat_multiply(q, w_quat);
  xdot.subvec(0, 3) = qdot;
  xdot.subvec(4, 6) = -cfg.lambda_omega * w;
  xdot.subvec(7, 9) = v;
  xdot.subvec(10, 12) = -cfg.lambda_v * v;
}

NavigationState rk4_integrate(
  const NavigationState & x0, double dt, const MotionModelConfig & cfg, int steps)
{
  arma::vec x = x0.x;
  const double h = dt / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    arma::vec k1, k2, k3, k4;
    continuous_rhs(x, cfg, k1);
    continuous_rhs(x + 0.5 * h * k1, cfg, k2);
    continuous_rhs(x + 0.5 * h * k2, cfg, k3);
    continuous_rhs(x + h * k3, cfg, k4);
    x += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    // Keep quaternion near unit for the continuous reference integrator.
    arma::vec::fixed<4> qn;
    EXPECT_TRUE(quat_normalize(x.subvec(0, 3), qn));
    x.subvec(0, 3) = qn;
  }
  return NavigationState(x);
}

double g_max_pos = 0.0;
double g_max_vel = 0.0;
double g_max_omega = 0.0;
double g_max_att = 0.0;
double g_max_norm = 0.0;
double g_max_substep = 0.0;
double g_max_rk4 = 0.0;

void track_pos(double e) { g_max_pos = std::max(g_max_pos, e); }
void track_vel(double e) { g_max_vel = std::max(g_max_vel, e); }
void track_omega(double e) { g_max_omega = std::max(g_max_omega, e); }
void track_att(double e) { g_max_att = std::max(g_max_att, e); }
void track_norm(double e) { g_max_norm = std::max(g_max_norm, std::abs(e - 1.0)); }
void track_sub(double e) { g_max_substep = std::max(g_max_substep, e); }
void track_rk4(double e) { g_max_rk4 = std::max(g_max_rk4, e); }

}  // namespace

TEST(NamDecayHelpers, ZeroAndSmallDamping)
{
  EXPECT_NEAR(decay(0.0, 1.5), 1.0, 0.0);
  EXPECT_NEAR(integrated_decay(0.0, 1.5), 1.5, 0.0);

  const double lam = 1e-10;
  const double dt = 0.2;
  // Continuity toward undamped limit; double-precision residual ~ O(λ² dt³).
  EXPECT_NEAR(integrated_decay(lam, dt), dt, 1e-11);
  EXPECT_NEAR(decay(lam, dt), 1.0 - lam * dt, 1e-12);

  const double lam2 = 0.5;
  EXPECT_NEAR(decay(lam2, dt), std::exp(-lam2 * dt), kAbsTol);
  EXPECT_NEAR(
    integrated_decay(lam2, dt),
    (1.0 - std::exp(-lam2 * dt)) / lam2,
    kAbsTol);
}

TEST(NamNavModel, ZeroMotion)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.3, -0.2, 0.4), q));
  const auto prior = make_state(q, v3(0, 0, 0), v3(1, 2, 3), v3(0, 0, 0));

  for (double lam : {0.0, 0.7}) {
    MotionModelConfig cfg;
    cfg.lambda_omega = lam;
    cfg.lambda_v = lam;
    NavigationState pred;
    ASSERT_TRUE(predict_navigation_state(prior, 1.25, cfg, pred));
    EXPECT_LT(attitude_error(pred.quaternion(), prior.quaternion()), kAttTol);
    EXPECT_LT(max_abs_vec(pred.position_world(), prior.position_world()), kPosTol);
    EXPECT_LT(max_abs_vec(pred.omega_body(), v3(0, 0, 0)), kVelTol);
    EXPECT_LT(max_abs_vec(pred.velocity_world(), v3(0, 0, 0)), kVelTol);
    track_norm(arma::norm(pred.quaternion()));
  }
}

TEST(NamNavModel, ZeroInterval)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, 0.2, -0.05), q));
  const auto prior =
    make_state(q, v3(0.5, -0.1, 0.2), v3(4, 5, 6), v3(-1, 2, 0.5));
  MotionModelConfig cfg;
  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(prior, 0.0, cfg, pred));
  EXPECT_LT(attitude_error(pred.quaternion(), prior.quaternion()), kAttTol);
  EXPECT_LT(max_abs_vec(pred.x, prior.x), kAbsTol);

  // Nonunit but normalizable prior: dt=0 normalizes quaternion.
  auto nonunit = prior;
  nonunit.set_quaternion(q4(2, 0, 0, 0));
  NavigationState pred_nu;
  ASSERT_TRUE(predict_navigation_state(nonunit, 0.0, cfg, pred_nu));
  EXPECT_NEAR(arma::norm(pred_nu.quaternion()), 1.0, kNormTol);
  EXPECT_NEAR(pred_nu.quaternion()(0), 1.0, kAbsTol);
}

TEST(NamNavModel, UndampedLinearMotion)
{
  MotionModelConfig cfg;
  const auto prior =
    make_state(quat_identity(), v3(0, 0, 0), v3(1, -2, 3), v3(0.5, 1.5, -0.25));
  for (double dt : {0.1, 0.5, 2.0}) {
    NavigationState pred;
    ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));
    const arma::vec::fixed<3> p_exp =
      prior.position_world() + dt * prior.velocity_world();
    const double ep = max_abs_vec(pred.position_world(), p_exp);
    const double ev = max_abs_vec(pred.velocity_world(), prior.velocity_world());
    track_pos(ep);
    track_vel(ev);
    EXPECT_LT(ep, kPosTol);
    EXPECT_LT(ev, kVelTol);
  }
}

TEST(NamNavModel, TranslationIndependentOfAttitude)
{
  MotionModelConfig cfg;
  cfg.lambda_v = 0.3;
  const auto p = v3(10, -4, 2);
  const auto v = v3(1.2, -0.7, 0.4);
  arma::vec::fixed<4> q_a, q_b;
  ASSERT_TRUE(quat_exp_map(v3(0.5, 0.1, -0.2), q_a));
  ASSERT_TRUE(quat_exp_map(v3(-1.0, 0.8, 0.3), q_b));
  const auto sa =
    make_state(q_a, v3(0.4, -0.2, 0.9), p, v);
  const auto sb =
    make_state(q_b, v3(-1.5, 0.0, 0.2), p, v);

  NavigationState pa, pb;
  ASSERT_TRUE(predict_navigation_state(sa, 0.75, cfg, pa));
  ASSERT_TRUE(predict_navigation_state(sb, 0.75, cfg, pb));
  EXPECT_LT(max_abs_vec(pa.position_world(), pb.position_world()), kPosTol);
  EXPECT_LT(max_abs_vec(pa.velocity_world(), pb.velocity_world()), kVelTol);
  // Attitudes differ — would fail if body-frame velocity were used.
  EXPECT_GT(attitude_error(pa.quaternion(), pb.quaternion()), 0.1);
}

TEST(NamNavModel, UndampedAngularRightComposition)
{
  MotionModelConfig cfg;
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.2, -0.4, 0.1), q0));
  const auto omega = v3(0.0, 0.0, 0.8);
  const double dt = 0.5;
  const auto prior = make_state(q0, omega, v3(0, 0, 0), v3(0, 0, 0));
  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));

  EXPECT_LT(max_abs_vec(pred.omega_body(), omega), kVelTol);
  track_omega(max_abs_vec(pred.omega_body(), omega));

  // Independent geometric reference: R⁺ = R⁻ R(φ), φ = ω dt.
  arma::mat::fixed<3, 3> R0, Rd, R_exp, R_pred;
  ASSERT_TRUE(rotation_matrix_WB(q0, R0));
  ASSERT_TRUE(rodrigues_R(omega * dt, Rd));
  R_exp = R0 * Rd;
  ASSERT_TRUE(rotation_matrix_WB(pred.quaternion(), R_pred));
  const double e_att = arma::norm(R_pred - R_exp, "fro") / std::sqrt(2.0);
  track_att(e_att);
  EXPECT_LT(e_att, kAttTol);

  // Noncommuting: initial and incremental about different axes.
  const auto omega2 = v3(0.3, -0.5, 0.2);
  const auto prior2 = make_state(q0, omega2, v3(0, 0, 0), v3(0, 0, 0));
  NavigationState pred2;
  ASSERT_TRUE(predict_navigation_state(prior2, 0.4, cfg, pred2));
  ASSERT_TRUE(rodrigues_R(omega2 * 0.4, Rd));
  ASSERT_TRUE(rotation_matrix_WB(q0, R0));
  R_exp = R0 * Rd;
  ASSERT_TRUE(rotation_matrix_WB(pred2.quaternion(), R_pred));
  EXPECT_LT(arma::norm(R_pred - R_exp, "fro") / std::sqrt(2.0), kAttTol);
}

TEST(NamNavModel, DampedLinearUsesPriorVelocity)
{
  MotionModelConfig cfg;
  cfg.lambda_v = 0.8;
  const double dt = 1.25;
  const auto v0 = v3(2.0, -1.0, 0.5);
  const auto p0 = v3(1.0, 2.0, 3.0);
  const auto prior = make_state(quat_identity(), v3(0, 0, 0), p0, v0);
  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));

  const double dv = std::exp(-cfg.lambda_v * dt);
  const double av = (1.0 - std::exp(-cfg.lambda_v * dt)) / cfg.lambda_v;
  const arma::vec::fixed<3> v_exp = dv * v0;
  const arma::vec::fixed<3> p_exp = p0 + av * v0;
  // Would fail if position used v_next: p0 + av * v_next.
  const arma::vec::fixed<3> p_wrong = p0 + av * v_exp;

  track_vel(max_abs_vec(pred.velocity_world(), v_exp));
  track_pos(max_abs_vec(pred.position_world(), p_exp));
  EXPECT_LT(max_abs_vec(pred.velocity_world(), v_exp), kVelTol);
  EXPECT_LT(max_abs_vec(pred.position_world(), p_exp), kPosTol);
  EXPECT_GT(max_abs_vec(pred.position_world(), p_wrong), 0.1);
}

TEST(NamNavModel, DampedAngularUsesPriorOmega)
{
  MotionModelConfig cfg;
  cfg.lambda_omega = 1.2;
  const double dt = 0.6;
  const auto omega0 = v3(0.5, -0.2, 0.3);
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.1, 0.0, -0.2), q0));
  const auto prior = make_state(q0, omega0, v3(0, 0, 0), v3(0, 0, 0));
  NavigationState pred;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));

  const double dw = std::exp(-cfg.lambda_omega * dt);
  const double aw =
    (1.0 - std::exp(-cfg.lambda_omega * dt)) / cfg.lambda_omega;
  const arma::vec::fixed<3> w_exp = dw * omega0;
  track_omega(max_abs_vec(pred.omega_body(), w_exp));
  EXPECT_LT(max_abs_vec(pred.omega_body(), w_exp), kVelTol);
  // Axis preserved.
  EXPECT_NEAR(
    arma::norm(arma::cross(pred.omega_body(), omega0)), 0.0, 1e-12);

  arma::mat::fixed<3, 3> R0, Rd, R_exp, R_pred;
  ASSERT_TRUE(rotation_matrix_WB(q0, R0));
  ASSERT_TRUE(rodrigues_R(aw * omega0, Rd));
  R_exp = R0 * Rd;
  ASSERT_TRUE(rotation_matrix_WB(pred.quaternion(), R_pred));
  const double e_att = arma::norm(R_pred - R_exp, "fro") / std::sqrt(2.0);
  track_att(e_att);
  EXPECT_LT(e_att, kAttTol);

  // Wrong if integrated with omega_next:
  ASSERT_TRUE(rodrigues_R(aw * w_exp, Rd));
  const arma::mat::fixed<3, 3> R_wrong = R0 * Rd;
  EXPECT_GT(arma::norm(R_pred - R_wrong, "fro"), 1e-3);
}

TEST(NamNavModel, IndependentDamping)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.2, 0.3, -0.1), q0));
  const auto prior =
    make_state(q0, v3(0.4, -0.1, 0.2), v3(1, 2, 3), v3(0.5, -0.5, 0.25));
  const double dt = 0.8;

  MotionModelConfig base;
  base.lambda_omega = 0.5;
  base.lambda_v = 0.7;
  NavigationState ref;
  ASSERT_TRUE(predict_navigation_state(prior, dt, base, ref));

  MotionModelConfig only_w = base;
  only_w.lambda_omega = 1.5;
  NavigationState a;
  ASSERT_TRUE(predict_navigation_state(prior, dt, only_w, a));
  EXPECT_LT(max_abs_vec(a.position_world(), ref.position_world()), kPosTol);
  EXPECT_LT(max_abs_vec(a.velocity_world(), ref.velocity_world()), kVelTol);
  EXPECT_GT(max_abs_vec(a.omega_body(), ref.omega_body()), 1e-3);

  MotionModelConfig only_v = base;
  only_v.lambda_v = 1.9;
  NavigationState b;
  ASSERT_TRUE(predict_navigation_state(prior, dt, only_v, b));
  EXPECT_LT(attitude_error(b.quaternion(), ref.quaternion()), kAttTol);
  EXPECT_LT(max_abs_vec(b.omega_body(), ref.omega_body()), kVelTol);
  EXPECT_GT(max_abs_vec(b.position_world(), ref.position_world()), 1e-3);
}

TEST(NamNavModel, SmallDampingContinuity)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.15, -0.05, 0.25), q0));
  const auto prior =
    make_state(q0, v3(0.3, 0.1, -0.2), v3(2, -1, 0.5), v3(1.0, 0.2, -0.4));
  const double dt = 0.5;

  MotionModelConfig undamped;
  NavigationState x0;
  ASSERT_TRUE(predict_navigation_state(prior, dt, undamped, x0));

  for (double lam : {0.0, 1e-12, 1e-8, 1e-4, 0.05, 0.5, 2.0}) {
    MotionModelConfig cfg;
    cfg.lambda_omega = lam;
    cfg.lambda_v = lam;
    NavigationState pred;
    ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));
    if (lam <= 1e-8) {
      EXPECT_LT(attitude_error(pred.quaternion(), x0.quaternion()), 1e-7);
      EXPECT_LT(max_abs_vec(pred.position_world(), x0.position_world()), 1e-7);
    }
    // Closed form vs truncated series for tiny λdt: a ≈ dt − λ dt²/2
    if (lam > 0.0 && lam * dt < 1e-4) {
      const double a_series = dt - 0.5 * lam * dt * dt;
      EXPECT_NEAR(integrated_decay(lam, dt), a_series, 1e-9);
    }
  }
}

TEST(NamNavModel, NominalSubstepConsistency)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.4, -0.2, 0.15), q0));
  const auto prior =
    make_state(q0, v3(0.25, -0.4, 0.1), v3(-2, 3, 1), v3(0.8, -0.3, 0.5));

  struct Case {
    MotionModelConfig cfg;
    std::vector<double> steps;
  };
  const Case cases[] = {
    {MotionModelConfig{}, {0.2, 0.2, 0.2, 0.2, 0.2}},
    {MotionModelConfig{}, {0.1, 0.3, 0.6}},
    {[] {
       MotionModelConfig c;
       c.lambda_omega = 0.9;
       return c;
     }(),
     {0.15, 0.15, 0.15, 0.15}},
    {[] {
       MotionModelConfig c;
       c.lambda_v = 1.1;
       return c;
     }(),
     {0.25, 0.5, 0.25}},
    {[] {
       MotionModelConfig c;
       c.lambda_omega = 0.4;
       c.lambda_v = 0.6;
       return c;
     }(),
     {0.1, 0.2, 0.3, 0.15, 0.25}},
  };

  for (const Case & c : cases) {
    double dt_total = 0.0;
    for (double s : c.steps) {
      dt_total += s;
    }
    NavigationState full;
    ASSERT_TRUE(predict_navigation_state(prior, dt_total, c.cfg, full));

    NavigationState cur = prior;
    for (double s : c.steps) {
      NavigationState nxt;
      ASSERT_TRUE(predict_navigation_state(cur, s, c.cfg, nxt));
      cur = nxt;
    }

    const double ep = max_abs_vec(cur.position_world(), full.position_world());
    const double ev = max_abs_vec(cur.velocity_world(), full.velocity_world());
    const double ew = max_abs_vec(cur.omega_body(), full.omega_body());
    const double ea = attitude_error(cur.quaternion(), full.quaternion());
    track_sub(std::max(std::max(ep, ev), std::max(ew, ea)));
    EXPECT_LT(ep, kSubstepTol);
    EXPECT_LT(ev, kSubstepTol);
    EXPECT_LT(ew, kSubstepTol);
    EXPECT_LT(ea, kSubstepTol);
  }
}

TEST(NamNavModel, QuaternionSignAndNorm)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.7, 0.1, -0.3), q));
  const auto prior =
    make_state(q, v3(0.2, 0.3, -0.1), v3(0, 0, 0), v3(0, 0, 0));
  const auto prior_neg =
    make_state(-q, prior.omega_body(), prior.position_world(), prior.velocity_world());
  MotionModelConfig cfg;
  NavigationState a, b;
  ASSERT_TRUE(predict_navigation_state(prior, 0.35, cfg, a));
  ASSERT_TRUE(predict_navigation_state(prior_neg, 0.35, cfg, b));
  EXPECT_LT(attitude_error(a.quaternion(), b.quaternion()), kAttTol);
  // Sign not unconditionally canonicalized to +w.
  EXPECT_TRUE(
    std::abs(a.quaternion()(0) + prior.quaternion()(0)) > 1e-6 ||
    arma::dot(a.quaternion(), prior.quaternion()) > 0.0);

  NavigationState cur = prior;
  for (int i = 0; i < 50; ++i) {
    NavigationState nxt;
    ASSERT_TRUE(predict_navigation_state(cur, 0.05, cfg, nxt));
    track_norm(arma::norm(nxt.quaternion()));
    EXPECT_NEAR(arma::norm(nxt.quaternion()), 1.0, 1e-10);
    cur = nxt;
  }
}

TEST(NamNavModel, IndependentRk4Reference)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(v3(0.25, -0.15, 0.4), q0));
  const auto prior =
    make_state(q0, v3(0.3, -0.25, 0.15), v3(1.5, -0.8, 2.0), v3(0.6, 0.1, -0.3));
  const double dt = 0.4;

  const MotionModelConfig cases[] = {
    {},
    [] {
      MotionModelConfig c;
      c.lambda_omega = 0.7;
      c.lambda_v = 0.0;
      return c;
    }(),
    [] {
      MotionModelConfig c;
      c.lambda_omega = 0.0;
      c.lambda_v = 0.9;
      return c;
    }(),
    [] {
      MotionModelConfig c;
      c.lambda_omega = 0.5;
      c.lambda_v = 0.8;
      return c;
    }(),
  };

  for (const MotionModelConfig & cfg : cases) {
    NavigationState closed;
    ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, closed));
    // Test-only RK4 of the continuous model (h = dt/400).
    const NavigationState rk = rk4_integrate(prior, dt, cfg, 400);
    const double ep = max_abs_vec(closed.position_world(), rk.position_world());
    const double ev = max_abs_vec(closed.velocity_world(), rk.velocity_world());
    const double ew = max_abs_vec(closed.omega_body(), rk.omega_body());
    const double ea = attitude_error(closed.quaternion(), rk.quaternion());
    const double e = std::max(std::max(ep, ev), std::max(ew, ea));
    track_rk4(e);
    EXPECT_LT(ep, kRk4Tol);
    EXPECT_LT(ev, kRk4Tol);
    EXPECT_LT(ew, kRk4Tol);
    EXPECT_LT(ea, kRk4Tol);
  }
}

TEST(NamNavModel, InvalidInputsNoPartialMutation)
{
  const auto prior =
    make_state(quat_identity(), v3(1, 0, 0), v3(1, 2, 3), v3(0.1, 0.2, 0.3));
  NavigationState out = prior;
  out.set_position_world(v3(99, 99, 99));
  const NavigationState sentinel = out;

  MotionModelConfig cfg;
  EXPECT_FALSE(predict_navigation_state(prior, -0.1, cfg, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  EXPECT_FALSE(predict_navigation_state(
    prior, std::numeric_limits<double>::quiet_NaN(), cfg, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  cfg.lambda_v = -1.0;
  EXPECT_FALSE(predict_navigation_state(prior, 0.2, cfg, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  cfg = MotionModelConfig{};
  cfg.lambda_omega = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(predict_navigation_state(prior, 0.2, cfg, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  NavigationState bad_dim(arma::vec(4, arma::fill::zeros));
  bad_dim.x(0) = 1.0;
  EXPECT_FALSE(predict_navigation_state(bad_dim, 0.2, MotionModelConfig{}, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  auto nonfinite = prior;
  nonfinite.x(8) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(predict_navigation_state(nonfinite, 0.2, MotionModelConfig{}, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  auto zero_q = prior;
  zero_q.set_quaternion(q4(0, 0, 0, 0));
  EXPECT_FALSE(predict_navigation_state(zero_q, 0.2, MotionModelConfig{}, out));
  EXPECT_TRUE(arma::approx_equal(out.x, sentinel.x, "absdiff", 0.0));

  // Prior itself never mutated.
  EXPECT_NEAR(prior.position_world()(0), 1.0, 0.0);
}

TEST(NamNavModel, SeededRandomFixtures)
{
  std::mt19937 rng(20261217);
  std::normal_distribution<double> nd(0.0, 1.0);
  std::uniform_real_distribution<double> ud(0.05, 1.0);
  std::uniform_real_distribution<double> ld(0.0, 1.5);

  for (int i = 0; i < 30; ++i) {
    arma::vec::fixed<3> phi, w, p, v;
    for (int k = 0; k < 3; ++k) {
      phi(k) = 0.5 * nd(rng);
      w(k) = 0.8 * nd(rng);
      p(k) = 5.0 * nd(rng);
      v(k) = 2.0 * nd(rng);
    }
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    const auto prior = make_state(q, w, p, v);
    MotionModelConfig cfg;
    cfg.lambda_omega = ld(rng);
    cfg.lambda_v = ld(rng);
    const double dt = ud(rng);

    NavigationState pred;
    ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));
    track_norm(arma::norm(pred.quaternion()));
    EXPECT_TRUE(pred.is_finite());
    EXPECT_NEAR(arma::norm(pred.quaternion()), 1.0, 1e-10);

    // Attitude independence of translation under world-frame v.
    arma::vec::fixed<4> q2;
    ASSERT_TRUE(quat_exp_map(v3(nd(rng), nd(rng), nd(rng)), q2));
    const auto prior2 = make_state(q2, v3(nd(rng), nd(rng), nd(rng)), p, v);
    NavigationState pred2;
    ASSERT_TRUE(predict_navigation_state(prior2, dt, cfg, pred2));
    EXPECT_LT(
      max_abs_vec(pred.position_world(), pred2.position_world()), kPosTol);
  }

  std::cout << "NAM_A2A2_MAX_POS_ERR=" << g_max_pos << std::endl;
  std::cout << "NAM_A2A2_MAX_VEL_ERR=" << g_max_vel << std::endl;
  std::cout << "NAM_A2A2_MAX_OMEGA_ERR=" << g_max_omega << std::endl;
  std::cout << "NAM_A2A2_MAX_ATT_ERR=" << g_max_att << std::endl;
  std::cout << "NAM_A2A2_MAX_NORM_ERR=" << g_max_norm << std::endl;
  std::cout << "NAM_A2A2_MAX_SUBSTEP_ERR=" << g_max_substep << std::endl;
  std::cout << "NAM_A2A2_MAX_RK4_ERR=" << g_max_rk4 << std::endl;
}
