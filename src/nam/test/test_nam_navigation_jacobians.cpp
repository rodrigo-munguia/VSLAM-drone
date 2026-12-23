/**
 * NAM-A2a.3: analytical discrete navigation Jacobian and independent FD checks.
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
#include "quaternion_math.hpp"

using nam::MotionModelConfig;
using nam::NavigationState;
using nam::compute_navigation_transition_jacobian;
using nam::decay;
using nam::integrated_decay;
using nam::kExpMapSmallAngle;
using nam::kNavStateDim;
using nam::kOmegaIdx0;
using nam::kPosIdx0;
using nam::kQuatIdx0;
using nam::kVelIdx0;
using nam::predict_navigation_state;
using nam::quat_exp_map;
using nam::quat_exp_map_jacobian;
using nam::quat_identity;
using nam::quat_left_multiply_matrix;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::quat_right_multiply_matrix;

namespace
{

// FD / comparison tolerances (double precision; justified vs A2a.1 kFdAbsTol~1e-8).
constexpr double kFdEpsQuat = 1e-8;
constexpr double kFdEpsOmega = 1e-7;
constexpr double kFdEpsPos = 1e-6;
constexpr double kFdEpsVel = 1e-6;
constexpr double kFdAbsTol = 5e-8;
constexpr double kFdRelTol = 5e-7;
constexpr double kStructTol = 1e-12;
constexpr double kComposeTol = 1e-9;
constexpr double kRadialTol = 1e-9;

// Tracked maxima for the report.
double g_max_du_dq = 0.0;
double g_max_du_dr = 0.0;
double g_max_j_exp = 0.0;
double g_max_F = 0.0;
double g_max_F_qq = 0.0;
double g_max_F_qomega = 0.0;
double g_max_prior_ok = 0.0;
double g_max_prior_wrong = 0.0;
double g_max_compose = 0.0;
double g_max_zero_dt = 0.0;
double g_max_radial = 0.0;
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

double max_abs_mat(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double scaled_rel_err(const arma::mat & A, const arma::mat & B)
{
  const double abs_err = max_abs_mat(A, B);
  const double scale = std::max(1.0, arma::abs(B).max());
  return abs_err / scale;
}

bool fd_quat_multiply_left(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & r,
  double eps,
  arma::mat::fixed<4, 4> & J)
{
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> qp = q;
    arma::vec::fixed<4> qm = q;
    qp(j) += eps;
    qm(j) -= eps;
    const arma::vec::fixed<4> up = quat_multiply(qp, r);
    const arma::vec::fixed<4> um = quat_multiply(qm, r);
    J.col(j) = (up - um) / (2.0 * eps);
  }
  return true;
}

bool fd_quat_multiply_right(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<4> & r,
  double eps,
  arma::mat::fixed<4, 4> & J)
{
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> rp = r;
    arma::vec::fixed<4> rm = r;
    rp(j) += eps;
    rm(j) -= eps;
    const arma::vec::fixed<4> up = quat_multiply(q, rp);
    const arma::vec::fixed<4> um = quat_multiply(q, rm);
    J.col(j) = (up - um) / (2.0 * eps);
  }
  return true;
}

bool fd_quat_exp_map(
  const arma::vec::fixed<3> & phi,
  double eps,
  arma::mat::fixed<4, 3> & J)
{
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> pp = phi;
    arma::vec::fixed<3> pm = phi;
    pp(j) += eps;
    pm(j) -= eps;
    arma::vec::fixed<4> qp, qm;
    if (!quat_exp_map(pp, qp) || !quat_exp_map(pm, qm)) {
      return false;
    }
    J.col(j) = (qp - qm) / (2.0 * eps);
  }
  return true;
}

// Component-wise central FD of predict_navigation_state (additive direct-state).
bool fd_transition_jacobian(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & cfg,
  arma::mat & J_out)
{
  J_out.set_size(kNavStateDim, kNavStateDim);
  J_out.zeros();

  auto eps_for = [](int j) {
    if (j < 4) {
      return kFdEpsQuat;
    }
    if (j < 7) {
      return kFdEpsOmega;
    }
    if (j < 10) {
      return kFdEpsPos;
    }
    return kFdEpsVel;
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
    J_out.col(j) = (fp.x - fm.x) / (2.0 * eps);
  }
  return true;
}

void track_block_errors(const arma::mat & Fa, const arma::mat & Fn)
{
  g_max_F = std::max(g_max_F, max_abs_mat(Fa, Fn));
  g_max_F_qq = std::max(
    g_max_F_qq, max_abs_mat(Fa.submat(0, 0, 3, 3), Fn.submat(0, 0, 3, 3)));
  g_max_F_qomega = std::max(
    g_max_F_qomega, max_abs_mat(Fa.submat(0, 4, 3, 6), Fn.submat(0, 4, 3, 6)));
}

bool check_F_vs_fd(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & cfg,
  const char * label)
{
  arma::mat Fa, Fn;
  if (!compute_navigation_transition_jacobian(prior, dt, cfg, Fa)) {
    ADD_FAILURE() << "analytical F failed: " << label;
    return false;
  }
  if (!fd_transition_jacobian(prior, dt, cfg, Fn)) {
    ADD_FAILURE() << "FD F failed: " << label;
    return false;
  }
  track_block_errors(Fa, Fn);
  const double abs_err = max_abs_mat(Fa, Fn);
  const double rel_err = scaled_rel_err(Fa, Fn);
  EXPECT_LT(abs_err, kFdAbsTol) << label << " abs=" << abs_err;
  EXPECT_LT(rel_err, kFdRelTol) << label << " rel=" << rel_err;
  return abs_err < kFdAbsTol;
}

}  // namespace

// ---------------------------------------------------------------------------
// Quaternion multiplication derivatives
// ---------------------------------------------------------------------------

TEST(NamQuatMultiplyJacobian, LeftAndRightFiniteDifferences)
{
  struct Case {
    const char * name;
    arma::vec::fixed<4> q;
    arma::vec::fixed<4> r;
  };
  const Case cases[] = {
    {"identity", quat_identity(), quat_identity()},
    {"unit_noncommuting", q4(0.5, 0.5, 0.5, 0.5), q4(0.6, 0.0, 0.8, 0.0)},
    {"nonunit", q4(2.0, -1.0, 0.5, 0.25), q4(0.5, 1.5, -0.5, 2.0)},
    {"negative_rep", q4(-0.5, -0.5, -0.5, -0.5), q4(0.0, 1.0, 0.0, 0.0)},
  };

  for (const Case & c : cases) {
    const arma::mat::fixed<4, 4> R_an = quat_right_multiply_matrix(c.r);
    const arma::mat::fixed<4, 4> L_an = quat_left_multiply_matrix(c.q);
    arma::mat::fixed<4, 4> R_fd, L_fd;
    ASSERT_TRUE(fd_quat_multiply_left(c.q, c.r, kFdEpsQuat, R_fd));
    ASSERT_TRUE(fd_quat_multiply_right(c.q, c.r, kFdEpsQuat, L_fd));

    // ∂u/∂q = R_mult(r),  ∂u/∂r = L(q)
    const double e_q = max_abs_mat(R_an, R_fd);
    const double e_r = max_abs_mat(L_an, L_fd);
    g_max_du_dq = std::max(g_max_du_dq, e_q);
    g_max_du_dr = std::max(g_max_du_dr, e_r);
    EXPECT_LT(e_q, kFdAbsTol) << c.name << " du/dq";
    EXPECT_LT(e_r, kFdAbsTol) << c.name << " du/dr";

    // Algebraic identity: u = L q = R r wait — u = L(q)r = R(r)q
    const arma::vec::fixed<4> u = quat_multiply(c.q, c.r);
    EXPECT_LT(arma::norm(L_an * c.r - u), 1e-14) << c.name;
    EXPECT_LT(arma::norm(R_an * c.q - u), 1e-14) << c.name;

    // Second epsilon
    arma::mat::fixed<4, 4> R_fd2, L_fd2;
    ASSERT_TRUE(fd_quat_multiply_left(c.q, c.r, 1e-7, R_fd2));
    ASSERT_TRUE(fd_quat_multiply_right(c.q, c.r, 1e-7, L_fd2));
    EXPECT_LT(max_abs_mat(R_an, R_fd2), 5e-7) << c.name;
    EXPECT_LT(max_abs_mat(L_an, L_fd2), 5e-7) << c.name;
  }

  std::mt19937 rng(20261217);
  std::normal_distribution<double> nd(0.0, 1.0);
  for (int i = 0; i < 30; ++i) {
    arma::vec::fixed<4> q, r;
    for (int k = 0; k < 4; ++k) {
      q(k) = nd(rng);
      r(k) = nd(rng);
    }
    const arma::mat::fixed<4, 4> R_an = quat_right_multiply_matrix(r);
    const arma::mat::fixed<4, 4> L_an = quat_left_multiply_matrix(q);
    arma::mat::fixed<4, 4> R_fd, L_fd;
    ASSERT_TRUE(fd_quat_multiply_left(q, r, kFdEpsQuat, R_fd));
    ASSERT_TRUE(fd_quat_multiply_right(q, r, kFdEpsQuat, L_fd));
    g_max_du_dq = std::max(g_max_du_dq, max_abs_mat(R_an, R_fd));
    g_max_du_dr = std::max(g_max_du_dr, max_abs_mat(L_an, L_fd));
    EXPECT_LT(max_abs_mat(R_an, R_fd), kFdAbsTol) << "rand du/dq " << i;
    EXPECT_LT(max_abs_mat(L_an, L_fd), kFdAbsTol) << "rand du/dr " << i;
  }
}

// ---------------------------------------------------------------------------
// Exponential-map Jacobian
// ---------------------------------------------------------------------------

TEST(NamQuatExpMapJacobian, FiniteDifferencesAcrossBranches)
{
  struct Case {
    const char * name;
    arma::vec::fixed<3> phi;
    bool near_branch;
  };
  const double thr = kExpMapSmallAngle;
  const Case cases[] = {
    {"exact_zero", v3(0, 0, 0), false},
    {"very_small", v3(1e-12, -2e-12, 5e-13), false},
    {"inside_series", v3(0.3 * thr, 0.2 * thr, -0.1 * thr), false},
    {"near_below", v3(0.9 * thr, 0, 0), true},
    {"near_above", v3(1.1 * thr, 0, 0), true},
    {"moderate_x", v3(0.4, 0, 0), false},
    {"moderate_3d", v3(0.3, -0.2, 0.5), false},
    {"large_axis", v3(2.5, 0, 0), false},
    {"large_3d", v3(1.1, -0.7, 0.9), false},
  };

  for (const Case & c : cases) {
    arma::mat::fixed<4, 3> J_an, J_fd;
    ASSERT_TRUE(quat_exp_map_jacobian(c.phi, J_an)) << c.name;
    // Interior FD: use eps that stays on the same side of the branch when
    // near the threshold (diagnostic only for near_branch labels).
    double eps = 1e-9;
    if (c.near_branch) {
      eps = 1e-12;  // tiny so both ± stay near the evaluation point
    }
    ASSERT_TRUE(fd_quat_exp_map(c.phi, eps, J_fd)) << c.name;
    const double abs_err = max_abs_mat(J_an, J_fd);
    g_max_j_exp = std::max(g_max_j_exp, abs_err);
    // Near-branch FD is noisier; still expect agreement at 1e-5 level.
    const double tol = c.near_branch ? 1e-5 : kFdAbsTol;
    EXPECT_LT(abs_err, tol) << c.name << " abs=" << abs_err;

    // Second epsilon away from branch boundary
    if (!c.near_branch) {
      arma::mat::fixed<4, 3> J_fd2;
      ASSERT_TRUE(fd_quat_exp_map(c.phi, 1e-8, J_fd2)) << c.name;
      EXPECT_LT(max_abs_mat(J_an, J_fd2), 5e-7) << c.name;
    }
  }

  // Exact zero analytic structure: [0; 0.5 I] after normalize of identity.
  arma::mat::fixed<4, 3> J0;
  ASSERT_TRUE(quat_exp_map_jacobian(v3(0, 0, 0), J0));
  arma::mat::fixed<4, 3> J0_exp;
  J0_exp.zeros();
  J0_exp.submat(1, 0, 3, 2) = 0.5 * arma::eye<arma::mat>(3, 3);
  EXPECT_LT(max_abs_mat(J0, J0_exp), 1e-14);

  std::mt19937 rng(20261218);
  std::uniform_real_distribution<double> ud(-1.5, 1.5);
  for (int i = 0; i < 40; ++i) {
    arma::vec::fixed<3> phi({ud(rng), ud(rng), ud(rng)});
    // Avoid straddling the branch with large FD steps.
    if (std::abs(arma::norm(phi) - thr) < 10.0 * thr) {
      continue;
    }
    arma::mat::fixed<4, 3> J_an, J_fd;
    ASSERT_TRUE(quat_exp_map_jacobian(phi, J_an));
    ASSERT_TRUE(fd_quat_exp_map(phi, 1e-8, J_fd));
    const double abs_err = max_abs_mat(J_an, J_fd);
    g_max_j_exp = std::max(g_max_j_exp, abs_err);
    EXPECT_LT(abs_err, kFdAbsTol) << "rand exp " << i;
  }
}

// ---------------------------------------------------------------------------
// Complete F — representative configurations
// ---------------------------------------------------------------------------

TEST(NamNavJacobian, RepresentativeConfigurations)
{
  const MotionModelConfig undamped;
  MotionModelConfig ang_only;
  ang_only.lambda_omega = 0.8;
  MotionModelConfig lin_only;
  lin_only.lambda_v = 1.2;
  MotionModelConfig both;
  both.lambda_omega = 0.5;
  both.lambda_v = 0.7;
  MotionModelConfig tiny;
  tiny.lambda_omega = 1e-10;
  tiny.lambda_v = 1e-10;

  const auto q_id = quat_identity();
  arma::vec::fixed<4> q_nt;
  ASSERT_TRUE(quat_normalize(q4(0.8, 0.2, -0.4, 0.3), q_nt));
  const auto w0 = v3(0, 0, 0);
  const auto w1 = v3(0.4, -0.2, 0.6);
  const auto p1 = v3(1.5, -2.0, 0.75);
  const auto v1 = v3(0.3, 0.1, -0.25);

  check_F_vs_fd(make_state(q_id, w0, v3(0, 0, 0), v3(0, 0, 0)), 0.1, undamped,
    "identity_zero_motion");
  check_F_vs_fd(make_state(q_id, w1, v3(0, 0, 0), v3(0, 0, 0)), 0.05, undamped,
    "identity_nonzero_omega");
  check_F_vs_fd(make_state(q_nt, w0, p1, v1), 0.2, undamped,
    "nontrivial_q_zero_omega");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.1, undamped,
    "nontrivial_full_undamped");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.1, ang_only, "ang_damp_only");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.1, lin_only, "lin_damp_only");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.1, both, "combined_damp");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.05, tiny, "tiny_damping");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.0, both, "zero_dt");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 1e-4, undamped, "small_dt");
  check_F_vs_fd(make_state(q_nt, w1, p1, v1), 0.5, undamped, "larger_dt");

  // Nonunit prior (normalize-after-compose contract)
  check_F_vs_fd(
    make_state(q4(1.6, 0.4, -0.8, 0.6), w1, p1, v1), 0.08, both, "nonunit_q");

  // Negative quaternion representation
  check_F_vs_fd(
    make_state(-q_nt, w1, p1, v1), 0.08, both, "negative_q");
}

TEST(NamNavJacobian, SeededRandomFixtures)
{
  std::mt19937 rng(20261219);
  std::uniform_real_distribution<double> qn(-1.0, 1.0);
  std::uniform_real_distribution<double> wr(-1.0, 1.0);
  std::uniform_real_distribution<double> pr(-5.0, 5.0);
  std::uniform_real_distribution<double> vr(-2.0, 2.0);
  std::uniform_real_distribution<double> dt_u(0.0, 0.25);
  std::uniform_real_distribution<double> lam_u(0.0, 2.0);

  for (int i = 0; i < 25; ++i) {
    arma::vec::fixed<4> q({qn(rng), qn(rng), qn(rng), qn(rng)});
    if (arma::norm(q) < 0.2) {
      q(0) = 1.0;
    }
    MotionModelConfig cfg;
    cfg.lambda_omega = lam_u(rng);
    cfg.lambda_v = lam_u(rng);
    const auto st = make_state(
      q, v3(wr(rng), wr(rng), wr(rng)), v3(pr(rng), pr(rng), pr(rng)),
      v3(vr(rng), vr(rng), vr(rng)));
    check_F_vs_fd(st, dt_u(rng), cfg, "random");
  }
}

// ---------------------------------------------------------------------------
// Structural blocks
// ---------------------------------------------------------------------------

TEST(NamNavJacobian, TranslationalAndAngularBlocks)
{
  MotionModelConfig cfg;
  cfg.lambda_omega = 0.9;
  cfg.lambda_v = 1.1;
  const double dt = 0.15;
  const double a_v = integrated_decay(cfg.lambda_v, dt);
  const double d_v = decay(cfg.lambda_v, dt);
  const double d_w = decay(cfg.lambda_omega, dt);

  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.7, 0.1, 0.2, -0.3), q));
  const auto prior = make_state(q, v3(0.5, -0.3, 0.2), v3(1, 2, 3), v3(0.4, 0, -0.1));

  arma::mat F;
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, cfg, F));

  arma::mat::fixed<3, 3> I3;
  I3.eye();
  EXPECT_LT(max_abs_mat(F.submat(7, 7, 9, 9), I3), kStructTol);
  EXPECT_LT(max_abs_mat(F.submat(7, 10, 9, 12), a_v * I3), kStructTol);
  EXPECT_LT(max_abs_mat(F.submat(10, 10, 12, 12), d_v * I3), kStructTol);
  EXPECT_LT(max_abs_mat(F.submat(4, 4, 6, 6), d_w * I3), kStructTol);

  // Translation independent of attitude / ω
  EXPECT_LT(arma::abs(F.submat(7, 0, 9, 6)).max(), kStructTol);
  EXPECT_LT(arma::abs(F.submat(10, 0, 12, 6)).max(), kStructTol);
  // ω independent of q, p, v
  EXPECT_LT(arma::abs(F.submat(4, 0, 6, 3)).max(), kStructTol);
  EXPECT_LT(arma::abs(F.submat(4, 7, 6, 12)).max(), kStructTol);
  // q independent of p, v
  EXPECT_LT(arma::abs(F.submat(0, 7, 3, 12)).max(), kStructTol);
}

TEST(NamNavJacobian, DampingIndependence)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.6, 0.3, -0.2, 0.4), q));
  const auto prior = make_state(q, v3(0.2, 0.5, -0.1), v3(0, 1, 0), v3(1, 0, 0));
  const double dt = 0.12;

  MotionModelConfig base;
  base.lambda_omega = 0.4;
  base.lambda_v = 0.6;
  MotionModelConfig ang_chg = base;
  ang_chg.lambda_omega = 1.5;
  MotionModelConfig lin_chg = base;
  lin_chg.lambda_v = 2.0;

  arma::mat F0, Fa, Fl;
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, base, F0));
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, ang_chg, Fa));
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, lin_chg, Fl));

  // Changing λ_ω leaves p/v blocks unchanged
  EXPECT_LT(max_abs_mat(F0.submat(7, 7, 12, 12), Fa.submat(7, 7, 12, 12)),
    kStructTol);
  // Changing λ_v leaves q/ω blocks unchanged
  EXPECT_LT(max_abs_mat(F0.submat(0, 0, 6, 6), Fl.submat(0, 0, 6, 6)),
    kStructTol);
}

TEST(NamNavJacobian, QuaternionRadialAndTangent)
{
  const MotionModelConfig cfg{0.3, 0.4};
  const double dt = 0.1;
  const auto cases = std::vector<arma::vec::fixed<4>>{
    quat_identity(),
    q4(0.5, 0.5, 0.5, 0.5),
    q4(2.0, -1.0, 0.5, 0.25),
  };

  for (const auto & q : cases) {
    const auto prior = make_state(q, v3(0.3, -0.2, 0.4), v3(1, 0, 0), v3(0, 1, 0));
    arma::mat F;
    ASSERT_TRUE(compute_navigation_transition_jacobian(prior, dt, cfg, F));
    NavigationState pred;
    ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, pred));

    const arma::mat F_qq = F.submat(0, 0, 3, 3);
    const arma::mat F_qw = F.submat(0, 4, 3, 6);
    const arma::vec radial = F_qq * q;
    const double rad_err = arma::norm(radial);
    g_max_radial = std::max(g_max_radial, rad_err);
    EXPECT_LT(rad_err, kRadialTol);

    const arma::vec qn = pred.quaternion();
    const double t1 = arma::norm(F_qq.t() * qn);
    const double t2 = arma::norm(F_qw.t() * qn);
    g_max_tangent = std::max(g_max_tangent, std::max(t1, t2));
    EXPECT_LT(t1, kRadialTol);
    EXPECT_LT(t2, kRadialTol);
  }
}

TEST(NamNavJacobian, QuaternionSignRelationships)
{
  MotionModelConfig cfg;
  cfg.lambda_omega = 0.55;
  cfg.lambda_v = 0.2;
  const double dt = 0.07;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.4, -0.3, 0.6, 0.2), q));
  const auto w = v3(0.5, 0.1, -0.3);
  const auto p = v3(2, -1, 0.5);
  const auto v = v3(0.2, 0.3, -0.1);

  arma::mat Fp, Fn, FDp, FDn;
  ASSERT_TRUE(compute_navigation_transition_jacobian(
    make_state(q, w, p, v), dt, cfg, Fp));
  ASSERT_TRUE(compute_navigation_transition_jacobian(
    make_state(-q, w, p, v), dt, cfg, Fn));
  ASSERT_TRUE(fd_transition_jacobian(make_state(q, w, p, v), dt, cfg, FDp));
  ASSERT_TRUE(fd_transition_jacobian(make_state(-q, w, p, v), dt, cfg, FDn));

  EXPECT_LT(max_abs_mat(Fp.submat(0, 0, 3, 3), Fn.submat(0, 0, 3, 3)), 1e-12);
  EXPECT_LT(max_abs_mat(Fp.submat(0, 4, 3, 6), -Fn.submat(0, 4, 3, 6)), 1e-12);
  EXPECT_LT(max_abs_mat(Fp.submat(4, 0, 12, 12), Fn.submat(4, 0, 12, 12)),
    1e-12);

  EXPECT_LT(max_abs_mat(FDp.submat(0, 0, 3, 3), FDn.submat(0, 0, 3, 3)),
    kFdAbsTol);
  EXPECT_LT(max_abs_mat(FDp.submat(0, 4, 3, 6), -FDn.submat(0, 4, 3, 6)),
    kFdAbsTol);
}

TEST(NamNavJacobian, ZeroInterval)
{
  MotionModelConfig cfg;
  cfg.lambda_omega = 1.0;
  cfg.lambda_v = 2.0;

  arma::vec::fixed<4> q_unit;
  ASSERT_TRUE(quat_normalize(q4(0.3, 0.4, 0.5, 0.1), q_unit));
  const auto prior_u =
    make_state(q_unit, v3(1, 2, 3), v3(4, 5, 6), v3(7, 8, 9));
  arma::mat Fu;
  ASSERT_TRUE(compute_navigation_transition_jacobian(prior_u, 0.0, cfg, Fu));

  arma::mat::fixed<4, 4> I4;
  I4.eye();
  const arma::mat Fqq_exp = I4 - q_unit * q_unit.t();
  const double e_qq = max_abs_mat(Fu.submat(0, 0, 3, 3), Fqq_exp);
  g_max_zero_dt = std::max(g_max_zero_dt, e_qq);
  EXPECT_LT(e_qq, 1e-12);
  EXPECT_LT(arma::abs(Fu.submat(0, 4, 3, 6)).max(), 1e-14);  // F_qω = 0
  EXPECT_LT(arma::abs(Fu.submat(7, 10, 9, 12)).max(), 1e-14);  // F_pv = 0
  // Remaining 9×9 block is I9 for a unit prior at dt = 0.
  EXPECT_LT(max_abs_mat(Fu.submat(4, 4, 12, 12), arma::eye(9, 9)), 1e-12);

  // Nonunit prior: F_qq(0) = J_norm(q)
  const auto q_nu = q4(2.0, -1.0, 0.5, 0.25);
  arma::mat::fixed<4, 4> J_n;
  ASSERT_TRUE(quat_normalize_jacobian(q_nu, J_n));
  arma::mat Fnu;
  ASSERT_TRUE(compute_navigation_transition_jacobian(
    make_state(q_nu, v3(0.1, 0, 0), v3(0, 0, 0), v3(0, 0, 1)), 0.0, cfg, Fnu));
  const double e_nu = max_abs_mat(Fnu.submat(0, 0, 3, 3), J_n);
  g_max_zero_dt = std::max(g_max_zero_dt, e_nu);
  EXPECT_LT(e_nu, 1e-12);
  EXPECT_LT(arma::abs(Fnu.submat(0, 4, 3, 6)).max(), 1e-14);

  check_F_vs_fd(prior_u, 0.0, cfg, "zero_dt_unit");
  check_F_vs_fd(
    make_state(q_nu, v3(0.1, 0, 0), v3(0, 0, 0), v3(0, 0, 1)), 0.0, cfg,
    "zero_dt_nonunit");
}

// ---------------------------------------------------------------------------
// Prior-state evaluation regression (LocalSLAM defect negative control)
// ---------------------------------------------------------------------------

TEST(NamNavJacobian, PriorStateEvaluationRegression)
{
  MotionModelConfig cfg;
  cfg.lambda_omega = 0.75;
  cfg.lambda_v = 0.0;
  const double dt = 0.2;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.2, 0.5, -0.4, 0.3), q));
  const auto prior =
    make_state(q, v3(0.8, -0.5, 0.6), v3(1, 2, 3), v3(0.1, 0.2, 0.3));

  NavigationState predicted;
  ASSERT_TRUE(predict_navigation_state(prior, dt, cfg, predicted));

  arma::mat F_correct, F_wrong, F_num;
  ASSERT_TRUE(
    compute_navigation_transition_jacobian(prior, dt, cfg, F_correct));
  ASSERT_TRUE(
    compute_navigation_transition_jacobian(predicted, dt, cfg, F_wrong));
  ASSERT_TRUE(fd_transition_jacobian(prior, dt, cfg, F_num));

  g_max_prior_ok = max_abs_mat(F_correct, F_num);
  g_max_prior_wrong = max_abs_mat(F_wrong, F_num);

  EXPECT_LT(g_max_prior_ok, kFdAbsTol);
  // Negative control: evaluating at predicted state must disagree detectably
  EXPECT_GT(g_max_prior_wrong, 1e-3)
    << "negative control too weak; pick a stronger fixture";

  std::cout << "NAM_A2A3_PRIOR_OK_MAX_ABS=" << g_max_prior_ok << std::endl;
  std::cout << "NAM_A2A3_PRIOR_WRONG_MAX_ABS=" << g_max_prior_wrong << std::endl;
  std::cout << "NAM_A2A3_PRIOR_WRONG_FQQ="
            << max_abs_mat(F_wrong.submat(0, 0, 3, 3), F_num.submat(0, 0, 3, 3))
            << std::endl;
  std::cout << "NAM_A2A3_PRIOR_WRONG_FQW="
            << max_abs_mat(F_wrong.submat(0, 4, 3, 6), F_num.submat(0, 4, 3, 6))
            << std::endl;
}

// ---------------------------------------------------------------------------
// Jacobian substep composition
// ---------------------------------------------------------------------------

TEST(NamNavJacobian, SubstepComposition)
{
  struct Case {
    const char * name;
    MotionModelConfig cfg;
    std::vector<double> dts;
  };
  const Case cases[] = {
    {"undamped_equal", {0, 0}, {0.05, 0.05, 0.05, 0.05}},
    {"undamped_unequal", {0, 0}, {0.02, 0.08, 0.05}},
    {"ang_damp", {0.6, 0}, {0.04, 0.06, 0.05}},
    {"lin_damp", {0, 0.9}, {0.03, 0.07}},
    {"combined", {0.5, 0.7}, {0.025, 0.05, 0.075}},
  };

  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.5, -0.2, 0.4, 0.3), q));
  const auto x0 =
    make_state(q, v3(0.4, -0.3, 0.5), v3(1.0, -0.5, 0.2), v3(0.3, 0.1, -0.2));
  // Nonunit initial as well
  const auto x0_nu = make_state(
    q4(1.5, -0.6, 1.2, 0.9), v3(0.2, 0.4, -0.1), v3(0, 0, 1), v3(0.5, 0, 0));

  for (const NavigationState & x_init : {x0, x0_nu}) {
    for (const Case & c : cases) {
      double dt_total = 0.0;
      for (double d : c.dts) {
        dt_total += d;
      }

      arma::mat F_full;
      ASSERT_TRUE(compute_navigation_transition_jacobian(
        x_init, dt_total, c.cfg, F_full))
        << c.name;

      NavigationState x = x_init;
      arma::mat F_chain(kNavStateDim, kNavStateDim, arma::fill::eye);
      for (double dti : c.dts) {
        arma::mat Fi;
        ASSERT_TRUE(
          compute_navigation_transition_jacobian(x, dti, c.cfg, Fi))
          << c.name;
        F_chain = Fi * F_chain;
        NavigationState xn;
        ASSERT_TRUE(predict_navigation_state(x, dti, c.cfg, xn)) << c.name;
        x = xn;
      }

      const double err = max_abs_mat(F_full, F_chain);
      g_max_compose = std::max(g_max_compose, err);
      EXPECT_LT(err, kComposeTol) << c.name << " err=" << err;
    }
  }
}

// ---------------------------------------------------------------------------
// Invalid inputs
// ---------------------------------------------------------------------------

TEST(NamNavJacobian, InvalidInputsNoPartialMutation)
{
  arma::mat sentinel(kNavStateDim, kNavStateDim, arma::fill::ones);
  arma::mat F = sentinel;
  const auto ok =
    make_state(quat_identity(), v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0));
  MotionModelConfig cfg;

  EXPECT_FALSE(compute_navigation_transition_jacobian(ok, -0.1, cfg, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(
    ok, std::numeric_limits<double>::quiet_NaN(), cfg, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  MotionModelConfig bad_lam;
  bad_lam.lambda_omega = -1.0;
  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(ok, 0.1, bad_lam, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  bad_lam.lambda_omega = 0.0;
  bad_lam.lambda_v = std::numeric_limits<double>::infinity();
  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(ok, 0.1, bad_lam, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  NavigationState bad_dim(arma::vec(10, arma::fill::zeros));
  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(bad_dim, 0.1, cfg, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  NavigationState bad_q = ok;
  bad_q.set_quaternion(q4(0, 0, 0, 0));
  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(bad_q, 0.1, cfg, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));

  NavigationState nan_state = ok;
  nan_state.x(5) = std::numeric_limits<double>::quiet_NaN();
  F = sentinel;
  EXPECT_FALSE(compute_navigation_transition_jacobian(nan_state, 0.1, cfg, F));
  EXPECT_TRUE(arma::approx_equal(F, sentinel, "absdiff", 0.0));
}

// Declared last so gtest default order has filled the tracked maxima.
TEST(NamNavJacobian, ReportMeasuredMaxima)
{
  std::cout << "NAM_A2A3_MAX_DU_DQ=" << g_max_du_dq << std::endl;
  std::cout << "NAM_A2A3_MAX_DU_DR=" << g_max_du_dr << std::endl;
  std::cout << "NAM_A2A3_MAX_J_EXP=" << g_max_j_exp << std::endl;
  std::cout << "NAM_A2A3_MAX_F=" << g_max_F << std::endl;
  std::cout << "NAM_A2A3_MAX_F_QQ=" << g_max_F_qq << std::endl;
  std::cout << "NAM_A2A3_MAX_F_QOMEGA=" << g_max_F_qomega << std::endl;
  std::cout << "NAM_A2A3_MAX_COMPOSE=" << g_max_compose << std::endl;
  std::cout << "NAM_A2A3_MAX_ZERO_DT=" << g_max_zero_dt << std::endl;
  std::cout << "NAM_A2A3_MAX_RADIAL=" << g_max_radial << std::endl;
  std::cout << "NAM_A2A3_MAX_TANGENT=" << g_max_tangent << std::endl;
  EXPECT_GE(g_max_F, 0.0);
}
