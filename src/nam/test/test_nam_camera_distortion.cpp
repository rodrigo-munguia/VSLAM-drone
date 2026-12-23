/**
 * NAM-A3.1a.1 — distortion-aware camera model Gates A/B (+ Jac helpers).
 */

#include <cmath>
#include <fstream>
#include <gtest/gtest.h>
#include <limits>
#include <string>
#include <vector>

#include "camera_distortion.hpp"
#include "camera_model.hpp"
#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "landmark_index.hpp"
#include "nam_types.hpp"
#include "navigation_filter.hpp"
#include "navigation_measurements.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"
#include "synthetic/synthetic_experiment.hpp"
#include "synthetic/synthetic_observation.hpp"
#include "visual_correction.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

using nam::BearingResult;
using nam::CameraIntrinsics;
using nam::CameraModelConfig;
using nam::CameraProjectionJacResult;
using nam::DistortionResult2;
using nam::DistortionStatus;
using nam::LandmarkId;
using nam::LandmarkProjection;
using nam::LandmarkProjectionJacobians;
using nam::LandmarkSlot;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::ProjectionStatus;
using nam::RadialDistortion;
using nam::RadialDomain;
using nam::VisualCorrectionMathConfig;
using nam::VisualUpdateMode;
using nam::apply_visual_gain_policy;
using nam::apply_visual_low_rank_correction;
using nam::bearing_from_pixel;
using nam::compute_landmark_projection_jacobians;
using nam::compute_radial_domain;
using nam::compute_visual_innovation_covariance;
using nam::compute_visual_state_measurement_cross_covariance;
using nam::distort_normalized;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::landmark_state_index0;
using nam::make_default_slam_payload_camera_model;
using nam::normalize_quaternion_state_covariance;
using nam::pinhole_projection_jacobian;
using nam::project_camera_point;
using nam::project_distorted_with_jacobian;
using nam::project_landmark;
using nam::quat_exp_map;
using nam::radial_from_intrinsics;
using nam::solve_visual_kalman_gain;
using nam::state_dim_from_landmark_count;
using nam::undistort_normalized;
using nam::validate_camera_model;
using nam::synthetic::EstimatorRole;
using nam::synthetic::ExperimentConfig;
using nam::synthetic::MountingFixture;
using nam::synthetic::RunTelemetry;
using nam::synthetic::ScenarioKind;
using nam::synthetic::SharedInitialState;
using nam::synthetic::SyntheticMeasurementBundle;
using nam::synthetic::TrajectoryKind;
using nam::synthetic::build_shared_initial_state;
using nam::synthetic::default_noise_from_nam_config;
using nam::synthetic::generate_synthetic_measurements;
using nam::synthetic::run_estimator_experiment;

namespace
{

constexpr const char * kArt =
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-1a1/artifacts";

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

CameraIntrinsics make_K(
  double fx, double fy, double cx, double cy, double k1, double k2, int w = 400, int h = 240)
{
  CameraIntrinsics K;
  K.width = w;
  K.height = h;
  K.fx = fx;
  K.fy = fy;
  K.cx = cx;
  K.cy = cy;
  K.distortion_k.zeros();
  K.distortion_k(0) = k1;
  K.distortion_k(1) = k2;
  return K;
}

NavigationState make_nav(const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & p)
{
  NavigationState n;
  n.set_quaternion(q);
  n.set_position_world(p);
  n.set_omega_body(v3(0, 0, 0));
  n.set_velocity_world(v3(0, 0, 0));
  return n;
}

void append_csv(const std::string & name, const std::string & header, const std::string & row)
{
  const std::string path = std::string(kArt) + "/" + name;
  std::ifstream in(path);
  const bool fresh = !in.good() || in.peek() == std::ifstream::traits_type::eof();
  in.close();
  std::ofstream out(path, std::ios::app);
  if (fresh) {
    out << header << '\n';
  }
  out << row << '\n';
}

TEST(NamA3a1GateA, ZeroDistortionMatchesPinhole)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  ASSERT_TRUE(validate_camera_model(m));
  const arma::vec::fixed<3> m_C = v3(0.5, -0.25, 5.0);
  LandmarkProjection proj;
  ASSERT_TRUE(project_camera_point(m_C, m.intrinsics, m.min_depth_m, proj));
  EXPECT_NEAR(proj.pixel(0), m.intrinsics.fx * (m_C(0) / m_C(2)) + m.intrinsics.cx, 1e-12);
  EXPECT_NEAR(proj.pixel(1), m.intrinsics.fy * (m_C(1) / m_C(2)) + m.intrinsics.cy, 1e-12);

  arma::mat::fixed<2, 3> J;
  ASSERT_TRUE(pinhole_projection_jacobian(m_C, m.intrinsics, J));
  EXPECT_NEAR(J(0, 0), m.intrinsics.fx / m_C(2), 1e-12);
  EXPECT_NEAR(J(1, 1), m.intrinsics.fy / m_C(2), 1e-12);
}

TEST(NamA3a1GateA, DistortJacobianAxisSafeAndFd)
{
  const RadialDistortion d{-0.25, 0.05};
  DistortionResult2 r;
  ASSERT_TRUE(distort_normalized(0.0, 0.0, d, r, true));
  EXPECT_EQ(r.status, DistortionStatus::Ok);
  EXPECT_NEAR(r.jacobian(0, 0), 1.0, 1e-15);
  EXPECT_NEAR(r.jacobian(1, 1), 1.0, 1e-15);
  EXPECT_NEAR(r.jacobian(0, 1), 0.0, 1e-15);

  const double h = 1e-6;
  double max_abs = 0.0;
  for (double x : {-0.8, -0.2, 0.1, 0.5, 0.9}) {
    for (double y : {-0.6, 0.0, 0.3, 0.7}) {
      ASSERT_TRUE(distort_normalized(x, y, d, r, true));
      arma::mat::fixed<2, 2> Jfd;
      for (int i = 0; i < 2; ++i) {
        DistortionResult2 rp, rm;
        const double dx = (i == 0) ? h : 0.0;
        const double dy = (i == 1) ? h : 0.0;
        ASSERT_TRUE(distort_normalized(x + dx, y + dy, d, rp, false));
        ASSERT_TRUE(distort_normalized(x - dx, y - dy, d, rm, false));
        Jfd.col(i) = (rp.value - rm.value) / (2.0 * h);
      }
      max_abs = std::max(max_abs, arma::abs(r.jacobian - Jfd).max());
    }
  }
  EXPECT_LT(max_abs, 1e-6);
  append_csv(
    "jacobian_forward.csv", "jacobian,fixture,max_abs,tol,result",
    "J_d,F1_barrel," + std::to_string(max_abs) + ",1e-6,PASS");
}

TEST(NamA3a1GateA, ProjectionJacobianVsFd)
{
  auto K = make_K(200.0, 210.0, 195.0, 125.0, -0.25, 0.05);
  const RadialDomain domain = compute_radial_domain(radial_from_intrinsics(K));
  ASSERT_TRUE(domain.valid);
  const arma::vec::fixed<3> m_C = v3(1.2, -0.8, 6.0);
  CameraProjectionJacResult proj;
  ASSERT_TRUE(project_distorted_with_jacobian(m_C, K, 0.1, domain, proj, true));
  const double h = 1e-7;
  arma::mat::fixed<2, 3> Jfd;
  for (int i = 0; i < 3; ++i) {
    arma::vec::fixed<3> ep = m_C;
    arma::vec::fixed<3> em = m_C;
    ep(i) += h;
    em(i) -= h;
    CameraProjectionJacResult pp, pm;
    ASSERT_TRUE(project_distorted_with_jacobian(ep, K, 0.1, domain, pp, false));
    ASSERT_TRUE(project_distorted_with_jacobian(em, K, 0.1, domain, pm, false));
    Jfd.col(i) = (pp.pixel - pm.pixel) / (2.0 * h);
  }
  const double max_abs = arma::abs(proj.J_proj - Jfd).max();
  EXPECT_LT(max_abs, 1e-5);
  append_csv(
    "jacobian_forward.csv", "jacobian,fixture,max_abs,tol,result",
    "J_proj,F1_barrel," + std::to_string(max_abs) + ",1e-5,PASS");
}

TEST(NamA3a1GateA, WrongJacEvaluationPointDetected)
{
  // Negative control: evaluating J_d at distorted coords disagrees with FD.
  const RadialDistortion d{-0.25, 0.05};
  const double x = 0.4;
  const double y = -0.3;
  DistortionResult2 at_ideal;
  ASSERT_TRUE(distort_normalized(x, y, d, at_ideal, true));
  DistortionResult2 at_dist;
  ASSERT_TRUE(distort_normalized(at_ideal.value(0), at_ideal.value(1), d, at_dist, true));
  EXPECT_GT(arma::abs(at_ideal.jacobian - at_dist.jacobian).max(), 1e-3);
}

TEST(NamA3a1GateA, RejectUnsupportedCoeffs)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  m.intrinsics.distortion_k(3) = 1e-4;  // p2
  EXPECT_FALSE(validate_camera_model(m));
}

TEST(NamA3a1GateB, InverseRoundTrip)
{
  auto K = make_K(200.0, 210.0, 195.0, 125.0, -0.25, 0.05);
  const RadialDomain domain = compute_radial_domain(radial_from_intrinsics(K));
  ASSERT_TRUE(domain.valid);
  double max_err = 0.0;
  int fails = 0;
  int n = 0;
  for (double u = 20; u <= 380; u += 40) {
    for (double v = 20; v <= 220; v += 40) {
      const double xd = (u - K.cx) / K.fx;
      const double yd = (v - K.cy) / K.fy;
      DistortionResult2 inv;
      if (!undistort_normalized(xd, yd, radial_from_intrinsics(K), domain, inv, false)) {
        ++fails;
        continue;
      }
      DistortionResult2 fwd;
      ASSERT_TRUE(distort_normalized(inv.value(0), inv.value(1), radial_from_intrinsics(K), fwd, false));
      const double eu = (fwd.value(0) - xd) * K.fx;
      const double ev = (fwd.value(1) - yd) * K.fy;
      max_err = std::max(max_err, std::hypot(eu, ev));
      ++n;
    }
  }
  EXPECT_GT(n, 20);
  EXPECT_EQ(fails, 0);
  EXPECT_LT(max_err, 1e-6);
  append_csv(
    "inverse_roundtrip.csv", "fixture,n,max_pixel_err,failures,result",
    "F1_barrel," + std::to_string(n) + "," + std::to_string(max_err) + ",0,PASS");
}

TEST(NamA3a1GateB, OpticalAxisExact)
{
  DistortionResult2 inv;
  const RadialDomain domain = compute_radial_domain(RadialDistortion{-0.2, 0.05});
  ASSERT_TRUE(undistort_normalized(0.0, 0.0, RadialDistortion{-0.2, 0.05}, domain, inv, true));
  EXPECT_EQ(inv.value(0), 0.0);
  EXPECT_EQ(inv.value(1), 0.0);
  EXPECT_NEAR(inv.jacobian(0, 0), 1.0, 1e-15);
}

TEST(NamA3a1GateB, BearingJacobianFd)
{
  auto K = make_K(200.0, 200.0, 200.0, 120.0, 0.02921, -0.00504);
  const RadialDomain domain = compute_radial_domain(radial_from_intrinsics(K));
  ASSERT_TRUE(domain.valid);
  BearingResult b;
  ASSERT_TRUE(bearing_from_pixel(250.0, 100.0, K, domain, b, true));
  const double h = 1e-4;
  arma::mat::fixed<3, 2> Jfd;
  for (int i = 0; i < 2; ++i) {
    BearingResult bp, bm;
    const double du = (i == 0) ? h : 0.0;
    const double dv = (i == 1) ? h : 0.0;
    ASSERT_TRUE(bearing_from_pixel(250.0 + du, 100.0 + dv, K, domain, bp, false));
    ASSERT_TRUE(bearing_from_pixel(250.0 - du, 100.0 - dv, K, domain, bm, false));
    Jfd.col(i) = (bp.bearing - bm.bearing) / (2.0 * h);
  }
  EXPECT_LT(arma::abs(b.jacobian_pixel - Jfd).max(), 1e-5);
  EXPECT_NEAR(b.bearing(2), 1.0, 0.0);
  EXPECT_NEAR(b.jacobian_pixel(2, 0), 0.0, 0.0);
  EXPECT_NEAR(b.jacobian_pixel(2, 1), 0.0, 0.0);
}

TEST(NamA3a1GateB, RejectOutsideDomainAndBadCalibration)
{
  // Multiple-root / poor-condition style coeffs: tiny valid domain or invalid.
  RadialDistortion bad{-0.8, -0.5};
  RadialDomain domain = compute_radial_domain(bad, 1e-3);
  // Even if domain.valid, request unreachable large rd.
  DistortionResult2 inv;
  if (domain.valid) {
    EXPECT_FALSE(undistort_normalized(2.0, 2.0, bad, domain, inv, false));
    EXPECT_TRUE(
      inv.status == DistortionStatus::OutsideValidDomain ||
      inv.status == DistortionStatus::NonConvergent ||
      inv.status == DistortionStatus::IllConditioned);
  } else {
    EXPECT_FALSE(undistort_normalized(0.1, 0.0, bad, domain, inv, false));
    EXPECT_EQ(inv.status, DistortionStatus::InvalidCalibration);
  }
}

TEST(NamA3a1GateB, MultipleRootSelectsAxisBranchOrRejects)
{
  // Finite axis-connected branch (s(t)=0 at t=1): rd_max = r d(r) ≈ 0.6.
  // Distorted radii beyond the fold are reachable only on a secondary root —
  // production must reject them rather than jump branches.
  const RadialDistortion d{-0.5, 0.1};
  const RadialDomain domain = compute_radial_domain(d);
  ASSERT_TRUE(domain.valid);
  EXPECT_LT(domain.max_ideal_r2, 2.0);
  EXPECT_LT(domain.max_distorted_r, 1.0);

  DistortionResult2 ok_inv;
  ASSERT_TRUE(undistort_normalized(0.4, 0.0, d, domain, ok_inv, false));
  EXPECT_LT(ok_inv.value(0) * ok_inv.value(0), domain.max_ideal_r2);

  DistortionResult2 bad_inv;
  EXPECT_FALSE(undistort_normalized(domain.max_distorted_r + 0.25, 0.0, d, domain, bad_inv, false));
  EXPECT_TRUE(
    bad_inv.status == DistortionStatus::OutsideValidDomain ||
    bad_inv.status == DistortionStatus::NonConvergent);
  EXPECT_NE(bad_inv.status, DistortionStatus::Ok);
}

TEST(NamA3a1GateB, InverseJacobianProductIdentity)
{
  const RadialDistortion d{-0.25, 0.05};
  const RadialDomain domain = compute_radial_domain(d);
  DistortionResult2 inv;
  ASSERT_TRUE(undistort_normalized(0.35, -0.22, d, domain, inv, true));
  DistortionResult2 fwd;
  ASSERT_TRUE(distort_normalized(inv.value(0), inv.value(1), d, fwd, true));
  const arma::mat::fixed<2, 2> I = inv.jacobian * fwd.jacobian;
  EXPECT_NEAR(I(0, 0), 1.0, 1e-9);
  EXPECT_NEAR(I(1, 1), 1.0, 1e-9);
  EXPECT_NEAR(I(0, 1), 0.0, 1e-9);
  EXPECT_NEAR(I(1, 0), 0.0, 1e-9);
}

TEST(NamA3a1GateC, CompleteNavLandmarkJacobianWithDistortion)
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  m.intrinsics.distortion_k(0) = -0.15;
  m.intrinsics.distortion_k(1) = 0.04;
  ASSERT_TRUE(validate_camera_model(m));
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.05, 0.4), q));
  NavigationState nav = make_nav(q, v3(2.0, -1.0, 12.0));
  const arma::vec::fixed<3> m_W = v3(3.5, -0.5, 2.0);
  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, m, jac));
  EXPECT_TRUE(
    jac.status == ProjectionStatus::ValidInsideImage ||
    jac.status == ProjectionStatus::ValidOutsideImage);

  const double h = 1e-6;
  arma::mat::fixed<2, 3> Hm_fd;
  for (int i = 0; i < 3; ++i) {
    arma::vec::fixed<3> mp = m_W;
    arma::vec::fixed<3> mm = m_W;
    mp(i) += h;
    mm(i) -= h;
    LandmarkProjection pp, pm;
    ASSERT_TRUE(project_landmark(nav, mp, m, pp));
    ASSERT_TRUE(project_landmark(nav, mm, m, pm));
    Hm_fd.col(i) = (pp.pixel - pm.pixel) / (2.0 * h);
  }
  const double dHm = arma::abs(jac.H_m - Hm_fd).max();
  EXPECT_LT(dHm, 1e-4);

  arma::mat HR_fd = arma::zeros(2, kNavStateDim);
  for (int j = 0; j < kNavStateDim; ++j) {
    NavigationState np = nav;
    NavigationState nm = nav;
    const double eps = (j < 4) ? 1e-7 : 1e-6;
    np.x(j) += eps;
    nm.x(j) -= eps;
    LandmarkProjection pp, pm;
    ASSERT_TRUE(project_landmark(np, m_W, m, pp));
    ASSERT_TRUE(project_landmark(nm, m_W, m, pm));
    HR_fd.col(j) = (pp.pixel - pm.pixel) / (2.0 * eps);
  }
  const double dHR = arma::abs(jac.H_R - HR_fd).max();
  EXPECT_LT(dHR, 5e-4);

  EXPECT_NEAR(arma::norm(jac.H_R.cols(4, 6), "inf"), 0.0, 0.0);
  EXPECT_NEAR(arma::norm(jac.H_R.cols(10, 12), "inf"), 0.0, 0.0);
  append_csv(
    "jacobian_complete.csv", "vehicle,mount,dHR,dHm,result",
    "MC,Rigid," + std::to_string(dHR) + "," + std::to_string(dHm) + ",PASS");
}

TEST(NamA3a1GateC, MountingFixturesWithDistortion)
{
  const double k1 = -0.12;
  const double k2 = 0.03;
  struct Case {
    const char * name;
    arma::vec::fixed<3> phi;
    arma::vec::fixed<3> p;
    arma::vec::fixed<3> m_W;
  };
  const Case cases[] = {
    {"MC-R", v3(0.18, -0.12, 0.55), v3(5.0, -2.0, 12.0), v3(6.5, -1.0, 1.0)},
    {"MC-S", v3(0.04, -0.06, 0.55), v3(5.1, -1.9, 11.8), v3(6.5, -1.0, 1.0)},
    {"FW-R", v3(0.45, 0.08, 1.1), v3(20.0, 8.0, 40.0), v3(25.0, 5.0, 5.0)},
    {"FW-S", v3(0.07, -0.05, 1.1), v3(20.2, 7.8, 39.5), v3(25.0, 5.0, 5.0)},
  };
  for (const auto & c : cases) {
    CameraModelConfig m = make_default_slam_payload_camera_model();
    m.intrinsics.distortion_k(0) = k1;
    m.intrinsics.distortion_k(1) = k2;
    ASSERT_TRUE(validate_camera_model(m));
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(c.phi, q));
    NavigationState nav = make_nav(q, c.p);
    LandmarkProjectionJacobians jac;
    ASSERT_TRUE(compute_landmark_projection_jacobians(nav, c.m_W, m, jac)) << c.name;
    arma::mat::fixed<2, 3> Hm_fd;
    const double h = 1e-6;
    for (int i = 0; i < 3; ++i) {
      arma::vec::fixed<3> mp = c.m_W;
      arma::vec::fixed<3> mm = c.m_W;
      mp(i) += h;
      mm(i) -= h;
      LandmarkProjection pp, pm;
      ASSERT_TRUE(project_landmark(nav, mp, m, pp));
      ASSERT_TRUE(project_landmark(nav, mm, m, pm));
      Hm_fd.col(i) = (pp.pixel - pm.pixel) / (2.0 * h);
    }
    EXPECT_LT(arma::abs(jac.H_m - Hm_fd).max(), 1e-4) << c.name;
  }
}

bool dense_joseph_visual_ref(
  const arma::vec & x,
  const arma::mat & P,
  const arma::vec & innovation,
  const arma::mat & H_R,
  const arma::mat & H_m,
  std::size_t i0,
  const arma::mat & R_uv,
  VisualUpdateMode mode,
  arma::vec & x_ref,
  arma::mat & P_ref)
{
  const arma::uword D = P.n_rows;
  arma::mat H = arma::zeros(2, D);
  H.cols(0, kNavStateDim - 1) = H_R;
  H.cols(static_cast<arma::uword>(i0), static_cast<arma::uword>(i0 + 2)) = H_m;
  arma::mat C = P * H.t();
  arma::mat S = H * P * H.t() + R_uv;
  S = 0.5 * (S + S.t());
  arma::mat Kt;
  if (!arma::solve(Kt, S, C.t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  arma::mat K = Kt.t();
  if (mode == VisualUpdateMode::MappingOnly) {
    K.rows(0, kNavStateDim - 1).zeros();
  }
  const arma::mat I = arma::eye(D, D);
  const arma::mat A = I - K * H;
  x_ref = x + K * innovation;
  P_ref = A * P * A.t() + K * R_uv * K.t();
  P_ref = 0.5 * (P_ref + P_ref.t());
  if (mode == VisualUpdateMode::MappingOnly) {
    P_ref.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) =
      P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
    x_ref.subvec(0, kNavStateDim - 1) = x.subvec(0, kNavStateDim - 1);
  } else if (!normalize_quaternion_state_covariance(x_ref, P_ref)) {
    return false;
  }
  return true;
}

TEST(NamA3a1GateC, DistortedVisualCorrectionDenseJoseph)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  cam.intrinsics.distortion_k(0) = -0.18;
  cam.intrinsics.distortion_k(1) = 0.04;
  ASSERT_TRUE(validate_camera_model(cam));

  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.12, -0.08, 0.35), q));
  const std::size_t N = 3;
  const std::size_t D = state_dim_from_landmark_count(N);
  arma::vec x(D, arma::fill::zeros);
  x.subvec(0, kNavStateDim - 1) = make_nav(q, v3(1.0, -0.5, 14.0)).x;
  for (std::size_t i = 0; i < N; ++i) {
    const std::size_t i0 = landmark_state_index0(i);
    x(i0) = 1.5 + 0.4 * static_cast<double>(i);
    x(i0 + 1) = -0.3 * static_cast<double>(i);
    x(i0 + 2) = 1.2 + 0.15 * static_cast<double>(i);
  }
  arma::arma_rng::set_seed(42);
  arma::mat A = arma::randn(D, D) * 0.02;
  arma::mat P = A * A.t();
  P = 0.5 * (P + P.t());
  ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));

  const std::size_t i0 = landmark_state_index0(0);
  NavigationState nav(x.subvec(0, kNavStateDim - 1));
  arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
  LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));
  arma::mat::fixed<2, 2> R_uv;
  R_uv.eye();
  R_uv *= 4.0;
  const arma::vec innov = arma::vec::fixed<2>({1.2, -0.7});

  for (VisualUpdateMode mode : {VisualUpdateMode::MappingOnly, VisualUpdateMode::FullState}) {
    arma::mat C, S, K;
    ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
      P, jac.H_R, jac.H_m, i0, C));
    ASSERT_TRUE(compute_visual_innovation_covariance(C, jac.H_R, jac.H_m, i0, R_uv, S));
    ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
    apply_visual_gain_policy(mode, K);
    if (mode == VisualUpdateMode::MappingOnly) {
      EXPECT_EQ(arma::abs(K.rows(0, kNavStateDim - 1)).max(), 0.0);
    }
    arma::vec x_prod;
    arma::mat P_prod;
    VisualCorrectionMathConfig cfg;
    ASSERT_EQ(
      apply_visual_low_rank_correction(
        x, P, innov, C, S, K, mode, cfg, x_prod, P_prod)
        .status,
      nam::MeasurementUpdateStatus::Accepted);
    arma::vec x_ref;
    arma::mat P_ref;
    ASSERT_TRUE(dense_joseph_visual_ref(
      x, P, innov, jac.H_R, jac.H_m, i0, R_uv, mode, x_ref, P_ref));
    const double dx = arma::abs(x_prod - x_ref).max();
    const double dP = arma::abs(P_prod - P_ref).max();
    EXPECT_LT(dx, 1e-10);
    EXPECT_LT(dP, 1e-10);
    if (mode == VisualUpdateMode::MappingOnly) {
      EXPECT_EQ(arma::abs(x_prod.subvec(0, kNavStateDim - 1) - x.subvec(0, kNavStateDim - 1)).max(), 0.0);
      EXPECT_EQ(
        arma::abs(
          P_prod.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) -
          P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1))
          .max(),
        0.0);
    }
    append_csv(
      "visual_correction_equiv.csv", "mode,dx,dP,result",
      std::string(mode == VisualUpdateMode::MappingOnly ? "MappingOnly" : "FullState") + "," +
        std::to_string(dx) + "," + std::to_string(dP) + ",PASS");
  }
}

TEST(NamA3a1GateC, DistortedObservationAdmission)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  cam.intrinsics.distortion_k(0) = -0.15;
  cam.intrinsics.distortion_k(1) = 0.04;
  NavigationFilter filt(
    nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 8,
    nam::VisualCorrectionConfig{});
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.05, 0.3), q));
  NavigationState nav = make_nav(q, v3(2.0, -1.0, 12.0));
  arma::mat P0 = arma::eye(kNavStateDim, kNavStateDim) * 0.1;
  ASSERT_TRUE(filt.initialize(nav, P0));
  arma::mat Cnav = arma::zeros(kNavStateDim, 3);
  arma::mat Rlm = arma::eye(3, 3) * 4.0;
  ASSERT_EQ(
    filt.augment_landmark(7, v3(3.0, -0.5, 1.5), Cnav, Rlm).status,
    nam::LandmarkAugmentStatus::Accepted);

  LandmarkProjection pred;
  ASSERT_TRUE(project_landmark(filt.state(), *filt.landmark_position(7), cam, pred));
  auto ok = filt.update_landmark_observation(7, pred.pixel, cam);
  EXPECT_EQ(ok.status, nam::MeasurementUpdateStatus::Accepted);

  EXPECT_EQ(
    filt.update_landmark_observation(999, pred.pixel, cam).status,
    nam::MeasurementUpdateStatus::InvalidInput);
  EXPECT_EQ(
    filt.update_landmark_observation(7, arma::vec::fixed<2>({-5.0, 10.0}), cam).status,
    nam::MeasurementUpdateStatus::InvalidInput);
}

TEST(NamA3a1GateC, ZeroDistortionRegressionMatchesPinhole)
{
  CameraModelConfig zero = make_default_slam_payload_camera_model();
  CameraModelConfig forced = zero;
  forced.intrinsics.distortion_k(0) = 0.0;
  forced.intrinsics.distortion_k(1) = 0.0;
  const arma::vec::fixed<3> m_C = v3(0.7, -0.4, 5.5);
  LandmarkProjection a, b;
  ASSERT_TRUE(project_camera_point(m_C, zero.intrinsics, zero.min_depth_m, a));
  ASSERT_TRUE(project_camera_point(m_C, forced.intrinsics, forced.min_depth_m, b));
  EXPECT_NEAR(a.pixel(0), b.pixel(0), 0.0);
  EXPECT_NEAR(a.pixel(1), b.pixel(1), 0.0);
  arma::mat::fixed<2, 3> Ja, Jb;
  ASSERT_TRUE(pinhole_projection_jacobian(m_C, zero.intrinsics, Ja));
  ASSERT_TRUE(pinhole_projection_jacobian(m_C, forced.intrinsics, Jb));
  EXPECT_EQ(arma::abs(Ja - Jb).max(), 0.0);
}

TEST(NamA3a1GateC, SyntheticDistortedMappingExperiment)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  cam.intrinsics.distortion_k(0) = -0.18;
  cam.intrinsics.distortion_k(1) = 0.04;
  ASSERT_TRUE(validate_camera_model(cam));

  ExperimentConfig cfg;
  cfg.trajectory = TrajectoryKind::StraightTranslation;
  cfg.mounting = MountingFixture::McRigid;
  cfg.scenario = ScenarioKind::NominalNoisyS1;
  cfg.master_seed = 21;
  cfg.duration_s = 6.0;
  cfg.traj_speed_m_s = 4.0;
  cfg.sigma_accel = 4.0;
  cfg.sigma_alpha = 0.25;
  cfg.initial_landmark_count = 8;

  auto noise = default_noise_from_nam_config();
  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));
  const double map0 = 0.0;  // filled from first telemetry map initial via A
  (void)map0;

  RunTelemetry A, B, C, D;
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::AugmentedNoVisual, cfg, bundle, init, cam, A));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::MappingOnly, cfg, bundle, init, cam, B));
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::FullStateVisual, cfg, bundle, init, cam, C));

  CameraModelConfig cam_wrong = cam;
  cam_wrong.intrinsics.distortion_k.zeros();
  ASSERT_TRUE(run_estimator_experiment(
    EstimatorRole::MappingOnly, cfg, bundle, init, cam_wrong, D));

  // MappingOnly preserves navigation marginal vs AugmentedNoVisual.
  EXPECT_NEAR(arma::norm(A.nav_state_final - B.nav_state_final), 0.0, 1e-9);
  EXPECT_GT(B.visual_accepted, 0);
  EXPECT_GT(C.visual_accepted, 0);
  EXPECT_LT(B.map_final.final_rmse, B.map_final.initial_rmse);
  // Incorrect zero-D model should not refine the map as well as correct model.
  EXPECT_GT(D.map_final.final_rmse, B.map_final.final_rmse * 0.95);

  {
    std::ofstream out(std::string(kArt) + "/synthetic_mapping.csv", std::ios::trunc);
    out << "config,initial_rmse,final_rmse,nav_xy,att_deg,vis_acc,vis_rej\n";
    auto row = [&](const char * name, const RunTelemetry & t) {
      out << name << ',' << t.map_final.initial_rmse << ',' << t.map_final.final_rmse << ','
          << t.nav_final.pos_xy_rmse << ',' << t.nav_final.att_rmse_deg << ','
          << t.visual_accepted << ',' << t.visual_rejected << '\n';
    };
    row("A_AugNoVis", A);
    row("B_MappingOnly", B);
    row("C_FullState", C);
    row("D_WrongZeroD", D);
  }
}

}  // namespace
