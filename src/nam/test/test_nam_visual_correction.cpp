/**
 * NAM-A2b.5 — mapping-only / full-state visual measurement correction.
 */

#include <cmath>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "covariance_math.hpp"
#include "landmark_index.hpp"
#include "nam_config.hpp"
#include "nam_types.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"
#include "visual_correction.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

using nam::CameraModelConfig;
using nam::InnovationGatingConfig;
using nam::LandmarkId;
using nam::LandmarkSlot;
using nam::MeasurementUpdateStatus;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationState;
using nam::VisualCorrectionConfig;
using nam::VisualCorrectionMathConfig;
using nam::VisualUpdateMode;
using nam::apply_visual_gain_policy;
using nam::apply_visual_low_rank_correction;
using nam::compute_landmark_projection_jacobians;
using nam::compute_visual_innovation_covariance;
using nam::compute_visual_state_measurement_cross_covariance;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::landmark_state_index0;
using nam::make_default_slam_payload_camera_model;
using nam::normalize_quaternion_state_covariance;
using nam::project_landmark;
using nam::quat_exp_map;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::solve_visual_kalman_gain;
using nam::state_dim_from_landmark_count;

namespace
{

constexpr double kDenseTol = 5e-9;
constexpr double kExactTol = 0.0;

double g_max_c = 0.0;
double g_max_s = 0.0;
double g_max_k = 0.0;
double g_max_x_map = 0.0;
double g_max_p_map = 0.0;
double g_max_x_full = 0.0;
double g_max_p_full = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

NavigationState make_nav(const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(v3(0.15, -0.08, 0.04));
  s.set_position_world(p);
  s.set_velocity_world(v3(0.4, -0.2, 0.05));
  return s;
}

bool build_synth(
  std::size_t N, unsigned seed, arma::vec & x, arma::mat & P,
  std::vector<LandmarkSlot> & slots, const arma::vec::fixed<4> & q0,
  const arma::vec::fixed<3> & p0)
{
  const std::size_t D = state_dim_from_landmark_count(N);
  x.set_size(D);
  x.zeros();
  x.subvec(0, kNavStateDim - 1) = make_nav(q0, p0).x;
  slots.clear();
  for (std::size_t i = 0; i < N; ++i) {
    LandmarkSlot s;
    s.id = static_cast<LandmarkId>(5000 + i);
    slots.push_back(s);
    const std::size_t i0 = landmark_state_index0(i);
    // Landmarks roughly below a downward camera.
    x(i0) = p0(0) + 0.5 * static_cast<double>(i) - 1.0;
    x(i0 + 1) = p0(1) - 0.3 * static_cast<double>(i);
    x(i0 + 2) = 1.0 + 0.2 * static_cast<double>(i % 7);
  }
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(D, D) * 0.03;
  if (N > 0) {
    A.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) *= 2.0;
  }
  P = A * A.t();
  P = 0.5 * (P + P.t());
  return normalize_quaternion_state_covariance(x, P);
}

arma::mat::fixed<2, 2> R_uv_default(double sigma = 2.0)
{
  arma::mat::fixed<2, 2> R;
  R.zeros();
  R(0, 0) = sigma * sigma;
  R(1, 1) = sigma * sigma;
  return R;
}

arma::mat::fixed<2, 2> R_uv_corr()
{
  arma::mat::fixed<2, 2> R = {{4.0, 0.5}, {0.5, 3.0}};
  return R;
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
  arma::mat & P_ref,
  arma::mat & C_ref,
  arma::mat & S_ref,
  arma::mat & K_ref)
{
  const arma::uword D = P.n_rows;
  arma::mat H = arma::zeros(2, D);
  H.cols(0, kNavStateDim - 1) = H_R;
  H.cols(static_cast<arma::uword>(i0), static_cast<arma::uword>(i0 + 2)) = H_m;
  C_ref = P * H.t();
  S_ref = H * P * H.t() + R_uv;
  S_ref = 0.5 * (S_ref + S_ref.t());
  arma::mat Kt;
  if (!arma::solve(Kt, S_ref, C_ref.t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  K_ref = Kt.t();
  if (mode == VisualUpdateMode::MappingOnly) {
    K_ref.rows(0, kNavStateDim - 1).zeros();
  }
  const arma::mat I = arma::eye(D, D);
  const arma::mat A = I - K_ref * H;
  x_ref = x + K_ref * innovation;
  P_ref = A * P * A.t() + K_ref * R_uv * K_ref.t();
  P_ref = 0.5 * (P_ref + P_ref.t());
  if (mode == VisualUpdateMode::MappingOnly) {
    P_ref.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) =
      P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
    x_ref.subvec(0, kNavStateDim - 1) = x.subvec(0, kNavStateDim - 1);
  } else {
    if (!normalize_quaternion_state_covariance(x_ref, P_ref)) {
      return false;
    }
    P_ref = 0.5 * (P_ref + P_ref.t());
  }
  return true;
}

double abs_max(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

}  // namespace

TEST(NamA2b5GateA, StructuredCovarianceProductsVsDense)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.2, -0.1, 0.5), q));
  for (std::size_t N : {1u, 2u, 10u, 25u, 50u, 100u}) {
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synth(N, static_cast<unsigned>(100 + N), x, P, slots, q, v3(2, -1, 12)));
    const std::size_t obs = N / 2;
    const std::size_t i0 = landmark_state_index0(obs);
    NavigationState nav(x.subvec(0, kNavStateDim - 1));
    arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
    nam::LandmarkProjectionJacobians jac;
    ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac)) << N;

    arma::mat C, S;
    ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
      P, jac.H_R, jac.H_m, i0, C));
    ASSERT_TRUE(compute_visual_innovation_covariance(
      C, jac.H_R, jac.H_m, i0, arma::mat(R_uv_corr()), S));

    arma::mat H = arma::zeros(2, P.n_rows);
    H.cols(0, kNavStateDim - 1) = jac.H_R;
    H.cols(i0, i0 + 2) = jac.H_m;
    const arma::mat C_d = P * H.t();
    const arma::mat S_d = H * P * H.t() + arma::mat(R_uv_corr());
    arma::mat K, K_d;
    ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
    ASSERT_TRUE(solve_visual_kalman_gain(C_d, 0.5 * (S_d + S_d.t()), K_d));

    const double ec = abs_max(C, C_d);
    const double es = abs_max(S, 0.5 * (S_d + S_d.t()));
    const double ek = abs_max(K, K_d);
    g_max_c = std::max(g_max_c, ec);
    g_max_s = std::max(g_max_s, es);
    g_max_k = std::max(g_max_k, ek);
    EXPECT_LT(ec, kDenseTol) << N;
    EXPECT_LT(es, kDenseTol) << N;
    EXPECT_LT(ek, kDenseTol) << N;

    arma::mat K_map = K;
    apply_visual_gain_policy(VisualUpdateMode::MappingOnly, K_map);
    EXPECT_EQ(arma::abs(K_map.rows(0, kNavStateDim - 1)).max(), 0.0);
  }
}

TEST(NamA2b5GateA, DenseJosephBothModes)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.15, -0.12, 0.4), q));
  for (VisualUpdateMode mode : {VisualUpdateMode::MappingOnly, VisualUpdateMode::FullState}) {
    for (std::size_t N : {1u, 10u, 25u, 100u}) {
      arma::vec x;
      arma::mat P;
      std::vector<LandmarkSlot> slots;
      ASSERT_TRUE(build_synth(N, 700u + static_cast<unsigned>(N), x, P, slots, q, v3(1, 2, 14)));
      const std::size_t i0 = landmark_state_index0(0);
      NavigationState nav(x.subvec(0, kNavStateDim - 1));
      arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
      nam::LandmarkProjectionJacobians jac;
      ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));
      const arma::vec innov = arma::vec::fixed<2>({1.5, -0.8});

      arma::mat C, S, K;
      ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
        P, jac.H_R, jac.H_m, i0, C));
      ASSERT_TRUE(compute_visual_innovation_covariance(
        C, jac.H_R, jac.H_m, i0, arma::mat(R_uv_default()), S));
      ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
      apply_visual_gain_policy(mode, K);

      // Conventional nav gain nonzero before masking for MappingOnly evidence.
      if (mode == VisualUpdateMode::MappingOnly) {
        arma::mat K_full;
        ASSERT_TRUE(solve_visual_kalman_gain(C, S, K_full));
        EXPECT_GT(arma::abs(K_full.rows(0, kNavStateDim - 1)).max(), 1e-6);
      }

      arma::vec x_prod, x_ref;
      arma::mat P_prod, P_ref, C_ref, S_ref, K_ref;
      ASSERT_TRUE(dense_joseph_visual_ref(
        x, P, innov, jac.H_R, jac.H_m, i0, arma::mat(R_uv_default()), mode,
        x_ref, P_ref, C_ref, S_ref, K_ref));

      VisualCorrectionMathConfig cfg;
      cfg.gating.enabled = false;
      const auto mur = apply_visual_low_rank_correction(
        x, P, innov, C, S, K, mode, cfg, x_prod, P_prod);
      ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);

      const double ex = arma::abs(x_prod - x_ref).max();
      const double ep = abs_max(P_prod, P_ref);
      if (mode == VisualUpdateMode::MappingOnly) {
        g_max_x_map = std::max(g_max_x_map, ex);
        g_max_p_map = std::max(g_max_p_map, ep);
        EXPECT_EQ(arma::abs(x_prod.subvec(0, kNavStateDim - 1) -
                            x.subvec(0, kNavStateDim - 1)).max(), kExactTol);
        EXPECT_EQ(
          abs_max(
            P_prod.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1),
            P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1)),
          kExactTol);
      } else {
        g_max_x_full = std::max(g_max_x_full, ex);
        g_max_p_full = std::max(g_max_p_full, ep);
      }
      EXPECT_LT(ex, kDenseTol) << "mode=" << static_cast<int>(mode) << " N=" << N;
      EXPECT_LT(ep, kDenseTol) << "mode=" << static_cast<int>(mode) << " N=" << N;
    }
  }
}

TEST(NamA2b5GateA, IndirectLandmarkAndIndependent)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, 0.05, 0.3), q));
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synth(3, 42, x, P, slots, q, v3(0, 0, 12)));

  // Force strong cross and inter-landmark correlation between lm0 and lm1;
  // keep lm2 nearly independent.
  P.submat(landmark_state_index0(2), 0, landmark_state_index0(2) + 2, P.n_cols - 1).zeros();
  P.submat(0, landmark_state_index0(2), P.n_rows - 1, landmark_state_index0(2) + 2).zeros();
  P.submat(landmark_state_index0(2), landmark_state_index0(2),
           landmark_state_index0(2) + 2, landmark_state_index0(2) + 2) =
    arma::eye(3, 3) * 0.2;
  P = 0.5 * (P + P.t());
  ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));

  const std::size_t i0 = landmark_state_index0(0);
  const std::size_t i1 = landmark_state_index0(1);
  const std::size_t i2 = landmark_state_index0(2);
  NavigationState nav(x.subvec(0, kNavStateDim - 1));
  arma::vec::fixed<3> m0({x(i0), x(i0 + 1), x(i0 + 2)});
  nam::LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m0, cam, jac));
  const arma::vec innov = arma::vec::fixed<2>({2.0, -1.0});

  for (VisualUpdateMode mode : {VisualUpdateMode::MappingOnly, VisualUpdateMode::FullState}) {
    arma::mat C, S, K;
    ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
      P, jac.H_R, jac.H_m, i0, C));
    ASSERT_TRUE(compute_visual_innovation_covariance(
      C, jac.H_R, jac.H_m, i0, arma::mat(R_uv_default()), S));
    ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
    apply_visual_gain_policy(mode, K);
    arma::vec x_out;
    arma::mat P_out;
    VisualCorrectionMathConfig cfg;
    ASSERT_EQ(
      apply_visual_low_rank_correction(
        x, P, innov, C, S, K, mode, cfg, x_out, P_out).status,
      MeasurementUpdateStatus::Accepted);
    const double dm1 = arma::norm(
      x_out.subvec(i1, i1 + 2) - x.subvec(i1, i1 + 2));
    const double dm2 = arma::norm(
      x_out.subvec(i2, i2 + 2) - x.subvec(i2, i2 + 2));
    EXPECT_GT(dm1, 1e-6) << static_cast<int>(mode);
    EXPECT_LT(dm2, 1e-10) << static_cast<int>(mode);
  }
}

TEST(NamA2b5GateA, SamePriorModeComparison)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.22, -0.1, 0.6), q));
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synth(5, 99, x, P, slots, q, v3(3, -2, 13)));
  const std::size_t i0 = landmark_state_index0(1);
  NavigationState nav(x.subvec(0, kNavStateDim - 1));
  arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
  nam::LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));
  const arma::vec innov = arma::vec::fixed<2>({-1.2, 0.7});

  arma::mat C, S, Kf, Km;
  ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
    P, jac.H_R, jac.H_m, i0, C));
  ASSERT_TRUE(compute_visual_innovation_covariance(
    C, jac.H_R, jac.H_m, i0, arma::mat(R_uv_default()), S));
  ASSERT_TRUE(solve_visual_kalman_gain(C, S, Kf));
  Km = Kf;
  apply_visual_gain_policy(VisualUpdateMode::MappingOnly, Km);
  EXPECT_LT(arma::abs(Km.rows(kNavStateDim, Km.n_rows - 1) -
                      Kf.rows(kNavStateDim, Kf.n_rows - 1)).max(), 1e-15);

  arma::vec x_m, x_f;
  arma::mat P_m, P_f;
  VisualCorrectionMathConfig cfg;
  ASSERT_EQ(
    apply_visual_low_rank_correction(
      x, P, innov, C, S, Km, VisualUpdateMode::MappingOnly, cfg, x_m, P_m).status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(
    apply_visual_low_rank_correction(
      x, P, innov, C, S, Kf, VisualUpdateMode::FullState, cfg, x_f, P_f).status,
    MeasurementUpdateStatus::Accepted);

  // Raw landmark correction identical before Mode-1 quat normalize side effects
  // on cross terms — landmark mean rows of K match, so landmark mean update matches.
  EXPECT_LT(
    arma::abs(x_m.subvec(kNavStateDim, x_m.n_elem - 1) -
              (x.subvec(kNavStateDim, x.n_elem - 1) +
               Km.rows(kNavStateDim, Km.n_rows - 1) * innov)).max(),
    1e-12);
  const arma::vec x_raw_f = x + Kf * innov;
  const arma::vec x_raw_m = x + Km * innov;
  EXPECT_LT(
    arma::abs(
      x_raw_f.subvec(kNavStateDim, x.n_elem - 1) -
      x_raw_m.subvec(kNavStateDim, x.n_elem - 1)).max(),
    1e-12);

  EXPECT_GT(arma::norm(x_f.subvec(0, kNavStateDim - 1) - x.subvec(0, kNavStateDim - 1)), 1e-8);
  EXPECT_EQ(arma::norm(x_m.subvec(0, kNavStateDim - 1) - x.subvec(0, kNavStateDim - 1)), 0.0);
}

TEST(NamA2b5GateA, NegativeControls)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.2, 0.3), q));
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synth(4, 11, x, P, slots, q, v3(1, 0, 11)));
  const std::size_t i0 = landmark_state_index0(0);
  NavigationState nav(x.subvec(0, kNavStateDim - 1));
  arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
  nam::LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));

  arma::mat C, S;
  ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(
    P, jac.H_R, jac.H_m, i0, C));
  ASSERT_TRUE(compute_visual_innovation_covariance(
    C, jac.H_R, jac.H_m, i0, arma::mat(R_uv_default()), S));

  // Omit H_R from C
  arma::mat C_bad = P.cols(i0, i0 + 2) * jac.H_m.t();
  EXPECT_GT(abs_max(C_bad, C), 1e-4);

  // Omit nav–landmark from S: H_m P_ii H_m^T + R only
  const arma::mat Pii = P.submat(i0, i0, i0 + 2, i0 + 2);
  const arma::mat S_bad = jac.H_m * Pii * jac.H_m.t() + arma::mat(R_uv_default());
  EXPECT_GT(abs_max(S_bad, S), 1e-4);

  // Zero C_R then Joseph-update (incorrect: should zero only K rows)
  arma::mat C_zr = C;
  C_zr.rows(0, kNavStateDim - 1).zeros();
  arma::mat K_ok;
  ASSERT_TRUE(solve_visual_kalman_gain(C, S, K_ok));
  apply_visual_gain_policy(VisualUpdateMode::MappingOnly, K_ok);
  const arma::vec innov = arma::vec::fixed<2>({1.0, -0.5});
  arma::vec x_ok, x_bad;
  arma::mat P_ok, P_bad;
  VisualCorrectionMathConfig cfg;
  ASSERT_EQ(
    apply_visual_low_rank_correction(
      x, P, innov, C, S, K_ok, VisualUpdateMode::MappingOnly, cfg, x_ok, P_ok)
      .status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(
    apply_visual_low_rank_correction(
      x, P, innov, C_zr, S, K_ok, VisualUpdateMode::MappingOnly, cfg, x_bad,
      P_bad)
      .status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_GT(abs_max(P_ok, P_bad), 1e-8);
}

TEST(NamA2b5GateB, IntegratedUpdateBothModes)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.18, -0.12, 0.55), q));
  const arma::vec::fixed<3> p = v3(5.0, -2.0, 12.0);

  for (int mode_i : {0, 1}) {
    VisualCorrectionConfig vc;
    vc.Visual_update_mode = mode_i;
    vc.Sigma_cam_uv = 2.0;
    NavigationFilter filt(
      nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 20, vc);
    NavigationState nav = make_nav(q, p);
    ASSERT_TRUE(filt.initialize(nav, arma::eye(kNavStateDim, kNavStateDim) * 0.05));

    // Three landmarks
    const LandmarkId id0 = 10, id1 = 20, id2 = 30;
    auto add = [&](LandmarkId id, const arma::vec::fixed<3> & m) {
      const arma::uword D = filt.augmented_state().n_elem;
      arma::mat C = arma::zeros(D, 3);
      // Correlate nav position with landmark
      C.rows(7, 9) = arma::eye(3, 3) * 0.01;
      arma::mat Pm = arma::eye(3, 3) * 0.1;
      ASSERT_EQ(
        filt.augment_landmark(id, m, C, Pm).status,
        nam::LandmarkAugmentStatus::Accepted);
    };
    add(id0, v3(6.5, -1.0, 1.0));
    add(id1, v3(5.5, -2.5, 2.0));
    add(id2, v3(4.0, -1.5, 0.8));

    // Cross-correlate landmarks after augment via synthetic reassignment
    arma::vec x = filt.augmented_state();
    arma::mat P = filt.augmented_covariance();
    P.submat(landmark_state_index0(0), landmark_state_index0(1),
             landmark_state_index0(0) + 2, landmark_state_index0(1) + 2) =
      arma::eye(3, 3) * 0.02;
    P.submat(landmark_state_index0(1), landmark_state_index0(0),
             landmark_state_index0(1) + 2, landmark_state_index0(0) + 2) =
      arma::eye(3, 3) * 0.02;
    P = 0.5 * (P + P.t());
    ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      filt, x, P, filt.landmark_slots()));

    nam::LandmarkProjection proj;
    ASSERT_TRUE(project_landmark(filt.state(), *filt.landmark_position(id0), cam, proj));
    arma::vec::fixed<2> z = proj.pixel;
    z(0) += 2.0;
    z(1) -= 1.5;

    const arma::vec x_before = filt.augmented_state();
    const arma::mat P_before = filt.augmented_covariance();
    auto mur = filt.update_landmark_observation(id0, z, cam);
    ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted) << mode_i;
    EXPECT_TRUE(mur.has_innovation());
    EXPECT_GT(std::abs(mur.nis), 0.0);

    if (mode_i == 0) {
      EXPECT_EQ(
        arma::abs(filt.state().x - x_before.subvec(0, kNavStateDim - 1)).max(), 0.0);
      EXPECT_EQ(
        abs_max(
          filt.covariance(),
          P_before.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1)),
        0.0);
    } else {
      EXPECT_GT(
        arma::norm(filt.state().x - x_before.subvec(0, kNavStateDim - 1)), 1e-8);
    }
    EXPECT_GT(
      arma::norm(*filt.landmark_position(id0) -
                 x_before.subvec(landmark_state_index0(0), landmark_state_index0(0) + 2)),
      1e-6);
    // Indirect correction of correlated landmark
    EXPECT_GT(
      arma::norm(*filt.landmark_position(id1) -
                 x_before.subvec(landmark_state_index0(1), landmark_state_index0(1) + 2)),
      1e-8);
  }
}

TEST(NamA2b5GateB, MountingFixturesAndConfig)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  struct Fix { const char * name; arma::vec::fixed<3> phi; arma::vec::fixed<3> p; arma::vec::fixed<3> m; };
  std::vector<Fix> fixes;
  fixes.push_back({"MC-R", v3(0.18, -0.12, 0.55), v3(5, -2, 12), v3(6.5, -1, 1)});
  fixes.push_back({"MC-S", v3(0.04, -0.06, 0.55), v3(5.1, -1.9, 11.8), v3(6.5, -1, 1)});
  fixes.push_back({"FW-R", v3(0.45, 0.08, 1.1), v3(20, 8, 40), v3(25, 5, 5)});
  fixes.push_back({"FW-S", v3(0.07, -0.05, 1.1), v3(20.2, 7.8, 39.5), v3(25, 5, 5)});

  NamConfig cfg = NamConfig::ShippedDefaults();
  EXPECT_EQ(cfg.visual_measurement.Visual_update_mode, 0);
  EXPECT_DOUBLE_EQ(cfg.visual_measurement.Sigma_cam_uv, 2.0);
  EXPECT_FALSE(cfg.gating.visual.enabled);

  for (const auto & f : fixes) {
    for (int mode : {0, 1}) {
      VisualCorrectionConfig vc = cfg.visual_correction_config();
      vc.Visual_update_mode = mode;
      NavigationFilter filt(
        cfg.motion_config(), cfg.noise_config(), 10, vc);
      arma::vec::fixed<4> q;
      ASSERT_TRUE(quat_exp_map(f.phi, q));
      ASSERT_TRUE(filt.initialize(make_nav(q, f.p), arma::eye(kNavStateDim, kNavStateDim) * 0.02));
      arma::mat C = arma::zeros(kNavStateDim, 3);
      ASSERT_EQ(
        filt.augment_landmark(1, f.m, C, arma::eye(3, 3) * 0.05).status,
        nam::LandmarkAugmentStatus::Accepted);
      nam::LandmarkProjection proj;
      ASSERT_TRUE(project_landmark(filt.state(), f.m, cam, proj)) << f.name;
      arma::vec::fixed<2> z = proj.pixel;
      z(0) += 1.0;
      auto mur = filt.update_landmark_observation(1, z, cam);
      ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted) << f.name << mode;
    }
  }

  // Mounting-mode invariance: same AHRS pose (q,p) → same visual correction
  // even if ω/v differ (conceptual aircraft story). Compare pose+landmarks.
  VisualCorrectionConfig vc;
  NavigationFilter a(nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 5, vc);
  NavigationFilter b(nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 5, vc);
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.05, 0.4), q));
  NavigationState n0 = make_nav(q, v3(1, 2, 10));
  NavigationState n1 = n0;
  n1.set_omega_body(v3(-1, 2, 0));
  n1.set_velocity_world(v3(9, -3, 1));
  ASSERT_TRUE(a.initialize(n0, arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  ASSERT_TRUE(b.initialize(n1, arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  arma::mat Cz = arma::zeros(kNavStateDim, 3);
  const arma::vec::fixed<3> m = v3(1.5, 1.5, 2);
  ASSERT_EQ(a.augment_landmark(7, m, Cz, arma::eye(3, 3) * 0.04).status,
            nam::LandmarkAugmentStatus::Accepted);
  ASSERT_EQ(b.augment_landmark(7, m, Cz, arma::eye(3, 3) * 0.04).status,
            nam::LandmarkAugmentStatus::Accepted);
  nam::LandmarkProjection pr;
  ASSERT_TRUE(project_landmark(a.state(), m, cam, pr));
  arma::vec::fixed<2> z = pr.pixel;
  z(1) += 0.8;
  auto ra = a.update_landmark_observation(7, z, cam);
  auto rb = b.update_landmark_observation(7, z, cam);
  ASSERT_EQ(ra.status, MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(rb.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::abs(a.state().quaternion() - b.state().quaternion()).max(), 1e-12);
  EXPECT_LT(arma::norm(a.state().position_world() - b.state().position_world()), 1e-12);
  EXPECT_LT(arma::norm(*a.landmark_position(7) - *b.landmark_position(7)), 1e-12);
  EXPECT_LT(arma::abs(ra.innovation - rb.innovation).max(), 1e-12);
}

TEST(NamA2b5GateB, RejectionAtomicityAndGating)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  VisualCorrectionConfig vc;
  vc.gating.enabled = true;
  vc.gating.nis_threshold = 0.01;  // very tight
  NavigationFilter filt(nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 5, vc);
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.05, 0.02, 0.1), q));
  ASSERT_TRUE(filt.initialize(make_nav(q, v3(0, 0, 10)), arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  arma::mat C = arma::zeros(kNavStateDim, 3);
  ASSERT_EQ(
    filt.augment_landmark(3, v3(0.2, 0, 1), C, arma::eye(3, 3) * 0.05).status,
    nam::LandmarkAugmentStatus::Accepted);

  const arma::vec x0 = filt.augmented_state();
  const arma::mat P0 = filt.augmented_covariance();

  // Unknown id
  EXPECT_EQ(
    filt.update_landmark_observation(999, arma::vec::fixed<2>({100, 100}), cam).status,
    MeasurementUpdateStatus::InvalidInput);
  EXPECT_EQ(arma::abs(filt.augmented_state() - x0).max(), 0.0);

  // Outside image observation domain
  EXPECT_EQ(
    filt.update_landmark_observation(3, arma::vec::fixed<2>({-1, 10}), cam).status,
    MeasurementUpdateStatus::InvalidInput);

  // NIS gate
  nam::LandmarkProjection proj;
  ASSERT_TRUE(project_landmark(filt.state(), *filt.landmark_position(3), cam, proj));
  arma::vec::fixed<2> z = proj.pixel;
  z(0) += 50.0;
  auto gated = filt.update_landmark_observation(3, z, cam);
  EXPECT_EQ(gated.status, MeasurementUpdateStatus::Gated);
  EXPECT_EQ(arma::abs(filt.augmented_state() - x0).max(), 0.0);
  EXPECT_EQ(abs_max(filt.augmented_covariance(), P0), 0.0);

  // Zero innovation still updates covariance (Mode 0 nav preserved)
  vc.gating.enabled = false;
  NavigationFilter f2(nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 5, vc);
  ASSERT_TRUE(f2.initialize(make_nav(q, v3(0, 0, 10)), arma::eye(kNavStateDim, kNavStateDim) * 0.01));
  ASSERT_EQ(
    f2.augment_landmark(3, v3(0.2, 0, 1), C, arma::eye(3, 3) * 0.05).status,
    nam::LandmarkAugmentStatus::Accepted);
  ASSERT_TRUE(project_landmark(f2.state(), *f2.landmark_position(3), cam, proj));
  const arma::mat P_before = f2.augmented_covariance();
  auto z0 = f2.update_landmark_observation(3, proj.pixel, cam);
  ASSERT_EQ(z0.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::norm(z0.innovation), 1e-12);
  EXPECT_EQ(arma::abs(f2.state().x - make_nav(q, v3(0, 0, 10)).x).max(), 0.0);
  EXPECT_GT(abs_max(f2.augmented_covariance(), P_before), 0.0);
}

TEST(NamA2b5GateB, ConfigValidationAndDefaults)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_TRUE(c.is_valid());
  EXPECT_EQ(c.visual_correction_config().mode(), VisualUpdateMode::MappingOnly);
  EXPECT_NEAR(c.visual_correction_config().default_R_uv()(0, 0), 4.0, 1e-15);

  c.visual_measurement.Visual_update_mode = 2;
  EXPECT_FALSE(c.is_valid());
  c.visual_measurement.Visual_update_mode = 1;
  EXPECT_TRUE(c.is_valid());
  EXPECT_EQ(c.visual_correction_config().mode(), VisualUpdateMode::FullState);

  c.visual_measurement.Sigma_cam_uv = 0.0;
  EXPECT_FALSE(c.is_valid());

  // YAML keys present
  std::ifstream in(std::string(NAM_SOURCE_CONFIG_DIR) + "/nam_params.yaml");
  ASSERT_TRUE(in.good());
  std::stringstream ss;
  ss << in.rdbuf();
  EXPECT_TRUE(nam::nam_params_yaml_contains_required_keys(ss.str()));
}

TEST(NamA2b5GateB, RepeatedAndMixedSequence)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  for (int mode : {0, 1}) {
    VisualCorrectionConfig vc;
    vc.Visual_update_mode = mode;
    NavigationFilter filt(
      nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 120, vc);
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(v3(0.05, -0.03, 0.2), q));
    ASSERT_TRUE(filt.initialize(
      make_nav(q, v3(0, 0, 15)), arma::eye(kNavStateDim, kNavStateDim) * 0.05));

    for (int i = 0; i < 5; ++i) {
      arma::mat C = arma::zeros(filt.augmented_state().n_elem, 3);
      ASSERT_EQ(
        filt.augment_landmark(
          static_cast<LandmarkId>(100 + i),
          v3(0.5 * i, -0.2 * i, 1.0 + 0.1 * i), C, arma::eye(3, 3) * 0.08).status,
        nam::LandmarkAugmentStatus::Accepted);
    }

    ASSERT_TRUE(filt.predict(0.05));
    InnovationGatingConfig goff;
    ASSERT_EQ(
      filt.update_attitude(q, arma::eye(3, 3) * 1e-4, goff).status,
      MeasurementUpdateStatus::Accepted);
    ASSERT_EQ(
      filt.update_position_xy(arma::vec::fixed<2>({0.05, -0.02}), arma::eye(2, 2) * 0.1, goff)
        .status,
      MeasurementUpdateStatus::Accepted);

    double reproj0 = 0.0, reproj1 = 0.0;
    for (int k = 0; k < 8; ++k) {
      const LandmarkId id = static_cast<LandmarkId>(100 + (k % 5));
      nam::LandmarkProjection proj;
      ASSERT_TRUE(project_landmark(filt.state(), *filt.landmark_position(id), cam, proj));
      arma::vec::fixed<2> z = proj.pixel;
      if (k == 0) {
        reproj0 = 3.0;
      }
      z(0) += (k == 0 ? 3.0 : 0.5);
      z(1) -= (k == 0 ? 2.0 : 0.3);
      auto mur = filt.update_landmark_observation(id, z, cam);
      ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted) << mode << k;
      if (mode == 0) {
        // nav can change from external, but check visual doesn't alter nav relative
        // to immediate prior — already covered; here ensure finite.
      }
      EXPECT_TRUE(filt.state().is_finite());
    }
    nam::LandmarkProjection p_final;
    ASSERT_TRUE(project_landmark(
      filt.state(), *filt.landmark_position(100), cam, p_final));
    (void)reproj0;
    (void)reproj1;
    EXPECT_TRUE(arma::all(p_final.pixel == p_final.pixel));

    ASSERT_EQ(filt.remove_landmark(102).status, nam::LandmarkRemoveStatus::Accepted);
    arma::mat C = arma::zeros(filt.augmented_state().n_elem, 3);
    ASSERT_EQ(
      filt.augment_landmark(200, v3(1, 1, 2), C, arma::eye(3, 3) * 0.05).status,
      nam::LandmarkAugmentStatus::Accepted);
    ASSERT_TRUE(filt.predict(0.02));
  }
}

TEST(NamA2b5GateB, HundredLandmarkFocused)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  for (int mode : {0, 1}) {
    VisualCorrectionConfig vc;
    vc.Visual_update_mode = mode;
    NavigationFilter filt(
      nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{}, 100, vc);
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(v3(0.08, -0.04, 0.25), q));
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synth(100, 2025, x, P, slots, q, v3(0, 0, 20)));
    // Ensure several landmarks are geometrically projectable (below AHRS).
    for (std::size_t i = 0; i < 100; ++i) {
      const std::size_t i0 = landmark_state_index0(i);
      x(i0) = 0.05 * static_cast<double>(static_cast<int>(i % 11) - 5);
      x(i0 + 1) = 0.05 * static_cast<double>(static_cast<int>(i % 7) - 3);
      x(i0 + 2) = 2.0 + 0.05 * static_cast<double>(i % 13);
    }
    ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      filt, x, P, slots));
    ASSERT_TRUE(filt.predict(0.01));

    LandmarkId id = 0;
    nam::LandmarkProjection proj;
    bool found = false;
    for (const auto & s : filt.landmark_slots()) {
      if (project_landmark(filt.state(), *filt.landmark_position(s.id), cam, proj) &&
          nam::projection_is_geometrically_valid(proj.status) &&
          proj.pixel(0) >= 1.0 && proj.pixel(0) <= 398.0 &&
          proj.pixel(1) >= 1.0 && proj.pixel(1) <= 238.0) {
        id = s.id;
        found = true;
        break;
      }
    }
    ASSERT_TRUE(found);
    arma::vec::fixed<2> z = proj.pixel;
    z(0) += 1.2;
    z(1) -= 0.9;
    const arma::vec nav0 = filt.state().x;
    auto mur = filt.update_landmark_observation(id, z, cam);
    ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted) << mode;
    if (mode == 0) {
      EXPECT_EQ(arma::abs(filt.state().x - nav0).max(), 0.0);
    }
    EXPECT_TRUE(filt.state().quaternion_norm_ok());
    arma::vec eig;
    ASSERT_TRUE(arma::eig_sym(
      eig, 0.5 * (filt.augmented_covariance() + filt.augmented_covariance().t())));
    EXPECT_GT(eig.min(), -1e-7);
  }
}

TEST(NamA2b5GateB, ReportSummary)
{
  std::cout << "NAM_A2B5_MAX C=" << g_max_c << " S=" << g_max_s << " K=" << g_max_k
            << " Xmap=" << g_max_x_map << " Pmap=" << g_max_p_map
            << " Xfull=" << g_max_x_full << " Pfull=" << g_max_p_full << std::endl;
  EXPECT_LT(g_max_c, kDenseTol);
  EXPECT_LT(g_max_x_map, kDenseTol);
  EXPECT_LT(g_max_x_full, kDenseTol);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
