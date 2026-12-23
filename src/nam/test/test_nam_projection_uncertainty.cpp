/**
 * NAM-A3.5 Gate P — camera-time projection uncertainty.
 */

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "camera_time_prior.hpp"
#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "landmark_index.hpp"
#include "nam_config.hpp"
#include "nam_types.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "navigation_initialization.hpp"
#include "navigation_model.hpp"
#include "navigation_processor.hpp"
#include "projection_uncertainty.hpp"
#include "quaternion_math.hpp"
#include "visual_jacobians.hpp"

using nam::AccelerationNoiseConfig;
using nam::CameraModelConfig;
using nam::CameraPriorMode;
using nam::CameraPriorResult;
using nam::LandmarkCovarianceBlocks;
using nam::LandmarkId;
using nam::LandmarkSlot;
using nam::MotionModelConfig;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationProcessor;
using nam::NavigationState;
using nam::ProjectedLandmarkUncertainty;
using nam::ProjectionUncertaintyStatus;
using nam::compute_landmark_projection_jacobians;
using nam::compute_landmark_projection_uncertainty;
using nam::compute_projected_pixel_covariance;
using nam::compute_projection_innovation_covariance;
using nam::dense_projected_pixel_covariance;
using nam::extract_landmark_covariance_blocks;
using nam::extract_navigation_covariance;
using nam::innovation_covariance_is_pd;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::landmark_state_index0;
using nam::mahalanobis_distance_squared;
using nam::make_default_slam_payload_camera_model;
using nam::normalize_quaternion_state_covariance;
using nam::predict_augmented_estimate;
using nam::projected_covariance_is_valid;
using nam::quat_exp_map;
using nam::state_dim_from_landmark_count;

namespace
{

constexpr double kDenseTol = 5e-9;

std::string artifacts_dir()
{
  std::string dir;
  if (const char * env = std::getenv("NAM_A35_ARTIFACTS_DIR")) {
    dir = env;
  } else {
    dir = "docs/nam-a3-5/artifacts";
  }
  const std::string cmd = "mkdir -p \"" + dir + "\"";
  (void)std::system(cmd.c_str());
  return dir;
}

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

NavigationState make_nav(const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(v3(0.12, -0.05, 0.03));
  s.set_position_world(p);
  s.set_velocity_world(v3(0.5, -0.15, 0.02));
  return s;
}

arma::mat::fixed<2, 2> R_uv(double sigma = 2.0)
{
  arma::mat::fixed<2, 2> R;
  R.zeros();
  R(0, 0) = sigma * sigma;
  R(1, 1) = sigma * sigma;
  return R;
}

bool build_synth(
  std::size_t N, unsigned seed, arma::vec & x, arma::mat & P,
  std::vector<LandmarkSlot> & slots, const arma::vec::fixed<4> & q0,
  const arma::vec::fixed<3> & p0, bool inflate_cross = true)
{
  const std::size_t D = state_dim_from_landmark_count(N);
  x.set_size(D);
  x.zeros();
  x.subvec(0, kNavStateDim - 1) = make_nav(q0, p0).x;
  slots.clear();
  for (std::size_t i = 0; i < N; ++i) {
    LandmarkSlot s;
    s.id = static_cast<LandmarkId>(8000 + i);
    slots.push_back(s);
    const std::size_t i0 = landmark_state_index0(i);
    x(i0) = p0(0) + 0.4 * static_cast<double>(i) - 0.8;
    x(i0 + 1) = p0(1) - 0.25 * static_cast<double>(i);
    x(i0 + 2) = 1.2 + 0.15 * static_cast<double>(i % 5);
  }
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(D, D) * 0.025;
  if (N > 0 && inflate_cross) {
    A.submat(0, kNavStateDim, kNavStateDim - 1, D - 1) *= 2.5;
    if (N > 1) {
      A.submat(kNavStateDim, kNavStateDim, D - 1, D - 1) *= 1.5;
    }
  }
  if (!inflate_cross && N > 0) {
    // Zero nav–landmark and landmark–landmark cross for negative control setup.
    A.submat(0, kNavStateDim, kNavStateDim - 1, D - 1).zeros();
    A.submat(kNavStateDim, 0, D - 1, kNavStateDim - 1).zeros();
  }
  P = A * A.t();
  P = 0.5 * (P + P.t());
  return normalize_quaternion_state_covariance(x, P);
}

CameraModelConfig distorted_cam()
{
  CameraModelConfig m = make_default_slam_payload_camera_model();
  m.intrinsics.distortion_k(0) = -0.28;
  m.intrinsics.distortion_k(1) = 0.08;
  EXPECT_TRUE(nam::finalize_camera_model(m));
  return m;
}

double abs_max(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

void write_csv_header(std::ofstream & f)
{
  f << "fixture,N,dt_s,structured_dense_discrepancy,omit_cross_discrepancy,"
       "omit_cross_detected,result\n";
}

}  // namespace

TEST(NamA35GateP, ExtractBlocksMatchDenseSubmatrices)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.1, -0.2, 0.3), q));
  for (std::size_t N : {1u, 25u, 50u, 100u}) {
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synth(N, 11u + static_cast<unsigned>(N), x, P, slots, q, v3(1, -2, 15)));
    const std::size_t slot = N / 2;
    const std::size_t i0 = landmark_state_index0(slot);
    LandmarkCovarianceBlocks b;
    ASSERT_TRUE(extract_landmark_covariance_blocks(P, i0, b)) << N;
    EXPECT_EQ(b.P_RR.n_rows, static_cast<arma::uword>(kNavStateDim));
    EXPECT_LT(abs_max(b.P_RR, P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1)), 1e-15);
    EXPECT_LT(abs_max(b.P_Rm, P.submat(0, i0, kNavStateDim - 1, i0 + 2)), 1e-15);
    EXPECT_LT(abs_max(b.P_mm, P.submat(i0, i0, i0 + 2, i0 + 2)), 1e-15);
    EXPECT_LT(abs_max(b.P_mR, b.P_Rm.t()), 1e-12);
  }
}

TEST(NamA35GateP, StructuredVsDenseProjectionCovariance)
{
  CameraModelConfig cam = distorted_cam();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.25, -0.15, 0.4), q));

  const std::string path = artifacts_dir() + "/projection_covariance_dense_ref.csv";
  std::ofstream csv(path);
  ASSERT_TRUE(csv.good()) << path;
  write_csv_header(csv);

  double max_disc = 0.0;
  for (std::size_t N : {0u, 1u, 25u, 50u, 100u}) {
    if (N == 0) {
      csv << "N0,0,0,NA,NA,NA,SKIP_no_landmark\n";
      continue;
    }
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synth(N, 42u + static_cast<unsigned>(N), x, P, slots, q, v3(2, -1, 14)));
    const std::size_t slot = (N > 1) ? N / 3 : 0;
    const std::size_t i0 = landmark_state_index0(slot);
    NavigationState nav(x.subvec(0, kNavStateDim - 1));
    arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});

    nam::LandmarkProjectionJacobians jac;
    ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac)) << N;

    LandmarkCovarianceBlocks blocks;
    ASSERT_TRUE(extract_landmark_covariance_blocks(P, i0, blocks));
    arma::mat::fixed<2, 2> Sigma_s, Sigma_d;
    ASSERT_TRUE(compute_projected_pixel_covariance(jac.H_R, jac.H_m, blocks, Sigma_s));
    ASSERT_TRUE(dense_projected_pixel_covariance(P, jac.H_R, jac.H_m, i0, Sigma_d));
    const double disc = abs_max(Sigma_s, Sigma_d);
    max_disc = std::max(max_disc, disc);
    EXPECT_LT(disc, kDenseTol) << N;
    EXPECT_TRUE(projected_covariance_is_valid(Sigma_s));

    arma::mat::fixed<2, 2> S;
    ASSERT_TRUE(compute_projection_innovation_covariance(Sigma_s, R_uv(), S));
    EXPECT_TRUE(innovation_covariance_is_pd(S));

    // Negative control: omit nav–landmark cross terms → detectable discrepancy.
    LandmarkCovarianceBlocks indep = blocks;
    indep.P_Rm.zeros();
    indep.P_mR.zeros();
    arma::mat::fixed<2, 2> Sigma_omit;
    ASSERT_TRUE(compute_projected_pixel_covariance(jac.H_R, jac.H_m, indep, Sigma_omit));
    const double omit_disc = abs_max(Sigma_omit, Sigma_d);
    const bool detected = omit_disc > 10.0 * kDenseTol;
    EXPECT_TRUE(detected) << "N=" << N << " omit_disc=" << omit_disc;

    csv << "dense_ref," << N << ",0," << disc << "," << omit_disc << ","
        << (detected ? 1 : 0) << "," << (disc < kDenseTol && detected ? "PASS" : "FAIL")
        << "\n";
  }
  csv << "# max_structured_dense_discrepancy=" << max_disc << "\n";
  std::cout << "GateP max structured/dense discrepancy: " << max_disc << "\n";
}

TEST(NamA35GateP, TemporaryPriorPropagatesCrossBlocks)
{
  CameraModelConfig cam = distorted_cam();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.05, 0.1, -0.2), q));

  for (double dt : {0.0, 0.032, 0.1}) {
    for (std::size_t N : {1u, 25u, 50u}) {
      arma::vec x;
      arma::mat P;
      std::vector<LandmarkSlot> slots;
      ASSERT_TRUE(build_synth(
        N, 90u + static_cast<unsigned>(N), x, P, slots, q, v3(0.5, 1.0, 12.0)));

      NamConfig cfg = NamConfig::ShippedDefaults();
      NavigationFilter filt(
        cfg.motion_config(), cfg.noise_config(), cfg.max_landmarks(),
        cfg.visual_correction_config());
      ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(
        filt, x, P, slots));

      const arma::vec x_before = filt.augmented_state();
      const arma::mat P_before = filt.augmented_covariance();

      arma::vec x_tmp;
      arma::mat P_tmp;
      ASSERT_TRUE(filt.predict_temporary(dt, x_tmp, P_tmp)) << dt << " N=" << N;

      // Authoritative estimate unchanged.
      EXPECT_EQ(arma::abs(filt.augmented_state() - x_before).max(), 0.0);
      EXPECT_EQ(arma::abs(filt.augmented_covariance() - P_before).max(), 0.0);

      const std::size_t i0 = landmark_state_index0(0);
      LandmarkCovarianceBlocks blocks;
      ASSERT_TRUE(extract_landmark_covariance_blocks(P_tmp, i0, blocks));

      // P_mm static under landmark dynamics.
      EXPECT_LT(
        abs_max(blocks.P_mm, P_before.submat(i0, i0, i0 + 2, i0 + 2)), 1e-12)
        << "dt=" << dt;

      NavigationState nav(x_tmp.subvec(0, kNavStateDim - 1));
      arma::vec::fixed<3> m_W({x_tmp(i0), x_tmp(i0 + 1), x_tmp(i0 + 2)});
      auto unc = compute_landmark_projection_uncertainty(
        slots[0].id, nav, m_W, cam, P_tmp, i0, R_uv());
      ASSERT_EQ(unc.status, ProjectionUncertaintyStatus::Ok)
        << nam::to_string(unc.status) << " dt=" << dt << " N=" << N;

      arma::mat::fixed<2, 2> Sigma_d;
      nam::LandmarkProjectionJacobians jac;
      ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));
      ASSERT_TRUE(dense_projected_pixel_covariance(
        P_tmp, jac.H_R, jac.H_m, i0, Sigma_d));
      EXPECT_LT(abs_max(unc.Sigma_projection, Sigma_d), kDenseTol);
    }
  }
}

TEST(NamA35GateP, StaleCrossBlocksDetectableAfterTemporaryPredict)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.02, -0.03, 0.08), q));

  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synth(10, 13u, x, P, slots, q, v3(0, 0, 12)));

  NamConfig cfg = NamConfig::ShippedDefaults();
  NavigationFilter filt(
    cfg.motion_config(), cfg.noise_config(), cfg.max_landmarks(),
    cfg.visual_correction_config());
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(
    filt, x, P, slots));

  const arma::mat P_auth = filt.augmented_covariance();
  const arma::vec x_auth = filt.augmented_state();

  arma::vec x_tmp;
  arma::mat P_tmp;
  ASSERT_TRUE(filt.predict_temporary(0.05, x_tmp, P_tmp));
  EXPECT_EQ(arma::abs(filt.augmented_covariance() - P_auth).max(), 0.0);
  EXPECT_EQ(arma::abs(filt.augmented_state() - x_auth).max(), 0.0);

  CameraPriorResult prior;
  prior.status = nam::CameraPriorStatus::Ok;
  prior.nav.x = x_tmp.subvec(0, kNavStateDim - 1);
  prior.P_aug = P_tmp;
  prior.has_augmented_covariance = true;
  ASSERT_TRUE(extract_navigation_covariance(prior.P_aug, prior.P_RR));

  const std::size_t i0 = landmark_state_index0(3);
  LandmarkCovarianceBlocks b_tmp, b_auth;
  ASSERT_TRUE(extract_landmark_covariance_blocks(prior.P_aug, i0, b_tmp));
  ASSERT_TRUE(extract_landmark_covariance_blocks(P_auth, i0, b_auth));

  LandmarkCovarianceBlocks mixed = b_tmp;
  mixed.P_Rm = b_auth.P_Rm;
  mixed.P_mR = b_auth.P_mR;
  NavigationState nav(prior.nav.x);
  arma::vec::fixed<3> m_W({x_tmp(i0), x_tmp(i0 + 1), x_tmp(i0 + 2)});
  nam::LandmarkProjectionJacobians jac;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, jac));
  arma::mat::fixed<2, 2> Sigma_ok, Sigma_mixed, Sigma_dense;
  ASSERT_TRUE(compute_projected_pixel_covariance(jac.H_R, jac.H_m, b_tmp, Sigma_ok));
  ASSERT_TRUE(compute_projected_pixel_covariance(jac.H_R, jac.H_m, mixed, Sigma_mixed));
  ASSERT_TRUE(dense_projected_pixel_covariance(prior.P_aug, jac.H_R, jac.H_m, i0, Sigma_dense));
  EXPECT_LT(abs_max(Sigma_ok, Sigma_dense), kDenseTol);
  EXPECT_GT(abs_max(Sigma_mixed, Sigma_dense), kDenseTol)
    << "stale cross-blocks must be detectable";
}

TEST(NamA35GateP, InvalidCovarianceRejectedExplicitly)
{
  LandmarkCovarianceBlocks blocks;
  blocks.P_RR = arma::eye(kNavStateDim, kNavStateDim);
  blocks.P_Rm = arma::zeros(kNavStateDim, 3);
  blocks.P_mR = arma::zeros(3, kNavStateDim);
  blocks.P_mm = arma::eye(3, 3);
  // Force invalid PSD: negative eigenvalue in projected space via bad H.
  arma::mat H_R = arma::zeros(2, kNavStateDim);
  arma::mat H_m = arma::zeros(2, 3);
  H_R(0, 7) = 1.0;
  H_R(1, 8) = 1.0;
  blocks.P_RR(7, 7) = -1.0;  // invalid
  arma::mat::fixed<2, 2> Sigma;
  ASSERT_TRUE(compute_projected_pixel_covariance(H_R, H_m, blocks, Sigma));
  EXPECT_FALSE(projected_covariance_is_valid(Sigma));

  arma::mat::fixed<2, 2> Sbad;
  Sbad.eye();
  Sbad(0, 0) = -2.0;
  EXPECT_FALSE(innovation_covariance_is_pd(Sbad));

  arma::mat::fixed<2, 2> Sok;
  Sok.eye();
  Sok *= 4.0;
  arma::vec::fixed<2> r({1.0, -0.5});
  double d2 = 0.0;
  ASSERT_TRUE(mahalanobis_distance_squared(r, Sok, d2));
  EXPECT_NEAR(d2, (1.0 * 1.0 + 0.25) / 4.0, 1e-12);
}

TEST(NamA35GateP, CharacterizationScalesWithUncertainty)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(v3(0.0, 0.0, 0.0), q));
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synth(1, 3u, x, P, slots, q, v3(0, 0, 10), /*inflate_cross=*/false));

  // Isolate: scale position variance and check Sigma grows.
  const std::size_t i0 = landmark_state_index0(0);
  P.zeros();
  for (int i = 0; i < kNavStateDim; ++i) {
    P(i, i) = 1e-6;
  }
  P(i0, i0) = 0.01;
  P(i0 + 1, i0 + 1) = 0.01;
  P(i0 + 2, i0 + 2) = 0.01;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));

  NavigationState nav(x.subvec(0, kNavStateDim - 1));
  arma::vec::fixed<3> m_W({x(i0), x(i0 + 1), x(i0 + 2)});
  auto u1 = compute_landmark_projection_uncertainty(
    1, nav, m_W, cam, P, i0, R_uv());
  ASSERT_TRUE(u1.ok());

  P(i0, i0) = 1.0;
  P(i0 + 1, i0 + 1) = 1.0;
  P(i0 + 2, i0 + 2) = 1.0;
  auto u2 = compute_landmark_projection_uncertainty(
    1, nav, m_W, cam, P, i0, R_uv());
  ASSERT_TRUE(u2.ok());
  EXPECT_GT(arma::trace(u2.Sigma_projection), arma::trace(u1.Sigma_projection));

  std::ofstream f(artifacts_dir() + "/projection_uncertainty_characterization.csv");
  ASSERT_TRUE(f.good());
  f << "case,trace_Sigma,S00,S11\n";
  f << "lm_var_0.01," << arma::trace(u1.Sigma_projection) << ","
    << u1.S(0, 0) << "," << u1.S(1, 1) << "\n";
  f << "lm_var_1.0," << arma::trace(u2.Sigma_projection) << ","
    << u2.S(0, 0) << "," << u2.S(1, 1) << "\n";
}

TEST(NamA35GateP, ProcessorRequestRetainsAugmentedCovariance)
{
  using nam::LandmarkAugmentStatus;
  using nam::NavigationInitializationMeasurements;
  using nam::ProcessorStatus;
  using nam::Timestamp;
  using nam::quat_identity;

  constexpr Timestamp kMs = 1000000ULL;
  NamConfig cfg = NamConfig::ShippedDefaults();
  cfg.camera_time_prior.Camera_prior_enable = true;
  cfg.camera_time_prior.Camera_prior_mode = 0;
  cfg.attitude_scheduling.attitude_update_frequency_hz = 0.0;

  NavigationProcessor proc(cfg);
  NavigationInitializationMeasurements init;
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.01;
  init.set_attitude(quat_identity(), R);
  arma::mat::fixed<3, 3> Rp;
  Rp.eye();
  Rp *= 0.25;
  init.set_position_xyz(v3(1.0, 2.0, 10.0), Rp);
  ASSERT_EQ(proc.initialize(init, 10 * kMs).status, ProcessorStatus::Accepted);

  NavigationFilter & filt = const_cast<NavigationFilter &>(proc.filter());
  for (std::size_t i = 0; i < 5; ++i) {
    const LandmarkId id = static_cast<LandmarkId>(9000 + i);
    arma::mat C = arma::zeros(filt.augmented_state().n_elem, 3);
    C.submat(7, 0, 9, 2) = 0.01 * arma::eye(3, 3);
    arma::mat::fixed<3, 3> Plm;
    Plm.eye();
    Plm *= 0.05;
    ASSERT_EQ(
      filt.augment_landmark(id, v3(double(i), 1.0, 2.0), C, Plm).status,
      LandmarkAugmentStatus::Accepted);
  }

  const auto x0 = proc.filter().augmented_state();
  const auto P0 = proc.filter().augmented_covariance();
  const auto t0 = proc.estimator_timestamp();

  CameraModelConfig model = make_default_slam_payload_camera_model();
  model.generation = 1;
  auto r = proc.request_camera_prior(
    10 * kMs + 50 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_EQ(r.status, nam::CameraPriorStatus::Ok);
  EXPECT_TRUE(r.temporary_prediction);
  EXPECT_TRUE(r.has_augmented_covariance);
  EXPECT_EQ(r.P_aug.n_rows, P0.n_rows);
  EXPECT_EQ(r.P_aug.n_cols, P0.n_cols);
  EXPECT_EQ(proc.estimator_timestamp(), t0);
  EXPECT_EQ(arma::abs(proc.filter().augmented_state() - x0).max(), 0.0);
  EXPECT_EQ(arma::abs(proc.filter().augmented_covariance() - P0).max(), 0.0);

  const std::size_t i0 = landmark_state_index0(2);
  LandmarkCovarianceBlocks blocks;
  ASSERT_TRUE(extract_landmark_covariance_blocks(r.P_aug, i0, blocks));
  EXPECT_LT(abs_max(blocks.P_RR, r.P_RR), 1e-15);

  arma::vec x_tmp;
  arma::mat P_tmp;
  ASSERT_TRUE(filt.predict_temporary(0.05, x_tmp, P_tmp));
  arma::vec::fixed<3> m_W({x_tmp(i0), x_tmp(i0 + 1), x_tmp(i0 + 2)});
  nam::LandmarkProjectionJacobians jac;
  if (compute_landmark_projection_jacobians(r.nav, m_W, model, jac)) {
    auto unc = compute_landmark_projection_uncertainty(
      9002, r.nav, m_W, model, r.P_aug, i0, R_uv());
    EXPECT_EQ(unc.status, ProjectionUncertaintyStatus::Ok)
      << nam::to_string(unc.status);
  }
}
