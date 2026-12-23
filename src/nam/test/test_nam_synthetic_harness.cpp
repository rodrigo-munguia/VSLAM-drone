/**
 * NAM-A2b.6 Gate A — synthetic harness and A2b.5 follow-up verification.
 */

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "navigation_filter.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"
#include "visual_correction.hpp"
#include "visual_jacobians.hpp"
#include "visual_measurements.hpp"

#include "synthetic/synthetic_experiment.hpp"
#include "synthetic/synthetic_metrics.hpp"
#include "synthetic/synthetic_observation.hpp"
#include "synthetic/synthetic_trajectory.hpp"

using nam::AccelerationNoiseConfig;
using nam::CameraModelConfig;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::VisualCorrectionMathConfig;
using nam::VisualUpdateMode;
using nam::apply_visual_gain_policy;
using nam::apply_visual_low_rank_correction;
using nam::compute_landmark_projection_jacobians;
using nam::compute_visual_innovation_covariance;
using nam::compute_visual_state_measurement_cross_covariance;
using nam::kNavStateDim;
using nam::make_default_slam_payload_camera_model;
using nam::project_landmark;
using nam::quat_normalize;
using nam::solve_visual_kalman_gain;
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
using nam::synthetic::diagnose_covariance;
using nam::synthetic::generate_synthetic_measurements;
using nam::synthetic::independent_project_landmark_truth;
using nam::synthetic::run_estimator_experiment;
using nam::synthetic::truth_navigation_at;
using nam::synthetic::verify_trajectory_omega_consistency;

namespace
{

TEST(NamA2b6Harness, IndependentProjectionMatchesProductionCameraModel)
{
  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  nam::synthetic::TruthNavigation nav;
  ASSERT_TRUE(truth_navigation_at(
    TrajectoryKind::StraightTranslation, MountingFixture::McRigid, 1.2, nav));
  const arma::vec::fixed<3> m_W({5.0, -3.0, 0.2});
  arma::vec::fixed<2> uv_ind;
  double depth = 0.0;
  ASSERT_TRUE(independent_project_landmark_truth(nav, cam, m_W, uv_ind, depth));

  NavigationState ns;
  ns.set_quaternion(nav.q_WA);
  ns.set_omega_body(nav.omega_A);
  ns.set_position_world(nav.p_WA);
  ns.set_velocity_world(nav.v_WA);
  nam::LandmarkProjection prod;
  ASSERT_TRUE(project_landmark(ns, m_W, cam, prod));
  ASSERT_EQ(prod.status, nam::ProjectionStatus::ValidInsideImage);
  EXPECT_NEAR(uv_ind(0), prod.pixel(0), 1e-11);
  EXPECT_NEAR(uv_ind(1), prod.pixel(1), 1e-11);
}

TEST(NamA2b6Harness, TrajectoryAttitudeOmegaConsistency)
{
  EXPECT_TRUE(verify_trajectory_omega_consistency(
    TrajectoryKind::StraightTranslation, MountingFixture::McRigid, 1.0, 0.01, 1e-3));
}

TEST(NamA2b5FollowUp, MappingOnlyPrrPreRestoreDiscrepancyBounded)
{
  NavigationState nav;
  nav.set_quaternion(arma::vec::fixed<4>({0.96, 0.08, -0.12, 0.18}));
  arma::vec::fixed<4> qn;
  quat_normalize(nav.quaternion(), qn);
  nav.set_quaternion(qn);
  nav.set_position_world(arma::vec::fixed<3>({2.0, -1.0, 12.0}));
  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_W({15.0, 4.0, -0.3});

  const int D = kNavStateDim + 3;
  arma::vec x(D, arma::fill::randn);
  x.subvec(0, kNavStateDim - 1) = nav.x;
  arma::mat P = 0.02 * arma::eye(D, D);
  P.submat(7, kNavStateDim, 9, kNavStateDim + 2) = 0.25 * arma::eye(3, 3);
  P.submat(kNavStateDim, 7, kNavStateDim + 2, 9) = P.submat(7, kNavStateDim, 9, kNavStateDim + 2).t();

  const std::size_t i0 = kNavStateDim;
  nam::LandmarkProjectionJacobians J;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, J));
  const arma::vec::fixed<2> z = J.pixel + arma::vec::fixed<2>({0.4, -0.3});
  arma::mat C;
  ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(P, J.H_R, J.H_m, i0, C));
  arma::mat S;
  ASSERT_TRUE(compute_visual_innovation_covariance(C, J.H_R, J.H_m, i0, arma::eye(2, 2) * 4.0, S));
  arma::mat K;
  ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
  apply_visual_gain_policy(VisualUpdateMode::MappingOnly, K);
  const arma::vec innov = z - J.pixel;
  const arma::mat P_RR_prior = P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  const arma::mat P_before_restore =
    P - K * C.t() - C * K.t() + K * S * K.t();
  const double prr_disc = arma::abs(
    P_before_restore.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) - P_RR_prior).max();
  // Zero navigation gain rows ⇒ Joseph formula does not alter P_RR before symmetrization.
  EXPECT_LT(prr_disc, 1e-11);

  arma::vec x_out;
  arma::mat P_out;
  VisualCorrectionMathConfig cfg;
  const auto r = apply_visual_low_rank_correction(
    x, P, innov, C, S, K, VisualUpdateMode::MappingOnly, cfg, x_out, P_out);
  ASSERT_EQ(r.status, nam::MeasurementUpdateStatus::Accepted);
  EXPECT_DOUBLE_EQ(
    arma::norm(x_out.subvec(0, kNavStateDim - 1) - x.subvec(0, kNavStateDim - 1)), 0.0);
  EXPECT_NEAR(
    arma::abs(P_out.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) - P_RR_prior).max(), 0.0, 0.0);
}

TEST(NamA2b5FollowUp, FullStateIndirectVelocityAndOmegaCorrection)
{
  NavigationState nav;
  nav.set_quaternion(arma::vec::fixed<4>({0.98, 0.02, 0.06, -0.04}));
  arma::vec::fixed<4> qn;
  quat_normalize(nav.quaternion(), qn);
  nav.set_quaternion(qn);
  nav.set_omega_body(arma::vec::fixed<3>({0.12, -0.05, 0.03}));
  nav.set_position_world(arma::vec::fixed<3>({0.0, 0.0, 16.0}));
  nav.set_velocity_world(arma::vec::fixed<3>({1.0, 0.1, 0.0}));
  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  const arma::vec::fixed<3> m_W({20.0, -6.0, 0.5});

  const int D = kNavStateDim + 3;
  arma::vec x = arma::zeros(D);
  x.subvec(0, kNavStateDim - 1) = nav.x;
  x.subvec(kNavStateDim, kNavStateDim + 2) = m_W + arma::vec::fixed<3>({1.5, -1.0, 0.2});
  arma::mat P = 0.05 * arma::eye(D, D);
  P.submat(4, kNavStateDim, 6, kNavStateDim + 2).fill(0.35);
  P.submat(10, kNavStateDim, 12, kNavStateDim + 2).fill(0.22);
  P.submat(kNavStateDim, 4, kNavStateDim + 2, 6) = P.submat(4, kNavStateDim, 6, kNavStateDim + 2).t();
  P.submat(kNavStateDim, 10, kNavStateDim + 2, 12) = P.submat(10, kNavStateDim, 12, kNavStateDim + 2).t();

  nam::LandmarkProjectionJacobians J;
  ASSERT_TRUE(compute_landmark_projection_jacobians(nav, m_W, cam, J));
  const arma::vec::fixed<2> z = J.pixel + arma::vec::fixed<2>({1.0, -0.8});
  arma::mat C;
  ASSERT_TRUE(compute_visual_state_measurement_cross_covariance(P, J.H_R, J.H_m, kNavStateDim, C));
  arma::mat S;
  ASSERT_TRUE(compute_visual_innovation_covariance(C, J.H_R, J.H_m, kNavStateDim, arma::eye(2, 2) * 4.0, S));
  arma::mat K;
  ASSERT_TRUE(solve_visual_kalman_gain(C, S, K));
  const arma::vec innov = z - J.pixel;
  arma::vec x_out;
  arma::mat P_out;
  VisualCorrectionMathConfig cfg;
  const auto r = apply_visual_low_rank_correction(
    x, P, innov, C, S, K, VisualUpdateMode::FullState, cfg, x_out, P_out);
  ASSERT_EQ(r.status, nam::MeasurementUpdateStatus::Accepted);
  const arma::vec dx = x_out.subvec(0, kNavStateDim - 1) - x.subvec(0, kNavStateDim - 1);
  EXPECT_GT(arma::norm(dx.subvec(4, 6)), 1e-6);
  EXPECT_GT(arma::norm(dx.subvec(10, 12)), 1e-6);
}

TEST(NamA2b6GateA, KnownAnswerS0NavIndependenceAndMapRefinement)
{
  ExperimentConfig cfg;
  cfg.scenario = ScenarioKind::KnownAnswerS0;
  cfg.trajectory = TrajectoryKind::StraightTranslation;
  cfg.mounting = MountingFixture::McRigid;
  cfg.duration_s = 4.0;
  cfg.master_seed = 42;
  cfg.initial_landmark_count = 10;
  cfg.sigma_alpha = 0.0;
  cfg.sigma_accel = 0.0;

  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  const auto noise = default_noise_from_nam_config();
  SyntheticMeasurementBundle bundle;
  ASSERT_TRUE(generate_synthetic_measurements(cfg, cam, noise, bundle));
  SharedInitialState init;
  ASSERT_TRUE(build_shared_initial_state(cfg, bundle, init));

  RunTelemetry t_a0, t_a, t_b, t_c;
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::NavOnlyStrict, cfg, bundle, init, cam, t_a0));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::AugmentedNoVisual, cfg, bundle, init, cam, t_a));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::MappingOnly, cfg, bundle, init, cam, t_b));
  ASSERT_TRUE(run_estimator_experiment(EstimatorRole::FullStateVisual, cfg, bundle, init, cam, t_c));

  EXPECT_EQ(t_a0.prediction_count, t_b.prediction_count);
  EXPECT_EQ(t_a.prediction_count, t_b.prediction_count);
  EXPECT_NEAR(arma::norm(t_a0.nav_state_final - t_b.nav_state_final), 0.0, 1e-12);
  EXPECT_NEAR(arma::abs(t_a0.nav_cov_final - t_b.nav_cov_final).max(), 0.0, 1e-12);
  EXPECT_NEAR(arma::norm(t_a.nav_state_final - t_b.nav_state_final), 0.0, 1e-12);
  EXPECT_NEAR(arma::abs(t_a.nav_cov_final - t_b.nav_cov_final).max(), 0.0, 1e-12);

  EXPECT_LT(t_b.map_final.final_rmse, t_a.map_final.final_rmse);
  EXPECT_LE(t_b.cov_final.psd_relative_residual, 1e-6);
}

TEST(NamA2b5FollowUp, RepresentativeCovariancePsdScaleRelative)
{
  NavigationFilter f(MotionModelConfig{}, AccelerationNoiseConfig{}, 100);
  NavigationState nav;
  nav.set_position_world(arma::vec::fixed<3>({0.0, 0.0, 15.0}));
  ASSERT_TRUE(f.initialize(nav, 0.05 * arma::eye(13, 13)));
  const arma::mat R = arma::eye(3, 3);
  for (int i = 0; i < 100; ++i) {
    arma::mat C = arma::zeros(f.augmented_state().n_elem, 3);
    C.submat(7, 0, 9, 2) = 0.015 * arma::eye(3, 3);
    ASSERT_EQ(
      f.augment_landmark(static_cast<nam::LandmarkId>(3000 + i),
        arma::vec::fixed<3>({static_cast<double>(i % 10), static_cast<double>(i / 10), 0.1}), C, R)
        .status,
      nam::LandmarkAugmentStatus::Accepted);
    ASSERT_TRUE(f.predict(0.032));
  }
  const auto d = diagnose_covariance(f.augmented_covariance());
  EXPECT_GT(d.max_eig, 0.0);
  EXPECT_GE(d.min_eig, -1e-7);
  EXPECT_LE(d.psd_relative_residual, 1e-4);
}

}  // namespace