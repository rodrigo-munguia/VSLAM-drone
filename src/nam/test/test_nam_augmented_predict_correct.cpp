/**
 * NAM-A2b.2: structured augmented prediction and full-state external correction.
 */

#include <cmath>
#include <iostream>

#include <gtest/gtest.h>

#include "augmented_prediction.hpp"
#include "covariance_math.hpp"
#include "landmark_index.hpp"
#include "measurement_correction.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "navigation_jacobians.hpp"
#include "navigation_measurements.hpp"
#include "navigation_measurements.hpp"
#include "navigation_model.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InnovationGatingConfig;
using nam::LandmarkId;
using nam::LandmarkSlot;
using nam::LinearMeasurementCorrectionConfig;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationState;
using nam::apply_nav_prefix_measurement_correction;
using nam::compute_navigation_process_covariance;
using nam::compute_navigation_transition_jacobian;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::kUnitQuatTol;
using nam::normalize_quaternion_state_covariance;
using nam::predict_augmented_covariance;
using nam::predict_navigation_state;
using nam::predicted_position_xy;
using nam::position_xy_jacobian;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;

namespace
{

constexpr double kPredTol = 1e-10;
constexpr double kCorrTol = 2e-9;

double g_gate_a_max_p = 0.0;
double g_gate_b_max_p = 0.0;
double g_nav_lowrank_joseph_max = 0.0;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<4> q4(double w, double x, double y, double z)
{
  return arma::vec::fixed<4>({w, x, y, z});
}

NavigationState make_nav(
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

bool build_synthetic(
  std::size_t N, unsigned seed, arma::vec & x, arma::mat & P, std::vector<LandmarkSlot> & slots)
{
  const std::size_t D = nam::state_dim_from_landmark_count(N);
  arma::vec::fixed<4> q;
  if (!quat_normalize(q4(0.52, 0.21, -0.31, 0.18), q)) {
    return false;
  }
  x.set_size(static_cast<arma::uword>(D));
  x.zeros();
  x.subvec(0, kNavStateDim - 1) =
    make_nav(q, v3(0.25, -0.1, 0.04), v3(8, -2, 1.8), v3(0.4, 0.15, -0.08)).x;
  slots.clear();
  for (std::size_t i = 0; i < N; ++i) {
    LandmarkSlot slot;
    slot.id = static_cast<LandmarkId>(2000 + i);
    slots.push_back(slot);
    const std::size_t i0 = nam::landmark_state_index0(i);
    x(static_cast<arma::uword>(i0)) = 2.0 + static_cast<double>(i);
    x(static_cast<arma::uword>(i0 + 1)) = -1.0 - static_cast<double>(i);
    x(static_cast<arma::uword>(i0 + 2)) = 0.3 * static_cast<double>(i);
  }
  arma::arma_rng::set_seed(seed);
  const arma::uword Du = static_cast<arma::uword>(D);
  arma::mat A = arma::randn(Du, Du) * 0.035;
  if (N > 0) {
    A.submat(0, kNavStateDim, kNavStateDim - 1, Du - 1) *= 2.5;
  }
  P = A * A.t();
  P = 0.5 * (P + P.t());
  return normalize_quaternion_state_covariance(x, P);
}

bool dense_predict_ref(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  double dt,
  const MotionModelConfig & motion,
  const AccelerationNoiseConfig & noise,
  arma::vec & x_ref,
  arma::mat & P_ref)
{
  NavigationState nav_prior;
  nav_prior.x = x_prior.subvec(0, kNavStateDim - 1);
  arma::mat F, Q_d;
  NavigationState nav_pred;
  if (!compute_navigation_transition_jacobian(nav_prior, dt, motion, F) ||
      !compute_navigation_process_covariance(nav_prior, dt, motion, noise, Q_d) ||
      !predict_navigation_state(nav_prior, dt, motion, nav_pred)) {
    return false;
  }
  const arma::uword D = P_prior.n_rows;
  arma::mat F_aug = arma::eye(D, D);
  F_aug.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) = F;
  arma::mat Q_aug(D, D, arma::fill::zeros);
  Q_aug.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) = Q_d;
  P_ref = F_aug * P_prior * F_aug.t() + Q_aug;
  P_ref = 0.5 * (P_ref + P_ref.t());
  x_ref = x_prior;
  x_ref.subvec(0, kNavStateDim - 1) = nav_pred.x;
  return true;
}

bool dense_joseph_correction_ref(
  const arma::vec & x_prior,
  const arma::mat & P_prior,
  const arma::vec & innovation,
  const arma::mat & H_nav,
  const arma::mat & R,
  arma::vec & x_ref,
  arma::mat & P_ref)
{
  const arma::uword D = P_prior.n_rows;
  const arma::uword m = innovation.n_elem;
  arma::mat H_aug = arma::zeros(m, D);
  H_aug.cols(0, kNavStateDim - 1) = H_nav;
  arma::mat S = H_aug * P_prior * H_aug.t() + R;
  S = 0.5 * (S + S.t());
  arma::mat K;
  if (!arma::solve(K, S, (P_prior * H_aug.t()).t(), arma::solve_opts::likely_sympd)) {
    return false;
  }
  K = K.t();
  const arma::mat I = arma::eye(D, D);
  arma::mat A = I - K * H_aug;
  x_ref = x_prior + K * innovation;
  P_ref = A * P_prior * A.t() + K * R * K.t();
  P_ref = 0.5 * (P_ref + P_ref.t());
  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(x_ref.subvec(0, 3), Jq)) {
    return false;
  }
  arma::mat Jf(D, D, arma::fill::eye);
  Jf.submat(0, 0, 3, 3) = Jq;
  P_ref = Jf * P_ref * Jf.t();
  arma::vec::fixed<4> qn;
  if (!quat_normalize(x_ref.subvec(0, 3), qn)) {
    return false;
  }
  x_ref.subvec(0, 3) = qn;
  return true;
}

double min_eig(const arma::mat & P)
{
  arma::vec e;
  arma::eig_sym(e, 0.5 * (P + P.t()));
  return e.min();
}

}  // namespace

TEST(NamA2b2GateA, StructuredPredictionDenseReference)
{
  MotionModelConfig motion{0.2, 0.35};
  AccelerationNoiseConfig noise{0.12, 0.28};
  const double dt = 0.06;
  const std::size_t counts[] = {0, 1, 2, 10, 25, 50, 100};

  for (std::size_t N : counts) {
    SCOPED_TRACE(N);
    arma::vec x, x_ref;
    arma::mat P, P_ref;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synthetic(N, static_cast<unsigned>(N + 11), x, P, slots));

    NavigationFilter filt(motion, noise);
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
    arma::vec lm_before;
    if (N > 0) {
      lm_before = filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1);
    }

    ASSERT_TRUE(dense_predict_ref(filt.augmented_state(), filt.augmented_covariance(), dt, motion, noise, x_ref, P_ref));
    ASSERT_TRUE(filt.predict(dt));

    const double pe = arma::abs(filt.augmented_covariance() - P_ref).max();
  const double xe = arma::abs(filt.augmented_state() - x_ref).max();
    g_gate_a_max_p = std::max(g_gate_a_max_p, pe);
    EXPECT_LT(pe, kPredTol);
    EXPECT_LT(xe, kPredTol);
    if (N > 0) {
      EXPECT_LT(
        arma::abs(filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1) - lm_before).max(),
        1e-15);
      EXPECT_LT(arma::abs(
          filt.augmented_covariance().submat(kNavStateDim, kNavStateDim, P_ref.n_rows - 1, P_ref.n_cols - 1) -
          P_ref.submat(kNavStateDim, kNavStateDim, P_ref.n_rows - 1, P_ref.n_cols - 1)).max(),
        1e-14);
    }
    const arma::vec q = filt.state().quaternion();
    EXPECT_NEAR(arma::norm(q), 1.0, kUnitQuatTol);
    EXPECT_LT(std::abs(arma::as_scalar(q.t() * P_ref.submat(0, 0, 3, 3) * q)), 1e-9);
  }
}

TEST(NamA2b2GateA, WrongJacobianNegativeControl)
{
  MotionModelConfig motion;
  AccelerationNoiseConfig noise{0.1, 0.2};
  const double dt = 0.05;
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(5, 99, x, P, slots));
  NavigationState nav;
  nav.x = x.subvec(0, kNavStateDim - 1);
  NavigationState nav_pred;
  ASSERT_TRUE(predict_navigation_state(nav, dt, motion, nav_pred));
  arma::mat F_wrong;
  ASSERT_TRUE(compute_navigation_transition_jacobian(nav_pred, dt, motion, F_wrong));
  arma::mat F_right, Q_d;
  ASSERT_TRUE(compute_navigation_transition_jacobian(nav, dt, motion, F_right));
  ASSERT_TRUE(compute_navigation_process_covariance(nav, dt, motion, noise, Q_d));
  arma::mat P_right, P_wrong;
  ASSERT_TRUE(predict_augmented_covariance(P, F_right, Q_d, P_right));
  ASSERT_TRUE(predict_augmented_covariance(P, F_wrong, Q_d, P_wrong));
  EXPECT_GT(arma::abs(P_right - P_wrong).max(), 1e-8);
}

TEST(NamA2b2GateB, LowRankVersusDenseJoseph)
{
  const std::size_t N = 25;
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(N, 123, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  const NavigationState nav = filt.state();
  arma::vec innovation = arma::vec::fixed<2>({0.1, -0.05});
  const arma::mat H = position_xy_jacobian();
  arma::mat R = arma::eye(2, 2) * 0.02;

  arma::vec x_ref, x_lr;
  arma::mat P_ref, P_lr;
  ASSERT_TRUE(dense_joseph_correction_ref(
    filt.augmented_state(), filt.augmented_covariance(), innovation, H, R, x_ref, P_ref));

  LinearMeasurementCorrectionConfig cfg;
  ASSERT_EQ(
    apply_nav_prefix_measurement_correction(
      filt.augmented_state(), filt.augmented_covariance(), innovation, H, R, cfg, x_lr, P_lr).status,
    MeasurementUpdateStatus::Accepted);

  const double pe = arma::abs(P_lr - P_ref).max();
  g_gate_b_max_p = std::max(g_gate_b_max_p, pe);
  EXPECT_LT(pe, kCorrTol);
  EXPECT_LT(arma::abs(x_lr - x_ref).max(), kCorrTol);
}

TEST(NamA2b2GateB, IndirectLandmarkCorrection)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(3, 77, x, P, slots));
  const arma::vec lm0 = x.subvec(kNavStateDim, x.n_elem - 1);

  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  arma::vec::fixed<3> z = v3(8.5, -2.5, 2.0);
  auto mur = filt.update_position_xyz(z, arma::eye(3, 3) * 0.01);
  ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
  const arma::vec lm1 = filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1);
  EXPECT_GT(arma::norm(lm1 - lm0), 1e-6);
}

TEST(NamA2b2GateB, ZeroCrossCovarianceLandmarksUnchanged)
{
  const std::size_t D = nam::state_dim_from_landmark_count(2);
  arma::vec x;
  x.randn(D);
  x(0) = 1.0;
  std::vector<LandmarkSlot> slots = {{2000}, {2001}};
  arma::mat P = arma::eye(D, D) * 0.1;
  P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1) *= 2.0;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x, P));

  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  const arma::vec lm0 = filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1);
  const arma::mat P_mm0 =
    filt.augmented_covariance().submat(kNavStateDim, kNavStateDim, D - 1, D - 1);

  auto mur = filt.update_altitude(filt.state().position_world()(2) + 0.2, 0.05);
  ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::norm(
      filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1) - lm0), 1e-12);
  EXPECT_LT(arma::abs(
      filt.augmented_covariance().submat(kNavStateDim, kNavStateDim, D - 1, D - 1) - P_mm0).max(), 1e-12);
}

TEST(NamA2b2GateB, NavigationMarginalEquivalence)
{
  arma::vec x_aug;
  arma::mat P_aug;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(4, 44, x_aug, P_aug, slots));

  NavigationState nav;
  nav.x = x_aug.subvec(0, kNavStateDim - 1);
  const arma::mat P_nav = P_aug.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);

  NavigationFilter nav_only;
  ASSERT_TRUE(nav_only.initialize(nav, P_nav));

  NavigationFilter aug;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(aug, x_aug, P_aug, slots));

  const arma::vec::fixed<2> z = arma::vec::fixed<2>({3.2, -0.8});
  arma::mat::fixed<2, 2> R = arma::eye(2, 2) * 0.03;
  const auto r0 = nav_only.update_position_xy(z, R);
  const auto r1 = aug.update_position_xy(z, R);
  EXPECT_EQ(r0.status, r1.status);
  EXPECT_NEAR(r0.nis, r1.nis, 1e-12);
  EXPECT_LT(arma::abs(nav_only.state().x - aug.state().x).max(), 1e-11);
  EXPECT_LT(arma::abs(nav_only.covariance() - aug.covariance()).max(), 1e-10);
}

TEST(NamA2b2Integrated, PredictCorrectSequence100Landmarks)
{
  MotionModelConfig motion{0.15, 0.25};
  AccelerationNoiseConfig noise{0.08, 0.18};
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(100, 501, x, P, slots));
  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  ASSERT_TRUE(filt.predict(0.04));
  ASSERT_EQ(
    filt.update_attitude(
      filt.state().quaternion(), arma::eye(3, 3) * 1e-4).status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(
    filt.update_position_xy(filt.state().position_world().subvec(0, 1), arma::eye(2, 2) * 0.02).status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(filt.update_altitude(filt.state().position_world()(2), 0.01).status,
    MeasurementUpdateStatus::Accepted);

  EXPECT_TRUE(filt.state().is_finite());
  EXPECT_GT(min_eig(filt.augmented_covariance()), -1e-8);
  EXPECT_EQ(filt.landmark_count(), 100u);
}

TEST(NamA2b2Predecessor, DenseReferenceAllExternalTypesAtN25)
{
  const std::size_t N = 25;
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(N, 321, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  const NavigationState nav = filt.state();
  InnovationGatingConfig gate_off;
  gate_off.enabled = false;

  {
    const arma::vec::fixed<3> z = nav.position_world();
    const arma::mat H = nam::position_xyz_jacobian();
    arma::mat R = arma::eye(3, 3) * 0.02;
    arma::vec x_ref, x_lr;
    arma::mat P_ref, P_lr;
    const arma::vec innov = z - nam::predicted_position_xyz(nav);
    ASSERT_TRUE(dense_joseph_correction_ref(
      filt.augmented_state(), filt.augmented_covariance(), innov, H, R, x_ref, P_ref));
    ASSERT_EQ(
      apply_nav_prefix_measurement_correction(
        filt.augmented_state(), filt.augmented_covariance(), innov, H, R,
        LinearMeasurementCorrectionConfig{}, x_lr, P_lr).status,
      MeasurementUpdateStatus::Accepted);
    EXPECT_LT(arma::abs(P_lr - P_ref).max(), kCorrTol);
    filt = NavigationFilter();
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  }

  {
    const double z = nav.position_world()(2) + 0.05;
    const arma::mat H = nam::altitude_jacobian();
    arma::mat R(1, 1);
    R(0, 0) = 0.01;
    arma::vec x_ref, x_lr;
    arma::mat P_ref, P_lr;
    arma::vec innov(1);
    innov(0) = z - nam::predicted_altitude(nav);
    ASSERT_TRUE(dense_joseph_correction_ref(
      filt.augmented_state(), filt.augmented_covariance(), innov, H, R, x_ref, P_ref));
    LinearMeasurementCorrectionConfig cfg;
    ASSERT_EQ(
      apply_nav_prefix_measurement_correction(
        filt.augmented_state(), filt.augmented_covariance(), innov, H, R, cfg, x_lr, P_lr).status,
      MeasurementUpdateStatus::Accepted);
    EXPECT_LT(arma::abs(P_lr - P_ref).max(), kCorrTol);
    filt = NavigationFilter();
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  }

  {
    const arma::vec::fixed<3> z = nav.velocity_world();
    const arma::mat H = nam::velocity_world_jacobian();
    arma::mat R = arma::eye(3, 3) * 0.03;
    arma::vec x_ref, x_lr;
    arma::mat P_ref, P_lr;
    const arma::vec innov = z - nam::predicted_velocity_world(nav);
    ASSERT_TRUE(dense_joseph_correction_ref(
      filt.augmented_state(), filt.augmented_covariance(), innov, H, R, x_ref, P_ref));
    LinearMeasurementCorrectionConfig cfg;
    ASSERT_EQ(
      apply_nav_prefix_measurement_correction(
        filt.augmented_state(), filt.augmented_covariance(), innov, H, R, cfg, x_lr, P_lr).status,
      MeasurementUpdateStatus::Accepted);
    EXPECT_LT(arma::abs(P_lr - P_ref).max(), kCorrTol);
    filt = NavigationFilter();
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  }

  {
    InnovationGatingConfig g_off;
    g_off.enabled = false;
    const arma::vec::fixed<4> q_meas = nav.quaternion();
    auto mur = filt.update_attitude(q_meas, arma::eye(3, 3) * 1e-4, g_off);
    ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
    EXPECT_TRUE(filt.state().is_finite());
    filt = NavigationFilter();
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  }

  const arma::vec::fixed<2> z_xy = nav.position_world().subvec(0, 1);
  arma::mat R_xy = arma::eye(2, 2) * 0.02;
  const arma::mat H_xy = nam::position_xy_jacobian();
  arma::vec innov_xy = z_xy - nam::predicted_position_xy(nav);
  arma::vec x_ref, x_lr;
  arma::mat P_ref, P_lr;
  ASSERT_TRUE(dense_joseph_correction_ref(
    filt.augmented_state(), filt.augmented_covariance(), innov_xy, H_xy, R_xy, x_ref, P_ref));
  LinearMeasurementCorrectionConfig cfg;
  ASSERT_EQ(
    apply_nav_prefix_measurement_correction(
      filt.augmented_state(), filt.augmented_covariance(), innov_xy, H_xy, R_xy, cfg, x_lr, P_lr).status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::abs(P_lr - P_ref).max(), kCorrTol);
}

TEST(NamA2b2Predecessor, DenseJosephAtN100Xyz)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(100, 616, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  const NavigationState nav = filt.state();
  const arma::vec::fixed<3> z = nav.position_world();
  const arma::mat H = nam::position_xyz_jacobian();
  arma::mat R = arma::eye(3, 3) * 0.015;
  const arma::vec innov = z - nam::predicted_position_xyz(nav);
  arma::vec x_ref, x_lr;
  arma::mat P_ref, P_lr;
  ASSERT_TRUE(dense_joseph_correction_ref(
    filt.augmented_state(), filt.augmented_covariance(), innov, H, R, x_ref, P_ref));
  LinearMeasurementCorrectionConfig cfg;
  ASSERT_EQ(
    apply_nav_prefix_measurement_correction(
      filt.augmented_state(), filt.augmented_covariance(), innov, H, R, cfg, x_lr, P_lr).status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::abs(P_lr - P_ref).max(), kCorrTol);
}

TEST(NamA2b2Predecessor, GatedRejectionPreservesAugmentedState)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(5, 909, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  const arma::vec x0 = filt.augmented_state();
  const arma::mat P0 = filt.augmented_covariance();

  InnovationGatingConfig tight;
  tight.enabled = true;
  tight.nis_threshold = 1e-12;
  const arma::vec::fixed<2> z_bad({100.0, -50.0});
  auto mur = filt.update_position_xy(z_bad, arma::eye(2, 2) * 0.01, tight);
  EXPECT_EQ(mur.status, MeasurementUpdateStatus::Gated);
  EXPECT_EQ(arma::abs(filt.augmented_state() - x0).max(), 0.0);
  EXPECT_EQ(arma::abs(filt.augmented_covariance() - P0).max(), 0.0);
}

TEST(NamA2b2Predecessor, RepeatedPredictCorrectRemainsValid)
{
  MotionModelConfig motion{0.12, 0.2};
  AccelerationNoiseConfig noise{0.06, 0.12};
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(15, 707, x, P, slots));
  NavigationFilter filt(motion, noise);
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  InnovationGatingConfig g_off;
  g_off.enabled = false;
  for (int k = 0; k < 4; ++k) {
    ASSERT_TRUE(filt.predict(0.05));
    ASSERT_EQ(
      filt.update_position_xy(filt.state().position_world().subvec(0, 1), arma::eye(2, 2) * 0.02, g_off).status,
      MeasurementUpdateStatus::Accepted);
    EXPECT_GT(min_eig(filt.augmented_covariance()), -1e-8);
  }
}

TEST(NamA2b2NavOnly, LowRankJosephMatchesDenseAtN0)
{
  NavigationState nav = make_nav(
    arma::vec::fixed<4>({0.96, 0.1, 0.2, 0}), v3(0.2, -0.1, 0), v3(1, 2, 3), v3(0.1, 0.2, 0));
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.1;
  arma::vec innovation(2);
  innovation = arma::vec::fixed<2>({0.05, -0.02});
  const arma::mat H = position_xy_jacobian();
  arma::mat R = arma::eye(2, 2) * 0.01;
  arma::vec x_ref, x_lr;
  arma::mat P_ref, P_lr;
  ASSERT_TRUE(dense_joseph_correction_ref(nav.x, P, innovation, H, R, x_ref, P_ref));
  LinearMeasurementCorrectionConfig cfg;
  ASSERT_EQ(
    apply_nav_prefix_measurement_correction(nav.x, P, innovation, H, R, cfg, x_lr, P_lr).status,
    MeasurementUpdateStatus::Accepted);
  g_nav_lowrank_joseph_max = arma::abs(P_lr - P_ref).max();
  EXPECT_LT(g_nav_lowrank_joseph_max, 1e-11);
}

// NAM-A2b.4 preliminary: dense Joseph reference for augmented attitude correction.
TEST(NamA2b4Prelim, DenseJosephAttitudeAugmented)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic(25, 4242, x, P, slots));
  // Ensure nontrivial q–landmark cross and inter-landmark blocks.
  ASSERT_GT(
    arma::abs(P.submat(0, kNavStateDim, 3, P.n_cols - 1)).max(), 1e-6);
  ASSERT_GT(
    arma::abs(P.submat(kNavStateDim, kNavStateDim, P.n_rows - 1, P.n_cols - 1)).max(),
    1e-6);

  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  const NavigationState nav = filt.state();
  const arma::vec::fixed<4> q_ref = nav.quaternion();

  arma::vec::fixed<4> dq;
  ASSERT_TRUE(nam::quat_exp_map(v3(0.04, -0.03, 0.02), dq));
  const arma::vec::fixed<4> q_meas = nam::quat_multiply(q_ref, dq);

  arma::mat::fixed<3, 3> R_theta = {
    {2.0e-4, 1.0e-5, -2.0e-5},
    {1.0e-5, 3.0e-4, 1.5e-5},
    {-2.0e-5, 1.5e-5, 2.5e-4}};
  R_theta = 0.5 * (R_theta + R_theta.t());

  arma::vec::fixed<4> q_al;
  ASSERT_TRUE(nam::prepare_aligned_attitude_measurement(q_meas, q_ref, q_al));
  arma::mat::fixed<3, 3> R_obs;
  ASSERT_TRUE(nam::transform_attitude_observation_covariance(q_ref, q_al, R_theta, R_obs));
  arma::vec::fixed<3> h;
  ASSERT_TRUE(nam::predicted_attitude_observation(nav, q_ref, h));
  const arma::vec innovation =
    nam::relative_quaternion_observation(q_ref, q_al) - h;
  arma::mat H;
  ASSERT_TRUE(nam::attitude_observation_jacobian(nav, q_ref, H));

  arma::vec x_ref, x_prod;
  arma::mat P_ref, P_prod;
  ASSERT_TRUE(dense_joseph_correction_ref(
    filt.augmented_state(), filt.augmented_covariance(), innovation, H,
    arma::mat(R_obs), x_ref, P_ref));

  InnovationGatingConfig g_off;
  g_off.enabled = false;
  auto mur = filt.update_attitude(q_meas, R_theta, g_off);
  ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
  x_prod = filt.augmented_state();
  P_prod = filt.augmented_covariance();

  const double max_x = arma::abs(x_prod - x_ref).max();
  const double max_P = arma::abs(P_prod - P_ref).max();
  const arma::vec dm = x_prod.subvec(kNavStateDim, x_prod.n_elem - 1) -
                       x.subvec(kNavStateDim, x.n_elem - 1);
  EXPECT_LT(max_x, kCorrTol);
  EXPECT_LT(max_P, kCorrTol);
  EXPECT_GT(arma::norm(dm), 1e-8);
  EXPECT_LT(
    std::abs(arma::as_scalar(
      x_prod.subvec(0, 3).t() * P_prod.submat(0, 0, 3, 3) * x_prod.subvec(0, 3))),
    1e-8);
  EXPECT_GT(min_eig(P_prod), -1e-8);
  std::cout << "NAM_A2B4_ATT_DENSE_MAX_X=" << max_x
            << " MAX_P=" << max_P
            << " NIS=" << mur.nis
            << " ||dm||=" << arma::norm(dm) << std::endl;
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  std::cout << "NAM_A2B2_GATE_A_MAX_P=" << g_gate_a_max_p << std::endl;
  std::cout << "NAM_A2B2_GATE_B_MAX_P=" << g_gate_b_max_p << std::endl;
  std::cout << "NAM_A2B2_NAV_LR_JOSEPH_MAX=" << g_nav_lowrank_joseph_max << std::endl;
  return rc;
}