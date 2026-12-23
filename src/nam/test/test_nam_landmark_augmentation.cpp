/**
 * NAM-A2b.3: Cartesian landmark augmentation, removal, capacity.
 */

#include <cmath>
#include <iostream>
#include <vector>

#include <gtest/gtest.h>

#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::LandmarkRemoveStatus;
using nam::LandmarkSlot;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationState;
using nam::assemble_augmented_landmark_covariance;
using nam::build_navigation_dependent_landmark_covariance;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::kUnitQuatTol;
using nam::normalize_quaternion_state_covariance;
using nam::state_dim_from_landmark_count;

namespace
{

constexpr double kTol = 2e-9;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

NavigationState unit_nav()
{
  NavigationState s;
  s.x.zeros();
  s.x(0) = 1.0;
  s.set_position_world(v3(4.0, -1.0, 2.0));
  s.set_velocity_world(v3(0.2, 0.1, -0.05));
  return s;
}

bool init_nav_filter(NavigationFilter & filt)
{
  NavigationState nav = unit_nav();
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.08;
  P(7, 10) = P(10, 7) = 0.02;
  P(0, 3) = P(3, 0) = 0.004;
  if (!normalize_quaternion_state_covariance(nav.x, P)) {
    return false;
  }
  return filt.initialize(nav, P);
}

bool build_psd_state(std::size_t N, unsigned seed, arma::vec & x, arma::mat & P, std::vector<LandmarkSlot> & slots)
{
  const std::size_t D = state_dim_from_landmark_count(N);
  x.set_size(static_cast<arma::uword>(D));
  x.zeros();
  arma::vec::fixed<4> q;
  if (!nam::quat_normalize(arma::vec::fixed<4>({0.9, 0.1, -0.2, 0.15}), q)) {
    return false;
  }
  NavigationState nav;
  nav.set_quaternion(q);
  nav.set_position_world(v3(1, 2, 3));
  x.subvec(0, kNavStateDim - 1) = nav.x;
  slots.clear();
  for (std::size_t i = 0; i < N; ++i) {
    slots.push_back(LandmarkSlot{static_cast<LandmarkId>(5000 + i)});
    const std::size_t i0 = nam::landmark_state_index0(i);
    x(static_cast<arma::uword>(i0)) = static_cast<double>(i);
    x(static_cast<arma::uword>(i0 + 1)) = -static_cast<double>(i);
    x(static_cast<arma::uword>(i0 + 2)) = 0.5 * static_cast<double>(i);
  }
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(static_cast<arma::uword>(D), static_cast<arma::uword>(D)) * 0.04;
  P = A * A.t();
  P = 0.5 * (P + P.t());
  return normalize_quaternion_state_covariance(x, P);
}

bool dense_augment_ref(
  const arma::vec & x,
  const arma::mat & P,
  const arma::vec::fixed<3> & m,
  const arma::mat & C,
  const arma::mat & P_new,
  arma::vec & x_ref,
  arma::mat & P_ref)
{
  if (!assemble_augmented_landmark_covariance(P, C, P_new, P_ref)) {
    return false;
  }
  const arma::uword D = x.n_elem;
  x_ref.set_size(D + 3);
  x_ref.subvec(0, D - 1) = x;
  x_ref.subvec(D, D + 2) = m;
  return true;
}

arma::uvec retained_indices_after_removal(
  std::size_t slot_count, const std::vector<std::size_t> & remove_slots)
{
  std::vector<arma::uword> keep;
  keep.reserve(state_dim_from_landmark_count(slot_count));
  for (arma::uword i = 0; i < static_cast<arma::uword>(kNavStateDim); ++i) {
    keep.push_back(i);
  }
  for (std::size_t s = 0; s < slot_count; ++s) {
    bool drop = false;
    for (std::size_t r : remove_slots) {
      if (r == s) {
        drop = true;
        break;
      }
    }
    if (drop) {
      continue;
    }
    const std::size_t i0 = nam::landmark_state_index0(s);
    for (std::size_t k = 0; k < static_cast<std::size_t>(kLandmarkDim); ++k) {
      keep.push_back(static_cast<arma::uword>(i0 + k));
    }
  }
  return arma::uvec(keep);
}

double min_eig(const arma::mat & P)
{
  arma::vec e;
  arma::eig_sym(e, 0.5 * (P + P.t()));
  return e.min();
}

}  // namespace

TEST(NamA2b3GateA, GeneralAugmentDenseReference)
{
  const std::size_t counts[] = {0, 1, 2, 10, 25, 50, 99};
  for (std::size_t N : counts) {
    SCOPED_TRACE(N);
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_psd_state(N, static_cast<unsigned>(N + 3), x, P, slots));

    NavigationFilter filt;
    ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

    const arma::vec::fixed<3> m = v3(9.0, -3.0, 1.1);
    arma::mat P_before = filt.augmented_covariance();
    arma::mat C = P_before * arma::randn(P_before.n_rows, 3) * 0.002;
    const arma::mat P_new = arma::eye(3, 3) * 0.05;
    const arma::vec q = filt.augmented_state().subvec(0, 3);
    for (arma::uword j = 0; j < 3; ++j) {
      const double radial = arma::as_scalar(q.t() * C.submat(0, j, 3, j));
      C.submat(0, j, 3, j) -= q * radial;
    }

    arma::vec x_ref, x_before = filt.augmented_state();
    arma::mat P_ref;
    ASSERT_TRUE(dense_augment_ref(x_before, P_before, m, C, P_new, x_ref, P_ref));

    ASSERT_EQ(
      filt.augment_landmark(static_cast<LandmarkId>(9000 + N), m, C, P_new).status,
      LandmarkAugmentStatus::Accepted);

    EXPECT_LT(arma::abs(filt.augmented_state() - x_ref).max(), kTol);
    EXPECT_LT(arma::abs(filt.augmented_covariance() - P_ref).max(), kTol);
    EXPECT_LT(arma::abs(filt.augmented_state().subvec(0, x_before.n_elem - 1) - x_before).max(), 1e-14);
    EXPECT_LT(arma::abs(filt.augmented_covariance().submat(
        0, 0, P_before.n_rows - 1, P_before.n_cols - 1) -
        P_before).max(),
      1e-14);
    EXPECT_EQ(filt.landmark_slot_index(static_cast<LandmarkId>(9000 + N)).value(), N);
  }
}

TEST(NamA2b3GateA, NavigationDependentIndependentReference)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_psd_state(2, 41, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  arma::mat J = arma::zeros(3, kNavStateDim);
  J(0, 7) = 1.0;
  J(1, 8) = 1.0;
  J(2, 9) = 1.0;
  const arma::mat R_cond = arma::diagmat(arma::vec::fixed<3>({0.2, 0.2, 0.3}));

  arma::mat C_ref, P_new_ref;
  ASSERT_TRUE(build_navigation_dependent_landmark_covariance(P, J, R_cond, C_ref, P_new_ref));
  arma::vec x_ref;
  arma::mat P_ref;
  dense_augment_ref(x, P, filt.state().position_world(), C_ref, P_new_ref, x_ref, P_ref);

  ASSERT_EQ(
    filt.augment_landmark_from_navigation(7010, filt.state().position_world(), J, R_cond).status,
    LandmarkAugmentStatus::Accepted);
  EXPECT_LT(arma::abs(filt.augmented_covariance() - P_ref).max(), kTol);
  EXPECT_LT(arma::abs(filt.augmented_state() - x_ref).max(), kTol);
}

TEST(NamA2b3GateA, ExistingLandmarkCrossBlockKnownAnswer)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_psd_state(1, 88, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  arma::mat J = arma::zeros(3, kNavStateDim);
  J(0, 7) = 1.0;
  J(1, 8) = 1.1;
  J(2, 9) = 0.9;
  const arma::mat R_cond = arma::eye(3, 3) * 0.01;

  arma::mat C_ref, P_new_ref;
  ASSERT_TRUE(build_navigation_dependent_landmark_covariance(P, J, R_cond, C_ref, P_new_ref));

  const arma::mat P_mr = P.submat(kNavStateDim, 0, kNavStateDim + 2, kNavStateDim - 1);
  const arma::mat cross_lm_block_ref = P_mr * J.t();
  EXPECT_GT(arma::abs(cross_lm_block_ref).max(), 1e-8);

  ASSERT_EQ(
    filt.augment_landmark_from_navigation(7020, v3(2, 3, 4), J, R_cond).status,
    LandmarkAugmentStatus::Accepted);
  const arma::mat cross_prod = filt.augmented_covariance().submat(
    kNavStateDim, state_dim_from_landmark_count(2) - 3, kNavStateDim + 2,
    state_dim_from_landmark_count(2) - 1);
  EXPECT_LT(arma::abs(cross_prod - cross_lm_block_ref).max(), kTol);

  arma::mat C_neg = C_ref;
  C_neg.submat(kNavStateDim, 0, kNavStateDim + 2, 2).zeros();
  arma::mat P_aug_neg;
  ASSERT_TRUE(assemble_augmented_landmark_covariance(P, C_neg, P_new_ref, P_aug_neg));
  EXPECT_GT(arma::abs(P_aug_neg - filt.augmented_covariance()).max(), 1e-6);
}

TEST(NamA2b3GateA, IndependentPriorZeroCross)
{
  NavigationFilter filt;
  ASSERT_TRUE(init_nav_filter(filt));
  const arma::mat P_nav_before = filt.covariance();
  const arma::mat C = arma::zeros(filt.augmented_state().n_elem, 3);
  const arma::mat P_new = arma::eye(3, 3) * 0.2;
  ASSERT_EQ(filt.augment_landmark(8001, v3(1, 2, 3), C, P_new).status, LandmarkAugmentStatus::Accepted);
  EXPECT_LT(arma::abs(filt.covariance() - P_nav_before).max(), 1e-14);
  EXPECT_LT(arma::abs(filt.augmented_covariance().submat(
        filt.augmented_state().n_elem - 3, 0, filt.augmented_state().n_elem - 1, kNavStateDim - 1)).max(),
    1e-14);
  const arma::vec lm0 = filt.landmark_position(8001).value();
  auto mur = filt.update_position_xy(filt.state().position_world().subvec(0, 1), arma::eye(2, 2) * 0.01);
  ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
  EXPECT_LT(arma::norm(filt.landmark_position(8001).value() - lm0), 1e-10);
}

TEST(NamA2b3GateA, RejectInvalidAugmentationAtomic)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_psd_state(2, 12, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
  const arma::vec x_snap = filt.augmented_state();
  const arma::mat P_snap = filt.augmented_covariance();
  const auto slots_snap = filt.landmark_slots();

  arma::mat C = arma::zeros(P.n_rows, 3);
  C(0, 0) = 0.01;
  EXPECT_EQ(filt.augment_landmark(8100, v3(0, 0, 0), C, arma::eye(3, 3) * 0.1).status,
    LandmarkAugmentStatus::CovarianceRejected);
  EXPECT_EQ(arma::abs(filt.augmented_state() - x_snap).max(), 0.0);
  EXPECT_EQ(arma::abs(filt.augmented_covariance() - P_snap).max(), 0.0);
  EXPECT_EQ(filt.landmark_slots().size(), slots_snap.size());
}

TEST(NamA2b3GateA, CapacityAndIdentity)
{
  NavigationFilter small_cap({}, {}, 2);
  ASSERT_TRUE(init_nav_filter(small_cap));
  const arma::mat Pm = arma::eye(3, 3) * 0.1;
  arma::mat C0(small_cap.augmented_state().n_elem, 3, arma::fill::zeros);
  EXPECT_EQ(small_cap.augment_landmark(1, v3(0, 0, 0), C0, Pm).status, LandmarkAugmentStatus::Accepted);
  C0.set_size(small_cap.augmented_state().n_elem, 3);
  C0.zeros();
  EXPECT_EQ(small_cap.augment_landmark(2, v3(1, 0, 0), C0, Pm).status, LandmarkAugmentStatus::Accepted);
  C0.set_size(small_cap.augmented_state().n_elem, 3);
  C0.zeros();
  EXPECT_EQ(small_cap.augment_landmark(3, v3(2, 0, 0), C0, Pm).status, LandmarkAugmentStatus::CapacityExceeded);
  C0.set_size(small_cap.augmented_state().n_elem, 3);
  C0.zeros();
  EXPECT_EQ(small_cap.augment_landmark(1, v3(9, 9, 9), C0, Pm).status, LandmarkAugmentStatus::DuplicateIdentity);
  EXPECT_EQ(small_cap.landmark_count(), 2u);

  NavigationFilter zero_cap({}, {}, 0);
  ASSERT_TRUE(init_nav_filter(zero_cap));
  arma::mat Cz(zero_cap.augmented_state().n_elem, 3, arma::fill::zeros);
  EXPECT_EQ(zero_cap.augment_landmark(10, v3(0, 0, 0), Cz, Pm).status, LandmarkAugmentStatus::CapacityExceeded);

  NamConfig cfg = NamConfig::ShippedDefaults();
  EXPECT_EQ(cfg.augmented_landmarks.Max_landmarks, 100);
  EXPECT_TRUE(cfg.is_valid());
  NavigationFilter from_cfg(cfg.motion_config(), cfg.noise_config(), cfg.max_landmarks());
  EXPECT_EQ(from_cfg.max_landmarks(), 100u);
}

TEST(NamA2b3GateB, RemovalRetainedReference)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_psd_state(4, 222, x, P, slots));
  slots[0].id = 10001;
  slots[1].id = 10002;
  slots[2].id = 10003;
  slots[3].id = 10004;
  NavigationFilter filt;
  ASSERT_TRUE(NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  const arma::uvec idx = retained_indices_after_removal(4, {1});
  const arma::vec x_ref = x(idx);
  const arma::mat P_ref = P(idx, idx);

  ASSERT_EQ(filt.remove_landmark(10002).status, LandmarkRemoveStatus::Accepted);
  EXPECT_LT(arma::abs(filt.augmented_state() - x_ref).max(), kTol);
  EXPECT_LT(arma::abs(filt.augmented_covariance() - P_ref).max(), kTol);
  EXPECT_FALSE(filt.landmark_slot_index(10002).has_value());
  EXPECT_EQ(filt.landmark_slots()[0].id, 10001u);
}

TEST(NamA2b3GateB, BatchRemovalAndReaugment)
{
  NavigationFilter filt;
  ASSERT_TRUE(init_nav_filter(filt));
  const arma::mat Pm = arma::eye(3, 3) * 0.05;
  arma::mat C0(filt.augmented_state().n_elem, 3, arma::fill::zeros);
  ASSERT_EQ(filt.augment_landmark(201, v3(1, 0, 0), C0, Pm).status, LandmarkAugmentStatus::Accepted);
  C0.set_size(filt.augmented_state().n_elem, 3);
  C0.zeros();
  ASSERT_EQ(filt.augment_landmark(202, v3(2, 0, 0), C0, Pm).status, LandmarkAugmentStatus::Accepted);
  ASSERT_EQ(filt.remove_landmarks(std::vector<LandmarkId>{202}).status, LandmarkRemoveStatus::Accepted);
  const std::size_t D_after_remove = filt.augmented_state().n_elem;
  C0.set_size(filt.augmented_state().n_elem, 3);
  C0.zeros();
  ASSERT_EQ(filt.augment_landmark(203, v3(3, 0, 0), C0, Pm).status, LandmarkAugmentStatus::Accepted);
  EXPECT_EQ(filt.augmented_state().n_elem, D_after_remove + 3);
  EXPECT_TRUE(filt.landmark_position(203).has_value());
}

TEST(NamA2b3Integrated, AugmentPredictCorrectRemove)
{
  MotionModelConfig motion{0.1, 0.2};
  AccelerationNoiseConfig noise{0.05, 0.1};
  NavigationFilter filt(motion, noise, 100);
  ASSERT_TRUE(init_nav_filter(filt));

  arma::mat J = arma::zeros(3, kNavStateDim);
  J(0, 7) = 1.0;
  J(1, 8) = 1.0;
  J(2, 9) = 1.0;
  ASSERT_EQ(
    filt.augment_landmark_from_navigation(3001, v3(4, -1, 2), J, arma::eye(3, 3) * 0.05).status,
    LandmarkAugmentStatus::Accepted);

  ASSERT_TRUE(filt.predict(0.05));
  ASSERT_EQ(
    filt.update_position_xy(filt.state().position_world().subvec(0, 1), arma::eye(2, 2) * 0.02).status,
    MeasurementUpdateStatus::Accepted);

  ASSERT_EQ(filt.augment_landmark(3002, v3(10, 0, 1), arma::zeros(filt.augmented_state().n_elem, 3),
    arma::eye(3, 3) * 0.08).status,
    LandmarkAugmentStatus::Accepted);
  ASSERT_EQ(filt.remove_landmark(3001).status, LandmarkRemoveStatus::Accepted);
  ASSERT_TRUE(filt.predict(0.04));
  ASSERT_EQ(filt.update_altitude(filt.state().position_world()(2), 0.02).status,
    MeasurementUpdateStatus::Accepted);

  EXPECT_GT(min_eig(filt.augmented_covariance()), -1e-8);
  EXPECT_NEAR(arma::norm(filt.state().quaternion()), 1.0, kUnitQuatTol);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}