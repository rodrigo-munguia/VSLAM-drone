/**
 * NAM-A2b.1: augmented state layout, ownership, navigation-only equivalence guards.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <unordered_set>

#include <gtest/gtest.h>

#include "augmented_state_layout.hpp"
#include "covariance_math.hpp"
#include "landmark_index.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "navigation_measurements.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InnovationGatingConfig;
using nam::LandmarkId;
using nam::LandmarkSlot;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NavigationFilter;
using nam::NavigationFilterTestSupport;
using nam::NavigationState;
using nam::kLandmarkDim;
using nam::kNavStateDim;
using nam::kUnitQuatTol;
using nam::normalize_quaternion_state_covariance;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;

namespace
{

constexpr double kAbsTol = 1e-11;
constexpr double kSymTol = 1e-10;
constexpr double kPsdTol = 1e-10;

double g_max_aug_norm_q_lm = 0.0;

double cov_asymmetry_local(const arma::mat & P)
{
  return arma::abs(P - P.t()).max();
}

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<4> q4(double w, double x, double y, double z)
{
  return arma::vec::fixed<4>({w, x, y, z});
}

NavigationState make_nav_state(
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

arma::mat make_psd(std::size_t n, unsigned seed, double scale = 0.05)
{
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(static_cast<arma::uword>(n), static_cast<arma::uword>(n)) * scale;
  arma::mat P = A * A.t();
  return 0.5 * (P + P.t());
}

bool build_synthetic_augmented(
  std::size_t landmark_count,
  unsigned seed,
  arma::vec & x_out,
  arma::mat & P_out,
  std::vector<LandmarkSlot> & slots_out)
{
  const std::size_t D = nam::state_dim_from_landmark_count(landmark_count);
  arma::vec::fixed<4> q;
  if (!quat_normalize(q4(0.6, 0.2, -0.3, 0.1), q)) {
    return false;
  }
  NavigationState nav =
    make_nav_state(q, v3(0.2, -0.1, 0.05), v3(10, -3, 2), v3(0.5, 0.2, -0.1));

  x_out.set_size(static_cast<arma::uword>(D));
  x_out.zeros();
  x_out.subvec(0, kNavStateDim - 1) = nav.x;

  slots_out.clear();
  slots_out.reserve(landmark_count);
  for (std::size_t i = 0; i < landmark_count; ++i) {
    LandmarkSlot slot;
    slot.id = static_cast<LandmarkId>(1000 + i);
    slots_out.push_back(slot);
    const std::size_t i0 = nam::landmark_state_index0(i);
    x_out(static_cast<arma::uword>(i0 + 0)) = 1.0 + static_cast<double>(i);
    x_out(static_cast<arma::uword>(i0 + 1)) = -2.0 - static_cast<double>(i);
    x_out(static_cast<arma::uword>(i0 + 2)) = 0.5 * static_cast<double>(i);
  }

  // Correlated PSD via P = A Aᵀ (includes nav–landmark and inter-landmark coupling).
  arma::arma_rng::set_seed(seed);
  const arma::uword Du = static_cast<arma::uword>(D);
  arma::mat A = arma::randn(Du, Du) * 0.04;
  if (landmark_count > 0) {
    const arma::uword lr = static_cast<arma::uword>(kNavStateDim);
    A.submat(0, lr, lr - 1, Du - 1) *= 2.0;
  }
  P_out = A * A.t();
  P_out = 0.5 * (P_out + P_out.t());

  arma::vec x_tmp = x_out;
  if (!normalize_quaternion_state_covariance(x_tmp, P_out)) {
    return false;
  }
  x_out = x_tmp;
  return validate_augmented_estimate_candidate(x_out, P_out, slots_out);
}

void apply_nav_equivalence_sequence(NavigationFilter & filt)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_normalize(q4(0.55, 0.25, -0.35, 0.15), q));
  const auto st = make_nav_state(
    q, v3(0.3, -0.2, 0.1), v3(5, -2, 1.5), v3(1.0, 0.5, -0.2));
  arma::mat P0 = make_psd(kNavStateDim, 91);

  ASSERT_TRUE(filt.initialize(st, P0));
  EXPECT_EQ(filt.landmark_count(), 0u);
  EXPECT_EQ(static_cast<std::size_t>(filt.augmented_state().n_elem), 13u);

  ASSERT_TRUE(filt.predict(0.0));
  ASSERT_TRUE(filt.predict(0.05));
  ASSERT_TRUE(filt.predict(0.03));

  InnovationGatingConfig gate;
  gate.enabled = true;
  gate.nis_threshold = 1e-6;

  arma::vec::fixed<4> q_meas;
  ASSERT_TRUE(quat_normalize(q4(0.54, 0.26, -0.34, 0.14), q_meas));
  arma::mat::fixed<3, 3> Ratt = arma::eye(3, 3) * 1e-4;
  auto r_att = filt.update_attitude(q_meas, Ratt);
  EXPECT_EQ(r_att.status, MeasurementUpdateStatus::Accepted);

  arma::mat::fixed<2, 2> Rxy = arma::eye(2, 2) * 0.01;
  auto r_xy = filt.update_position_xy(arma::vec::fixed<2>({5.1, -1.9}), Rxy);
  EXPECT_EQ(r_xy.status, MeasurementUpdateStatus::Accepted);

  arma::mat::fixed<3, 3> Rxyz = arma::eye(3, 3) * 0.02;
  auto r_xyz = filt.update_position_xyz(v3(5.05, -2.05, 1.55), Rxyz);
  EXPECT_EQ(r_xyz.status, MeasurementUpdateStatus::Accepted);

  auto r_alt = filt.update_altitude(1.52, 0.05);
  EXPECT_EQ(r_alt.status, MeasurementUpdateStatus::Accepted);

  arma::mat::fixed<3, 3> Rv = arma::eye(3, 3) * 0.03;
  auto r_v = filt.update_velocity_world(v3(0.95, 0.55, -0.18), Rv);
  EXPECT_EQ(r_v.status, MeasurementUpdateStatus::Accepted);

  // Gated update — state unchanged vs snapshot
  const arma::vec x_before = filt.state().x;
  const arma::mat P_before = filt.covariance();
  auto r_gated = filt.update_position_xyz(v3(100, 100, 100), Rxyz, gate);
  EXPECT_EQ(r_gated.status, MeasurementUpdateStatus::Gated);
  EXPECT_LT(arma::abs(filt.state().x - x_before).max(), 1e-15);
  EXPECT_LT(arma::abs(filt.covariance() - P_before).max(), 1e-15);
}

}  // namespace

TEST(NamA2b1Layout, DimensionMatrix)
{
  const std::size_t counts[] = {0, 1, 2, 10, 25, 50, 100};
  for (std::size_t N : counts) {
    EXPECT_EQ(nam::state_dim_from_landmark_count(N), 13u + 3u * N);
    EXPECT_EQ(nam::landmark_count_from_state_dim(13u + 3u * N), N);
  }
}

TEST(NamA2b1Layout, SyntheticPopulations)
{
  const std::size_t counts[] = {0, 1, 2, 10, 25, 50, 100};
  for (std::size_t N : counts) {
    SCOPED_TRACE(N);
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synthetic_augmented(N, static_cast<unsigned>(N + 3), x, P, slots));

    NavigationFilter filt;
    ASSERT_TRUE(
      NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));
    EXPECT_EQ(filt.landmark_count(), N);
    EXPECT_EQ(static_cast<std::size_t>(filt.augmented_state().n_elem), 13u + 3u * N);
    EXPECT_EQ(static_cast<std::size_t>(filt.augmented_covariance().n_rows), 13u + 3u * N);

    EXPECT_LT(arma::abs(filt.state().x - x.subvec(0, kNavStateDim - 1)).max(), 1e-15);
    EXPECT_LT(
      arma::abs(filt.covariance() - P.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1)).max(),
      1e-15);

    for (std::size_t i = 0; i < N; ++i) {
      const LandmarkId id = static_cast<LandmarkId>(1000 + i);
      const auto pos = filt.landmark_position(id);
      ASSERT_TRUE(pos.has_value());
      const std::size_t i0 = nam::landmark_state_index0(i);
      EXPECT_NEAR((*pos)(0), x(static_cast<arma::uword>(i0)), 1e-15);
      EXPECT_NEAR((*pos)(1), x(static_cast<arma::uword>(i0 + 1)), 1e-15);
      EXPECT_NEAR((*pos)(2), x(static_cast<arma::uword>(i0 + 2)), 1e-15);
    }
  }
}

TEST(NamA2b1Layout, NavigationAccessorsDoNotAlias)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(3, 44, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  NavigationState nav_snap = filt.state();
  arma::mat P_snap = filt.covariance();
  nav_snap.x(7) += 100.0;
  P_snap(0, 0) += 50.0;

  EXPECT_LT(arma::abs(filt.state().x - x.subvec(0, kNavStateDim - 1)).max(), 1e-12);
  EXPECT_NE(filt.state().x(7), nav_snap.x(7));
}

TEST(NamA2b1Layout, LandmarkIdentity)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(5, 77, x, P, slots));
  NavigationFilter filt;
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  EXPECT_FALSE(filt.landmark_position(9999).has_value());
  EXPECT_FALSE(filt.landmark_slot_index(9999).has_value());
  EXPECT_FALSE(filt.landmark_state_index(9999).has_value());

  for (std::size_t i = 0; i < 5; ++i) {
    const LandmarkId id = static_cast<LandmarkId>(1000 + i);
    EXPECT_EQ(*filt.landmark_slot_index(id), i);
    EXPECT_EQ(*filt.landmark_state_index(id), nam::landmark_state_index0(i));
  }

  // Slot index is not the same numeric quantity as landmark id.
  EXPECT_NE(*filt.landmark_slot_index(1003), static_cast<std::size_t>(1003));
}

TEST(NamA2b1Layout, InvalidInputRejectedAtomically)
{
  NavigationFilter filt;
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(2, 12, x, P, slots));
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  const arma::vec x_good = filt.augmented_state();
  const arma::mat P_good = filt.augmented_covariance();
  const auto slots_good = filt.landmark_slots();

  arma::vec x_bad = x_good;
  x_bad.set_size(14);  // invalid 13+3N
  EXPECT_FALSE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x_bad, P, slots));

  arma::mat P_bad = P_good;
  P_bad(0, 5) += 1.0;
  EXPECT_FALSE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      filt, x_good, P_bad, slots_good));

  std::vector<LandmarkSlot> dup = slots_good;
  dup[1].id = dup[0].id;
  EXPECT_FALSE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      filt, x_good, P_good, dup));

  EXPECT_LT(arma::abs(filt.augmented_state() - x_good).max(), 1e-15);
  EXPECT_LT(arma::abs(filt.augmented_covariance() - P_good).max(), 1e-15);
  EXPECT_EQ(filt.landmark_slots().size(), slots_good.size());
}

TEST(NamA2b1Layout, AugmentedOperationsEnabledAfterA2b2)
{
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(2, 55, x, P, slots));
  const arma::vec lm0 = x.subvec(kNavStateDim, x.n_elem - 1);

  NavigationFilter filt;
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  ASSERT_TRUE(filt.predict(0.05));
  EXPECT_LT(arma::abs(filt.augmented_state().subvec(kNavStateDim, filt.augmented_state().n_elem - 1) - lm0).max(),
    1e-15);

  arma::mat::fixed<2, 2> R2 = arma::eye(2, 2) * 0.01;
  const auto mur = filt.update_position_xy(
    arma::vec::fixed<2>({filt.state().position_world()(0), filt.state().position_world()(1)}), R2);
  EXPECT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
}

TEST(NamA2b1Layout, QuaternionNormalizeAugmented)
{
  for (std::size_t D : {19u, 88u}) {
    SCOPED_TRACE(D);
    const std::size_t N = (D - 13u) / 3u;
    arma::vec x;
    arma::mat P;
    std::vector<LandmarkSlot> slots;
    ASSERT_TRUE(build_synthetic_augmented(N, static_cast<unsigned>(D), x, P, slots));

    arma::vec x_raw = x;
    x_raw(1) += 0.02;
    arma::mat P_raw = P;
    const arma::vec q_prior = x_raw.subvec(0, 3);

    const arma::vec lm_before = x_raw.subvec(13, x_raw.n_elem - 1);
    const arma::mat P_lm_before = P_raw.submat(13, 13, P_raw.n_rows - 1, P_raw.n_cols - 1);

    arma::mat::fixed<4, 4> Jq;
    ASSERT_TRUE(quat_normalize_jacobian(q_prior, Jq));
    arma::mat Jf(D, D, arma::fill::eye);
    Jf.submat(0, 0, 3, 3) = Jq;
    const arma::mat P_ref = Jf * P * Jf.t();

    ASSERT_TRUE(normalize_quaternion_state_covariance(x_raw, P_raw));
    EXPECT_LT(arma::abs(x_raw.subvec(13, x_raw.n_elem - 1) - lm_before).max(), 1e-15);
    EXPECT_LT(arma::abs(P_raw.submat(13, 13, D - 1, D - 1) - P_lm_before).max(), 1e-12);
    EXPECT_LT(arma::abs(P_raw - P_ref).max(), 1e-10);
    EXPECT_NEAR(arma::norm(x_raw.subvec(0, 3)), 1.0, kUnitQuatTol);

    const double cross =
      arma::norm(P_raw.submat(0, 13, 3, static_cast<arma::uword>(D - 1)));
    if (D > 13) {
      g_max_aug_norm_q_lm = std::max(g_max_aug_norm_q_lm, cross);
      EXPECT_GT(cross, 0.0);
    }
  }
}

TEST(NamA2b1Layout, NavigationOnlyEquivalenceSequence)
{
  NavigationFilter filt;
  apply_nav_equivalence_sequence(filt);
  // Retained committed state is self-consistent (kernels already cross-tested in A2a suite).
  EXPECT_TRUE(filt.is_initialized());
  EXPECT_EQ(filt.landmark_count(), 0u);
  EXPECT_NEAR(arma::norm(filt.state().quaternion()), 1.0, kUnitQuatTol);
  EXPECT_LT(cov_asymmetry_local(filt.covariance()), kSymTol);
}

TEST(NamA2b1Layout, NavigationBlockEquivalenceNavOnlyVsAugmented)
{
  arma::vec x;
  arma::mat P_full;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(4, 2, x, P_full, slots));

  NavigationFilter nav_only;
  const NavigationState nav = nam::navigation_prefix(x);
  const arma::mat P_nav =
    P_full.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1);
  ASSERT_TRUE(nav_only.initialize(nav, P_nav));

  NavigationFilter augmented;
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      augmented, x, P_full, slots));

  EXPECT_LT(arma::abs(nav_only.state().x - augmented.state().x).max(), 1e-15);
  EXPECT_LT(arma::abs(nav_only.covariance() - augmented.covariance()).max(), 1e-15);
}

TEST(NamA2b1Layout, InitializeClearsLandmarks)
{
  NavigationFilter filt;
  arma::vec x;
  arma::mat P;
  std::vector<LandmarkSlot> slots;
  ASSERT_TRUE(build_synthetic_augmented(3, 9, x, P, slots));
  ASSERT_TRUE(
    NavigationFilterTestSupport::assign_validated_synthetic_estimate(filt, x, P, slots));

  NavigationState nav = filt.state();
  arma::mat Pn = filt.covariance();
  ASSERT_TRUE(filt.initialize(nav, Pn));
  EXPECT_EQ(filt.landmark_count(), 0u);
  EXPECT_EQ(static_cast<std::size_t>(filt.augmented_covariance().n_rows), 13u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  std::cout << "NAM_A2B1_AUG_NORM_CROSS_MAX=" << g_max_aug_norm_q_lm << std::endl;
  return rc;
}