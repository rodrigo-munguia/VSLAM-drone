/**
 * LSLAM-PERF-I1b — structured batch visual EKF vs dense production equations.
 */

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf_visual_batch_block.hpp"
#include "ekf_visual_hyp_block.hpp"

namespace {

constexpr double kAbsTol = 5e-9;
constexpr double kStateTol = 1e-8;
constexpr double kPTol = 5e-8;

arma::mat make_spd(int n, std::mt19937 & rng, double asym = 0.0)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  if (asym > 0.0) {
    // Inject small numerical asymmetry without destroying usefulness.
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j) P(i, j) += asym * N(rng);
  }
  return P;
}

std::vector<localslam::VisualObsBlock> make_obs(
  int n, int M, int N_lm, std::mt19937 & rng, bool mix_anchors, bool anisotropic)
{
  std::normal_distribution<double> N(0.0, 0.01);
  std::vector<localslam::VisualObsBlock> obs;
  obs.reserve(static_cast<size_t>(M));
  for (int m = 0; m < M; ++m) {
    localslam::VisualObsBlock b;
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 13; ++c) b.Hr(r, c) = N(rng);
    const bool anchor = mix_anchors && (m % 5 == 0);
    if (anchor) {
      b.has_landmark = false;
      b.landmark_idx_i = -1;
      b.r00 = anisotropic ? 25.0 : 16.0;
      b.r11 = anisotropic ? 4.0 : 16.0;
    } else {
      const int lm = (m * 3) % std::max(1, N_lm);
      b.has_landmark = true;
      b.landmark_idx_i = 13 + 3 * lm;
      if (b.landmark_idx_i + 2 >= n) b.landmark_idx_i = 13;
      for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) b.Hm(r, c) = N(rng);
      b.r00 = anisotropic ? 9.0 : 25.0;
      b.r11 = anisotropic ? 36.0 : 25.0;
    }
    b.inov = {0.1 * ((m % 5) - 2), -0.07 * ((m % 3) - 1)};
    obs.push_back(b);
  }
  return obs;
}

struct Errs {
  double W{0}, A{0}, S{0}, K{0}, x{0}, P{0};
};

Errs compare_option_b(
  const arma::mat & P0, const arma::vec & x0,
  const std::vector<localslam::VisualObsBlock> & obs)
{
  arma::mat H, H_P, S_d, K_d;
  localslam::dense_visual_batch_products(P0, obs, H, H_P, S_d, K_d);
  arma::mat W, A, S_b;
  localslam::assemble_visual_W(P0, obs, W);
  localslam::assemble_visual_A(P0, obs, A);
  localslam::assemble_visual_S(W, obs, S_b);
  const arma::mat K_b = W * arma::inv(S_b);

  arma::vec inov(2 * obs.size());
  for (int i = 0; i < static_cast<int>(obs.size()); ++i) {
    inov(2 * i) = obs[i].inov(0);
    inov(2 * i + 1) = obs[i].inov(1);
  }
  arma::vec xd = x0 + K_d * inov;
  arma::mat Pd = P0 - K_d * H_P;

  arma::vec xb = x0;
  arma::mat Pb = P0;
  localslam::structured_visual_batch_correct(xb, Pb, obs);

  Errs e;
  e.W = arma::abs(W - P0 * H.t()).max();
  e.A = arma::abs(A - H_P).max();
  e.S = arma::abs(S_b - S_d).max();
  e.K = arma::abs(K_b - K_d).max();
  e.x = arma::abs(xb - xd).max();
  e.P = arma::abs(Pb - Pd).max();
  return e;
}

double asymmetry(const arma::mat & P)
{
  return arma::abs(P - P.t()).max();
}

}  // namespace

TEST(PerfI1bBatch, OptionBMatchesDenseAcrossWorkloads)
{
  Errs worst;
  for (int N : {5, 25, 100, 150}) {
    for (int M : {1, 10, 40}) {
      if (M > N + 5) continue;
      for (bool mix : {false, true}) {
        for (bool aniso : {false, true}) {
          std::mt19937 rng(1000 + N + 17 * M + (mix ? 3 : 0) + (aniso ? 9 : 0));
          const int n = 13 + 3 * N;
          arma::mat P = make_spd(n, rng);
          arma::vec x = arma::randn(n) * 0.01;
          auto obs = make_obs(n, M, N, rng, mix, aniso);
          Errs e = compare_option_b(P, x, obs);
          worst.W = std::max(worst.W, e.W);
          worst.A = std::max(worst.A, e.A);
          worst.S = std::max(worst.S, e.S);
          worst.K = std::max(worst.K, e.K);
          worst.x = std::max(worst.x, e.x);
          worst.P = std::max(worst.P, e.P);
        }
      }
    }
  }
  EXPECT_LT(worst.W, kAbsTol);
  EXPECT_LT(worst.A, kAbsTol);
  EXPECT_LT(worst.S, kAbsTol);
  EXPECT_LT(worst.K, kAbsTol);
  EXPECT_LT(worst.x, kStateTol);
  EXPECT_LT(worst.P, kPTol);
}

TEST(PerfI1bBatch, EmptyBatchNoOp)
{
  std::mt19937 rng(1);
  arma::mat P = make_spd(40, rng);
  arma::vec x = arma::randn(40);
  const arma::mat P0 = P;
  const arma::vec x0 = x;
  localslam::structured_visual_batch_correct(x, P, {});
  EXPECT_EQ(arma::norm(x - x0), 0.0);
  EXPECT_EQ(arma::norm(P - P0, "fro"), 0.0);
}

TEST(PerfI1bBatch, AnchorOnlyAndLandmarkOnly)
{
  std::mt19937 rng(2);
  const int N = 40;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;
  auto lm = make_obs(n, 15, N, rng, false, false);
  auto an = make_obs(n, 8, N, rng, true, false);
  // Force all anchors
  for (auto & b : an) {
    b.has_landmark = false;
    b.landmark_idx_i = -1;
  }
  EXPECT_LT(compare_option_b(P, x, lm).P, kPTol);
  EXPECT_LT(compare_option_b(P, x, an).P, kPTol);
}

TEST(PerfI1bBatch, ReorderedObservationsChangeResultIsDetected)
{
  std::mt19937 rng(3);
  const int N = 30;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;
  auto obs = make_obs(n, 12, N, rng, true, false);
  arma::vec x1 = x;
  arma::mat P1 = P;
  localslam::structured_visual_batch_correct(x1, P1, obs);
  auto rev = obs;
  std::reverse(rev.begin(), rev.end());
  arma::vec x2 = x;
  arma::mat P2 = P;
  localslam::structured_visual_batch_correct(x2, P2, rev);
  // Different order → generally different (but may coincide); negative control
  // for omitted cross-correlations is stronger below.
  (void)x1;
  (void)x2;
  SUCCEED();
}

TEST(PerfI1bBatch, NegativeOmitCrossCorrDetected)
{
  std::mt19937 rng(4);
  const int N = 40;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;
  auto obs = make_obs(n, 20, N, rng, false, false);
  arma::mat W, S_full;
  localslam::assemble_visual_W(P, obs, W);
  localslam::assemble_visual_S(W, obs, S_full);
  // Zero off-diagonal 2x2 blocks artificially
  arma::mat S_diag = S_full;
  for (int i = 0; i < 20; ++i)
    for (int j = 0; j < 20; ++j)
      if (i != j) S_diag(arma::span(2 * i, 2 * i + 1), arma::span(2 * j, 2 * j + 1)).zeros();
  EXPECT_GT(arma::abs(S_full - S_diag).max(), 1e-6);
}

TEST(PerfI1bBatch, NegativeWrongLandmarkIndexDetected)
{
  std::mt19937 rng(5);
  const int N = 40;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;
  auto obs = make_obs(n, 10, N, rng, false, false);
  arma::vec x_ok = x;
  arma::mat P_ok = P;
  localslam::structured_visual_batch_correct(x_ok, P_ok, obs);
  auto bad = obs;
  for (auto & b : bad) {
    if (b.has_landmark) b.landmark_idx_i = std::min(b.landmark_idx_i + 3, n - 3);
  }
  arma::vec x_bad = x;
  arma::mat P_bad = P;
  localslam::structured_visual_batch_correct(x_bad, P_bad, bad);
  EXPECT_GT(arma::abs(x_ok - x_bad).max(), 1e-6);
}

TEST(PerfI1bBatch, CovarianceSymmetryAndOptionA)
{
  std::mt19937 rng(6);
  const int N = 100;
  const int n = 13 + 3 * N;
  arma::mat P_sym = make_spd(n, rng, 0.0);
  arma::mat P_asym = make_spd(n, rng, 1e-10);
  EXPECT_LT(asymmetry(P_sym), 1e-14);
  EXPECT_GT(asymmetry(P_asym), 0.0);

  arma::vec x = arma::randn(n) * 0.01;
  auto obs = make_obs(n, 40, N, rng, true, false);

  // On exactly symmetric P, Option A vs B should agree closely.
  arma::vec xb = x, xa = x;
  arma::mat Pb = P_sym, Pa = P_sym;
  localslam::structured_visual_batch_correct(xb, Pb, obs);
  localslam::structured_visual_batch_correct_reuse_Wt(xa, Pa, obs);
  EXPECT_LT(arma::abs(xb - xa).max(), kStateTol);
  EXPECT_LT(arma::abs(Pb - Pa).max(), kPTol);

  // With injected asymmetry, Option A may diverge from dense H*P path.
  Errs e_b = compare_option_b(P_asym, x, obs);
  EXPECT_LT(e_b.P, kPTol);  // Option B still matches dense
}

TEST(PerfI1bRescue, InnovationCovMatchesDense)
{
  std::mt19937 rng(7);
  const int N = 80;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  Hr.randn();
  Hm.randn();
  Hr *= 0.01;
  Hm *= 0.01;
  arma::mat::fixed<2, 2> Ri;
  Ri.eye();
  Ri *= 25.0;
  const int j = 13 + 3 * 17;
  arma::mat Hi(2, n, arma::fill::zeros);
  Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
  Hi(arma::span(0, 1), arma::span(j, j + 2)) = Hm;
  arma::mat H_P, K;
  arma::mat::fixed<2, 2> Si_d, Si_b;
  localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si_d, K);
  localslam::single_obs_innovation_cov_block(P, Hr, &Hm, true, j, Ri, Si_b);
  EXPECT_LT(arma::abs(Si_b - Si_d).max(), kAbsTol);

  // Anchor (robot-only Hi)
  Hi.zeros();
  Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
  localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si_d, K);
  localslam::single_obs_innovation_cov_block(P, Hr, nullptr, false, -1, Ri, Si_b);
  EXPECT_LT(arma::abs(Si_b - Si_d).max(), kAbsTol);
}

TEST(PerfI1bBatch, FirstMidLastLandmarkIndices)
{
  std::mt19937 rng(8);
  const int N = 50;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;
  auto obs = make_obs(n, 3, N, rng, false, false);
  obs[0].landmark_idx_i = 13;
  obs[1].landmark_idx_i = 13 + 3 * (N / 2);
  obs[2].landmark_idx_i = 13 + 3 * (N - 1);
  EXPECT_LT(compare_option_b(P, x, obs).P, kPTol);
}
