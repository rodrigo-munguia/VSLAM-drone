#pragma once
// LSLAM-PERF-I1b: structured batch visual EKF correction (Class A).
// Extends I1a block-wise products to multi-observation batches.

#include <armadillo>
#include <vector>

namespace localslam {

struct VisualObsBlock {
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_landmark{false};
  int landmark_idx_i{-1};
  arma::vec::fixed<2> inov;  // z - h
  // Diagonal measurement variance (production R is diagonal).
  double r00{0.0};
  double r11{0.0};
};

// W(:, 2i:2i+1) = P[:,0:12]*Hrᵀ [+ P[:,j:j+2]*Hmᵀ]
void assemble_visual_W(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & W);

// A(2i:2i+1, :) = Hr*P[0:12,:] [+ Hm*P[j:j+2,:]]  (= H*P)
void assemble_visual_A(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & A);

// S = H*W + R via robot/landmark blocks (full 2M×2M, not block-diagonal).
void assemble_visual_S(
  const arma::mat & W,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & S);

// Dense reference: build Hi(2M×n), then production equations.
void dense_visual_batch_products(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & H,
  arma::mat & H_P,
  arma::mat & S,
  arma::mat & K);

// Structured batch correction matching production:
//   W = P*Hᵀ, A = H*P, S = H*W+R, K = W*inv(S),
//   x += K*inov, P -= K*A
// (Option B: explicit structured A; does not assume P symmetry.)
// Empty obs: no-op. Does not apply quaternion normalization.
void structured_visual_batch_correct(
  arma::vec & x,
  arma::mat & P,
  const std::vector<VisualObsBlock> & obs);

// Option A (tests/benches): P -= K*Wᵀ with K=W*inv(S), S=H*W+R.
void structured_visual_batch_correct_reuse_Wt(
  arma::vec & x,
  arma::mat & P,
  const std::vector<VisualObsBlock> & obs);

// Rescue: innovation covariance only (no Kalman gain).
void single_obs_innovation_cov_block(
  const arma::mat & P,
  const arma::mat::fixed<2, 13> & Hr,
  const arma::mat::fixed<2, 3> * Hm,
  bool has_landmark,
  int landmark_idx_i,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat::fixed<2, 2> & Si);

}  // namespace localslam
