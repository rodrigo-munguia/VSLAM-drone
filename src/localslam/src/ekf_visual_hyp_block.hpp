#pragma once
// LSLAM-PERF-I1a: block-wise single-observation hypothesis gain intermediates.
// Mathematically equivalent to dense Hi(2×n) products for robot (+ landmark) structure.

#include <armadillo>

namespace localslam {

// W = P[:,0:12] * Hrᵀ  [+ P[:,j:j+2] * Hmᵀ if has_landmark]
// Si = Hr * W[0:12,:] [+ Hm * W[j:j+2,:]] + Ri
// K  = W * inv(Si)   (same arma::inv as production)
//
// P is not copied. W and K are resized to (n × 2).
// landmark_idx_i is the start index of the 3D landmark block (ignored if !has_landmark).
void single_obs_hyp_gain_block(
  const arma::mat & P,
  const arma::mat::fixed<2, 13> & Hr,
  const arma::mat::fixed<2, 3> * Hm,
  bool has_landmark,
  int landmark_idx_i,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat & W,
  arma::mat::fixed<2, 2> & Si,
  arma::mat & K);

// Dense reference (tests / benches): same equations via explicit Hi(2×n).
void single_obs_hyp_gain_dense(
  const arma::mat & P,
  const arma::mat & Hi,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat & H_P,
  arma::mat::fixed<2, 2> & Si,
  arma::mat & K);

}  // namespace localslam
