#include "ekf_visual_hyp_block.hpp"

namespace localslam {

void single_obs_hyp_gain_block(
  const arma::mat & P,
  const arma::mat::fixed<2, 13> & Hr,
  const arma::mat::fixed<2, 3> * Hm,
  bool has_landmark,
  int landmark_idx_i,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat & W,
  arma::mat::fixed<2, 2> & Si,
  arma::mat & K)
{
  // W = P * Hiᵀ without materializing Hi.
  W = P.cols(0, 12) * Hr.t();
  if (has_landmark && Hm != nullptr) {
    const int j = landmark_idx_i;
    W += P.cols(j, j + 2) * Hm->t();
  }

  // Si = Hi * W + Ri  via nonzero blocks only.
  Si = Hr * W.rows(0, 12) + Ri;
  if (has_landmark && Hm != nullptr) {
    const int j = landmark_idx_i;
    Si += (*Hm) * W.rows(j, j + 2);
  }

  K = W * arma::inv(Si);
}

void single_obs_hyp_gain_dense(
  const arma::mat & P,
  const arma::mat & Hi,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat & H_P,
  arma::mat::fixed<2, 2> & Si,
  arma::mat & K)
{
  H_P = Hi * P;
  Si = H_P * Hi.t() + Ri;
  K = P * Hi.t() * arma::inv(Si);
}

}  // namespace localslam
