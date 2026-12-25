#include "ekf_visual_batch_block.hpp"

#include "ekf_visual_hyp_block.hpp"

namespace localslam {
namespace {

void densify_H(
  const std::vector<VisualObsBlock> & obs, int n, arma::mat & H)
{
  const int M = static_cast<int>(obs.size());
  H.zeros(2 * M, n);
  for (int i = 0; i < M; ++i) {
    const int r0 = 2 * i;
    H(arma::span(r0, r0 + 1), arma::span(0, 12)) = obs[i].Hr;
    if (obs[i].has_landmark) {
      const int j = obs[i].landmark_idx_i;
      H(arma::span(r0, r0 + 1), arma::span(j, j + 2)) = obs[i].Hm;
    }
  }
}

arma::mat make_R(const std::vector<VisualObsBlock> & obs)
{
  const int m2 = 2 * static_cast<int>(obs.size());
  arma::mat R(m2, m2, arma::fill::zeros);
  for (int i = 0; i < static_cast<int>(obs.size()); ++i) {
    R(2 * i, 2 * i) = obs[i].r00;
    R(2 * i + 1, 2 * i + 1) = obs[i].r11;
  }
  return R;
}

arma::vec stack_inov(const std::vector<VisualObsBlock> & obs)
{
  arma::vec v(2 * obs.size());
  for (int i = 0; i < static_cast<int>(obs.size()); ++i) {
    v(2 * i) = obs[i].inov(0);
    v(2 * i + 1) = obs[i].inov(1);
  }
  return v;
}

}  // namespace

void assemble_visual_W(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & W)
{
  const int n = static_cast<int>(P.n_rows);
  const int M = static_cast<int>(obs.size());
  W.set_size(n, 2 * M);
  for (int i = 0; i < M; ++i) {
    arma::mat Wi = P.cols(0, 12) * obs[i].Hr.t();
    if (obs[i].has_landmark) {
      const int j = obs[i].landmark_idx_i;
      Wi += P.cols(j, j + 2) * obs[i].Hm.t();
    }
    W.cols(2 * i, 2 * i + 1) = Wi;
  }
}

void assemble_visual_A(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & A)
{
  const int n = static_cast<int>(P.n_cols);
  const int M = static_cast<int>(obs.size());
  A.set_size(2 * M, n);
  for (int i = 0; i < M; ++i) {
    arma::mat Ai = obs[i].Hr * P.rows(0, 12);
    if (obs[i].has_landmark) {
      const int j = obs[i].landmark_idx_i;
      Ai += obs[i].Hm * P.rows(j, j + 2);
    }
    A.rows(2 * i, 2 * i + 1) = Ai;
  }
}

void assemble_visual_S(
  const arma::mat & W,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & S)
{
  const int M = static_cast<int>(obs.size());
  S.set_size(2 * M, 2 * M);
  S.zeros();
  for (int i = 0; i < M; ++i) {
    // S_i,: = Hr_i * W[0:12,:] + Hm_i * W[j,:]
    arma::mat Si = obs[i].Hr * W.rows(0, 12);
    if (obs[i].has_landmark) {
      const int j = obs[i].landmark_idx_i;
      Si += obs[i].Hm * W.rows(j, j + 2);
    }
    S.rows(2 * i, 2 * i + 1) = Si;
    S(2 * i, 2 * i) += obs[i].r00;
    S(2 * i + 1, 2 * i + 1) += obs[i].r11;
  }
}

void dense_visual_batch_products(
  const arma::mat & P,
  const std::vector<VisualObsBlock> & obs,
  arma::mat & H,
  arma::mat & H_P,
  arma::mat & S,
  arma::mat & K)
{
  densify_H(obs, static_cast<int>(P.n_rows), H);
  const arma::mat R = make_R(obs);
  H_P = H * P;
  S = H_P * H.t() + R;
  K = P * H.t() * arma::inv(S);
}

void structured_visual_batch_correct(
  arma::vec & x,
  arma::mat & P,
  const std::vector<VisualObsBlock> & obs)
{
  if (obs.empty()) {
    return;
  }
  arma::mat W, A, S;
  assemble_visual_W(P, obs, W);
  assemble_visual_A(P, obs, A);
  assemble_visual_S(W, obs, S);
  const arma::mat K = W * arma::inv(S);
  x += K * stack_inov(obs);
  P -= K * A;
}

void structured_visual_batch_correct_reuse_Wt(
  arma::vec & x,
  arma::mat & P,
  const std::vector<VisualObsBlock> & obs)
{
  if (obs.empty()) {
    return;
  }
  arma::mat W, S;
  assemble_visual_W(P, obs, W);
  assemble_visual_S(W, obs, S);
  const arma::mat K = W * arma::inv(S);
  x += K * stack_inov(obs);
  P -= K * W.t();
}

void single_obs_innovation_cov_block(
  const arma::mat & P,
  const arma::mat::fixed<2, 13> & Hr,
  const arma::mat::fixed<2, 3> * Hm,
  bool has_landmark,
  int landmark_idx_i,
  const arma::mat::fixed<2, 2> & Ri,
  arma::mat::fixed<2, 2> & Si)
{
  arma::mat W = P.cols(0, 12) * Hr.t();
  if (has_landmark && Hm != nullptr) {
    const int j = landmark_idx_i;
    W += P.cols(j, j + 2) * Hm->t();
  }
  Si = Hr * W.rows(0, 12) + Ri;
  if (has_landmark && Hm != nullptr) {
    const int j = landmark_idx_i;
    Si += (*Hm) * W.rows(j, j + 2);
  }
}

}  // namespace localslam
