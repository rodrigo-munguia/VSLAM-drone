// LSLAM-PERF-I2: deterministic visual decision-path equivalence under backends.
// Compares hypothesis gain intermediates and predicted acceptance geometry
// for identical fixtures (not full EKF; decision math on shared numbers).
#include <armadillo>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "ekf_visual_batch_block.hpp"
#include "ekf_visual_hyp_block.hpp"

static arma::mat make_spd(int n, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  return 0.5 * (P + P.t());
}

int main(int argc, char ** argv)
{
  const char * out = (argc > 1) ? argv[1] : "/tmp/i2_ransac_dump.csv";
  std::ofstream f(out);
  f << "case,metric,value\n";

  const int N = 100;
  const int n = 13 + 3 * N;
  arma::mat P = make_spd(n, 777);
  arma::vec x = arma::randn(n) * 0.01;
  x.rows(0, 3) = arma::normalise(arma::vec({0.98, 0.1, -0.05, 0.04}));

  std::mt19937 rng(99);
  std::normal_distribution<double> Nd(0.0, 0.02);
  std::vector<localslam::VisualObsBlock> hyps(8);
  for (int i = 0; i < 8; ++i) {
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 13; ++c) hyps[i].Hr(r, c) = Nd(rng);
    hyps[i].has_landmark = (i % 3 != 0);
    if (hyps[i].has_landmark) {
      hyps[i].landmark_idx_i = 13 + 3 * ((i * 11) % N);
      for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) hyps[i].Hm(r, c) = Nd(rng);
    }
    hyps[i].r00 = hyps[i].r11 = 25.0;
    hyps[i].inov = {0.2 * (i - 3), -0.15 * (i % 4 - 1)};
  }

  // Adaptive hyp count proxy: score by inov mahalanobis via Si
  int best = -1;
  double best_score = 1e300;
  for (int i = 0; i < 8; ++i) {
    arma::mat W, K;
    arma::mat::fixed<2, 2> Si, Ri;
    Ri.eye();
    Ri *= 25.0;
    localslam::single_obs_hyp_gain_block(
      P, hyps[i].Hr, hyps[i].has_landmark ? &hyps[i].Hm : nullptr,
      hyps[i].has_landmark, hyps[i].landmark_idx_i, Ri, W, Si, K);
    arma::vec inov = hyps[i].inov;
    arma::mat Sinv = arma::inv(arma::mat(Si));
    double m2 = arma::as_scalar(inov.t() * Sinv * inov);
    f << "hyp" << i << ",m2," << m2 << "\n";
    f << "hyp" << i << ",Si00," << Si(0, 0) << "\n";
    f << "hyp" << i << ",K00," << K(0, 0) << "\n";
    arma::vec xh = x + K * inov;
    f << "hyp" << i << ",xh0," << xh(0) << "\n";
    if (m2 < best_score) {
      best_score = m2;
      best = i;
    }
  }
  f << "best,idx," << best << "\n";
  f << "best,score," << best_score << "\n";

  // Low-innovation selection: keep m2 < chi2 gate ~5.99 (2 dof 95%)
  std::vector<localslam::VisualObsBlock> li;
  for (int i = 0; i < 8; ++i) {
    arma::mat::fixed<2, 2> Si, Ri;
    Ri.eye();
    Ri *= 25.0;
    localslam::single_obs_innovation_cov_block(
      P, hyps[i].Hr, hyps[i].has_landmark ? &hyps[i].Hm : nullptr,
      hyps[i].has_landmark, hyps[i].landmark_idx_i, Ri, Si);
    arma::mat Sinv = arma::inv(arma::mat(Si));
    double m2 = arma::as_scalar(hyps[i].inov.t() * Sinv * hyps[i].inov);
    int accept = m2 < 5.991 ? 1 : 0;
    f << "gate" << i << ",m2," << m2 << "\n";
    f << "gate" << i << ",accept," << accept << "\n";
    if (accept) li.push_back(hyps[i]);
  }
  f << "li,count," << li.size() << "\n";

  arma::vec xb = x;
  arma::mat Pb = P;
  if (!li.empty()) {
    localslam::structured_visual_batch_correct(xb, Pb, li);
  }
  f << "batch,x0," << xb(0) << "\n";
  f << "batch,P00," << Pb(0, 0) << "\n";
  f << "batch,Pnrm," << arma::norm(Pb, "fro") << "\n";

  // Quaternion radial null residual after batch (no production normalize here)
  arma::vec q = xb.rows(0, 3);
  double qn = arma::norm(q);
  f << "quat,norm," << qn << "\n";
  std::printf("best=%d li=%zu qn=%.8f\n", best, li.size(), qn);
  return 0;
}
