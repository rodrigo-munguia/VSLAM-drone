// Consolidated V0/V1/V2 computational fixture (same host/BLAS).
// Models per-frame visual matrix cost:
//   V0: dense hyp (30) + 2× dense batch (M_li, M_hi)
//   V1: block hyp (30) + 2× dense batch
//   V2: block hyp (30) + 2× structured batch (Option B)
//
// g++ -O2 -DNDEBUG -std=c++17 \
//   docs/evidence/lslam-perf-i1b/scripts/v0_v1_v2_fixture.cpp \
//   src/localslam/src/ekf_visual_batch_block.cpp \
//   src/localslam/src/ekf_visual_hyp_block.cpp \
//   -I src/localslam/src -o /tmp/v0_v1_v2_fixture -larmadillo
#include <armadillo>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <random>
#include <vector>

#include "ekf_visual_batch_block.hpp"
#include "ekf_visual_hyp_block.hpp"

using clock_t_ = std::chrono::steady_clock;
static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}
struct Stats {
  double med{0}, p95{0};
};
static Stats summarize(std::vector<double> & v)
{
  std::sort(v.begin(), v.end());
  return {v[v.size() / 2], v[static_cast<size_t>(0.95 * (v.size() - 1))]};
}
static arma::mat make_spd(int n, std::mt19937 & rng)
{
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
  const char * out =
    (argc > 1) ? argv[1]
               : "docs/evidence/lslam-perf-i1b/tables/operational_stage_comparison.csv";
  std::ofstream csv(out);
  csv << "variant,N,n,hyps,M_li,M_hi,med_ms,p95_ms,notes\n";

  const int N = 100;
  const int n = 13 + 3 * N;
  const int hyps = 30;
  const int M_li = 40;
  const int M_hi = 15;
  const int reps = 25;
  std::mt19937 rng(20261225);
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n) * 0.01;

  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  Hr.randn();
  Hm.randn();
  Hr *= 0.01;
  Hm *= 0.01;
  arma::mat::fixed<2, 2> Ri;
  Ri.eye();
  Ri *= 25.0;
  const int li = 13 + 3 * 40;

  auto make_batch = [&](int M) {
    std::vector<localslam::VisualObsBlock> obs(M);
    for (int m = 0; m < M; ++m) {
      obs[m].Hr = Hr;
      obs[m].Hm = Hm;
      obs[m].has_landmark = true;
      obs[m].landmark_idx_i = 13 + 3 * ((m * 3) % N);
      obs[m].inov = {0.1, -0.05};
      obs[m].r00 = obs[m].r11 = 25.0;
    }
    return obs;
  };
  auto obs_li = make_batch(M_li);
  auto obs_hi = make_batch(M_hi);

  auto time_variant = [&](auto && fn) {
    std::vector<double> s;
    for (int r = 0; r < reps; ++r) {
      auto t0 = clock_t_::now();
      fn();
      s.push_back(ms_since(t0));
    }
    return summarize(s);
  };

  // Warmup
  for (int w = 0; w < 3; ++w) {
    arma::mat Hi(2, n, arma::fill::zeros);
    Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
    Hi(arma::span(0, 1), arma::span(li, li + 2)) = Hm;
    arma::mat HP, K;
    arma::mat::fixed<2, 2> Si;
    localslam::single_obs_hyp_gain_dense(P, Hi, Ri, HP, Si, K);
    localslam::single_obs_hyp_gain_block(P, Hr, &Hm, true, li, Ri, HP, Si, K);
    arma::vec xx = x;
    arma::mat PP = P;
    localslam::structured_visual_batch_correct(xx, PP, obs_li);
  }

  Stats v0 = time_variant([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat Hi(2, n, arma::fill::zeros);
      Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
      Hi(arma::span(0, 1), arma::span(li, li + 2)) = Hm;
      arma::mat HP, K;
      arma::mat::fixed<2, 2> Si;
      localslam::single_obs_hyp_gain_dense(P, Hi, Ri, HP, Si, K);
      volatile double s = K(0, 0);
      (void)s;
    }
    for (auto * batch : {&obs_li, &obs_hi}) {
      arma::mat H, HP, S, K;
      localslam::dense_visual_batch_products(P, *batch, H, HP, S, K);
      arma::mat P2 = P - K * HP;
      volatile double s = P2(0, 0);
      (void)s;
    }
  });

  Stats v1 = time_variant([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat W, K;
      arma::mat::fixed<2, 2> Si;
      localslam::single_obs_hyp_gain_block(P, Hr, &Hm, true, li, Ri, W, Si, K);
      volatile double s = K(0, 0);
      (void)s;
    }
    for (auto * batch : {&obs_li, &obs_hi}) {
      arma::mat H, HP, S, K;
      localslam::dense_visual_batch_products(P, *batch, H, HP, S, K);
      arma::mat P2 = P - K * HP;
      volatile double s = P2(0, 0);
      (void)s;
    }
  });

  Stats v2 = time_variant([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat W, K;
      arma::mat::fixed<2, 2> Si;
      localslam::single_obs_hyp_gain_block(P, Hr, &Hm, true, li, Ri, W, Si, K);
      volatile double s = K(0, 0);
      (void)s;
    }
    for (auto * batch : {&obs_li, &obs_hi}) {
      arma::vec xx = x;
      arma::mat PP = P;
      localslam::structured_visual_batch_correct(xx, PP, *batch);
      volatile double s = PP(0, 0);
      (void)s;
    }
  });

  std::printf(
    "V0 med=%.3f p95=%.3f | V1 med=%.3f (V0/V1=%.2fx) | V2 med=%.3f (V1/V2=%.2fx, V0/V2=%.2fx)\n",
    v0.med, v0.p95, v1.med, v0.med / v1.med, v2.med, v1.med / v2.med, v0.med / v2.med);

  auto emit = [&](const char * var, Stats s, const char * notes) {
    csv << var << ',' << N << ',' << n << ',' << hyps << ',' << M_li << ',' << M_hi << ','
        << s.med << ',' << s.p95 << ',' << notes << '\n';
  };
  emit("V0", v0, "dense hyp + dense batch LI/HI");
  emit("V1", v1, "I1a block hyp + dense batch");
  emit("V2", v2, "I1a block hyp + I1b structured batch");
  csv << "delta_V0_V1_ms," << (v0.med - v1.med) << ",,,,,,,,\n";
  csv << "delta_V1_V2_ms," << (v1.med - v2.med) << ",,,,,,,,\n";
  csv << "delta_V0_V2_ms," << (v0.med - v2.med) << ",,,,,,,,\n";
  return 0;
}
