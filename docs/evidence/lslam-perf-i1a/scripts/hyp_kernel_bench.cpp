// LSLAM-PERF-I1a isolated hyp kernel bench (production helper vs dense).
// Build from repo root after linking Armadillo:
//   g++ -O2 -DNDEBUG -std=c++17 \
//     docs/evidence/lslam-perf-i1a/scripts/hyp_kernel_bench.cpp \
//     src/localslam/src/ekf_visual_hyp_block.cpp \
//     -I src/localslam/src -o /tmp/hyp_kernel_bench -larmadillo
#include <armadillo>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>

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
  Stats s;
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  return s;
}

static arma::mat make_spd(int n, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  }
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  return 0.5 * (P + P.t());
}

int main(int argc, char ** argv)
{
  const char * out = (argc > 1) ? argv[1]
                                : "docs/evidence/lslam-perf-i1a/tables/kernel_scaling.csv";
  std::ofstream csv(out);
  csv << "N,n,hyps,dense_med_ms,dense_p95_ms,block_med_ms,block_p95_ms,speedup,"
         "max_abs_K,max_abs_S,max_abs_W\n";

  const int reps = 40;
  for (int N : {25, 50, 100, 150, 200, 250}) {
    const int n = 13 + 3 * N;
    for (int hyps : {1, 10, 30, 60, 100}) {
      std::mt19937 rng(1000 + N + hyps);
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
      const int li = 13 + 3 * ((N / 2) % std::max(1, N));

      arma::mat Hi(2, n, arma::fill::zeros);
      Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
      Hi(arma::span(0, 1), arma::span(li, li + 2)) = Hm;

      // Numerical check once
      arma::mat W, Kb, H_P, Kd;
      arma::mat::fixed<2, 2> Sib, Sid;
      localslam::single_obs_hyp_gain_block(P, Hr, &Hm, true, li, Ri, W, Sib, Kb);
      localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Sid, Kd);
      const double max_K = arma::abs(Kb - Kd).max();
      const double max_S = arma::abs(Sib - Sid).max();
      const double max_W = arma::abs(W - P * Hi.t()).max();

      for (int w = 0; w < 5; ++w) {
        localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Sid, Kd);
        localslam::single_obs_hyp_gain_block(P, Hr, &Hm, true, li, Ri, W, Sib, Kb);
      }

      std::vector<double> dense_s, block_s;
      dense_s.reserve(reps);
      block_s.reserve(reps);
      for (int r = 0; r < reps; ++r) {
        auto t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat Hi_d(2, n, arma::fill::zeros);
          Hi_d(arma::span(0, 1), arma::span(0, 12)) = Hr;
          Hi_d(arma::span(0, 1), arma::span(li, li + 2)) = Hm;
          arma::mat H_Pd, Kd2;
          arma::mat::fixed<2, 2> Sid2;
          localslam::single_obs_hyp_gain_dense(P, Hi_d, Ri, H_Pd, Sid2, Kd2);
          volatile double sink = Kd2(0, 0);
          (void)sink;
        }
        dense_s.push_back(ms_since(t0));

        t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat Wb, Kb2;
          arma::mat::fixed<2, 2> Sib2;
          localslam::single_obs_hyp_gain_block(
            P, Hr, &Hm, true, li, Ri, Wb, Sib2, Kb2);
          volatile double sink = Kb2(0, 0);
          (void)sink;
        }
        block_s.push_back(ms_since(t0));
      }
      Stats ds = summarize(dense_s);
      Stats bs = summarize(block_s);
      const double speedup = ds.med / std::max(1e-12, bs.med);
      std::printf(
        "N=%d n=%d hyps=%d | dense med=%.3f p95=%.3f | block med=%.3f (%.2fx) | "
        "err K/S/W=%.3e/%.3e/%.3e\n",
        N, n, hyps, ds.med, ds.p95, bs.med, speedup, max_K, max_S, max_W);
      csv << N << ',' << n << ',' << hyps << ',' << ds.med << ',' << ds.p95 << ','
          << bs.med << ',' << bs.p95 << ',' << speedup << ',' << max_K << ',' << max_S
          << ',' << max_W << '\n';
    }
  }
  return 0;
}
