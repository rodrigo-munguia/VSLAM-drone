// LSLAM-PERF-I1b batch kernel bench: dense vs structured Option B (+ Option A).
// g++ -O2 -DNDEBUG -std=c++17 \
//   docs/evidence/lslam-perf-i1b/scripts/batch_kernel_bench.cpp \
//   src/localslam/src/ekf_visual_batch_block.cpp \
//   src/localslam/src/ekf_visual_hyp_block.cpp \
//   -I src/localslam/src -o /tmp/batch_kernel_bench -larmadillo
#include <armadillo>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <random>
#include <vector>

#include "ekf_visual_batch_block.hpp"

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
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  return 0.5 * (P + P.t());
}

static std::vector<localslam::VisualObsBlock> make_obs(
  int n, int M, int N_lm, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 0.01);
  std::vector<localslam::VisualObsBlock> obs(M);
  for (int m = 0; m < M; ++m) {
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 13; ++c) obs[m].Hr(r, c) = N(rng);
    if (m % 7 == 0) {
      obs[m].has_landmark = false;
      obs[m].r00 = obs[m].r11 = 64.0;
    } else {
      obs[m].has_landmark = true;
      obs[m].landmark_idx_i = 13 + 3 * ((m * 5) % N_lm);
      for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) obs[m].Hm(r, c) = N(rng);
      obs[m].r00 = obs[m].r11 = 25.0;
    }
    obs[m].inov = {0.05, -0.03};
  }
  return obs;
}

int main(int argc, char ** argv)
{
  const char * out = (argc > 1) ? argv[1]
                                : "docs/evidence/lslam-perf-i1b/tables/batch_kernel_scaling.csv";
  std::ofstream csv(out);
  csv << "N,n,M,dense_med_ms,structB_med_ms,structA_med_ms,speedup_B,speedup_A,"
         "max_abs_P_B,max_abs_P_A_vs_B\n";
  const int reps = 30;
  for (int N : {25, 50, 100, 150, 200, 250}) {
    const int n = 13 + 3 * N;
    for (int M : {10, 20, 40, 60, 80}) {
      if (M > N + 20) continue;
      std::mt19937 rng(42 + N + M);
      arma::mat P0 = make_spd(n, rng);
      arma::vec x0 = arma::randn(n) * 0.01;
      auto obs = make_obs(n, M, N, rng);

      arma::mat H, H_P, S, K;
      localslam::dense_visual_batch_products(P0, obs, H, H_P, S, K);
      arma::vec xB = x0;
      arma::mat PB = P0;
      localslam::structured_visual_batch_correct(xB, PB, obs);
      arma::vec inov(2 * M);
      for (int i = 0; i < M; ++i) {
        inov(2 * i) = obs[i].inov(0);
        inov(2 * i + 1) = obs[i].inov(1);
      }
      arma::vec xD = x0 + K * inov;
      arma::mat PD = P0 - K * H_P;
      const double errB = arma::abs(PB - PD).max();
      arma::vec xA = x0;
      arma::mat PA = P0;
      localslam::structured_visual_batch_correct_reuse_Wt(xA, PA, obs);
      const double errA = arma::abs(PA - PB).max();

      for (int w = 0; w < 3; ++w) {
        arma::vec x = x0;
        arma::mat P = P0;
        localslam::dense_visual_batch_products(P, obs, H, H_P, S, K);
        P = P - K * H_P;
        x = x + K * inov;
        localslam::structured_visual_batch_correct(x, P, obs);
        localslam::structured_visual_batch_correct_reuse_Wt(x, P, obs);
      }

      std::vector<double> d_s, b_s, a_s;
      for (int r = 0; r < reps; ++r) {
        auto t0 = clock_t_::now();
        {
          arma::mat H2, HP2, S2, K2;
          localslam::dense_visual_batch_products(P0, obs, H2, HP2, S2, K2);
          arma::mat P = P0 - K2 * HP2;
          arma::vec x = x0 + K2 * inov;
          volatile double s = P(0, 0) + x(0);
          (void)s;
        }
        d_s.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::vec x = x0;
          arma::mat P = P0;
          localslam::structured_visual_batch_correct(x, P, obs);
          volatile double s = P(0, 0) + x(0);
          (void)s;
        }
        b_s.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::vec x = x0;
          arma::mat P = P0;
          localslam::structured_visual_batch_correct_reuse_Wt(x, P, obs);
          volatile double s = P(0, 0) + x(0);
          (void)s;
        }
        a_s.push_back(ms_since(t0));
      }
      Stats ds = summarize(d_s), bs = summarize(b_s), as = summarize(a_s);
      std::printf(
        "N=%d M=%d | dense=%.3f | B=%.3f (%.2fx) | A=%.3f (%.2fx) | errB=%.3e errAvsB=%.3e\n",
        N, M, ds.med, bs.med, ds.med / std::max(1e-12, bs.med), as.med,
        ds.med / std::max(1e-12, as.med), errB, errA);
      csv << N << ',' << n << ',' << M << ',' << ds.med << ',' << bs.med << ',' << as.med
          << ',' << (ds.med / std::max(1e-12, bs.med)) << ','
          << (ds.med / std::max(1e-12, as.med)) << ',' << errB << ',' << errA << '\n';
    }
  }
  return 0;
}
