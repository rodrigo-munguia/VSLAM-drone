// Operational-like RANSAC hypothesis generation fixture (dense vs block matrix).
// Classification (reprojection) cost is identical; measures matrix portion and
// end-to-end hyp-loop latency with production helpers.
//
// g++ -O2 -DNDEBUG -std=c++17 \
//   docs/evidence/lslam-perf-i1a/scripts/operational_hyp_fixture.cpp \
//   src/localslam/src/ekf_visual_hyp_block.cpp \
//   -I src/localslam/src -o /tmp/op_hyp_fixture -larmadillo

#include <armadillo>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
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
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  return 0.5 * (P + P.t());
}

// Cheap stand-in for Find_matches_below_a_treshold cost: O(M) vector ops.
static int classify_proxy(const arma::vec & xi, int M, double thr)
{
  int support = 0;
  for (int i = 0; i < M; ++i) {
    const double u = xi(7) + 0.01 * i + xi(i % 13);
    const double v = xi(8) - 0.01 * i;
    const double inov = std::sqrt(u * u + v * v) * 1e-3;
    if (inov < thr) ++support;
  }
  return support;
}

int main(int argc, char ** argv)
{
  const char * out = (argc > 1) ? argv[1]
                                : "docs/evidence/lslam-perf-i1a/tables/operational_comparison.csv";
  std::ofstream csv(out);
  csv << "N,n,M_matches,hyps,dense_loop_med_ms,block_loop_med_ms,dense_mat_med_ms,"
         "block_mat_med_ms,loop_speedup,mat_speedup,class_proxy_med_ms\n";

  const int reps = 30;
  for (int N : {100, 120, 150, 167}) {
    const int n = 13 + 3 * N;
    const int M = std::min(60, N);
    for (int hyps : {30, 60, 100}) {
      std::mt19937 rng(2026 + N + hyps);
      arma::mat P = make_spd(n, rng);
      arma::vec x = arma::randn(n) * 0.01;
      x(0) = 1.0;
      std::vector<arma::mat::fixed<2, 13>> Hrs(hyps);
      std::vector<arma::mat::fixed<2, 3>> Hms(hyps);
      std::vector<int> lis(hyps);
      std::vector<arma::vec::fixed<2>> inovs(hyps);
      arma::mat::fixed<2, 2> Ri;
      Ri.eye();
      Ri *= 25.0;
      for (int h = 0; h < hyps; ++h) {
        Hrs[h].randn();
        Hms[h].randn();
        Hrs[h] *= 0.01;
        Hms[h] *= 0.01;
        lis[h] = 13 + 3 * ((h * 7) % N);
        inovs[h] = {0.2 * ((h % 5) - 2), -0.15 * ((h % 3) - 1)};
      }

      for (int w = 0; w < 3; ++w) {
        arma::mat W, K, Hi, H_P;
        arma::mat::fixed<2, 2> Si;
        localslam::single_obs_hyp_gain_block(
          P, Hrs[0], &Hms[0], true, lis[0], Ri, W, Si, K);
        Hi.zeros(2, n);
        Hi(arma::span(0, 1), arma::span(0, 12)) = Hrs[0];
        Hi(arma::span(0, 1), arma::span(lis[0], lis[0] + 2)) = Hms[0];
        localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si, K);
        (void)classify_proxy(x, M, 4.0);
      }

      std::vector<double> dens_loop, blk_loop, dens_mat, blk_mat, cls;
      for (int r = 0; r < reps; ++r) {
        auto t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat Hi(2, n, arma::fill::zeros);
          Hi(arma::span(0, 1), arma::span(0, 12)) = Hrs[h];
          Hi(arma::span(0, 1), arma::span(lis[h], lis[h] + 2)) = Hms[h];
          arma::mat H_P, K;
          arma::mat::fixed<2, 2> Si;
          localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si, K);
          arma::vec xi = x + K * inovs[h];
          (void)classify_proxy(xi, M, 4.0);
        }
        dens_loop.push_back(ms_since(t0));

        t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat W, K;
          arma::mat::fixed<2, 2> Si;
          localslam::single_obs_hyp_gain_block(
            P, Hrs[h], &Hms[h], true, lis[h], Ri, W, Si, K);
          arma::vec xi = x + K * inovs[h];
          (void)classify_proxy(xi, M, 4.0);
        }
        blk_loop.push_back(ms_since(t0));

        t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat Hi(2, n, arma::fill::zeros);
          Hi(arma::span(0, 1), arma::span(0, 12)) = Hrs[h];
          Hi(arma::span(0, 1), arma::span(lis[h], lis[h] + 2)) = Hms[h];
          arma::mat H_P, K;
          arma::mat::fixed<2, 2> Si;
          localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si, K);
          volatile double s = K(0, 0);
          (void)s;
        }
        dens_mat.push_back(ms_since(t0));

        t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::mat W, K;
          arma::mat::fixed<2, 2> Si;
          localslam::single_obs_hyp_gain_block(
            P, Hrs[h], &Hms[h], true, lis[h], Ri, W, Si, K);
          volatile double s = K(0, 0);
          (void)s;
        }
        blk_mat.push_back(ms_since(t0));

        t0 = clock_t_::now();
        for (int h = 0; h < hyps; ++h) {
          arma::vec xi = x;
          (void)classify_proxy(xi, M, 4.0);
        }
        cls.push_back(ms_since(t0));
      }

      Stats dl = summarize(dens_loop), bl = summarize(blk_loop);
      Stats dm = summarize(dens_mat), bm = summarize(blk_mat);
      Stats cl = summarize(cls);
      std::printf(
        "N=%d M=%d hyps=%d | loop dense=%.3f block=%.3f (%.2fx) | mat dense=%.3f "
        "block=%.3f (%.2fx) | class~%.3f\n",
        N, M, hyps, dl.med, bl.med, dl.med / std::max(1e-12, bl.med), dm.med, bm.med,
        dm.med / std::max(1e-12, bm.med), cl.med);
      csv << N << ',' << n << ',' << M << ',' << hyps << ',' << dl.med << ',' << bl.med
          << ',' << dm.med << ',' << bm.med << ','
          << (dl.med / std::max(1e-12, bl.med)) << ','
          << (dm.med / std::max(1e-12, bm.med)) << ',' << cl.med << '\n';
    }
  }
  return 0;
}
