// LSLAM-PERF-I4a: projection-loop geometry reuse + P.resize allocation cost.
#include <armadillo>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <random>
#include <vector>

using clock_t_ = std::chrono::steady_clock;
static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

static arma::mat make_spd(int n, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0, 1);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  return A * A.t() + 1e-2 * arma::eye(n, n);
}

int main(int argc, char ** argv)
{
  const char * outp = (argc > 1) ? argv[1] : "-";
  std::ofstream ofs;
  std::ostream & out = (std::string(outp) == "-") ? std::cout : (ofs.open(outp), ofs);
  out << "op,N_lm,dim,med_ms,bytes_note\n";
  std::mt19937 rng(7);
  const int reps = 80, warmup = 10;

  auto summarize = [](std::vector<double> & v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  };

  for (int N : {25, 50, 100, 150}) {
    const int n = 13 + 3 * N;
    arma::mat Rn2c = arma::eye(3, 3);
    arma::vec Tn2c = {1, 2, 3};
    arma::mat P = make_spd(n, rng);
    std::vector<arma::vec> lm(N);
    for (int i = 0; i < N; ++i) lm[i] = {10.0 + i, -5, 1};

    // Naive: recompute Tn2c + transform each landmark (mirrors production loop structure)
    {
      std::vector<double> s;
      for (int w = 0; w < warmup + reps; ++w) {
        auto t0 = clock_t_::now();
        volatile double sink = 0;
        for (int i = 0; i < N; ++i) {
          arma::vec::fixed<3> Tn = Tn2c;  // "recomputed"
          arma::vec::fixed<3> pc = Rn2c * (lm[i] - Tn);
          sink += pc(0);
        }
        if (w >= warmup) s.push_back(ms_since(t0));
      }
      out << "proj_loop_naive," << N << ',' << n << ',' << summarize(s) << ",per-lm Tn2c\n";
    }
    {
      std::vector<double> s;
      for (int w = 0; w < warmup + reps; ++w) {
        auto t0 = clock_t_::now();
        volatile double sink = 0;
        const arma::vec::fixed<3> Tn = Tn2c;
        for (int i = 0; i < N; ++i) {
          arma::vec::fixed<3> pc = Rn2c * (lm[i] - Tn);
          sink += pc(0);
        }
        if (w >= warmup) s.push_back(ms_since(t0));
      }
      out << "proj_loop_cached," << N << ',' << n << ',' << summarize(s) << ",frame Tn2c\n";
    }

    // Per-landmark P.resize(+3) vs single resize(+3K)
    const int K = 5;
    {
      std::vector<double> s;
      for (int w = 0; w < warmup + reps; ++w) {
        arma::mat Pw = P;
        auto t0 = clock_t_::now();
        for (int k = 0; k < K; ++k) {
          const int old = static_cast<int>(Pw.n_rows);
          Pw.resize(old + 3, old + 3);
          Pw(arma::span(old, old + 2), arma::span(old, old + 2)) = arma::eye(3, 3) * 0.1;
        }
        if (w >= warmup) s.push_back(ms_since(t0));
      }
      out << "P_resize_per_landmark_K5," << N << ',' << n << ',' << summarize(s)
          << ",K full reallocs\n";
    }
    {
      std::vector<double> s;
      for (int w = 0; w < warmup + reps; ++w) {
        arma::mat Pw = P;
        auto t0 = clock_t_::now();
        const int old = static_cast<int>(Pw.n_rows);
        Pw.resize(old + 3 * K, old + 3 * K);
        for (int k = 0; k < K; ++k) {
          const int i0 = old + 3 * k;
          Pw(arma::span(i0, i0 + 2), arma::span(i0, i0 + 2)) = arma::eye(3, 3) * 0.1;
        }
        if (w >= warmup) s.push_back(ms_since(t0));
      }
      out << "P_resize_batched_K5," << N << ',' << n << ',' << summarize(s)
          << ",1 realloc\n";
    }
  }
  return 0;
}
