// LSLAM-PERF-A1 isolated Armadillo kernel microbenchmarks (outside estimator).
// Build: g++ -O2 -DNDEBUG -std=c++17 matrix_kernel_bench.cpp -o matrix_kernel_bench -larmadillo
#include <armadillo>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0}, mean{0};
};

static Stats summarize(std::vector<double> & v)
{
  std::sort(v.begin(), v.end());
  Stats s;
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  double sum = 0;
  for (double x : v) sum += x;
  s.mean = sum / v.size();
  return s;
}

static arma::mat make_spd(int n, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) {
      A(i, j) = N(rng);
    }
  }
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  // Enforce approximate quat radial null on first 4 if n>=13
  if (n >= 13) {
    arma::vec q = arma::normalise(arma::vec({1, 0.01, -0.02, 0.03}));
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < n; ++j) {
        P(i, j) -= q(i) * arma::as_scalar(q.t() * P(arma::span(0, 3), arma::span(j, j)));
      }
    }
    P = 0.5 * (P + P.t());
    P.diag() += 1e-6;
  }
  return P;
}

// Sparse-like visual H: 2M x n with robot + one landmark blocks per observation.
static arma::mat make_visual_H(int n, int M, int N_lm, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 0.01);
  arma::mat H(2 * M, n, arma::fill::zeros);
  for (int m = 0; m < M; ++m) {
    const int lm = m % std::max(1, N_lm);
    const int li = 13 + 3 * lm;
    for (int r = 0; r < 2; ++r) {
      for (int c = 0; c < 13; ++c) H(2 * m + r, c) = N(rng);
      if (li + 2 < n) {
        for (int c = 0; c < 3; ++c) H(2 * m + r, li + c) = N(rng);
      }
    }
  }
  return H;
}

static void bench_pair(
  const char * name, int n, int M, int reps, std::ofstream & csv)
{
  std::mt19937 rng(42 + n + 17 * M);
  const int N_lm = std::max(1, (n - 13) / 3);
  arma::mat P = make_spd(n, rng);
  arma::mat H = make_visual_H(n, M, N_lm, rng);
  arma::mat R = arma::eye(2 * M, 2 * M) * 1.0;

  // Warmup
  for (int w = 0; w < 5; ++w) {
    arma::mat H_P = H * P;
    arma::mat S = H_P * H.t() + R;
    arma::mat K = P * H.t() * arma::inv(S);
    arma::mat P2 = P - K * H_P;
    (void)P2;
  }

  auto time_fn = [&](auto && fn) {
    std::vector<double> samples;
    samples.reserve(reps);
    for (int i = 0; i < reps; ++i) {
      auto t0 = clock_t_::now();
      fn();
      samples.push_back(ms_since(t0));
    }
    return summarize(samples);
  };

  // Current production pattern
  Stats cur = time_fn([&]() {
    arma::mat H_P = H * P;
    arma::mat S = H_P * H.t() + R;
    arma::mat K = P * H.t() * arma::inv(S);
    arma::mat P2 = P - K * H_P;
    volatile double sink = P2(0, 0);
    (void)sink;
  });

  // Reuse W = P*H.t() = H_P.t() for K
  Stats reuse = time_fn([&]() {
    arma::mat H_P = H * P;
    arma::mat S = H_P * H.t() + R;
    arma::mat K = H_P.t() * arma::inv(S);
    arma::mat P2 = P - K * H_P;
    volatile double sink = P2(0, 0);
    (void)sink;
  });

  // solve instead of inv
  Stats solve = time_fn([&]() {
    arma::mat H_P = H * P;
    arma::mat S = H_P * H.t() + R;
    arma::mat K = H_P.t() * arma::solve(S, arma::eye(2 * M, 2 * M), arma::solve_opts::likely_sympd);
    arma::mat P2 = P - K * H_P;
    volatile double sink = P2(0, 0);
    (void)sink;
  });

  // Block-wise W accumulation (robot + landmark columns only)
  Stats block = time_fn([&]() {
    arma::mat W(n, 2 * M, arma::fill::zeros);
    for (int m = 0; m < M; ++m) {
      const int lm = m % std::max(1, N_lm);
      const int li = 13 + 3 * lm;
      arma::mat Hr = H(arma::span(2 * m, 2 * m + 1), arma::span(0, 12));
      arma::mat Hl = H(arma::span(2 * m, 2 * m + 1), arma::span(li, li + 2));
      W.cols(2 * m, 2 * m + 1) =
        P.cols(0, 12) * Hr.t() + P.cols(li, li + 2) * Hl.t();
    }
    arma::mat S = H * W + R;  // note: H*W = H P H.t if W=P H.t
    // Fix: S = W.t()*H.t() wait — W is n x 2M = P H.t, so S = H W + R
    arma::mat K = W * arma::inv(S);
    arma::mat P2 = P - K * W.t();
    volatile double sink = P2(0, 0);
    (void)sink;
  });

  // Numerical check once
  {
    arma::mat H_P = H * P;
    arma::mat S = H_P * H.t() + R;
    arma::mat K1 = P * H.t() * arma::inv(S);
    arma::mat K2 = H_P.t() * arma::inv(S);
    const double kerr = arma::norm(K1 - K2, "fro");
    arma::mat P1 = P - K1 * H_P;
    arma::mat P2 = P - K2 * H_P;
    const double perr = arma::norm(P1 - P2, "fro");
    std::printf(
      "%s n=%d M=%d | cur med=%.3f p95=%.3f | reuse med=%.3f (%.2fx) | "
      "solve med=%.3f (%.2fx) | block med=%.3f (%.2fx) | kerr=%.3e perr=%.3e\n",
      name, n, M, cur.med, cur.p95, reuse.med, cur.med / std::max(1e-12, reuse.med),
      solve.med, cur.med / std::max(1e-12, solve.med), block.med,
      cur.med / std::max(1e-12, block.med), kerr, perr);
    csv << n << ',' << M << ',' << N_lm << ',' << cur.med << ',' << cur.p95 << ','
        << reuse.med << ',' << solve.med << ',' << block.med << ',' << kerr << ','
        << perr << '\n';
  }
}

static void bench_copies(int n, int reps, std::ofstream & csv)
{
  std::mt19937 rng(7);
  arma::mat P = make_spd(n, rng);
  arma::vec x = arma::randn(n);

  auto time_fn = [&](auto && fn) {
    std::vector<double> samples;
    for (int i = 0; i < reps; ++i) {
      auto t0 = clock_t_::now();
      fn();
      samples.push_back(ms_since(t0));
    }
    return summarize(samples);
  };

  Stats full = time_fn([&]() {
    arma::mat P_backup = P;
    arma::vec x_backup = x;
    volatile double s = P_backup(0, 0) + x_backup(0);
    (void)s;
  });

  Stats quat_norm_full = time_fn([&]() {
    arma::mat P_new = P;
    arma::mat::fixed<4, 4> Jq = arma::eye(4, 4);
    P_new(arma::span(0, 3), arma::span(0, 3)) =
      Jq * P(arma::span(0, 3), arma::span(0, 3)) * Jq.t();
    if (n > 4) {
      arma::mat P_qr = Jq * P(arma::span(0, 3), arma::span(4, n - 1));
      P_new(arma::span(0, 3), arma::span(4, n - 1)) = P_qr;
      P_new(arma::span(4, n - 1), arma::span(0, 3)) = P_qr.t();
    }
    volatile double s = P_new(0, 0);
    (void)s;
  });

  Stats quat_norm_inplace = time_fn([&]() {
    arma::mat::fixed<4, 4> Jq = arma::eye(4, 4);
    arma::mat P_qq = Jq * P(arma::span(0, 3), arma::span(0, 3)) * Jq.t();
    arma::mat P_qr;
    if (n > 4) {
      P_qr = Jq * P(arma::span(0, 3), arma::span(4, n - 1));
    }
    // write back without full duplicate of unrelated blocks
    arma::mat P_tmp = P;  // still one copy for fair "minimal" — measure block ops only below
    P_tmp(arma::span(0, 3), arma::span(0, 3)) = P_qq;
    if (n > 4) {
      P_tmp(arma::span(0, 3), arma::span(4, n - 1)) = P_qr;
      P_tmp(arma::span(4, n - 1), arma::span(0, 3)) = P_qr.t();
    }
    volatile double s = P_tmp(0, 0);
    (void)s;
  });

  std::printf(
    "copy n=%d | full_xP med=%.4f | quat_norm_fullcopy med=%.4f | quat_norm_pattern med=%.4f\n",
    n, full.med, quat_norm_full.med, quat_norm_inplace.med);
  csv << "copy," << n << ',' << full.med << ',' << quat_norm_full.med << ','
      << quat_norm_inplace.med << '\n';
}

static void bench_hyp(int n, int hyps, int reps, std::ofstream & csv)
{
  std::mt19937 rng(99);
  arma::mat P = make_spd(n, rng);
  auto time_fn = [&](auto && fn) {
    std::vector<double> samples;
    for (int i = 0; i < reps; ++i) {
      auto t0 = clock_t_::now();
      fn();
      samples.push_back(ms_since(t0));
    }
    return summarize(samples);
  };

  Stats hyp = time_fn([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat Hi(2, n, arma::fill::zeros);
      Hi(0, 0) = 1;
      Hi(1, 1) = 1;
      Hi(0, 13) = 0.1;
      Hi(1, 14) = 0.1;
      arma::mat H_P = Hi * P;
      arma::mat Si = H_P * Hi.t() + arma::eye(2, 2);
      arma::mat K = P * Hi.t() * arma::inv(Si);
      arma::vec xi = arma::randn(n) + K * arma::vec({0.1, -0.1});
      volatile double s = xi(0);
      (void)s;
    }
  });

  Stats hyp_reuse = time_fn([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat Hi(2, n, arma::fill::zeros);
      Hi(0, 0) = 1;
      Hi(1, 1) = 1;
      Hi(0, 13) = 0.1;
      Hi(1, 14) = 0.1;
      arma::mat H_P = Hi * P;
      arma::mat Si = H_P * Hi.t() + arma::eye(2, 2);
      arma::mat K = H_P.t() * arma::inv(Si);
      arma::vec xi = arma::randn(n) + K * arma::vec({0.1, -0.1});
      volatile double s = xi(0);
      (void)s;
    }
  });

  Stats hyp_block = time_fn([&]() {
    for (int h = 0; h < hyps; ++h) {
      arma::mat::fixed<2, 13> Hr;
      Hr.zeros();
      Hr(0, 0) = 1;
      Hr(1, 1) = 1;
      arma::mat::fixed<2, 3> Hl;
      Hl.zeros();
      Hl(0, 0) = 0.1;
      Hl(1, 1) = 0.1;
      arma::mat W = P.cols(0, 12) * Hr.t() + P.cols(13, 15) * Hl.t();
      arma::mat Hi(2, n, arma::fill::zeros);
      Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
      Hi(arma::span(0, 1), arma::span(13, 15)) = Hl;
      arma::mat Si = Hi * W + arma::eye(2, 2);
      arma::mat K = W * arma::inv(Si);
      arma::vec xi = arma::randn(n) + K * arma::vec({0.1, -0.1});
      volatile double s = xi(0);
      (void)s;
    }
  });

  std::printf(
    "hyp n=%d hyps=%d | dense med=%.3f | reuse med=%.3f (%.2fx) | block med=%.3f (%.2fx)\n",
    n, hyps, hyp.med, hyp_reuse.med, hyp.med / std::max(1e-12, hyp_reuse.med), hyp_block.med,
    hyp.med / std::max(1e-12, hyp_block.med));
  csv << "hyp," << n << ',' << hyps << ',' << hyp.med << ',' << hyp_reuse.med << ','
      << hyp_block.med << '\n';
}

int main()
{
  const char * out =
    "docs/evidence/lslam-perf-a1/tables/kernel_bench_raw.csv";
  std::ofstream csv(out);
  csv << "kind_or_n,n_or_M,M_or_hyps,N_lm,cur_med,cur_p95,reuse_med,solve_med,block_med,kerr,perr\n";

  const int reps = 40;
  for (int N : {25, 50, 100, 150, 200, 250}) {
    const int n = 13 + 3 * N;
    for (int M : {10, 20, 40, 60, 80}) {
      if (M > N + 20) continue;
      bench_pair("visual_update", n, M, reps, csv);
    }
  }

  std::ofstream csv2("docs/evidence/lslam-perf-a1/tables/kernel_copy_hyp.csv");
  csv2 << "kind,n,a,b,c\n";
  for (int N : {25, 50, 100, 150, 200}) {
    bench_copies(13 + 3 * N, 80, csv2);
    bench_hyp(13 + 3 * N, 30, 30, csv2);
  }
  return 0;
}
