// LSLAM-PERF-I3a: quaternion-normalization and prediction-rollback copy kernels.
// Measures baseline (full P / full x,P) vs block-structured (Class-A equivalent).
//
// Build (ARMA_DONT_USE_WRAPPER):
//   g++ -O2 -DNDEBUG -std=c++17 -DARMA_DONT_USE_WRAPPER -DARMA_USE_BLAS -DARMA_USE_LAPACK \
//     docs/evidence/lslam-perf-i3a/scripts/copy_kernel_bench.cpp \
//     src/common/Transforms/quaternion_math.cpp \
//     -I src/common -I src/localslam/src \
//     -o artifacts/tmp/lslam-perf-i3a/copy_kernel_bench -lblas -llapack
// OpenBLAS×1:
//   source tools/ensure_localslam_blas.sh && LSLAM_BLAS_BACKEND=openblas ekf_ensure_localslam_blas
//   LD_LIBRARY_PATH=... OPENBLAS_NUM_THREADS=1 ./copy_kernel_bench out.csv

#include <armadillo>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "Transforms/quaternion_math.hpp"

using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0}, p99{0};
};

static Stats summarize(std::vector<double> & v)
{
  std::sort(v.begin(), v.end());
  Stats s;
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  s.p99 = v[static_cast<size_t>(0.99 * (v.size() - 1))];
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
  return 0.5 * (P + P.t());
}

static arma::vec::fixed<4> make_quat(std::mt19937 & rng, bool unit)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::vec::fixed<4> q;
  for (int i = 0; i < 4; ++i) {
    q(i) = N(rng);
  }
  if (unit) {
    q /= arma::norm(q);
  } else {
    q *= 1.07;
  }
  return q;
}

// --- Baseline normalization (matches pre-I3a production: full P copy + .t()) ---
static bool normalize_baseline(arma::vec & x, arma::mat & P)
{
  if (static_cast<int>(x.n_elem) < 4) {
    return false;
  }
  if (P.n_rows != P.n_cols || P.n_rows != x.n_elem) {
    return false;
  }
  if (!x.is_finite() || !P.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q_orig = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!common::quat_normalize_jacobian(q_orig, Jq)) {
    return false;
  }
  arma::vec::fixed<4> q_unit;
  if (!common::quat_normalize(q_orig, q_unit)) {
    return false;
  }
  const arma::uword n = x.n_elem;
  arma::mat P_new = P;
  const arma::mat P_qq = P(arma::span(0, 3), arma::span(0, 3));
  P_new(arma::span(0, 3), arma::span(0, 3)) = Jq * P_qq * Jq.t();
  if (n > 4) {
    const arma::mat P_qr = P(arma::span(0, 3), arma::span(4, n - 1));
    const arma::mat P_qr_new = Jq * P_qr;
    P_new(arma::span(0, 3), arma::span(4, n - 1)) = P_qr_new;
    P_new(arma::span(4, n - 1), arma::span(0, 3)) = P_qr_new.t();
  }
  x.subvec(0, 3) = q_unit;
  P = P_new;
  return true;
}

// --- Optimized normalization (block temps; independent cross-blocks) ---
static bool normalize_optimized(arma::vec & x, arma::mat & P)
{
  if (static_cast<int>(x.n_elem) < 4) {
    return false;
  }
  if (P.n_rows != P.n_cols || P.n_rows != x.n_elem) {
    return false;
  }
  if (!x.is_finite() || !P.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q_orig = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!common::quat_normalize_jacobian(q_orig, Jq)) {
    return false;
  }
  arma::vec::fixed<4> q_unit;
  if (!common::quat_normalize(q_orig, q_unit)) {
    return false;
  }
  const arma::uword n = x.n_elem;
  const arma::mat::fixed<4, 4> P_qq_new =
    Jq * P(arma::span(0, 3), arma::span(0, 3)) * Jq.t();
  if (n == 4) {
    x.subvec(0, 3) = q_unit;
    P(arma::span(0, 3), arma::span(0, 3)) = P_qq_new;
    return true;
  }
  const arma::mat P_qs_new = Jq * P(arma::span(0, 3), arma::span(4, n - 1));
  const arma::mat P_sq_new = P(arma::span(4, n - 1), arma::span(0, 3)) * Jq.t();
  x.subvec(0, 3) = q_unit;
  P(arma::span(0, 3), arma::span(0, 3)) = P_qq_new;
  P(arma::span(0, 3), arma::span(4, n - 1)) = P_qs_new;
  P(arma::span(4, n - 1), arma::span(0, 3)) = P_sq_new;
  return true;
}

struct PredBackupFull {
  arma::vec x;
  arma::mat P;
  arma::mat::fixed<2, 2> Pc;
};

struct PredBackupBlock {
  arma::vec::fixed<13> x_r;
  arma::mat::fixed<13, 13> Prr;
  arma::mat Prm;
  arma::mat Pmr;
  arma::mat::fixed<2, 2> Pc;
  arma::uword n{0};
};

static PredBackupFull capture_full(
  const arma::vec & x, const arma::mat & P, const arma::mat::fixed<2, 2> & Pc)
{
  return PredBackupFull{x, P, Pc};
}

static void restore_full(
  arma::vec & x, arma::mat & P, arma::mat::fixed<2, 2> & Pc, const PredBackupFull & b)
{
  x = b.x;
  P = b.P;
  Pc = b.Pc;
}

static PredBackupBlock capture_block(
  const arma::vec & x, const arma::mat & P, const arma::mat::fixed<2, 2> & Pc)
{
  PredBackupBlock b;
  b.n = x.n_elem;
  b.x_r = x.subvec(0, 12);
  b.Prr = P(arma::span(0, 12), arma::span(0, 12));
  b.Pc = Pc;
  if (b.n > 13) {
    b.Prm = P(arma::span(0, 12), arma::span(13, b.n - 1));
    b.Pmr = P(arma::span(13, b.n - 1), arma::span(0, 12));
  }
  return b;
}

static void restore_block(
  arma::vec & x, arma::mat & P, arma::mat::fixed<2, 2> & Pc, const PredBackupBlock & b)
{
  x.subvec(0, 12) = b.x_r;
  P(arma::span(0, 12), arma::span(0, 12)) = b.Prr;
  if (b.n > 13) {
    P(arma::span(0, 12), arma::span(13, b.n - 1)) = b.Prm;
    P(arma::span(13, b.n - 1), arma::span(0, 12)) = b.Pmr;
  }
  Pc = b.Pc;
}

static size_t bytes_full_P(int n) { return static_cast<size_t>(n) * n * sizeof(double); }
static size_t bytes_full_x(int n) { return static_cast<size_t>(n) * sizeof(double); }
static size_t bytes_block_backup(int n)
{
  const int m = n - 13;
  size_t b = 13 * sizeof(double) + 13 * 13 * sizeof(double) + 4 * sizeof(double);
  if (m > 0) {
    b += 2ull * 13 * static_cast<size_t>(m) * sizeof(double);
  }
  return b;
}
static size_t bytes_norm_temps_opt(int n)
{
  // 4x4 Pqq + two cross blocks 4x(n-4) and (n-4)x4 (+ Jq/q already small)
  size_t b = 16 * sizeof(double);
  if (n > 4) {
    b += 2ull * 4 * static_cast<size_t>(n - 4) * sizeof(double);
  }
  return b;
}

int main(int argc, char ** argv)
{
  const char * out_path = (argc > 1) ? argv[1] : "-";
  const int reps = (argc > 2) ? std::atoi(argv[2]) : 80;
  const int warmup = 8;
  const int Ns[] = {0, 25, 50, 100, 150, 200, 250};

  std::mt19937 rng(42);
  std::ofstream ofs;
  std::ostream & out = (std::string(out_path) == "-") ? std::cout
                                                     : (ofs.open(out_path), ofs);
  out << "N,dim,op,impl,bytes_theoretical,med_ms,p95_ms,p99_ms\n";

  for (int N : Ns) {
    const int n = 13 + 3 * N;
    arma::vec x(n, arma::fill::zeros);
    x.subvec(0, 3) = make_quat(rng, false);
    x.subvec(7, 9) = {1.0, 2.0, 3.0};
    x.subvec(10, 12) = {0.5, 0.0, 0.0};
    for (int i = 0; i < N; ++i) {
      x(13 + 3 * i) = 10.0 + i;
      x(14 + 3 * i) = -5.0;
      x(15 + 3 * i) = 1.0;
    }
    arma::mat P = make_spd(n, rng);
    // Inflate quat variance and cross-correlations.
    P(arma::span(0, 3), arma::span(0, 3)) *= 2.5;
    if (n > 13) {
      P(arma::span(0, 12), arma::span(13, n - 1)) *= 0.3;
      P(arma::span(13, n - 1), arma::span(0, 12)) =
        P(arma::span(0, 12), arma::span(13, n - 1)).t();
    }
    arma::mat::fixed<2, 2> Pc;
    Pc.eye();
    Pc *= 0.01;

    auto run_norm = [&](const char * impl, bool (*fn)(arma::vec &, arma::mat &),
                        size_t bytes) {
      std::vector<double> samples;
      samples.reserve(reps);
      for (int w = 0; w < warmup + reps; ++w) {
        arma::vec xw = x;
        arma::mat Pw = P;
        const auto t0 = clock_t_::now();
        volatile bool ok = fn(xw, Pw);
        (void)ok;
        const double ms = ms_since(t0);
        if (w >= warmup) {
          samples.push_back(ms);
        }
      }
      const Stats s = summarize(samples);
      out << N << ',' << n << ",quat_norm," << impl << ',' << bytes << ','
          << s.med << ',' << s.p95 << ',' << s.p99 << '\n';
    };

    run_norm("baseline_full_copy", normalize_baseline, bytes_full_P(n));
    run_norm("optimized_blocks", normalize_optimized, bytes_norm_temps_opt(n));

    // Finite-check alone (quadratic scan component of validation).
    {
      std::vector<double> samples;
      samples.reserve(reps);
      for (int w = 0; w < warmup + reps; ++w) {
        const auto t0 = clock_t_::now();
        volatile bool ok = P.is_finite();
        (void)ok;
        const double ms = ms_since(t0);
        if (w >= warmup) {
          samples.push_back(ms);
        }
      }
      const Stats s = summarize(samples);
      out << N << ',' << n << ",P_is_finite,scan," << bytes_full_P(n) << ','
          << s.med << ',' << s.p95 << ',' << s.p99 << '\n';
    }

    auto run_backup = [&](const char * impl, bool block) {
      std::vector<double> samples;
      samples.reserve(reps);
      for (int w = 0; w < warmup + reps; ++w) {
        arma::vec xw = x;
        arma::mat Pw = P;
        arma::mat::fixed<2, 2> Pcw = Pc;
        const auto t0 = clock_t_::now();
        if (block) {
          PredBackupBlock b = capture_block(xw, Pw, Pcw);
          // Touch to prevent elision.
          volatile double sink = b.Prr(0, 0);
          (void)sink;
        } else {
          PredBackupFull b = capture_full(xw, Pw, Pcw);
          volatile double sink = b.P(0, 0);
          (void)sink;
        }
        const double ms = ms_since(t0);
        if (w >= warmup) {
          samples.push_back(ms);
        }
      }
      const Stats s = summarize(samples);
      const size_t bytes =
        block ? bytes_block_backup(n) : (bytes_full_P(n) + bytes_full_x(n) + 32);
      out << N << ',' << n << ",pred_backup," << impl << ',' << bytes << ','
          << s.med << ',' << s.p95 << ',' << s.p99 << '\n';
    };
    run_backup("baseline_full", false);
    run_backup("optimized_blocks", true);

    auto run_restore = [&](const char * impl, bool block) {
      PredBackupFull bf = capture_full(x, P, Pc);
      PredBackupBlock bb = capture_block(x, P, Pc);
      std::vector<double> samples;
      samples.reserve(reps);
      for (int w = 0; w < warmup + reps; ++w) {
        arma::vec xw = x;
        arma::mat Pw = P;
        // Mutate robot/cross like a failed prediction would.
        xw.subvec(0, 12) += 0.01;
        Pw(arma::span(0, 12), arma::span(0, 12)) += 1e-6;
        if (n > 13) {
          Pw(arma::span(0, 12), arma::span(13, n - 1)) += 1e-7;
        }
        arma::mat::fixed<2, 2> Pcw = Pc;
        Pcw(0, 0) += 1e-5;
        const auto t0 = clock_t_::now();
        if (block) {
          restore_block(xw, Pw, Pcw, bb);
        } else {
          restore_full(xw, Pw, Pcw, bf);
        }
        const double ms = ms_since(t0);
        if (w >= warmup) {
          samples.push_back(ms);
        }
      }
      const Stats s = summarize(samples);
      const size_t bytes =
        block ? bytes_block_backup(n) : (bytes_full_P(n) + bytes_full_x(n) + 32);
      out << N << ',' << n << ",pred_restore," << impl << ',' << bytes << ','
          << s.med << ',' << s.p95 << ',' << s.p99 << '\n';
    };
    run_restore("baseline_full", false);
    run_restore("optimized_blocks", true);

    std::fprintf(
      stderr,
      "N=%d dim=%d full_P_bytes=%zu block_backup_bytes=%zu\n",
      N,
      n,
      bytes_full_P(n),
      bytes_block_backup(n));
  }
  return 0;
}
