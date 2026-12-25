// LSLAM-PERF-I2: V2 kernel microbenchmarks under selectable BLAS/LAPACK.
// Build (ARMA_DONT_USE_WRAPPER, link system BLAS/LAPACK SONAMEs):
//   g++ -O2 -DNDEBUG -std=c++17 -DARMA_DONT_USE_WRAPPER -DARMA_USE_BLAS -DARMA_USE_LAPACK \
//     docs/evidence/lslam-perf-i2/scripts/backend_kernel_bench.cpp \
//     src/localslam/src/ekf_visual_batch_block.cpp \
//     src/localslam/src/ekf_visual_hyp_block.cpp \
//     -I src/localslam/src -o backend_kernel_bench -lblas -llapack
// Runtime B0: default linker path (netlib).
// Runtime B1: LD_LIBRARY_PATH=<openblas-pthread> OPENBLAS_NUM_THREADS=1
#include <armadillo>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "ekf_visual_batch_block.hpp"
#include "ekf_visual_hyp_block.hpp"

using clock_t_ = std::chrono::steady_clock;

static double ms_since(clock_t_::time_point t0)
{
  return std::chrono::duration<double, std::milli>(clock_t_::now() - t0).count();
}

struct Stats {
  double med{0}, p95{0}, p99{0}, mn{0}, mx{0};
};

static Stats summarize(std::vector<double> & v)
{
  std::sort(v.begin(), v.end());
  Stats s;
  s.med = v[v.size() / 2];
  s.p95 = v[static_cast<size_t>(0.95 * (v.size() - 1))];
  s.p99 = v[static_cast<size_t>(0.99 * (v.size() - 1))];
  s.mn = v.front();
  s.mx = v.back();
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
  int /*n*/, int M, int N_lm, std::mt19937 & rng)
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

static const char * detect_backend()
{
  // Best-effort via /proc/self/maps
  std::ifstream maps("/proc/self/maps");
  std::string line;
  bool openblas = false, netlib = false;
  while (std::getline(maps, line)) {
    if (line.find("libopenblas") != std::string::npos ||
        line.find("openblas-pthread") != std::string::npos) {
      openblas = true;
    }
    if (line.find("/blas/libblas") != std::string::npos) {
      netlib = true;
    }
  }
  if (openblas) return "openblas";
  if (netlib) return "netlib";
  return "unknown";
}

int main(int argc, char ** argv)
{
  const char * out =
    (argc > 1) ? argv[1]
               : "docs/evidence/lslam-perf-i2/tables/kernel_scaling.csv";
  const char * label = (argc > 2) ? argv[2] : detect_backend();
  const int reps = (argc > 3) ? std::atoi(argv[3]) : 40;

  std::printf("backend_label=%s detected=%s OPENBLAS_NUM_THREADS=%s\n", label,
    detect_backend(),
    std::getenv("OPENBLAS_NUM_THREADS") ? std::getenv("OPENBLAS_NUM_THREADS")
                                        : "(unset)");

  std::ofstream csv(out);
  csv << "backend,N,n,M,kernel,med_ms,p95_ms,p99_ms,min_ms,max_ms\n";

  auto emit = [&](int N, int n, int M, const char * ker, Stats s) {
    csv << label << ',' << N << ',' << n << ',' << M << ',' << ker << ','
        << s.med << ',' << s.p95 << ',' << s.p99 << ',' << s.mn << ',' << s.mx
        << '\n';
    std::printf("  %s N=%d M=%d med=%.4f p95=%.4f\n", ker, N, M, s.med, s.p95);
  };

  const int Ns[] = {25, 50, 100, 150, 200, 250};
  const int Ms[] = {10, 20, 40, 47, 52, 60, 80};

  for (int N : Ns) {
    const int n = 13 + 3 * N;
    for (int M : Ms) {
      if (M > N + 30) continue;
      std::mt19937 rng(42 + N + 17 * M);
      arma::mat P0 = make_spd(n, rng);
      arma::vec x0 = arma::randn(n) * 0.01;
      auto obs = make_obs(n, M, N, rng);

      arma::mat W, A, S;
      localslam::assemble_visual_W(P0, obs, W);
      localslam::assemble_visual_A(P0, obs, A);
      localslam::assemble_visual_S(W, obs, S);
      arma::mat K = W * arma::inv(S);
      arma::mat Pka = P0 - K * A;

      // Controls: quat norm + full copy
      arma::vec q = arma::normalise(arma::vec({1, 0.01, -0.02, 0.03}));
      for (int w = 0; w < 3; ++w) {
        arma::mat Pc = P0;
        arma::vec xc = x0;
        localslam::structured_visual_batch_correct(xc, Pc, obs);
        volatile double sink = Pc(0, 0) + q(0);
        (void)sink;
      }

      std::vector<double> t_W, t_A, t_S, t_inv, t_K, t_Pka, t_batch, t_hyp,
        t_rescue, t_copy, t_qnorm, t_aux;
      t_W.reserve(reps);
      t_A.reserve(reps);
      t_S.reserve(reps);
      t_inv.reserve(reps);
      t_K.reserve(reps);
      t_Pka.reserve(reps);
      t_batch.reserve(reps);
      t_hyp.reserve(reps);
      t_rescue.reserve(reps);
      t_copy.reserve(reps);
      t_qnorm.reserve(reps);
      t_aux.reserve(reps);

      for (int r = 0; r < reps; ++r) {
        auto t0 = clock_t_::now();
        {
          arma::mat Ww;
          localslam::assemble_visual_W(P0, obs, Ww);
          volatile double s = Ww(0, 0);
          (void)s;
        }
        t_W.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Aa;
          localslam::assemble_visual_A(P0, obs, Aa);
          volatile double s = Aa(0, 0);
          (void)s;
        }
        t_A.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Ww, Ss;
          localslam::assemble_visual_W(P0, obs, Ww);
          localslam::assemble_visual_S(Ww, obs, Ss);
          volatile double s = Ss(0, 0);
          (void)s;
        }
        t_S.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Si = arma::inv(S);
          volatile double s = Si(0, 0);
          (void)s;
        }
        t_inv.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Si = arma::inv(S);
          arma::mat KK = W * Si;
          volatile double s = KK(0, 0);
          (void)s;
        }
        t_K.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Pn = P0 - K * A;
          volatile double s = Pn(0, 0);
          (void)s;
        }
        t_Pka.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::vec x = x0;
          arma::mat P = P0;
          localslam::structured_visual_batch_correct(x, P, obs);
          volatile double s = P(0, 0) + x(0);
          (void)s;
        }
        t_batch.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Ww, KK;
          arma::mat::fixed<2, 2> Si, Ri;
          Ri.eye();
          Ri *= obs[0].r00;
          localslam::single_obs_hyp_gain_block(
            P0, obs[0].Hr, obs[0].has_landmark ? &obs[0].Hm : nullptr,
            obs[0].has_landmark, obs[0].landmark_idx_i, Ri, Ww, Si, KK);
          volatile double s = KK(0, 0) + Si(0, 0);
          (void)s;
        }
        t_hyp.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat::fixed<2, 2> Si, Ri;
          Ri.eye();
          Ri *= 25.0;
          localslam::single_obs_innovation_cov_block(
            P0, obs[0].Hr, obs[0].has_landmark ? &obs[0].Hm : nullptr,
            obs[0].has_landmark, obs[0].landmark_idx_i, Ri, Si);
          volatile double s = Si(0, 0);
          (void)s;
        }
        t_rescue.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::mat Pc = P0;
          volatile double s = Pc(n / 2, n / 2);
          (void)s;
        }
        t_copy.push_back(ms_since(t0));

        t0 = clock_t_::now();
        {
          arma::vec qn = arma::normalise(q);
          volatile double s = qn(0);
          (void)s;
        }
        t_qnorm.push_back(ms_since(t0));

        // Representative small aux correction: 1×n H row, Joseph-free P-K*(H*P)
        t0 = clock_t_::now();
        {
          arma::rowvec H(n, arma::fill::zeros);
          H(2) = 1.0;
          arma::mat HP = H * P0;
          double s_s = arma::as_scalar(HP * H.t()) + 1.0;
          arma::mat KK = P0 * H.t() / s_s;
          arma::mat Pn = P0 - KK * HP;
          volatile double sink = Pn(0, 0);
          (void)sink;
        }
        t_aux.push_back(ms_since(t0));
      }

      emit(N, n, M, "assemble_W", summarize(t_W));
      emit(N, n, M, "assemble_A", summarize(t_A));
      emit(N, n, M, "assemble_S_via_W", summarize(t_S));
      emit(N, n, M, "inv_S", summarize(t_inv));
      emit(N, n, M, "K_from_W_invS", summarize(t_K));
      emit(N, n, M, "P_minus_KA", summarize(t_Pka));
      emit(N, n, M, "structured_batch_B", summarize(t_batch));
      emit(N, n, M, "single_hyp_block", summarize(t_hyp));
      emit(N, n, M, "rescue_Si", summarize(t_rescue));
      emit(N, n, M, "cov_copy", summarize(t_copy));
      emit(N, n, M, "quat_norm", summarize(t_qnorm));
      emit(N, n, M, "aux_1row_correct", summarize(t_aux));
      (void)Pka;
    }
  }
  return 0;
}
