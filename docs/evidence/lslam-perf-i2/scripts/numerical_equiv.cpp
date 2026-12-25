// LSLAM-PERF-I2: numerical equivalence between netlib and OpenBLAS results
// for identical V2 structured kernels (run twice; compare CSVs externally or
// dump reference vs current).
// Usage:
//   numerical_equiv dump.csv   # dump fixtures under current backend
#include <armadillo>
#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "ekf_visual_batch_block.hpp"
#include "ekf_visual_hyp_block.hpp"

static arma::mat make_spd(int n, std::mt19937 & rng)
{
  std::normal_distribution<double> N(0.0, 1.0);
  arma::mat A(n, n, arma::fill::zeros);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j <= i; ++j) A(i, j) = N(rng);
  arma::mat P = A * A.t();
  P.diag() += 1e-2;
  // mild asymmetry remnant then re-symmetrize (production tolerates tiny asym)
  P(0, 5) += 1e-9;
  return 0.5 * (P + P.t());
}

static std::vector<localslam::VisualObsBlock> make_obs(
  int M, int N_lm, std::mt19937 & rng, bool anisotropic)
{
  std::normal_distribution<double> N(0.0, 0.01);
  std::vector<localslam::VisualObsBlock> obs(M);
  for (int m = 0; m < M; ++m) {
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 13; ++c) obs[m].Hr(r, c) = N(rng);
    if (m % 5 == 0) {
      obs[m].has_landmark = false;
      obs[m].r00 = anisotropic ? 81.0 : 64.0;
      obs[m].r11 = anisotropic ? 36.0 : 64.0;
    } else {
      obs[m].has_landmark = true;
      obs[m].landmark_idx_i = 13 + 3 * ((m * 3) % N_lm);
      for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c) obs[m].Hm(r, c) = N(rng);
      obs[m].r00 = anisotropic ? 16.0 : 25.0;
      obs[m].r11 = anisotropic ? 49.0 : 25.0;
    }
    obs[m].inov = {0.12 * (m % 3 - 1), -0.07 * (m % 2)};
  }
  return obs;
}

static void dump_mat(std::ofstream & f, const char * name, const arma::mat & M)
{
  f << name << ',' << M.n_rows << ',' << M.n_cols;
  for (arma::uword i = 0; i < M.n_elem; ++i) f << ',' << M(i);
  f << '\n';
}

static void dump_vec(std::ofstream & f, const char * name, const arma::vec & v)
{
  f << name << ',' << v.n_elem << ",1";
  for (arma::uword i = 0; i < v.n_elem; ++i) f << ',' << v(i);
  f << '\n';
}

int main(int argc, char ** argv)
{
  const char * out = (argc > 1) ? argv[1] : "/tmp/i2_equiv_dump.csv";
  std::ofstream f(out);
  f << "name,rows,cols,data...\n";

  struct Case {
    const char * tag;
    int N;
    int M;
    bool anisotropic;
  };
  const Case cases[] = {
    {"small_iso", 25, 10, false},
    {"prod_quad", 100, 47, true},
    {"prod_fw", 100, 52, true},
    {"large", 200, 80, true},
    {"anchor_heavy", 50, 20, false},
  };

  for (const auto & c : cases) {
    const int n = 13 + 3 * c.N;
    std::mt19937 rng(12345 + c.N * 100 + c.M);
    arma::mat P0 = make_spd(n, rng);
    // Strong cross-correlation between robot and first landmarks
    P0(0, 13) += 0.05;
    P0(13, 0) += 0.05;
    P0 = 0.5 * (P0 + P0.t());
    arma::vec x0 = arma::randn(n) * 0.01;
    x0(0) = 0.95;
    x0(1) = 0.1;
    x0(2) = -0.05;
    x0(3) = 0.02;
    x0.rows(0, 3) = arma::normalise(x0.rows(0, 3));
    auto obs = make_obs(c.M, c.N, rng, c.anisotropic);

    arma::mat W, A, S;
    localslam::assemble_visual_W(P0, obs, W);
    localslam::assemble_visual_A(P0, obs, A);
    localslam::assemble_visual_S(W, obs, S);
    arma::mat Si = arma::inv(S);
    arma::mat K = W * Si;
    arma::vec x = x0;
    arma::mat P = P0;
    localslam::structured_visual_batch_correct(x, P, obs);

    arma::mat H, HP, Sd, Kd;
    localslam::dense_visual_batch_products(P0, obs, H, HP, Sd, Kd);

    std::string prefix = std::string(c.tag) + "_";
    dump_mat(f, (prefix + "W").c_str(), W);
    dump_mat(f, (prefix + "A").c_str(), A);
    dump_mat(f, (prefix + "S").c_str(), S);
    dump_mat(f, (prefix + "Si").c_str(), Si);
    dump_mat(f, (prefix + "K").c_str(), K);
    dump_vec(f, (prefix + "x").c_str(), x);
    dump_mat(f, (prefix + "P").c_str(), P);
    dump_mat(f, (prefix + "Sd").c_str(), Sd);
    dump_mat(f, (prefix + "Kd").c_str(), Kd);

    // Hyp single-obs
    arma::mat Wh, Kh;
    arma::mat::fixed<2, 2> Sih, Ri;
    Ri.zeros();
    Ri(0, 0) = obs[0].r00;
    Ri(1, 1) = obs[0].r11;
    localslam::single_obs_hyp_gain_block(
      P0, obs[0].Hr, obs[0].has_landmark ? &obs[0].Hm : nullptr,
      obs[0].has_landmark, obs[0].landmark_idx_i, Ri, Wh, Sih, Kh);
    dump_mat(f, (prefix + "Wh").c_str(), Wh);
    dump_mat(f, (prefix + "Kh").c_str(), Kh);
    dump_mat(f, (prefix + "Sih").c_str(), arma::mat(Sih));

    arma::mat::fixed<2, 2> Si_r;
    localslam::single_obs_innovation_cov_block(
      P0, obs[0].Hr, obs[0].has_landmark ? &obs[0].Hm : nullptr,
      obs[0].has_landmark, obs[0].landmark_idx_i, Ri, Si_r);
    dump_mat(f, (prefix + "Si_rescue").c_str(), arma::mat(Si_r));

    // Quaternion normalize control
    arma::vec qn = arma::normalise(x0.rows(0, 3));
    dump_vec(f, (prefix + "qnorm").c_str(), qn);

    std::printf("dumped %s n=%d M=%d\n", c.tag, n, c.M);
  }
  return 0;
}
