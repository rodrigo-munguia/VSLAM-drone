/**
 * LSLAM-PERF-I1a — block-wise 1-Point RANSAC hypothesis gain vs dense reference.
 */

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>
#include <armadillo>
#include <opencv2/core.hpp>

#include "ekf_types.hpp"
#include "ekf_Jacobians.hpp"
#include "ekf_quat_visual.hpp"
#include "ekf_visual_hyp_block.hpp"
#include "parameters.hpp"
#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Vision/vision.hpp"

void FeatPrediction(
  arma::vec & x, std::vector<FEAT> & FeatsDATA, std::vector<FEAT> & AnchorsDATA,
  int type, int idx, CAM & camera_parameters, parameters & par,
  arma::mat & Rr2c, arma::vec::fixed<3> & t_c2r,
  arma::vec::fixed<2> & hi, arma::vec::fixed<2> & zi,
  arma::mat::fixed<2, 2> & Ri, arma::mat & Hi, bool use_quaternion);

void FeatPrediction_blocks(
  arma::vec & x, std::vector<FEAT> & FeatsDATA, std::vector<FEAT> & AnchorsDATA,
  int type, int idx, CAM & camera_parameters, parameters & par,
  arma::mat & Rr2c, arma::vec::fixed<3> & t_c2r,
  arma::vec::fixed<2> & hi, arma::vec::fixed<2> & zi, arma::mat::fixed<2, 2> & Ri,
  arma::mat::fixed<2, 13> & duv_dx, arma::mat::fixed<2, 3> & duv_dy,
  bool & has_landmark, int & landmark_idx_i, bool use_quaternion);

arma::vec::fixed<2> FeatPrediction_only_hi(
  arma::vec & xi, std::vector<FEAT> & FeatsDATA, std::vector<FEAT> & AnchorsDATA,
  int type, int idx, CAM & camera_parameters, parameters & par,
  arma::mat & Rc2r, arma::vec::fixed<3> & t_c2r, bool use_quaternion);

namespace {

constexpr double kAbsTol = 5e-9;
constexpr double kRelTol = 1e-10;
constexpr double kStateTol = 1e-8;

arma::mat make_correlated_spd(int n, std::mt19937 & rng, bool quat_null)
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
  // Nontrivial vehicle–landmark and landmark–landmark correlations already present.
  if (quat_null && n >= 13) {
    arma::vec q = arma::normalise(arma::vec({0.98, 0.1, -0.05, 0.12}));
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < n; ++j) {
        P(i, j) -= q(i) * arma::as_scalar(q.t() * P(arma::span(0, 3), arma::span(j, j)));
      }
    }
    for (int j = 0; j < n; ++j) {
      for (int i = 0; i < 4; ++i) {
        P(j, i) = P(i, j);
      }
    }
    P = 0.5 * (P + P.t());
    P.diag() += 1e-6;
  }
  return P;
}

parameters make_par(bool quat, bool att_coupling)
{
  parameters par{};
  par.Attitude_representation = quat ? "quaternion" : "euler";
  par.Visual_update_attitude_update = att_coupling;
  par.Sigma_cam_uv = 5.0;
  par.Sigma_cam_uv_anchors = 8.0;
  return par;
}

void make_cam(CAM & cam, arma::mat::fixed<3, 3> & Rr2c, arma::vec::fixed<3> & t_c2r,
  double * distortions)
{
  cam.cc[0] = 320.0;
  cam.cc[1] = 240.0;
  cam.fc[0] = 400.0;
  cam.fc[1] = 400.0;
  cam.alpha_c = 0.0;
  cam.distortions = distortions;
  t_c2r = {0.05, 0.0, 0.02};
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(0.0, 0.0, 1.5707963267948966, Ra2b);
  Rr2c = arma::mat(Ra2b, 3, 3);
}

arma::vec make_robot_state(bool quat)
{
  arma::vec x(13, arma::fill::zeros);
  if (quat) {
    arma::vec q = arma::normalise(arma::vec({0.97, 0.1, -0.08, 0.15}));
    x(0) = q(0);
    x(1) = q(1);
    x(2) = q(2);
    x(3) = q(3);
  } else {
    x(1) = 0.05;
    x(2) = -0.03;
    x(3) = 0.2;
  }
  x(7) = 1.0;
  x(8) = -0.5;
  x(9) = 10.0;
  x(10) = 5.0;
  x(11) = 0.2;
  x(12) = 0.0;
  return x;
}

arma::vec::fixed<3> landmark_from_uv(
  const arma::vec & x, bool quat, double depth, double u, double v,
  CAM & cam, const arma::mat::fixed<3, 3> & Rr2c, const arma::vec::fixed<3> & t_c2r)
{
  arma::mat::fixed<3, 3> Rn2r;
  if (quat) {
    arma::vec x_att = x;
    if (!localslam::rn2r_from_quaternion_state(x_att, Rn2r)) {
      Rn2r.eye();
    }
  } else {
    double Ra2b[9];
    Euler_to_Ra2b_colum_major(x(1), x(2), x(3), Ra2b);
    Rn2r = arma::mat(Ra2b, 3, 3);
  }
  arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat::fixed<3, 3> Rc2r = Rr2c.t();
  arma::mat Rc2n = Rr2n * Rc2r;
  arma::mat::fixed<3, 2> dhc;
  cv::Point2d uvd(u, v);
  arma::vec::fixed<3> hc = Inverse_projection_model(uvd, 1, false, cam, dhc);
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  return arma::vec::fixed<3>(x.subvec(7, 9) + Rr2n * t_c2r + depth * m);
}

struct MapFixture {
  arma::vec x;
  arma::mat P;
  std::vector<FEAT> feats;
  std::vector<FEAT> anchors;
  CAM cam;
  arma::mat::fixed<3, 3> Rr2c;
  arma::vec::fixed<3> t_c2r;
  double distortions[5]{};
  parameters par;
  bool use_q{false};
};

MapFixture make_map(
  int N_lm, int n_matched, int n_anchors_matched, bool quat, bool att_coupling,
  unsigned seed)
{
  MapFixture f;
  f.use_q = quat;
  f.par = make_par(quat, att_coupling);
  make_cam(f.cam, f.Rr2c, f.t_c2r, f.distortions);
  f.x = make_robot_state(quat);
  const int n = 13 + 3 * N_lm;
  std::mt19937 rng(seed);
  f.P = make_correlated_spd(n, rng, quat);

  f.x.resize(n);
  for (int i = 0; i < N_lm; ++i) {
    const double u = f.cam.cc[0] + ((i % 7) - 3) * 25.0;
    const double v = f.cam.cc[1] + ((i % 5) - 2) * 20.0;
    const double depth = 8.0 + 0.3 * (i % 11);
    arma::vec::fixed<3> p =
      landmark_from_uv(f.x, quat, depth, u, v, f.cam, f.Rr2c, f.t_c2r);
    const int li = 13 + 3 * i;
    f.x(li) = p(0);
    f.x(li + 1) = p(1);
    f.x(li + 2) = p(2);

    FEAT feat{};
    feat.idx_i_state = li;
    feat.idx_f_state = li + 2;
    feat.PredictedPoint = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
    feat.MatchedPoint =
      cv::Point2f(static_cast<float>(u + ((i % 3) - 1) * 0.4),
                  static_cast<float>(v + ((i % 2) * 0.3)));
    feat.matched = (i < n_matched);
    feat.predicted = true;
    f.feats.push_back(feat);
  }

  for (int a = 0; a < std::max(2, n_anchors_matched); ++a) {
    FEAT anc{};
    const double u = f.cam.cc[0] + (a - 1) * 40.0;
    const double v = f.cam.cc[1] + 30.0;
    anc.AnchorState =
      landmark_from_uv(f.x, quat, 12.0, u, v, f.cam, f.Rr2c, f.t_c2r);
    anc.PredictedPoint = cv::Point2f(static_cast<float>(u), static_cast<float>(v));
    anc.MatchedPoint =
      cv::Point2f(static_cast<float>(u + 0.2), static_cast<float>(v - 0.1));
    anc.matched = (a < n_anchors_matched);
    f.anchors.push_back(anc);
  }
  return f;
}

void densify_Hi(
  const arma::mat::fixed<2, 13> & Hr, const arma::mat::fixed<2, 3> * Hm,
  bool has_landmark, int landmark_idx_i, int n, arma::mat & Hi)
{
  Hi.zeros(2, n);
  Hi(arma::span(0, 1), arma::span(0, 12)) = Hr;
  if (has_landmark && Hm != nullptr) {
    Hi(arma::span(0, 1), arma::span(landmark_idx_i, landmark_idx_i + 2)) = *Hm;
  }
}

struct ErrStats {
  double max_W{0}, max_S{0}, max_K{0}, max_x{0};
};

ErrStats compare_hyp_kernel(
  const arma::mat & P, const arma::mat::fixed<2, 13> & Hr,
  const arma::mat::fixed<2, 3> * Hm, bool has_landmark, int landmark_idx_i,
  const arma::mat::fixed<2, 2> & Ri, const arma::vec & x,
  const arma::vec::fixed<2> & inov)
{
  arma::mat W, K_b, H_P, K_d, Hi;
  arma::mat::fixed<2, 2> Si_b, Si_d;
  densify_Hi(Hr, Hm, has_landmark, landmark_idx_i, static_cast<int>(P.n_rows), Hi);
  localslam::single_obs_hyp_gain_block(
    P, Hr, Hm, has_landmark, landmark_idx_i, Ri, W, Si_b, K_b);
  localslam::single_obs_hyp_gain_dense(P, Hi, Ri, H_P, Si_d, K_d);

  const arma::mat W_ref = P * Hi.t();
  ErrStats e;
  e.max_W = arma::abs(W - W_ref).max();
  e.max_S = arma::abs(Si_b - Si_d).max();
  e.max_K = arma::abs(K_b - K_d).max();
  const arma::vec xb = x + K_b * inov;
  const arma::vec xd = x + K_d * inov;
  e.max_x = arma::abs(xb - xd).max();
  return e;
}

}  // namespace

TEST(PerfI1aHypBlock, FeatureKernelMatchesDenseAcrossLayouts)
{
  ErrStats worst;
  for (bool quat : {false, true}) {
    for (bool att : {false, true}) {
      for (int N : {5, 25, 100, 150}) {
        auto f = make_map(N, std::min(N, 40), 1, quat, att, 1000 + N + (quat ? 7 : 0));
        for (int li_sel : {0, N / 2, N - 1}) {
          if (li_sel < 0 || li_sel >= N) continue;
          arma::vec::fixed<2> hi, zi;
          arma::mat::fixed<2, 2> Ri;
          arma::mat::fixed<2, 13> Hr;
          arma::mat::fixed<2, 3> Hm;
          bool has_lm = false;
          int idx_i = -1;
          FeatPrediction_blocks(
            f.x, f.feats, f.anchors, 0, li_sel, f.cam, f.par, f.Rr2c, f.t_c2r,
            hi, zi, Ri, Hr, Hm, has_lm, idx_i, f.use_q);
          ASSERT_TRUE(has_lm);
          ASSERT_EQ(idx_i, f.feats[li_sel].idx_i_state);
          const arma::vec::fixed<2> inov = zi - hi;
          ErrStats e =
            compare_hyp_kernel(f.P, Hr, &Hm, true, idx_i, Ri, f.x, inov);
          worst.max_W = std::max(worst.max_W, e.max_W);
          worst.max_S = std::max(worst.max_S, e.max_S);
          worst.max_K = std::max(worst.max_K, e.max_K);
          worst.max_x = std::max(worst.max_x, e.max_x);
          EXPECT_LT(e.max_W, kAbsTol);
          EXPECT_LT(e.max_S, kAbsTol);
          EXPECT_LT(e.max_K, kAbsTol);
          EXPECT_LT(e.max_x, kStateTol);
        }
      }
    }
  }
  EXPECT_LT(worst.max_W, kAbsTol);
  EXPECT_LT(worst.max_K, kAbsTol);
}

TEST(PerfI1aHypBlock, AnchorRobotOnlyKernelMatchesDense)
{
  for (bool quat : {false, true}) {
    auto f = make_map(40, 10, 3, quat, true, 42);
    arma::vec::fixed<2> hi, zi;
    arma::mat::fixed<2, 2> Ri;
    arma::mat::fixed<2, 13> Hr;
    arma::mat::fixed<2, 3> Hm;
    bool has_lm = true;
    int idx_i = 0;
    FeatPrediction_blocks(
      f.x, f.feats, f.anchors, 1, 1, f.cam, f.par, f.Rr2c, f.t_c2r,
      hi, zi, Ri, Hr, Hm, has_lm, idx_i, f.use_q);
    ASSERT_FALSE(has_lm);
    ErrStats e =
      compare_hyp_kernel(f.P, Hr, nullptr, false, -1, Ri, f.x, zi - hi);
    EXPECT_LT(e.max_W, kAbsTol);
    EXPECT_LT(e.max_S, kAbsTol);
    EXPECT_LT(e.max_K, kAbsTol);
    EXPECT_LT(e.max_x, kStateTol);
  }
}

TEST(PerfI1aHypBlock, PriorStateAndCovarianceUnchanged)
{
  auto f = make_map(50, 20, 2, true, true, 99);
  const arma::vec x0 = f.x;
  const arma::mat P0 = f.P;
  arma::vec::fixed<2> hi, zi;
  arma::mat::fixed<2, 2> Ri;
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_lm = false;
  int idx_i = -1;
  FeatPrediction_blocks(
    f.x, f.feats, f.anchors, 0, 3, f.cam, f.par, f.Rr2c, f.t_c2r,
    hi, zi, Ri, Hr, Hm, has_lm, idx_i, true);
  arma::mat W, K;
  arma::mat::fixed<2, 2> Si;
  localslam::single_obs_hyp_gain_block(
    f.P, Hr, &Hm, true, idx_i, Ri, W, Si, K);
  arma::vec xi = f.x + K * (zi - hi);
  (void)xi;
  EXPECT_EQ(arma::norm(f.x - x0, 2), 0.0);
  EXPECT_EQ(arma::norm(f.P - P0, "fro"), 0.0);
}

TEST(PerfI1aHypBlock, NegativeControlWrongLandmarkIndexDetected)
{
  auto f = make_map(30, 10, 1, false, true, 11);
  arma::vec::fixed<2> hi, zi;
  arma::mat::fixed<2, 2> Ri;
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_lm = false;
  int idx_i = -1;
  FeatPrediction_blocks(
    f.x, f.feats, f.anchors, 0, 5, f.cam, f.par, f.Rr2c, f.t_c2r,
    hi, zi, Ri, Hr, Hm, has_lm, idx_i, false);
  arma::mat W_ok, K_ok, W_bad, K_bad, Hi, H_P;
  arma::mat::fixed<2, 2> Si_ok, Si_bad, Si_d;
  densify_Hi(Hr, &Hm, true, idx_i, static_cast<int>(f.P.n_rows), Hi);
  localslam::single_obs_hyp_gain_dense(f.P, Hi, Ri, H_P, Si_d, K_ok);
  localslam::single_obs_hyp_gain_block(
    f.P, Hr, &Hm, true, idx_i, Ri, W_ok, Si_ok, K_ok);
  // Wrong landmark block (shift by one landmark).
  const int wrong = idx_i + 3;
  localslam::single_obs_hyp_gain_block(
    f.P, Hr, &Hm, true, wrong, Ri, W_bad, Si_bad, K_bad);
  EXPECT_GT(arma::abs(K_ok - K_bad).max(), 1e-6);
}

TEST(PerfI1aHypBlock, NegativeControlOmitLandmarkCorrelationsDetected)
{
  auto f = make_map(40, 15, 1, true, true, 13);
  arma::vec::fixed<2> hi, zi;
  arma::mat::fixed<2, 2> Ri;
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_lm = false;
  int idx_i = -1;
  FeatPrediction_blocks(
    f.x, f.feats, f.anchors, 0, 8, f.cam, f.par, f.Rr2c, f.t_c2r,
    hi, zi, Ri, Hr, Hm, has_lm, idx_i, true);
  arma::mat W_full, K_full, W_omit, K_omit;
  arma::mat::fixed<2, 2> Si_full, Si_omit;
  localslam::single_obs_hyp_gain_block(
    f.P, Hr, &Hm, true, idx_i, Ri, W_full, Si_full, K_full);
  // Robot-only (omit landmark correlations) must differ.
  localslam::single_obs_hyp_gain_block(
    f.P, Hr, nullptr, false, -1, Ri, W_omit, Si_omit, K_omit);
  EXPECT_GT(arma::abs(K_full - K_omit).max(), 1e-6);
}

TEST(PerfI1aHypBlock, OppositeQuaternionRepresentation)
{
  auto f = make_map(20, 10, 1, true, true, 21);
  f.x.subvec(0, 3) *= -1.0;  // equivalent attitude
  arma::vec::fixed<2> hi, zi;
  arma::mat::fixed<2, 2> Ri;
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_lm = false;
  int idx_i = -1;
  FeatPrediction_blocks(
    f.x, f.feats, f.anchors, 0, 2, f.cam, f.par, f.Rr2c, f.t_c2r,
    hi, zi, Ri, Hr, Hm, has_lm, idx_i, true);
  ErrStats e = compare_hyp_kernel(f.P, Hr, &Hm, true, idx_i, Ri, f.x, zi - hi);
  EXPECT_LT(e.max_K, kAbsTol);
  EXPECT_LT(e.max_x, kStateTol);
}

TEST(PerfI1aHypBlock, AnisotropicMeasurementNoise)
{
  auto f = make_map(35, 12, 1, false, false, 33);
  arma::vec::fixed<2> hi, zi;
  arma::mat::fixed<2, 2> Ri;
  arma::mat::fixed<2, 13> Hr;
  arma::mat::fixed<2, 3> Hm;
  bool has_lm = false;
  int idx_i = -1;
  FeatPrediction_blocks(
    f.x, f.feats, f.anchors, 0, 4, f.cam, f.par, f.Rr2c, f.t_c2r,
    hi, zi, Ri, Hr, Hm, has_lm, idx_i, false);
  Ri(0, 0) = 25.0;
  Ri(1, 1) = 4.0;
  Ri(0, 1) = Ri(1, 0) = 0.5;
  ErrStats e = compare_hyp_kernel(f.P, Hr, &Hm, true, idx_i, Ri, f.x, zi - hi);
  EXPECT_LT(e.max_S, kAbsTol);
  EXPECT_LT(e.max_K, kAbsTol);
}

TEST(PerfI1aRansacDecision, FixedHypothesisSequenceInlierParity)
{
  // Deterministic hypothesis sequence: same (type,idx) list for dense vs block.
  auto f = make_map(60, 25, 3, true, true, 77);
  arma::mat::fixed<3, 3> Rc2r = f.Rr2c.t();
  const double thr_f = f.par.Sigma_cam_uv / 1.2;
  const double thr_a = f.par.Sigma_cam_uv_anchors / 1.2;

  std::vector<std::pair<int, int>> hyps;  // (type, idx)
  for (int i = 0; i < static_cast<int>(f.feats.size()); ++i) {
    if (f.feats[i].matched) hyps.push_back({0, i});
  }
  for (int i = 0; i < static_cast<int>(f.anchors.size()); ++i) {
    if (f.anchors[i].matched) hyps.push_back({1, i});
  }
  ASSERT_GE(hyps.size(), 5u);
  // Take a fixed subset including first/mid/last and an anchor.
  std::vector<std::pair<int, int>> seq = {
    hyps.front(), hyps[hyps.size() / 2], hyps.back(), hyps[1], hyps[hyps.size() - 2]};

  auto classify = [&](const arma::vec & xi) {
    std::vector<int> zf, za;
    int support = 0;
    int n_m = 0;
    for (int i = 0; i < static_cast<int>(f.feats.size()); ++i) {
      if (!f.feats[i].matched) continue;
      ++n_m;
      arma::vec::fixed<2> hip =
        FeatPrediction_only_hi(
          const_cast<arma::vec &>(xi), f.feats, f.anchors, 0, i, f.cam, f.par, Rc2r,
          f.t_c2r, true);
      arma::vec::fixed<2> zi;
      zi(0) = f.feats[i].MatchedPoint.x;
      zi(1) = f.feats[i].MatchedPoint.y;
      const double inov = std::sqrt(arma::dot(zi - hip, zi - hip));
      if (inov < thr_f) {
        ++support;
        zf.push_back(i);
      }
    }
    for (int i = 0; i < static_cast<int>(f.anchors.size()); ++i) {
      if (!f.anchors[i].matched) continue;
      ++n_m;
      arma::vec::fixed<2> hip =
        FeatPrediction_only_hi(
          const_cast<arma::vec &>(xi), f.feats, f.anchors, 1, i, f.cam, f.par, Rc2r,
          f.t_c2r, true);
      arma::vec::fixed<2> zi;
      zi(0) = f.anchors[i].MatchedPoint.x;
      zi(1) = f.anchors[i].MatchedPoint.y;
      const double inov = std::sqrt(arma::dot(zi - hip, zi - hip));
      if (inov < thr_a) {
        ++support;
        za.push_back(i);
      }
    }
    return std::make_tuple(support, zf, za, n_m);
  };

  int best_b = -1, best_d = -1;
  std::vector<int> zf_b, za_b, zf_d, za_d;
  double max_x_diff = 0.0;
  for (const auto & h : seq) {
    arma::vec::fixed<2> hi, zi;
    arma::mat::fixed<2, 2> Ri;
    arma::mat::fixed<2, 13> Hr;
    arma::mat::fixed<2, 3> Hm;
    bool has_lm = false;
    int idx_i = -1;
    FeatPrediction_blocks(
      f.x, f.feats, f.anchors, h.first, h.second, f.cam, f.par, f.Rr2c, f.t_c2r,
      hi, zi, Ri, Hr, Hm, has_lm, idx_i, true);

    arma::mat W, Kb, Hi, H_P, Kd;
    arma::mat::fixed<2, 2> Sib, Sid;
    localslam::single_obs_hyp_gain_block(
      f.P, Hr, has_lm ? &Hm : nullptr, has_lm, idx_i, Ri, W, Sib, Kb);
    densify_Hi(Hr, has_lm ? &Hm : nullptr, has_lm, idx_i, static_cast<int>(f.P.n_rows), Hi);
    localslam::single_obs_hyp_gain_dense(f.P, Hi, Ri, H_P, Sid, Kd);

    const arma::vec xb = f.x + Kb * (zi - hi);
    const arma::vec xd = f.x + Kd * (zi - hi);
    max_x_diff = std::max(max_x_diff, arma::abs(xb - xd).max());

    auto [sb, zfb, zab, nb] = classify(xb);
    auto [sd, zfd, zad, nd] = classify(xd);
    EXPECT_EQ(sb, sd);
    EXPECT_EQ(zfb, zfd);
    EXPECT_EQ(zab, zad);
    EXPECT_EQ(nb, nd);
    if (sb > best_b) {
      best_b = sb;
      zf_b = zfb;
      za_b = zab;
    }
    if (sd > best_d) {
      best_d = sd;
      zf_d = zfd;
      za_d = zad;
    }
  }
  EXPECT_EQ(best_b, best_d);
  EXPECT_EQ(zf_b, zf_d);
  EXPECT_EQ(za_b, za_d);
  EXPECT_LT(max_x_diff, kStateTol);
}

TEST(PerfI1aHypBlock, FeatPredictionDenseMatchesBlocks)
{
  auto f = make_map(15, 8, 2, true, true, 55);
  for (int type : {0, 1}) {
    const int idx = 0;
    arma::vec::fixed<2> hi_b, zi_b, hi_d, zi_d;
    arma::mat::fixed<2, 2> Ri_b, Ri_d;
    arma::mat::fixed<2, 13> Hr;
    arma::mat::fixed<2, 3> Hm;
    bool has_lm = false;
    int idx_i = -1;
    arma::mat Hi;
    FeatPrediction_blocks(
      f.x, f.feats, f.anchors, type, idx, f.cam, f.par, f.Rr2c, f.t_c2r,
      hi_b, zi_b, Ri_b, Hr, Hm, has_lm, idx_i, true);
    FeatPrediction(
      f.x, f.feats, f.anchors, type, idx, f.cam, f.par, f.Rr2c, f.t_c2r,
      hi_d, zi_d, Ri_d, Hi, true);
    EXPECT_NEAR(hi_b(0), hi_d(0), 1e-15);
    EXPECT_NEAR(hi_b(1), hi_d(1), 1e-15);
    EXPECT_TRUE(arma::approx_equal(Ri_b, Ri_d, "absdiff", 1e-15));
    EXPECT_TRUE(arma::approx_equal(Hi(arma::span(0, 1), arma::span(0, 12)), Hr, "absdiff", 0.0));
    if (has_lm) {
      EXPECT_TRUE(arma::approx_equal(
        Hi(arma::span(0, 1), arma::span(idx_i, idx_i + 2)), Hm, "absdiff", 0.0));
    }
  }
}
