/**
 * NAM-A3.8 — joint visual EKF: dense-ref validation, MappingOnly, compute vs sequential.
 */

#include "camera_model.hpp"
#include "joint_visual_correction.hpp"
#include "navigation_filter.hpp"
#include "navigation_filter_test_support.hpp"
#include "quaternion_math.hpp"
#include "visual_correction.hpp"
#include "visual_frame_correction.hpp"
#include "visual_measurements.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

using nam::CameraModelConfig;
using nam::JointVisualObservationBlock;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::LandmarkProjection;
using nam::MeasurementUpdateStatus;
using nam::NavigationFilter;
using nam::NavigationState;
using nam::ProjectionStatus;
using nam::VisualFrameCorrectionStatus;
using nam::VisualFrameObservations;
using nam::VisualObservation;
using nam::VisualObservationEligibility;
using nam::VisualUpdateMode;
using nam::kNavStateDim;
using nam::make_default_slam_payload_camera_model;
using nam::project_landmark;
using nam::quat_identity;

#ifndef NAM_A38_ARTIFACTS_DIR
#define NAM_A38_ARTIFACTS_DIR \
  "/home/rmung/DEV/projects/EKF-MonoSLAM-Range-To-Base/docs/nam-a3-8/artifacts"
#endif

namespace
{

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

NavigationState pose_at(double x = 0, double y = 0, double z = 10)
{
  NavigationState s;
  s.set_quaternion(quat_identity());
  s.set_position_world(v3(x, y, z));
  return s;
}

NavigationFilter make_filter(
  int mode, int N, double lm_var = 0.1, bool inject_cross = true)
{
  nam::VisualCorrectionConfig vc;
  vc.Visual_update_mode = mode;
  NavigationFilter f(
    nam::MotionModelConfig{}, nam::AccelerationNoiseConfig{},
    static_cast<std::size_t>(std::max(N, 1)), vc);
  EXPECT_TRUE(
    f.initialize(pose_at(), arma::eye(kNavStateDim, kNavStateDim) * 0.02));
  for (int i = 0; i < N; ++i) {
    const double ang = 2.0 * M_PI * i / std::max(1, N);
    const arma::vec::fixed<3> m =
      v3(1.5 * std::cos(ang), 1.0 * std::sin(ang), 2.0 + 0.01 * i);
    const arma::uword D = f.augmented_state().n_elem;
    EXPECT_EQ(
      f.augment_landmark(
         static_cast<LandmarkId>(1000 + i), m, arma::zeros(D, 3),
         arma::eye(3, 3) * lm_var)
        .status,
      LandmarkAugmentStatus::Accepted);
  }
  // Inject mild cross terms once (PSD-validated). Skip in hot timing loops.
  if (inject_cross && f.landmark_count() >= 2) {
    arma::vec x = f.augmented_state();
    arma::mat P = f.augmented_covariance();
    const arma::uword D = P.n_rows;
    P.submat(7, 13, 9, 15) += 0.002 * arma::eye(3, 3);
    P.submat(13, 7, 15, 9) = P.submat(7, 13, 9, 15).t();
    if (D >= 19) {
      P.submat(13, 16, 15, 18) += 0.001 * arma::eye(3, 3);
      P.submat(16, 13, 18, 15) = P.submat(13, 16, 15, 18).t();
    }
    P = 0.5 * (P + P.t());
    (void)nam::NavigationFilterTestSupport::assign_validated_synthetic_estimate(
      f, std::move(x), std::move(P), f.landmark_slots());
  }
  return f;
}

// LocalSLAM-equivalent dense batch kernel (WO-validation style):
//   H dense, S = H P Hᵀ + R, K = P Hᵀ inv(S), P -= K (H P), x += K r
// Standalone harness — does not modify LocalSLAM production source.
void localslam_style_dense_batch_update(
  arma::vec & x,
  arma::mat & P,
  const std::vector<JointVisualObservationBlock> & blocks)
{
  const arma::uword D = P.n_rows;
  const arma::uword M = static_cast<arma::uword>(blocks.size());
  const arma::uword k = 2 * M;
  arma::mat H(k, D, arma::fill::zeros);
  arma::vec z(k), h(k);
  arma::mat R(k, k, arma::fill::zeros);
  for (arma::uword i = 0; i < M; ++i) {
    const auto & b = blocks[i];
    H.submat(2 * i, 0, 2 * i + 1, 12) = b.H_R;
    H.submat(
      2 * i, b.state_index0, 2 * i + 1, b.state_index0 + 2) = b.H_m;
    z.subvec(2 * i, 2 * i + 1) = b.z;
    h.subvec(2 * i, 2 * i + 1) = b.h;
    R(2 * i, 2 * i) = b.R_uv(0, 0);
    R(2 * i + 1, 2 * i + 1) = b.R_uv(1, 1);
  }
  const arma::mat H_P = H * P;
  const arma::mat S = H_P * H.t() + R;
  const arma::mat K = P * H.t() * arma::inv(S);
  P = P - K * H_P;
  x = x + K * (z - h);
}

VisualFrameObservations make_frame_obs(
  const NavigationFilter & f, const CameraModelConfig & cam, int M)
{
  VisualFrameObservations frame;
  frame.acquisition_stamp = 1;
  frame.frame_sequence = 1;
  const auto & slots = f.landmark_slots();
  const int n = static_cast<int>(slots.size());
  M = std::min(M, n);
  for (int i = 0; i < M; ++i) {
    const LandmarkId id = slots[static_cast<std::size_t>(i)].id;
    LandmarkProjection proj;
    EXPECT_TRUE(project_landmark(f.state(), *f.landmark_position(id), cam, proj));
    if (proj.status != ProjectionStatus::ValidInsideImage) {
      continue;
    }
    VisualObservation o;
    o.landmark_id = id;
    o.u = proj.pixel(0) + 0.8;
    o.v = proj.pixel(1) - 0.5;
    o.eligibility = VisualObservationEligibility::Eligible;
    frame.observations.push_back(o);
  }
  return frame;
}

double median(std::vector<double> v)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

double p95(std::vector<double> v)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(0.95 * (v.size() - 1))];
}

}  // namespace

TEST(NamA38Joint, SingleObservationMatchesSequential)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  NavigationFilter joint = make_filter(0, 5);
  NavigationFilter seq = make_filter(0, 5);
  auto frame = make_frame_obs(joint, cam, 1);
  ASSERT_FALSE(frame.observations.empty());

  VisualFrameObservations f1 = frame;
  VisualFrameObservations f2 = frame;
  auto r1 = nam::apply_visual_frame_corrections(joint, f1, cam);
  ASSERT_EQ(r1.status, VisualFrameCorrectionStatus::Applied);

  nam::admit_visual_frame_observations(f2, seq, &cam);
  for (const auto & o : f2.observations) {
    ASSERT_EQ(
      seq.update_landmark_observation(
           o.landmark_id, arma::vec::fixed<2>({o.u, o.v}), cam)
        .status,
      MeasurementUpdateStatus::Accepted);
  }
  EXPECT_LT(arma::norm(joint.augmented_state() - seq.augmented_state()), 1e-9);
  EXPECT_LT(
    arma::abs(joint.augmented_covariance() - seq.augmented_covariance()).max(),
    1e-9);
}

TEST(NamA38Joint, MappingOnlyDenseJosephAgreement)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  for (int N : {1, 25, 50}) {
    for (int M : {1, 5, std::min(10, N), N}) {
      if (M > N) {
        continue;
      }
      NavigationFilter f = make_filter(0, N);
      auto frame = make_frame_obs(f, cam, M);
      if (frame.observations.empty()) {
        continue;
      }
      const arma::vec x0 = f.augmented_state();
      const arma::mat P0 = f.augmented_covariance();
      const arma::vec xR0 = f.state().x;
      const arma::mat PRR0 = f.covariance();

      std::vector<JointVisualObservationBlock> blocks;
      nam::JointVisualCorrectionResult st;
      VisualFrameObservations fc = frame;
      ASSERT_TRUE(nam::assemble_joint_visual_observations(
        f, fc, cam, blocks, st));
      if (blocks.empty()) {
        continue;
      }
      arma::vec x_ref;
      arma::mat P_ref;
      ASSERT_TRUE(nam::joint_visual_dense_joseph_reference(
        x0, P0, blocks, VisualUpdateMode::MappingOnly, x_ref, P_ref))
        << "N=" << N << " M=" << M;

      VisualFrameObservations fp = frame;
      auto vcr = nam::apply_visual_frame_corrections(f, fp, cam);
      ASSERT_EQ(vcr.status, VisualFrameCorrectionStatus::Applied) << N << "," << M;
      EXPECT_EQ(arma::abs(f.state().x - xR0).max(), 0.0) << N << "," << M;
      EXPECT_EQ(arma::abs(f.covariance() - PRR0).max(), 0.0) << N << "," << M;
      EXPECT_LT(arma::norm(f.augmented_state() - x_ref), 1e-7) << N << "," << M;
      EXPECT_LT(arma::abs(f.augmented_covariance() - P_ref).max(), 1e-7)
        << N << "," << M;
    }
  }
}

TEST(NamA38Joint, OrderInvariance)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  NavigationFilter a = make_filter(0, 8);
  NavigationFilter b = make_filter(0, 8);
  auto frame = make_frame_obs(a, cam, 5);
  ASSERT_GE(frame.observations.size(), 3u);

  VisualFrameObservations f1 = frame;
  auto r1 = nam::apply_visual_frame_corrections(a, f1, cam);
  ASSERT_EQ(r1.status, VisualFrameCorrectionStatus::Applied);

  VisualFrameObservations f2 = frame;
  std::reverse(f2.observations.begin(), f2.observations.end());
  auto r2 = nam::apply_visual_frame_corrections(b, f2, cam);
  ASSERT_EQ(r2.status, VisualFrameCorrectionStatus::Applied);

  EXPECT_LT(arma::norm(a.augmented_state() - b.augmented_state()), 1e-9);
  EXPECT_LT(
    arma::abs(a.augmented_covariance() - b.augmented_covariance()).max(), 1e-9);
}

TEST(NamA38Joint, FullStateDenseAgreement)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  NavigationFilter f = make_filter(1, 10);
  auto frame = make_frame_obs(f, cam, 4);
  ASSERT_FALSE(frame.observations.empty());
  const arma::vec x0 = f.augmented_state();
  const arma::mat P0 = f.augmented_covariance();

  std::vector<JointVisualObservationBlock> blocks;
  nam::JointVisualCorrectionResult st;
  VisualFrameObservations fc = frame;
  ASSERT_TRUE(nam::assemble_joint_visual_observations(f, fc, cam, blocks, st));
  ASSERT_FALSE(blocks.empty());
  arma::vec x_ref;
  arma::mat P_ref;
  ASSERT_TRUE(nam::joint_visual_dense_joseph_reference(
    x0, P0, blocks, VisualUpdateMode::FullState, x_ref, P_ref));

  VisualFrameObservations fp = frame;
  ASSERT_EQ(
    nam::apply_visual_frame_corrections(f, fp, cam).status,
    VisualFrameCorrectionStatus::Applied);
  EXPECT_LT(arma::norm(f.augmented_state() - x_ref), 1e-6);
  EXPECT_LT(arma::abs(f.augmented_covariance() - P_ref).max(), 1e-6);
}

TEST(NamA38Joint, EmptyAndDuplicate)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  NavigationFilter f = make_filter(0, 3);
  VisualFrameObservations empty;
  empty.acquisition_stamp = 1;
  empty.frame_sequence = 1;
  auto r = nam::apply_visual_frame_corrections(f, empty, cam);
  EXPECT_EQ(r.status, VisualFrameCorrectionStatus::EmptyOpportunity);

  auto frame = make_frame_obs(f, cam, 1);
  ASSERT_FALSE(frame.observations.empty());
  auto dup = frame.observations[0];
  frame.observations.push_back(dup);
  auto r2 = nam::apply_visual_frame_corrections(f, frame, cam);
  EXPECT_TRUE(
    r2.status == VisualFrameCorrectionStatus::Applied ||
    r2.status == VisualFrameCorrectionStatus::PartialApplied);
  EXPECT_EQ(r2.accepted_corrections, 1u);
}

TEST(NamA38Compute, JointVsSequentialTiming)
{
  // Kernel-level timing on (x,P) copies — no per-sample PSD validation.
  // Sequential: prior A3.7 path = M × (C + S + K + low-rank Joseph).
  // Joint: one C + S + optimized MappingOnly downdate.
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  std::ofstream ofs(std::string(NAM_A38_ARTIFACTS_DIR) + "/compute_joint_vs_seq.csv");
  ofs << "N,M,D,k,seq_median_ms,joint_median_ms,lsl_median_ms,"
         "speedup_vs_seq,speedup_vs_lsl,joint_p95_ms,joint_max_ms\n";

  const std::vector<std::pair<int, std::vector<int>>> workloads = {
    {25, {5, 10, 20, 25}},
    {50, {5, 10, 20, 30, 50}},
    {100, {5, 10, 20, 30, 50, 100}},
  };

  nam::VisualCorrectionMathConfig math_cfg;
  math_cfg.gating.enabled = false;

  for (const auto & wl : workloads) {
    const int N = wl.first;
    NavigationFilter base = make_filter(0, N, 0.1, /*inject_cross=*/false);
    for (int Mreq : wl.second) {
      auto frame_proto = make_frame_obs(base, cam, Mreq);
      VisualFrameObservations fc = frame_proto;
      std::vector<JointVisualObservationBlock> blocks;
      nam::JointVisualCorrectionResult st;
      ASSERT_TRUE(nam::assemble_joint_visual_observations(
        base, fc, cam, blocks, st));
      if (blocks.empty()) {
        continue;
      }
      const int M = static_cast<int>(blocks.size());
      const arma::uword D = base.augmented_state().n_elem;
      const arma::uword k = static_cast<arma::uword>(2 * M);
      const arma::vec x0 = base.augmented_state();
      const arma::mat P0 = base.augmented_covariance();

      std::vector<double> seq_ms;
      std::vector<double> joint_ms;
      std::vector<double> lsl_ms;
      const int warm = 3;
      const int samples = 20;
      for (int iter = 0; iter < warm + samples; ++iter) {
        // Sequential low-rank Joseph (fixed common-prior H blocks; successive P)
        arma::vec xs = x0;
        arma::mat Ps = P0;
        const auto t0 = std::chrono::steady_clock::now();
        for (const auto & b : blocks) {
          arma::mat C_i;
          arma::mat S_i;
          arma::mat K_i;
          ASSERT_TRUE(nam::compute_visual_state_measurement_cross_covariance(
            Ps, arma::mat(b.H_R), arma::mat(b.H_m), b.state_index0, C_i));
          ASSERT_TRUE(nam::compute_visual_innovation_covariance(
            C_i, arma::mat(b.H_R), arma::mat(b.H_m), b.state_index0,
            arma::mat(b.R_uv), S_i));
          ASSERT_TRUE(nam::solve_visual_kalman_gain(C_i, S_i, K_i));
          nam::apply_visual_gain_policy(VisualUpdateMode::MappingOnly, K_i);
          arma::vec x_tmp;
          arma::mat P_tmp;
          const auto mur = nam::apply_visual_low_rank_correction(
            xs, Ps, b.z - b.h, C_i, S_i, K_i, VisualUpdateMode::MappingOnly,
            math_cfg, x_tmp, P_tmp);
          ASSERT_EQ(mur.status, MeasurementUpdateStatus::Accepted);
          xs = std::move(x_tmp);
          Ps = std::move(P_tmp);
        }
        const auto t1 = std::chrono::steady_clock::now();

        // Joint: C/S + optimized MappingOnly
        arma::vec xj = x0;
        arma::mat Pj = P0;
        const auto t2 = std::chrono::steady_clock::now();
        arma::mat Cj, Sj;
        ASSERT_TRUE(nam::compute_joint_visual_cross_covariance(Pj, blocks, Cj));
        ASSERT_TRUE(nam::compute_joint_visual_innovation_covariance(Cj, blocks, Sj));
        ASSERT_EQ(
          nam::apply_joint_visual_correction(
            xj, Pj, blocks, Cj, Sj, VisualUpdateMode::MappingOnly, math_cfg),
          MeasurementUpdateStatus::Accepted);
        const auto t3 = std::chrono::steady_clock::now();

        // LocalSLAM-style dense FullState batch (P-=KHP)
        arma::vec xl = x0;
        arma::mat Pl = P0;
        const auto t4 = std::chrono::steady_clock::now();
        localslam_style_dense_batch_update(xl, Pl, blocks);
        const auto t5 = std::chrono::steady_clock::now();

        if (iter >= warm) {
          seq_ms.push_back(
            std::chrono::duration<double, std::milli>(t1 - t0).count());
          joint_ms.push_back(
            std::chrono::duration<double, std::milli>(t3 - t2).count());
          lsl_ms.push_back(
            std::chrono::duration<double, std::milli>(t5 - t4).count());
        }
      }
      const double sm = median(seq_ms);
      const double jm = median(joint_ms);
      const double lm = median(lsl_ms);
      const double speedup_seq = (jm > 0.0) ? sm / jm : 0.0;
      const double speedup_lsl = (jm > 0.0) ? lm / jm : 0.0;
      ofs << N << "," << M << "," << D << "," << k << "," << sm << "," << jm << ","
          << lm << "," << speedup_seq << "," << speedup_lsl << ","
          << p95(joint_ms) << ","
          << *std::max_element(joint_ms.begin(), joint_ms.end()) << "\n";
      ofs.flush();
      if (N >= 50 && M >= 10) {
        EXPECT_LT(jm, sm) << "N=" << N << " M=" << M;
      }
      if (N == 100 && M <= 50) {
        EXPECT_LT(jm, 32.0) << "N=" << N << " M=" << M;
      }
    }
  }
}

TEST(NamA38Compute, JointPhaseBreakdown)
{
  CameraModelConfig cam = make_default_slam_payload_camera_model();
  std::ofstream ofs(std::string(NAM_A38_ARTIFACTS_DIR) + "/compute_breakdown.csv");
  ofs << "N,M,D,k,jac_assemble_ms,C_ms,S_ms,solve_state_cov_ms,total_ms\n";

  nam::VisualCorrectionMathConfig math_cfg;
  math_cfg.gating.enabled = false;

  const std::vector<std::pair<int, int>> cases = {{100, 20}, {100, 50}};
  for (const auto & c : cases) {
    const int N = c.first;
    const int Mreq = c.second;
    NavigationFilter base = make_filter(0, N, 0.1, false);
    auto frame = make_frame_obs(base, cam, Mreq);
    std::vector<JointVisualObservationBlock> blocks;
    nam::JointVisualCorrectionResult st;
    const auto t_a0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(nam::assemble_joint_visual_observations(
      base, frame, cam, blocks, st));
    const auto t_a1 = std::chrono::steady_clock::now();
    ASSERT_FALSE(blocks.empty());
    const int M = static_cast<int>(blocks.size());
    const arma::uword D = base.augmented_state().n_elem;
    const arma::vec x0 = base.augmented_state();
    const arma::mat P0 = base.augmented_covariance();

    std::vector<double> c_ms, s_ms, apply_ms, tot_ms;
    const int warm = 5;
    const int samples = 30;
    for (int iter = 0; iter < warm + samples; ++iter) {
      arma::vec x = x0;
      arma::mat P = P0;
      arma::mat C, S;
      const auto t0 = std::chrono::steady_clock::now();
      ASSERT_TRUE(nam::compute_joint_visual_cross_covariance(P, blocks, C));
      const auto t1 = std::chrono::steady_clock::now();
      ASSERT_TRUE(nam::compute_joint_visual_innovation_covariance(C, blocks, S));
      const auto t2 = std::chrono::steady_clock::now();
      ASSERT_EQ(
        nam::apply_joint_visual_correction(
          x, P, blocks, C, S, VisualUpdateMode::MappingOnly, math_cfg),
        MeasurementUpdateStatus::Accepted);
      const auto t3 = std::chrono::steady_clock::now();
      if (iter >= warm) {
        c_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        s_ms.push_back(std::chrono::duration<double, std::milli>(t2 - t1).count());
        apply_ms.push_back(
          std::chrono::duration<double, std::milli>(t3 - t2).count());
        tot_ms.push_back(
          std::chrono::duration<double, std::milli>(t3 - t0).count());
      }
    }
    const double jac_ms =
      std::chrono::duration<double, std::milli>(t_a1 - t_a0).count();
    ofs << N << "," << M << "," << D << "," << (2 * M) << "," << jac_ms << ","
        << median(c_ms) << "," << median(s_ms) << "," << median(apply_ms) << ","
        << median(tot_ms) << "\n";
  }
}
