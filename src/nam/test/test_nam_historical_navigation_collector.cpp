/**
 * NAM-A2a.6b2b.2: HistoricalNavigationCollector.
 */

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "historical_navigation_collector.hpp"
#include "nam_config.hpp"
#include "navigation_initialization.hpp"
#include "navigation_measurement_buffer.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

using nam::CollectorAdmitStatus;
using nam::HistoricalNavigationCollector;
using nam::HistoricalNavigationCollectorConfig;
using nam::HistoricalReadinessResult;
using nam::HistoricalReadinessStatus;
using nam::HistoricalTranslationEstimate;
using nam::BufferAdmitStatus;
using nam::MeasurementBufferConfig;
using nam::MeasurementIdentity;
using nam::NamConfig;
using nam::NavigationMeasurementBuffer;
using nam::PositionInitializationPath;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::TimestampedPositionXyz;
using nam::TimestampedVelocityWorld;
using nam::measurement_stamp;
using nam::nam_params_yaml_contains_required_keys;
using nam::nam_params_yaml_filename;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_log_map;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::timestamp_delta_seconds;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kNs = 1LL;

MeasurementIdentity id_of(std::uint64_t src, std::uint64_t obs)
{
  return MeasurementIdentity{src, obs};
}

arma::mat::fixed<3, 3> eye3(double s = 0.01)
{
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= s;
  return R;
}

TimestampedAttitude make_att(
  Timestamp stamp, MeasurementIdentity id, const arma::vec::fixed<4> & q,
  bool with_R = false)
{
  TimestampedAttitude a;
  a.stamp = stamp;
  a.q_WB = q;
  a.identity = id;
  if (with_R) {
    a.R_theta = eye3();
  }
  return a;
}

TimestampedPositionXyz make_xyz(
  Timestamp stamp, MeasurementIdentity id, double x, double y, double z)
{
  TimestampedPositionXyz m;
  m.stamp = stamp;
  m.z_xyz = arma::vec::fixed<3>({x, y, z});
  m.identity = id;
  return m;
}

TimestampedPositionXy make_xy(
  Timestamp stamp, MeasurementIdentity id, double x, double y)
{
  TimestampedPositionXy m;
  m.stamp = stamp;
  m.z_xy = arma::vec::fixed<2>({x, y});
  m.identity = id;
  return m;
}

TimestampedAltitude make_alt(Timestamp stamp, MeasurementIdentity id, double h)
{
  TimestampedAltitude m;
  m.stamp = stamp;
  m.altitude = h;
  m.identity = id;
  return m;
}

TimestampedVelocityWorld make_vel(
  Timestamp stamp, MeasurementIdentity id, const arma::vec::fixed<3> & v)
{
  TimestampedVelocityWorld m;
  m.stamp = stamp;
  m.velocity = v;
  m.identity = id;
  return m;
}

HistoricalNavigationCollectorConfig shipped_collector_cfg()
{
  return NamConfig::ShippedDefaults().historical_collector_config();
}

HistoricalNavigationCollectorConfig relaxed_collector_cfg()
{
  auto c = shipped_collector_cfg();
  c.attitude.min_samples = 5;
  c.attitude.min_span_s = 0.2;
  c.attitude.max_age_s = 0.5;
  c.attitude.window_s = 1.0;
  c.position.min_samples = 5;
  c.position.min_span_s = 0.5;
  c.position.max_age_s = 0.5;
  c.position.window_s = 2.0;
  return c;
}

double attitude_error_rad(
  const arma::vec::fixed<4> & q_est, const arma::vec::fixed<4> & q_true)
{
  arma::vec::fixed<4> qe, qt;
  if (!quat_normalize(q_est, qe) || !quat_normalize(q_true, qt)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  auto log_err = [&](const arma::vec::fixed<4> & qa) {
    arma::vec::fixed<3> phi;
    const arma::vec::fixed<4> q_rel = quat_multiply(quat_conjugate(qt), qa);
    if (!quat_log_map(q_rel, phi)) {
      return std::numeric_limits<double>::infinity();
    }
    return arma::norm(phi);
  };
  const double e1 = log_err(quat_align_sign(qe, qt));
  arma::vec::fixed<4> qneg = qe;
  qneg *= -1.0;
  const double e2 = log_err(quat_align_sign(qneg, qt));
  return std::min(e1, e2);
}

arma::vec::fixed<4> q_at_body_propagation(
  const arma::vec::fixed<4> & q0, const arma::vec::fixed<3> & omega, double dt_s)
{
  arma::vec::fixed<3> phi = omega * dt_s;
  arma::vec::fixed<4> dq, q;
  quat_exp_map(phi, dq);
  quat_normalize(quat_multiply(q0, dq), q);
  return q;
}

arma::vec::fixed<4> nontrivial_q0()
{
  arma::vec::fixed<3> phi({0.15, -0.1, 0.25});
  arma::vec::fixed<4> q;
  quat_exp_map(phi, q);
  return q;
}

void admit_sorted(HistoricalNavigationCollector & c,
  std::vector<TimestampedNavigationMeasurement> batch)
{
  std::sort(batch.begin(), batch.end(),
    [](const auto & a, const auto & b) {
      return measurement_stamp(a) < measurement_stamp(b);
    });
  EXPECT_EQ(c.admit_batch(batch), CollectorAdmitStatus::Admitted);
}

struct MotionTruth
{
  arma::vec::fixed<3> p0;
  arma::vec::fixed<3> v0;
  arma::vec::fixed<4> q0;
  arma::vec::fixed<3> omega;
};

arma::vec::fixed<3> p_at(const MotionTruth & m, double tau_s)
{
  return m.p0 + m.v0 * tau_s;
}

arma::vec::fixed<4> q_at(const MotionTruth & m, double tau_s)
{
  return q_at_body_propagation(m.q0, m.omega, tau_s);
}

std::vector<TimestampedNavigationMeasurement> build_motion_batch(
  Timestamp t0, double duration_s, int att_hz, int xyz_hz, int alt_hz,
  const MotionTruth & truth, std::uint64_t src_base)
{
  std::vector<TimestampedNavigationMeasurement> out;
  const Timestamp t_start = t0 - static_cast<Timestamp>(std::llround(duration_s * 1e9));
  std::uint64_t oid_att = 1, oid_xyz = 1, oid_alt = 1;
  const auto tau_at = [&](Timestamp t) {
    return static_cast<double>(t - t0) * 1.0e-9;
  };
  const auto emit = [&](int hz, std::uint64_t src, std::uint64_t & oid,
                         auto maker) {
    if (hz <= 0) {
      return;
    }
    const Timestamp step = std::max(kNs, static_cast<Timestamp>(std::llround(1e9 / hz)));
    for (Timestamp t = t_start; t <= t0; t += step) {
      maker(t, id_of(src, oid++), tau_at(t));
    }
  };
  emit(att_hz, src_base, oid_att,
    [&](Timestamp t, MeasurementIdentity id, double tau) {
      out.push_back(make_att(t, id, q_at(truth, tau)));
    });
  emit(xyz_hz, src_base + 1, oid_xyz,
    [&](Timestamp t, MeasurementIdentity id, double tau) {
      const auto pw = p_at(truth, tau);
      out.push_back(make_xyz(t, id, pw(0), pw(1), pw(2)));
    });
  emit(alt_hz, src_base + 2, oid_alt,
    [&](Timestamp t, MeasurementIdentity id, double tau) {
      out.push_back(make_alt(t, id, p_at(truth, tau)(2)));
    });
  return out;
}

std::string load_shipped_yaml()
{
#ifdef NAM_SOURCE_CONFIG_DIR
  const std::string path =
    std::string(NAM_SOURCE_CONFIG_DIR) + "/" + nam_params_yaml_filename();
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << path;
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
#else
  std::ifstream in("../../src/nam/config/nam_params.yaml");
  if (!in.good()) {
    in.open("src/nam/config/nam_params.yaml");
  }
  if (!in.good()) {
    in.open("config/nam_params.yaml");
  }
  EXPECT_TRUE(in.good());
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
#endif
}

void feed_collector(
  HistoricalNavigationCollector & c, Timestamp t0, double duration_s,
  const MotionTruth & truth, int att_hz = 125, int xyz_hz = 10, int alt_hz = 25)
{
  admit_sorted(c, build_motion_batch(t0, duration_s, att_hz, xyz_hz, alt_hz, truth, 100));
}

HistoricalReadinessResult eval_at_ref(
  const HistoricalNavigationCollector & c, PositionInitializationPath path)
{
  EXPECT_TRUE(c.has_collection_reference());
  const Timestamp ref = c.collection_reference();
  return c.evaluate_readiness(ref, path, ref);
}

}  // namespace

TEST(NamHistoricalNavigationCollector, BasicCollectionAndInvalidRejection)
{
  HistoricalNavigationCollector col(relaxed_collector_cfg());
  const Timestamp t0 = 5000 * kMs;
  arma::vec::fixed<4> q;
  quat_exp_map(arma::vec::fixed<3>({0.01, 0.02, 0.0}), q);
  EXPECT_EQ(col.admit(make_att(t0 - 400 * kMs, id_of(1, 1), q, true)),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.admit(make_xyz(t0 - 300 * kMs, id_of(2, 1), 1.0, 2.0, 3.0)),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.admit(make_xy(t0 - 200 * kMs, id_of(3, 1), 4.0, 5.0)),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.admit(make_alt(t0 - 100 * kMs, id_of(4, 1), 6.0)),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.attitude_size(), 1u);
  EXPECT_EQ(col.position_xyz_size(), 1u);
  EXPECT_EQ(col.position_xy_size(), 1u);
  EXPECT_EQ(col.altitude_size(), 1u);
  EXPECT_TRUE(col.attitude_history().back().R_theta.has_value());
  EXPECT_EQ(col.attitude_history().back().identity.observation_id, 1u);

  const Timestamp ref_before = col.collection_reference();
  arma::vec::fixed<4> qnan = q;
  qnan(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(col.admit(make_att(t0, id_of(1, 2), qnan)), CollectorAdmitStatus::InvalidInput);
  EXPECT_EQ(col.collection_reference(), ref_before);
  TimestampedAttitude bad_cov = make_att(t0, id_of(1, 3), quat_identity());
  bad_cov.R_theta = arma::mat::fixed<3, 3>({{1.0, 2.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}});
  EXPECT_EQ(col.admit(bad_cov), CollectorAdmitStatus::InvalidInput);
  EXPECT_EQ(col.attitude_size(), 1u);
  std::cout << "NAM_A2A6B2B2_BASIC_ATT=" << col.attitude_size()
            << " XYZ=" << col.position_xyz_size() << std::endl;
}

TEST(NamHistoricalNavigationCollector, NativeRateAndIndependentWindows)
{
  MotionTruth truth{{0, 0, 0}, {0, 0, 0}, nontrivial_q0(), {0, 0, 0.4}};
  const Timestamp t0 = 2000 * kMs;
  auto build = [&](double sched_hz) {
    NamConfig nc = NamConfig::ShippedDefaults();
    nc.attitude_scheduling.attitude_update_frequency_hz = sched_hz;
    HistoricalNavigationCollector c(nc.historical_collector_config());
    std::vector<TimestampedNavigationMeasurement> batch;
    const int hz = 125;
    for (int i = 0; i <= hz; ++i) {
      const Timestamp t = t0 - static_cast<Timestamp>((hz - i) * (kMs * 8));  // 8ms ~125Hz
      batch.push_back(make_att(t, id_of(10, static_cast<std::uint64_t>(i + 1)),
        q_at(truth, -static_cast<double>(hz - i) * 0.008)));
    }
    admit_sorted(c, batch);
    return c;
  };
  const auto c50 = build(50.0);
  const auto c10 = build(10.0);
  EXPECT_EQ(c50.attitude_size(), c10.attitude_size());
  EXPECT_EQ(c50.attitude_history().front().stamp, c10.attitude_history().front().stamp);
  std::cout << "NAM_A2A6B2B2_NATIVE_RETAINED=" << c50.attitude_size() << std::endl;

  HistoricalNavigationCollectorConfig iw = relaxed_collector_cfg();
  iw.attitude.window_s = 0.5;
  iw.position.window_s = 2.5;
  HistoricalNavigationCollector col(iw);
  const Timestamp base = 10'000 * kMs;
  std::vector<TimestampedNavigationMeasurement> early;
  for (int i = 0; i < 20; ++i) {
    const Timestamp t = base + static_cast<Timestamp>(i * 100 * kMs);
    early.push_back(make_alt(t, id_of(5, static_cast<std::uint64_t>(i)), 100.0 + i));
    early.push_back(make_xyz(t, id_of(6, static_cast<std::uint64_t>(i)), i, i, i));
  }
  admit_sorted(col, early);
  EXPECT_EQ(col.altitude_size(), 20u);
  EXPECT_TRUE(col.advance_collection_frontier(base + 3500 * kMs));
  EXPECT_LT(col.altitude_size(), 20u);
  EXPECT_GT(col.altitude_size(), 5u);
  EXPECT_GT(col.altitude_size(), 0u);
  col.admit(make_att(base + 3500 * kMs, id_of(7, 1), quat_identity()));
  EXPECT_LE(col.altitude_size(), col.config().position_max_samples);
  std::cout << "NAM_A2A6B2B2_INDEP_ALT_RETAINED=" << col.altitude_size()
            << " ATT=" << col.attitude_size() << std::endl;
}

TEST(NamHistoricalNavigationCollector, WindowBoundaryAndCapacity)
{
  HistoricalNavigationCollectorConfig cfg = relaxed_collector_cfg();
  cfg.attitude.window_s = 1.0;
  cfg.attitude_max_samples = 512;
  HistoricalNavigationCollector col(cfg);
  const Timestamp t_ref = 900'000'000'000'000LL;
  const Timestamp t_in = t_ref - 1000 * kMs;
  const Timestamp t_out = t_in - kNs;
  col.admit(make_att(t_out, id_of(1, 1), quat_identity()));
  col.admit(make_att(t_in, id_of(1, 2), quat_identity()));
  col.advance_collection_frontier(t_ref);
  EXPECT_EQ(col.attitude_size(), 1u);
  EXPECT_EQ(col.attitude_history().front().stamp, t_in);

  HistoricalNavigationCollectorConfig cap = relaxed_collector_cfg();
  cap.attitude_max_samples = 4;
  cap.attitude.min_samples = 2;
  HistoricalNavigationCollector ccap(cap);
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(ccap.admit(make_att(1000 * kMs + i * 10 * kMs, id_of(2, static_cast<std::uint64_t>(i)),
                   quat_identity())),
      CollectorAdmitStatus::Admitted);
  }
  EXPECT_LE(ccap.attitude_size(), 4u);
  const auto d = ccap.diagnostics().attitude;
  EXPECT_GE(d.capacity_evictions, 6u);
  std::cout << "NAM_A2A6B2B2_BOUNDARY_RETAINED=" << col.attitude_size()
            << " CAP_EVICT=" << d.capacity_evictions << std::endl;
}

TEST(NamHistoricalNavigationCollector, DuplicateChronologySourceAndVelocity)
{
  HistoricalNavigationCollector col(relaxed_collector_cfg());
  const Timestamp t = 3000 * kMs;
  col.admit(make_att(t - 100 * kMs, id_of(1, 1), quat_identity()));
  EXPECT_EQ(col.admit(make_att(t - 50 * kMs, id_of(1, 1), quat_identity())),
    CollectorAdmitStatus::DuplicateIdentity);
  EXPECT_EQ(col.admit(make_att(t - 50 * kMs, id_of(1, 2), quat_identity())),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.admit(make_att(t - 50 * kMs, id_of(1, 3), quat_identity())),
    CollectorAdmitStatus::SameTimestamp);
  col.admit(make_xyz(t - 50 * kMs, id_of(2, 1), 0, 0, 0));
  col.admit(make_alt(t - 50 * kMs, id_of(3, 1), 1.0));
  EXPECT_EQ(col.admit(make_att(t - 80 * kMs, id_of(1, 4), quat_identity())),
    CollectorAdmitStatus::ChronologicalViolation);
  col.admit(make_att(t - 30 * kMs, id_of(1, 5), quat_identity()));
  EXPECT_EQ(col.admit(make_xyz(t - 20 * kMs, id_of(8, 1), 0, 0, 0)),
    CollectorAdmitStatus::SourceConflict);

  HistoricalNavigationCollectorConfig voff = relaxed_collector_cfg();
  voff.velocity_aiding_enable = false;
  HistoricalNavigationCollector c0(voff);
  feed_collector(c0, 4000 * kMs, 2.0, {{0, 0, 0}, {1, 0, 0}, quat_identity(), {0, 0, 0}}, 50, 5, 5);
  EXPECT_EQ(c0.admit(make_vel(4000 * kMs, id_of(20, 1), {9, 8, 7})),
    CollectorAdmitStatus::VelocityIgnored);
  EXPECT_FALSE(eval_at_ref(c0, PositionInitializationPath::Xyz).latest_velocity.has_value());

  voff.velocity_aiding_enable = true;
  HistoricalNavigationCollector c1(voff);
  feed_collector(c1, 4000 * kMs, 2.0, {{0, 0, 0}, {1, 0, 0}, quat_identity(), {0, 0, 0}}, 50, 5, 5);
  c1.admit(make_vel(4000 * kMs, id_of(20, 1), {1.1, 0.2, 0.3}));
  auto r1 = eval_at_ref(c1, PositionInitializationPath::Xyz);
  ASSERT_TRUE(r1.latest_velocity.has_value());
  EXPECT_NEAR(r1.latest_velocity->velocity(0), 1.1, 1e-12);
  EXPECT_NEAR(r1.position_xyz.v_W(0), 1.0, 1e-6);
  std::cout << "NAM_A2A6B2B2_VEL_IGNORED=" << c0.diagnostics().velocity_ignored << std::endl;
}

TEST(NamHistoricalNavigationCollector, CompleteXyzReadiness)
{
  MotionTruth truth{{100.0, -50.0, 20.0}, {1.5, -0.75, 0.25}, nontrivial_q0(), {0, 0, 0.35}};
  HistoricalNavigationCollector col(relaxed_collector_cfg());
  const Timestamp t0 = 8000 * kMs;
  feed_collector(col, t0, 2.5, truth);
  auto r = eval_at_ref(col, PositionInitializationPath::Xyz);
  ASSERT_EQ(r.status, HistoricalReadinessStatus::Ready);
  const double ae = attitude_error_rad(r.attitude.q_initial, truth.q0);
  const double pe = arma::norm(r.position_xyz.p_W - truth.p0);
  const double ve = arma::norm(r.position_xyz.v_W - truth.v0);
  EXPECT_LT(ae, 1e-8);
  EXPECT_LT(pe, 1e-8);
  EXPECT_LT(ve, 1e-8);
  std::cout << "NAM_A2A6B2B2_XYZ_READY_ATT_ERR=" << ae << " P_ERR=" << pe
            << " V_ERR=" << ve << std::endl;
}

TEST(NamHistoricalNavigationCollector, CompleteXyAltitudeAndPartialReadiness)
{
  MotionTruth truth{{5.0, 8.0, 12.0}, {0.5, -0.3, 0.4}, nontrivial_q0(), {0, 0, 0.2}};
  HistoricalNavigationCollector col(relaxed_collector_cfg());
  const Timestamp t0 = 6000 * kMs;
  std::vector<TimestampedNavigationMeasurement> batch;
  for (Timestamp t = 2000 * kMs; t <= t0; t += 100 * kMs) {
    double age = 0;
    timestamp_delta_seconds(t0, t, age);
    const arma::vec::fixed<3> pw = p_at(truth, -age);
    batch.push_back(make_att(t, id_of(1, static_cast<std::uint64_t>(t / kMs)), q_at(truth, -age)));
    batch.push_back(make_xy(t, id_of(2, static_cast<std::uint64_t>(t / kMs)), pw(0), pw(1)));
  }
  for (Timestamp t = 2100 * kMs; t <= t0; t += 140 * kMs) {
    double age = 0;
    timestamp_delta_seconds(t0, t, age);
    batch.push_back(make_alt(t, id_of(3, static_cast<std::uint64_t>(t / kMs)),
      truth.p0(2) + truth.v0(2) * (-age)));
  }
  admit_sorted(col, batch);
  auto ok = eval_at_ref(col, PositionInitializationPath::XyAltitude);
  ASSERT_EQ(ok.status, HistoricalReadinessStatus::Ready);
  ASSERT_TRUE(ok.has_assembled_translation);
  EXPECT_LT(arma::norm(ok.assembled_translation.p_W - truth.p0), 1e-8);

  std::vector<TimestampedNavigationMeasurement> no_alt;
  for (const auto & m : batch) {
    if (!std::holds_alternative<TimestampedAltitude>(m)) {
      no_alt.push_back(m);
    }
  }
  HistoricalNavigationCollector only_xy(col.config());
  admit_sorted(only_xy, no_alt);
  auto p1 = eval_at_ref(only_xy, PositionInitializationPath::XyAltitude);
  EXPECT_FALSE(p1.complete_ready());
  EXPECT_FALSE(p1.has_assembled_translation);

  std::vector<TimestampedNavigationMeasurement> no_xy;
  for (const auto & m : batch) {
    if (!std::holds_alternative<TimestampedPositionXy>(m)) {
      no_xy.push_back(m);
    }
  }
  HistoricalNavigationCollector only_alt_att(col.config());
  admit_sorted(only_alt_att, no_xy);
  auto p_no_xy = eval_at_ref(only_alt_att, PositionInitializationPath::XyAltitude);
  EXPECT_FALSE(p_no_xy.complete_ready());

  std::vector<TimestampedNavigationMeasurement> pos_only;
  for (const auto & m : batch) {
    if (!std::holds_alternative<TimestampedAttitude>(m)) {
      pos_only.push_back(m);
    }
  }
  HistoricalNavigationCollector no_att(col.config());
  admit_sorted(no_att, pos_only);
  auto p_no_att = eval_at_ref(no_att, PositionInitializationPath::Xyz);
  EXPECT_FALSE(p_no_att.complete_ready());

  HistoricalNavigationCollector stale(relaxed_collector_cfg());
  std::vector<TimestampedNavigationMeasurement> old;
  const Timestamp t_old = 1000 * kMs;
  for (int i = 0; i < 8; ++i) {
    old.push_back(make_att(t_old - static_cast<Timestamp>(i * 50 * kMs), id_of(1, static_cast<std::uint64_t>(i)),
      quat_identity()));
    old.push_back(make_xyz(t_old - static_cast<Timestamp>(i * 50 * kMs), id_of(2, static_cast<std::uint64_t>(i)),
      0, 0, 0));
  }
  admit_sorted(stale, old);
  auto p2 = eval_at_ref(stale, PositionInitializationPath::Xyz);
  EXPECT_FALSE(p2.complete_ready());
  EXPECT_EQ(p2.status, HistoricalReadinessStatus::InsufficientHistory);
  std::cout << "NAM_A2A6B2B2_SPLIT_READY=1 PARTIAL=" << static_cast<int>(p1.status)
            << std::endl;
}

TEST(NamHistoricalNavigationCollector, CandidateFrontierRepeatedEvalAndSplitAssembly)
{
  HistoricalNavigationCollector col(relaxed_collector_cfg());
  feed_collector(col, 5000 * kMs, 2.0, {{1, 2, 3}, {0.1, 0, 0}, quat_identity(), {0, 0, 0.1}});
  const Timestamp ref = col.collection_reference();
  EXPECT_EQ(col.evaluate_readiness(ref + kMs, PositionInitializationPath::Xyz, ref).status,
    HistoricalReadinessStatus::UnsupportedCandidateEpoch);
  EXPECT_EQ(col.evaluate_readiness(ref, PositionInitializationPath::Xyz, ref - kMs).status,
    HistoricalReadinessStatus::UnsupportedCandidateEpoch);
  auto r = col.evaluate_readiness(ref, PositionInitializationPath::Xyz, ref);
  ASSERT_EQ(r.status, HistoricalReadinessStatus::Ready);
  const std::size_t as = col.attitude_size();
  auto r2 = col.evaluate_readiness(ref, PositionInitializationPath::Xyz, ref);
  EXPECT_EQ(r2.status, HistoricalReadinessStatus::Ready);
  EXPECT_EQ(col.attitude_size(), as);

  HistoricalTranslationEstimate out;
  out.p_W = {99, 99, 99};
  nam::HistoricalSplitPositionResult split;
  split.horizontal.status = nam::HistoricalPositionStatus::Ok;
  split.horizontal.p_xy = {1, 2};
  split.vertical.status = nam::HistoricalPositionStatus::InsufficientSamples;
  EXPECT_FALSE(split.try_assemble_complete(out));
  EXPECT_DOUBLE_EQ(out.p_W(0), 99.0);
  const auto r_split =
    col.evaluate_readiness(ref, PositionInitializationPath::XyAltitude, ref);
  EXPECT_FALSE(r_split.has_assembled_translation);
  EXPECT_FALSE(r_split.complete_ready());
  std::cout << "NAM_A2A6B2B2_CANDIDATE_OK=1 SPLIT_ASM="
            << r_split.has_assembled_translation << std::endl;
}

TEST(NamHistoricalNavigationCollector, BufferIntegration)
{
  MotionTruth truth{{10, -3, 7}, {2, -1, 0.5}, nontrivial_q0(), {0.05, -0.02, 0.1}};
  const Timestamp t0 = 12'000 * kMs;
  auto batch = build_motion_batch(t0, 2.5, 125, 10, 20, truth, 200);

  HistoricalNavigationCollector direct(relaxed_collector_cfg());
  admit_sorted(direct, batch);

  MeasurementBufferConfig bcfg;
  bcfg.reorder_window_ns = 3500 * kMs;
  bcfg.max_pending = 4096;
  NavigationMeasurementBuffer buf(bcfg);
  ASSERT_TRUE(buf.set_initial_frontier(0));
  std::vector<TimestampedNavigationMeasurement> async = batch;
  std::shuffle(async.begin(), async.end(), std::mt19937(42));
  for (const auto & m : async) {
    auto ins = buf.insert(m);
    ASSERT_EQ(ins.status, BufferAdmitStatus::Admitted) << static_cast<int>(ins.status);
  }
  auto flushed = buf.flush();

  HistoricalNavigationCollector via_buf(relaxed_collector_cfg());
  ASSERT_EQ(via_buf.admit_batch(flushed.released), CollectorAdmitStatus::Admitted);
  auto rd = eval_at_ref(direct, PositionInitializationPath::Xyz);
  auto rb = eval_at_ref(via_buf, PositionInitializationPath::Xyz);
  ASSERT_EQ(rd.status, HistoricalReadinessStatus::Ready);
  ASSERT_EQ(rb.status, HistoricalReadinessStatus::Ready);
  const double dq = attitude_error_rad(rd.attitude.q_initial, rb.attitude.q_initial);
  const double dp = arma::norm(rd.position_xyz.p_W - rb.position_xyz.p_W);
  const double dv = arma::norm(rd.position_xyz.v_W - rb.position_xyz.v_W);
  EXPECT_LT(dq, 1e-9);
  EXPECT_LT(dp, 1e-9);
  EXPECT_LT(dv, 1e-9);
  std::cout << "NAM_A2A6B2B2_BUFFER_DQ=" << dq << " DP=" << dp << " DV=" << dv << std::endl;
}

TEST(NamHistoricalNavigationCollector, LongDurationAndPreActivation)
{
  MotionTruth truth{{0, 0, 10}, {0.5, 0, 0}, quat_identity(), {0, 0, 0.15}};
  HistoricalNavigationCollector col(shipped_collector_cfg());
  const Timestamp t0 = 60'000 * kMs;
  feed_collector(col, t0, 60.0, truth, 125, 10, 25);
  const auto da = col.diagnostics().attitude;
  EXPECT_LE(da.retained, col.config().attitude_max_samples);
  EXPECT_EQ(da.admitted, da.retained + da.time_evictions + da.capacity_evictions);

  auto r = eval_at_ref(col, PositionInitializationPath::Xyz);
  ASSERT_EQ(r.status, HistoricalReadinessStatus::Ready);
  std::cout << "NAM_A2A6B2B2_LONG_ATT_ADMIT=" << da.admitted << " RET=" << da.retained
            << " CAP=" << da.capacity_evictions << " TIME=" << da.time_evictions << std::endl;

  HistoricalNavigationCollector slow(relaxed_collector_cfg());
  const Timestamp t0b = 5000 * kMs;
  auto full = build_motion_batch(t0b, 2.5, 125, 10, 25, truth, 1);
  std::sort(full.begin(), full.end(),
    [](const auto & a, const auto & b) {
      return measurement_stamp(a) < measurement_stamp(b);
    });
  ASSERT_GT(full.size(), 12u);
  const std::vector<TimestampedNavigationMeasurement> head(
    full.begin(), full.begin() + 12);
  const std::vector<TimestampedNavigationMeasurement> tail(
    full.begin() + 12, full.end());
  EXPECT_EQ(slow.admit_batch(head), CollectorAdmitStatus::Admitted);
  EXPECT_FALSE(eval_at_ref(slow, PositionInitializationPath::Xyz).complete_ready());
  EXPECT_EQ(slow.admit_batch(tail), CollectorAdmitStatus::Admitted);
  auto r2 = eval_at_ref(slow, PositionInitializationPath::Xyz);
  EXPECT_TRUE(r2.complete_ready());
  std::cout << "NAM_A2A6B2B2_PREACT_READY=" << r2.complete_ready()
            << " ATT_N=" << slow.attitude_size() << std::endl;
}

TEST(NamHistoricalNavigationCollector, ConfigValidationAndDiagnostics)
{
  HistoricalNavigationCollectorConfig bad;
  bad.attitude_max_samples = 0;
  EXPECT_FALSE(bad.is_valid());
  bad = shipped_collector_cfg();
  bad.attitude_max_samples = 2;
  bad.attitude.min_samples = 10;
  EXPECT_FALSE(bad.is_valid());

  const std::string yaml = load_shipped_yaml();
  EXPECT_TRUE(nam_params_yaml_contains_required_keys(yaml));

  HistoricalNavigationCollector col(relaxed_collector_cfg());
  EXPECT_EQ(col.admit(make_att(1000 * kMs, id_of(1, 1), quat_identity())),
    CollectorAdmitStatus::Admitted);
  EXPECT_EQ(col.admit(make_att(950 * kMs, id_of(1, 2), quat_identity())),
    CollectorAdmitStatus::ChronologicalViolation);
  arma::vec::fixed<4> qbad;
  qbad.zeros();
  EXPECT_EQ(col.admit(make_att(1100 * kMs, id_of(1, 3), qbad)),
    CollectorAdmitStatus::InvalidInput);
  EXPECT_EQ(col.admit(make_att(1200 * kMs, id_of(1, 1), quat_identity())),
    CollectorAdmitStatus::DuplicateIdentity);
  const auto d = col.diagnostics().attitude;
  EXPECT_EQ(d.received, 4u);
  EXPECT_EQ(d.admitted, 1u);
  EXPECT_EQ(d.invalid, 1u);
  EXPECT_EQ(d.duplicate_identity, 1u);
  EXPECT_GE(d.chronological_violation, 1u);
  std::cout << "NAM_A2A6B2B2_DIAG_ADMIT=" << d.admitted << " INVALID=" << d.invalid
            << std::endl;
}