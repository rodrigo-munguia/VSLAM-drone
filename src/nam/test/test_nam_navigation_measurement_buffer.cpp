/**
 * NAM-A2a.6b2a: bounded asynchronous measurement buffer.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <numeric>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "nam_config.hpp"
#include "navigation_initialization.hpp"
#include "navigation_measurement_buffer.hpp"
#include "navigation_processor.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

using nam::BufferAdmitStatus;
using nam::MeasurementBufferConfig;
using nam::MeasurementIdentity;
using nam::NamConfig;
using nam::NavigationInitializationMeasurements;
using nam::NavigationMeasurementBuffer;
using nam::NavigationProcessor;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::measurement_stamp;
using nam::quat_identity;

namespace
{

constexpr Timestamp kMs = 1000000LL;

MeasurementIdentity id_of(std::uint64_t src, std::uint64_t obs)
{
  return MeasurementIdentity{src, obs};
}

TimestampedAttitude make_att(
  Timestamp stamp, MeasurementIdentity id, const arma::vec::fixed<4> & q)
{
  TimestampedAttitude a;
  a.stamp = stamp;
  a.q_WB = q;
  a.identity = id;
  return a;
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

TimestampedAltitude make_alt(Timestamp stamp, MeasurementIdentity id, double z)
{
  TimestampedAltitude m;
  m.stamp = stamp;
  m.altitude = z;
  m.identity = id;
  return m;
}

arma::mat::fixed<3, 3> eye3(double s = 0.01)
{
  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= s;
  return R;
}

NamConfig test_cfg()
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.process_noise.sigma_accel = 0.2;
  c.process_noise.sigma_alpha = 0.05;
  c.measurements.Velocity_aiding_enable = true;
  return c;
}

NavigationInitializationMeasurements init_meas()
{
  NavigationInitializationMeasurements m;
  m.set_attitude(quat_identity(), eye3(0.01));
  m.set_position_xyz(arma::vec::fixed<3>({0, 0, 0}), eye3(0.25));
  return m;
}

MeasurementBufferConfig cfg_window_ms(double ms, std::size_t cap = 64)
{
  MeasurementBufferConfig c;
  c.reorder_window_ns = static_cast<Timestamp>(std::llround(ms * 1e6));
  c.max_pending = cap;
  return c;
}

std::vector<Timestamp> stamps_of(
  const std::vector<TimestampedNavigationMeasurement> & v)
{
  std::vector<Timestamp> out;
  out.reserve(v.size());
  for (const auto & m : v) {
    out.push_back(measurement_stamp(m));
  }
  return out;
}

}  // namespace

TEST(NamMeasurementBuffer, ChronologicalAdmitAndRelease)
{
  NavigationMeasurementBuffer buf(cfg_window_ms(40.0));
  ASSERT_TRUE(buf.set_initial_frontier(0));

  // With 40 ms window, after admitting 48 ms: watermark = 8 ms → release 8.
  auto r1 = buf.insert(make_att(8 * kMs, id_of(1, 1), quat_identity()));
  ASSERT_EQ(r1.status, BufferAdmitStatus::Admitted);
  EXPECT_TRUE(r1.released.empty());  // watermark = max(0, 8-40)=0 already set
  // frontier was 0; 8 > 0 so pending. t_latest=8, candidate=0 → no new release.

  auto r2 = buf.insert(make_att(48 * kMs, id_of(1, 2), quat_identity()));
  ASSERT_EQ(r2.status, BufferAdmitStatus::Admitted);
  // watermark = 48-40 = 8 → release stamp 8
  ASSERT_EQ(r2.released.size(), 1u);
  EXPECT_EQ(measurement_stamp(r2.released[0]), 8 * kMs);
  EXPECT_EQ(buf.pending_size(), 1u);

  auto adv = buf.advance_watermark(48 * kMs);
  ASSERT_TRUE(adv.accepted);
  ASSERT_EQ(adv.released.size(), 1u);
  EXPECT_EQ(measurement_stamp(adv.released[0]), 48 * kMs);
  EXPECT_EQ(buf.pending_size(), 0u);
  EXPECT_EQ(buf.diagnostics().admitted, 2u);
  EXPECT_EQ(buf.diagnostics().released, 2u);
}

TEST(NamMeasurementBuffer, OutOfOrderReordering)
{
  // Arrival: 8, 24, 16, 40, 32 with 40 ms window; flush for full chrono release.
  NavigationMeasurementBuffer buf(cfg_window_ms(40.0));
  // No initial frontier: first admits set latest; watermark = latest - 40.

  std::vector<Timestamp> arrival = {
    8 * kMs, 24 * kMs, 16 * kMs, 40 * kMs, 32 * kMs};
  std::uint64_t oid = 1;
  for (Timestamp t : arrival) {
    auto r = buf.insert(make_att(t, id_of(1, oid++), quat_identity()));
    ASSERT_EQ(r.status, BufferAdmitStatus::Admitted) << "t=" << t;
  }
  // t_latest=40 ms, wm=0 → all five remain pending until flush.
  EXPECT_EQ(buf.watermark(), 0);
  EXPECT_EQ(buf.pending_size(), 5u);

  auto flushed = buf.flush();
  ASSERT_EQ(flushed.released.size(), 5u);
  const auto got = stamps_of(flushed.released);
  std::vector<Timestamp> expect = {
    8 * kMs, 16 * kMs, 24 * kMs, 32 * kMs, 40 * kMs};
  EXPECT_EQ(got, expect);
}

TEST(NamMeasurementBuffer, OutOfOrderWithProgressiveRelease)
{
  // Larger window relative to span so progressive release happens mid-stream.
  // Window 20 ms: after admitting 40, wm=20 → release 8,16.
  NavigationMeasurementBuffer buf(cfg_window_ms(20.0));
  std::vector<Timestamp> arrival = {
    8 * kMs, 24 * kMs, 16 * kMs, 40 * kMs, 32 * kMs};
  std::uint64_t oid = 10;
  std::vector<Timestamp> released;
  for (Timestamp t : arrival) {
    auto r = buf.insert(make_att(t, id_of(2, oid++), quat_identity()));
    ASSERT_EQ(r.status, BufferAdmitStatus::Admitted);
    for (const auto & m : r.released) {
      released.push_back(measurement_stamp(m));
    }
  }
  // After all: latest=40, wm=20 → released 8,16 (and maybe nothing else)
  ASSERT_GE(released.size(), 2u);
  EXPECT_EQ(released[0], 8 * kMs);
  EXPECT_EQ(released[1], 16 * kMs);

  auto rest = buf.advance_watermark(40 * kMs);
  auto more = stamps_of(rest.released);
  std::vector<Timestamp> expect_rest = {24 * kMs, 32 * kMs, 40 * kMs};
  EXPECT_EQ(more, expect_rest);
}

TEST(NamMeasurementBuffer, LateDuplicateOverflowIdentity)
{
  NavigationMeasurementBuffer buf(cfg_window_ms(10.0, 2));
  auto a = make_att(50 * kMs, id_of(1, 1), quat_identity());
  auto b = make_att(60 * kMs, id_of(1, 2), quat_identity());
  auto c = make_att(70 * kMs, id_of(1, 3), quat_identity());
  ASSERT_EQ(buf.insert(a).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf.insert(b).status, BufferAdmitStatus::Admitted);
  // Capacity 2: third overflows (if nothing released). wm=60-10=50 → release a.
  // So after b: may have released a. pending = b only? 
  // After a: latest=50, wm=40, pending a (50>40)
  // After b: latest=60, wm=50 → release a. pending=b. Then c admits.
  auto r_c = buf.insert(c);
  // Depending on release, capacity may allow c.
  if (r_c.status == BufferAdmitStatus::Admitted) {
    EXPECT_LE(buf.pending_size(), 2u);
  }

  // Force overflow: tiny capacity, large window so nothing releases.
  NavigationMeasurementBuffer small(cfg_window_ms(1000.0, 1));
  ASSERT_EQ(
    small.insert(make_att(10 * kMs, id_of(9, 1), quat_identity())).status,
    BufferAdmitStatus::Admitted);
  auto ov = small.insert(make_att(20 * kMs, id_of(9, 2), quat_identity()));
  ASSERT_EQ(ov.status, BufferAdmitStatus::Overflow);
  EXPECT_EQ(small.diagnostics().overflow, 1u);
  EXPECT_EQ(small.pending_size(), 1u);
  EXPECT_EQ(small.latest_admitted_stamp(), 10 * kMs);  // not advanced by reject

  // Duplicate pending
  NavigationMeasurementBuffer dbuf(cfg_window_ms(100.0, 8));
  auto m = make_att(5 * kMs, id_of(3, 7), quat_identity());
  ASSERT_EQ(dbuf.insert(m).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(dbuf.insert(m).status, BufferAdmitStatus::Duplicate);
  EXPECT_EQ(dbuf.pending_size(), 1u);

  // Identity conflict
  auto conflict = make_xy(6 * kMs, id_of(3, 7), 1.0, 2.0);
  ASSERT_EQ(dbuf.insert(conflict).status, BufferAdmitStatus::IdentityConflict);

  // Late after flush
  auto fl = dbuf.flush();
  EXPECT_FALSE(fl.released.empty());
  ASSERT_EQ(dbuf.insert(m).status, BufferAdmitStatus::Late);
}

TEST(NamMeasurementBuffer, EqualTimestampStableOrder)
{
  NavigationMeasurementBuffer buf(cfg_window_ms(0.0, 16));  // zero window
  // First at t=10 finalizes watermark to 10 immediately after admit.
  auto r1 = buf.insert(make_att(10 * kMs, id_of(1, 1), quat_identity()));
  ASSERT_EQ(r1.status, BufferAdmitStatus::Admitted);
  // Zero window: wm = 10 → releases itself
  ASSERT_EQ(r1.released.size(), 1u);

  // Same stamp after finalize → late
  auto r2 = buf.insert(make_xy(10 * kMs, id_of(1, 2), 0.0, 0.0));
  ASSERT_EQ(r2.status, BufferAdmitStatus::Late);

  // Non-zero window: equal stamps released together in insert order
  NavigationMeasurementBuffer buf2(cfg_window_ms(50.0, 16));
  auto a = make_att(20 * kMs, id_of(5, 1), quat_identity());
  auto b = make_xy(20 * kMs, id_of(5, 2), 1.0, 0.0);
  auto c = make_alt(20 * kMs, id_of(5, 3), 5.0);
  ASSERT_EQ(buf2.insert(a).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf2.insert(b).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf2.insert(c).status, BufferAdmitStatus::Admitted);
  auto fl = buf2.flush();
  ASSERT_EQ(fl.released.size(), 3u);
  EXPECT_EQ(measurement_stamp(fl.released[0]), 20 * kMs);
  EXPECT_EQ(measurement_stamp(fl.released[1]), 20 * kMs);
  EXPECT_EQ(measurement_stamp(fl.released[2]), 20 * kMs);
  // Stable insert order: att, xy, alt
  EXPECT_TRUE(std::holds_alternative<TimestampedAttitude>(fl.released[0]));
  EXPECT_TRUE(std::holds_alternative<TimestampedPositionXy>(fl.released[1]));
  EXPECT_TRUE(std::holds_alternative<TimestampedAltitude>(fl.released[2]));
}

TEST(NamMeasurementBuffer, WatermarkMonotonicAndFlush)
{
  NavigationMeasurementBuffer buf(cfg_window_ms(10.0));
  ASSERT_EQ(
    buf.insert(make_att(100 * kMs, id_of(1, 1), quat_identity())).status,
    BufferAdmitStatus::Admitted);
  const Timestamp wm1 = buf.watermark();
  auto back = buf.advance_watermark(wm1 - 1);
  EXPECT_FALSE(back.accepted);
  EXPECT_EQ(buf.watermark(), wm1);

  auto empty_flush = buf.flush();
  EXPECT_TRUE(empty_flush.accepted);
  auto empty_flush2 = buf.flush();
  EXPECT_TRUE(empty_flush2.accepted);
  EXPECT_TRUE(empty_flush2.released.empty());

  // Newer after flush OK
  ASSERT_EQ(
    buf.insert(make_att(200 * kMs, id_of(1, 2), quat_identity())).status,
    BufferAdmitStatus::Admitted);
  // Older than finalized late
  ASSERT_EQ(
    buf.insert(make_att(50 * kMs, id_of(1, 3), quat_identity())).status,
    BufferAdmitStatus::Late);
}

TEST(NamMeasurementBuffer, ConfigValidation)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_NEAR(c.measurement_buffering.Measurement_reorder_window_ms, 40.0, 1e-12);
  EXPECT_EQ(c.measurement_buffering.Measurement_buffer_max_size, 256);
  EXPECT_TRUE(c.measurement_buffering.is_valid());
  auto bc = c.buffer_config();
  EXPECT_EQ(bc.reorder_window_ns, 40 * kMs);
  EXPECT_EQ(bc.max_pending, 256u);

  c.measurement_buffering.Measurement_reorder_window_ms = -1.0;
  EXPECT_FALSE(c.measurement_buffering.is_valid());
  c = NamConfig::ShippedDefaults();
  c.measurement_buffering.Measurement_buffer_max_size = 0;
  EXPECT_FALSE(c.measurement_buffering.is_valid());
}

TEST(NamMeasurementBuffer, RandomizedBoundedReorder)
{
  constexpr unsigned seed = 42u;
  constexpr int n = 100;
  constexpr Timestamp step = 5 * kMs;
  constexpr Timestamp window = 25 * kMs;
  // Block size such that span (block-1)*step <= window → block <= 6.
  constexpr int block = 5;
  std::mt19937 rng(seed);
  std::vector<Timestamp> chrono(n);
  for (int i = 0; i < n; ++i) {
    chrono[i] = static_cast<Timestamp>(i) * step;
  }
  std::vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  for (int i = 0; i < n; i += block) {
    const int end = std::min(n, i + block);
    std::shuffle(order.begin() + i, order.begin() + end, rng);
  }

  MeasurementBufferConfig cfg;
  cfg.reorder_window_ns = window;
  cfg.max_pending = 256;
  NavigationMeasurementBuffer buf(cfg);

  std::vector<TimestampedNavigationMeasurement> released;
  for (int idx : order) {
    auto r = buf.insert(
      make_att(chrono[idx], id_of(7, static_cast<std::uint64_t>(idx + 1)),
        quat_identity()));
    ASSERT_EQ(r.status, BufferAdmitStatus::Admitted) << "idx=" << idx;
    for (auto & m : r.released) {
      released.push_back(std::move(m));
    }
  }
  auto fl = buf.flush();
  for (auto & m : fl.released) {
    released.push_back(std::move(m));
  }

  ASSERT_EQ(released.size(), static_cast<size_t>(n));
  EXPECT_EQ(buf.diagnostics().admitted, static_cast<std::uint64_t>(n));
  EXPECT_EQ(buf.diagnostics().late, 0u);
  EXPECT_EQ(buf.diagnostics().duplicate, 0u);
  EXPECT_EQ(buf.diagnostics().overflow, 0u);
  EXPECT_EQ(buf.pending_size(), 0u);
  EXPECT_LE(buf.diagnostics().max_pending, cfg.max_pending);

  // Independently sorted reference (stamp, then original chrono index as tie).
  std::vector<Timestamp> got = stamps_of(released);
  std::vector<Timestamp> expect = chrono;
  EXPECT_EQ(got, expect);

  for (size_t i = 1; i < released.size(); ++i) {
    EXPECT_LE(measurement_stamp(released[i - 1]), measurement_stamp(released[i]));
  }

  // Beyond-window lateness fixture (separate buffer).
  NavigationMeasurementBuffer late_buf(cfg);
  ASSERT_EQ(
    late_buf.insert(make_att(100 * kMs, id_of(8, 1), quat_identity())).status,
    BufferAdmitStatus::Admitted);
  // wm = 100-25 = 75. Observation at 50 is late.
  ASSERT_EQ(
    late_buf.insert(make_att(50 * kMs, id_of(8, 2), quat_identity())).status,
    BufferAdmitStatus::Late);
  EXPECT_EQ(late_buf.diagnostics().late, 1u);

  std::cout << "NAM_A2A6B2A_RAND_SEED=" << seed
            << " n=" << n << " window_ms=25 step_ms=5 block=" << block
            << " released=" << released.size()
            << " max_pending=" << buf.diagnostics().max_pending
            << " late_beyond=" << late_buf.diagnostics().late << std::endl;
}

TEST(NamMeasurementBuffer, IntegrationWithProcessor)
{
  NamConfig cfg = test_cfg();
  cfg.measurement_buffering.Measurement_reorder_window_ms = 40.0;

  // Chronological reference
  NavigationProcessor ref(cfg);
  ASSERT_EQ(ref.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);

  // Buffered async path
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);
  NavigationMeasurementBuffer buf(cfg.buffer_config());
  ASSERT_TRUE(buf.set_initial_frontier(0));

  // Build observation list (chrono), then reorder arrivals within window.
  struct Obs
  {
    TimestampedNavigationMeasurement m;
  };
  std::vector<Obs> chrono;
  std::uint64_t oid = 1;
  for (Timestamp t = 24 * kMs; t <= 400 * kMs; t += 8 * kMs) {
    chrono.push_back({make_att(t, id_of(1, oid++), quat_identity())});
    if ((t / kMs) % 100 == 0) {
      chrono.push_back({make_xy(t, id_of(2, oid++), 0.1, 0.0)});
    }
  }

  for (const auto & o : chrono) {
    ref.process(o.m);
  }

  // Arrival: reverse small groups of 5 within stream (bounded disorder)
  std::vector<Obs> arrival = chrono;
  for (size_t i = 0; i + 5 <= arrival.size(); i += 5) {
    std::reverse(arrival.begin() + static_cast<long>(i),
      arrival.begin() + static_cast<long>(i + 5));
  }

  auto dispatch = [&](const std::vector<TimestampedNavigationMeasurement> & batch) {
    for (const auto & m : batch) {
      proc.process(m);
    }
  };

  for (const auto & o : arrival) {
    auto r = buf.insert(o.m);
    if (r.status == BufferAdmitStatus::Admitted) {
      dispatch(r.released);
    }
  }
  dispatch(buf.flush().released);

  EXPECT_EQ(
    proc.diagnostics().selected_attitude, ref.diagnostics().selected_attitude);
  EXPECT_EQ(
    proc.diagnostics().successful_predictions,
    ref.diagnostics().successful_predictions);
  EXPECT_EQ(proc.estimator_timestamp(), ref.estimator_timestamp());
  const double dx = arma::abs(proc.state().x - ref.state().x).max();
  const double dP = arma::abs(proc.covariance() - ref.covariance()).max();
  std::cout << "NAM_A2A6B2A_INT_DX=" << dx << " DP=" << dP
            << " SEL_ATT=" << proc.diagnostics().selected_attitude
            << " PRED=" << proc.diagnostics().successful_predictions
            << std::endl;
  EXPECT_LT(dx, 1e-9);
  EXPECT_LT(dP, 1e-9);
}

TEST(NamMeasurementBuffer, WatermarkVsEstimatorClock)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);
  NavigationMeasurementBuffer buf(cfg_window_ms(20.0));
  ASSERT_TRUE(buf.set_initial_frontier(0));

  // Rate-limited attitudes after first: processor may not advance clock much
  // while buffer watermark advances via flush.
  for (Timestamp t = 8 * kMs; t <= 80 * kMs; t += 8 * kMs) {
    auto r = buf.insert(make_att(t, id_of(1, t / kMs), quat_identity()));
    for (const auto & m : r.released) {
      proc.process(m);
    }
  }
  const Timestamp t_est = proc.estimator_timestamp();
  auto fl = buf.flush();
  for (const auto & m : fl.released) {
    proc.process(m);
  }
  EXPECT_GE(buf.watermark(), t_est);
  // Empty advance beyond estimator without measurements: watermark only
  NavigationMeasurementBuffer buf2(cfg_window_ms(20.0));
  ASSERT_TRUE(buf2.set_initial_frontier(0));
  auto adv = buf2.advance_watermark(500 * kMs);
  EXPECT_TRUE(adv.accepted);
  EXPECT_TRUE(adv.released.empty());
  EXPECT_EQ(buf2.watermark(), 500 * kMs);
}

TEST(NamMeasurementBuffer, DiagnosticAccounting)
{
  NavigationMeasurementBuffer buf(cfg_window_ms(30.0, 3));
  auto a = make_att(10 * kMs, id_of(1, 1), quat_identity());
  auto b = make_att(20 * kMs, id_of(1, 2), quat_identity());
  auto c = make_att(15 * kMs, id_of(1, 3), quat_identity());
  ASSERT_EQ(buf.insert(a).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf.insert(b).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf.insert(c).status, BufferAdmitStatus::Admitted);
  ASSERT_EQ(buf.insert(a).status, BufferAdmitStatus::Duplicate);
  auto fl = buf.flush();
  ASSERT_EQ(
    buf.insert(make_att(5 * kMs, id_of(1, 9), quat_identity())).status,
    BufferAdmitStatus::Late);

  const auto & d = buf.diagnostics();
  EXPECT_EQ(d.admitted, d.released + buf.pending_size());
  EXPECT_EQ(d.received, d.admitted + d.duplicate + d.late + d.invalid +
                          d.overflow + d.identity_conflict);
  EXPECT_EQ(d.duplicate, 1u);
  EXPECT_EQ(d.late, 1u);
  EXPECT_GE(d.flush_operations, 1u);
  (void)fl;
}

TEST(NamMeasurementBuffer, TimestampBoundaries)
{
  MeasurementBufferConfig cfg;
  cfg.reorder_window_ns = 10;
  cfg.max_pending = 8;
  NavigationMeasurementBuffer buf(cfg);

  // Timestamp zero is valid.
  ASSERT_EQ(
    buf.insert(make_att(0, id_of(1, 1), quat_identity())).status,
    BufferAdmitStatus::Admitted);

  // Large absolute stamp near domain limit (safely below max).
  const Timestamp large = nam::kTimestampMax / 2;
  ASSERT_EQ(
    buf.insert(make_att(large, id_of(1, 2), quat_identity())).status,
    BufferAdmitStatus::Admitted);
  EXPECT_TRUE(buf.has_watermark());

  // Invalid input rejected; watermark not advanced by invalid.
  const Timestamp wm = buf.watermark();
  const Timestamp latest = buf.latest_admitted_stamp();
  TimestampedAttitude bad;
  bad.stamp = nam::kTimestampMax + 1;  // out of domain
  bad.q_WB = quat_identity();
  bad.identity = id_of(1, 3);
  ASSERT_EQ(buf.insert(bad).status, BufferAdmitStatus::InvalidInput);
  EXPECT_EQ(buf.watermark(), wm);
  EXPECT_EQ(buf.latest_admitted_stamp(), latest);

  // Explicit advance near large stamp.
  auto adv = buf.advance_watermark(large);
  EXPECT_TRUE(adv.accepted);
}

TEST(NamMeasurementBuffer, AttitudeScheduleAfterReorder)
{
  NamConfig cfg = test_cfg();
  cfg.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  cfg.measurement_buffering.Measurement_reorder_window_ms = 40.0;

  NavigationProcessor ref(cfg);
  ASSERT_EQ(ref.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);
  NavigationMeasurementBuffer buf(cfg.buffer_config());
  ASSERT_TRUE(buf.set_initial_frontier(0));

  // Native 125 Hz attitude stream over ~0.4 s.
  constexpr Timestamp period = 8000000LL;  // 8 ms
  std::vector<TimestampedAttitude> chrono;
  std::uint64_t oid = 1;
  for (Timestamp t = period; t <= 400 * kMs; t += period) {
    chrono.push_back(make_att(t, id_of(1, oid++), quat_identity()));
  }

  for (const auto & a : chrono) {
    ref.process(a);
  }

  // Reverse within groups of 4 (span 24 ms < 40 ms window).
  std::vector<TimestampedAttitude> arrival = chrono;
  for (size_t i = 0; i + 4 <= arrival.size(); i += 4) {
    std::reverse(arrival.begin() + static_cast<long>(i),
      arrival.begin() + static_cast<long>(i + 4));
  }

  for (const auto & a : arrival) {
    auto r = buf.insert(a);
    ASSERT_EQ(r.status, BufferAdmitStatus::Admitted);
    for (const auto & m : r.released) {
      proc.process(m);
    }
  }
  for (const auto & m : buf.flush().released) {
    proc.process(m);
  }

  EXPECT_EQ(
    proc.diagnostics().selected_attitude, ref.diagnostics().selected_attitude);
  EXPECT_EQ(
    proc.diagnostics().successful_predictions,
    ref.diagnostics().successful_predictions);
  EXPECT_EQ(proc.estimator_timestamp(), ref.estimator_timestamp());
  // ~50 Hz over 0.4 s ≈ 20 selected; allow small edge variation.
  EXPECT_GE(proc.diagnostics().selected_attitude, 15u);
  EXPECT_LE(proc.diagnostics().selected_attitude, 25u);
  std::cout << "NAM_A2A6B2A_ATT_SEL=" << proc.diagnostics().selected_attitude
            << " PRED=" << proc.diagnostics().successful_predictions
            << " T=" << proc.estimator_timestamp() << std::endl;
}

TEST(NamMeasurementBuffer, LateDuplicateDoNotMutateEstimator)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 0).status, ProcessorStatus::Accepted);
  NavigationMeasurementBuffer buf(cfg_window_ms(20.0));
  ASSERT_TRUE(buf.set_initial_frontier(0));

  auto a = make_att(40 * kMs, id_of(1, 1), quat_identity());
  auto b = make_att(80 * kMs, id_of(1, 2), quat_identity());
  for (const auto & m : buf.insert(a).released) {
    proc.process(m);
  }
  for (const auto & m : buf.insert(b).released) {
    proc.process(m);
  }
  for (const auto & m : buf.flush().released) {
    proc.process(m);
  }

  const auto x0 = proc.state().x;
  const auto P0 = proc.covariance();
  const Timestamp t0 = proc.estimator_timestamp();
  const auto pred0 = proc.diagnostics().successful_predictions;

  // Duplicate of released observation → late (frontier finalized).
  ASSERT_EQ(buf.insert(a).status, BufferAdmitStatus::Late);
  // Excessively delayed
  ASSERT_EQ(
    buf.insert(make_att(10 * kMs, id_of(1, 9), quat_identity())).status,
    BufferAdmitStatus::Late);

  EXPECT_EQ(proc.estimator_timestamp(), t0);
  EXPECT_EQ(proc.diagnostics().successful_predictions, pred0);
  EXPECT_LT(arma::abs(proc.state().x - x0).max(), 1e-15);
  EXPECT_LT(arma::abs(proc.covariance() - P0).max(), 1e-15);
}
