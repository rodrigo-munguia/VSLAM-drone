/**
 * NAM-A2a.6b1b: generic phase-preserving MeasurementScheduler.
 * Preserves A2a.6b1 125→50 attitude fixture coverage.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "measurement_scheduler.hpp"
#include "timestamp.hpp"

using nam::MeasurementScheduler;
using nam::Timestamp;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kPeriod50Hz = 20 * kMs;

}  // namespace

TEST(NamMeasurementScheduler, ConfigureInvalidAndUnlimited)
{
  MeasurementScheduler s;
  EXPECT_FALSE(s.configure(-10.0));
  EXPECT_FALSE(s.configure(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(s.configure(std::numeric_limits<double>::infinity()));
  ASSERT_TRUE(s.configure(0.0));
  EXPECT_TRUE(s.is_unlimited());
  EXPECT_TRUE(s.is_eligible(0));
  EXPECT_TRUE(s.is_eligible(123456789012345LL));
  ASSERT_TRUE(s.select(100 * kMs));

  MeasurementScheduler s50;
  ASSERT_TRUE(s50.configure(50.0));
  EXPECT_FALSE(s50.is_unlimited());
  EXPECT_EQ(s50.period_ns(), kPeriod50Hz);
  EXPECT_NEAR(s50.frequency_hz(), 50.0, 1e-12);
}

TEST(NamMeasurementScheduler, PhasePreserving125To50)
{
  MeasurementScheduler s;
  ASSERT_TRUE(s.configure(50.0));
  s.reset(0, true);
  EXPECT_EQ(s.next_eligible(), 20 * kMs);

  std::vector<Timestamp> selected;
  const Timestamp dt_native = 8 * kMs;
  const Timestamp t_end = 10LL * 1000 * kMs;
  for (Timestamp t = 0; t <= t_end; t += dt_native) {
    if (s.is_eligible(t)) {
      ASSERT_TRUE(s.select(t));
      selected.push_back(t);
    }
  }

  ASSERT_GE(selected.size(), 2u);
  EXPECT_EQ(selected[0], 24 * kMs);
  EXPECT_EQ(selected[1], 40 * kMs);
  EXPECT_EQ(selected[2], 64 * kMs);

  const double duration_s =
    static_cast<double>(selected.back() - selected.front()) * 1e-9;
  const double rate =
    (selected.size() - 1) / std::max(1e-12, duration_s);
  std::cout << "NAM_A2A6B1B_SCHED_N=" << selected.size()
            << " rate=" << rate << std::endl;
  EXPECT_NEAR(rate, 50.0, 1.0);

  int n16 = 0, n24 = 0;
  for (size_t i = 1; i < selected.size(); ++i) {
    const Timestamp d = selected[i] - selected[i - 1];
    if (d == 16 * kMs) {
      ++n16;
    } else if (d == 24 * kMs) {
      ++n24;
    }
  }
  EXPECT_GT(n16, 0);
  EXPECT_GT(n24, 0);
  EXPECT_EQ(n16 + n24, static_cast<int>(selected.size() - 1));
}

TEST(NamMeasurementScheduler, NaiveNegativeControlDrifts)
{
  MeasurementScheduler phase;
  ASSERT_TRUE(phase.configure(50.0));
  phase.reset(0, true);

  Timestamp naive_next = 20 * kMs;
  int phase_n = 0, naive_n = 0;
  const Timestamp dt = 8 * kMs;
  const Timestamp t_end = 10LL * 1000 * kMs;
  for (Timestamp t = 0; t <= t_end; t += dt) {
    if (phase.is_eligible(t)) {
      phase.select(t);
      ++phase_n;
    }
    if (t >= naive_next) {
      ++naive_n;
      naive_next = MeasurementScheduler::naive_next_after(t, kPeriod50Hz);
    }
  }
  std::cout << "NAM_A2A6B1B_NAIVE_N=" << naive_n
            << " PHASE_N=" << phase_n << std::endl;
  EXPECT_NE(naive_n, phase_n);
  EXPECT_NEAR(phase_n / 10.0, 50.0, 2.0);
  EXPECT_GT(std::abs(naive_n / 10.0 - 50.0), 5.0);
}

TEST(NamMeasurementScheduler, PayloadIndependentIdenticalSequences)
{
  MeasurementScheduler a, b;
  ASSERT_TRUE(a.configure(50.0));
  ASSERT_TRUE(b.configure(50.0));
  a.reset(1000 * kMs, true);
  b.reset(1000 * kMs, true);
  std::vector<Timestamp> sa, sb;
  for (Timestamp t = 1000 * kMs; t <= 2000 * kMs; t += 8 * kMs) {
    if (a.is_eligible(t)) {
      a.select(t);
      sa.push_back(t);
    }
    if (b.is_eligible(t)) {
      b.select(t);
      sb.push_back(t);
    }
  }
  ASSERT_EQ(sa.size(), sb.size());
  for (size_t i = 0; i < sa.size(); ++i) {
    EXPECT_EQ(sa[i], sb[i]);
  }
}

TEST(NamMeasurementScheduler, UnlimitedPassesAll)
{
  MeasurementScheduler s;
  ASSERT_TRUE(s.configure(0.0));
  s.reset(0, true);
  int n = 0;
  for (Timestamp t = 0; t <= 100 * kMs; t += 7 * kMs) {
    EXPECT_TRUE(s.is_eligible(t));
    ASSERT_TRUE(s.select(t));
    ++n;
  }
  // Same stamp twice still eligible (unlimited; duplicate policy is caller's).
  EXPECT_TRUE(s.is_eligible(50 * kMs));
  EXPECT_EQ(n, 15);
}

TEST(NamMeasurementScheduler, NonDefaultIrregularAndSlower)
{
  MeasurementScheduler s25;
  ASSERT_TRUE(s25.configure(25.0));
  EXPECT_EQ(s25.period_ns(), 40 * kMs);

  MeasurementScheduler s30;
  ASSERT_TRUE(s30.configure(30.0));
  s30.reset(0, false);
  int n = 0;
  for (Timestamp t = 0; t < 1000 * kMs; t += 5 * kMs) {
    if (s30.is_eligible(t)) {
      s30.select(t);
      ++n;
    }
  }
  EXPECT_GT(n, 20);
  EXPECT_LT(n, 40);

  MeasurementScheduler sg;
  ASSERT_TRUE(sg.configure(50.0));
  sg.reset(0, true);
  sg.select(24 * kMs);
  ASSERT_TRUE(sg.is_eligible(224 * kMs));
  sg.select(224 * kMs);
  EXPECT_GT(sg.next_eligible(), 224 * kMs);

  MeasurementScheduler slow;
  ASSERT_TRUE(slow.configure(50.0));
  slow.reset(0, true);
  int ns = 0;
  for (Timestamp t = 0; t <= 1000 * kMs; t += 100 * kMs) {
    if (slow.is_eligible(t)) {
      slow.select(t);
      ++ns;
    }
  }
  EXPECT_GE(ns, 9);
  EXPECT_LE(ns, 11);
}
