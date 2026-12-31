// Fingertip force delta-spike guard (FingertipForceGuard), which decides what the
// contact_stop force LPF is fed (the raw force is never touched). Controller tests pin the
// wiring; these pin the laws.
//
// The allocation counter is TU-global: the guard is header-only, so every heap touch is
// visible here (rtc_base ScopedNoMalloc sees Eigen only).

#include "integrated_bringup/controllers/fingertip_force_guard.hpp"
#include "rtc_base/testing/aligned_new_overrides.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>

namespace {

std::atomic<std::size_t> g_alloc_count{0};

}  // namespace

void* operator new(std::size_t size) {
  g_alloc_count.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(size))
    return p;
  throw std::bad_alloc();
}

void* operator new[](std::size_t size) {
  g_alloc_count.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(size))
    return p;
  throw std::bad_alloc();
}

void operator delete(void* p) noexcept {
  std::free(p);
}

void operator delete[](void* p) noexcept {
  std::free(p);
}

void operator delete(void* p, std::size_t) noexcept {
  std::free(p);
}

void operator delete[](void* p, std::size_t) noexcept {
  std::free(p);
}

RTC_TESTING_DEFINE_ALIGNED_NEW(g_alloc_count.fetch_add(1, std::memory_order_relaxed),
                               static_cast<void>(0));

namespace {

using integrated_bringup::FingertipForceGuard;
using integrated_bringup::FingertipForceGuardConfig;

// Production p1b values (integrated_bringup/config/ur5e_p1b/controllers/*.yaml).
constexpr FingertipForceGuardConfig kCfg{/*delta_max_n=*/4.0, /*max_hold_ticks=*/2};

std::array<double, 3> Fz(double fz) {
  return {0.0, 0.0, fz};
}

// Law 1: the first finite triplet is accepted as-is; rejecting it would leave
// the filter on the safe zero while the sensor reports a load.
TEST(FingertipForceGuard, FirstFiniteTripletIsAccepted) {
  FingertipForceGuard guard;
  EXPECT_FALSE(guard.primed());
  const auto r = guard.Apply({1.0, -2.0, 50.0}, kCfg);
  EXPECT_FALSE(r.rejected);
  EXPECT_DOUBLE_EQ(r.value[0], 1.0);
  EXPECT_DOUBLE_EQ(r.value[1], -2.0);
  // With no base, "large" is meaningless.
  EXPECT_DOUBLE_EQ(r.value[2], 50.0);
  EXPECT_TRUE(guard.primed());
}

// Law 2: in-band motion passes through and re-bases, so a slow ramp of any size
// is never rejected.
TEST(FingertipForceGuard, InBandChangeIsAcceptedAndRebasesTheGuard) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.0), kCfg);
  double fz = 0.0;
  for (int i = 0; i < 10; ++i) {
    fz += 3.9;  // just under the 4 N threshold, every tick
    const auto r = guard.Apply(Fz(fz), kCfg);
    EXPECT_FALSE(r.rejected) << "tick " << i;
    EXPECT_DOUBLE_EQ(r.value[2], fz);
    EXPECT_DOUBLE_EQ(guard.last_accepted()[2], fz);
  }
  EXPECT_DOUBLE_EQ(guard.last_accepted()[2], 39.0);
}

// Law 3: one out-of-band axis holds the whole triplet (never a mix of epochs).
TEST(FingertipForceGuard, OneAxisOverThresholdHoldsAllThreeAxes) {
  FingertipForceGuard guard;
  (void)guard.Apply({0.5, -0.5, 0.02}, kCfg);
  const auto r = guard.Apply({0.6, -0.4, 6.4}, kCfg);
  EXPECT_TRUE(r.rejected);
  EXPECT_DOUBLE_EQ(r.value[0], 0.5);
  EXPECT_DOUBLE_EQ(r.value[1], -0.5);
  EXPECT_DOUBLE_EQ(r.value[2], 0.02);
  // Law 5: the base is unchanged, so the spike cannot re-baseline the guard.
  EXPECT_DOUBLE_EQ(guard.last_accepted()[2], 0.02);
}

// Law 4 + 6: a second spike tick is compared against the same base, not the
// previous raw sample (|6.06 - 6.41| < 4 would accept the tail). The shape of
// the 260730_1017 index/ring fz spikes.
TEST(FingertipForceGuard, SecondSpikeTickIsComparedAgainstLastAcceptedNotPreviousRaw) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.02), kCfg);
  const auto t1 = guard.Apply(Fz(6.406), kCfg);
  const auto t2 = guard.Apply(Fz(6.058), kCfg);
  EXPECT_TRUE(t1.rejected);
  EXPECT_TRUE(t2.rejected);
  EXPECT_DOUBLE_EQ(t1.value[2], 0.02);
  EXPECT_DOUBLE_EQ(t2.value[2], 0.02);
  EXPECT_EQ(guard.consecutive_rejections(), 2);

  // Law 5: the true value is accepted immediately; no drift toward the spike.
  const auto t3 = guard.Apply(Fz(0.04), kCfg);
  EXPECT_FALSE(t3.rejected);
  EXPECT_DOUBLE_EQ(t3.value[2], 0.04);
  EXPECT_EQ(guard.consecutive_rejections(), 0);
}

// Escape hatch: a sustained genuine contact step is out of band every tick, and
// holding forever would keep contact_stop from firing. After max_hold_ticks the
// sensor wins.
TEST(FingertipForceGuard, SustainedStepEscapesAfterHoldCap) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.0), kCfg);
  EXPECT_TRUE(guard.Apply(Fz(6.0), kCfg).rejected);
  EXPECT_TRUE(guard.Apply(Fz(6.0), kCfg).rejected);
  const auto accepted = guard.Apply(Fz(6.0), kCfg);
  EXPECT_FALSE(accepted.rejected) << "a sustained step must not be rejected forever";
  EXPECT_DOUBLE_EQ(accepted.value[2], 6.0);
  EXPECT_DOUBLE_EQ(guard.last_accepted()[2], 6.0);
  // Base moved with it: the next in-band tick is not a fresh spike.
  EXPECT_FALSE(guard.Apply(Fz(6.1), kCfg).rejected);
}

// max_hold_ticks = 0 disables the delta hold (the documented way to turn the
// delta arm off). Non-finite rejection survives it.
TEST(FingertipForceGuard, ZeroHoldCapDisablesDeltaHold) {
  const FingertipForceGuardConfig cfg{4.0, 0};
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.0), cfg);
  const auto r = guard.Apply(Fz(6.4), cfg);
  EXPECT_FALSE(r.rejected);
  EXPECT_DOUBLE_EQ(r.value[2], 6.4);
}

// Law 6/7: a non-finite sample would poison an IIR delay line permanently, so it
// is rejected every tick with no escape.
TEST(FingertipForceGuard, NanIsRejectedAndNeverEscapesTheHoldCap) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(1.0), kCfg);
  for (int i = 0; i < 10; ++i) {
    const auto r = guard.Apply({std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}, kCfg);
    EXPECT_TRUE(r.rejected) << "tick " << i;
    EXPECT_TRUE(std::isfinite(r.value[0])) << "tick " << i;
    EXPECT_DOUBLE_EQ(r.value[2], 1.0) << "tick " << i;
  }
  EXPECT_DOUBLE_EQ(guard.last_accepted()[2], 1.0);
  EXPECT_FALSE(guard.Apply(Fz(1.5), kCfg).rejected);
}

TEST(FingertipForceGuard, InfIsRejectedAndNeverEscapesTheHoldCap) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(1.0), kCfg);
  for (int i = 0; i < 10; ++i) {
    const auto r = guard.Apply({0.0, 0.0, std::numeric_limits<double>::infinity()}, kCfg);
    EXPECT_TRUE(r.rejected) << "tick " << i;
    EXPECT_DOUBLE_EQ(r.value[2], 1.0) << "tick " << i;
  }
  const auto neg = guard.Apply({0.0, -std::numeric_limits<double>::infinity(), 0.0}, kCfg);
  EXPECT_TRUE(neg.rejected);
  EXPECT_DOUBLE_EQ(neg.value[2], 1.0);
  EXPECT_DOUBLE_EQ(guard.last_accepted()[2], 1.0);
}

// Law 9: before the first finite sample the guard reports the safe zero.
TEST(FingertipForceGuard, NonFiniteBeforeFirstAcceptGivesSafeZero) {
  FingertipForceGuard guard;
  const auto r = guard.Apply(
      {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 3.0},
      kCfg);
  EXPECT_TRUE(r.rejected);
  EXPECT_FALSE(guard.primed());
  EXPECT_DOUBLE_EQ(r.value[0], 0.0);
  EXPECT_DOUBLE_EQ(r.value[1], 0.0);
  EXPECT_DOUBLE_EQ(r.value[2], 0.0);

  // Still unprimed: the first finite triplet is accepted whole.
  const auto first = guard.Apply(Fz(9.0), kCfg);
  EXPECT_FALSE(first.rejected);
  EXPECT_DOUBLE_EQ(first.value[2], 9.0);
}

// A dropout drops the base with it: a 5 N base against a 0.2 N return would hold
// the stale value indefinitely and seed the LPF from it.
TEST(FingertipForceGuard, InvalidateMakesTheNextSampleAFirstSample) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(5.0), kCfg);
  guard.Invalidate();
  EXPECT_FALSE(guard.primed());
  EXPECT_EQ(guard.consecutive_rejections(), 0);

  const auto r = guard.Apply(Fz(0.2), kCfg);
  EXPECT_FALSE(r.rejected) << "re-entry after a dropout is a first sample";
  EXPECT_DOUBLE_EQ(r.value[2], 0.2);
}

// Exclusive threshold: exactly 4.0 N is accepted, 4.0 + eps is not.
TEST(FingertipForceGuard, ThresholdIsExclusive) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.0), kCfg);
  EXPECT_FALSE(guard.Apply(Fz(4.0), kCfg).rejected);

  FingertipForceGuard other;
  (void)other.Apply(Fz(0.0), kCfg);
  EXPECT_TRUE(other.Apply(Fz(4.0 + 1e-9), kCfg).rejected);
}

// RT-1: runs inside the RT tick. Covers accept, reject, escape and non-finite.
TEST(FingertipForceGuard, ApplyDoesNotAllocate) {
  FingertipForceGuard guard;
  (void)guard.Apply(Fz(0.0), kCfg);  // warm up any lazy state before counting

  const std::size_t before = g_alloc_count.load(std::memory_order_relaxed);
  for (int i = 0; i < 1000; ++i) {
    (void)guard.Apply(Fz(0.01 * static_cast<double>(i % 3)), kCfg);  // accept
    (void)guard.Apply(Fz(6.4), kCfg);                                // reject
    (void)guard.Apply(Fz(6.4), kCfg);                                // reject
    (void)guard.Apply(Fz(6.4), kCfg);                                // escape-accept
    (void)guard.Apply({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, kCfg);
    guard.Invalidate();
    (void)guard.Apply(Fz(0.0), kCfg);
  }
  EXPECT_EQ(g_alloc_count.load(std::memory_order_relaxed), before)
      << "FingertipForceGuard::Apply allocated on the RT path";
}

}  // namespace
