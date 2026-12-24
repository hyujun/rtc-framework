// #469 S1: the pull → compliance-wrench adapter, driven from a known external
// load through the SHIPPED iiwa7_leap profile. Beyond the S0 tests (which pin
// `PullEstimate` itself) it pins what the adapter decides: which components
// become the force half (torque is zero, not synthesised), when a tick is
// WITHHELD, and when `ComplianceFaults::quality_low` is raised
// (compliance-conventions.md §5).
// The load, pinch axis and fingertip rotations: pull_known_load_fixture.hpp.
#include "integrated_bringup/support/compliance_wrench_source.hpp"
#include "pull_known_load_fixture.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <vector>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using integrated_bringup::ComplianceWrenchSource;
using integrated_bringup::ConfigurePullEstimatorWiring;
using integrated_bringup::FromPullEstimate;
using integrated_bringup::PullEstimatorWiring;
using integrated_bringup::VirtualTcpResult;
using integrated_bringup::WrenchSourceVerdict;
namespace fx = integrated_bringup::testfx;

constexpr int kSettleTicks = 1500;

// The virtual TCP: unlike the wrench in every component, so a verdict that
// crossed the two fields would be visible.
const Eigen::Vector3d kApplyPoint(0.34, 0.05, 0.19);

VirtualTcpResult MakeVtcp(const Eigen::Vector3d& p, bool valid = true) {
  VirtualTcpResult v;
  v.world_pose = pinocchio::SE3::Identity();
  v.world_pose.translation() = p;
  v.valid = valid;
  return v;
}

class PullWrenchSource : public ::testing::Test {
 protected:
  void SetUp() override {
    const integrated_bringup::DemoSharedConfig cfg =
        fx::LoadShippedPullProfile(RTC_DEMO_SHARED_CONFIG_DIR);
    ASSERT_NO_THROW(ConfigurePullEstimatorWiring(
        cfg, fx::kPullRateHz, std::span<const std::string>(fx::kPullTipLinks), w_));
    ASSERT_TRUE(w_.enabled());
    ASSERT_EQ(w_.thumb_contact, 0);
  }

  // Settle `load` through the wiring with no grasp detected.
  const rtc::grasp::PullEstimate& Settle(const Eigen::Vector3d& load = fx::kLoad) {
    return fx::RunPullLoad(w_, load, /*grasp_detected=*/false, kSettleTicks);
  }

  // The adapter's verdict with a valid virtual TCP at kApplyPoint.
  WrenchSourceVerdict Verdict() { return FromPullEstimate(w_, MakeVtcp(kApplyPoint)); }

  PullEstimatorWiring w_;
};

// ── 1. The load reaches the pipeline as a wrench, unrotated and un-negated ──
// Three distinct magnitudes, so a swapped or duplicated component cannot
// reproduce the hand-derived P∥L.
TEST_F(PullWrenchSource, KnownLoadBecomesTheWrenchHandedToThePipeline) {
  const rtc::grasp::PullEstimate& est = Settle();
  ASSERT_TRUE(est.valid) << "invalid_reason = " << static_cast<int>(est.invalid_reason);

  const WrenchSourceVerdict v = Verdict();

  EXPECT_TRUE(v.publish);
  EXPECT_FALSE(v.quality_low);
  EXPECT_EQ(v.reason, 0);

  EXPECT_NEAR(v.wrench[0], fx::kExpectedInPlane.x(), 1e-3);
  EXPECT_NEAR(v.wrench[1], fx::kExpectedInPlane.y(), 1e-3);
  EXPECT_NEAR(v.wrench[2], fx::kExpectedInPlane.z(), 1e-3);

  // Torque is a measured zero (the estimator produces no moment). The lever arm
  // here means a synthesised r × f would land far from zero.
  EXPECT_DOUBLE_EQ(v.wrench[3], 0.0);
  EXPECT_DOUBLE_EQ(v.wrench[4], 0.0);
  EXPECT_DOUBLE_EQ(v.wrench[5], 0.0);
  EXPECT_GT(kApplyPoint.norm() * fx::kExpectedInPlane.norm(), 1.0)
      << "the apply point is too close to the origin for the zero-torque check to bite";

  // The application point is the virtual TCP, carried through untouched.
  EXPECT_NEAR((v.p_apply - kApplyPoint).norm(), 0.0, 1e-12);
}

// ── 2. An invalid estimate is WITHHELD, and says why ────────────────────────
// D-A7: withholding is the staleness mechanism. A zero wrench would be a fresh
// sample: no age growth, no §10.6 fade, no `wrench_timeout`.
TEST_F(PullWrenchSource, InvalidEstimateIsWithheldFromThePipeline) {
  Settle();
  ASSERT_TRUE(Verdict().publish) << "precondition";

  // Drop the thumb — a `required_roles` tip — through the real staging path.
  std::array<fx::FtSample, 4> samples = fx::PullLaneSamples(fx::kLoad);
  samples[0].valid = false;
  const rtc::grasp::PullEstimate& est = fx::RunPullTicks(w_, samples, /*grasp_detected=*/false, 10);
  ASSERT_FALSE(est.valid);

  const WrenchSourceVerdict v = Verdict();
  EXPECT_FALSE(v.publish);
  EXPECT_EQ(v.reason,
            static_cast<std::uint8_t>(rtc::grasp::PullInvalidReason::kRequiredContactMissing));
  // The timeout lane owns this fault, not the quality lane.
  EXPECT_FALSE(v.quality_low);
}

// ── 3. A usable estimate with nowhere to put it degrades NOW ────────────────
// An invalid virtual TCP resolves to the identity (finite, wrong origin):
// withhold, and say so without waiting `wrench_timeout`.
TEST_F(PullWrenchSource, InvalidApplicationPointWithholdsAndDegradesImmediately) {
  const rtc::grasp::PullEstimate& est = Settle();
  ASSERT_TRUE(est.valid);

  const WrenchSourceVerdict v = FromPullEstimate(w_, MakeVtcp(kApplyPoint, /*valid=*/false));
  EXPECT_FALSE(v.publish);
  EXPECT_TRUE(v.quality_low);
  // quality_low with reason 0: the pull itself was fine.
  EXPECT_EQ(v.reason, 0);
}

// ── 4. A non-finite application point is caught here, not downstream ────────
// NUM-7: every magnitude comparison is false for NaN, so nothing else on this
// path stops it. A boundary defence: since #316 `ComputeVirtualTcp` fails to
// identity, so the verdict input is constructed directly.
TEST_F(PullWrenchSource, NonFiniteApplicationPointWithholdsAndDegradesImmediately) {
  const rtc::grasp::PullEstimate& est = Settle();
  ASSERT_TRUE(est.valid);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const WrenchSourceVerdict v =
      FromPullEstimate(w_, MakeVtcp(Eigen::Vector3d(kApplyPoint.x(), nan, kApplyPoint.z())));
  EXPECT_FALSE(v.publish);
  EXPECT_TRUE(v.quality_low);
}

// ── 5. A controller configured without this source is silent, not faulted ───
TEST(PullWrenchSourceDisabled, DisabledWiringPublishesNothingAndFaultsNothing) {
  PullEstimatorWiring w;  // never configured → no estimator
  ASSERT_FALSE(w.enabled());

  const WrenchSourceVerdict v = FromPullEstimate(w, MakeVtcp(kApplyPoint));
  EXPECT_FALSE(v.publish);
  EXPECT_FALSE(v.quality_low) << "a source that was never configured must not hold the "
                                 "controller in DEGRADED for its whole life";
  EXPECT_EQ(v.reason, 0);
  for (std::size_t i = 0; i < v.wrench.size(); ++i) {
    EXPECT_DOUBLE_EQ(v.wrench[i], 0.0) << "component " << i;
  }
}

// ── 6. Slip risk degrades the estimate without silencing it ─────────────────
// Grip at 2 N against the same load puts friction utilisation past 1.0; the
// wrench keeps flowing.
TEST_F(PullWrenchSource, SlipRiskRaisesQualityLowButStillPublishes) {
  const rtc::grasp::PullEstimate& est =
      fx::RunPullLoad(w_, fx::kLoad, /*grasp_detected=*/false, kSettleTicks, /*squeeze=*/2.0);
  ASSERT_TRUE(est.valid) << "invalid_reason = " << static_cast<int>(est.invalid_reason);
  ASSERT_TRUE(est.slip_risk) << "utilisation = " << est.max_friction_utilization;

  const WrenchSourceVerdict v = Verdict();
  EXPECT_TRUE(v.publish) << "a slipping grasp still reports the best force it has";
  EXPECT_TRUE(v.quality_low);
}

// ── 7. A saturated tip degrades the estimate too ────────────────────────────
TEST_F(PullWrenchSource, SaturatedTipRaisesQualityLow) {
  Settle();

  // One non-required tip past the 25 N saturation gate; thumb + index still
  // meet `min_valid_contacts: 2`, so only the flag changes.
  std::array<fx::FtSample, 4> samples = fx::PullLaneSamples(fx::kLoad);
  samples[2].force = {30.0F, 0.0F, 0.0F};
  const rtc::grasp::PullEstimate& est = fx::RunPullTicks(w_, samples, /*grasp_detected=*/false, 50);
  ASSERT_TRUE(est.valid) << "invalid_reason = " << static_cast<int>(est.invalid_reason);
  ASSERT_TRUE(est.any_saturated);

  const WrenchSourceVerdict v = Verdict();
  EXPECT_TRUE(v.publish);
  EXPECT_TRUE(v.quality_low);
}

// ── 8. Leakage that could account for the whole signal degrades it ──────────
// `leakage_bound` = Σ|f_n,i|·sin(δθ). Above the estimate the reading could be
// all leakage: 10 N grip, 0.3 N in-plane load, bound ~0.7 N.
TEST_F(PullWrenchSource, LeakageBoundThatSwallowsTheEstimateRaisesQualityLow) {
  // In-plane unit vector: (2,1,2)·(1,-2,0) = 0.
  const Eigen::Vector3d in_plane = Eigen::Vector3d(1.0, -2.0, 0.0).normalized();
  const Eigen::Vector3d faint_load = 0.8 * fx::kPinchNormal + 0.3 * in_plane;

  const rtc::grasp::PullEstimate& est = Settle(faint_load);
  ASSERT_TRUE(est.valid) << "invalid_reason = " << static_cast<int>(est.invalid_reason);
  // Neither other quality input is set, so only the leakage comparison can pass.
  ASSERT_FALSE(est.slip_risk);
  ASSERT_FALSE(est.any_saturated);
  ASSERT_GT(est.leakage_bound, est.magnitude)
      << "fixture no longer puts the estimate under its own leakage bound";

  const WrenchSourceVerdict v = Verdict();
  EXPECT_TRUE(v.publish);
  EXPECT_TRUE(v.quality_low);
}

// ── 9. Exactly one source value: adding one needs a deliberate edit here ────
// (why: the enum's comment in support/compliance_wrench_source.hpp)
TEST(PullWrenchSourceEnum, OnlyTheImplementedSourceIsDeclared) {
  EXPECT_EQ(static_cast<std::uint8_t>(ComplianceWrenchSource::kPullEstimator), 0);
}

}  // namespace
