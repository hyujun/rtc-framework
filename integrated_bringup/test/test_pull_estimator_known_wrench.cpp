// #177 crit#4, consumer half: what the SHIPPED iiwa7_leap profile does with a
// fingertip force lane carrying a known external load. Unlike
// test_pull_estimator_wiring.cpp (inline YAML, identity rotations), this reads
// the resolved per-tip `force_sign` from the shipped demo_shared.yaml, which
// decides which way the arm is pushed. The simulator publishes
// link-on-environment, which matches the estimator, so no inversion may be
// present. Physics, fixture and sim half: pull_known_load_fixture.hpp.
#include "pull_known_load_fixture.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <cstddef>
#include <span>
#include <string>
#include <vector>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using integrated_bringup::ConfigurePullEstimatorWiring;
using integrated_bringup::DemoSharedConfig;
using integrated_bringup::PullEstimatorWiring;
namespace fx = integrated_bringup::testfx;

// Past the one-tick axis lag and the profile's 5 Hz output filter at 500 Hz.
constexpr int kSettleTicks = 1500;

class ShippedPullEstimator : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg_ = fx::LoadShippedPullProfile(RTC_DEMO_SHARED_CONFIG_DIR);
    ASSERT_NO_THROW(ConfigurePullEstimatorWiring(
        cfg_, fx::kPullRateHz, std::span<const std::string>(fx::kPullTipLinks), w_));
    ASSERT_TRUE(w_.enabled()) << "the shipped " << fx::kPullProfile
                              << " profile disabled the estimator";
    ASSERT_EQ(w_.num_contacts, 4);
    // Tips are indexed by this order below: a reordered tip_names must fail here.
    const std::vector<std::string> expected_roles = {"thumb", "index", "middle", "ring"};
    ASSERT_EQ(w_.roles, expected_roles);
    for (int k = 0; k < w_.num_contacts; ++k) {
      ASSERT_EQ(w_.slot[static_cast<std::size_t>(k)], k) << "contact " << k;
    }
    ASSERT_EQ(w_.thumb_contact, 0);
    ASSERT_EQ(w_.normal_source, integrated_bringup::PullPlaneNormalSource::kPinchGeometry);
  }

  DemoSharedConfig cfg_;
  PullEstimatorWiring w_;
};

// The behavioural tests also catch this, but as a vector sign error; this one
// names the file and field.
TEST_F(ShippedPullEstimator, EveryTipPassesTheSimLaneThroughUnchanged) {
  ASSERT_EQ(cfg_.num_pull_contacts, 4);
  for (std::size_t i = 0; i < static_cast<std::size_t>(cfg_.num_pull_contacts); ++i) {
    EXPECT_DOUBLE_EQ(cfg_.pull_contacts[i].force_sign, 1.0)
        << fx::kPullProfile << " tip " << w_.roles[i]
        << ": the simulator publishes link-on-environment contact wrenches and the "
           "estimator sums finger-on-object — the same convention — so this profile "
           "must NOT invert. Re-introducing the historical -1.0 inverts every f_n "
           "gate: that is the 2026-07-22 p1b failure, where a solid grasp published "
           "an all-zero estimate.";
  }
  // The gravity model stays off (baseline subtraction already removes in-plane
  // gravity), else a second term enters the identity under test.
  EXPECT_TRUE(cfg_.pull_estimator_params.gravity_force.isZero(0.0));
}

// Known load → P∥L: sign, frame and magnitude at once.
TEST_F(ShippedPullEstimator, KnownLoadOnTheLaneBecomesItsInPlanePart) {
  const rtc::grasp::PullEstimate& est =
      fx::RunPullLoad(w_, fx::kLoad, /*grasp_detected=*/false, kSettleTicks);

  ASSERT_TRUE(est.valid) << "invalid_reason = " << static_cast<int>(est.invalid_reason);
  EXPECT_EQ(est.valid_contact_count, 3);
  EXPECT_FALSE(est.slip_risk);
  EXPECT_FALSE(est.any_saturated);
  EXPECT_FALSE(est.baseline_applied) << "no grasp edge was raised, so nothing may be subtracted";

  // The observed pinch axis is the one the fixture built.
  EXPECT_NEAR((est.plane_normal - fx::kPinchNormal).norm(), 0.0, 1e-6);

  // Before the output filter: exact up to the float32 lane.
  EXPECT_NEAR(est.force_raw.x(), fx::kExpectedInPlane.x(), 1e-4);
  EXPECT_NEAR(est.force_raw.y(), fx::kExpectedInPlane.y(), 1e-4);
  EXPECT_NEAR(est.force_raw.z(), fx::kExpectedInPlane.z(), 1e-4);

  // What a consumer reads (#469 D-A2), after the 5 Hz Bessel settles.
  EXPECT_NEAR(est.force_filtered.x(), fx::kExpectedInPlane.x(), 1e-3);
  EXPECT_NEAR(est.force_filtered.y(), fx::kExpectedInPlane.y(), 1e-3);
  EXPECT_NEAR(est.force_filtered.z(), fx::kExpectedInPlane.z(), 1e-3);

  // There was an out-of-plane part to remove, else P∥ is untested.
  EXPECT_NEAR(est.force_filtered.dot(fx::kPinchNormal), 0.0, 1e-3);
  EXPECT_GT((fx::kLoad - fx::kExpectedInPlane).norm(), 0.5)
      << "the load is nearly in-plane, so this fixture does not exercise the projection";
}

// The shipped profile subtracts a baseline captured on the grasp rising edge, so
// the deployed estimate is the CHANGE in load.
TEST_F(ShippedPullEstimator, BaselineArmedOnTheGraspEdgeMakesTheEstimateADelta) {
  ASSERT_TRUE(w_.use_baseline) << "the shipped profile no longer subtracts a baseline — "
                                  "this test is asserting the wrong contract";

  const Eigen::Vector3d preload(1.0, 1.0, -2.0);
  const Eigen::Vector3d loaded = preload + fx::kLoad;

  // Settle on the preload with no grasp edge, so nothing is captured yet.
  const rtc::grasp::PullEstimate& before =
      fx::RunPullLoad(w_, preload, /*grasp_detected=*/false, kSettleTicks);
  ASSERT_TRUE(before.valid);
  ASSERT_FALSE(before.baseline_applied);

  // Rising edge: the next valid tick snapshots the preload.
  fx::RunPullLoad(w_, preload, /*grasp_detected=*/true, 1);
  EXPECT_TRUE(w_.estimator->estimate().baseline_applied);

  // The change is the same kLoad, so the expected vector is the same.
  const rtc::grasp::PullEstimate& after =
      fx::RunPullLoad(w_, loaded, /*grasp_detected=*/true, kSettleTicks);
  ASSERT_TRUE(after.valid);
  EXPECT_TRUE(after.baseline_applied);

  EXPECT_NEAR(after.force_raw.x(), fx::kExpectedInPlane.x(), 1e-4);
  EXPECT_NEAR(after.force_raw.y(), fx::kExpectedInPlane.y(), 1e-4);
  EXPECT_NEAR(after.force_raw.z(), fx::kExpectedInPlane.z(), 1e-4);
  EXPECT_NEAR(after.force_filtered.x(), fx::kExpectedInPlane.x(), 1e-3);
  EXPECT_NEAR(after.force_filtered.y(), fx::kExpectedInPlane.y(), 1e-3);
  EXPECT_NEAR(after.force_filtered.z(), fx::kExpectedInPlane.z(), 1e-3);
}

}  // namespace
