// Activation vs. a standing hand gap (#504).
//
// On a position-commanded hand with no grasp servo (p1b, iiwa7_leap ship
// `grasp_controller_type: "none"`) the grip force is the gap between commanded
// and measured finger pose. ResetTargetInitialization() re-seeds the hand target
// from the measurement on every activation, so that gap collapses: the object is
// silently released across a controller switch.
//
// #504 decided (a): the contract stays, and the supported procedure is "activate
// compliance first, then send the closing hand target". This pins the property
// that procedure rests on, in both orders:
//
//     activate -> target   the gap stands
//     target -> activate   the gap collapses
//
// Both in one test: the second is the positive control for the first (a
// controller that never re-seeds would pass "stands"), and they share target,
// measured pose and helpers.
//
// Unlike test_activation_generation_gate.cpp (#196 §3), which pins that a target
// that arrived while inactive is dropped, this target was consumed and is erased
// by the re-seed.
//
// iiwa7_leap because the URDF fixture models it and DemoComplianceController
// will not run its non-E-STOP path model-less; the re-seed is robot-agnostic.
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "max_abs.hpp"
#include "shipped_config_test_fixture.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using integrated_bringup::DemoComplianceController;
using rtc::ControllerOutput;
using rtc::ControllerState;

using integrated_bringup::testfx::kArmDof;
using integrated_bringup::testfx::kArmHome;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::kHandDof;
using integrated_bringup::testfx::MakeIiwa7LeapDeviceConfigs;
using integrated_bringup::testfx::MakeIiwa7LeapState;
using integrated_bringup::testfx::MergeShippedShared;
using integrated_bringup::testfx::SharedIiwa7LeapBuilder;
using integrated_bringup::testfx::SharedIiwa7LeapModelConfig;
using integrated_bringup::testfx::ShippedControllerNode;

const rclcpp_lifecycle::State kInactive(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                        "inactive");

// Every joint differs: an all-zero measured pose would let a command that
// ignored the measurement read back as seeded from it.
constexpr double kFingerRestBase = 0.11;
constexpr double kFingerRestStep = 0.017;

// Target minus measurement, shaped like #504's hardware table. Not uniform, so a
// mixed-up joint order or dropped sign fails.
constexpr std::array<double, 4> kCloseDelta = {0.0025, -0.0393, -0.0917, 0.0461};

// Longer than the hand trajectory, so the gap is converged.
constexpr int kSettleTicks = 600;  // 600 x 2 ms = 1.2 s
constexpr double kTolerance = 1e-6;

double FingerRest(std::size_t i) {
  return kFingerRestBase + kFingerRestStep * static_cast<double>(i);
}

double FingerTarget(std::size_t i) {
  return FingerRest(i) + kCloseDelta[i % kCloseDelta.size()];
}

// Hand parked at the rest pose.
ControllerState MakeGraspingState() {
  ControllerState state = MakeIiwa7LeapState();
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    state.devices[1].positions[i] = FingerRest(i);
  }
  return state;
}

std::unique_ptr<DemoComplianceController> BringUp() {
  const std::string profile = "iiwa7_leap";
  YAML::Node cfg = ShippedControllerNode(profile, "demo_compliance_controller");
  MergeShippedShared(cfg, profile);

  auto ctrl = std::make_unique<DemoComplianceController>("", DemoComplianceController::Gains{});
  ctrl->SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl->SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl->SetControlRate(1.0 / kDt);
  ctrl->LoadConfig(cfg);
  ctrl->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
  return ctrl;
}

// commanded - measured per finger: what the object feels.
using HandGap = std::array<double, static_cast<std::size_t>(kHandDof)>;

HandGap GapOf(const ControllerOutput& out, const ControllerState& state) {
  HandGap gap{};
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    gap[i] = out.devices[1].commands[i] - state.devices[1].positions[i];
  }
  return gap;
}

using integrated_bringup::testfx::MaxAbs;

// Tick the controller `n` times from `iteration`, returning the last output.
ControllerOutput TickFor(DemoComplianceController& ctrl, ControllerState& state, int n,
                         std::uint64_t& iteration) {
  ControllerOutput out{};
  for (int k = 0; k < n; ++k) {
    state.iteration = ++iteration;
    state.t_relative_s = static_cast<double>(iteration) * kDt;
    out = ctrl.Compute(state);
  }
  return out;
}

void SendCloseTarget(DemoComplianceController& ctrl) {
  std::array<double, static_cast<std::size_t>(kHandDof)> target{};
  for (std::size_t i = 0; i < target.size(); ++i) {
    target[i] = FingerTarget(i);
  }
  ctrl.SetDeviceTarget(1, std::span<const double>(target));
}

}  // namespace

// The whole of #504's acceptance in one place: the same close command, applied
// on either side of the activation boundary, is a grasp or is nothing.
TEST(ComplianceActivationHandGap, ReSeedDecidesWhetherTheCloseCommandSurvives) {
  // Supported order: activate, then close.
  HandGap supported{};
  {
    auto ctrl = BringUp();
    ControllerState state = MakeGraspingState();
    std::uint64_t iteration = 0;

    ASSERT_EQ(ctrl->on_activate(kInactive), rtc::RTControllerInterface::CallbackReturn::SUCCESS);

    // Two ticks: the device-1 hold seed waits until the hand is first readable.
    const ControllerOutput seeded = TickFor(*ctrl, state, 2, iteration);
    ASSERT_GT(seeded.num_devices, 1);
    EXPECT_NEAR(MaxAbs(GapOf(seeded, state)), 0.0, kTolerance)
        << "activation left a gap standing — the hold seed did not come from the measurement, "
           "and the rest of this test would be measuring that instead";

    SendCloseTarget(*ctrl);
    const ControllerOutput closed = TickFor(*ctrl, state, kSettleTicks, iteration);
    supported = GapOf(closed, state);
  }

  // Unsupported order: close, then activate.
  HandGap unsupported{};
  double before_reactivation = 0.0;
  {
    auto ctrl = BringUp();
    ControllerState state = MakeGraspingState();
    std::uint64_t iteration = 0;

    ASSERT_EQ(ctrl->on_activate(kInactive), rtc::RTControllerInterface::CallbackReturn::SUCCESS);
    (void)TickFor(*ctrl, state, 2, iteration);

    SendCloseTarget(*ctrl);
    const ControllerOutput closed = TickFor(*ctrl, state, kSettleTicks, iteration);
    before_reactivation = MaxAbs(GapOf(closed, state));

    // The switch. One instance stands for both controllers: the re-seed reads
    // only the measurement.
    ASSERT_EQ(ctrl->on_deactivate(kInactive), rtc::RTControllerInterface::CallbackReturn::SUCCESS);
    ASSERT_EQ(ctrl->on_activate(kInactive), rtc::RTControllerInterface::CallbackReturn::SUCCESS);

    const ControllerOutput after = TickFor(*ctrl, state, 2, iteration);
    unsupported = GapOf(after, state);
  }

  // Positive control: without an opened gap the collapse below is vacuous.
  EXPECT_GT(before_reactivation, 0.01)
      << "the close command never opened a gap, so the collapse below proves nothing";

  // Supported order: the gap stands, joint by joint and with the commanded sign.
  for (std::size_t i = 0; i < supported.size(); ++i) {
    EXPECT_NEAR(supported[i], kCloseDelta[i % kCloseDelta.size()], 1e-4)
        << "finger " << i
        << ": target sent after activation did not hold its gap — the grip this procedure "
           "depends on is not there";
  }

  // Unsupported order: the same command, erased.
  EXPECT_NEAR(MaxAbs(unsupported), 0.0, kTolerance)
      << "activation did NOT collapse a standing hand gap. That is a better world than the one "
         "#504 documents, but the shipped procedure (activate compliance, THEN close) was chosen "
         "because it does — re-open #504 before relaxing this.";

  // The orders must differ: neither check above catches identical sequences.
  EXPECT_GT(MaxAbs(supported), MaxAbs(unsupported) + 0.01)
      << "both orders produced the same hand gap — the activation boundary is not being crossed";
}
