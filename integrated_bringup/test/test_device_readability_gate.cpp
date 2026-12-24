// F5 device-readability gate at the binding (issue #236 S7b).
//
// rtc_controller_interface/test/test_device_readability.cpp pins the base
// contract; this file pins that the shipped controllers obey it: the gate sits
// ahead of every read, a silenced tick emits zero-length (not nc0 zeros), the
// hand keeps being commanded, and the E-STOP lane answers like the normal one.
//
// Every controller has an empty urdf_path (arm FK skipped): no robot data, and no
// serial_6dof vacuity (+Z-coaxial joints make gravity / TCP translation
// shape-invariant; compliance-conventions.md §3.3). Only channel counts and
// joint commands are asserted.

#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "integrated_bringup/controllers/demo_joint_controller.hpp"
#include "integrated_bringup/controllers/demo_task_controller.hpp"
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"
#include "integrated_bringup/controllers/hand_sensor_layout.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <type_traits>

namespace {

using integrated_bringup::DemoComplianceController;
using integrated_bringup::DemoJointController;
using integrated_bringup::DemoTaskController;
using integrated_bringup::DemoWbcController;
using rtc::ControllerState;

constexpr int kArmDof = 6;
constexpr int kHandChannels = 10;
constexpr double kDt = 0.002;

// Distinct, non-zero, within the ±2π default clamp: "held at measured" differs
// from "zero" and from every other channel.
double MeasuredArm(std::size_t i) {
  return 0.11 + 0.07 * static_cast<double>(i);
}

double MeasuredHand(std::size_t i) {
  return -0.23 - 0.05 * static_cast<double>(i);
}

// Differs from every measurement (an E-STOP ramp step is observable) and is
// non-zero, so ramping toward safe differs from ramping toward origin (#265 J5).
double SafeArm(std::size_t i) {
  return 1.30 - 0.09 * static_cast<double>(i);
}

// The `arm_dof` key (#340, what makes a narrower device refusable), the
// safe-position list (read by value in the E-STOP ramp assertions) and the
// `fsm:` header. No model_config, so no URDF is parsed.
std::string ArmYamlHead() {
  std::string yaml = "arm_dof: " + std::to_string(kArmDof) + "\nestop:\n  arm_safe_position: [";
  for (int i = 0; i < kArmDof; ++i) {
    yaml += (i ? ", " : "") + std::to_string(SafeArm(static_cast<std::size_t>(i)));
  }
  return yaml + "]\nfsm:\n";
}

// Minimal YAML DemoJointController::LoadConfig accepts.
std::string MinimalJointYaml() {
  return ArmYamlHead() +
         "  contact_stop_release_eps: 0.005\n  contact_stop_lpf_cutoff_hz: 20.0\n"
         "command_type: \"position\"\n";
}

// `hand_channels` defaults to a full-width hand; the #291 tests vary it.
ControllerState MakeState(int arm_channels, int hand_channels = kHandChannels) {
  ControllerState state{};
  state.num_devices = 2;
  state.dt = kDt;
  state.iteration = 1;

  auto& dev0 = state.devices[0];
  dev0.num_channels = arm_channels;
  dev0.valid = true;
  // Only the reported channels carry a measurement; the rest stay 0.0, which is
  // the hazard (an unreported joint reads a finite zero). Filling all 64 would
  // make every gate assertion vacuous.
  for (std::size_t i = 0; i < static_cast<std::size_t>(arm_channels); ++i) {
    dev0.positions[i] = MeasuredArm(i);
  }

  auto& dev1 = state.devices[1];
  dev1.num_channels = hand_channels;
  dev1.valid = true;
  // Same for the hand.
  for (std::size_t i = 0; i < static_cast<std::size_t>(hand_channels); ++i) {
    dev1.positions[i] = MeasuredHand(i);
  }
  return state;
}

// Parked-position assertions shift the arm first, so "this tick's measurement"
// differs from the last readable tick's reference.
constexpr double kArmShift = 0.031;

void ShiftArmMeasurements(ControllerState& state, int channels) {
  for (std::size_t i = 0; i < static_cast<std::size_t>(channels); ++i) {
    state.devices[0].positions[i] = MeasuredArm(i) + kArmShift;
  }
}

// The position reference lanes of a silenced device carry this tick's shifted
// measurement.
template <typename DeviceOut>
void ExpectParkedShifted(const DeviceOut& dev, int channels, double (*measured)(std::size_t),
                         double shift) {
  for (std::size_t i = 0; i < static_cast<std::size_t>(channels); ++i) {
    EXPECT_NEAR(dev.target_positions[i], measured(i) + shift, 1e-9) << "channel " << i;
    EXPECT_NEAR(dev.trajectory_positions[i], measured(i) + shift, 1e-9) << "channel " << i;
  }
}

// arm_dof_ comes from YAML (6), so a narrower device must be refused. Resolving
// it from the device would make every fixture trivially readable.
class DemoJointGateTest : public ::testing::Test {
 protected:
  DemoJointController ctrl_{""};

  void SetUp() override { ASSERT_NO_THROW(ctrl_.LoadConfig(YAML::Load(MinimalJointYaml()))); }

  // One readable tick, which is what latches the hold target from measurement.
  void SeedFromReadableDevice() {
    ControllerState seed = MakeState(kArmDof);
    const auto out = ctrl_.Compute(seed);
    ASSERT_EQ(out.devices[0].num_channels, kArmDof) << "fixture precondition: a full-width device "
                                                       "must NOT be gated";
  }
};

TEST_F(DemoJointGateTest, ANarrowDeviceSilencesTheArm) {
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  // Zero-length, not four zeros: a position command whose unreported joints read
  // 0 means "servo to origin" (§3.7).
  EXPECT_EQ(out.devices[0].num_channels, 0);
  EXPECT_NE(out.devices[0].num_channels, kArmDof - 2)
      << "an nc0-length command is the answer #236 E-8 rejected";
}

TEST_F(DemoJointGateTest, AnUnreportedDeviceSilencesTheArm) {
  SeedFromReadableDevice();

  ControllerState invalid = MakeState(kArmDof);
  invalid.devices[0].valid = false;
  const auto out = ctrl_.Compute(invalid);

  EXPECT_EQ(out.devices[0].num_channels, 0);
}

TEST_F(DemoJointGateTest, TheHandKeepsBeingCommandedWhileTheArmIsSilent) {
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  // §3.7: the hand stays commandable; it self-initialised on the seed tick.
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandChannels); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredHand(i), 1e-9) << "hand channel " << i;
  }
  EXPECT_EQ(out.num_devices, 2);
}

TEST_F(DemoJointGateTest, ASilencedTickReportsTheParkedPositionNotZeros) {
  constexpr int kNarrow = kArmDof - 2;
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kNarrow);
  // Shifted, else a replayed stale reference passes with the fill deleted.
  ShiftArmMeasurements(narrow, kNarrow);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kNarrow); ++i) {
    // This tick's measurement, not robot_computed_ and not 0.
    EXPECT_NEAR(out.devices[0].target_positions[i], MeasuredArm(i) + kArmShift, 1e-9)
        << "channel " << i;
    EXPECT_NEAR(out.devices[0].trajectory_positions[i], MeasuredArm(i) + kArmShift, 1e-9)
        << "channel " << i;
    EXPECT_DOUBLE_EQ(out.devices[0].trajectory_velocities[i], 0.0)
        << "a parked joint is not moving, channel " << i;
  }
}

TEST_F(DemoJointGateTest, ASilencedEstopTickAlsoReportsTheParkedPosition) {
  // The E-STOP lane runs no Fill*, so it owns this fill itself.
  constexpr int kNarrow = kArmDof - 2;
  SeedFromReadableDevice();
  ctrl_.TriggerEstop();

  ControllerState narrow = MakeState(kNarrow);
  ShiftArmMeasurements(narrow, kNarrow);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  ExpectParkedShifted(out.devices[0], kNarrow, MeasuredArm, kArmShift);
}

TEST_F(DemoJointGateTest, TheEstopLaneAnswersTheSameWay) {
  SeedFromReadableDevice();
  ctrl_.TriggerEstop();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  // ComputeEstop must not emit an nc0-length ramp built on unread joints: a
  // q + clamp(q_safe - q) ramp is only meaningful while q is measured (E-8).
  EXPECT_EQ(out.devices[0].num_channels, 0);
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels)
      << "the hand still holds under E-STOP — the gate silences device 0 only";
}

TEST_F(DemoJointGateTest, SelfInitWaitsForAReadableDeviceInsteadOfSeedingZeros) {
  // A narrow first tick must not latch the hold target: unreported joints would
  // latch at 0 permanently (audit J1).
  ControllerState narrow = MakeState(kArmDof - 2);
  const auto gated = ctrl_.Compute(narrow);
  ASSERT_EQ(gated.devices[0].num_channels, 0);

  // The recovered tick seeds the hold from its own measurement.
  ControllerState full = MakeState(kArmDof);
  const auto out = ctrl_.Compute(full);

  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9)
        << "joint " << i << " was seeded from the unreadable tick";
  }
}

TEST_F(DemoJointGateTest, ChannelsPastTheModelHoldTheirMeasuredPosition) {
  // nc0 > arm_dof_ is normal (wire length; the reorder map skips unreferenced
  // names). A fresh zero in the extra channels means "go to origin" (#265 J3).
  SeedFromReadableDevice();

  ControllerState wide = MakeState(kArmDof + 4);
  const auto out = ctrl_.Compute(wide);

  ASSERT_EQ(out.devices[0].num_channels, kArmDof + 4);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "modelled joint " << i;
  }
  for (auto i = static_cast<std::size_t>(kArmDof); i < static_cast<std::size_t>(kArmDof + 4); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "tail channel " << i;
    EXPECT_NE(out.devices[0].commands[i], 0.0) << "tail channel " << i << " went to the origin";
  }
}

TEST_F(DemoJointGateTest, TheEstopRampStaysInsideTheFixedWidthSafePositionArray) {
  // #265 J5: safe_position_ is kDemoJointMaxArmDof wide with only [0, arm_dof_)
  // configured, while nc0 may reach kMaxDeviceChannels. A ramp run to nc0 reads
  // out of range and ramps the tail toward the origin.
  constexpr int kWide = rtc::kMaxDeviceChannels;
  static_assert(kWide > integrated_bringup::kDemoJointMaxArmDof,
                "fixture is vacuous unless the device can out-report safe_position_");

  SeedFromReadableDevice();
  ctrl_.TriggerEstop();

  ControllerState wide = MakeState(kWide);
  const auto out = ctrl_.Compute(wide);

  ASSERT_EQ(out.devices[0].num_channels, kWide);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    const double cmd = out.devices[0].commands[i];
    const double step = (SafeArm(i) - MeasuredArm(i)) * kDt;  // |Δ| < the 2.0 rad/s default
    EXPECT_NEAR(cmd, MeasuredArm(i) + step, 1e-9) << "modelled joint " << i;
  }
  // Everything past the model holds where it is.
  for (auto i = static_cast<std::size_t>(kArmDof); i < static_cast<std::size_t>(kWide); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "tail channel " << i;
  }
  const auto past_safe_array =
      static_cast<std::size_t>(integrated_bringup::kDemoJointMaxArmDof) + 3;
  EXPECT_NEAR(out.devices[0].commands[past_safe_array], MeasuredArm(past_safe_array), 1e-9)
      << "channel " << past_safe_array << " is past safe_position_ entirely";
}

TEST_F(DemoJointGateTest, AWideDeviceIsNotTreatedAsAFault) {
  // A gate written as `nc0 != nv` would DEGRADE every broad state topic.
  SeedFromReadableDevice();

  ControllerState wide = MakeState(kArmDof + 20);
  const auto out = ctrl_.Compute(wide);

  EXPECT_EQ(out.devices[0].num_channels, kArmDof + 20);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_TRUE(std::isfinite(out.devices[0].commands[i]));
  }
}

// demo_task and demo_compliance (#469, its rename-copy) must answer an unreadable
// device exactly as demo_joint does, so one typed fixture drives both. No model:
// ComputeControl early-returns without a TCP frame, where the tail policy must
// hold anyway.

std::string MinimalTaskYaml() {
  return ArmYamlHead() + "  pi_rotation_margin: 0.15\n  contact_stop_release_eps: 0.005\n";
}

// demo_task's config plus the block demo_compliance owns (#469 S2:
// `external_wrench.source` is required), so both share one arm configuration.
std::string MinimalComplianceYaml() {
  return MinimalTaskYaml() + "external_wrench:\n  source: \"pull_estimator\"\n";
}

// kMaxArmDof is per binding (it sizes safe_position_), so a shared constant
// would make the E-STOP static_assert vacuous for one of them.
template <typename Ctrl>
struct GateBindingTraits;

template <>
struct GateBindingTraits<DemoTaskController> {
  static constexpr int kMaxArmDof = integrated_bringup::kDemoTaskMaxArmDof;

  static std::string Yaml() { return MinimalTaskYaml(); }
};

template <>
struct GateBindingTraits<DemoComplianceController> {
  static constexpr int kMaxArmDof = integrated_bringup::kDemoComplianceMaxArmDof;

  static std::string Yaml() { return MinimalComplianceYaml(); }
};

using TaskLikeBindings = ::testing::Types<DemoTaskController, DemoComplianceController>;

// Names the typed suites instead of `/0`, `/1`.
class TaskLikeNames {
 public:
  template <typename Ctrl>
  static std::string GetName(int) {
    return std::is_same_v<Ctrl, DemoTaskController> ? "DemoTask" : "DemoCompliance";
  }
};

template <typename Ctrl>
class TaskLikeGateTest : public ::testing::Test {
 protected:
  static constexpr int kMaxArmDof = GateBindingTraits<Ctrl>::kMaxArmDof;

  Ctrl ctrl_{"", typename Ctrl::Gains{}};

  void SetUp() override {
    ASSERT_NO_THROW(ctrl_.LoadConfig(YAML::Load(GateBindingTraits<Ctrl>::Yaml())));
  }
};

TYPED_TEST_SUITE(TaskLikeGateTest, TaskLikeBindings, TaskLikeNames);

TYPED_TEST(TaskLikeGateTest, ANarrowDeviceSilencesTheArm) {
  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = this->ctrl_.Compute(narrow);

  EXPECT_EQ(out.devices[0].num_channels, 0);
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels)
      << "the hand keeps its own passthrough (§3.7)";
}

TYPED_TEST(TaskLikeGateTest, TheHandKeepsBeingCommandedWhileTheArmIsSilent) {
  // Asserts values, not just the count: a hand lane frozen at its zero-init by
  // the arm gate's early return sends a full-length command to origin (§3.7).
  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = this->ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandChannels); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredHand(i), 1e-9) << "hand channel " << i;
    EXPECT_NE(out.devices[1].commands[i], 0.0) << "hand channel " << i << " commanded to origin";
  }
}

TYPED_TEST(TaskLikeGateTest, ASilencedTickReportsTheParkedPositionNotZeros) {
  constexpr int kNarrow = kArmDof - 2;
  ControllerState narrow = MakeState(kNarrow);
  // Shifted: see ShiftArmMeasurements.
  ShiftArmMeasurements(narrow, kNarrow);
  const auto out = this->ctrl_.Compute(narrow);

  // The log POD is bounded by the device's channel count, so a fresh zero would
  // record the silenced tick as a command to origin.
  ASSERT_EQ(out.devices[0].num_channels, 0);
  ExpectParkedShifted(out.devices[0], kNarrow, MeasuredArm, kArmShift);
}

TYPED_TEST(TaskLikeGateTest, TheEstopLaneAnswersTheSameWay) {
  this->ctrl_.TriggerEstop();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = this->ctrl_.Compute(narrow);

  EXPECT_EQ(out.devices[0].num_channels, 0);
}

TYPED_TEST(TaskLikeGateTest, TheEstopRampStaysInsideTheFixedWidthSafePositionArray) {
  // T8: J5 in this binding.
  constexpr int kWide = rtc::kMaxDeviceChannels;
  static_assert(kWide > TestFixture::kMaxArmDof,
                "fixture is vacuous unless the device can out-report safe_position_");
  this->ctrl_.TriggerEstop();

  ControllerState wide = MakeState(kWide);
  const auto out = this->ctrl_.Compute(wide);

  ASSERT_EQ(out.devices[0].num_channels, kWide);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    const double step = (SafeArm(i) - MeasuredArm(i)) * kDt;
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i) + step, 1e-9) << "modelled joint " << i;
  }
  for (auto i = static_cast<std::size_t>(kArmDof); i < static_cast<std::size_t>(kWide); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "tail channel " << i;
  }
}

// demo_wbc resolves arm_dof_ by the self-init fallback min(nc0, kMaxArmDof), so
// the first readable tick is both seed and resolution.

class DemoWbcGateTest : public ::testing::Test {
 protected:
  DemoWbcController ctrl_{""};

  void SeedFromReadableDevice() {
    ControllerState seed = MakeState(kArmDof);
    const auto out = ctrl_.Compute(seed);
    ASSERT_EQ(out.devices[0].num_channels, kArmDof)
        << "fixture precondition: a full-width device must NOT be gated";
  }
};

TEST_F(DemoWbcGateTest, ANarrowDeviceSilencesTheArm) {
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  EXPECT_EQ(out.devices[0].num_channels, 0);
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels)
      << "the hand keeps its own passthrough (§3.7)";
}

TEST_F(DemoWbcGateTest, TheHandKeepsBeingCommandedWhileTheArmIsSilent) {
  // Values, not just the count. This binding holds the hand from measurement in
  // DrainTargetSlot's deferral.
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  ASSERT_EQ(out.devices[1].num_channels, kHandChannels);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandChannels); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredHand(i), 1e-9) << "hand channel " << i;
  }
}

TEST_F(DemoWbcGateTest, ASilencedTickReportsTheParkedPositionNotZeros) {
  // The publish and log fills both write out0, so one assertion covers both.
  constexpr int kNarrow = kArmDof - 2;
  SeedFromReadableDevice();

  ControllerState narrow = MakeState(kNarrow);
  // Shifted, else a replayed stale reference passes with the fill deleted.
  ShiftArmMeasurements(narrow, kNarrow);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[0].num_channels, 0);
  ExpectParkedShifted(out.devices[0], kNarrow, MeasuredArm, kArmShift);
}

TEST_F(DemoWbcGateTest, TheEstopLaneAnswersTheSameWay) {
  SeedFromReadableDevice();
  ctrl_.TriggerEstop();

  ControllerState narrow = MakeState(kArmDof - 2);
  const auto out = ctrl_.Compute(narrow);

  EXPECT_EQ(out.devices[0].num_channels, 0);
}

TEST_F(DemoWbcGateTest, ChannelsPastTheModelHoldTheirMeasuredPosition) {
  // W6: FSM branches write only [0, arm_dof_).
  SeedFromReadableDevice();

  ControllerState wide = MakeState(kArmDof + 6);
  const auto out = ctrl_.Compute(wide);

  ASSERT_EQ(out.devices[0].num_channels, kArmDof + 6);
  for (auto i = static_cast<std::size_t>(kArmDof); i < static_cast<std::size_t>(kArmDof + 6); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "tail channel " << i;
    EXPECT_NE(out.devices[0].commands[i], 0.0) << "tail channel " << i << " went to the origin";
  }
}

TEST_F(DemoWbcGateTest, TheEstopTailHoldsInsteadOfCommandingTheOrigin) {
  // W7: the ramp is arm_dof_ deep but num_channels is nc0.
  SeedFromReadableDevice();
  ctrl_.TriggerEstop();

  ControllerState wide = MakeState(kArmDof + 6);
  const auto out = ctrl_.Compute(wide);

  ASSERT_EQ(out.devices[0].num_channels, kArmDof + 6);
  for (auto i = static_cast<std::size_t>(kArmDof); i < static_cast<std::size_t>(kArmDof + 6); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "tail channel " << i;
  }
  // safe_position_ is all-zero without LoadConfig: modelled joints ramp toward
  // origin, but an unmodelled channel has no safe position and must stay.
  EXPECT_LT(out.devices[0].commands[0], MeasuredArm(0)) << "modelled joint 0 should be ramping";
}

TEST_F(DemoWbcGateTest, TheDofFallbackCannotReopenTheGateItJustPassed) {
  // The first tick's gate is a plain validity check, then arm_dof_ =
  // min(nc0, kMaxArmDof), never more than what was reported.
  ControllerState first = MakeState(kArmDof);
  const auto seeded = ctrl_.Compute(first);
  EXPECT_EQ(seeded.devices[0].num_channels, kArmDof);

  // From now on a narrower device is refused.
  ControllerState narrow = MakeState(kArmDof - 1);
  EXPECT_EQ(ctrl_.Compute(narrow).devices[0].num_channels, 0);
}

// The same gate on the secondary (hand) axis (#291): hand_dof_ comes from the
// declared joint_state_names while num_channels is the wire length, so a
// mismatch reads unreported fingers as 0. The answer is to silence device 1.
//
// Fixture precondition: without a two-group `topics:` section there is no
// secondary device name, hand_dof_ falls back to min(nc1, kMaxHandDof), and no
// assertion below could fail with the gate deleted.

constexpr int kHandDof = 10;    // declared width (joint_state_names.size())
constexpr int kNarrowHand = 6;  // what the wire actually reports

std::string TopicsTwoGroups() {
  return "topics:\n"
         "  arm:\n    subscribe:\n      - {topic: \"target\", role: \"target\"}\n"
         "  hand:\n    subscribe:\n      - {topic: \"hand_target\", role: \"target\"}\n";
}

std::map<std::string, rtc::DeviceNameConfig> MakeHandDeclaringConfigs() {
  std::map<std::string, rtc::DeviceNameConfig> configs;

  rtc::DeviceNameConfig arm;
  arm.device_name = "arm";
  for (int i = 0; i < kArmDof; ++i) {
    arm.joint_state_names.push_back("a" + std::to_string(i));
  }
  configs["arm"] = std::move(arm);

  // Ten declared finger joints (ur5e_p1b, #291); the device reports six.
  rtc::DeviceNameConfig hand;
  hand.device_name = "hand";
  for (int i = 0; i < kHandDof; ++i) {
    hand.joint_state_names.push_back("h" + std::to_string(i));
  }
  configs["hand"] = std::move(hand);
  return configs;
}

// Every finger command is the measurement of the tick that seeded the hold.
template <typename Output>
void ExpectHandSeededFromMeasured(const Output& out) {
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredHand(i), 1e-9)
        << "finger " << i << " was seeded from the unreadable tick";
  }
}

// ShiftArmMeasurements for the hand.
constexpr double kHandShift = 0.047;

void ShiftHandMeasurements(ControllerState& state, int channels) {
  for (std::size_t i = 0; i < static_cast<std::size_t>(channels); ++i) {
    state.devices[1].positions[i] = MeasuredHand(i) + kHandShift;
  }
}

class DemoJointHandGateTest : public ::testing::Test {
 protected:
  DemoJointController ctrl_{""};

  void SetUp() override {
    ASSERT_NO_THROW(ctrl_.LoadConfig(YAML::Load(MinimalJointYaml() + TopicsTwoGroups())));
    ctrl_.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  }

  // One tick with a hand that reports all ten declared channels.
  void SeedFromReadableHand() {
    ControllerState seed = MakeState(kArmDof, kHandDof);
    const auto out = ctrl_.Compute(seed);
    ASSERT_EQ(out.devices[1].num_channels, kHandDof)
        << "fixture precondition: a full-width hand must NOT be gated";
  }
};

TEST_F(DemoJointHandGateTest, ANarrowHandSilencesTheHand) {
  SeedFromReadableHand();

  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  const auto out = ctrl_.Compute(narrow);

  // Zero-length: neither six zeros nor a six-long command (#291).
  EXPECT_EQ(out.devices[1].num_channels, 0);
  EXPECT_NE(out.devices[1].num_channels, kNarrowHand);
}

TEST_F(DemoJointHandGateTest, TheArmKeepsBeingCommandedWhileTheHandIsSilent) {
  // §3.7 mirrored: the hand's gate must not silence the arm (two flags, not one
  // widened predicate).
  SeedFromReadableHand();

  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[1].num_channels, 0);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof) << "the hand's gate silenced the arm";
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_NEAR(out.devices[0].commands[i], MeasuredArm(i), 1e-9) << "arm joint " << i;
  }
}

TEST_F(DemoJointHandGateTest, ASilencedHandTickReportsTheParkedFingerPositionNotZeros) {
  SeedFromReadableHand();

  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  // Shifted, so a replayed stale reference is distinguishable.
  ShiftHandMeasurements(narrow, kNarrowHand);
  const auto out = ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[1].num_channels, 0);
  // Fresh zeros would log the silenced tick as every finger commanded to origin.
  ExpectParkedShifted(out.devices[1], kNarrowHand, MeasuredHand, kHandShift);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kNarrowHand); ++i) {
    EXPECT_DOUBLE_EQ(out.devices[1].trajectory_velocities[i], 0.0)
        << "a parked finger is not moving, channel " << i;
  }
}

TEST_F(DemoJointHandGateTest, HandSelfInitWaitsForAReadableHandInsteadOfSeedingZeros) {
  // hand_target_initialized_ latches, so a seed poisoned by an unread finger is
  // never re-seeded (#291).
  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  const auto gated = ctrl_.Compute(narrow);
  ASSERT_EQ(gated.devices[1].num_channels, 0);

  ControllerState full = MakeState(kArmDof, kHandDof);
  const auto out = ctrl_.Compute(full);

  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  // Channels [kNarrowHand, kHandDof) are the mutation signal: latched at 0 if
  // the gate is removed.
  ExpectHandSeededFromMeasured(out);
}

// Fingertip force (Fz) into the inference lane, enough to read as hard contact.
void SetFingertipForce(ControllerState& s, int f, float fz) {
  auto& dev1 = s.devices[1];
  dev1.inference_enable[static_cast<std::size_t>(f)] = true;
  const int base =
      f * static_cast<int>(integrated_bringup::kHandInferenceValuesPerFingertipCapacity);
  dev1.inference_data[static_cast<std::size_t>(base)] = 0.0F;      // native contact slot
  dev1.inference_data[static_cast<std::size_t>(base + 1)] = 0.0F;  // Fx
  dev1.inference_data[static_cast<std::size_t>(base + 2)] = 0.0F;  // Fy
  dev1.inference_data[static_cast<std::size_t>(base + 3)] = fz;    // Fz
}

TEST_F(DemoJointHandGateTest, AnUnreadableHandCannotLatchContactStopFromPhantomFingers) {
  // Asserted on the branch: the contact-stop path reads dev1.positions (hold
  // LPF, release gate at a model index) and both feed a latch.
  SeedFromReadableHand();

  // Narrow hand plus hard contact: without the gate, contact_stop latches a hold
  // snapshot with phantom zeros in the last four fingers.
  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  narrow.devices[1].num_inference_groups = 2;
  SetFingertipForce(narrow, 0, 5.0F);
  SetFingertipForce(narrow, 1, 5.0F);
  ASSERT_EQ(ctrl_.Compute(narrow).devices[1].num_channels, 0);

  // Readable again, contact gone: a latched controller replays the frozen hold
  // (only the release gate or E-STOP clears it); an unlatched one does not.
  ControllerState full = MakeState(kArmDof, kHandDof);
  const auto out = ctrl_.Compute(full);

  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredHand(i), 1e-9)
        << "finger " << i << ": contact_stop latched on a tick that could not read the hand";
  }
}

TEST_F(DemoJointHandGateTest, AWideHandIsNotTreatedAsAFault) {
  // A state topic broader than the joint list must not silence the hand.
  SeedFromReadableHand();

  ControllerState wide = MakeState(kArmDof, kHandDof + 4);
  const auto out = ctrl_.Compute(wide);

  EXPECT_EQ(out.devices[1].num_channels, kHandDof + 4);
}

// demo_task / demo_compliance on the secondary axis, same parametrisation.

template <typename Ctrl>
class TaskLikeHandGateTest : public ::testing::Test {
 protected:
  Ctrl ctrl_{"", typename Ctrl::Gains{}};

  void SetUp() override {
    ASSERT_NO_THROW(
        ctrl_.LoadConfig(YAML::Load(GateBindingTraits<Ctrl>::Yaml() + TopicsTwoGroups())));
    ctrl_.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  }

  void SeedFromReadableHand() {
    ControllerState seed = MakeState(kArmDof, kHandDof);
    const auto out = ctrl_.Compute(seed);
    ASSERT_EQ(out.devices[1].num_channels, kHandDof)
        << "fixture precondition: a full-width hand must NOT be gated";
  }
};

TYPED_TEST_SUITE(TaskLikeHandGateTest, TaskLikeBindings, TaskLikeNames);

TYPED_TEST(TaskLikeHandGateTest, ANarrowHandSilencesTheHand) {
  this->SeedFromReadableHand();

  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  const auto out = this->ctrl_.Compute(narrow);

  EXPECT_EQ(out.devices[1].num_channels, 0);
  EXPECT_EQ(out.devices[0].num_channels, kArmDof) << "the hand's gate silenced the arm";
}

TYPED_TEST(TaskLikeHandGateTest, ASilencedHandTickReportsTheParkedFingerPositionNotZeros) {
  this->SeedFromReadableHand();

  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  ShiftHandMeasurements(narrow, kNarrowHand);
  const auto out = this->ctrl_.Compute(narrow);

  ASSERT_EQ(out.devices[1].num_channels, 0);
  ExpectParkedShifted(out.devices[1], kNarrowHand, MeasuredHand, kHandShift);
}

TYPED_TEST(TaskLikeHandGateTest, HandSelfInitWaitsForAReadableHandInsteadOfSeedingZeros) {
  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  ASSERT_EQ(this->ctrl_.Compute(narrow).devices[1].num_channels, 0);

  ControllerState full = MakeState(kArmDof, kHandDof);
  const auto out = this->ctrl_.Compute(full);

  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  ExpectHandSeededFromMeasured(out);
}

class DemoWbcHandGateTest : public ::testing::Test {
 protected:
  DemoWbcController ctrl_{""};

  void SetUp() override {
    ASSERT_NO_THROW(ctrl_.LoadConfig(YAML::Load(TopicsTwoGroups())));
    ctrl_.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  }
};

TEST_F(DemoWbcHandGateTest, TheDeferGuardWaitsForAReadableHandNotMerelyAValidOne) {
  // DrainTargetSlot's self-init defers until every device is readable, not merely
  // `valid`: a partial hand would latch targets[1] and the posture reference
  // (SeedHoldFromMeasured) with phantom zeros, with no re-seed.
  ControllerState narrow = MakeState(kArmDof, kNarrowHand);
  const auto gated = ctrl_.Compute(narrow);
  EXPECT_EQ(gated.devices[1].num_channels, 0);

  ControllerState full = MakeState(kArmDof, kHandDof);
  const auto out = ctrl_.Compute(full);

  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  ExpectHandSeededFromMeasured(out);
}

}  // namespace
