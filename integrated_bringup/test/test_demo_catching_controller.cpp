// DemoCatchingController. What the suite pins:
//   1. The arm is HELD (the E-8 sim-only argument): bit-exact over many ticks while the
//      measurement MOVES, so a controller tracking the measurement cannot pass.
//   2. The hand step reaches the wire UNSHAPED: clamp(target), bit for bit, from the accepting
//      tick (the CM half, copy without clamp/filter, is pinned in test_rt_loop_pipeline). A
//      shaped step would make a hand-step measurement measure the controller.
//   3. The refusals refuse: non-sim backend, hand target with the diagnostic off, any arm target.
//   4. A target queued while Inactive does not leak into the next activation.
//
// Device-readability and gate-closure assertions live here, not in the shared per-controller
// suites (agent_docs/sensor-matrix.md, compliance · catching row): test_device_readability_gate
// covers the E-STOP safe-position ramp, which this controller does not have (no E-STOP hook, E-8),
// and no momentum observer is registered. Both apply once the controller runs that law.

#include "catching_cloud_fixture.hpp"
#include "csv_log_fixture.hpp"
#include "integrated_bringup/controllers/demo_catching_controller.hpp"
#include "integrated_bringup/support/bringup_logging.hpp"
#include "integrated_bringup/support/controller_log_registration.hpp"
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_controllers/catching/catch_pose_ik.hpp"
#include "rtc_controllers/catching/catch_pose_ik_params.hpp"
#include "rtc_controllers/catching/catching_params.hpp"
#include "rtc_controllers/catching/mpc_segment_core.hpp"
#include "rtc_controllers/catching/planner_params.hpp"
#include "rtc_controllers/catching/unit_speed.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "shipped_catching_bringup_fixture.hpp"
#include "shipped_config_test_fixture.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

namespace {

using integrated_bringup::DemoCatchingController;
using integrated_bringup::kCatchingHandDeviceIdx;
using rtc::ControllerOutput;
using rtc::ControllerState;

constexpr auto kSuccess = DemoCatchingController::CallbackReturn::SUCCESS;
constexpr auto kFailure = DemoCatchingController::CallbackReturn::FAILURE;
constexpr int kArmDof = 6;
/// The shipped `control_rate` of both catching profiles; stated because the validator needs a rate
/// before the config is parsed (a change shows as a discretisation warning below).
constexpr double kShippedControlRateHz = 500.0;
constexpr int kHandDof = 4;
constexpr double kHandLower = -1.0;
constexpr double kHandUpper = 1.0;

/// A 4-joint hand profile: every joint cages; q_close is inside the limits, so a clamp only fires
/// when a test asks for one.
std::string MinimalYaml(bool hand_step) {
  return std::string(R"(
command_type: "position"
diagnostic:
  hand_step: )") +
         (hand_step ? "true" : "false") + R"(
catching:
  io:
    expected_frame: "world"
    n_min: 7
    t_stale: 0.2
    future_tol: 0.01
    horizon_min: 0.3
    track:
      eval_offset: 0.05
  prediction:
    dt_expected: 0.05
  sim:
    io:
      future_tol: 0.2
  reference:
    provisional: true
    omega: 10.0
    zeta: 1.0
    v_max: 2.0
    a_max: 15.0
  joint_cmd:
    accel_constraint: dynamic
    K_p: 20.0
    K_a: 8.0
    K_n: 1.0
    w_task: 1.0
    w_a: 0.5
    w_arm: 0.01
    w_smooth: 0.001
    damping_sq: 0.0001
    qp:
      max_iter: 20
    lag:
      provisional: false
      T_arm: 0.0
  supervisor:
    track_err_abort: 0.3
    n_qp: 3
    deadline:
      provisional: false
  robot:
    arm:
      limit_margin: 0.05
    hand:
      provisional: true
      rho_eps: 0.02
      q_open:  [0.0, 0.0, 0.0, 0.0]
      q_pre:   [0.1, 0.1, 0.1, 0.1]
      q_close: [0.6, 0.6, 0.6, 0.6]
      caging_mask: [true, true, true, true]
      eta_close: 0.9
      T_close_e2e: TBD
topics:
  arm:
    subscribe:
      - topic: "arm/joint_goal"
        role: "target"
  hand:
    subscribe:
      - topic: "hand/joint_goal"
        role: "target"
)";
}

/// The same profile with the consumed subset resolved, i.e. armable (`planner.*` stays TBD, as
/// shipped, and does not block).
std::string ClearedYaml(bool hand_step) {
  std::string yaml = MinimalYaml(hand_step);
  // EVERY occurrence: one provisional flag left behind still refuses a real arm.
  const auto replace = [&yaml](std::string_view from, std::string_view to) {
    std::size_t at = 0;
    while ((at = yaml.find(from, at)) != std::string::npos) {
      yaml.replace(at, from.size(), to);
      at += to.size();
    }
  };
  replace("provisional: true", "provisional: false");
  replace("T_close_e2e: TBD", "T_close_e2e: 0.28");
  return yaml;
}

std::map<std::string, rtc::DeviceNameConfig> MakeConfigs(const std::string& arm_backend,
                                                         const std::string& hand_backend) {
  std::map<std::string, rtc::DeviceNameConfig> configs;

  rtc::DeviceNameConfig arm;
  arm.device_name = "arm";
  arm.joint_state_names = {"a0", "a1", "a2", "a3", "a4", "a5"};
  if (!arm_backend.empty()) {
    rtc::DeviceBackendBinding b;
    b.type = arm_backend;
    b.state_topic = "/arm/joint_states";
    b.command_topic = "/arm/joint_command";
    arm.backend = b;
  }
  configs["arm"] = std::move(arm);

  rtc::DeviceNameConfig hand;
  hand.device_name = "hand";
  hand.joint_state_names = {"h0", "h1", "h2", "h3"};
  rtc::DeviceJointLimits limits;
  limits.position_lower = {kHandLower, kHandLower, kHandLower, kHandLower};
  limits.position_upper = {kHandUpper, kHandUpper, kHandUpper, kHandUpper};
  hand.joint_limits = limits;
  if (!hand_backend.empty()) {
    rtc::DeviceBackendBinding b;
    b.type = hand_backend;
    b.state_topic = "/hand/joint_states";
    b.command_topic = "/hand/joint_command";
    hand.backend = b;
  }
  configs["hand"] = std::move(hand);

  return configs;
}

/// Fully reported state. `bias` shifts every measured position so a caller can
/// make the measurement move between ticks.
ControllerState MakeState(double bias = 0.0, int hand_channels = kHandDof) {
  ControllerState state{};
  state.num_devices = 2;
  state.dt = 0.002;
  state.iteration = 1;

  auto& dev0 = state.devices[0];
  dev0.num_channels = kArmDof;
  dev0.valid = true;
  dev0.hole_mask = 0;
  for (int i = 0; i < kArmDof; ++i) {
    dev0.positions[static_cast<std::size_t>(i)] = 0.1 * static_cast<double>(i + 1) + bias;
  }

  auto& dev1 = state.devices[1];
  dev1.num_channels = hand_channels;
  dev1.valid = true;
  dev1.hole_mask = 0;
  for (int i = 0; i < hand_channels; ++i) {
    dev1.positions[static_cast<std::size_t>(i)] = 0.05 * static_cast<double>(i + 1) + bias;
  }

  return state;
}

/// Bring a controller up the way the CM does, minus the lifecycle node.
void BringUp(DemoCatchingController& ctrl, bool hand_step = true) {
  ctrl.LoadConfig(YAML::Load(MinimalYaml(hand_step)));
  ctrl.SetDeviceNameConfigs(MakeConfigs("mujoco_native", "mujoco_native"));
}

/// Bit-exact `got[i] == want[i]` over the first `n` joints.
template <class Got, class Want>
void ExpectJointsEq(const Got& got, const Want& want, int n, const std::string& why) {
  for (int i = 0; i < n; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    EXPECT_EQ(got[idx], want[idx]) << why << " (joint " << i << ")";
  }
}

TEST(DemoCatchingController, ArmCommandIsLatchedOnTheFirstTickAndNeverMovesAgain) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);

  const ControllerOutput first = ctrl.Compute(MakeState(0.0));
  ASSERT_EQ(first.devices[0].num_channels, kArmDof);

  // The measurement drifts; the command must not follow (fails on tick 2 if it tracks).
  for (int tick = 1; tick < 50; ++tick) {
    const ControllerOutput out = ctrl.Compute(MakeState(0.01 * static_cast<double>(tick)));
    ASSERT_EQ(out.devices[0].num_channels, kArmDof) << "tick " << tick;
    ExpectJointsEq(out.devices[0].commands, first.devices[0].commands, kArmDof,
                   "arm joint moved on tick " + std::to_string(tick));
  }
}

TEST(DemoCatchingController, ArmLatchSeedsFromTheFirstREADABLETickNotTheFirstTick) {
  // Latching from an unreadable device would freeze unreported joints at 0, permanently.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);

  ControllerState blind = MakeState(0.0);
  blind.devices[0].valid = false;
  const ControllerOutput silent = ctrl.Compute(blind);
  EXPECT_EQ(silent.devices[0].num_channels, 0) << "an unreadable arm must be silenced, not zeroed";

  const ControllerState good = MakeState(0.5);
  const ControllerOutput out = ctrl.Compute(good);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  ExpectJointsEq(out.devices[0].commands, good.devices[0].positions, kArmDof, "joint mismatch");
}

TEST(DemoCatchingController, SilencedTickReportsThePARKEDPositionNotZeros) {
  // The log lane is sized by the DEVICE channel count: an untouched row reads as an origin command.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);

  ControllerState blind = MakeState(0.0);
  blind.devices[0].valid = false;
  blind.devices[1].valid = false;
  const ControllerOutput out = ctrl.Compute(blind);

  ExpectJointsEq(out.devices[0].trajectory_positions, blind.devices[0].positions, kArmDof,
                 "joint mismatch");
}

TEST(DemoCatchingController, AWideDeviceIsNotAFault) {
  // More channels than the model covers is a legal device, not a gate closure.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  ControllerState wide = MakeState(0.0, kHandDof + 2);
  wide.devices[1].positions[kHandDof] = 0.9;
  wide.devices[1].positions[kHandDof + 1] = 0.9;

  const ControllerOutput out = ctrl.Compute(wide);
  EXPECT_EQ(out.devices[1].num_channels, kHandDof + 2);
}

TEST(DemoCatchingController, AWideDeviceWithHolesIsLatchedOnlyUpToTheFirstHole) {
  // `readable` vouches for [0, dof) only; slots past it that no message wrote read 0.0, and this
  // latch never re-seeds.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  ControllerState holed = MakeState(0.0, kHandDof + 2);
  holed.devices[1].positions[kHandDof] = 0.0;      // never written
  holed.devices[1].positions[kHandDof + 1] = 0.0;  // never written
  holed.devices[1].hole_mask =
      (1ULL << static_cast<unsigned>(kHandDof)) | (1ULL << static_cast<unsigned>(kHandDof + 1));

  const ControllerOutput out = ctrl.Compute(holed);
  EXPECT_EQ(out.devices[1].num_channels, kHandDof)
      << "a never-written slot was latched and is now commanded every tick";
}

TEST(DemoCatchingController, AcceptedStepIsCommandedBitExactFromTheAcceptingTick) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  static_cast<void>(ctrl.Compute(MakeState(0.0)));  // latch the holds

  const std::array<double, kHandDof> target{0.123456789, -0.25, 0.5, 0.75};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(target));

  // Every tick from the first drain onward: exactly the target, and nothing
  // between it and the previous hold.
  for (int tick = 0; tick < 5; ++tick) {
    const ControllerOutput out = ctrl.Compute(MakeState(0.0));
    ASSERT_EQ(out.devices[1].num_channels, kHandDof) << "tick " << tick;
    ExpectJointsEq(out.devices[1].commands, target, kHandDof,
                   "hand joint was shaped on tick " + std::to_string(tick));
  }
  EXPECT_EQ(ctrl.GetHandStepAppliedCount(), 1U);
}

TEST(DemoCatchingController, OutOfRangeStepIsClampedOnTheWireAndRawInTheGoalLane) {
  // The CM does not clamp, so this controller does. The goal lane keeps the raw ask, so the CSV
  // shows the clamp.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  static_cast<void>(ctrl.Compute(MakeState(0.0)));

  const std::array<double, kHandDof> target{5.0, -5.0, 0.5, -0.5};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(target));
  const ControllerOutput out = ctrl.Compute(MakeState(0.0));

  EXPECT_EQ(out.devices[1].commands[0], kHandUpper);
  EXPECT_EQ(out.devices[1].commands[1], kHandLower);
  EXPECT_EQ(out.devices[1].commands[2], 0.5);
  EXPECT_EQ(out.devices[1].commands[3], -0.5);

  EXPECT_EQ(out.devices[1].goal_positions[0], 5.0);
  EXPECT_EQ(out.devices[1].goal_positions[1], -5.0);
}

TEST(DemoCatchingController, HandHoldsItsActivationPoseUntilAStepArrives) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const ControllerState seed = MakeState(0.0);
  static_cast<void>(ctrl.Compute(seed));

  const ControllerOutput out = ctrl.Compute(MakeState(0.3));
  ExpectJointsEq(out.devices[1].commands, seed.devices[1].positions, kHandDof, "joint mismatch");
}

TEST(DemoCatchingController, ATaskGoalOnTheHandIsRefusedRatherThanSteppedAsJoints) {
  // The base's default SetDeviceTaskTarget forwards to SetDeviceTarget: without an override the
  // Cartesian numbers land in the first six HAND JOINTS, limit warning skipped.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const ControllerState seed = MakeState(0.0);
  static_cast<void>(ctrl.Compute(seed));

  rtc_msgs::msg::RobotTarget msg;
  msg.goal_type = "task";
  msg.task_target = {0.4, -0.2, 0.6, 0.0, 1.57, 0.0};
  ctrl.DeliverTargetMessage("hand", kCatchingHandDeviceIdx, msg);
  const ControllerOutput out = ctrl.Compute(MakeState(0.0));

  EXPECT_EQ(ctrl.GetTaskTargetRejectCount(), 1U);
  EXPECT_EQ(ctrl.GetHandStepAppliedCount(), 0U);
  ExpectJointsEq(out.devices[1].commands, seed.devices[1].positions, kHandDof,
                 "a Cartesian pose value reached hand joint");
}

TEST(DemoCatchingController, AShortHandGoalIsRefusedRatherThanHalfApplied) {
  // No persistent target row (the overlay covers [0, width), the rest is the activation latch),
  // so a short goal would snap the other joints back, unshaped.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  static_cast<void>(ctrl.Compute(MakeState(0.0)));

  const std::array<double, kHandDof> full{0.11, 0.22, 0.33, 0.44};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(full));
  static_cast<void>(ctrl.Compute(MakeState(0.0)));

  const std::array<double, 2> partial{0.9, 0.9};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(partial));
  const ControllerOutput out = ctrl.Compute(MakeState(0.0));

  EXPECT_EQ(ctrl.GetHandTargetWidthRejectCount(), 1U);
  EXPECT_EQ(ctrl.GetHandStepAppliedCount(), 1U) << "the short goal was applied";
  ExpectJointsEq(out.devices[1].commands, full, kHandDof, "hand joint left the previous step");
}

TEST(DemoCatchingController, HandStepIsRefusedWhenTheDiagnosticFlagIsOff) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl, /*hand_step=*/false);
  const ControllerState seed = MakeState(0.0);
  static_cast<void>(ctrl.Compute(seed));

  const std::array<double, kHandDof> target{0.4, 0.4, 0.4, 0.4};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(target));
  const ControllerOutput out = ctrl.Compute(MakeState(0.0));

  EXPECT_EQ(ctrl.GetHandStepDisabledRejectCount(), 1U);
  EXPECT_EQ(ctrl.GetHandStepAppliedCount(), 0U);
  ExpectJointsEq(out.devices[1].commands, seed.devices[1].positions, kHandDof,
                 "a refused step still moved hand joint");
}

TEST(DemoCatchingController, ArmTargetsAreAlwaysRefusedAndCounted) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const ControllerState seed = MakeState(0.0);
  static_cast<void>(ctrl.Compute(seed));

  const std::array<double, kArmDof> target{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  ctrl.SetDeviceTarget(0, std::span<const double>(target));
  const ControllerOutput out = ctrl.Compute(MakeState(0.0));

  EXPECT_EQ(ctrl.GetArmTargetRejectCount(), 1U);
  ExpectJointsEq(out.devices[0].commands, seed.devices[0].positions, kArmDof, "joint mismatch");
}

TEST(DemoCatchingController, TargetQueuedWhileInactiveIsDroppedOnReactivation) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const rclcpp_lifecycle::State unconfigured;
  ASSERT_EQ(ctrl.on_activate(unconfigured), kSuccess);
  const ControllerState seed = MakeState(0.0);
  static_cast<void>(ctrl.Compute(seed));

  ASSERT_EQ(ctrl.on_deactivate(unconfigured), kSuccess);
  const std::array<double, kHandDof> stale{0.9, 0.9, 0.9, 0.9};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, std::span<const double>(stale));
  ASSERT_EQ(ctrl.on_activate(unconfigured), kSuccess);

  const ControllerState reseed = MakeState(0.2);
  const ControllerOutput out = ctrl.Compute(reseed);
  EXPECT_EQ(ctrl.GetHandStepAppliedCount(), 0U) << "a stale goal reached the RT slot";
  ExpectJointsEq(out.devices[1].commands, reseed.devices[1].positions, kHandDof, "joint mismatch");
}

TEST(DemoCatchingController, ActivationDelegatesToTheBase) {
  DemoCatchingController ctrl{""};
  const rclcpp_lifecycle::State unconfigured;
  ASSERT_EQ(ctrl.on_activate(unconfigured), kSuccess);
  EXPECT_EQ(ctrl.ActivationGeneration(), 1U);
  ASSERT_EQ(ctrl.on_deactivate(unconfigured), kSuccess);
  ASSERT_EQ(ctrl.on_activate(unconfigured), kSuccess);
  EXPECT_EQ(ctrl.ActivationGeneration(), 2U);
}

class CatchingConfigureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("catching_cfg_" +
                                                              std::to_string(++counter_));
  }

  void TearDown() override { node_.reset(); }

  /// Give `ctrl` the two backends and run on_configure on this test's node.
  DemoCatchingController::CallbackReturn Configure(DemoCatchingController& ctrl,
                                                   const YAML::Node& yaml,
                                                   const std::string& arm = "mujoco_native",
                                                   const std::string& hand = "mujoco_native") {
    ctrl.SetDeviceNameConfigs(MakeConfigs(arm, hand));
    return ctrl.on_configure(prev_, node_, yaml);
  }

  const rclcpp_lifecycle::State prev_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  static inline int counter_ = 0;
};

TEST_F(CatchingConfigureTest, ConfiguresOnAnAllMujocoProfile) {
  DemoCatchingController ctrl{""};
  EXPECT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true))), kSuccess);
  EXPECT_TRUE(ctrl.GetNonSimGroups().empty());
  EXPECT_TRUE(ctrl.IsHandStepEnabled());
  EXPECT_EQ(ctrl.GetHandDof(), kHandDof);
}

// ── Parking a real-arm configuration ────────────────────────────────────────
// A provisional or TBD consumed value PARKS a real-arm configuration (E-8) and only warns in sim:
// configure succeeds, activation is refused. Refusing the CONFIGURE would take the whole robot
// down (sim and real share the controllers dir; CM latches `bring_up_failed`). A CLEARED real-arm
// profile configures and activates — without that case a controller that refuses all hardware
// would pass.

TEST_F(CatchingConfigureTest, ConfiguresDisabledOnARealDriverBackend) {
  // Provisional (`robot.hand.provisional: true`): a failure on the real-arm axis.
  DemoCatchingController ctrl{""};
  EXPECT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true)), "ur_driver_native", "udp_hand_native"),
            kSuccess)
      << "a configure failure here refuses EVERY controller on the real robot";
  EXPECT_TRUE(ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(ctrl.GetNonSimGroups().size(), 2U);
}

TEST_F(CatchingConfigureTest, RefusesToActivateOnARealDriverBackend) {
  // The generation assertion shows the base activation did not run anyway, which would make the RT
  // tick see an activation boundary.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true)), "ur_driver_native", "udp_hand_native"),
            kSuccess);
  EXPECT_EQ(ctrl.on_activate(prev_), kFailure);
  EXPECT_EQ(ctrl.ActivationGeneration(), 0U) << "the base activation ran anyway";
}

TEST_F(CatchingConfigureTest, ConfiguresDisabledOnADeviceThatDeclaresNoBackendAtAll) {
  // Silence does not prove simulator, so the strict axis applies.
  DemoCatchingController ctrl{""};
  EXPECT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true)), "mujoco_native", ""), kSuccess);
  EXPECT_TRUE(ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(ctrl.on_activate(prev_), kFailure);
}

TEST_F(CatchingConfigureTest, ADisabledInstanceExposesNoProfileParameters) {
  // Parked before DeclareProfileParameters: no diagnostic profile advertised on the real robot.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true)), "ur_driver_native", "udp_hand_native"),
            kSuccess);
  EXPECT_FALSE(node_->has_parameter("hand.q_close"));
  EXPECT_FALSE(node_->has_parameter("diagnostic.hand_step"));
}

TEST_F(CatchingConfigureTest, ConfigureIsReentrantOnTheSameNode) {
  // read_only parameters survive on_cleanup; an unguarded re-declare would throw.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true))), kSuccess);
  ASSERT_EQ(ctrl.on_cleanup(prev_), kSuccess);
  EXPECT_EQ(ctrl.on_configure(prev_, node_, YAML::Load(MinimalYaml(true))), kSuccess);
  EXPECT_FALSE(ctrl.IsSimOnlyDisabled());
}

TEST_F(CatchingConfigureTest, ADisabledInstanceRecoversWhenTheBackendsBecomeSim) {
  // The verdict is re-decided per configure.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true)), "ur_driver_native", "udp_hand_native"),
            kSuccess);
  ASSERT_TRUE(ctrl.IsSimOnlyDisabled());
  ASSERT_EQ(ctrl.on_cleanup(prev_), kSuccess);

  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true))), kSuccess);
  EXPECT_FALSE(ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(ctrl.on_activate(prev_), kSuccess);
}

// Without this a controller refusing hardware outright would pass (E-8 is approved).
TEST_F(CatchingConfigureTest, RealArmWithAClearedProfileConfiguresAndActivates) {
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(ClearedYaml(true)), "ur_driver_native", "udp_hand_native"),
            kSuccess);
  EXPECT_TRUE(ctrl.IsRealArmConfig()) << "precondition: judged on the strict axis";
  EXPECT_FALSE(ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(ctrl.on_activate(prev_), kSuccess);
}

TEST_F(CatchingConfigureTest, ActivationDoesNotArmTheController) {
  // Self-arming on activation would resume catching after an E-STOP recovery, which is banned.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(ClearedYaml(true))), kSuccess);
  ASSERT_EQ(ctrl.on_activate(prev_), kSuccess);

  EXPECT_FALSE(ctrl.IsArmRequested());
  (void)ctrl.Compute(MakeState(0.0));
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle);
}

TEST_F(CatchingConfigureTest, TheEnableParameterArmsTheSupervisor) {
  // Assert the mode, not the latch: a callback storing a flag the tick never reads would pass
  // IsArmRequested().
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(ClearedYaml(true))), kSuccess);
  ASSERT_EQ(ctrl.on_activate(prev_), kSuccess);
  ASSERT_TRUE(node_->has_parameter(integrated_bringup::kCatchingEnableParam));

  (void)ctrl.Compute(MakeState(0.0));
  ASSERT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle);

  node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));
  EXPECT_TRUE(ctrl.IsArmRequested());
  (void)ctrl.Compute(MakeState(0.01));
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kArmed);
  EXPECT_EQ(ctrl.GetLastReason(), rtc::catching::Reason::kNone);

  // Disarm: IDLE, with kParamsTbd reused for "an ARMED precondition stopped holding".
  node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, false));
  (void)ctrl.Compute(MakeState(0.02));
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle);
  EXPECT_EQ(ctrl.GetLastReason(), rtc::catching::Reason::kParamsTbd);
}

TEST_F(CatchingConfigureTest, EstopDisarmsAndClearingItDoesNotResume) {
  // What must NOT happen after the clear: resuming to kArmed (an unrequested catch on a real arm).
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(ClearedYaml(true))), kSuccess);
  ASSERT_EQ(ctrl.on_activate(prev_), kSuccess);
  node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));
  (void)ctrl.Compute(MakeState(0.0));
  ASSERT_EQ(ctrl.GetMode(), rtc::catching::Mode::kArmed) << "precondition: it was armed";

  ctrl.TriggerEstop();
  (void)ctrl.Compute(MakeState(0.05));
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle);
  EXPECT_EQ(ctrl.GetLastReason(), rtc::catching::Reason::kEstop);
  EXPECT_FALSE(ctrl.IsArmRequested()) << "the stop did not disarm";

  ctrl.ClearEstop();
  for (int i = 0; i < 20; ++i) {
    (void)ctrl.Compute(MakeState(0.05 + 0.01 * static_cast<double>(i)));
    ASSERT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle) << "resumed on its own at tick " << i;
  }
  EXPECT_FALSE(ctrl.IsArmRequested());

  // Re-arming is a deliberate act, and it works.
  node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));
  (void)ctrl.Compute(MakeState(0.3));
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kArmed);
}

// ── The vision lane, end to end ────────────────────────────────────────────
// Through a REAL subscription: the path (topic, non-RT decode, SeqLock, tick judge) can be
// miswired while the decoder stays correct.

class CatchingVisionTest : public CatchingConfigureTest {
 protected:
  /// The profile plus this test's own topic, set on the PARSED node: a second `io:` block in the
  /// text would parse and silently keep one.
  static YAML::Node VisionYaml(const std::string& topic) {
    YAML::Node yaml = YAML::Load(ClearedYaml(/*hand_step=*/true));
    yaml["catching"]["io"]["traj_topic"] = topic;
    return yaml;
  }

  void BringUpWithVision() {
    topic_ = "/test_catching_vision/prediction";
    ASSERT_EQ(Configure(ctrl_, VisionYaml(topic_)), kSuccess);
    ASSERT_EQ(ctrl_.on_activate(prev_), kSuccess);
    node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());
    rclcpp::QoS qos{rclcpp::KeepLast(1)};
    qos.best_effort();
    pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic_, qos);
  }

  void TearDown() override {
    pub_.reset();
    if (executor_) {
      executor_->remove_node(node_->get_node_base_interface());
      executor_.reset();
    }
    CatchingConfigureTest::TearDown();
  }

  /// Publish one prediction stamped from the CURRENT wall clock (a fixed stamp would be refused as
  /// malformed).
  void PublishPrediction(std::uint64_t sequence, std::uint64_t generation = 42,
                         std::int64_t origin_delay_ns = 5'000'000) {
    integrated_bringup::testing::CloudSpec spec;
    spec.n = 8;
    spec.sequence = sequence;
    spec.generation = generation;
    spec.origin_delay_ns = origin_delay_ns;
    PublishStamped(spec, origin_delay_ns);
  }

  /// Publish `spec` stamped `origin_delay_ns` before the current wall clock.
  void PublishStamped(const integrated_bringup::testing::CloudSpec& spec,
                      std::int64_t origin_delay_ns = 0) {
    auto msg = integrated_bringup::testing::MakeCloud(spec);
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const std::int64_t wall =
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() - origin_delay_ns;
    msg.header.stamp.sec = static_cast<std::int32_t>(wall / 1'000'000'000LL);
    msg.header.stamp.nanosec = static_cast<std::uint32_t>(wall % 1'000'000'000LL);
    pub_->publish(msg);
  }

  /// Spin until a reject of kind `which` is counted (400 ms bound); returns the count.
  auto SpinUntilRejected(integrated_bringup::CloudReject which) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
    while (std::chrono::steady_clock::now() < deadline &&
           ctrl_.GetIngressSnapshot().rejects[static_cast<std::size_t>(which)] == 0U) {
      executor_->spin_some(std::chrono::milliseconds(20));
    }
    return ctrl_.GetIngressSnapshot().rejects[static_cast<std::size_t>(which)];
  }

  void Spin() {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(std::chrono::milliseconds(20));
      if (ctrl_.GetTrajInput().AcceptCount() > accepted_before_) {
        break;
      }
    }
    accepted_before_ = ctrl_.GetTrajInput().AcceptCount();
  }

  DemoCatchingController ctrl_{""};
  std::string topic_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  std::uint64_t accepted_before_{0};
};

TEST_F(CatchingVisionTest, APublishedPredictionArmsAndThenTracks) {
  BringUpWithVision();

  // No ball: ARMED must be reachable without vision (readiness is about the robot).
  (void)ctrl_.Compute(MakeState(0.0));
  ASSERT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kArmed);

  PublishPrediction(/*sequence=*/1);
  Spin();
  ASSERT_EQ(ctrl_.GetTrajInput().AcceptCount(), 1U) << "the message never reached the callback";

  (void)ctrl_.Compute(MakeState(0.01));
  EXPECT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kTracking);
  EXPECT_FALSE(ctrl_.GetTrajView().stale);
  EXPECT_TRUE(ctrl_.GetTrajView().is_new);

  // Same snapshot on the next tick: still usable, no longer new.
  (void)ctrl_.Compute(MakeState(0.02));
  EXPECT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kTracking);
  EXPECT_FALSE(ctrl_.GetTrajView().is_new);
}

TEST_F(CatchingVisionTest, AStaleLaneSendsTrackingBackToArmed) {
  // A quiet lane (`t_stale`) looks like a refused one, hence the empty reject count: else a
  // controller rejecting every message would pass.
  BringUpWithVision();
  // One supervisor edge per tick: IDLE to TRACKING takes two.
  (void)ctrl_.Compute(MakeState(0.0));
  ASSERT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kArmed);
  PublishPrediction(/*sequence=*/1, /*generation=*/42, /*origin_delay_ns=*/5'000'000);
  Spin();
  (void)ctrl_.Compute(MakeState(0.005));
  ASSERT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kTracking);
  ASSERT_EQ(ctrl_.GetTrajInput().RejectCount(integrated_bringup::CloudReject::kMalformed), 0U);

  // Nothing new arrives; t_stale is 0.2 s in this profile.
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  (void)ctrl_.Compute(MakeState(0.01));
  EXPECT_TRUE(ctrl_.GetTrajView().stale);
  EXPECT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kArmed);
  EXPECT_EQ(ctrl_.GetLastReason(), rtc::catching::Reason::kBallStale);
}

TEST_F(CatchingVisionTest, ABacklogIsCollapsedToTheNewestSnapshot) {
  // ARCH-6: unspun predictions queue and depth-1 KEEP_LAST keeps the last; a deeper queue feeds
  // stale ones as "new".
  BringUpWithVision();
  (void)ctrl_.Compute(MakeState(0.0));  // IDLE → ARMED (one edge per tick)
  PublishPrediction(/*sequence=*/1);
  PublishPrediction(/*sequence=*/2);
  PublishPrediction(/*sequence=*/3);
  Spin();

  EXPECT_EQ(ctrl_.GetTrajInput().AcceptCount(), 1U)
      << "more than one queued prediction was delivered — the depth is not 1";
  // NEWEST survives: keep-oldest would also deliver one, the sequence separates them.
  EXPECT_EQ(ctrl_.GetTrajInput().LastDiagnostics().accepted_sequence, 3U);
  (void)ctrl_.Compute(MakeState(0.005));
  EXPECT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kTracking);
}

TEST_F(CatchingVisionTest, ATrajectoryReceivedWhileInactiveIsNotConsumedOnReactivation) {
  // Subscriptions outlive deactivation, so the message IS stored; the RT read must refuse it on
  // the snapshot's activation generation.
  BringUpWithVision();
  ASSERT_EQ(ctrl_.on_deactivate(prev_), kSuccess);

  PublishPrediction(/*sequence=*/1);
  Spin();
  ASSERT_EQ(ctrl_.GetTrajInput().AcceptCount(), 1U)
      << "precondition: the subscription is still alive while inactive";

  ASSERT_EQ(ctrl_.on_activate(prev_), kSuccess);
  node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));
  (void)ctrl_.Compute(MakeState(0.0));
  EXPECT_TRUE(ctrl_.GetTrajView().stale)
      << "a trajectory received while inactive was consumed by the new activation";
  EXPECT_EQ(ctrl_.GetMode(), rtc::catching::Mode::kArmed);
}

TEST_F(CatchingConfigureTest, RefusesAProfileWhoseHandWidthDisagreesWithTheDevice) {
  DemoCatchingController ctrl{""};
  auto configs = MakeConfigs("mujoco_native", "mujoco_native");
  configs["hand"].joint_state_names = {"h0", "h1", "h2"};  // 3, profile declares 4
  ctrl.SetDeviceNameConfigs(configs);
  EXPECT_EQ(ctrl.on_configure(prev_, node_, YAML::Load(MinimalYaml(true))), kFailure);
}

TEST_F(CatchingConfigureTest, RefusesAnAbsentCatchingSection) {
  DemoCatchingController ctrl{""};
  YAML::Node yaml = YAML::Load(MinimalYaml(true));
  yaml.remove("catching");
  EXPECT_EQ(Configure(ctrl, yaml), kFailure);
}

TEST_F(CatchingConfigureTest, RefusesACagingJointThatDoesNotTravel) {
  // rho divides by |q_close - q_pre| on the caging set.
  DemoCatchingController ctrl{""};
  YAML::Node yaml = YAML::Load(MinimalYaml(true));
  yaml["catching"]["robot"]["hand"]["q_close"][0] = 0.1;  // == q_pre[0], and masked
  EXPECT_EQ(Configure(ctrl, yaml), kFailure);
}

TEST_F(CatchingConfigureTest, StillConfiguresWhileTCloseE2eIsTbd) {
  // T_close_e2e is the number the hand-step measurement produces WITH this controller; gating on it
  // T_close_e2e is what the hand-step measurement produces WITH this controller, so gating on it
  // would deadlock. Asserted by name so a widened gate is red.
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true))), kSuccess);
  EXPECT_TRUE(ctrl.GetCatchingParams().hand.T_close_e2e.tbd);
  EXPECT_FALSE(ctrl.GetValidationReport().armable)
      << "the report itself must still say 'not armable' — only the GATE is narrower";
}

// Configure must create a real `joint_goal` ENDPOINT: a parsed `topics:` entry without
// CreateOwnedTopics drops every step silently, and DeliverTargetMessage bypasses it.
TEST_F(CatchingConfigureTest, ConfigureCreatesTheDeclaredJointGoalEndpoints) {
  DemoCatchingController ctrl{""};
  ASSERT_EQ(Configure(ctrl, YAML::Load(MinimalYaml(true))), kSuccess);

  // Graph discovery is not instantaneous; poll.
  const auto wait_for_subscriber = [this](const std::string& topic) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      if (node_->count_subscribers(topic) > 0) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };

  EXPECT_TRUE(wait_for_subscriber("/hand/joint_goal"))
      << "the hand step lane has no endpoint — the hand command would publish into nothing";
  EXPECT_TRUE(wait_for_subscriber("/arm/joint_goal"))
      << "the arm lane has no endpoint, so its targets are never counted as rejected";
}

YAML::Node ShippedNode(const std::string& profile) {
  return integrated_bringup::testfx::ShippedControllerNode(profile, "demo_catching_controller");
}

class ShippedCatchingProfile : public ::testing::TestWithParam<std::pair<std::string, int>> {};

TEST_P(ShippedCatchingProfile, ParsesWithinLimitsAndMatchesTheHandWidth) {
  const auto& [profile, expected_dof] = GetParam();
  const YAML::Node node = ShippedNode(profile);
  ASSERT_TRUE(node["catching"]) << profile << ": no catching section";

  const auto params = rtc::catching::ParseCatchingParams(node["catching"]);
  const auto& hand = params.hand;
  EXPECT_EQ(hand.dof, expected_dof);
  EXPECT_FALSE(hand.tbd);
  EXPECT_FALSE(hand.q_open_tbd);
  EXPECT_FALSE(hand.eta_close.tbd);
  EXPECT_TRUE(hand.provisional) << "hand profiles are provisional until the hardware confirms them";

  // Poses inside the shipped device limits, read from the profile's device YAML (`_base.yaml` +
  // `sim.yaml` merged as the sim launch does); a profile without them fails loudly.
  const YAML::Node shipped_params = integrated_bringup::testfx::ShippedSimParams(profile);
  const YAML::Node devices = shipped_params["devices"];
  ASSERT_TRUE(devices && devices.IsMap()) << profile << ": no devices block found";

  // The hand group is the SECOND entry of the controller's topics list (robot-agnostic).
  ASSERT_TRUE(node["topics"] && node["topics"].size() >= 2);
  auto topic_it = node["topics"].begin();
  ++topic_it;
  const auto hand_group = topic_it->first.as<std::string>();

  const YAML::Node hand_dev = devices[hand_group];
  ASSERT_TRUE(hand_dev) << profile << ": no device '" << hand_group << "'";
  EXPECT_EQ(static_cast<int>(hand_dev["joint_state_names"].size()), expected_dof)
      << profile << ": profile width must equal the hand device's channel count";

  const YAML::Node limits = hand_dev["joint_limits"];
  ASSERT_TRUE(limits) << profile << ": hand device declares no joint_limits";
  const auto lower = limits["position_lower"].as<std::vector<double>>();
  const auto upper = limits["position_upper"].as<std::vector<double>>();
  ASSERT_EQ(static_cast<int>(lower.size()), expected_dof);

  for (int i = 0; i < expected_dof; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    for (const auto& [name, pose] :
         {std::pair{"q_open", &hand.q_open}, std::pair{"q_pre", &hand.q_pre},
          std::pair{"q_close", &hand.q_close}}) {
      EXPECT_GE((*pose)[idx], lower[idx]) << profile << " " << name << "[" << i << "]";
      EXPECT_LE((*pose)[idx], upper[idx]) << profile << " " << name << "[" << i << "]";
    }
  }
}

using integrated_bringup::testfx::BringUpShipped;
using integrated_bringup::testfx::ShippedModelBuilder;
using integrated_bringup::testfx::ShippedModelConfig;
using integrated_bringup::testfx::ShippedSimConfigs;

/// A file of the profile's controller tree, read on its own (no `include:` composition).
YAML::Node RawControllerFile(const std::string& profile, const std::string& file) {
  return YAML::LoadFile(std::string(RTC_DEMO_SHARED_CONFIG_DIR) + "/" + profile + "/controllers/" +
                        file)["demo_catching_controller"];
}

YAML::Node ShippedWithPlanner(const std::string& profile, bool planner, bool oracle) {
  YAML::Node node = ShippedNode(profile);
  node["catching"]["planner"]["enabled"] = planner;
  node["diagnostic"]["oracle_plan"]["enabled"] = oracle;
  if (!planner) {
    // The shipped `mpc` law follows planner segments; with no planner only v1's law can run.
    node["catching"]["planner"]["segment"]["mode"] = "closed_form";
  }
  return node;
}

rclcpp_lifecycle::LifecycleNode::SharedPtr NodeWithProfile(const std::string& name,
                                                           const std::string& layout_profile) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("rt_layout_profile", layout_profile)});
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, options);
}

/// A shipped-profile controller brought up on its own node, ready for on_configure. The node is
/// declared before the controller so that it outlives it. `layout` null: no rt_layout_profile.
struct ShippedRig {
  ShippedRig(const std::string& profile, const YAML::Node& tree, const std::string& node_name,
             const char* layout = "mpc_on", bool real_arm = false,
             const std::function<void(rtc_urdf_bridge::ModelConfig&)>& tweak_model = nullptr)
      : yaml(tree),
        configs(ShippedSimConfigs(profile, tree)),
        node(layout != nullptr ? NodeWithProfile(node_name, layout)
                               : std::make_shared<rclcpp_lifecycle::LifecycleNode>(node_name)) {
    if (real_arm) {
      for (auto& [name, cfg] : configs) {
        cfg.backend->type = "ur_driver_native";
      }
    }
    BringUpShipped(ctrl, profile, configs, tweak_model);
  }

  DemoCatchingController::CallbackReturn Configure() { return ctrl.on_configure(prev, node, yaml); }

  // The read-only mirrors, and whether a write to one is accepted.
  double Double(const std::string& name) const { return node->get_parameter(name).as_double(); }

  auto Int(const std::string& name) const { return node->get_parameter(name).as_int(); }

  bool Bool(const std::string& name) const { return node->get_parameter(name).as_bool(); }

  std::string String(const std::string& name) const {
    return node->get_parameter(name).as_string();
  }

  std::vector<double> Doubles(const std::string& name) const {
    return node->get_parameter(name).as_double_array();
  }

  bool Write(const std::string& name, double value) {
    return node->set_parameter(rclcpp::Parameter(name, value)).successful;
  }

  YAML::Node yaml;
  std::map<std::string, rtc::DeviceNameConfig> configs;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  DemoCatchingController ctrl{""};
  const rclcpp_lifecycle::State prev;
};

// No shipped profile declares joint groups or a whole-body term: all of them parse to "off" (the
// problem the goldens pin).
TEST_P(ShippedCatchingProfile, DeclaresNoJointGroupAndNoWholeBodyTerm) {
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  ASSERT_TRUE(node["catching"]);
  const rtc::catching::PlannerParams planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_TRUE(planner.groups.empty()) << profile;
  const auto& mpc = planner.mpc_segment;
  EXPECT_EQ(mpc.n_groups, 0);
  EXPECT_EQ(mpc.ang_w_pre, 0.0);
  EXPECT_EQ(mpc.ang_w_post, 0.0);
  for (const auto& g : mpc.groups) {
    EXPECT_EQ(g.w_vel, 0.0);
    EXPECT_EQ(g.w_rest, 0.0);
    EXPECT_EQ(g.pre_block, 1);
    EXPECT_EQ(g.n_stop_blocks, 0);
  }
  const int nv = 7;  // the per-joint vectors' width; any width parses the same keys
  const auto docking = rtc::catching::ParseMpcDockingSegmentParams(node["catching"], nv);
  EXPECT_EQ(docking.n_groups, 0);
  EXPECT_EQ(docking.core.w_vel.size(), 0);
  EXPECT_EQ(docking.core.w_rest_stop.size(), 0);
  EXPECT_EQ(docking.core.w_ang_pre, 0.0);
  EXPECT_EQ(docking.core.w_ang_post, 0.0);
  EXPECT_EQ(docking.core.n_groups, 0);
  const auto nlp = rtc::catching::ParseNlpSearchParams(node["catching"], nv);
  EXPECT_EQ(nlp.core.w_vel.size(), 0);
  EXPECT_EQ(nlp.core.w_ang_post, 0.0);
}

TEST_P(ShippedCatchingProfile, ConfiguresAndIsArmableOnTheSimAxis) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedNode(profile);
  ASSERT_TRUE(node["catching"]);

  ShippedRig rig(profile, node, "catching_shipped_" + profile, nullptr);
  ASSERT_EQ(rig.configs.size(), 2U) << profile << ": could not build both device configs";
  ASSERT_EQ(rig.Configure(), kSuccess)
      << profile
      << ": the shipped profile does not configure in sim. CM refuses EVERY controller "
         "when one fails, so this is a robot-wide bring-up failure";
  EXPECT_FALSE(rig.ctrl.IsRealArmConfig()) << profile << ": precondition — judged on the sim axis";
  EXPECT_FALSE(rig.ctrl.IsSimOnlyDisabled());
  ASSERT_EQ(rig.ctrl.on_activate(rig.prev), kSuccess)
      << profile << ": the shipped profile configures but cannot activate";
  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

// The vision world from sim.yaml's `scene_world` frame (#779): p_root = R(rpy)·p_world + xyz in the
// frame's parent, re-expressed in the model root.
TEST_P(ShippedCatchingProfile, ReadsTheVisionWorldTheSceneWorldFramePlaces) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedNode(profile);
  ShippedRig rig(profile, node, "catching_shipped_world_" + profile, nullptr);
  ASSERT_EQ(rig.Configure(), kSuccess);
  EXPECT_FALSE(rig.ctrl.IsVisionInert()) << profile << ": sim.yaml defines scene_world";

  // Robot geometry, not config: the UR's `base` is a half turn about z from the model root
  // (`base_link`, same origin); iiwa7's parent `link_0` is the root.
  const std::map<std::string, std::pair<std::string, Eigen::Vector3d>> parents = {
      {"ur5e_p1b", {"base", Eigen::Vector3d(-1.0, -1.0, 1.0)}},
      {"iiwa7_leap", {"link_0", Eigen::Vector3d(1.0, 1.0, 1.0)}}};
  ASSERT_TRUE(parents.count(profile)) << profile << ": no parent placement recorded";
  const auto& [parent, diagonal] = parents.at(profile);
  const YAML::Node params = integrated_bringup::testfx::ShippedSimParams(profile);
  const YAML::Node frame = params["urdf"]["extra_frames"]["scene_world"];
  ASSERT_TRUE(frame.IsMap()) << profile;
  ASSERT_EQ(frame["parent"].as<std::string>(), parent) << profile;
  const auto xyz = frame["xyz"].as<std::vector<double>>();
  const auto rpy = frame["rpy"].as<std::vector<double>>();
  ASSERT_EQ(xyz.size(), 3U) << profile;
  ASSERT_EQ(rpy.size(), 3U) << profile;
  const Eigen::Matrix3d r_model_parent = diagonal.asDiagonal();
  const Eigen::Matrix3d rotation =
      r_model_parent * (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX()))
                           .toRotationMatrix();
  const Eigen::Vector3d translation = r_model_parent * Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);

  const auto& cfg = rig.ctrl.GetTrajInputConfig();
  EXPECT_TRUE(cfg.to_model);
  for (int k = 0; k < 9; ++k) {
    // Row-major.
    EXPECT_NEAR(cfg.r_model_world[static_cast<std::size_t>(k)], rotation(k / 3, k % 3), 1e-12)
        << profile << " r[" << k << "]";
  }
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(cfg.t_model_world[static_cast<std::size_t>(k)], translation[k], 1e-12)
        << profile << " t[" << k << "]";
  }
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

// The real-arm files define no scene_world: still configures, vision inert until the camera is
// calibrated (#779 V3).
TEST_P(ShippedCatchingProfile, WithoutASceneWorldTheVisionLaneIsInertButConfigures) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedNode(profile);
  ShippedRig rig(profile, node, "catching_shipped_noworld_" + profile, nullptr, false,
                 [](rtc_urdf_bridge::ModelConfig& cfg) {
                   std::erase_if(cfg.extra_frames,
                                 [](const auto& ef) { return ef.name == "scene_world"; });
                 });
  ASSERT_EQ(rig.Configure(), kSuccess);
  EXPECT_TRUE(rig.ctrl.IsVisionInert());
  EXPECT_FALSE(rig.ctrl.GetTrajInputConfig().to_model);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

// A REAL arm is still parked by the provisional values; otherwise it looks cleared for hardware.
TEST_P(ShippedCatchingProfile, IsStillParkedOnTheRealArmAxis) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedNode(profile);
  ShippedRig rig(profile, node, "catching_shipped_real_" + profile, nullptr, /*real_arm=*/true);
  ASSERT_EQ(rig.configs.size(), 2U);
  ASSERT_EQ(rig.Configure(), kSuccess)
      << profile << ": a real-arm configuration is PARKED, never refused";
  EXPECT_TRUE(rig.ctrl.IsRealArmConfig());
  EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled())
      << profile << ": the provisional values stopped blocking a real arm";
  EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

// The shipped law `mpc` needs the arm model; without it the controller parks, never falls back to
// closed_form. Positive control: ConfiguresAndIsArmableOnTheSimAxis.
TEST_P(ShippedCatchingProfile, WithoutAModelTheShippedMpcLawParks) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedNode(profile);
  ASSERT_EQ(node["catching"]["planner"]["segment"]["mode"].as<std::string>(), "mpc")
      << profile << ": precondition — the shipped law";
  auto node_handle =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("catching_shipped_no_model_" + profile);
  DemoCatchingController ctrl{""};
  ctrl.SetControlRate(kShippedControlRateHz);
  ctrl.SetDeviceNameConfigs(ShippedSimConfigs(profile, node));
  const rclcpp_lifecycle::State prev;
  ASSERT_EQ(ctrl.on_configure(prev, node_handle, node), kSuccess)
      << profile << ": a missing model parks this controller, it must not fail the bring-up";
  EXPECT_FALSE(ctrl.IsRealArmConfig()) << "precondition: judged on the sim axis";
  EXPECT_TRUE(ctrl.IsSimOnlyDisabled()) << profile;
  EXPECT_EQ(ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kSegmentModeUnmet)
      << profile;
  EXPECT_EQ(ctrl.on_activate(prev), kFailure);
  ASSERT_EQ(ctrl.on_cleanup(prev), kSuccess);
}

// ── The shipped profiles with the planner thread ────────────────────────────
// Planner forced ON (oracle OFF): every shipped profile's planner path must survive the whole
// lifecycle.

TEST_P(ShippedCatchingProfile, RunsThePlannerThroughTheWholeLifecycle) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, /*planner=*/true, /*oracle=*/false);
  ShippedRig rig(profile, node, "catching_shipped_planner_" + profile);
  ASSERT_EQ(rig.configs.size(), 2U);
  ASSERT_EQ(rig.Configure(), kSuccess);
  ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled());
  EXPECT_TRUE(rig.ctrl.GetPlannerParams().enabled);
  EXPECT_EQ(rig.ctrl.GetPlannerThread(), nullptr)
      << "the thread is spawned at activation, not before";

  ASSERT_EQ(rig.ctrl.on_activate(rig.prev), kSuccess);
  const auto* thread = rig.ctrl.GetPlannerThread();
  ASSERT_NE(thread, nullptr);
  EXPECT_TRUE(thread->Running());
  EXPECT_FALSE(thread->Paused());

  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  EXPECT_TRUE(thread->Paused());
  // Re-activation reuses the thread (lazy spawn is once per controller).
  ASSERT_EQ(rig.ctrl.on_activate(rig.prev), kSuccess);
  EXPECT_EQ(rig.ctrl.GetPlannerThread(), thread);
  EXPECT_FALSE(thread->Paused());
  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, MirrorsTheLeadFloorAndTheClikFormAsRun) {
  // The lead floor is the commit lead while `...grid.slice.t_lead_min` is absent, else the key;
  // shipped form is dynamic. Each case moves the loaded value.
  const auto& profile = GetParam().first;

  struct Case {
    const char* name;
    bool set_floor;
    bool kinematic;
  };

  for (const Case& c : {Case{"shipped", false, false}, Case{"moved", true, true}}) {
    YAML::Node node = ShippedWithPlanner(profile, true, false);
    YAML::Node planner = node["catching"]["planner"];
    const double t_freeze = planner["freeze"]["T_freeze"].as<double>();
    ASSERT_FALSE(planner["search"]["grid"]["slice"]["t_lead_min"].IsDefined())
        << profile << ": the shipped profile sets the floor — pick another baseline";
    const double floor = c.set_floor ? t_freeze + 0.07 : t_freeze;
    if (c.set_floor) {
      planner["search"]["grid"]["slice"]["t_lead_min"] = floor;
    }
    if (c.kinematic) {
      YAML::Node joint_cmd = node["catching"]["joint_cmd"];
      joint_cmd["accel_constraint"] = "kinematic";
      joint_cmd.remove("eta_tau");  // the dynamic form's key
      // The form's own keys, high in the validator's range (no shipped value).
      joint_cmd["task_accel_max_linear"] = 500.0;
      joint_cmd["task_accel_max_angular"] = 500.0;
    }
    ShippedRig rig(profile, node, "catching_shipped_tuning_mirror_" + profile + "_" + c.name);
    ASSERT_EQ(rig.Configure(), kSuccess) << profile << " " << c.name;
    EXPECT_DOUBLE_EQ(rig.Double("planner.search.grid.slice.t_lead_min"), floor)
        << profile << " " << c.name;
    EXPECT_EQ(rig.String("joint_cmd.accel_constraint"), c.kinematic ? "kinematic" : "dynamic")
        << profile << " " << c.name;
  }
}

TEST_P(ShippedCatchingProfile, MirrorsTheTrialRunnerInputsTheControllerLoaded) {
  // The trial runner reads these read-only mirrors, not the installed YAML (a sim overlay changes
  // values, not the file), so they are MOVED off the shipped ones.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  YAML::Node planner = node["catching"]["planner"];
  std::vector<double> wait = planner["wait_pose"].as<std::vector<double>>();
  ASSERT_FALSE(wait.empty()) << profile;
  wait[0] += 0.01;
  planner["wait_pose"] = wait;
  const double t_freeze = planner["freeze"]["T_freeze"].as<double>() + 0.01;
  planner["freeze"]["T_freeze"] = t_freeze;
  // Flip only the lead switch: the validator reads T_arm either way, so the freeze-window check is
  // unchanged.
  const bool lead_enable = !node["catching"]["joint_cmd"]["lag"]["lead_enable"].as<bool>();
  node["catching"]["joint_cmd"]["lag"]["lead_enable"] = lead_enable;
  const double t_arm = node["catching"]["joint_cmd"]["lag"]["T_arm"].as<double>();
  ShippedRig rig(profile, node, "catching_shipped_mirror_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess);
  ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled());

  const auto mirrored = rig.Doubles("planner.wait_pose");
  ASSERT_EQ(mirrored.size(), wait.size());
  for (std::size_t i = 0; i < wait.size(); ++i) {
    EXPECT_DOUBLE_EQ(mirrored[i], wait[i]) << profile << " joint " << i;
  }
  EXPECT_DOUBLE_EQ(rig.Double("planner.freeze.T_freeze"), t_freeze);
  EXPECT_DOUBLE_EQ(rig.Double("joint_cmd.lag.T_arm"), t_arm);
  EXPECT_EQ(rig.Bool("joint_cmd.lag.lead_enable"), lead_enable);
  // RETREAT's hand timeout: DERIVED when unset (ur5e_p1b), the measured value when set (iiwa7_leap,
  // #537 — derived 1.454 s was shorter than its measured release).
  const auto& hand = rig.ctrl.GetCatchingParams().hand;
  const YAML::Node set = node["catching"]["robot"]["hand"]["T_release_timeout"];
  EXPECT_EQ(hand.T_release_timeout_derived, !set) << profile;
  ASSERT_FALSE(hand.T_release_timeout.tbd) << profile;
  if (set) {
    EXPECT_DOUBLE_EQ(hand.T_release_timeout.value, set.as<double>()) << profile;
  }
  EXPECT_GT(hand.T_release_timeout.value, hand.T_close_e2e.value) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("hand.T_release_timeout"), hand.T_release_timeout.value) << profile;
  // Read-only: the runner must not be able to "fix" a mismatch.
  EXPECT_FALSE(rig.Write("planner.freeze.T_freeze", 0.5));
}

// The acceleration box is two plain keys of the main file, read by the search and the stop/homing
// ramps.
TEST_P(ShippedCatchingProfile, MirrorsTheShippedAccelerationBox) {
  const auto& profile = GetParam().first;
  const YAML::Node main_arm =
      RawControllerFile(profile, "demo_catching_controller.yaml")["catching"]["robot"]["arm"];
  EXPECT_TRUE(main_arm["qdd_max"].IsDefined()) << profile << ": the box is the arm's (main file)";
  EXPECT_TRUE(main_arm["qdd_provisional"].IsDefined()) << profile;
  const auto expected = main_arm["qdd_max"].as<std::vector<double>>();

  YAML::Node node = ShippedWithPlanner(profile, true, false);
  ShippedRig rig(profile, node, "catching_shipped_box_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess) << profile;
  const auto mirrored = rig.Doubles("robot.arm.qdd_max");
  const auto arm_group = node["topics"].begin()->first.as<std::string>();
  ASSERT_EQ(expected.size(), rig.configs.at(arm_group).joint_state_names.size())
      << profile << ": one bound per arm joint";
  ASSERT_EQ(mirrored.size(), expected.size()) << profile;
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_DOUBLE_EQ(mirrored[i], expected[i]) << profile << " joint " << i;
  }
  EXPECT_FALSE(rig.node->has_parameter("robot.arm.accel_limits_path"))
      << profile << ": the box file is gone, so is its mirror";
}

// ur5e_p1b's sim.yaml replaces the box with the executed envelope; the CM writes those leaves into
// the composed tree, done here too. The arrays must be float (`[20, ...]` would be integers).
TEST_P(ShippedCatchingProfile, TheP1bSimOverrideSetsTheEnvelopeBox) {
  const auto& profile = GetParam().first;
  if (profile != "ur5e_p1b") {
    GTEST_SKIP() << "only ur5e_p1b's sim.yaml overrides the box";
  }
  const std::vector<double> envelope = {20.2531, 30.859, 36.9851, 21.5036, 14.2481, 29.0196};

  const YAML::Node sim = YAML::LoadFile(std::string(RTC_DEMO_SHARED_CONFIG_DIR) + "/" + profile +
                                        "/sim.yaml")["/**"]["ros__parameters"];
  const YAML::Node arm = sim["demo_catching_controller"]["catching"]["robot"]["arm"];
  ASSERT_TRUE(arm.IsDefined());
  ASSERT_EQ(arm.size(), 2U) << "the override carries the box and its flag, nothing else";
  ASSERT_TRUE(arm["qdd_max"].IsSequence());
  for (const auto& v : arm["qdd_max"]) {
    EXPECT_NE(v.Scalar().find('.'), std::string::npos) << v.Scalar() << ": not a float literal";
  }
  EXPECT_TRUE(arm["qdd_provisional"].as<bool>());

  YAML::Node node = ShippedWithPlanner(profile, true, false);
  node["catching"]["robot"]["arm"]["qdd_max"] = arm["qdd_max"];
  node["catching"]["robot"]["arm"]["qdd_provisional"] = arm["qdd_provisional"];
  ShippedRig rig(profile, node, "catching_shipped_envelope_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess);
  const auto mirrored = rig.Doubles("robot.arm.qdd_max");
  ASSERT_EQ(mirrored.size(), envelope.size());
  for (std::size_t i = 0; i < envelope.size(); ++i) {
    EXPECT_DOUBLE_EQ(mirrored[i], envelope[i]) << "joint " << i;
  }
}

TEST_P(ShippedCatchingProfile, RefusesToActivateThePlannerUnderTheMpcOffProfile) {
  // Same gate as DemoWbc's (#350): on_activate's first statement, so no planner thread lands on a
  // core the shield no longer holds.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  ShippedRig rig(profile, node, "catching_shipped_mpc_off_" + profile, "mpc_off");
  ASSERT_EQ(rig.Configure(), kSuccess)
      << "the profile gate refuses ACTIVATION; configure must still succeed";
  EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  EXPECT_EQ(rig.ctrl.GetPlannerThread(), nullptr);

  // Planner off under the same profile activates: the gate refuses a configuration.
  YAML::Node off = ShippedWithPlanner(profile, false, false);
  ShippedRig off_rig(profile, off, "catching_shipped_mpc_off_noplan_" + profile, "mpc_off");
  ASSERT_EQ(off_rig.Configure(), kSuccess);
  EXPECT_EQ(off_rig.ctrl.on_activate(off_rig.prev), kSuccess);
  ASSERT_EQ(off_rig.ctrl.on_deactivate(off_rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, AConsumedKeyLeftTbdParksTheSimProfileInsteadOfFailingIt) {
  // Positive control: one consumed key removed. A refused configure would make CM refuse EVERY
  // controller.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, false, false);
  ASSERT_TRUE(node["catching"]["io"]["t_stale"]) << "precondition: the key is shipped";
  node["catching"]["io"].remove("t_stale");
  ShippedRig rig(profile, node, "catching_shipped_tbd_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess)
      << profile << ": a consumed TBD in sim must park, not refuse";
  EXPECT_FALSE(rig.ctrl.IsRealArmConfig()) << "precondition: judged on the sim axis";
  EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(rig.ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kConsumedValues);
  EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, WithoutAClikFormItParksInsteadOfFailingTheConfigure) {
  // #712: form line removed, or set to the removed `box`. `eta_tau` stays, as in an overlay that
  // touches only that line; refused at parse it would take every controller down.
  const auto& profile = GetParam().first;

  // Positive control: as shipped it is NOT parked, so a park below is the form's.
  {
    YAML::Node node = ShippedWithPlanner(profile, false, false);
    ShippedRig rig(profile, node, "catching_shipped_noform_" + profile + "_shipped");
    ASSERT_EQ(rig.Configure(), kSuccess);
    ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled())
        << profile << ": the shipped sim profile parks (reason "
        << static_cast<int>(rig.ctrl.GetParkReason()) << ") — the cases below would prove nothing";
    EXPECT_EQ(rig.String("joint_cmd.accel_constraint"), "dynamic");
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }

  struct Case {
    const char* name;
    bool box;
    integrated_bringup::CatchingParkReason reason;
  };

  for (const Case& c :
       {Case{"absent", false, integrated_bringup::CatchingParkReason::kConsumedValues},
        Case{"box", true, integrated_bringup::CatchingParkReason::kRemovedKey}}) {
    SCOPED_TRACE(profile + " " + c.name);
    YAML::Node node = ShippedWithPlanner(profile, false, false);
    YAML::Node joint_cmd = node["catching"]["joint_cmd"];
    ASSERT_EQ(joint_cmd["accel_constraint"].as<std::string>(), "dynamic")
        << "precondition: the shipped form";
    ASSERT_TRUE(joint_cmd["eta_tau"]) << "precondition: the shipped profile sets the form's key";
    if (c.box) {
      joint_cmd["accel_constraint"] = "box";
    } else {
      joint_cmd.remove("accel_constraint");
    }
    ShippedRig rig(profile, node, "catching_shipped_noform_" + profile + "_" + c.name);
    ASSERT_EQ(rig.Configure(), kSuccess) << "a profile without a form must park, not refuse";
    EXPECT_FALSE(rig.ctrl.IsRealArmConfig()) << "precondition: judged on the sim axis";
    EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
    EXPECT_EQ(rig.ctrl.GetParkReason(), c.reason);
    EXPECT_FALSE(rig.node->has_parameter("joint_cmd.accel_constraint"))
        << "a parked instance mirrors no form";
    EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

TEST_P(ShippedCatchingProfile, ThePlannerAndTheOracleTogetherPark) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, /*planner=*/true, /*oracle=*/true);
  ShippedRig rig(profile, node, "catching_shipped_both_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess);
  EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(rig.ctrl.GetParkReason(),
            integrated_bringup::CatchingParkReason::kPlannerOracleConflict);
  EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  EXPECT_EQ(rig.ctrl.GetPlannerThread(), nullptr);
}

TEST_P(ShippedCatchingProfile, AnUnsetPlannerDecisionParksInsteadOfGuessing) {
  // sub_model, T_freeze, d_eff, r_cap have no default: each removed one parks. Positive control:
  // RunsThePlannerThroughTheWholeLifecycle.
  const auto& profile = GetParam().first;
  const std::vector<std::pair<const char*, const char*>> keys{
      {"sub_model", nullptr}, {"freeze", "T_freeze"}, {"hand", "d_eff"}, {"hand", "r_cap"}};
  int n = 0;
  for (const auto& [section, key] : keys) {
    YAML::Node node = ShippedWithPlanner(profile, true, false);
    // Grid keys sit under planner.search.grid. Chosen at construction: assigning to an existing
    // YAML::Node rebinds the node it aliases.
    const bool grid = std::string(section) == "hand";
    YAML::Node planner =
        grid ? node["catching"]["planner"]["search"]["grid"] : node["catching"]["planner"];
    ASSERT_TRUE(key == nullptr ? static_cast<bool>(planner[section])
                               : static_cast<bool>(planner[section][key]))
        << profile << ": precondition — the shipped file sets " << section;
    if (key == nullptr) {
      planner.remove(section);
    } else {
      planner[section].remove(key);
    }
    ShippedRig rig(profile, node, "catching_shipped_unset_" + profile + "_" + std::to_string(n++));
    ASSERT_EQ(rig.Configure(), kSuccess) << profile << " without " << section;
    EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled()) << profile << " without " << section;
    EXPECT_EQ(rig.ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kPlannerUnset)
        << profile << " without " << section;
    EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  }
}

TEST_P(ShippedCatchingProfile, TheWaitPoseIsOnePerArmJointAndInsideTheArmLimits) {
  // Decision L: arm joint order, against the arm device's own limits.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  const auto configs = ShippedSimConfigs(profile, node);
  const auto arm_group = node["topics"].begin()->first.as<std::string>();
  const auto it = configs.find(arm_group);
  ASSERT_NE(it, configs.end());
  const auto& arm = it->second;
  ASSERT_EQ(planner.wait_pose_n, static_cast<int>(arm.joint_state_names.size()))
      << profile << ": planner.wait_pose must carry one value per arm joint";
  ASSERT_TRUE(arm.joint_limits.has_value()) << profile << ": arm declares no joint_limits";
  for (int i = 0; i < planner.wait_pose_n; ++i) {
    const auto u = static_cast<std::size_t>(i);
    EXPECT_GE(planner.wait_pose[u], arm.joint_limits->position_lower[u])
        << profile << "[" << i << "]";
    EXPECT_LE(planner.wait_pose[u], arm.joint_limits->position_upper[u])
        << profile << "[" << i << "]";
  }
}

namespace {

constexpr int kP1bHandChannels = 10;

/// The p1b sim profile with the planner on and `planner.wait_pose_source` set.
struct WaitPoseRig {
  explicit WaitPoseRig(const char* source, const std::string& node_name) {
    node = ShippedWithPlanner("ur5e_p1b", /*planner=*/true, /*oracle=*/false);
    // No arm model (the refusal needs none), so v1's law: the shipped `mpc` parks without one.
    node["catching"]["planner"]["segment"]["mode"] = "closed_form";
    if (source != nullptr) {
      node["catching"]["planner"]["wait_pose_source"] = source;
    }
    yaml_wait = node["catching"]["planner"]["wait_pose"].as<std::vector<double>>();
    handle = NodeWithProfile(node_name, "mpc_on");
    ctrl.SetControlRate(kShippedControlRateHz);
    ctrl.SetDeviceNameConfigs(ShippedSimConfigs("ur5e_p1b", node));
  }

  void ConfigureAndActivate() {
    ASSERT_EQ(ctrl.on_configure(prev, handle, node), kSuccess);
    ASSERT_FALSE(ctrl.IsSimOnlyDisabled());
    ASSERT_EQ(ctrl.on_activate(prev), kSuccess);
  }

  void ExpectWaitPoseIs(const std::vector<double>& expect, const char* why) const {
    const auto pose = ctrl.GetWaitPoseForTesting();
    const auto rt = ctrl.GetPlannerRtState();
    const auto rec = ctrl.GetLastTickRecord();
    for (std::size_t i = 0; i < expect.size(); ++i) {
      EXPECT_DOUBLE_EQ(pose[i], expect[i]) << why << " joint " << i;
      EXPECT_DOUBLE_EQ(rec.wait_pose[i], expect[i]) << why << " diag joint " << i;
      if (rt.wait_pose_adopted) {
        EXPECT_DOUBLE_EQ(rt.wait_pose[i], expect[i]) << why << " planner joint " << i;
      }
    }
  }

  YAML::Node node;
  std::vector<double> yaml_wait;
  rclcpp_lifecycle::LifecycleNode::SharedPtr handle;
  DemoCatchingController ctrl{""};
  const rclcpp_lifecycle::State prev;
};

}  // namespace

TEST_P(ShippedCatchingProfile, ShipsTheApproachStopGridSwitchedOn) {
  // APPROACH–stop grid written by the profile, with a pre-catch part and segment MPC `mpc` on. CODE
  // defaults have no pre-catch grid (n_pre_max 0, `closed_form`), so only the file shows what a
  // robot runs.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  const auto& d = planner.mpc_segment;
  EXPECT_TRUE(d.horizon_explicit) << profile;
  EXPECT_GT(d.n_nodes, 0) << profile;
  EXPECT_GT(d.DtNs(), 0) << profile;
  // Move blocking: at least three blocks that cover the stop part (planner_params.hpp).
  ASSERT_GE(d.n_blocks, 3) << profile;
  EXPECT_EQ(std::accumulate(d.blocks.begin(), d.blocks.begin() + d.n_blocks, 0), d.n_nodes)
      << profile;
  EXPECT_GE(d.n_pre_max, 1) << profile << ": 0 = no pre-catch grid, and mode mpc parks";
  EXPECT_GT(d.DtPreNs(), 0) << profile;
  EXPECT_TRUE(d.replan_same_point) << profile;
  // configure parks mode mpc unless budget.replan_s + 3 ticks is under the 50 ms segment admission
  // age (SegmentModeUnmet).
  EXPECT_GT(d.budget_first_s, 0.0) << profile;
  EXPECT_GT(d.budget_replan_s, 0.0) << profile;
  EXPECT_GT(d.catch_pos_err_max, 0.0) << profile;
  ASSERT_TRUE(node["catching"]["planner"]["segment"]["mode"]) << profile;
  EXPECT_EQ(node["catching"]["planner"]["segment"]["mode"].as<std::string>(), "mpc") << profile;
}

TEST_P(ShippedCatchingProfile, ShipsTheVelocitySlackKeysWritten) {
  // The relative-velocity slack keys are WRITTEN in catching/segment_mpc.yaml.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const YAML::Node dcatch = node["catching"]["planner"]["segment"]["mpc"]["catch"];
  ASSERT_TRUE(dcatch.IsMap()) << profile;
  ASSERT_TRUE(dcatch["rho_v"].IsDefined()) << profile << ": catch.rho_v is not written";
  ASSERT_TRUE(dcatch["v_rel_allow"].IsDefined()) << profile << ": catch.v_rel_allow is not written";
  const YAML::Node main_planner =
      RawControllerFile(profile, "demo_catching_controller.yaml")["catching"]["planner"];
  EXPECT_FALSE(main_planner["segment"]["mpc"].IsDefined())
      << profile << ": the mpc segment planner's keys belong to catching/segment_mpc.yaml";
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_EQ(planner.mpc_segment.rho_v, dcatch["rho_v"].as<double>()) << profile;
  EXPECT_EQ(planner.mpc_segment.v_rel_allow, dcatch["v_rel_allow"].as<double>()) << profile;
}

TEST_P(ShippedCatchingProfile, TheSearchsCopiesAndTheMpcsEqualTheKeysTheyCopy) {
  // #711: the search's copies of closed_form's values, and the mpc planner's copies of the search's
  // speed margin/floor, must not drift apart (they park or warn when they differ).
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const auto params = rtc::catching::ParseCatchingParams(node["catching"]);
  std::array<rtc::catching::CatchingKeyCopy, 5> differ{};
  const std::size_t n = rtc::catching::SearchCopiesThatDiffer(params, differ);
  for (std::size_t i = 0; i < n; ++i) {
    ADD_FAILURE() << profile << ": " << differ[i].copy << " differs from " << differ[i].source;
  }
  // None of the five is open (an open pair is skipped by the comparison).
  for (const rtc::catching::TbdDouble* v :
       {&params.planner_search_grid_reference_v_max, &params.planner_search_grid_reference_omega,
        &params.planner_search_grid_reference_zeta, &params.planner_search_grid_reference_a_max,
        &params.planner_search_grid_stop_a_dec, &params.reference_v_max, &params.reference_omega,
        &params.reference_zeta, &params.reference_a_max, &params.supervisor_decel_a_dec}) {
    EXPECT_FALSE(v->tbd) << profile;
  }
  ASSERT_FALSE(params.planner_segment_mpc_eta_v.tbd) << profile;
  ASSERT_FALSE(params.planner_search_grid_gamma_eta_v.tbd) << profile;
  EXPECT_EQ(params.planner_segment_mpc_eta_v.value, params.planner_search_grid_gamma_eta_v.value)
      << profile;
  const YAML::Node planner = node["catching"]["planner"];
  ASSERT_TRUE(planner["segment"]["mpc"]["v_eps"].IsDefined()) << profile;
  ASSERT_TRUE(planner["segment"]["mpc"]["eta_v"].IsDefined()) << profile;
  EXPECT_EQ(rtc::catching::ParsePlannerParams(node["catching"]).mpc_segment.v_eps,
            rtc::catching::ParseCatchPoseIkParams(node["catching"]).options.v_eps)
      << profile;
  EXPECT_TRUE(rtc::catching::FindRenamedCatchingKeys(node["catching"]).empty()) << profile;
  // Nor a key that was removed (the catch box).
  EXPECT_TRUE(rtc::catching::FindRemovedCatchingKeys(node["catching"]).empty()) << profile;
}

TEST_P(ShippedCatchingProfile, MirrorsTheVelocitySlackKeysItRunsWith) {
  // The keys moved in the composed tree (where a CM override writes) reach the mirrors and turn the
  // slack row on; a mirror declared from the default would read 0.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  YAML::Node dcatch = node["catching"]["planner"]["segment"]["mpc"]["catch"];
  dcatch["rho_v"] = 2.0;
  dcatch["v_rel_allow"] = 0.3;
  ShippedRig rig(profile, node, "catching_shipped_v_slack_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess) << profile;
  EXPECT_TRUE(rig.ctrl.IsSegmentPlannerConfigured()) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.catch.rho_v"), 2.0) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.catch.v_rel_allow"), 0.3) << profile;
  EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().mpc_segment.rho_v, 2.0) << profile;
  EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().mpc_segment.v_rel_allow, 0.3) << profile;
  // Read-only, like every other mirror of the profile.
  EXPECT_FALSE(rig.Write("planner.segment.mpc.catch.rho_v", 0.0));
}

TEST_P(ShippedCatchingProfile, ShipsTheDesignKeysWrittenAtTheCodeDefaults) {
  // #698: every design value of the MPC segment core, catch-pose IK, unit-speed solve and switch
  // bound is WRITTEN in the fragments, at what the code used before the key existed.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const YAML::Node catching = node["catching"];
  // The arm's joint count (the parameter's count includes the hand).
  const auto arm_dof = static_cast<int>(catching["robot"]["arm"]["qdd_max"].size());
  const YAML::Node mpc = catching["planner"]["segment"]["mpc"];
  const YAML::Node ik = catching["planner"]["search"]["grid"]["ik"];

  struct Key {
    YAML::Node section;
    const char* name;
  };

  for (const Key& k : {Key{mpc["cost"], "jerk_weight"},
                       Key{mpc["cost"], "u_scale"},
                       Key{mpc["cost"], "w_delta"},
                       Key{mpc["cost"], "rho_tau"},
                       Key{mpc["catch"], "axis_theta_max"},
                       Key{mpc["linearization"], "delta_tr"},
                       Key{mpc["linearization"], "reference_rest_tol"},
                       Key{mpc["linearization"], "ref_speed_fraction"},
                       Key{mpc["solver"], "max_iter"},
                       Key{mpc["solver"], "max_iter_in"},
                       Key{mpc["solver"], "max_iter_warm"},
                       Key{mpc["solver"], "eps_abs"},
                       Key{mpc["solver"], "eps_rel"},
                       Key{mpc["solver"], "eps_primal_inf"},
                       Key{ik, "eps_pos"},
                       Key{ik, "alpha_max"},
                       Key{ik, "rho"},
                       Key{ik, "sigma0"},
                       Key{ik, "lambda_max"},
                       Key{ik, "dq_step_max"},
                       Key{ik, "mu"},
                       Key{ik, "qp_eps_abs"},
                       Key{ik, "qp_max_iter"},
                       Key{ik, "k_null"},
                       Key{ik, "manip_grad_tol"},
                       Key{ik, "fd_step"},
                       Key{ik, "v_eps"},
                       Key{catching["planner"]["search"]["grid"]["gamma"], "unit_speed_damping"},
                       Key{catching["planner"]["search"]["grid"]["switch"], "samples"}}) {
    ASSERT_TRUE(k.section.IsMap()) << profile << ": the section of " << k.name << " is missing";
    EXPECT_TRUE(k.section[k.name].IsDefined()) << profile << ": " << k.name << " is not written";
  }

  // Core: parse equals MpcSegmentCoreParams{} field by field (planner-overwritten fields aside).
  // jerk_weight is 1.0 per arm joint, the core's empty = all-ones.
  const auto planner = rtc::catching::ParsePlannerParams(catching);
  const rtc::catching::MpcSegmentCoreParams core{};
  const auto& d = planner.mpc_segment;
  ASSERT_EQ(d.jerk_weight.size(), static_cast<std::size_t>(arm_dof)) << profile;
  for (const double w : d.jerk_weight) {
    EXPECT_EQ(w, 1.0) << profile;
  }
  EXPECT_EQ(d.u_scale, core.u_scale) << profile;
  EXPECT_EQ(d.w_delta, core.w_delta) << profile;
  EXPECT_EQ(d.rho_tau, core.rho_tau) << profile;
  EXPECT_EQ(d.axis_theta_max, core.axis_theta_max) << profile;
  EXPECT_EQ(d.delta_tr, core.delta_tr) << profile;
  EXPECT_EQ(d.reference_rest_tol, core.reference_rest_tol) << profile;
  EXPECT_EQ(d.solver_max_iter, core.solver.max_iter) << profile;
  EXPECT_EQ(d.solver_max_iter_in, core.solver.max_iter_in) << profile;
  EXPECT_EQ(d.solver_eps_abs, core.solver.eps_abs) << profile;
  EXPECT_EQ(d.solver_eps_rel, core.solver.eps_rel) << profile;
  EXPECT_EQ(d.solver_eps_primal_inf, core.solver.eps_primal_inf) << profile;
  // Written but not compared here: `solver.max_iter_warm` (#887, ShipsTheWarmCapMeasured) and
  // `linearization.ref_speed_fraction` (#819, ShipsTheFirstReferenceFractionMeasured).
  EXPECT_EQ(core.w_perp, 0.0);  // the default; `cost.w_perp` is tested below
  EXPECT_EQ(core.w_path, 0.0);  // the default; `cost.w_path` is tested below

  // Search: IK options equal CatchPoseIkOptions{}, except k_manip, max_iter and the gate threshold
  // that the profile sets; alpha_max is a set value.
  const auto ik_cfg = rtc::catching::ParseCatchPoseIkParams(catching);
  const rtc::catching::CatchPoseIkOptions def{};
  const auto& o = ik_cfg.options;
  EXPECT_EQ(o.eps_pos, def.eps_pos) << profile;
  EXPECT_EQ(o.alpha_max, def.alpha_max) << profile;
  EXPECT_FALSE(ik_cfg.alpha_max.tbd) << profile << ": alpha_max must be a decided value";
  EXPECT_EQ(o.rho, def.rho) << profile;
  EXPECT_EQ(o.sigma0, def.sigma0) << profile;
  EXPECT_EQ(o.lambda_max, def.lambda_max) << profile;
  EXPECT_EQ(o.dq_step_max, def.dq_step_max) << profile;
  EXPECT_EQ(o.mu, def.mu) << profile;
  EXPECT_EQ(o.qp_eps_abs, def.qp_eps_abs) << profile;
  EXPECT_EQ(o.qp_max_iter, def.qp_max_iter) << profile;
  EXPECT_EQ(o.k_null, def.k_null) << profile;
  EXPECT_EQ(o.manip_grad_tol, def.manip_grad_tol) << profile;
  EXPECT_EQ(o.fd_step, def.fd_step) << profile;
  EXPECT_EQ(o.v_eps, def.v_eps) << profile;
  EXPECT_EQ(o.definition, def.definition) << profile;

  // The unit-speed damping and the switch samples: the code's former constants.
  EXPECT_EQ(planner.unit_speed_damping, rtc::catching::kUnitSpeedDamping) << profile;
  EXPECT_EQ(planner.switch_samples, rtc::catching::PlannerParams{}.switch_samples) << profile;
}

TEST_P(ShippedCatchingProfile, MirrorsTheDesignKeysItRunsWith) {
  // The thirteen segment-MPC design keys moved in the composed tree reach the read-only mirrors; a
  // mirror declared from a default would read the shipped value.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  YAML::Node mpc = node["catching"]["planner"]["segment"]["mpc"];
  const auto arm_dof = static_cast<int>(node["catching"]["robot"]["arm"]["qdd_max"].size());
  YAML::Node weights;
  for (int i = 0; i < arm_dof; ++i) {
    weights.push_back(1.0 + 0.25 * i);
  }
  mpc["cost"]["jerk_weight"] = weights;
  mpc["cost"]["u_scale"] = 500.0;
  mpc["cost"]["w_delta"] = 2.5;
  mpc["cost"]["rho_tau"] = 7.0;
  mpc["catch"]["axis_theta_max"] = 1.2;
  mpc["linearization"]["delta_tr"] = 0.2;
  mpc["linearization"]["reference_rest_tol"] = 2.0e-5;
  mpc["linearization"]["ref_speed_fraction"] = 0.8;
  mpc["solver"]["max_iter"] = 300;
  mpc["solver"]["max_iter_in"] = 150;
  mpc["solver"]["eps_abs"] = 2.0e-7;
  mpc["solver"]["eps_rel"] = 1.0e-5;
  mpc["solver"]["eps_primal_inf"] = 3.0e-6;
  mpc["solver"]["max_iter_warm"] = 12;
  ShippedRig rig(profile, node, "catching_shipped_design_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess) << profile;
  EXPECT_TRUE(rig.ctrl.IsSegmentPlannerConfigured()) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.cost.u_scale"), 500.0) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.cost.w_delta"), 2.5) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.cost.rho_tau"), 7.0) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.catch.axis_theta_max"), 1.2) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.linearization.delta_tr"), 0.2) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.linearization.reference_rest_tol"), 2.0e-5)
      << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.linearization.ref_speed_fraction"), 0.8)
      << profile;
  EXPECT_EQ(rig.Int("planner.segment.mpc.solver.max_iter"), 300) << profile;
  EXPECT_EQ(rig.Int("planner.segment.mpc.solver.max_iter_in"), 150) << profile;
  EXPECT_EQ(rig.Int("planner.segment.mpc.solver.max_iter_warm"), 12) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.solver.eps_abs"), 2.0e-7) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.solver.eps_rel"), 1.0e-5) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.solver.eps_primal_inf"), 3.0e-6) << profile;
  const auto jw = rig.Doubles("planner.segment.mpc.cost.jerk_weight");
  ASSERT_EQ(jw.size(), static_cast<std::size_t>(arm_dof)) << profile;
  for (int i = 0; i < arm_dof; ++i) {
    EXPECT_DOUBLE_EQ(jw[static_cast<std::size_t>(i)], 1.0 + 0.25 * i) << profile << " " << i;
  }
  EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().mpc_segment.ref_speed_fraction, 0.8) << profile;
  EXPECT_FALSE(rig.Write("planner.segment.mpc.cost.u_scale", 1.0));
}

TEST_P(ShippedCatchingProfile, ShipsTheStopPathWeightWrittenAndOn) {
  // #698 · #713: `cost.w_perp` is WRITTEN above 0 (code default 0 = off): the stop stays on the
  // ball's line.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const YAML::Node cost = node["catching"]["planner"]["segment"]["mpc"]["cost"];
  ASSERT_TRUE(cost.IsMap()) << profile;
  ASSERT_TRUE(cost["w_perp"].IsDefined()) << profile << ": cost.w_perp is not written";
  EXPECT_GT(cost["w_perp"].as<double>(), 0.0) << profile;
  const YAML::Node in_fragment = RawControllerFile(
      profile,
      "catching/segment_mpc.yaml")["catching"]["planner"]["segment"]["mpc"]["cost"]["w_perp"];
  EXPECT_TRUE(in_fragment.IsDefined()) << profile << ": the key belongs to segment_mpc.yaml";
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_EQ(planner.mpc_segment.w_perp, cost["w_perp"].as<double>()) << profile;
  EXPECT_EQ(rtc::catching::MpcSegmentCoreParams{}.w_perp, 0.0) << "the code default stays off";
}

TEST_P(ShippedCatchingProfile, ShipsTheFirstReferenceFractionMeasured) {
  // #819: `linearization.ref_speed_fraction` is WRITTEN at a measured value above the code
  // default.
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const YAML::Node lin = node["catching"]["planner"]["segment"]["mpc"]["linearization"];
  ASSERT_TRUE(lin.IsMap()) << profile;
  ASSERT_TRUE(lin["ref_speed_fraction"].IsDefined())
      << profile << ": linearization.ref_speed_fraction is not written";
  const double written = lin["ref_speed_fraction"].as<double>();
  // Above 1, so the first solve's reference is not cut short of the catch pose.
  EXPECT_GT(written, 1.0) << profile;
  const YAML::Node in_fragment = RawControllerFile(
      profile, "catching/segment_mpc.yaml")["catching"]["planner"]["segment"]["mpc"]
                                           ["linearization"]["ref_speed_fraction"];
  EXPECT_TRUE(in_fragment.IsDefined()) << profile << ": the key belongs to segment_mpc.yaml";
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_EQ(planner.mpc_segment.ref_speed_fraction, written) << profile;
  EXPECT_EQ(rtc::catching::MpcSegmentPlannerParams{}.ref_speed_fraction, 0.9)
      << "the code default stays the planner's former constant";
}

TEST_P(ShippedCatchingProfile, ShipsTheWarmCapMeasured) {
  // #887: `solver.max_iter_warm` is written from the timing fixture, below max_iter so it caps;
  // code default 0 (none).
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_GT(planner.mpc_segment.solver_max_iter_warm, 0) << profile << ": 0 = no cap";
  EXPECT_LT(planner.mpc_segment.solver_max_iter_warm, planner.mpc_segment.solver_max_iter)
      << profile << ": at or above max_iter the key is no cap";
  EXPECT_EQ(rtc::catching::MpcSegmentCoreParams{}.solver_max_iter_warm, 0)
      << "the core's default stays no cap";
}

TEST_P(ShippedCatchingProfile, MirrorsTheStopPathWeightItRunsWith) {
  // The moved key reaches the mirror and turns the term ON: every stop and catch core is built and
  // warmed with it (a failed warm-up fails configure). A default-declared mirror would read 0.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  node["catching"]["planner"]["segment"]["mpc"]["cost"]["w_perp"] = 40.0;
  ShippedRig rig(profile, node, "catching_shipped_w_perp_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess) << profile;
  EXPECT_TRUE(rig.ctrl.IsSegmentPlannerConfigured()) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.cost.w_perp"), 40.0) << profile;
  EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().mpc_segment.w_perp, 40.0) << profile;
  // Read-only, like every other mirror of the profile.
  EXPECT_FALSE(rig.Write("planner.segment.mpc.cost.w_perp", 0.0));
}

TEST_P(ShippedCatchingProfile, ShipsTheClosingWindowPathWeightWritten) {
  // #716: `cost.w_path` is WRITTEN (0 = off).
  const auto& profile = GetParam().first;
  const YAML::Node node = ShippedNode(profile);
  const YAML::Node cost = node["catching"]["planner"]["segment"]["mpc"]["cost"];
  ASSERT_TRUE(cost.IsMap()) << profile;
  ASSERT_TRUE(cost["w_path"].IsDefined()) << profile << ": cost.w_path is not written";
  EXPECT_GE(cost["w_path"].as<double>(), 0.0) << profile;
  const YAML::Node in_fragment = RawControllerFile(
      profile,
      "catching/segment_mpc.yaml")["catching"]["planner"]["segment"]["mpc"]["cost"]["w_path"];
  EXPECT_TRUE(in_fragment.IsDefined()) << profile << ": the key belongs to segment_mpc.yaml";
  const auto planner = rtc::catching::ParsePlannerParams(node["catching"]);
  EXPECT_EQ(planner.mpc_segment.w_path, cost["w_path"].as<double>()) << profile;
  EXPECT_EQ(rtc::catching::MpcSegmentCoreParams{}.w_path, 0.0) << "the code default stays off";
}

TEST_P(ShippedCatchingProfile, MirrorsTheClosingWindowPathWeightItRunsWith) {
  // As the stop-path mirror: term ON, so the hand's closing timing (TBD would refuse) reaches the
  // planner and every catch core warms with its window nodes.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  node["catching"]["planner"]["segment"]["mpc"]["cost"]["w_path"] = 40.0;
  ShippedRig rig(profile, node, "catching_shipped_w_path_" + profile);
  ASSERT_EQ(rig.Configure(), kSuccess) << profile;
  EXPECT_TRUE(rig.ctrl.IsSegmentPlannerConfigured()) << profile;
  EXPECT_DOUBLE_EQ(rig.Double("planner.segment.mpc.cost.w_path"), 40.0) << profile;
  EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().mpc_segment.w_path, 40.0) << profile;
  EXPECT_FALSE(rig.Write("planner.segment.mpc.cost.w_path", 0.0));
}

TEST_P(ShippedCatchingProfile, RefusesAJerkWeightListOfTheWrongLengthAtConfigure) {
  // The parser has no joint count, so configure checks the length where the arm is known.
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithPlanner(profile, true, false);
  const auto arm_dof = static_cast<int>(node["catching"]["robot"]["arm"]["qdd_max"].size());
  YAML::Node weights;
  for (int i = 0; i < arm_dof - 1; ++i) {
    weights.push_back(1.0);
  }
  node["catching"]["planner"]["segment"]["mpc"]["cost"]["jerk_weight"] = weights;
  ShippedRig rig(profile, node, "catching_shipped_jw_len_" + profile);
  const auto rc = rig.Configure();
  EXPECT_FALSE(rc == kSuccess && rig.ctrl.IsSegmentPlannerConfigured())
      << profile << ": a list one short was accepted";
}

TEST(DemoCatchingWaitPose, WithoutAnArmBoxTheSwitchedInPoseIsRefusedAndTheYamlPoseStands) {
  // Fail-closed half: with no arm model there is no margined box, so `current` must refuse (and
  // count). Adoption, E-STOP and re-activation run in test_catching_supervisor_scenarios.cpp.
  WaitPoseRig rig("current", "catching_wait_pose_current");
  rig.ConfigureAndActivate();
  EXPECT_EQ(rig.handle->get_parameter("planner.wait_pose_source").as_string(), "current");
  // The read-only mirror is the YAML value whatever the source.
  EXPECT_EQ(rig.handle->get_parameter("planner.wait_pose").as_double_array(), rig.yaml_wait);

  (void)rig.ctrl.Compute(MakeState(0.3, kP1bHandChannels));
  EXPECT_FALSE(rig.ctrl.IsWaitPoseAdoptedForTesting());
  EXPECT_FALSE(rig.ctrl.GetPlannerRtState().wait_pose_adopted);
  EXPECT_FALSE(rig.ctrl.GetLastTickRecord().wait_pose_adopted);
  EXPECT_EQ(rig.ctrl.GetWaitPoseRefusedCount(), 1U) << "refused once, on the first readable tick";
  rig.ExpectWaitPoseIs(rig.yaml_wait, "refused → YAML");
  // One refusal event per activation, not a retry per tick.
  (void)rig.ctrl.Compute(MakeState(0.3, kP1bHandChannels));
  EXPECT_EQ(rig.ctrl.GetWaitPoseRefusedCount(), 1U);
  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  ASSERT_EQ(rig.ctrl.on_activate(rig.prev), kSuccess);
  (void)rig.ctrl.Compute(MakeState(0.3, kP1bHandChannels));
  EXPECT_EQ(rig.ctrl.GetWaitPoseRefusedCount(), 2U);
  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST(DemoCatchingWaitPose, TheYamlSourceIsTheDefaultAndNeverAdopts) {
  WaitPoseRig rig(nullptr, "catching_wait_pose_yaml");
  rig.ConfigureAndActivate();
  EXPECT_EQ(rig.handle->get_parameter("planner.wait_pose_source").as_string(), "yaml");
  const ControllerState first = MakeState(0.3, kP1bHandChannels);
  (void)rig.ctrl.Compute(first);
  EXPECT_FALSE(rig.ctrl.IsWaitPoseAdoptedForTesting());
  EXPECT_FALSE(rig.ctrl.GetLastTickRecord().wait_pose_adopted);
  EXPECT_FALSE(rig.ctrl.GetPlannerRtState().wait_pose_adopted);
  rig.ExpectWaitPoseIs(rig.yaml_wait, "YAML");
  EXPECT_EQ(rig.ctrl.GetWaitPoseRefusedCount(), 0U);
  ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

// ── One search and one segment planner per configuration ────────────────────
// The shipped profile with its two selectors set and some fragments LEFT OUT of the include list,
// read back through the CM's loader: the tree a profile without those files composes to.

constexpr const char* kFragmentGrid = "search_grid.yaml";
constexpr const char* kFragmentNlp = "search_nlp.yaml";
constexpr const char* kFragmentClosedForm = "planner_closed_form.yaml";
constexpr const char* kFragmentMpc = "segment_mpc.yaml";
constexpr const char* kFragmentDocking = "segment_mpc_docking.yaml";
constexpr std::array<const char*, 5> kFragments{kFragmentGrid, kFragmentNlp, kFragmentClosedForm,
                                                kFragmentMpc, kFragmentDocking};

struct Selection {
  const char* search;
  const char* segment;
  // The fragments this selection's two functions read.
  std::vector<const char*> own;
};

// The five combinations that run (nlp with closed_form does not).
std::vector<Selection> RunnableSelections() {
  return {
      {"grid", "closed_form", {kFragmentGrid, kFragmentClosedForm}},
      {"grid", "mpc", {kFragmentGrid, kFragmentMpc}},
      {"grid", "mpc_docking", {kFragmentGrid, kFragmentDocking}},
      {"nlp", "mpc", {kFragmentNlp, kFragmentMpc}},
      {"nlp", "mpc_docking", {kFragmentNlp, kFragmentDocking}},
  };
}

YAML::Node ShippedWithSelection(const std::string& profile, const std::string& search,
                                const std::string& segment,
                                const std::vector<const char*>& dropped) {
  namespace fs = std::filesystem;
  static std::atomic<int> serial{0};
  const fs::path src = fs::path(RTC_DEMO_SHARED_CONFIG_DIR) / profile / "controllers";
  const fs::path dst =
      fs::temp_directory_path() / ("rtc_catching_selection_" + std::to_string(::getpid()) + "_" +
                                   std::to_string(serial.fetch_add(1)));
  fs::remove_all(dst);
  fs::create_directories(dst / "catching");
  YAML::Node main = YAML::LoadFile((src / "demo_catching_controller.yaml").string());
  YAML::Node kept(YAML::NodeType::Sequence);
  for (const auto& entry : main["include"]) {
    const std::string rel = entry.as<std::string>();
    const std::string name = fs::path(rel).filename().string();
    const bool drop =
        std::any_of(dropped.begin(), dropped.end(), [&name](const char* d) { return name == d; });
    if (!drop) {
      kept.push_back(rel);
      fs::copy_file(src / rel, dst / rel);
    }
  }
  main["include"] = kept;
  YAML::Node planner = main["demo_catching_controller"]["catching"]["planner"];
  planner["search"]["mode"] = search;
  planner["segment"]["mode"] = segment;
  planner["enabled"] = true;
  main["demo_catching_controller"]["diagnostic"]["oracle_plan"]["enabled"] = false;
  {
    std::ofstream out(dst / "demo_catching_controller.yaml");
    out << YAML::Dump(main);
  }
  YAML::Node node = rtc::LoadControllerConfig((dst / "demo_catching_controller.yaml").string(),
                                              "demo_catching_controller");
  fs::remove_all(dst);
  return node;
}

// Every fragment but `own`.
std::vector<const char*> AllBut(const std::vector<const char*>& own) {
  std::vector<const char*> out;
  for (const char* f : kFragments) {
    if (std::find(own.begin(), own.end(), f) == own.end()) {
      out.push_back(f);
    }
  }
  return out;
}

/// The WARN..`max_severity` lines logged while it lives (process-global handler, restored on
/// destruction).
class ConfigureLog {
 public:
  explicit ConfigureLog(int max_severity = RCUTILS_LOG_SEVERITY_FATAL)
      : previous_(rcutils_logging_get_output_handler()) {
    MaxSeverity() = max_severity;
    {
      const std::lock_guard<std::mutex> lock(Mutex());
      Lines().clear();
    }
    rcutils_logging_set_output_handler(&ConfigureLog::Handler);
  }

  ~ConfigureLog() { rcutils_logging_set_output_handler(previous_); }

  ConfigureLog(const ConfigureLog&) = delete;
  ConfigureLog& operator=(const ConfigureLog&) = delete;

  [[nodiscard]] static bool Said(const std::string& needle) {
    const std::lock_guard<std::mutex> lock(Mutex());
    return std::any_of(Lines().begin(), Lines().end(), [&needle](const std::string& line) {
      return line.find(needle) != std::string::npos;
    });
  }

  [[nodiscard]] static std::vector<std::string> Containing(const std::string& needle) {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::vector<std::string> hits;
    for (const auto& line : Lines()) {
      if (line.find(needle) != std::string::npos) {
        hits.push_back(line);
      }
    }
    return hits;
  }

  [[nodiscard]] static std::string All() {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::string out;
    for (const auto& line : Lines()) {
      out += line + "\n";
    }
    return out;
  }

 private:
  static void Handler(const rcutils_log_location_t* /*location*/, int severity,
                      const char* /*name*/, rcutils_time_point_value_t /*timestamp*/,
                      const char* format, va_list* args) {
    if (severity < RCUTILS_LOG_SEVERITY_WARN || severity > MaxSeverity()) {
      return;
    }
    // Value-initialised: on an encoding failure vsnprintf need not terminate.
    char buffer[2048]{};
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    const std::lock_guard<std::mutex> lock(Mutex());
    Lines().emplace_back(buffer);
  }

  static std::atomic<int>& MaxSeverity() {
    static std::atomic<int> severity{RCUTILS_LOG_SEVERITY_FATAL};
    return severity;
  }

  static std::vector<std::string>& Lines() {
    static std::vector<std::string> lines;
    return lines;
  }

  static std::mutex& Mutex() {
    static std::mutex m;
    return m;
  }

  rcutils_logging_output_handler_t previous_;
};

TEST_P(ShippedCatchingProfile, AKeyOfEachFragmentReachesTheControllerThatRunsIt) {
  // Main file plus five `include:` fragments, one per function. One mirrored key per fragment is
  // moved in the composed tree and read back from a selection that RUNS that function (others have
  // no mirror). The main file alone must NOT hold the key: that ties each line to its fragment and
  // fails if an include entry is dropped.
  const auto& profile = GetParam().first;

  using Path = std::vector<std::string>;  // under `catching:`

  struct Case {
    const char* fragment;
    const char* search;
    const char* segment;
    Path path;
    const char* mirror;
    double moved_by;
    // Keys that must move with it: grid search's own copy of a closed_form value parks grid x
    // closed_form when they differ.
    std::vector<Path> with;
  };

  const std::vector<Case> cases = {
      {kFragmentGrid,
       "grid",
       "mpc",
       {"planner", "search", "grid", "time", "margin"},
       "planner.search.grid.time.margin",
       0.01,
       {}},
      {kFragmentClosedForm,
       "grid",
       "closed_form",
       {"reference", "omega"},
       "reference.omega",
       -1.0,
       {{"planner", "search", "grid", "reference", "omega"}}},
      {kFragmentMpc,
       "grid",
       "mpc",
       {"planner", "segment", "mpc", "catch", "gamma_ref"},
       "planner.segment.mpc.catch.gamma_ref",
       -0.1,
       {}},
      {kFragmentMpc,
       "grid",
       "mpc",
       {"planner", "segment", "mpc", "switch_margin"},
       "planner.segment.mpc.switch_margin",
       -0.1,
       {}},
      {kFragmentNlp,
       "nlp",
       "mpc",
       {"planner", "search", "nlp", "t_max"},
       "planner.search.nlp.t_max",
       -0.01,
       {}},
      {kFragmentDocking,
       "grid",
       "mpc_docking",
       {"planner", "segment", "mpc_docking", "switch_margin"},
       "planner.segment.mpc_docking.switch_margin",
       -0.1,
       {}},
  };
  const auto at = [](const YAML::Node& root, const Path& path) {
    YAML::Node cursor = YAML::Clone(root);  // a const walk: operator[] must not insert
    for (const auto& key : path) {
      const YAML::Node& view = cursor;
      const YAML::Node next = view[key];
      if (!next.IsDefined()) {
        return YAML::Node(YAML::NodeType::Undefined);
      }
      cursor.reset(next);
    }
    return cursor;
  };
  const auto move = [&at](YAML::Node catching, const Path& path, double by) {
    const double moved = at(catching, path).as<double>() + by;
    YAML::Node parent = catching;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
      parent.reset(parent[path[i]]);
    }
    parent[path.back()] = moved;
    return moved;
  };

  const YAML::Node main_only =
      RawControllerFile(profile, "demo_catching_controller.yaml")["catching"];

  int n = 0;
  for (const Case& c : cases) {
    SCOPED_TRACE(std::string(c.mirror) + " (" + c.fragment + ", " + c.search + " x " + c.segment +
                 ")");
    ASSERT_FALSE(at(main_only, c.path).IsDefined())
        << profile << ": the key is in the main file, not in its fragment";
    YAML::Node node = ShippedWithSelection(profile, c.search, c.segment, {});
    ASSERT_TRUE(at(node["catching"], c.path).IsDefined())
        << profile << ": the key is missing from the composed tree";
    const double moved = move(node["catching"], c.path, c.moved_by);
    for (const Path& other : c.with) {
      ASSERT_TRUE(at(node["catching"], other).IsDefined()) << profile;
      static_cast<void>(move(node["catching"], other, c.moved_by));
    }
    ShippedRig rig(profile, node,
                   "catching_shipped_fragments_" + profile + "_" + std::to_string(n++));
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess) << ConfigureLog::All();
    ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled()) << "the moved key parked the selection:\n"
                                               << ConfigureLog::All();
    EXPECT_DOUBLE_EQ(rig.Double(c.mirror), moved);
  }
}

TEST_P(ShippedCatchingProfile, EachSelectionConfiguresOnItsOwnFragmentsAlone) {
  const auto& profile = GetParam().first;
  using rtc::catching::CatchingSearchMode;
  using rtc::catching::CatchingSegmentMode;
  int n = 0;
  for (const Selection& sel : RunnableSelections()) {
    SCOPED_TRACE(std::string(sel.search) + " x " + sel.segment);
    // Only the selected functions' fragments are in the profile.
    YAML::Node node = ShippedWithSelection(profile, sel.search, sel.segment, AllBut(sel.own));
    ShippedRig rig(profile, node, "catching_selection_" + profile + "_" + std::to_string(n++));
    ASSERT_EQ(rig.configs.size(), 2U);
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess) << ConfigureLog::All();
    ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled())
        << "parked although every fragment the selection reads is there:\n"
        << ConfigureLog::All();
    // Exactly the selected search and segment planner were built.
    const bool grid = std::string(sel.search) == "grid";
    const std::string segment = sel.segment;
    EXPECT_EQ(rig.ctrl.GetSearchMode(),
              grid ? CatchingSearchMode::kGrid : CatchingSearchMode::kNlp);
    EXPECT_STREQ(rtc::catching::SegmentModeName(rig.ctrl.GetSegmentMode()), sel.segment);
    EXPECT_EQ(rig.ctrl.GetGridCatchSearchForTesting() != nullptr, grid);
    EXPECT_EQ(rig.ctrl.GetNlpCatchSearchForTesting() != nullptr, !grid);
    EXPECT_EQ(rig.ctrl.GetMpcSegmentPlannerForTesting() != nullptr, segment == "mpc");
    EXPECT_EQ(rig.ctrl.GetMpcDockingSegmentPlannerForTesting() != nullptr,
              segment == "mpc_docking");
    EXPECT_TRUE(rig.ctrl.IsGridCatchSearchConfigured()) << "a search is installed";
    EXPECT_EQ(rig.ctrl.IsSegmentPlannerConfigured(), segment != "closed_form");
    // The mirrors say what runs, and only that.
    EXPECT_EQ(rig.String("planner.search.mode"), sel.search);
    EXPECT_EQ(rig.String("planner.segment.mode"), sel.segment);
    EXPECT_EQ(rig.node->has_parameter("reference.a_max"), segment == "closed_form");
    EXPECT_EQ(rig.node->has_parameter("planner.search.grid.slice.dt"), grid);
    EXPECT_EQ(rig.node->has_parameter("planner.search.nlp.cand_dt"), !grid);
    EXPECT_EQ(rig.node->has_parameter("planner.segment.mpc.horizon.n_nodes"), segment == "mpc");
    EXPECT_EQ(rig.node->has_parameter("planner.segment.mpc_docking.approach.n_pre_max"),
              segment == "mpc_docking");
    // A mode that follows segments runs with no `reference.*` at all: the arm
    // path is wired, and the configuration activates.
    ASSERT_EQ(rig.ctrl.on_activate(rig.prev), kSuccess) << ConfigureLog::All();
    ASSERT_EQ(rig.ctrl.on_deactivate(rig.prev), kSuccess);
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

TEST_P(ShippedCatchingProfile, ASelectionWithoutItsOwnFragmentParksAndNamesTheMissingKeys) {
  const auto& profile = GetParam().first;
  // The prefix of the keys each fragment owns: what the configure log has to
  // name when the fragment is not there.
  const std::map<std::string, std::string> owned{
      {kFragmentGrid, "planner.search.grid."},
      {kFragmentNlp, "planner.search.nlp."},
      {kFragmentClosedForm, "reference."},
      {kFragmentMpc, "planner.segment.mpc."},
      {kFragmentDocking, "planner.segment.mpc_docking."},
  };
  int n = 0;
  for (const Selection& sel : RunnableSelections()) {
    for (const char* missing : sel.own) {
      SCOPED_TRACE(std::string(sel.search) + " x " + sel.segment + " without " + missing);
      YAML::Node node = ShippedWithSelection(profile, sel.search, sel.segment, {missing});
      ShippedRig rig(profile, node, "catching_missing_" + profile + "_" + std::to_string(n++));
      ASSERT_EQ(rig.configs.size(), 2U);
      const ConfigureLog log;
      // Parked, never refused, and the log names the key.
      ASSERT_EQ(rig.Configure(), kSuccess) << ConfigureLog::All();
      EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
      EXPECT_TRUE(ConfigureLog::Said(owned.at(missing))) << ConfigureLog::All();
      EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
      ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
    }
  }
}

TEST_P(ShippedCatchingProfile, AWrongValueOfAnUnselectedFunctionDoesNotBreakTheConfigure) {
  const auto& profile = GetParam().first;

  struct Case {
    const char* search;
    const char* segment;
    // A value outside its range, in a function the selection does not run …
    std::vector<std::string> path;
    const char* value;
    // … and the selection under which that same value IS read.
    const char* reads_search;
    const char* reads_segment;
  };

  const std::vector<Case> cases{
      {"grid",
       "closed_form",
       {"planner", "segment", "mpc", "horizon", "n_nodes"},
       "999",
       "grid",
       "mpc"},
      {"grid",
       "mpc",
       {"planner", "segment", "mpc_docking", "approach", "n_pre_max"},
       "999",
       "grid",
       "mpc_docking"},
      {"nlp", "mpc", {"planner", "search", "grid", "slice", "dt"}, "9.0", "grid", "mpc"},
      {"grid", "mpc", {"planner", "search", "nlp", "cand_dt"}, "9.0", "nlp", "mpc"},
      // The keys the catching parser itself reads (not the planner's parser):
      // the mpc planner's switch margin, the grid search's speed margin, the
      // closed_form law's natural frequency — a range, and two typos.
      {"grid", "mpc_docking", {"planner", "segment", "mpc", "switch_margin"}, "0", "grid", "mpc"},
      {"nlp",
       "mpc",
       {"planner", "search", "grid", "gamma", "eta_v"},
       "not-a-number",
       "grid",
       "mpc"},
      {"grid", "mpc", {"reference", "omega"}, "not-a-number", "grid", "closed_form"},
  };
  const auto configure = [&profile](const char* search, const char* segment, const Case& c,
                                    const std::string& name) {
    YAML::Node node = ShippedWithSelection(profile, search, segment, {});
    YAML::Node leaf = node["catching"];
    for (const std::string& key : c.path) {
      leaf.reset(leaf[key]);
    }
    leaf = c.value;
    ShippedRig rig(profile, node, name);
    struct Verdict {
      DemoCatchingController::CallbackReturn result;
      bool parked;
    };
    const auto result = rig.Configure();
    const Verdict v{result, rig.ctrl.IsSimOnlyDisabled()};
    static_cast<void>(rig.ctrl.on_cleanup(rig.prev));
    return v;
  };
  int n = 0;
  for (const Case& c : cases) {
    SCOPED_TRACE(std::string(c.search) + " x " + c.segment + ": " + c.path.back() + " = " +
                 c.value);
    const std::string tag = profile + "_" + std::to_string(n++);
    // Where the function does not run the value is not this configure's.
    const auto unselected = configure(c.search, c.segment, c, "catching_wrong_unselected_" + tag);
    EXPECT_EQ(unselected.result, kSuccess);
    EXPECT_FALSE(unselected.parked);
    // Positive control: where it does run, the same value refuses the configure.
    const auto selected =
        configure(c.reads_search, c.reads_segment, c, "catching_wrong_selected_" + tag);
    EXPECT_EQ(selected.result, kFailure);
  }
}

TEST_P(ShippedCatchingProfile, TheNlpSearchWithTheClosedFormLawParksNamingBothKeys) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithSelection(profile, "nlp", "closed_form", {});
  ShippedRig rig(profile, node, "catching_combination_" + profile);
  const ConfigureLog log;
  ASSERT_EQ(rig.Configure(), kSuccess);
  EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(rig.ctrl.GetParkReason(),
            integrated_bringup::CatchingParkReason::kSearchSegmentCombination);
  EXPECT_TRUE(ConfigureLog::Said("catching.planner.search.mode: nlp")) << ConfigureLog::All();
  EXPECT_TRUE(ConfigureLog::Said("catching.planner.segment.mode: closed_form"));
  EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, TheCloseLeadReachesEveryReaderAndTheClosureTimeItsOwn) {
  const auto& profile = GetParam().first;
  // A lead well apart from the closure time, so that each reader shows which
  // of the two it took.
  constexpr double kLead = 0.02;
  YAML::Node node = ShippedWithSelection(profile, "grid", "mpc", {});
  const double e2e = node["catching"]["robot"]["hand"]["T_close_e2e"].as<double>();
  ASSERT_GT(e2e, 2.0 * kLead) << "precondition: the two values are apart";
  node["catching"]["robot"]["hand"]["T_close_lead"] = kLead;
  ShippedRig rig(profile, node, "catching_lead_" + profile);
  const ConfigureLog log;
  ASSERT_EQ(rig.Configure(), kSuccess);
  ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
  // The search: the lead times the close command and the commit gate; the
  // closure time (+ h/2) is what the closing hand absorbs (the gamma window).
  const auto& grid = rig.ctrl.GetGridCatchSearchConstantsForTesting();
  EXPECT_DOUBLE_EQ(grid.t_close_lead, kLead);
  EXPECT_DOUBLE_EQ(grid.t_close_total, e2e + 0.5 / kShippedControlRateHz);
  // The mirrors: both, each under its own name.
  EXPECT_DOUBLE_EQ(rig.Double("hand.T_close_lead"), kLead);
  EXPECT_DOUBLE_EQ(rig.Double("hand.T_close_e2e"), e2e);
  // The profile gives the key: nothing is said about a missing one.
  EXPECT_FALSE(ConfigureLog::Said("robot.hand.T_close_lead is not set"));
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, TheLeadIsRunFromWhatTheFollowedSegmentsMakeOfTheCatchInstant) {
  const auto& profile = GetParam().first;
  // `robot.hand.T_close_lead` is to the ball's arrival at the catch point. The
  // `robot.hand.T_close_lead` is relative to the ball's arrival at the catch point. The mpc_docking
  // planner places a plan's catch instant at the entrance-plane crossing, s_ent earlier, so there
  // the lead as run is shorter by that flight. closed_form and mpc put it at t_c whichever search
  // made the plan. A docking function's own cores always have the entrance crossing as catch node,
  // so their nominal closure instant is T_close_e2e less the lead from THAT crossing.
  // T_close_e2e less the lead from THAT crossing, at their own closing speed.
  int n = 0;
  for (const Selection& sel : RunnableSelections()) {
    SCOPED_TRACE(std::string(sel.search) + " x " + sel.segment);
    YAML::Node node = ShippedWithSelection(profile, sel.search, sel.segment, {});
    const YAML::Node hand = node["catching"]["robot"]["hand"];
    const double lead = hand["T_close_lead"].as<double>();
    const double e2e = hand["T_close_e2e"].as<double>();
    const double s_ent = hand["docking"]["s_ent"].as<double>();
    const std::string segment = sel.segment;
    const bool nlp = std::string(sel.search) == "nlp";
    const bool docking = segment == "mpc_docking";
    const YAML::Node planner = node["catching"]["planner"];
    const YAML::Node core =
        docking ? planner["segment"]["mpc_docking"]["core"] : planner["search"]["nlp"]["core"];
    const double c_ref = -core["catch"]["nu_ref"][2].as<double>();
    ASSERT_GT(c_ref, 0.0);
    const double from_entrance = lead - s_ent / c_ref;
    const double as_run = docking ? from_entrance : lead;
    ShippedRig rig(profile, node, "catching_lead_axis_" + profile + "_" + std::to_string(n++));
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess);
    ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
    EXPECT_DOUBLE_EQ(rig.Double("hand.T_close_lead"), lead);
    EXPECT_NEAR(rig.Double("hand.T_close_lead_from_t_c"), as_run, 1e-12);
    if (docking) {
      EXPECT_LT(as_run, lead);
    }
    if (nlp || docking) {
      // The docking cores' nominal closure instant, inside the hand's window.
      const double delta_0 = rig.Double("hand.docking.closure.delta_0");
      EXPECT_NEAR(delta_0, e2e - from_entrance, 1e-12);
      EXPECT_GT(delta_0, hand["docking"]["closure"]["delta_lo"].as<double>());
      EXPECT_LT(delta_0, hand["docking"]["closure"]["delta_hi"].as<double>());
    }
    if (!nlp) {
      EXPECT_NEAR(rig.ctrl.GetGridCatchSearchConstantsForTesting().t_close_lead, as_run, 1e-12);
    }
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

// An overlay writing one leaf into a profile without the nlp fragment makes the map exist with code
// defaults nobody wrote: parked, the missing core named.
TEST_P(ShippedCatchingProfile, AnNlpMapWithoutItsCoreParksNamingIt) {
  const auto& profile = GetParam().first;
  int n = 0;
  for (const char* segment : {"mpc", "mpc_docking"}) {
    SCOPED_TRACE(segment);
    YAML::Node node = ShippedWithSelection(profile, "nlp", segment, {kFragmentNlp});
    node["catching"]["planner"]["search"]["nlp"]["budget"]["solve_s"] = 0.02;
    ShippedRig rig(profile, node, "catching_nlp_no_core_" + profile + "_" + std::to_string(n++));
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess) << ConfigureLog::All();
    EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
    EXPECT_EQ(rig.ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kMpcDockingInvalid);
    EXPECT_TRUE(ConfigureLog::Said("'catching.planner.search.nlp.core' is not in this profile"))
        << ConfigureLog::All();
    EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

// The planner refuses a first segment from an RT state older than its bound, so an nlp budget at
// that bound never publishes a pair: parked, key named.
TEST_P(ShippedCatchingProfile, AnNlpBudgetThatOutlastsTheRtStateParksNamingTheKey) {
  const auto& profile = GetParam().first;
  int n = 0;
  for (const char* segment : {"mpc", "mpc_docking"}) {
    SCOPED_TRACE(segment);
    YAML::Node node = ShippedWithSelection(profile, "nlp", segment, {});
    node["catching"]["planner"]["search"]["nlp"]["budget"]["budget_s"] = 0.05;
    ShippedRig rig(profile, node, "catching_nlp_budget_" + profile + "_" + std::to_string(n++));
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess);
    EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
    EXPECT_EQ(rig.ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kMpcDockingInvalid);
    EXPECT_TRUE(ConfigureLog::Said("catching.planner.search.nlp.budget.budget_s"))
        << ConfigureLog::All();
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

// Every `provisional` flag of a tree cleared, but for the one path given.
void ClearProvisionalBut(YAML::Node node, const std::string& keep, const std::string& path = "") {
  if (!node.IsMap()) {
    return;
  }
  for (auto it = node.begin(); it != node.end(); ++it) {
    const std::string key = it->first.as<std::string>();
    const std::string here = path.empty() ? key : path + "." + key;
    if ((key == "provisional" || key == "qdd_provisional") && here != keep) {
      it->second = false;
    } else {
      ClearProvisionalBut(it->second, keep, here);
    }
  }
}

// The hand's capture set is sim identification while `robot.hand.docking.provisional` is true, read
// only by the two docking functions: a real arm selecting one is parked for THAT flag (all others
// cleared). Controls: neither function; flag cleared too. QP allocations inside a solve are a
// recorded RT-1 violation (invariants.md, #654), not a park condition.
TEST_P(ShippedCatchingProfile, OnARealArmADockingFunctionParksWhileTheCaptureSetIsProvisional) {
  const auto& profile = GetParam().first;

  struct Case {
    const char* search;
    const char* segment;
    bool docking_function;
    bool capture_set_provisional;
  };

  int n = 0;
  for (const Case& c :
       {Case{"grid", "mpc", false, true}, Case{"nlp", "mpc", true, true},
        Case{"grid", "mpc_docking", true, true}, Case{"nlp", "mpc_docking", true, true},
        Case{"nlp", "mpc_docking", true, false}}) {
    SCOPED_TRACE(std::string(c.search) + " x " + c.segment +
                 (c.capture_set_provisional ? " (provisional)" : " (cleared)"));
    YAML::Node node = ShippedWithSelection(profile, c.search, c.segment, {});
    ClearProvisionalBut(node["catching"],
                        c.capture_set_provisional ? "robot.hand.docking.provisional" : "");
    ShippedRig rig(profile, node, "catching_real_docking_" + profile + "_" + std::to_string(n++),
                   "mpc_on", /*real_arm=*/true);
    const ConfigureLog log;
    ASSERT_EQ(rig.Configure(), kSuccess);
    ASSERT_TRUE(rig.ctrl.IsRealArmConfig());
    if (c.docking_function && c.capture_set_provisional) {
      EXPECT_TRUE(rig.ctrl.IsSimOnlyDisabled());
      EXPECT_EQ(rig.ctrl.GetParkReason(),
                integrated_bringup::CatchingParkReason::kMpcDockingInvalid)
          << ConfigureLog::All();
      EXPECT_TRUE(ConfigureLog::Said("sim only while `robot.hand.docking.provisional` is true"))
          << ConfigureLog::All();
      EXPECT_EQ(rig.ctrl.on_activate(rig.prev), kFailure);
    } else {
      // Controls: not parked by this gate.
      EXPECT_NE(rig.ctrl.GetParkReason(),
                integrated_bringup::CatchingParkReason::kMpcDockingInvalid)
          << ConfigureLog::All();
      EXPECT_FALSE(ConfigureLog::Said("sim only while")) << ConfigureLog::All();
      if (c.docking_function) {
        // Both docking functions, every flag cleared: nothing else parks it.
        EXPECT_FALSE(rig.ctrl.IsSimOnlyDisabled())
            << "park reason " << static_cast<int>(rig.ctrl.GetParkReason()) << "\n"
            << ConfigureLog::All();
      }
    }
    ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
  }
}

TEST_P(ShippedCatchingProfile, AProfileWithoutACloseLeadClosesTheClosureTimeEarlyAndSaysSo) {
  const auto& profile = GetParam().first;
  YAML::Node node = ShippedWithSelection(profile, "grid", "mpc", {});
  const double e2e = node["catching"]["robot"]["hand"]["T_close_e2e"].as<double>();
  node["catching"]["robot"]["hand"].remove("T_close_lead");
  ShippedRig rig(profile, node, "catching_no_lead_" + profile);
  const ConfigureLog log;
  ASSERT_EQ(rig.Configure(), kSuccess);
  ASSERT_FALSE(rig.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
  EXPECT_DOUBLE_EQ(rig.ctrl.GetGridCatchSearchConstantsForTesting().t_close_lead, e2e);
  EXPECT_DOUBLE_EQ(rig.Double("hand.T_close_lead"), e2e);
  EXPECT_TRUE(ConfigureLog::Said("robot.hand.T_close_lead is not set")) << ConfigureLog::All();
  ASSERT_EQ(rig.ctrl.on_cleanup(rig.prev), kSuccess);
}

TEST_P(ShippedCatchingProfile, TheSearchMayStopBeforeThePlanFreezesNeverAfter) {
  const auto& profile = GetParam().first;
  const auto parked_with = [&profile](double t_stop_plan, const std::string& name) {
    YAML::Node node = ShippedWithSelection(profile, "grid", "mpc", {});
    const double t_freeze = node["catching"]["planner"]["freeze"]["T_freeze"].as<double>();
    node["catching"]["planner"]["freeze"]["t_stop_plan"] = t_freeze + t_stop_plan;
    ShippedRig rig(profile, node, name);
    EXPECT_EQ(rig.Configure(), kSuccess);
    const bool parked = rig.ctrl.IsSimOnlyDisabled();
    if (parked) {
      EXPECT_EQ(rig.ctrl.GetParkReason(), integrated_bringup::CatchingParkReason::kPlannerUnset);
    } else {
      EXPECT_DOUBLE_EQ(rig.ctrl.GetPlannerParams().t_stop_plan, t_freeze + t_stop_plan);
    }
    static_cast<void>(rig.ctrl.on_cleanup(rig.prev));
    return parked;
  };
  const ConfigureLog log;
  EXPECT_FALSE(parked_with(0.0, "catching_stop_at_" + profile));
  EXPECT_FALSE(parked_with(0.2, "catching_stop_before_" + profile));
  EXPECT_TRUE(parked_with(-0.05, "catching_stop_after_" + profile));
  EXPECT_TRUE(ConfigureLog::Said("planner.freeze.t_stop_plan")) << ConfigureLog::All();
  EXPECT_TRUE(ConfigureLog::Said("planner.freeze.T_freeze"));
}

INSTANTIATE_TEST_SUITE_P(BothCatchingRobots, ShippedCatchingProfile,
                         ::testing::Values(std::pair<std::string, int>{"ur5e_p1b", 10},
                                           std::pair<std::string, int>{"iiwa7_leap", 16}),
                         [](const auto& info) { return info.param.first; });

// ── The search on a chain of the arm device (#640) ──────────────────────────
// No shipped profile names `planner.search.sub_model`, so these add one sub-model to ur5e_p1b
// (`shoulder_link` to the catch frame's parent: the catch chain with its first joint locked, as
// G1's waist + right arm is of 17 joints). Judged: what each planner part is built on and what is
// refused, not a catch.

constexpr const char* kChainProfile = "ur5e_p1b";
constexpr const char* kChainName = "ur5e_catch_chain";
constexpr const char* kChainLockedJoint = "shoulder_pan_joint";

rtc_urdf_bridge::ModelConfig ModelWithSearchChain(const std::string& tip = "l_palm_link",
                                                  const std::string& root = "shoulder_link") {
  rtc_urdf_bridge::ModelConfig cfg = ShippedModelConfig(kChainProfile);
  cfg.sub_models.push_back({kChainName, root, tip});
  return cfg;
}

// A controller of the shipped profile on `cfg`, planner on, `planner.search.sub_model` set unless
// empty. `selection` is a ShippedWithSelection tree; else the shipped pair.
struct SearchChainBringUp {
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  DemoCatchingController ctrl{""};
  std::vector<std::string> arm_joints;
  YAML::Node yaml;

  DemoCatchingController::CallbackReturn Configure(const rtc_urdf_bridge::ModelConfig& cfg,
                                                   const std::string& search_sub_model,
                                                   const std::string& node_name,
                                                   const YAML::Node& selection = YAML::Node()) {
    yaml = selection.IsDefined() && selection.IsMap()
               ? YAML::Clone(selection)
               : ShippedWithPlanner(kChainProfile, /*planner=*/true, /*oracle=*/false);
    if (!search_sub_model.empty()) {
      yaml["catching"]["planner"]["search"]["sub_model"] = search_sub_model;
    }
    const auto configs = ShippedSimConfigs(kChainProfile, yaml);
    for (const auto& [group, device] : configs) {
      const auto& names = device.joint_state_names;
      if (std::find(names.begin(), names.end(), kChainLockedJoint) != names.end()) {
        arm_joints = names;
      }
    }
    node = NodeWithProfile(node_name, "mpc_on");
    ctrl.SetSystemModelConfig(cfg);
    ctrl.SetSharedModelBuilder(std::make_shared<rtc_urdf_bridge::PinocchioModelBuilder>(cfg));
    ctrl.SetControlRate(kShippedControlRateHz);
    ctrl.SetDeviceNameConfigs(configs);
    return ctrl.on_configure(rclcpp_lifecycle::State{}, node, yaml);
  }

  // The same configuration again, on the same controller and node.
  DemoCatchingController::CallbackReturn ConfigureAgain() {
    return ctrl.on_configure(rclcpp_lifecycle::State{}, node, yaml);
  }

  // The arm device's joints but the one the chain locks, as device indices.
  [[nodiscard]] rtc::catching::JointSet ChainJoints() const {
    rtc::catching::JointSet set = 0;
    for (std::size_t d = 0; d < arm_joints.size(); ++d) {
      if (arm_joints[d] != kChainLockedJoint) {
        set |= rtc::catching::JointSet{1} << d;
      }
    }
    return set;
  }
};

TEST(CatchingSearchChainConfigure, TheSearchIsBuiltOnTheChainAndTheSegmentsOnTheDevice) {
  const rtc_urdf_bridge::ModelConfig cfg = ModelWithSearchChain();
  const rclcpp_lifecycle::State prev;
  // The control: without the key the search plans every joint of the device.
  {
    SearchChainBringUp whole;
    ASSERT_EQ(whole.Configure(cfg, "", "catching_search_chain_absent"), kSuccess);
    ASSERT_FALSE(whole.ctrl.IsSimOnlyDisabled());
    ASSERT_NE(whole.ctrl.GetGridCatchSearchForTesting(), nullptr);
    const int n = static_cast<int>(whole.arm_joints.size());
    ASSERT_GT(n, 1);
    EXPECT_EQ(whole.ctrl.GetGridCatchSearchForTesting()->Joints(), rtc::catching::FullJointSet(n));
    ASSERT_EQ(whole.ctrl.on_cleanup(prev), kSuccess);
  }
  SearchChainBringUp chain;
  ASSERT_EQ(chain.Configure(cfg, kChainName, "catching_search_chain"), kSuccess);
  ASSERT_FALSE(chain.ctrl.IsSimOnlyDisabled());
  EXPECT_EQ(chain.ctrl.GetPlannerParams().search_sub_model, kChainName);
  const int n_dev = static_cast<int>(chain.arm_joints.size());
  // The search: the chain's joints, one fewer than the device's.
  ASSERT_NE(chain.ctrl.GetGridCatchSearchForTesting(), nullptr);
  const rtc::catching::JointSet joints = chain.ctrl.GetGridCatchSearchForTesting()->Joints();
  EXPECT_EQ(joints, chain.ChainJoints());
  EXPECT_EQ(rtc::catching::JointSetSize(joints), n_dev - 1);
  // The segment planner: the whole device, as without the key.
  ASSERT_EQ(chain.ctrl.GetSegmentMode(), rtc::catching::CatchingSegmentMode::kMpc)
      << "precondition — the shipped law";
  ASSERT_NE(chain.ctrl.GetMpcSegmentPlannerForTesting(), nullptr);
  EXPECT_EQ(chain.ctrl.GetMpcSegmentPlannerForTesting()->Nv(), n_dev);
  // ... and the pair runs through the lifecycle.
  ASSERT_EQ(chain.ctrl.on_activate(prev), kSuccess);
  ASSERT_NE(chain.ctrl.GetPlannerThread(), nullptr);
  EXPECT_TRUE(chain.ctrl.GetPlannerThread()->Running());
  ASSERT_EQ(chain.ctrl.on_deactivate(prev), kSuccess);
  ASSERT_EQ(chain.ctrl.on_cleanup(prev), kSuccess);
}

// The nlp per-joint keys (`core.cost.r_tau`, …) are sized by the SEARCH model's joint count, so the
// model must precede the parse (else a chain-width core parks), on a first and a later configure.
TEST(CatchingSearchChainConfigure, TheNlpSearchsKeysAreSizedByTheChain) {
  const rtc_urdf_bridge::ModelConfig cfg = ModelWithSearchChain();
  const rclcpp_lifecycle::State prev;
  for (const char* segment : {"mpc", "mpc_docking"}) {
    SCOPED_TRACE(segment);
    const ConfigureLog log;
    SearchChainBringUp c;
    ASSERT_EQ(c.Configure(cfg, kChainName, std::string("catching_search_chain_nlp_") + segment,
                          ShippedWithSelection(kChainProfile, "nlp", segment, {})),
              kSuccess)
        << ConfigureLog::All();
    const int n_dev = static_cast<int>(c.arm_joints.size());
    const auto built_on_the_chain = [&](const char* when) {
      SCOPED_TRACE(when);
      EXPECT_FALSE(c.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
      ASSERT_EQ(c.ctrl.GetSearchMode(), rtc::catching::CatchingSearchMode::kNlp);
      ASSERT_NE(c.ctrl.GetNlpCatchSearchForTesting(), nullptr) << ConfigureLog::All();
      EXPECT_EQ(c.ctrl.GetNlpCatchSearchForTesting()->Joints(), c.ChainJoints());
      // The segment planner is of the whole device, whichever it is.
      if (std::string(segment) == "mpc") {
        ASSERT_NE(c.ctrl.GetMpcSegmentPlannerForTesting(), nullptr);
        EXPECT_EQ(c.ctrl.GetMpcSegmentPlannerForTesting()->Nv(), n_dev);
      } else {
        EXPECT_NE(c.ctrl.GetMpcDockingSegmentPlannerForTesting(), nullptr) << ConfigureLog::All();
      }
    };
    ASSERT_NO_FATAL_FAILURE(built_on_the_chain("the first configure"));
    ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
    ASSERT_EQ(c.ConfigureAgain(), kSuccess) << ConfigureLog::All();
    ASSERT_NO_FATAL_FAILURE(built_on_the_chain("a configure after a cleanup"));
    ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
  }
}

TEST(CatchingSearchChainConfigure, RefusesASearchModelThatIsNotADeclaredChain) {
  const rtc_urdf_bridge::ModelConfig cfg = ModelWithSearchChain();
  const ConfigureLog log;
  // A name the robot config does not declare.
  {
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(cfg, "no_such_chain", "catching_search_chain_undeclared"), kFailure);
    EXPECT_TRUE(ConfigureLog::Said("urdf.sub_models has no 'no_such_chain'"))
        << ConfigureLog::All();
  }
  // A TREE model: the segments may be planned on one (the whole device), a
  // search may not — its base, end-effector and catch frame are a chain's.
  {
    ASSERT_FALSE(cfg.tree_models.empty()) << "precondition — the profile declares a tree model";
    const std::string tree = cfg.tree_models.front().name;
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(cfg, tree, "catching_search_chain_tree"), kFailure);
    EXPECT_TRUE(ConfigureLog::Said("urdf.sub_models has no '" + tree + "'")) << ConfigureLog::All();
  }
}

TEST(CatchingSearchChainConfigure, RefusesAChainThatDoesNotEndOnTheCatchFramesParent) {
  // The chain ends on the flange; the frame (fixed to the palm past it) is still in the reduced
  // model, so lookup alone would pass.
  const rtc_urdf_bridge::ModelConfig cfg = ModelWithSearchChain("tool0");
  const ConfigureLog log;
  SearchChainBringUp c;
  EXPECT_EQ(c.Configure(cfg, kChainName, "catching_search_chain_short"), kFailure);
  EXPECT_TRUE(ConfigureLog::Said("tip_link ('tool0')")) << ConfigureLog::All();
}

// ── `planner.groups` on the arm device (#641) ───────────────────────────────
// No shipped profile declares groups; these add them to ur5e_p1b and judge the configure (name
// resolution, mirror, refusals), not the weights' effect.

// The shipped profile's tree with `groups` under `planner`.
YAML::Node ShippedWithGroups(const YAML::Node& groups) {
  YAML::Node yaml = ShippedWithPlanner(kChainProfile, /*planner=*/true, /*oracle=*/false);
  yaml["catching"]["planner"]["groups"] = groups;
  return yaml;
}

TEST(CatchingJointGroupsConfigure, GroupsResolveOnTheDeviceAndAreMirroredAcrossAReconfigure) {
  const rtc_urdf_bridge::ModelConfig cfg = ShippedModelConfig(kChainProfile);
  const rclcpp_lifecycle::State prev;
  // The control: no declaration, no group and no mirror.
  {
    SearchChainBringUp none;
    ASSERT_EQ(none.Configure(cfg, "", "catching_groups_absent"), kSuccess);
    EXPECT_EQ(none.ctrl.GetJointGroups().n_groups, 0);
    EXPECT_FALSE(none.node->has_parameter("planner.groups.names"));
    ASSERT_EQ(none.ctrl.on_cleanup(prev), kSuccess);
  }
  // Written out of device order on purpose: the map is by name.
  const YAML::Node groups = YAML::Load(
      "[{name: wrist, joints: [wrist_3_joint, wrist_1_joint, wrist_2_joint]},"
      " {name: base, joints: [elbow_joint, shoulder_pan_joint, shoulder_lift_joint]}]");
  // Each group's keys of the mpc segment planner, by name.
  YAML::Node yaml = ShippedWithGroups(groups);
  yaml["catching"]["planner"]["segment"]["mpc"]["groups"] =
      YAML::Load("{wrist: {w_vel: 0.2, blocks: {pre: 2}}, base: {w_rest: 1.5}}");
  SearchChainBringUp c;
  const ConfigureLog log;
  ASSERT_EQ(c.Configure(cfg, "", "catching_groups", yaml), kSuccess) << ConfigureLog::All();
  const auto resolved = [&c](const char* when) {
    SCOPED_TRACE(when);
    EXPECT_FALSE(c.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
    const rtc::catching::JointGroups& g = c.ctrl.GetJointGroups();
    ASSERT_EQ(g.n_groups, 2);
    ASSERT_EQ(c.arm_joints.size(), 6U);
    for (std::size_t d = 0; d < c.arm_joints.size(); ++d) {
      const bool wrist = c.arm_joints[d].rfind("wrist_", 0) == 0;
      EXPECT_EQ(g.GroupOf(static_cast<int>(d)), wrist ? 0 : 1) << c.arm_joints[d];
    }
    EXPECT_EQ(c.node->get_parameter("planner.groups.names").as_string_array(),
              (std::vector<std::string>{"wrist", "base"}));
    EXPECT_EQ(
        c.node->get_parameter("planner.groups.base.joints").as_string_array(),
        (std::vector<std::string>{"elbow_joint", "shoulder_pan_joint", "shoulder_lift_joint"}));
    EXPECT_EQ(c.node->get_parameter("planner.segment.mpc.groups.wrist.w_vel").as_double(), 0.2);
    EXPECT_EQ(c.node->get_parameter("planner.segment.mpc.groups.wrist.blocks.pre").as_int(), 2);
    EXPECT_EQ(c.node->get_parameter("planner.segment.mpc.groups.base.w_rest").as_double(), 1.5);
    EXPECT_EQ(c.node->get_parameter("planner.segment.mpc.groups.base.w_vel").as_double(), 0.0);
    // The planner's cores: each model joint its group's weights.
    const rtc::catching::MpcSegmentPlanner* mpc = c.ctrl.GetMpcSegmentPlannerForTesting();
    ASSERT_NE(mpc, nullptr) << ConfigureLog::All();
    const rtc::catching::MpcSegmentCoreParams& cp = mpc->ApproachCoreParams(1);
    ASSERT_EQ(cp.w_rest.size(), mpc->Nv());
    for (int m = 0; m < mpc->Nv(); ++m) {
      const bool wrist = mpc->GroupOfModel(m) == 0;
      EXPECT_EQ(cp.w_vel[m], wrist ? 0.2 : 0.0) << m;
      EXPECT_EQ(cp.w_rest[m], wrist ? 0.0 : 1.5) << m;
    }
    EXPECT_TRUE(mpc->ApproachCore(1).RestTermActive());
  };
  ASSERT_NO_FATAL_FAILURE(resolved("the first configure"));
  ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
  ASSERT_EQ(c.ConfigureAgain(), kSuccess) << ConfigureLog::All();
  ASSERT_NO_FATAL_FAILURE(resolved("a configure after a cleanup"));
  ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
}

TEST(CatchingJointGroupsConfigure, RefusesAJointOfNoGroupAndOneTheDeviceLacks) {
  const rtc_urdf_bridge::ModelConfig cfg = ShippedModelConfig(kChainProfile);

  struct Case {
    const char* groups;
    const char* says;
  };

  for (const Case& k : {
           Case{"[{name: a, joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint]},"
                " {name: b, joints: [wrist_1_joint, wrist_2_joint, wrist_9_joint]}]",
                "planner.groups: 'planner.groups[1].joints' names 'wrist_9_joint', which is not "
                "a joint of the arm device"},
           Case{"[{name: a, joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint]},"
                " {name: b, joints: [wrist_1_joint, wrist_2_joint]}]",
                "planner.groups: 'planner.groups' leaves joint 'wrist_3_joint' in no group"},
       }) {
    SCOPED_TRACE(k.groups);
    const ConfigureLog log;
    SearchChainBringUp c;
    EXPECT_EQ(
        c.Configure(cfg, "", "catching_groups_refused", ShippedWithGroups(YAML::Load(k.groups))),
        kFailure);
    EXPECT_TRUE(ConfigureLog::Said(k.says)) << ConfigureLog::All();
  }
}

// The angular-momentum term reads every segment-model joint, so a joint the search plan leaves out
// (shoulder_pan_joint) needs its group's rest weight.
TEST(CatchingJointGroupsConfigure, TheAngularTermNeedsARestWeightOnAGroupAPlanLeavesOut) {
  const rtc_urdf_bridge::ModelConfig chain_cfg = ModelWithSearchChain();
  const YAML::Node groups = YAML::Load(
      "[{name: base, joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint]},"
      " {name: wrist, joints: [wrist_1_joint, wrist_2_joint, wrist_3_joint]}]");
  const auto profile = [&groups](bool with_groups, double w_rest_base) {
    YAML::Node yaml =
        with_groups ? ShippedWithGroups(groups) : ShippedWithPlanner(kChainProfile, true, false);
    YAML::Node mpc = yaml["catching"]["planner"]["segment"]["mpc"];
    mpc["cost"]["angular_momentum"] = YAML::Load("{w_pre: 0.01, w_post: 1.0, scale: 10.0}");
    if (with_groups && w_rest_base > 0.0) {
      mpc["groups"]["base"]["w_rest"] = w_rest_base;
    }
    return yaml;
  };
  const rclcpp_lifecycle::State prev;
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(chain_cfg, kChainName, "catching_d9_unheld", profile(true, 0.0)),
              kFailure);
    EXPECT_TRUE(ConfigureLog::Said("leaves out joints of group 'base' with no rest weight"))
        << ConfigureLog::All();
  }
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(chain_cfg, kChainName, "catching_d9_no_groups", profile(false, 0.0)),
              kFailure);
    EXPECT_TRUE(ConfigureLog::Said("leaves out joints of the arm (no planner.groups)"))
        << ConfigureLog::All();
  }
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    ASSERT_EQ(c.Configure(chain_cfg, kChainName, "catching_d9_held", profile(true, 1.0)), kSuccess)
        << ConfigureLog::All();
    const rtc::catching::MpcSegmentPlanner* mpc = c.ctrl.GetMpcSegmentPlannerForTesting();
    ASSERT_NE(mpc, nullptr) << ConfigureLog::All();
    EXPECT_TRUE(mpc->ApproachCore(1).AngularMomentumTermActive());
    EXPECT_TRUE(mpc->ApproachCore(1).RestTermActive());
    EXPECT_EQ(c.node->get_parameter("planner.segment.mpc.cost.angular_momentum.w_post").as_double(),
              1.0);
    ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
  }
  // The control: one model for both — a plan holds every joint.
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(ShippedModelConfig(kChainProfile), "", "catching_d9_whole",
                          profile(false, 0.0)),
              kSuccess)
        << ConfigureLog::All();
  }
}

// Same for the docking planner, per node range: stop nodes need the left-out group's stop rest; the
// pre-catch half has w_q_nom (shipped 0.1).
TEST(CatchingJointGroupsConfigure, TheDockingAngularTermNeedsTheStopRestOfAGroupAPlanLeavesOut) {
  const rtc_urdf_bridge::ModelConfig chain_cfg = ModelWithSearchChain();
  const auto profile = [](double w_rest_stop) {
    YAML::Node yaml = ShippedWithSelection(kChainProfile, "nlp", "mpc_docking", {});
    yaml["catching"]["planner"]["groups"] = YAML::Load(
        "[{name: base, joints: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint]},"
        " {name: wrist, joints: [wrist_1_joint, wrist_2_joint, wrist_3_joint]}]");
    YAML::Node dock = yaml["catching"]["planner"]["segment"]["mpc_docking"];
    dock["core"]["cost"]["angular_momentum"] = YAML::Load("{w_pre: 0.01, w_post: 1.0, scale: 10}");
    if (w_rest_stop > 0.0) {
      dock["groups"]["base"]["w_rest_stop"] = w_rest_stop;
    }
    return yaml;
  };
  const rclcpp_lifecycle::State prev;
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    EXPECT_EQ(c.Configure(chain_cfg, kChainName, "catching_d9_docking_unheld", profile(0.0)),
              kFailure);
    EXPECT_TRUE(
        ConfigureLog::Said("the angular-momentum term on the stop nodes reads joints a "
                           "plan of the search model leaves out (group 'base')"))
        << ConfigureLog::All();
  }
  {
    const ConfigureLog log;
    SearchChainBringUp c;
    ASSERT_EQ(c.Configure(chain_cfg, kChainName, "catching_d9_docking_held", profile(1.0)),
              kSuccess)
        << ConfigureLog::All();
    EXPECT_FALSE(c.ctrl.IsSimOnlyDisabled()) << ConfigureLog::All();
    const rtc::catching::MpcDockingSegmentPlanner* dock =
        c.ctrl.GetMpcDockingSegmentPlannerForTesting();
    ASSERT_NE(dock, nullptr) << ConfigureLog::All();
    EXPECT_TRUE(dock->CoreFor(1).AngularMomentumTermActive());
    EXPECT_TRUE(dock->CoreFor(1).StopRestTermActive());
    EXPECT_EQ(
        c.node->get_parameter("planner.segment.mpc_docking.groups.base.w_rest_stop").as_double(),
        1.0);
    ASSERT_EQ(c.ctrl.on_cleanup(prev), kSuccess);
  }
}

// ── The minimum E-STOP/fault contract (E-8) ─────────────────────────────────
// Four parts, tested separately because they fail separately: (a) WHO writes, (b) WHEN, (c) what a
// clear does NOT do, (d) two latches stay independent.

TEST(DemoCatchingEstop, HooksOnlyRequestAndTheTickIsTheWriter) {
  // Called off the tick as CM does; nothing may change until a tick runs.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeState(0.0));
  const std::uint64_t resets_before = ctrl.GetRtResetCount();

  ctrl.TriggerEstop();
  ctrl.ClearEstop();
  ctrl.ResetFault();
  EXPECT_EQ(ctrl.GetRtResetCount(), resets_before)
      << "a hook performed a reset instead of requesting one";

  (void)ctrl.Compute(MakeState(0.1));
  EXPECT_GT(ctrl.GetRtResetCount(), resets_before) << "the tick never serviced the request";
}

TEST(DemoCatchingEstop, IsEstoppedTracksTheRequestWithoutATick) {
  // CM polls off the RT thread: this observes the REQUEST, not the tick.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  EXPECT_FALSE(ctrl.IsEstopped());
  ctrl.TriggerEstop();
  EXPECT_TRUE(ctrl.IsEstopped());
  ctrl.ClearEstop();
  EXPECT_FALSE(ctrl.IsEstopped());
}

TEST(DemoCatchingEstop, ReactivationCommandsTheNewPoseNotTheOldOne) {
  // Reactivation after something else moved the arm must command where it IS: the hold latch
  // outlives the deactivation, so the reset is keyed to the activation generation.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);

  const ControllerState first_pose = MakeState(0.0);
  const ControllerOutput first = ctrl.Compute(first_pose);
  ASSERT_EQ(first.devices[0].num_channels, kArmDof);

  // on_activate is the real path: it bumps the activation generation the tick reads.
  const rclcpp_lifecycle::State prev;
  ASSERT_EQ(ctrl.on_activate(prev), kSuccess);

  const ControllerState moved = MakeState(0.75);
  const ControllerOutput after = ctrl.Compute(moved);
  ASSERT_EQ(after.devices[0].num_channels, kArmDof);
  ExpectJointsEq(after.devices[0].commands, moved.devices[0].positions, kArmDof,
                 "arm joint was commanded to the PREVIOUS activation's pose");
}

TEST(DemoCatchingEstop, EstopCycleReseedsTheHoldFromTheMeasuredPose) {
  // An E-STOP is not an activation: the epoch carries the reset.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeState(0.0));

  ctrl.TriggerEstop();
  (void)ctrl.Compute(MakeState(0.2));  // the tick that services the trigger
  ctrl.ClearEstop();

  const ControllerState recovered = MakeState(0.9);
  const ControllerOutput out = ctrl.Compute(recovered);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  ExpectJointsEq(out.devices[0].commands, recovered.devices[0].positions, kArmDof,
                 "arm joint carried a pre-E-STOP command across the stop");
}

TEST(DemoCatchingEstop, ATriggerAndClearBetweenTwoTicksStillReseeds) {
  // Why the request is an EPOCH, not a flag: raised and cleared within one tick, a flag reads false
  // and q_c crosses the stop.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeState(0.0));
  const std::uint64_t resets_before = ctrl.GetRtResetCount();

  ctrl.TriggerEstop();
  ctrl.ClearEstop();
  EXPECT_FALSE(ctrl.IsEstopped()) << "precondition: the flag is back to false";

  const ControllerState after_pose = MakeState(0.4);
  const ControllerOutput out = ctrl.Compute(after_pose);
  EXPECT_GT(ctrl.GetRtResetCount(), resets_before);
  ExpectJointsEq(out.devices[0].commands, after_pose.devices[0].positions, kArmDof,
                 "joint mismatch");
}

TEST(DemoCatchingEstop, AQueuedHandStepDoesNotSurviveAnEstop) {
  // An E-STOP does not bump the activation generation, so without DiscardPendingTargets a step
  // queued before the stop lands after it.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeState(0.0));

  const std::array<double, kHandDof> step{0.3, 0.3, 0.3, 0.3};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, step);
  ctrl.TriggerEstop();

  const ControllerState state = MakeState(0.0);
  const ControllerOutput out = ctrl.Compute(state);
  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  ExpectJointsEq(out.devices[1].commands, state.devices[1].positions, kHandDof,
                 "hand joint took a step queued before the E-STOP");
}

TEST(DemoCatchingEstop, AStepIssuedDuringAStopNeverReachesTheHand) {
  // CM substitutes its hold while the global latch is up, so this is unobservable on an actuator;
  // it asserts the layer this controller owns (a mid-stop step must not arrive late).
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeState(0.0));

  ctrl.TriggerEstop();
  (void)ctrl.Compute(MakeState(0.0));  // services the trigger

  // Now a step arrives while the stop is up, on a tick that performs no reset.
  const std::array<double, kHandDof> step{0.4, 0.4, 0.4, 0.4};
  ctrl.SetDeviceTarget(kCatchingHandDeviceIdx, step);
  const ControllerState held = MakeState(0.0);
  const ControllerOutput during = ctrl.Compute(held);
  ASSERT_EQ(during.devices[1].num_channels, kHandDof);
  ExpectJointsEq(during.devices[1].commands, held.devices[1].positions, kHandDof,
                 "hand joint moved on a stopped tick");

  // And it does not arrive after the clear either: the stop discarded it.
  ctrl.ClearEstop();
  const ControllerState after = MakeState(0.0);
  const ControllerOutput out = ctrl.Compute(after);
  ExpectJointsEq(out.devices[1].commands, after.devices[1].positions, kHandDof,
                 "hand joint took a step issued during the stop, one clear later");
}

TEST(DemoCatchingEstop, ResetFaultDoesNotClearTheEstopAndNoFaultIsLatchedByDefault) {
  // A fault reset must not lower the global stop. (A latched fault surviving ClearEstop needs a
  // fault source; the only one is the QP failure streak.)
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  EXPECT_FALSE(ctrl.HasLatchedFault());

  ctrl.TriggerEstop();
  ctrl.ResetFault();
  (void)ctrl.Compute(MakeState(0.0));
  EXPECT_TRUE(ctrl.IsEstopped()) << "a fault reset lowered the global E-STOP";
  EXPECT_FALSE(ctrl.HasLatchedFault());
}

TEST(DemoCatchingEstop, ConcurrentHooksNeverResetOutsideATick) {
  // CM calls hooks from executor threads. Invariant: RESETS <= TICKS (at most one per tick), so an
  // excess means a hook did the reset itself — invisible to a single-threaded test. TSAN judges the
  // accesses.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);

  std::atomic<bool> stop{false};
  std::thread trigger([&] {
    while (!stop.load(std::memory_order_relaxed)) {
      ctrl.TriggerEstop();
      ctrl.ClearEstop();
    }
  });
  std::thread faults([&] {
    while (!stop.load(std::memory_order_relaxed)) {
      ctrl.ResetFault();
      static_cast<void>(ctrl.HasLatchedFault());
      static_cast<void>(ctrl.IsEstopped());
    }
  });

  constexpr int kTicks = 2000;
  for (int i = 0; i < kTicks; ++i) {
    static_cast<void>(ctrl.Compute(MakeState(0.001 * static_cast<double>(i))));
  }
  stop.store(true, std::memory_order_relaxed);
  trigger.join();
  faults.join();

  EXPECT_LE(ctrl.GetRtResetCount(), static_cast<std::uint64_t>(kTicks))
      << "more resets than ticks — something other than the tick performed one";

  // Still coherent afterwards.
  ctrl.ClearEstop();
  const ControllerState settled = MakeState(0.5);
  const ControllerOutput out = ctrl.Compute(settled);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  ExpectJointsEq(out.devices[0].commands, settled.devices[0].positions, kArmDof, "joint mismatch");
}

TEST(DemoCatchingSupervisor, StaysIdleWhileTheProfileIsNotArmable) {
  // BringUp never runs on_configure, so the profile is never cleared.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  for (int i = 0; i < 10; ++i) {
    (void)ctrl.Compute(MakeState(0.01 * static_cast<double>(i)));
  }
  EXPECT_EQ(ctrl.GetMode(), rtc::catching::Mode::kIdle);
  EXPECT_EQ(ctrl.GetLastReason(), rtc::catching::Reason::kParamsTbd);
}

// ── Per-tick record (PROC-7) ────────────────────────────────────────────────
// Every tick publishes a body, including ones that do nothing, and an uncomputed block is CLEARED:
// each test fills a block, then drives a tick that does not. The identity fields separate "this
// tick's body" from a skipped or republished one.

/// A state whose iteration and session time move, so a record that belonged to
/// a different tick is visible rather than plausible.
ControllerState MakeStateAt(std::uint64_t tick, double bias = 0.0) {
  ControllerState state = MakeState(bias);
  state.iteration = tick;
  state.t_relative_s = static_cast<double>(tick) * state.dt;
  return state;
}

TEST(DemoCatchingRecord, EveryTickPublishesItsOwnBody) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  for (std::uint64_t tick = 1; tick <= 20; ++tick) {
    const ControllerState state = MakeStateAt(tick, 0.001 * static_cast<double>(tick));
    (void)ctrl.Compute(state);
    const auto rec = ctrl.GetLastTickRecord();
    ASSERT_EQ(rec.tick, tick) << "the record is not from this tick";
    EXPECT_DOUBLE_EQ(rec.t_relative_s, state.t_relative_s);
    EXPECT_EQ(rec.mode, static_cast<std::uint8_t>(ctrl.GetMode()));
    EXPECT_EQ(rec.reason, static_cast<std::uint8_t>(ctrl.GetLastReason()));
  }
}

TEST(DemoCatchingRecord, EstopTickPublishesThisTicksBody) {
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeStateAt(1));
  ASSERT_FALSE(ctrl.GetLastTickRecord().estop_active) << "precondition: not stopped";

  ctrl.TriggerEstop();
  (void)ctrl.Compute(MakeStateAt(2));
  const auto rec = ctrl.GetLastTickRecord();
  EXPECT_EQ(rec.tick, 2U) << "the stop tick did not publish a body of its own";
  EXPECT_TRUE(rec.estop_active);
  EXPECT_EQ(rec.reason, static_cast<std::uint8_t>(rtc::catching::Reason::kEstop));
  EXPECT_FALSE(rec.armed) << "the tick must lower the arm latch on a stop";
}

TEST(DemoCatchingRecord, AStaleInputTickPublishesThisTicksBody) {
  // No vision has ever arrived, which is the shape every bring-up starts in
  // and the one a reader is most likely to mistake for "the publisher is
  // late". The row has to say the snapshot is stale AND be this tick's.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeStateAt(7));
  const auto rec = ctrl.GetLastTickRecord();
  EXPECT_EQ(rec.tick, 7U);
  EXPECT_TRUE(rec.input_stale);
  EXPECT_FALSE(rec.input_valid);
  EXPECT_EQ(rec.input_n, 0);
  EXPECT_EQ(rec.input_generation, 0U);
}

TEST(DemoCatchingRecord, ANoPlanTickCarriesAnEmptyPlanBlock) {
  // No planner, no oracle: the plan block is empty on every tick.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  for (std::uint64_t tick = 1; tick <= 5; ++tick) {
    (void)ctrl.Compute(MakeStateAt(tick));
    const auto rec = ctrl.GetLastTickRecord();
    ASSERT_FALSE(rec.plan_valid);
    EXPECT_DOUBLE_EQ(rec.plan_p_c[0], 0.0);
    EXPECT_DOUBLE_EQ(rec.plan_gamma_f, 0.0);
    EXPECT_EQ(rec.plan_id, 0U);
  }
}

TEST(DemoCatchingRecord, AHoldingTickStillCarriesTheArmCommandAndTheMeasurement) {
  // A hold IS a command: an empty q_cmd would look like no command.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const ControllerState state = MakeStateAt(3, 0.25);
  (void)ctrl.Compute(state);
  const auto rec = ctrl.GetLastTickRecord();
  ASSERT_EQ(rec.num_arm_joints, kArmDof);
  for (int i = 0; i < kArmDof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    EXPECT_DOUBLE_EQ(rec.q_meas[u], state.devices[0].positions[u]);
  }
}

TEST(DemoCatchingRecord, AHoldingTicksCommandColumnIsTheCommandThatWentOut) {
  // `q_cmd` must equal the output on holding ticks too (it was written 0.0, faking a multi-radian
  // tracking error offline).
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  const ControllerState state = MakeStateAt(3, 0.25);
  const ControllerOutput out = ctrl.Compute(state);
  const auto rec = ctrl.GetLastTickRecord();
  ASSERT_EQ(rec.num_arm_joints, kArmDof);
  ASSERT_GE(out.devices[0].num_channels, kArmDof) << "precondition: the arm was commanded";
  for (int i = 0; i < kArmDof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    EXPECT_DOUBLE_EQ(rec.q_cmd[u], out.devices[0].commands[u])
        << "joint " << i << ": the record and the wire disagree about the command";
    EXPECT_NE(rec.q_cmd[u], 0.0) << "joint " << i << " still reports the old 0.0 placeholder";
  }
}

TEST(DemoCatchingRecord, ATickWithNoCommandOnTheWireReportsNaNRatherThanZero) {
  // Silenced output (no hold latch yet): NaN, since 0.0 could be averaged.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  ControllerState state = MakeStateAt(1);
  // An unreadable arm keeps the latch unset.
  state.devices[0].valid = false;
  const ControllerOutput out = ctrl.Compute(state);
  ASSERT_EQ(out.devices[0].num_channels, 0) << "precondition: the arm output is silenced";
  const auto rec = ctrl.GetLastTickRecord();
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_TRUE(std::isnan(rec.q_cmd[static_cast<std::size_t>(i)]))
        << "joint " << i << " reported a command on a tick that sent none";
  }
}

TEST(DemoCatchingRecord, AVisionLaneThatNeverReceivedReportsTheNeverSentinel) {
  // `traj_recv_ns` is 0 before the first prediction, so an age against it is the steady clock's
  // origin distance: report -1 ("never"), as the fingertip lane does.
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeStateAt(5));
  const auto rec = ctrl.GetLastTickRecord();
  ASSERT_FALSE(rec.input_valid) << "precondition: no prediction has arrived";
  EXPECT_LT(rec.input_age_s, 0.0) << "an unreceived lane reported an age of " << rec.input_age_s
                                  << " s instead of the sentinel";
}

TEST(DemoCatchingRecord, TheLawBlocksStayEmptyWhileTheLawIsNotWired) {
  // This binding runs with no URDF, so CLIK never configures. The record must
  // say so rather than publish a zeroed solve that reads as "status 0".
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  (void)ctrl.Compute(MakeStateAt(1));
  const auto rec = ctrl.GetLastTickRecord();
  EXPECT_FALSE(rec.law_enabled);
  EXPECT_FALSE(rec.clik_ran);
  EXPECT_FALSE(rec.ref_valid);
  EXPECT_EQ(rec.clik_status, -1) << "-1 is 'not solved'; 0 is ProxQP's SOLVED";
  EXPECT_DOUBLE_EQ(rec.track_err_rad, 0.0);
}

TEST(DemoCatchingRecord, AFingertipLaneThatNeverReportedIsNeverReadAsFresh) {
  // `tip_age_s < 0` means never received, but POD zero-init reads "just arrived", and the arrays
  // are sized from SENSOR NAMES while the fill is bounded by `num_inference_groups` (0 in shipped
  // sim).
  DemoCatchingController ctrl{""};
  BringUp(ctrl);
  ControllerState state = MakeStateAt(1);
  ASSERT_EQ(state.devices[kCatchingHandDeviceIdx].num_inference_groups, 0)
      << "precondition: this fixture's hand reports no inference groups";
  (void)ctrl.Compute(state);
  const auto rec = ctrl.GetLastTickRecord();
  for (std::size_t i = 0; i < integrated_bringup::CatchingDiagLogPod::kMaxTips; ++i) {
    EXPECT_LT(rec.tip_age_s[i], 0.0) << "slot " << i << " reads as just-received";
  }
}

TEST_F(CatchingVisionTest, ReActivationForgetsThePreviousActivationsIngressDiagnostics) {
  // `traj_input_.Reset()` does not touch the BOX the publish thread reads; without a re-Store the
  // previous activation's jump stays published.
  BringUpWithVision();
  PublishPrediction(/*sequence=*/1);
  Spin();
  ASSERT_EQ(ctrl_.GetIngressSnapshot().accept_count, 1U);
  ASSERT_EQ(ctrl_.GetIngressSnapshot().diag.accepted_sequence, 1U);

  ASSERT_EQ(ctrl_.on_deactivate(prev_), kSuccess);
  ASSERT_EQ(ctrl_.on_activate(prev_), kSuccess);

  const auto after = ctrl_.GetIngressSnapshot();
  EXPECT_EQ(after.diag.accepted_sequence, 0U)
      << "the previous activation's accepted sequence is still on the wire";
  EXPECT_LT(after.diag.jump_m, 0.0) << "a jump from the previous activation is still published";
  // Cumulative counters are NOT reset, by contract (lifetime totals, like CSV drop counts).
  EXPECT_EQ(after.accept_count, 1U) << "the lifetime accept counter was reset";
}

TEST_F(CatchingVisionTest, AnAcceptedPredictionShowsUpInThisTicksInputBlock) {
  BringUpWithVision();
  (void)ctrl_.Compute(MakeStateAt(1));
  PublishPrediction(/*sequence=*/11, /*generation=*/77);
  Spin();
  ASSERT_EQ(ctrl_.GetTrajInput().AcceptCount(), 1U);

  (void)ctrl_.Compute(MakeStateAt(2, 0.01));
  const auto rec = ctrl_.GetLastTickRecord();
  EXPECT_EQ(rec.tick, 2U);
  EXPECT_TRUE(rec.input_valid);
  EXPECT_FALSE(rec.input_stale);
  EXPECT_TRUE(rec.input_new);
  EXPECT_EQ(rec.input_generation, 77U);
  EXPECT_EQ(rec.input_snapshot_sequence, 11U);
  EXPECT_EQ(rec.input_n, 8);
  // The horizon the message actually carries, not the configured minimum: a
  // publisher one sample short has to look different from one that is not.
  EXPECT_GT(rec.input_horizon_s, 0.0);
  EXPECT_GE(rec.input_age_s, 0.0);
}

TEST_F(CatchingVisionTest, TheIngressCountersReachThePublishSideWhetherOrNotAMessageIsAccepted) {
  // Refused and silent lanes look the same to RT, so these counters (own SeqLock, subscription
  // thread) are the only way to tell them apart.
  BringUpWithVision();
  ASSERT_EQ(ctrl_.GetIngressSnapshot().accept_count, 0U);

  // Wrong frame: judged, refused; the counter moves though nothing is stored.
  integrated_bringup::testing::CloudSpec spec;
  spec.n = 8;
  spec.sequence = 1;
  spec.frame_id = "not_the_configured_frame";
  PublishStamped(spec);
  SpinUntilRejected(integrated_bringup::CloudReject::kFrameId);
  const auto refused = ctrl_.GetIngressSnapshot();
  EXPECT_EQ(refused.accept_count, 0U);
  EXPECT_EQ(refused.rejects[static_cast<std::size_t>(integrated_bringup::CloudReject::kFrameId)],
            1U)
      << "a refused message left no trace on the publish side";

  PublishPrediction(/*sequence=*/2);
  Spin();
  const auto accepted = ctrl_.GetIngressSnapshot();
  EXPECT_EQ(accepted.accept_count, 1U);
  EXPECT_EQ(accepted.diag.accepted_sequence, 2U);
}

TEST_F(CatchingVisionTest, AnEmptyCloudIsCountedAsNoTrackAndWarnsNobody) {
  using integrated_bringup::CloudReject;
  BringUpWithVision();

  // The warning is throttled per call site and an earlier test may have fired it: wait the window
  // out, or "no line" would pass with the warning still there.
  std::this_thread::sleep_for(
      std::chrono::milliseconds(::integrated_bringup::logging::kThrottleSlowMs + 100));
  const ConfigureLog sink{RCUTILS_LOG_SEVERITY_WARN};

  integrated_bringup::testing::CloudSpec idle;
  idle.n = 0;
  PublishStamped(idle);
  ASSERT_EQ(SpinUntilRejected(CloudReject::kNoTrack), 1U) << "the empty cloud was not counted";

  const auto counted = ctrl_.GetIngressSnapshot();
  EXPECT_EQ(counted.accept_count, 0U);
  EXPECT_EQ(counted.rejects[static_cast<std::size_t>(CloudReject::kShape)], 0U);
  EXPECT_TRUE(ConfigureLog::Containing("vision message refused").empty())
      << ConfigureLog::Containing("vision message refused").front();

  // Positive control, same call site: a DEFECT warns, so the throttle was open.
  integrated_bringup::testing::CloudSpec wrong;
  wrong.n = 8;
  wrong.frame_id = "not_the_configured_frame";
  PublishStamped(wrong);
  ASSERT_EQ(SpinUntilRejected(CloudReject::kFrameId), 1U);
  EXPECT_EQ(ConfigureLog::Containing("vision message refused (frame_id)").size(), 1U);
}

// ── catching_diag.csv ───────────────────────────────────────────────────────
// LoadConfig leaves log handles unbound, where a row assertion passes with the push deleted (#424):
// bind the channel through the SHARED registration helper (testing its `catching_diag_enabled`
// gate) and read the file.

struct CatchingDiagChannel {
  rtc::LogHandle<integrated_bringup::CatchingDiagLogPod> handle;
  std::filesystem::path path;
};

struct CatchingLogEntry {
  std::string msg_type;
  std::string instance;
};

CatchingDiagChannel BindCatchingDiagChannel(rtc::ControllerLogSet& log_set,
                                            const std::vector<std::string>& arm_joints,
                                            const std::vector<std::string>& tips) {
  const std::vector<CatchingLogEntry> entries{
      {std::string(integrated_bringup::kCatchingDiagLogMsgType),
       std::string(integrated_bringup::kCatchingDiagLogInstance)}};
  integrated_bringup::LogRegistrationContext ctx{
      .logger = rclcpp::get_logger("catching_diag_test"),
      .log_set = log_set,
      .catching_diag_enabled = true,
      .catching_diag_arm_joint_names = arm_joints,
      .catching_diag_tip_names = tips,
  };
  auto reg = integrated_bringup::RegisterControllerLogs(entries, ctx);
  EXPECT_EQ(reg.status, integrated_bringup::LogRegistrationStatus::kSuccess);
  CatchingDiagChannel out;
  out.handle = std::move(reg.handles.catching_diag);
  for (const auto& ch : log_set.Channels()) {
    if (ch.first == integrated_bringup::kCatchingDiagLogInstance) {
      out.path = ch.second;
    }
  }
  return out;
}

const std::vector<std::string> kArmJointNames{"a0", "a1", "a2", "a3", "a4", "a5"};
const std::vector<std::string> kTipNames{"thumb", "index"};

/// A brought-up controller writing its diag channel to a real file in a scoped session dir.
struct DiagRig {
  explicit DiagRig(const char* set_name) : log_set{set_name} {
    auto ch = BindCatchingDiagChannel(log_set, kArmJointNames, kTipNames);
    bound = static_cast<bool>(ch.handle);
    path = ch.path;
    BringUp(ctrl);
    ctrl.SetCatchingDiagLogHandleForTesting(std::move(ch.handle));
  }

  auto Drain() {
    log_set.DrainAll();
    return integrated_bringup::testfx::ReadCsv(path);
  }

  rtc::testing::ScopedSessionDir session{"catching_diag"};
  rtc::ControllerLogSet log_set;
  std::filesystem::path path;
  bool bound{false};
  DemoCatchingController ctrl{""};
};

TEST(CatchingDiagLog, EveryTickIsARowAndTheHeaderMatchesTheRowWidth) {
  DiagRig rig("catching_diag_rows");
  ASSERT_TRUE(rig.bound) << "the catching_diag channel did not bind";

  constexpr int kTicks = 37;
  for (std::uint64_t tick = 1; tick <= kTicks; ++tick) {
    (void)rig.ctrl.Compute(MakeStateAt(tick, 0.001 * static_cast<double>(tick)));
  }
  const auto csv = rig.Drain();
  EXPECT_EQ(rig.log_set.TotalDropCount(), 0U) << "the ring overflowed; rows are missing";
  ASSERT_EQ(csv.rows.size(), static_cast<std::size_t>(kTicks))
      << "a tick did not produce a row (PROC-7)";
  for (std::size_t r = 0; r < csv.rows.size(); ++r) {
    ASSERT_EQ(csv.rows[r].size(), csv.header.size())
        << "row " << r << " does not line up with the header";
  }
  // The tick column makes a gap readable as a dropped row.
  for (std::size_t r = 0; r < csv.rows.size(); ++r) {
    EXPECT_DOUBLE_EQ(csv.At(r, "tick"), static_cast<double>(r + 1));
  }
}

TEST(CatchingDiagLog, TheHeaderNamesTheJointsAndTipsItsColumnsAreIn) {
  // A stored file must decode without the run's YAML (#234 P-14): arm width is per robot.
  DiagRig rig("catching_diag_names");
  ASSERT_TRUE(rig.bound);
  (void)rig.ctrl.Compute(MakeStateAt(1));
  const auto csv = rig.Drain();
  for (const auto& j : kArmJointNames) {
    EXPECT_TRUE(csv.Has("q_cmd_" + j)) << "no commanded column for " << j;
    EXPECT_TRUE(csv.Has("q_meas_" + j)) << "no measured column for " << j;
  }
  for (const auto& t : kTipNames) {
    EXPECT_TRUE(csv.Has("tip_force_" + t));
    EXPECT_TRUE(csv.Has("tip_age_s_" + t));
  }
  EXPECT_FALSE(csv.Has("q_cmd_a6")) << "a column exists for a joint the device does not have";
}

TEST(CatchingDiagLog, TheSegmentBlockIsWrittenAsNumbersAndIsZeroWhenTheLaneDidNotRun) {
  // `closed_form` never judges a segment, so the block is the fresh POD's. `segment_refusal` is a
  // std::uint8_t: uncast it streams a NUL byte, not "0".
  DiagRig rig("catching_diag_decel");
  ASSERT_TRUE(rig.bound);
  (void)rig.ctrl.Compute(MakeStateAt(1));
  const auto csv = rig.Drain();
  ASSERT_EQ(csv.rows.size(), 1U);
  for (const char* col : {"segment_judged", "segment_refusal", "segment_event", "segment_following",
                          "segment_seq", "segment_k0", "segment_held", "segment_p_d_x",
                          "segment_p_d_y", "segment_p_d_z", "segment_v_ff_x", "segment_v_ff_y",
                          "segment_v_ff_z", "segment_rho", "segment_dq_max", "segment_dqd_max"}) {
    ASSERT_TRUE(csv.Has(col)) << col;
    EXPECT_DOUBLE_EQ(csv.At(0, col), 0.0) << col;
  }
  EXPECT_EQ(csv.Text(0, "segment_refusal"), "0");
  EXPECT_EQ(csv.Text(0, "segment_event"), "0");
  ASSERT_TRUE(csv.Has("segment_gate_joint"));
  EXPECT_DOUBLE_EQ(csv.At(0, "segment_gate_joint"), -1.0) << "no gate was judged";
}

TEST(CatchingDiagLog, AStoppedTickIsARowLikeAnyOtherAndSaysSo) {
  DiagRig rig("catching_diag_estop");
  ASSERT_TRUE(rig.bound);
  (void)rig.ctrl.Compute(MakeStateAt(1));
  rig.ctrl.TriggerEstop();
  (void)rig.ctrl.Compute(MakeStateAt(2));
  (void)rig.ctrl.Compute(MakeStateAt(3));
  const auto csv = rig.Drain();
  ASSERT_EQ(csv.rows.size(), 3U) << "the stopped ticks are missing from the file";
  EXPECT_DOUBLE_EQ(csv.At(0, "estop_active"), 0.0);
  EXPECT_DOUBLE_EQ(csv.At(1, "estop_active"), 1.0);
  // Both spellings: the raw value survives new enum members, the name needs no header.
  EXPECT_EQ(csv.Text(1, "reason_name"), "estop");
  EXPECT_DOUBLE_EQ(csv.At(1, "reason"), static_cast<double>(rtc::catching::Reason::kEstop));
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
