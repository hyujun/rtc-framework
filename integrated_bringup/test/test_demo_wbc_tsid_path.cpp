// DemoWbcController TSID-path unit tests (#189): the only DemoWbcController
// tests with `tsid_initialized_` true, so the TSID routing of wbc/compute.cpp
// (ComputeTSIDPosition → ComputeWbcCommon / ComputeKinematicWbc /
// ComputeDynamicWbc) and its downstream (task pose pods, hand FK, pull estimate,
// publish / log pods) run, on the real bring-up of the iiwa7_leap serial profile.
//
// They call on_configure() on a LifecycleNode: InitClik() lives there
// (wbc/lifecycle.cpp), not in LoadConfig, and without it the CLIK backbone, TCP
// pose pods and fingertip FK are unreachable. That touches DDS, so the binary
// runs under its own ROS_DOMAIN_ID (CMakeLists).
//
// Numerics are loose (the QP is not bit-reproducible across solver builds):
// assertions pin branches and contracts, not solved values.

#include "iiwa7_leap_hand_fk_oracle.hpp"
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <span>
#include <string>

namespace {

using integrated_bringup::DemoWbcController;
using integrated_bringup::WbcPhase;
using rtc::ControllerOutput;
using rtc::ControllerState;

using integrated_bringup::testfx::kArmDof;
using integrated_bringup::testfx::kArmHome;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::kHandDof;
using integrated_bringup::testfx::MakeIiwa7LeapDeviceConfigs;
using integrated_bringup::testfx::MakeIiwa7LeapState;
using integrated_bringup::testfx::SetFingertipForce;
using integrated_bringup::testfx::SharedIiwa7LeapBuilder;
using integrated_bringup::testfx::SharedIiwa7LeapModelConfig;

// The shipped config/iiwa7_leap demo_wbc_controller.yaml trimmed to the keys the
// compute path reads, with the shared `pull_estimator` block folded in: node_
// has no `config_variant`, so no demo_shared.yaml is found. MPC stays disabled.
const char* const kWbcYaml = R"(
arm_dof: 7
command_type: "position"

arm_trajectory_speed: 0.5
hand_trajectory_speed: 1.0
arm_max_traj_velocity: 1.71
hand_max_traj_velocity: 4.0
tcp_trajectory_speed: 0.1
tcp_trajectory_angular_speed: 0.5
tcp_max_traj_velocity: 0.5
tcp_max_traj_angular_velocity: 1.0
pi_rotation_margin: 0.15

topics:
  iiwa7:
    subscribe:
      - topic: "iiwa7/joint_goal"
        role: "target"
    publish:
      - topic: "transforms"
        role: "robot_transforms"
  leap:
    subscribe:
      - topic: "leap/joint_goal"
        role: "target"

logs:
  - msg_type: integrated_bringup/DeviceWbcLog
    instance: iiwa7_state
  - msg_type: integrated_bringup/DeviceWbcLog
    instance: leap_state
  - msg_type: integrated_bringup/WbcDiagLog
    instance: wbc_diag
  - msg_type: integrated_bringup/PullEstimatorLog
    instance: pull_estimator

tsid:
  formulation_type: "wqp"
  wqp:
    solver:
      max_iter: 20
      max_iter_in: 100
      eps_abs: 1.0e-6
      eps_rel: 0.0
      verbose: false

  tasks:
    posture:
      type: "posture"
      weight: 1.0
      priority: 0
      arm:  { kp: 36.0, kd: 12.0 }
      hand: { kp: 16.0, kd: 8.0 }
    se3_tcp:
      type: "se3"
      name: "se3_tcp"
      frame: "ee_link"
      base_frame: "link_0"
      mask: [1, 1, 1, 1, 1, 1]
      kp: [36, 36, 36, 16, 16, 16]
      kd: [12.5, 12.5, 12.5, 8.2, 8.2, 8.2]
      weight: 100.0
      priority: 0
    force:
      type: "force"
      weight: 10.0
      priority: 1
    contact_consistency:
      type: "contact_consistency"
      weight: 100.0
      priority: 1
    object_wrench:
      type: "object_wrench"
      weight: 100.0
      priority: 1
    internal_force:
      type: "internal_force"
      weight: 50.0
      priority: 1
    object_se3:
      type: "object_se3"
      mask: [1, 1, 1, 1, 1, 1]
      kp: [50, 50, 50, 20, 20, 20]
      kd: [2.5, 2.5, 2.5, 1, 1, 1]
      weight: 50.0
      priority: 0

  constraints:
    eom:
      type: "eom"
    joint_limit:
      type: "joint_limit"
      dt: 0.002
      position_margin: 0.01
      velocity_margin: 0.1
    friction_cone:
      type: "friction_cone"
    torque_limit:
      type: "torque_limit"
      tau_scale: 1.0

  force_pi:
    kp: 0.5
    ki: 2.0
    i_max: 2.0
    lambda_min: 0.0
    lambda_max: 20.0
    f_des_default: 2.0

  object_frame:
    p_w: [0.0, 0.0, 0.0]
    mass: 0.0

  contacts_default_ramp_sec: 0.02

  contacts:
    - { name: "thumb_tip",  frame: "thumb_tip_head",  type: "point", mu: 0.5, n_faces: 8 }
    - { name: "index_tip",  frame: "index_tip_head",  type: "point", mu: 0.5, n_faces: 8 }
    - { name: "middle_tip", frame: "middle_tip_head", type: "point", mu: 0.5, n_faces: 8 }
    - { name: "ring_tip",   frame: "ring_tip_head",   type: "point", mu: 0.5, n_faces: 8 }

  phase_presets:
    idle:
      tasks:
        posture:             { active: true,  weight: 1.0,   priority: 0 }
        se3_tcp:             { active: false, weight: 50.0,  priority: 0 }
        force:               { active: false, weight: 0.0,   priority: 1 }
        contact_consistency: { active: false, weight: 0.0,   priority: 1 }
        object_wrench:       { active: false, weight: 0.0,   priority: 1 }
        internal_force:      { active: false, weight: 0.0,   priority: 1 }
        object_se3:          { active: false, weight: 0.0,   priority: 0 }
      constraints:
        eom:           { active: true }
        joint_limit:   { active: true }
        friction_cone: { active: false }
        torque_limit:  { active: true }
    approach:
      tasks:
        posture:             { active: true,  weight: 1.0,   priority: 0 }
        se3_tcp:             { active: true,  weight: 200.0, priority: 0 }
        force:               { active: false, weight: 0.0,   priority: 1 }
        contact_consistency: { active: false, weight: 0.0,   priority: 1 }
        object_wrench:       { active: false, weight: 0.0,   priority: 1 }
        internal_force:      { active: false, weight: 0.0,   priority: 1 }
        object_se3:          { active: false, weight: 0.0,   priority: 0 }
      constraints:
        eom:           { active: true }
        joint_limit:   { active: true }
        friction_cone: { active: false }
        torque_limit:  { active: true }
    closure:
      tasks:
        posture:             { active: true,  weight: 0.1,   priority: 0 }
        se3_tcp:             { active: true,  weight: 50.0,  priority: 0 }
        force:               { active: true,  weight: 10.0,  priority: 1 }
        contact_consistency: { active: true,  weight: 100.0, priority: 1 }
        object_wrench:       { active: true,  weight: 100.0, priority: 1 }
        internal_force:      { active: true,  weight: 50.0,  priority: 1 }
        object_se3:          { active: true,  weight: 50.0,  priority: 0 }
      constraints:
        eom:           { active: true }
        joint_limit:   { active: true }
        friction_cone: { active: true }
        torque_limit:  { active: true }
    hold:
      tasks:
        posture:             { active: true,  weight: 0.1,   priority: 0 }
        se3_tcp:             { active: true,  weight: 50.0,  priority: 0 }
        force:               { active: true,  weight: 20.0,  priority: 1 }
        contact_consistency: { active: true,  weight: 100.0, priority: 1 }
        object_wrench:       { active: true,  weight: 100.0, priority: 1 }
        internal_force:      { active: true,  weight: 50.0,  priority: 1 }
        object_se3:          { active: true,  weight: 50.0,  priority: 0 }
      constraints:
        eom:           { active: true }
        joint_limit:   { active: true }
        friction_cone: { active: true }
        torque_limit:  { active: true }
    release:
      tasks:
        posture:             { active: true,  weight: 1.0,   priority: 0 }
        se3_tcp:             { active: true,  weight: 50.0,  priority: 0 }
        force:               { active: false, weight: 0.0,   priority: 1 }
        contact_consistency: { active: false, weight: 0.0,   priority: 1 }
        object_wrench:       { active: false, weight: 0.0,   priority: 1 }
        internal_force:      { active: false, weight: 0.0,   priority: 1 }
        object_se3:          { active: false, weight: 0.0,   priority: 0 }
      constraints:
        eom:           { active: true }
        joint_limit:   { active: true }
        friction_cone: { active: true }
        torque_limit:  { active: true }

integration:
  position_margin: 0.02
  velocity_scale: 0.95
  force_rate_alpha: 0.1

clik:
  damping_sq: 1.0e-4
  v_limit: 1.5
  kx_pos: 5.0
  kx_rot: 2.0
  ka: 1.0
  kh: 1.0
  anchor_drift_max: 0.5

hand_tauff_enable: false
hand_tauff_source: "gravity_comp"
hand_tauff_gravity_gain: 1.0
hand_tauff_closure_bias: 0.0
hand_tauff_max: 5.0

fsm:
  epsilon_pregrasp: 0.005
  force_contact_threshold: 0.2
  min_contacts_for_hold: 2
  slip_rate_threshold: 5.0
  deformation_threshold: 0.015
  max_qp_fail_before_fallback: 5
  approach_speed: 0.5
  release_ramp_sec: 0.03

estop:
  arm_safe_position: [0.0, 0.7, 0.0, -1.4, 0.0, 0.7, 0.0]

# Shared-config block (see the file header): the WBC controller resolves the
# pull estimator's tip links against tsid.contacts, so the four LEAP tips here
# map 1:1 onto the four contacts declared above.
pull_estimator:
  enabled: true
  filter_cutoff_hz: 5.0
  min_valid_contacts: 2
  decay_time_constant_s: 0.1
  slip_risk_threshold: 1.0
  alignment_error_rad: 0.035
  gravity_force: [0.0, 0.0, 0.0]
  inplane_x_reference: [0.0, 0.0, 1.0]
  use_baseline_subtraction: true
  plane_normal_source: "pinch_geometry"
  plane_normal: [0.0, 0.0, 1.0]
  required_roles: ["thumb"]
  tips:
    tip_names: ["thumb", "index", "middle", "ring"]
    thumb:
      link: "thumb_tip_head"
      friction_coeff: 0.7
      force_saturation: 25.0
      contact_on_threshold: 0.5
      contact_off_threshold: 0.2
    index:
      link: "index_tip_head"
      friction_coeff: 0.7
      force_saturation: 25.0
      contact_on_threshold: 0.5
      contact_off_threshold: 0.2
    middle:
      link: "middle_tip_head"
      friction_coeff: 0.7
      force_saturation: 25.0
      contact_on_threshold: 0.5
      contact_off_threshold: 0.2
    ring:
      link: "ring_tip_head"
      friction_coeff: 0.7
      force_saturation: 25.0
      contact_on_threshold: 0.5
      contact_off_threshold: 0.2

mpc:
  enabled: false
)";

/// What a controller needs before its YAML: the CM's model, builder and rate.
void PrepareController(DemoWbcController& ctrl) {
  ctrl.SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl.SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl.SetControlRate(1.0 / kDt);
}

class WbcTsidPathTest : public ::testing::Test {
 protected:
  /// YAML LoadConfig receives. Overridden by fixtures needing a variant.
  virtual std::string ControllerYaml() const { return kWbcYaml; }

  void SetUp() override {
    ctrl_ = std::make_unique<DemoWbcController>("");
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wbc_tsid_path_test");

    // Production bring-up order (rt_controller_node_params.cpp), then
    // on_configure (InitClik: without CLIK the controller would hold last).
    PrepareController(*ctrl_);
    const YAML::Node cfg = YAML::Load(ControllerYaml());
    ctrl_->LoadConfig(cfg);
    ctrl_->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
    configured_ = ctrl_->on_configure(rclcpp_lifecycle::State{}, node_, cfg) ==
                  DemoWbcController::CallbackReturn::SUCCESS;

    state_ = MakeIiwa7LeapState();
    last_out_ = ctrl_->Compute(state_);  // first tick: seed + cache Update
  }

  void TearDown() override {
    ctrl_.reset();
    node_.reset();
  }

  /// Closed-loop tick: the plant tracks position perfectly. `feedback_hand` off
  /// pins the fingers (an object blocking closure).
  ControllerOutput RunTicks(int n, bool feedback_hand = true) {
    for (int i = 0; i < n; ++i) {
      state_.iteration += 1;
      last_out_ = ctrl_->Compute(state_);
      if (last_out_.devices[0].num_channels == kArmDof) {
        for (std::size_t j = 0; j < static_cast<std::size_t>(kArmDof); ++j) {
          state_.devices[0].positions[j] = last_out_.devices[0].commands[j];
        }
      }
      if (feedback_hand && last_out_.num_devices > 1 &&
          last_out_.devices[1].num_channels == kHandDof) {
        for (std::size_t j = 0; j < static_cast<std::size_t>(kHandDof); ++j) {
          state_.devices[1].positions[j] = last_out_.devices[1].commands[j];
        }
      }
    }
    return last_out_;
  }

  /// Per-tip sensor-frame sign: the thumb opposes the other three (a pinch). Not
  /// enough to pass the estimator's signed contact gate at this open-hand pose
  /// (see PullEstimateAssemblyDeliversEveryActiveContact).
  static constexpr std::array<float, 4> kPinchSign{-1.0F, 1.0F, 1.0F, 1.0F};

  /// Ramp all four fingertip forces to `target` N, one tick per increment.
  /// Load-bearing:
  ///   * DeriveFingertipCounts counts `num_inference_groups` (LEAP is the
  ///     force-only lane), else SetFingertipForce's payload is invisible.
  ///   * A step injection is target·500 N/s raw and trips kHold's slip guard
  ///     (fsm.slip_rate_threshold) to kFallback; `per_tick` stays below it.
  void RampFingertipForce(float target, float per_tick = 0.008F) {
    state_.devices[1].num_inference_groups = 4;
    state_.devices[1].num_sensor_channels = 0;
    float f = 0.0F;
    while (f < target) {
      f = std::min(target, f + per_tick);
      for (int k = 0; k < 4; ++k) {
        SetFingertipForce(state_, k, kPinchSign[static_cast<std::size_t>(k)] * f);
      }
      RunTicks(1, /*feedback_hand=*/false);
    }
  }

  /// Drive the real FSM, no phase forced: grasp command + joint target takes
  /// kIdle→kApproach, the pregrasp epsilon is met at once → kClosure, and the
  /// ramp crosses fsm.force_contact_threshold on ≥2 tips → kHold, then to 2 N so
  /// the grasp gate (1 N) is cleared too.
  void DriveToHold() {
    std::array<double, kArmDof> arm_target{};
    for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
      arm_target[i] = kArmHome[i];
    }
    ctrl_->SetGraspCmdForTesting(1);
    ctrl_->SetDeviceTarget(0, std::span<const double>(arm_target));
    RunTicks(4);
    RampFingertipForce(2.0F);
  }

  void EnableHandTauff() {
    auto g = ctrl_->get_gains();
    g.hand_tauff_enable = true;
    ctrl_->set_gains(g);
  }

  std::unique_ptr<DemoWbcController> ctrl_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  ControllerState state_;
  ControllerOutput last_out_;
  bool configured_{false};
};

// The whole file rests on this: without on_configure success TSID and CLIK are
// off and every test below passes vacuously on the fallback path. DEC-1 ⓐ:
// on_configure FAILS a TSID controller that could not enable CLIK.
TEST_F(WbcTsidPathTest, ConfiguresTsidAndClikStack) {
  ASSERT_TRUE(configured_) << "on_configure must succeed — TSID + CLIK bring-up";
  EXPECT_TRUE(last_out_.valid);
  EXPECT_EQ(last_out_.num_devices, 2);
  EXPECT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kIdle);
  // The arm-tip pose is filled only when CLIK's TCP frame resolved.
  EXPECT_TRUE(last_out_.arm_tip_pose_valid);
}

// kIdle regulates toward the seeded hold through the full TSID stack; with
// perfect tracking the arm must not drift.
TEST_F(WbcTsidPathTest, IdleHoldsMeasuredPoseThroughTsidStack) {
  ASSERT_TRUE(configured_);
  auto out = RunTicks(50);
  ASSERT_TRUE(out.valid);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_TRUE(std::isfinite(out.devices[0].commands[i])) << "arm joint " << i;
    EXPECT_NEAR(out.devices[0].commands[i], kArmHome[i], 1e-2)
        << "arm joint " << i << " drifted while holding under TSID";
  }
  EXPECT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kIdle);
}

// TSID solve health via WbcState; idle has no contacts, the empty grasp-cache
// branch of ComputeWbcCommon.
TEST_F(WbcTsidPathTest, IdleReportsSolvedTsidWithNoActiveContacts) {
  ASSERT_TRUE(configured_);
  RunTicks(10);
  const auto& ws = ctrl_->GetWbcStateForTesting();
  EXPECT_TRUE(ws.tsid_solver_ok) << "idle TSID solve must converge";
  EXPECT_EQ(ws.qp_fail_count, 0);
  EXPECT_EQ(ws.num_active_contacts, 0);
  // The staged body and the SeqLock body agree on a normal tick.
  EXPECT_EQ(ctrl_->GetPublishedWbcStateForTesting().phase, ws.phase);
}

// The production transition chain with TSID live: the only route to
// ComputeWbcCommon's n_lambda_active_ > 0 branch and the ForceReferenceUpdater.
TEST_F(WbcTsidPathTest, GraspCommandDrivesIdleToHoldWithContactsActive) {
  ASSERT_TRUE(configured_);
  DriveToHold();

  EXPECT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kHold)
      << "grasp + pregrasp epsilon + 4 pressed fingertips must reach kHold";
  const auto& ws = ctrl_->GetWbcStateForTesting();
  EXPECT_EQ(ws.num_fingertips, 4);
  EXPECT_GE(ws.num_active_contacts, 2);
  EXPECT_TRUE(ws.grasp_detected);
  EXPECT_GT(ws.max_force, 0.0F);
  EXPECT_TRUE(last_out_.valid);
}

// A held grasp keeps a finite, in-box command on every device with the
// friction-cone / object tasks active.
TEST_F(WbcTsidPathTest, HoldPhaseKeepsCommandsFiniteAndBounded) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kHold);

  auto out = RunTicks(20, /*feedback_hand=*/false);
  ASSERT_TRUE(out.valid);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_TRUE(std::isfinite(out.devices[0].commands[i])) << "arm joint " << i;
    // iiwa7 position limits, with the 0.02 rad margin folded in generously.
    EXPECT_LT(std::abs(out.devices[0].commands[i]), 3.1) << "arm joint " << i;
  }
  ASSERT_EQ(out.devices[1].num_channels, kHandDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    EXPECT_TRUE(std::isfinite(out.devices[1].commands[i])) << "hand joint " << i;
  }
  EXPECT_EQ(ctrl_->GetWbcStateForTesting().qp_fail_count, 0);
}

// kRelease under live TSID calls ComputeTSIDPosition (arm stays on SE3 hold),
// then overlays the finger-open ramp after the contact-deactivation window.
TEST_F(WbcTsidPathTest, ReleaseRunsTsidArmHoldAndOpensFingers) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kHold);

  ctrl_->SetGraspCmdForTesting(2);  // RELEASE
  RunTicks(2);
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kRelease);
  EXPECT_EQ(ctrl_->GetReleaseStageForTesting(), 0) << "ramp window first";

  // release_ramp_sec 0.03 s = 15 ticks at 2 ms; then the hand trajectory runs.
  RunTicks(40);
  EXPECT_EQ(ctrl_->GetReleaseStageForTesting(), 1)
      << "contact ramp window elapsed → finger-open trajectory initialised";
  EXPECT_TRUE(last_out_.valid);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kArmDof); ++i) {
    EXPECT_TRUE(std::isfinite(last_out_.devices[0].commands[i]));
  }
}

// FillTaskPosePods + ComputeHandFingertipFk: arm tip and all four fingertip TFs
// are published and the task pods carry a real pose.
TEST_F(WbcTsidPathTest, PublishSurfaceCarriesArmTcpAndFingertipPoses) {
  ASSERT_TRUE(configured_);
  auto out = RunTicks(5);

  ASSERT_TRUE(out.arm_tip_pose_valid);
  const auto& p = out.arm_tip_pose.position;
  EXPECT_TRUE(std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]));
  // A serial iiwa7 at the fixture home pose has a TCP well away from its base.
  EXPECT_GT(std::hypot(std::hypot(p[0], p[1]), p[2]), 0.1);

  // Same oMf; with no commanded SE3 the goal pods mirror the actual pose.
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_TRUE(std::isfinite(out.actual_task_positions[i])) << "task pod " << i;
    EXPECT_TRUE(std::isfinite(out.task_goal_positions[i])) << "goal pod " << i;
  }
  EXPECT_NEAR(out.actual_task_positions[0], out.task_goal_positions[0], 1e-2);

  for (std::size_t f = 0; f < 4; ++f) {
    EXPECT_TRUE(out.task_link_pose_valid[f]) << "fingertip " << f << " TF withheld";
    EXPECT_TRUE(std::isfinite(out.task_link_poses[f].position[0])) << "fingertip " << f;
  }
}

// kFallback runs no TSID solve, but the arm tip pose it publishes must still be
// the measured one: a cache refreshed only on TSID ticks would replay the pose of
// the last solved tick (2168a438).
TEST_F(WbcTsidPathTest, FallbackTickPublishesTheMeasuredArmTipPose) {
  ASSERT_TRUE(configured_);
  const auto at_home = RunTicks(1);
  ASSERT_TRUE(at_home.arm_tip_pose_valid);

  // A solved tick somewhere else, then back home on a kFallback tick.
  const double q1_home = state_.devices[0].positions[1];
  state_.devices[0].positions[1] = q1_home + 0.4;
  const auto moved = ctrl_->Compute(state_);
  ASSERT_TRUE(moved.arm_tip_pose_valid);
  double shift = 0.0;
  for (std::size_t i = 0; i < 3; ++i) {
    shift = std::max(shift,
                     std::abs(moved.arm_tip_pose.position[i] - at_home.arm_tip_pose.position[i]));
  }
  ASSERT_GT(shift, 1e-2) << "the two measured poses must be distinguishable";

  state_.devices[0].positions[1] = q1_home;
  // kFallback leaves for kIdle on grasp_cmd 0, inside the same Compute: hold it.
  ctrl_->SetGraspCmdForTesting(1);
  ctrl_->ForcePhaseForTesting(WbcPhase::kFallback);
  const auto fallback = ctrl_->Compute(state_);
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kFallback) << "the tick was not a fallback tick";
  ASSERT_TRUE(fallback.arm_tip_pose_valid);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(fallback.arm_tip_pose.position[i], at_home.arm_tip_pose.position[i], 1e-9)
        << "axis " << i << ": kFallback published a pose other than the measured one";
  }
}

// NUM-7: a non-finite measured joint must not reach a command. Magnitude
// clamps pass NaN, so the command is read for finiteness directly.
TEST_F(WbcTsidPathTest, ANonFiniteMeasuredJointNeverReachesACommand) {
  ASSERT_TRUE(configured_);
  RunTicks(3);
  state_.devices[0].positions[2] = std::numeric_limits<double>::quiet_NaN();
  state_.iteration += 1;
  const auto out = ctrl_->Compute(state_);
  ASSERT_GE(out.num_devices, 1);
  for (int d = 0; d < out.num_devices; ++d) {
    const auto& dev = out.devices[static_cast<std::size_t>(d)];
    for (int c = 0; c < dev.num_channels; ++c) {
      const auto i = static_cast<std::size_t>(c);
      EXPECT_TRUE(std::isfinite(dev.commands[i])) << "device " << d << " command " << c;
      EXPECT_TRUE(std::isfinite(dev.feedforward[i])) << "device " << d << " feedforward " << c;
    }
  }
}

// The WBC CSV device pod fills without NaN on a solved tick.
TEST_F(WbcTsidPathTest, DeviceWbcLogPodReflectsSolvedTick) {
  ASSERT_TRUE(configured_);
  auto out = RunTicks(10);

  const auto arm_pod = ctrl_->FillDeviceWbcLogPodForTesting(state_, out, /*device_idx=*/0,
                                                            /*role=*/0);
  EXPECT_EQ(arm_pod.num_joints, kArmDof);
  EXPECT_EQ(arm_pod.role, 0);
  for (int i = 0; i < kArmDof; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    EXPECT_TRUE(std::isfinite(arm_pod.commands[idx])) << "arm pod command " << i;
    EXPECT_TRUE(std::isfinite(arm_pod.accelerations[idx])) << "arm pod a_opt " << i;
  }
  // The arm role's task-space block is the publish path's cache oMf.
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(arm_pod.actual_task_positions[i], out.actual_task_positions[i], 1e-9)
        << "task pod " << i << " disagrees with the publish surface";
  }

  const auto hand_pod = ctrl_->FillDeviceWbcLogPodForTesting(state_, out, /*device_idx=*/1,
                                                             /*role=*/1);
  EXPECT_EQ(hand_pod.num_joints, kHandDof);
  EXPECT_EQ(hand_pod.role, 1);
  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_TRUE(std::isfinite(hand_pod.commands[static_cast<std::size_t>(i)]))
        << "hand pod command " << i;
  }
}

// wbc/compute.cpp owns the HAND-OFF to the pull estimator, not the verdict: gate
// on contact_geometry_fresh_ (set only by ComputeWbcCommon) and the active flag,
// copy each contact's oMf rotation + measured force in, mirror the answer back.
// touch_mask (from |f_obj|) observes exactly that. contact_mask /
// valid_contact_count are the estimator's judgement (rtc_controllers, #231/#234),
// deliberately not asserted: a uniform push is not a pinch at this pose.
TEST_F(WbcTsidPathTest, PullEstimateAssemblyDeliversEveryActiveContact) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kHold);
  RunTicks(20, /*feedback_hand=*/false);

  const auto& pull = ctrl_->GetWbcStateForTesting().pull;
  EXPECT_EQ(pull.touch_mask, 0b1111)
      << "all four active contacts must reach the estimator with a live force";
  // Whatever it decides, it was on real input: these two reasons mean the
  // hand-off silently did nothing.
  EXPECT_NE(pull.invalid_reason, 1) << "kNotInitialized — wiring never reached the estimator";
  EXPECT_NE(pull.invalid_reason, 2) << "kDegenerateNormal — no usable plane from the geometry";
  EXPECT_TRUE(std::isfinite(pull.magnitude));
  EXPECT_TRUE(std::isfinite(pull.force_inplane[0]));
  EXPECT_TRUE(std::isfinite(pull.force_inplane[1]));
  EXPECT_TRUE(std::isfinite(pull.friction_utilization));
}

// Negative control: a non-TSID tick refreshes contact_frames[].oMf too, so
// freshness cannot decide. kFallback never reaches ComputeWbcCommon and must
// starve the estimator although the fingertips are still pressed.
TEST_F(WbcTsidPathTest, NonTsidTickWithholdsContactGeometryFromPullEstimate) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_EQ(ctrl_->GetWbcStateForTesting().pull.touch_mask, 0b1111);

  ctrl_->ForcePhaseForTesting(WbcPhase::kFallback);
  RunTicks(5, /*feedback_hand=*/false);

  const auto& pull = ctrl_->GetWbcStateForTesting().pull;
  EXPECT_EQ(pull.touch_mask, 0) << "kFallback runs no ComputeWbcCommon — geometry is untrusted";
  EXPECT_EQ(pull.contact_mask, 0);
  EXPECT_FALSE(pull.valid);
  // Fingertips still report force: it is the geometry gate, not a lost stream.
  EXPECT_EQ(ctrl_->GetNumActiveFingertipsForTesting(), 4);
}

// E-STOP tick: no TSID solve, so the fields must report "not solved" instead of
// replaying the last good body (FillUnsolvedPublishState / StageEstopPullTick).
TEST_F(WbcTsidPathTest, EstopAfterTsidTickReportsNotSolvedNotStale) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_TRUE(ctrl_->GetWbcStateForTesting().tsid_solver_ok);

  ctrl_->TriggerEstop();
  RunTicks(2, /*feedback_hand=*/false);

  const auto ws = ctrl_->GetPublishedWbcStateForTesting();
  EXPECT_FALSE(ws.tsid_solver_ok) << "no solve ran this tick";
  EXPECT_FLOAT_EQ(ws.tsid_solve_us, 0.0F);
  EXPECT_FALSE(ws.pull.valid) << "pull estimate must be invalidated under E-STOP";
}

// PROC-7, the other no-solve tick: ClearEstop / on_activate drop
// target_initialized_ and Compute() returns before TSID until both devices are
// readable; that tick must still store a not-solved body.
TEST_F(WbcTsidPathTest, SeedDeferredTickAfterClearEstopReportsNotSolvedNotStale) {
  ASSERT_TRUE(configured_);
  DriveToHold();
  ASSERT_TRUE(ctrl_->GetPublishedWbcStateForTesting().tsid_solver_ok);

  ctrl_->ClearEstop();              // re-seed request, no E-STOP active
  state_.devices[0].valid = false;  // arm not readable → seed deferred
  RunTicks(2, /*feedback_hand=*/false);

  const auto ws = ctrl_->GetPublishedWbcStateForTesting();
  EXPECT_FALSE(ws.tsid_solver_ok) << "no solve ran on a seed-deferred tick";
  EXPECT_FLOAT_EQ(ws.tsid_solve_us, 0.0F);
  EXPECT_FALSE(ws.pull.valid);
}

// The τ_ff overlay is opt-in and closure/hold-only: a held grasp must route the
// hand to kPdFeedforward with finite, clamped torques.
TEST_F(WbcTsidPathTest, HandTauffOverlayEngagesInHoldAndStaysClamped) {
  ASSERT_TRUE(configured_);
  EnableHandTauff();
  DriveToHold();
  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kHold);
  auto out = RunTicks(5, /*feedback_hand=*/false);

  ASSERT_TRUE(ctrl_->GetHandTauffActiveForTesting())
      << "hold + enable + converged QP must activate the τ_ff overlay";
  EXPECT_EQ(out.devices[1].command_type, rtc::CommandType::kPdFeedforward);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    EXPECT_TRUE(std::isfinite(out.devices[1].feedforward[i])) << "hand τ_ff " << i;
    EXPECT_LE(std::abs(out.devices[1].feedforward[i]), 5.0 + 1e-9)
        << "hand τ_ff " << i << " exceeds hand_tauff_max";
  }
}

// Phase-scoped: idle leaves the hand on position hold with zero feedforward.
TEST_F(WbcTsidPathTest, HandTauffOverlayStaysOffInIdle) {
  ASSERT_TRUE(configured_);
  EnableHandTauff();
  auto out = RunTicks(10);

  ASSERT_EQ(ctrl_->GetPhaseForTesting(), WbcPhase::kIdle);
  EXPECT_FALSE(ctrl_->GetHandTauffActiveForTesting());
  EXPECT_NE(out.devices[1].command_type, rtc::CommandType::kPdFeedforward);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kHandDof); ++i) {
    EXPECT_DOUBLE_EQ(out.devices[1].feedforward[i], 0.0) << "hand τ_ff " << i;
  }
}

// #340: `arm_dof` is the DoF source and is cross-checked against
// estop.arm_safe_position. The message is asserted, not just the throw: a bare
// EXPECT_THROW would go green on any of LoadConfig's failures.

// LoadConfig's error message for kWbcYaml under `mutate`, or "" on success.
std::string WbcLoadConfigError(const std::function<void(YAML::Node&)>& mutate) {
  DemoWbcController ctrl{""};
  PrepareController(ctrl);
  YAML::Node cfg = YAML::Load(kWbcYaml);
  mutate(cfg);
  try {
    ctrl.LoadConfig(cfg);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

// Baseline: every assertion below could otherwise be green on a fixture that no
// longer loads at all.
TEST(WbcArmDofSourceTest, UnmutatedFixtureLoads) {
  EXPECT_EQ(WbcLoadConfigError([](YAML::Node&) {}), "");
}

TEST(WbcArmDofSourceTest, SafePositionLengthDisagreeingWithArmDofThrows) {
  const std::string msg = WbcLoadConfigError([](YAML::Node& cfg) { cfg["arm_dof"] = kArmDof - 1; });
  EXPECT_NE(msg.find("demo_wbc_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("arm_safe_position"), std::string::npos) << msg;
}

TEST(WbcArmDofSourceTest, MissingArmDofThrowsWithMigrationInstructions) {
  const std::string msg = WbcLoadConfigError([](YAML::Node& cfg) { cfg.remove("arm_dof"); });
  EXPECT_NE(msg.find("demo_wbc_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("arm_dof: " + std::to_string(kArmDof)), std::string::npos)
      << "the message must name the value implied by the safe-position length: " << msg;
}

TEST(WbcArmDofSourceTest, MissingEstopSectionThrowsFromTheSharedParser) {
  const std::string msg = WbcLoadConfigError([](YAML::Node& cfg) { cfg.remove("estop"); });
  EXPECT_NE(msg.find("demo_wbc_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("estop"), std::string::npos) << msg;
}

TEST(WbcArmDofSourceTest, ArmDofAboveTheControllerCapThrows) {
  const std::string msg = WbcLoadConfigError(
      [](YAML::Node& cfg) { cfg["arm_dof"] = DemoWbcController::kMaxArmDof + 1; });
  EXPECT_NE(msg.find("arm_dof"), std::string::npos) << msg;
  EXPECT_NE(msg.find("out of range"), std::string::npos) << msg;
}

// Hand fingertip FK wiring (#685): the published poses are the hand tree's FK,
// fed in DEVICE joint order and composed through the hand mount onto the arm tip.
// The other controllers are in test_hand_fk_wiring.cpp; wbc is here because it
// publishes poses only with TSID up. Both bring-up orders run: the hand handle
// is built at a different point relative to the device configs.

enum class WbcBringUp {
  kControllerManager,  ///< PreConfigure → device configs → on_configure
  kConfigLoadedTwice,  ///< LoadConfig → device configs → on_configure (reloads)
};

void ExpectWbcFingertipsAreTheFullModels(WbcBringUp order, const char* node_name) {
  namespace fx = integrated_bringup::testfx;
  auto ctrl = std::make_unique<DemoWbcController>("");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(node_name);
  PrepareController(*ctrl);
  const YAML::Node cfg = YAML::Load(kWbcYaml);
  if (order == WbcBringUp::kControllerManager) {
    ASSERT_EQ(ctrl->PreConfigure(node, cfg), DemoWbcController::CallbackReturn::SUCCESS)
        << node_name;
  } else {
    ctrl->LoadConfig(cfg);
  }
  ctrl->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
  ASSERT_EQ(ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg),
            DemoWbcController::CallbackReturn::SUCCESS)
      << node_name << ": " << ctrl->HandFkWiringErrorForTesting();

  // No plant feedback: the poses are FK of the measurement.
  ControllerState state = fx::MakeIiwa7LeapStateWithHandPose();
  ControllerOutput out = ctrl->Compute(state);
  for (int i = 0; i < 4; ++i) {
    state.iteration += 1;
    out = ctrl->Compute(state);
  }

  ASSERT_TRUE(out.arm_tip_pose_valid) << node_name;
  fx::ExpectSamePose(fx::ToSe3(out.arm_tip_pose), fx::Iiwa7LeapOracle("ee_link"), 1e-9,
                     std::string(node_name) + " arm tip");
  for (std::size_t f = 0; f < fx::kLeapTips.size(); ++f) {
    ASSERT_TRUE(out.task_link_pose_valid[f]) << node_name << " " << fx::kLeapTips[f];
    fx::ExpectSamePose(fx::ToSe3(out.task_link_poses[f]), fx::Iiwa7LeapOracle(fx::kLeapTips[f]),
                       1e-9, std::string(node_name) + " " + fx::kLeapTips[f]);
  }
}

// ── MPC binding (header Contract) ───────────────────────────────────────────
// No MPC thread: the test is the producer, so the plan is known in closed form.
class WbcMpcBindingTest : public WbcTsidPathTest {
 protected:
  std::string ControllerYaml() const override {
    std::string yaml = kWbcYaml;
    const std::string off = "mpc:\n  enabled: false\n";
    const auto at = yaml.rfind(off);
    EXPECT_NE(at, std::string::npos);
    yaml.replace(at, off.size(), "mpc:\n  enabled: true\n  engine: mock\n");
    return yaml;
  }

  // The measured state stays put, unlike RunTicks, so the hold has one value.
  void Tick(int n = 1) {
    for (int i = 0; i < n; ++i) {
      state_.iteration += 1;
      (void)ctrl_->Compute(state_);
    }
  }

  // A plan that sits at `q` over its whole horizon, solved from the state the
  // last tick wrote.
  void PublishPlanHolding(const Eigen::VectorXd& q) {
    auto& mgr = ctrl_->MpcManagerForTesting();
    const auto seen = mgr.ReadState();
    ASSERT_TRUE(seen.valid) << "no tick has written its state to the MPC";
    const auto plan = std::make_unique<rtc::mpc::MPCSolution>();
    plan->timestamp_ns = seen.timestamp_ns;
    plan->observation_stamp_ns = seen.timestamp_ns;
    plan->observation_sequence = seen.sequence;
    plan->model_epoch = seen.model_epoch;
    plan->state_epoch = seen.state_epoch;
    plan->horizon_length = 10;
    plan->dt_node = 0.01;
    plan->converged = true;
    plan->nq = mgr.Layout().nq;
    plan->nv = mgr.Layout().nv;
    plan->nu = mgr.Layout().nu;
    plan->nx = plan->nq + plan->nv;
    plan->ndx = mgr.Layout().ndx;
    plan->n_contact_vars = mgr.Layout().n_contact_vars;
    for (auto& node : plan->q_traj) {
      std::copy(q.data(), q.data() + q.size(), node.begin());
    }
    (void)mgr.PublishSolution(*plan);
  }

  Eigen::VectorXd MeasuredQ() {
    const auto seen = ctrl_->MpcManagerForTesting().ReadState();
    return Eigen::Map<const Eigen::VectorXd>(seen.q.data(), seen.nq);
  }
};

TEST_F(WbcMpcBindingTest, WithoutAPlanThePostureReferenceIsTheMeasuredHold) {
  ASSERT_TRUE(configured_);
  Tick(3);
  const Eigen::VectorXd q = MeasuredQ();
  ASSERT_GT(q.size(), 0);
  EXPECT_LT((ctrl_->ControlReferenceForTesting().q_des - q).cwiseAbs().maxCoeff(), 1e-12);
}

TEST_F(WbcMpcBindingTest, AnAcceptedPlanIsThePostureReferenceUntilItGoesStale) {
  ASSERT_TRUE(configured_);
  Tick(3);
  const Eigen::VectorXd hold = ctrl_->ControlReferenceForTesting().q_des;
  const Eigen::VectorXd planned = hold + Eigen::VectorXd::Constant(hold.size(), 0.05);

  ASSERT_NO_FATAL_FAILURE(PublishPlanHolding(planned));
  Tick();
  const auto& ref = ctrl_->ControlReferenceForTesting();
  EXPECT_LT((ref.q_des - planned).cwiseAbs().maxCoeff(), 1e-9) << "the plan was not consumed";
  EXPECT_LT(ref.v_des.cwiseAbs().maxCoeff(), 1e-9) << "a plan at rest has no velocity";

  Tick(ctrl_->MpcManagerForTesting().MaxStaleSolutions() + 1);
  EXPECT_LT((ctrl_->ControlReferenceForTesting().q_des - hold).cwiseAbs().maxCoeff(), 1e-9)
      << "a stale plan is still the posture reference";
}

TEST(WbcHandFkWiring, FixtureCanTellTheCasesApart) {
  integrated_bringup::testfx::ExpectIiwa7LeapRigTellsTheCasesApart();
}

TEST(WbcHandFkWiring, FingertipsAreTheFullModelsOnTheControllerManagersOrder) {
  ExpectWbcFingertipsAreTheFullModels(WbcBringUp::kControllerManager, "wbc_hand_fk_cm");
}

TEST(WbcHandFkWiring, FingertipsAreTheFullModelsWhenTheConfigIsLoadedTwice) {
  ExpectWbcFingertipsAreTheFullModels(WbcBringUp::kConfigLoadedTwice, "wbc_hand_fk_reload");
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
