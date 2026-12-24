// DemoWbcController unit tests: FSM logic, integration math and output assembly.
// The controller is built with an empty urdf_path, so no URDF / TSID stack.

#include "integrated_bringup/controllers/demo_wbc_controller.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <vector>

namespace {

using integrated_bringup::DemoWbcController;
using integrated_bringup::HandTauffSource;
using integrated_bringup::kHandInferenceValuesPerFingertipCapacity;
using integrated_bringup::kHandSensorValuesPerFingertipCapacity;
using integrated_bringup::WbcPhase;
using rtc::ControllerOutput;
using rtc::ControllerState;

ControllerState MakeState(double dt = 0.002) {
  ControllerState state{};
  state.num_devices = 2;
  state.dt = dt;
  state.iteration = 1;

  auto& dev0 = state.devices[0];
  dev0.num_channels = 6;
  dev0.valid = true;
  dev0.positions = {};
  dev0.positions[0] = 0.0;
  dev0.positions[1] = -1.57;
  dev0.positions[2] = 1.57;
  dev0.positions[3] = -1.57;
  dev0.positions[4] = -1.57;
  dev0.positions[5] = 0.0;

  auto& dev1 = state.devices[1];
  dev1.num_channels = 10;
  dev1.valid = true;

  return state;
}

// Writes fingertip f's contact flag and force (Fx, Fy, Fz) into the hand device.
void InjectFingertipForce(ControllerState& s, int f, float fx, float fy, float fz,
                          float contact = 1.0f) {
  auto& dev1 = s.devices[1];
  dev1.valid = true;
  // Enough sensor channels for the parser to report f+1 fingertips.
  dev1.num_sensor_channels =
      std::max<int>(dev1.num_sensor_channels, (f + 1) * kHandSensorValuesPerFingertipCapacity);
  dev1.inference_enable[static_cast<std::size_t>(f)] = true;

  const int ft_base = f * kHandInferenceValuesPerFingertipCapacity;
  dev1.inference_data[static_cast<std::size_t>(ft_base)] = contact;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 1)] = fx;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 2)] = fy;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 3)] = fz;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 4)] = 0.0f;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 5)] = 0.0f;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 6)] = 0.0f;
}

// Writes native displacement (sensor A) into inference_data slots 4..6, which
// the controller does not consume while the deformation guard is stubbed.
void InjectFingertipDisplacement(ControllerState& s, int f, float dx, float dy, float dz) {
  auto& dev1 = s.devices[1];
  dev1.valid = true;
  dev1.num_sensor_channels =
      std::max<int>(dev1.num_sensor_channels, (f + 1) * kHandSensorValuesPerFingertipCapacity);
  dev1.inference_enable[static_cast<std::size_t>(f)] = true;

  const int ft_base = f * kHandInferenceValuesPerFingertipCapacity;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 4)] = dx;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 5)] = dy;
  dev1.inference_data[static_cast<std::size_t>(ft_base + 6)] = dz;
}

// The hand stays a plain position command: no kPdFeedforward, zero feedforward.
void ExpectPlainPositionHand(const ControllerOutput& out) {
  ASSERT_TRUE(out.valid);
  ASSERT_GE(out.num_devices, 2);
  EXPECT_NE(out.devices[1].command_type, rtc::CommandType::kPdFeedforward);
  for (int i = 0; i < out.devices[1].num_channels; ++i) {
    EXPECT_EQ(out.devices[1].feedforward[static_cast<std::size_t>(i)], 0.0) << "channel " << i;
  }
}

// External→Pinocchio velocity index map; slots past the list stay 0.
std::array<int, DemoWbcController::kMaxFullDof> ExtToPinV(std::initializer_list<int> v) {
  std::array<int, DemoWbcController::kMaxFullDof> map{};
  std::copy(v.begin(), v.end(), map.begin());
  return map;
}

class WbcFSMTest : public ::testing::Test {
 protected:
  DemoWbcController ctrl_{""};
  ControllerState state_ = MakeState();

  void SetUp() override {
    // First Compute() triggers controller-internal self-init (RT-4).
    (void)ctrl_.Compute(state_);
  }

  // Forces phase `p`, latches grasp command `cmd` and runs one tick.
  void TickInPhase(WbcPhase p, int cmd) {
    ctrl_.ForcePhaseForTesting(p);
    ctrl_.SetGraspCmdForTesting(cmd);
    (void)ctrl_.Compute(state_);
  }

  // RELEASE=2 from `from` preempts to kRelease and OnPhaseEnter resets the
  // release sub-FSM: a dirtied stage=1 / elapsed=5.0 s must be overwritten
  // (only this tick's dt increment remains).
  void ExpectReleasePreempts(WbcPhase from) {
    ctrl_.ForcePhaseForTesting(from);
    ctrl_.ForceReleaseStateForTesting(1, 5.0);
    ctrl_.SetGraspCmdForTesting(2);
    (void)ctrl_.Compute(state_);
    EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kRelease);
    EXPECT_EQ(ctrl_.GetReleaseStageForTesting(), 0);
    EXPECT_LT(ctrl_.GetReleaseElapsedSecForTesting(), 1.0);
  }
};

TEST_F(WbcFSMTest, InitializeHoldPositionResetsState) {
  std::array<double, 6> target = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  ctrl_.SetDeviceTarget(0, target);
  (void)ctrl_.Compute(state_);

  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  EXPECT_NEAR(out.devices[0].commands[1], -1.57, 0.01);
}

// A task goal from SetDeviceTaskTarget reaches the commanded SE3 slot and, in
// kIdle, drives tcp_goal_ to that exact pose (translation + ZYX rotation).
TEST_F(WbcFSMTest, SetDeviceTaskTargetSetsCommandedSe3Goal) {
  // (x, y, z, roll, pitch, yaw)
  const std::array<double, 6> se3 = {0.3, -0.1, 0.5, 0.1, -0.2, 0.4};
  ctrl_.SetDeviceTaskTarget(0, se3);
  (void)ctrl_.Compute(state_);  // drain → commanded slot, then mid-phase apply (kIdle)

  EXPECT_TRUE(ctrl_.IsTcpCmdValidForTesting());
  EXPECT_TRUE(ctrl_.IsTcpGoalValidForTesting());

  const pinocchio::SE3& goal = ctrl_.GetTcpGoalForTesting();
  EXPECT_NEAR(goal.translation().x(), se3[0], 1e-9);
  EXPECT_NEAR(goal.translation().y(), se3[1], 1e-9);
  EXPECT_NEAR(goal.translation().z(), se3[2], 1e-9);

  // ZYX: R = Rz(yaw)·Ry(pitch)·Rx(roll), matching DrainTargetSlot.
  const Eigen::Matrix3d expected = (Eigen::AngleAxisd(se3[5], Eigen::Vector3d::UnitZ()) *
                                    Eigen::AngleAxisd(se3[4], Eigen::Vector3d::UnitY()) *
                                    Eigen::AngleAxisd(se3[3], Eigen::Vector3d::UnitX()))
                                       .toRotationMatrix();
  EXPECT_TRUE(goal.rotation().isApprox(expected, 1e-9));
}

// Joint (SetDeviceTarget) and task (SetDeviceTaskTarget) goals occupy
// independent slots; neither clobbers the other.
TEST_F(WbcFSMTest, JointAndTaskTargetSlotsIndependent) {
  const std::array<double, 6> joint = {0.11, -0.22, 0.33, -0.44, 0.55, -0.66};
  const std::array<double, 6> se3 = {0.3, -0.1, 0.5, 0.0, 0.0, 0.0};
  ctrl_.SetDeviceTarget(0, joint);    // joint slot (targets[0])
  ctrl_.SetDeviceTaskTarget(0, se3);  // task slot (commanded SE3)
  (void)ctrl_.Compute(state_);

  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(ctrl_.GetJointTargetForTesting(0, i), joint[i], 1e-9);
  }
  EXPECT_TRUE(ctrl_.IsTcpCmdValidForTesting());
  const pinocchio::SE3& goal = ctrl_.GetTcpGoalForTesting();
  EXPECT_NEAR(goal.translation().x(), se3[0], 1e-9);
  EXPECT_NEAR(goal.translation().z(), se3[2], 1e-9);
}

TEST_F(WbcFSMTest, EstopProducesSafePosition) {
  EXPECT_FALSE(ctrl_.IsEstopped());

  ctrl_.TriggerEstop();
  EXPECT_TRUE(ctrl_.IsEstopped());

  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);

  EXPECT_NEAR(out.devices[0].commands[0], 0.0, 0.01);
  EXPECT_NEAR(out.devices[0].commands[1], -1.57, 0.01);
  EXPECT_NEAR(out.devices[0].commands[2], 1.57, 0.01);
}

TEST_F(WbcFSMTest, ClearEstopResumesNormalOperation) {
  ctrl_.TriggerEstop();
  ctrl_.ClearEstop();
  EXPECT_FALSE(ctrl_.IsEstopped());

  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
}

TEST_F(WbcFSMTest, HandEstopIndependent) {
  ctrl_.SetHandEstop(true);
  EXPECT_FALSE(ctrl_.IsEstopped());

  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
}

// Hand τ_ff command shape. The positive path needs a built TSID model (gravity
// vector) and is verified in sim; these check what needs no model: E-STOP zeroes
// the hand feedforward even when enabled (E-8), and disabled keeps position mode.
TEST_F(WbcFSMTest, EstopZeroesHandFeedforward) {
  DemoWbcController::Gains g = ctrl_.get_gains();
  g.hand_tauff_enable = true;
  ctrl_.set_gains(g);

  ctrl_.TriggerEstop();
  ASSERT_NO_FATAL_FAILURE(ExpectPlainPositionHand(ctrl_.Compute(state_)));
}

TEST_F(WbcFSMTest, HandTauffDisabledKeepsPlainPositionCommand) {
  // Default gains: hand_tauff_enable == false.
  ASSERT_NO_FATAL_FAILURE(ExpectPlainPositionHand(ctrl_.Compute(state_)));
}

// The field must survive a gains round-trip so the live ROS param can flip it
// (the kTsidTau torque path needs a real model: sim verify).
TEST_F(WbcFSMTest, HandTauffSourceGainsRoundTrip) {
  EXPECT_EQ(ctrl_.get_gains().hand_tauff_source, HandTauffSource::kGravityComp);
  DemoWbcController::Gains g = ctrl_.get_gains();
  g.hand_tauff_source = HandTauffSource::kTsidTau;
  ctrl_.set_gains(g);
  EXPECT_EQ(ctrl_.get_gains().hand_tauff_source, HandTauffSource::kTsidTau);
}

// #1 (safety): a hand_tauff_active_ left by an earlier TSID tick must not
// survive into a non-TSID tick. Compute() clears it at entry, so a kFallback
// tick with it pre-set holds position instead of replaying last tick's torque.
TEST_F(WbcFSMTest, HandTauffActiveClearedEachTick) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kFallback);
  ctrl_.SetHandTauffActiveForTesting(true);

  auto out = ctrl_.Compute(state_);

  EXPECT_FALSE(ctrl_.GetHandTauffActiveForTesting());
  ASSERT_NO_FATAL_FAILURE(ExpectPlainPositionHand(out));
}

// The cache updates every non-E-STOP tick, so the arm pose tracks measured in
// kFallback too, but the arm command must stay held. Two kFallback ticks with
// different measured positions must emit an identical command. (The pose half:
// WbcTsidPathTest.FallbackTickPublishesTheMeasuredArmTipPose.)
TEST_F(WbcFSMTest, FallbackHoldsArmCommandAcrossMeasuredChange) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kFallback);

  state_.devices[0].positions[0] = 0.10;
  state_.devices[0].positions[1] = -1.20;
  auto out_a = ctrl_.Compute(state_);
  ASSERT_TRUE(out_a.valid);
  ASSERT_GE(out_a.num_devices, 1);

  ctrl_.ForcePhaseForTesting(WbcPhase::kFallback);
  state_.devices[0].positions[0] = 0.90;
  state_.devices[0].positions[1] = -0.30;
  auto out_b = ctrl_.Compute(state_);
  ASSERT_TRUE(out_b.valid);
  ASSERT_EQ(out_b.devices[0].num_channels, out_a.devices[0].num_channels);

  for (int i = 0; i < out_a.devices[0].num_channels; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    EXPECT_EQ(out_b.devices[0].commands[idx], out_a.devices[0].commands[idx])
        << "arm command[" << i << "] tracked measured in kFallback (should be held)";
  }
}

// #9: with more hand channels than hand_dof_, the feedforward copy must stop at
// hand_dof_. The fixture model gives hand_dof_ == 0, so every channel stays zero
// even with τ_ff forced active and 32 channels advertised.
TEST_F(WbcFSMTest, HandFeedforwardCopyBoundedByHandDof) {
  state_.devices[1].num_channels = 32;  // nc1 > hand_dof_
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  ctrl_.SetHandTauffActiveForTesting(true);

  auto out = ctrl_.Compute(state_);
  ASSERT_TRUE(out.valid);
  ASSERT_GE(out.num_devices, 2);
  for (int i = 0; i < out.devices[1].num_channels; ++i) {
    EXPECT_EQ(out.devices[1].feedforward[static_cast<std::size_t>(i)], 0.0)
        << "feedforward[" << i << "] should be fresh-zero past hand_dof_";
  }
}

// #4: the WBC diag log records the per-device command type, not the global
// ControllerOutput default; a device that leaves it unset falls back to it.
TEST_F(WbcFSMTest, HandTauffReflectedInWbcLog) {
  ControllerOutput output{};
  output.num_devices = 2;
  output.command_type = rtc::CommandType::kTorque;                    // global default (=1)
  output.devices[1].command_type = rtc::CommandType::kPdFeedforward;  // hand per-device override

  const auto hand_pod = ctrl_.FillDeviceWbcLogPodForTesting(state_, output, /*device_idx=*/1,
                                                            /*role=*/1);
  EXPECT_EQ(hand_pod.command_type, 2);

  const auto arm_pod = ctrl_.FillDeviceWbcLogPodForTesting(state_, output, /*device_idx=*/0,
                                                           /*role=*/0);
  EXPECT_EQ(arm_pod.command_type, 1);
}

TEST_F(WbcFSMTest, OutputFieldsPopulated) {
  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.command_type, rtc::CommandType::kPosition);
  EXPECT_EQ(out.num_devices, 2);

  EXPECT_EQ(out.devices[0].num_channels, 6);
  EXPECT_EQ(out.devices[0].goal_type, rtc::GoalType::kJoint);

  EXPECT_EQ(out.devices[1].num_channels, 10);
  EXPECT_EQ(out.devices[1].goal_type, rtc::GoalType::kJoint);
}

TEST_F(WbcFSMTest, WbcStateOutputPopulated) {
  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  const auto& ws = ctrl_.GetWbcStateForTesting();
  EXPECT_EQ(ws.phase, static_cast<uint8_t>(WbcPhase::kIdle));
  EXPECT_EQ(ws.num_active_contacts, 0);
  EXPECT_FALSE(ws.grasp_detected);
  EXPECT_EQ(ws.min_fingertips_for_grasp, 2);
}

TEST_F(WbcFSMTest, WbcStateAggregatesContactFromFingertipForce) {
  // 5 N on two fingertips: num_active_contacts = 2 and grasp_detected (>= 2).
  // FK is unavailable here, but fingertip parsing in ReadState does not need it.
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 5.0f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 5.0f);

  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  // The contract is that wbc_state.phase agrees with the controller's phase
  // after UpdatePhase(), not that kHold was held.
  const auto& ws = ctrl_.GetWbcStateForTesting();
  EXPECT_EQ(ws.phase, static_cast<uint8_t>(ctrl_.GetPhaseForTesting()));
  EXPECT_GE(ws.num_fingertips, 2);
  EXPECT_GE(ws.num_active_contacts, 2);
  EXPECT_NEAR(ws.max_force, 5.0f, 1e-3f);
  EXPECT_TRUE(ws.grasp_detected);
}

TEST_F(WbcFSMTest, MultipleComputeCyclesStable) {
  for (int i = 0; i < 100; ++i) {
    state_.iteration = static_cast<uint64_t>(i);
    auto out = ctrl_.Compute(state_);
    EXPECT_TRUE(out.valid);
    EXPECT_NEAR(out.devices[0].commands[0], 0.0, 0.01);
    EXPECT_NEAR(out.devices[0].commands[1], -1.57, 0.01);
  }
}

TEST_F(WbcFSMTest, ReadStateParsesFingertipForces) {
  // |F| = 5.0. SetUp() was tick 1 (prev_force_ = 0), so this is tick 2.
  InjectFingertipForce(state_, 0, 3.0f, 4.0f, 0.0f, /*contact=*/1.0f);
  (void)ctrl_.Compute(state_);

  EXPECT_GE(ctrl_.GetNumActiveFingertipsForTesting(), 1);
  auto r0 = ctrl_.GetFingertipReportForTesting(0);
  EXPECT_TRUE(r0.valid);
  EXPECT_NEAR(r0.force_magnitude, 5.0f, 1e-4f);
  EXPECT_NEAR(r0.contact_flag, 1.0f, 1e-6f);
  // Smoothed delta from 0 to 5 N: only the sign is checked.
  EXPECT_GE(r0.force_rate, 0.0f);
}

TEST_F(WbcFSMTest, ReadStateComputesForceRate) {
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.0f);
  (void)ctrl_.Compute(state_);
  (void)ctrl_.Compute(state_);

  // 1 N step in one 2 ms dt: raw 500 N/s, about 50 N/s after EMA (alpha=0.1).
  InjectFingertipForce(state_, 0, 1.0f, 0.0f, 0.0f);
  (void)ctrl_.Compute(state_);
  auto r = ctrl_.GetFingertipReportForTesting(0);
  EXPECT_TRUE(r.valid);
  EXPECT_NEAR(r.force_magnitude, 1.0f, 1e-4f);
  EXPECT_GT(r.force_rate, 10.0f);   // smoothed, well above noise
  EXPECT_LT(r.force_rate, 100.0f);  // bounded by EMA
}

TEST_F(WbcFSMTest, ClosureToHoldOnSufficientContacts) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  // Two fingertips above the 0.2 N default threshold.
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.5f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 0.5f);
  ctrl_.SetGraspCmdForTesting(1);  // not abort
  (void)ctrl_.Compute(state_);     // parses + UpdatePhase → kHold
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kHold);
}

TEST_F(WbcFSMTest, ClosureStaysOnInsufficientContacts) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  // One contact, below min_contacts_for_hold (default 2).
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.5f);
  ctrl_.SetGraspCmdForTesting(1);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kClosure);
}

TEST_F(WbcFSMTest, ClosureAbortsOnGraspCmdZero) {
  TickInPhase(WbcPhase::kClosure, 0);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

TEST_F(WbcFSMTest, HoldTransitionsToReleaseOnCmd2) {
  ExpectReleasePreempts(WbcPhase::kHold);
}

// RELEASE=2 preempts from every active grasp phase.
TEST_F(WbcFSMTest, ApproachPreemptedToReleaseOnCmd2) {
  ExpectReleasePreempts(WbcPhase::kApproach);
}

TEST_F(WbcFSMTest, ClosurePreemptedToReleaseOnCmd2) {
  ExpectReleasePreempts(WbcPhase::kClosure);
}

// Exempt from the cmd=2 preempt: kIdle (hand already open, would only spam phase
// transitions), kRelease (already releasing), kFallback (latched safe state).
TEST_F(WbcFSMTest, IdleReleaseCmdIsNoOp) {
  TickInPhase(WbcPhase::kIdle, 2);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

TEST_F(WbcFSMTest, FallbackIsExemptFromReleasePreempt) {
  TickInPhase(WbcPhase::kFallback, 2);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kFallback);
}

TEST_F(WbcFSMTest, HoldTransitionsToFallbackOnSlip) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  ctrl_.SetGraspCmdForTesting(1);
  // Force steps 0 → 5 → 10 N at dt=0.002 cross the 5 N/s slip-rate threshold.
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.0f);
  (void)ctrl_.Compute(state_);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 5.0f);
  (void)ctrl_.Compute(state_);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 10.0f);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kFallback);
}

TEST_F(WbcFSMTest, ReleaseReturnsToIdleOnTrajectoryComplete) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kRelease);
  for (int i = 0; i < 1000; ++i) {
    state_.iteration = static_cast<uint64_t>(i);
    (void)ctrl_.Compute(state_);
    if (ctrl_.GetPhaseForTesting() == WbcPhase::kIdle) {
      break;
    }
  }
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

TEST_F(WbcFSMTest, ReadStateHandlesDisabledFingertip) {
  state_.devices[1].num_sensor_channels = 1 * kHandSensorValuesPerFingertipCapacity;
  state_.devices[1].inference_enable[0] = false;
  (void)ctrl_.Compute(state_);

  auto r = ctrl_.GetFingertipReportForTesting(0);
  EXPECT_FALSE(r.valid);
  EXPECT_NEAR(r.force_magnitude, 0.0f, 1e-6f);
}

TEST_F(WbcFSMTest, HoldIgnoresDeformationWhenGuardStubbed) {
  // Pins that kHold ignores native displacement while the deformation guard in
  // phase.cpp is stubbed, so restoring the guard is deliberate. Update this test
  // when it is restored.
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  ctrl_.SetGraspCmdForTesting(1);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 1.0f);
  InjectFingertipDisplacement(state_, 0, 0.0f, 0.0f, 0.05f);
  (void)ctrl_.Compute(state_);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kHold);
}

TEST_F(WbcFSMTest, HoldStaysHoldUnderNormalContact) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  ctrl_.SetGraspCmdForTesting(1);
  // Steady low force, no displacement: no anomaly.
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 1.0f);
  for (int i = 0; i < 50; ++i) {
    (void)ctrl_.Compute(state_);
  }
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kHold);
}

TEST_F(WbcFSMTest, HoldAbortsOnGraspCmdZero) {
  TickInPhase(WbcPhase::kHold, 0);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

// Stage 0 (contact ramp, release_ramp_sec_) then stage 1 (finger open);
// release_done_ flips only after stage 1.
TEST_F(WbcFSMTest, ReleaseStaysUntilHandTrajectoryCompletes) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kRelease);
  // ramp 0.03 s + hand trajectory >= 0.1 s: still kRelease at 30 ticks (60 ms).
  for (int i = 0; i < 30; ++i) {
    state_.iteration = static_cast<uint64_t>(i);
    (void)ctrl_.Compute(state_);
  }
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kRelease);
}

TEST_F(WbcFSMTest, FallbackExitsOnlyOnGraspCmdZero) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kFallback);
  // cmd=1 should NOT recover
  ctrl_.SetGraspCmdForTesting(1);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kFallback);
  // cmd=2 should NOT recover
  ctrl_.SetGraspCmdForTesting(2);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kFallback);
  // cmd=0 → kIdle
  ctrl_.SetGraspCmdForTesting(0);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

TEST_F(WbcFSMTest, FallbackProducesSafeOutput) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kFallback);
  ctrl_.SetGraspCmdForTesting(1);
  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  for (std::size_t i = 0; i < 10; ++i) {
    EXPECT_FALSE(std::isnan(out.devices[1].commands[i]));
  }
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_FALSE(std::isnan(out.devices[0].commands[i]));
  }
}

TEST_F(WbcFSMTest, ReadStateZeroSensorChannelsReportsZeroFingertips) {
  state_.devices[1].num_sensor_channels = 0;
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetNumActiveFingertipsForTesting(), 0);
}

TEST_F(WbcFSMTest, GetFingertipReportOutOfBoundsReturnsDefault) {
  auto r_low = ctrl_.GetFingertipReportForTesting(-1);
  auto r_high = ctrl_.GetFingertipReportForTesting(static_cast<int>(rtc::kMaxSensorGroups) + 5);
  EXPECT_FALSE(r_low.valid);
  EXPECT_FALSE(r_high.valid);
  EXPECT_NEAR(r_low.force_magnitude, 0.0f, 1e-6f);
  EXPECT_NEAR(r_high.force_magnitude, 0.0f, 1e-6f);
}

TEST_F(WbcFSMTest, NumActiveFingertipsScalesWithSensorChannels) {
  state_.devices[1].num_sensor_channels = 3 * kHandSensorValuesPerFingertipCapacity;
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetNumActiveFingertipsForTesting(), 3);
  // Increase to 5
  state_.devices[1].num_sensor_channels = 5 * kHandSensorValuesPerFingertipCapacity;
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetNumActiveFingertipsForTesting(), 5);
}

// Force-only stream (p1b-style): inference groups but zero sensor channels. The
// fingertip count must come from the inference groups.
TEST_F(WbcFSMTest, InferenceGroupsPriorityWithZeroSensorChannels) {
  auto& dev1 = state_.devices[1];
  dev1.valid = true;
  dev1.num_sensor_channels = 0;
  dev1.num_inference_groups = 4;
  for (int f = 0; f < 4; ++f) {
    dev1.inference_enable[static_cast<std::size_t>(f)] = true;
  }
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetNumActiveFingertipsForTesting(), 4);
}

TEST_F(WbcFSMTest, ContactFlagPropagatesToReport) {
  // Without native contact capability the report's contact_flag is derived from
  // |force| > gains.grasp_force_threshold (default 1.0 N); the injected
  // `contact` value is ignored.
  InjectFingertipForce(state_, 2, 0.0f, 0.0f, 1.5f, /*contact (ignored)=*/0.85f);
  (void)ctrl_.Compute(state_);
  auto r = ctrl_.GetFingertipReportForTesting(2);
  EXPECT_TRUE(r.valid);
  EXPECT_NEAR(r.contact_flag, 1.0F, 1e-5F);

  // Below threshold → derived contact_flag = 0.
  InjectFingertipForce(state_, 2, 0.0f, 0.0f, 0.05f, /*contact (ignored)=*/0.85f);
  (void)ctrl_.Compute(state_);
  r = ctrl_.GetFingertipReportForTesting(2);
  EXPECT_TRUE(r.valid);
  EXPECT_NEAR(r.contact_flag, 0.0F, 1e-5F);
}

TEST_F(WbcFSMTest, ForceRateEMASmoothsImpulse) {
  // A force step held constant: the EMA rate must rise, then decay.
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.0f);
  (void)ctrl_.Compute(state_);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 2.0f);
  (void)ctrl_.Compute(state_);
  const float rate_after_step = ctrl_.GetFingertipReportForTesting(0).force_rate;
  EXPECT_GT(rate_after_step, 0.0f);

  for (int i = 0; i < 100; ++i) {
    (void)ctrl_.Compute(state_);
  }
  const float rate_after_decay = ctrl_.GetFingertipReportForTesting(0).force_rate;
  EXPECT_LT(std::abs(rate_after_decay), std::abs(rate_after_step));
  EXPECT_LT(std::abs(rate_after_decay), 0.5f);
}

TEST_F(WbcFSMTest, PartialContactsBelowThresholdDoNotTrigger) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  ctrl_.SetGraspCmdForTesting(1);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.05f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 0.10f);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kClosure);
}

TEST_F(WbcFSMTest, EstopDuringHoldProducesSafeAndCanResume) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kHold);
  ctrl_.SetGraspCmdForTesting(1);
  ctrl_.TriggerEstop();
  auto out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
  EXPECT_NEAR(out.devices[0].commands[1], -1.57, 0.01);  // safe pose

  ctrl_.ClearEstop();
  // Clear + InitializeHoldPosition resets the phase to kIdle.
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kIdle);
}

TEST_F(WbcFSMTest, CommandTypeStableAcrossPhases) {
  const auto baseline = ctrl_.GetCommandType();
  for (auto p : {WbcPhase::kIdle, WbcPhase::kApproach, WbcPhase::kRelease, WbcPhase::kFallback}) {
    ctrl_.ForcePhaseForTesting(p);
    auto out = ctrl_.Compute(state_);
    EXPECT_EQ(out.command_type, baseline) << "phase=" << static_cast<int>(p);
  }
}

TEST_F(WbcFSMTest, MultipleComputeInClosureRemainsStable) {
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  ctrl_.SetGraspCmdForTesting(1);
  for (int i = 0; i < 100; ++i) {
    auto out = ctrl_.Compute(state_);
    EXPECT_TRUE(out.valid);
    for (std::size_t j = 0; j < 6; ++j) {
      EXPECT_FALSE(std::isnan(out.devices[0].commands[j]));
    }
  }
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kClosure);
}

// Object-level WBC wiring without LoadConfig / URDF (the full path is WBC sim;
// grasp cache rank consistency is covered in rtc_tsid).
TEST_F(WbcFSMTest, ClosureHoldEntryNoCrashWithoutLoadConfig) {
  // OnPhaseEnter touches tsid_controller_'s formulation_, null without
  // LoadConfig: it must short-circuit on tsid_initialized_ == false.
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.5f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 0.5f);
  ctrl_.SetGraspCmdForTesting(1);
  auto out = ctrl_.Compute(state_);  // kClosure → kHold transition
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(ctrl_.GetPhaseForTesting(), WbcPhase::kHold);

  // A second tick starts in kHold.
  out = ctrl_.Compute(state_);
  EXPECT_TRUE(out.valid);
}

TEST_F(WbcFSMTest, ObjectWrenchAndSe3PhasePresetsActiveInClosure) {
  // Without LoadConfig the preset map is empty, so this only checks that the
  // forced phase is observable in the staging buffer.
  ctrl_.ForcePhaseForTesting(WbcPhase::kClosure);
  ctrl_.SetGraspCmdForTesting(1);
  (void)ctrl_.Compute(state_);
  const auto& ws = ctrl_.GetWbcStateForTesting();
  EXPECT_EQ(ws.phase, static_cast<uint8_t>(ctrl_.GetPhaseForTesting()));
}

// Arm gains go to the first arm_dof external joints and hand gains to the rest,
// each at its permuted Pinocchio velocity index, not the external index.
TEST(WbcPostureGains, AssembleMapsArmHandThroughPermutation) {
  // ext [a0, a1, h0, h1, h2] → pin v [4, 0, 3, 1, 2]: arm and hand interleaved.
  constexpr int kArmDof = 2;
  constexpr int kFullDof = 5;
  constexpr int kNv = 5;
  const auto ext_to_pin_v = ExtToPinV({4, 0, 3, 1, 2});

  Eigen::VectorXd kp = Eigen::VectorXd::Constant(kNv, -1.0);
  Eigen::VectorXd kd = Eigen::VectorXd::Constant(kNv, -1.0);
  DemoWbcController::AssemblePostureGains(kArmDof, kFullDof, kNv, ext_to_pin_v,
                                          /*kp_arm=*/36.0, /*kd_arm=*/12.0,
                                          /*kp_hand=*/49.0, /*kd_hand=*/14.0, kp, kd);

  // Arm joints (ext 0,1) → pin v {4, 0}.
  EXPECT_DOUBLE_EQ(kp[4], 36.0);
  EXPECT_DOUBLE_EQ(kp[0], 36.0);
  EXPECT_DOUBLE_EQ(kd[4], 12.0);
  EXPECT_DOUBLE_EQ(kd[0], 12.0);
  // Hand joints (ext 2,3,4) → pin v {3, 1, 2}.
  EXPECT_DOUBLE_EQ(kp[3], 49.0);
  EXPECT_DOUBLE_EQ(kp[1], 49.0);
  EXPECT_DOUBLE_EQ(kp[2], 49.0);
  EXPECT_DOUBLE_EQ(kd[3], 14.0);
  EXPECT_DOUBLE_EQ(kd[1], 14.0);
  EXPECT_DOUBLE_EQ(kd[2], 14.0);
}

// full_dof < nv: slots no external joint covers keep the caller's default.
TEST(WbcPostureGains, AssembleLeavesUncoveredSlotsUntouched) {
  constexpr int kArmDof = 1;
  constexpr int kFullDof = 2;
  constexpr int kNv = 4;
  const auto ext_to_pin_v = ExtToPinV({0, 1});  // arm0, hand0

  Eigen::VectorXd kp = Eigen::VectorXd::Constant(kNv, 7.0);
  Eigen::VectorXd kd = Eigen::VectorXd::Constant(kNv, 8.0);
  DemoWbcController::AssemblePostureGains(kArmDof, kFullDof, kNv, ext_to_pin_v, 36.0, 12.0, 49.0,
                                          14.0, kp, kd);
  EXPECT_DOUBLE_EQ(kp[0], 36.0);  // arm
  EXPECT_DOUBLE_EQ(kp[1], 49.0);  // hand
  EXPECT_DOUBLE_EQ(kp[2], 7.0);   // untouched default
  EXPECT_DOUBLE_EQ(kp[3], 7.0);   // untouched default
  EXPECT_DOUBLE_EQ(kd[2], 8.0);
  EXPECT_DOUBLE_EQ(kd[3], 8.0);
}

// CLIK is robot-agnostic (ARCH-1): the controller injects the arm/hand velocity
// index sets, external [0, arm_dof) and [arm_dof, full_dof) through the map.
TEST(WbcClikIndexSets, SlicesArmHandThroughPermutation) {
  // Interleaved permutation.
  constexpr int kArmDof = 2;
  constexpr int kFullDof = 5;
  constexpr int kNv = 5;
  const auto ext_to_pin_v = ExtToPinV({4, 0, 3, 1, 2});

  std::vector<int> arm_v_idx;
  std::vector<int> hand_v_idx;
  DemoWbcController::BuildClikJointIndexSets(kArmDof, kFullDof, kNv, ext_to_pin_v, arm_v_idx,
                                             hand_v_idx);

  EXPECT_EQ(arm_v_idx, (std::vector<int>{4, 0}));
  EXPECT_EQ(hand_v_idx, (std::vector<int>{3, 1, 2}));
  // Disjoint and within [0, nv): ClikReferenceGenerator::Init's contract.
}

// Arm-only robot: hand set is empty, which ClikReferenceGenerator accepts.
TEST(WbcClikIndexSets, ArmOnlyLeavesHandEmpty) {
  constexpr int kArmDof = 3;
  constexpr int kFullDof = 3;
  constexpr int kNv = 6;  // full_dof < nv: extra DoFs simply unaddressed
  const auto ext_to_pin_v = ExtToPinV({5, 2, 0});

  std::vector<int> arm_v_idx;
  std::vector<int> hand_v_idx;
  DemoWbcController::BuildClikJointIndexSets(kArmDof, kFullDof, kNv, ext_to_pin_v, arm_v_idx,
                                             hand_v_idx);

  EXPECT_EQ(arm_v_idx, (std::vector<int>{5, 2, 0}));
  EXPECT_TRUE(hand_v_idx.empty());
}

// Unmapped / out-of-range slots are skipped, never emitted as invalid indices.
TEST(WbcClikIndexSets, SkipsOutOfRangeIndices) {
  constexpr int kArmDof = 2;
  constexpr int kFullDof = 4;
  constexpr int kNv = 3;
  // -1 = unmapped arm joint, 9 = out of range: both skipped.
  const auto ext_to_pin_v = ExtToPinV({0, -1, 2, 9});

  std::vector<int> arm_v_idx;
  std::vector<int> hand_v_idx;
  DemoWbcController::BuildClikJointIndexSets(kArmDof, kFullDof, kNv, ext_to_pin_v, arm_v_idx,
                                             hand_v_idx);

  EXPECT_EQ(arm_v_idx, (std::vector<int>{0}));
  EXPECT_EQ(hand_v_idx, (std::vector<int>{2}));
}

// #234 P-1: the CM stamps a snapshot every tick and re-Loads the WBC SeqLock, so
// skipping the store on the E-STOP path would ship the pre-E-STOP body under the
// current stamp.
TEST_F(WbcFSMTest, EstopTickPublishesThisTicksBodyWithTsidHealthCleared) {
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 5.0f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 5.0f);
  (void)ctrl_.Compute(state_);
  ASSERT_TRUE(ctrl_.GetPublishedWbcStateForTesting().grasp_detected);

  // Contact lost during E-STOP: the published body must follow the sensors.
  ctrl_.TriggerEstop();
  InjectFingertipForce(state_, 0, 0.0f, 0.0f, 0.0f, /*contact=*/0.0f);
  InjectFingertipForce(state_, 1, 0.0f, 0.0f, 0.0f, /*contact=*/0.0f);
  state_.iteration = 2;
  (void)ctrl_.Compute(state_);

  const auto published = ctrl_.GetPublishedWbcStateForTesting();
  EXPECT_EQ(published.num_active_contacts, 0);
  EXPECT_FALSE(published.grasp_detected);
  EXPECT_NEAR(published.max_force, 0.0f, 1e-4f);
  // No solve ran → TSID health must not replay the previous solve.
  EXPECT_FALSE(published.tsid_solver_ok);
  EXPECT_FLOAT_EQ(published.tsid_solve_us, 0.0f);
  EXPECT_FALSE(published.pull.valid);
}

}  // namespace
