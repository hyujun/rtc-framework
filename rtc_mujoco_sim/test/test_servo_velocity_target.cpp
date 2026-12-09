// ── test_servo_velocity_target.cpp ───────────────────────────────────────────
// The pd_feedforward servo's velocity target (JointCommand.velocities).
//
// The affine servo the gain lane installs is kp (ctrl - q) - kd dq. With a
// velocity target v_t it is kp (ctrl - q) + kd (v_t - dq): the lane writes
// kd v_t into the actuator's constant bias term, so the target's share is an
// actuator force like the rest of the servo and the actuator's force limits
// bound the sum. What is pinned here:
//   - the target adds exactly kd v_t to the servo's force
//   - it is not sticky: a command without one, or one the lane does not take
//     (no gains with it, the wrong size), leaves 0
//   - only kPdFeedforward takes it: position and torque modes leave 0
//   - an actuator force limit clips the servo with the target in it
// ──────────────────────────────────────────────────────────────────────────────
#include "rtc_mujoco_sim/mujoco_simulator.hpp"
#include "sim_config_fixture.hpp"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cstddef>
#include <vector>

#ifndef MOTOR_ARM_MJCF_PATH
#error "MOTOR_ARM_MJCF_PATH must be defined by CMake"
#endif
#ifndef SERVO_ARM_CTRL_LIMITED_MJCF_PATH
#error "SERVO_ARM_CTRL_LIMITED_MJCF_PATH must be defined by CMake"
#endif

namespace rtc {
namespace {

using Mode = JointControlMode;

// Asymmetric across the joints and opposite in sign, so a lane that mixed the
// joints up, or dropped a sign, lands on different numbers.
const std::vector<double> kKp{40.0, 20.0};
const std::vector<double> kKd{2.0, 1.0};
const std::vector<double> kTarget{0.4, -0.3};
const std::vector<double> kFeedforward{0.0, 0.0};
const std::vector<double> kVelocity{1.5, -2.0};

MuJoCoSimulator::Config MakeArmConfig() {
  auto cfg = test::HeadlessConfig(MOTOR_ARM_MJCF_PATH, 10.0);
  cfg.groups.push_back(test::RobotGroup("arm", {"j1", "j2"}));
  return cfg;
}

// The constant bias term of actuator `act` as the model holds it now.
double Bias0(const MuJoCoSimulator& sim, int act) {
  return sim.GetModel()->actuator_biasprm[act * mjNBIAS + 0];
}

TEST(ServoVelocityTarget, AddsKdTimesTheTargetToTheServo) {
  // Two simulators from the same state, one step each: the only difference is
  // the target, so the force differs by kd v_t and nothing else.
  MuJoCoSimulator plain(MakeArmConfig());
  MuJoCoSimulator with(MakeArmConfig());
  ASSERT_TRUE(plain.Initialize());
  ASSERT_TRUE(with.Initialize());

  plain.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd);
  with.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd, kVelocity);
  plain.StepForTest();
  with.StepForTest();

  for (std::size_t i = 0; i < kTarget.size(); ++i) {
    const double added = with.GetActuatorForceForTest(0, i) - plain.GetActuatorForceForTest(0, i);
    EXPECT_NEAR(added, kKd[i] * kVelocity[i], 1e-9) << "joint " << i;
    EXPECT_DOUBLE_EQ(Bias0(with, static_cast<int>(i)), kKd[i] * kVelocity[i]) << "joint " << i;
  }
}

TEST(ServoVelocityTarget, IsNotSticky) {
  MuJoCoSimulator sim(MakeArmConfig());
  ASSERT_TRUE(sim.Initialize());

  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd, kVelocity);
  sim.StepForTest();
  ASSERT_DOUBLE_EQ(Bias0(sim, 1), kKd[1] * kVelocity[1]);

  // The next command carries gains but no target: 0, though the gains stay.
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd);
  sim.StepForTest();
  EXPECT_DOUBLE_EQ(Bias0(sim, 0), 0.0);
  EXPECT_DOUBLE_EQ(Bias0(sim, 1), 0.0);
  EXPECT_DOUBLE_EQ(sim.GetModel()->actuator_biasprm[1 * mjNBIAS + 2], -kKd[1]);

  // Set again, then a command without gains (a hold): 0 again.
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd, kVelocity);
  sim.StepForTest();
  ASSERT_NE(Bias0(sim, 0), 0.0);
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, {}, {});
  sim.StepForTest();
  EXPECT_DOUBLE_EQ(Bias0(sim, 0), 0.0);
}

TEST(ServoVelocityTarget, IsTakenOnlyWithGainsAndAValuePerJoint) {
  MuJoCoSimulator sim(MakeArmConfig());
  ASSERT_TRUE(sim.Initialize());
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd);
  sim.StepForTest();

  // Without gains in the same command.
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, {}, {}, kVelocity);
  sim.StepForTest();
  EXPECT_DOUBLE_EQ(Bias0(sim, 0), 0.0);

  // One value short.
  sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd, {kVelocity[0]});
  sim.StepForTest();
  EXPECT_DOUBLE_EQ(Bias0(sim, 0), 0.0);
}

TEST(ServoVelocityTarget, OnlyPdFeedforwardTakesIt) {
  for (const Mode mode : {Mode::kPosition, Mode::kTorque}) {
    MuJoCoSimulator sim(MakeArmConfig());
    ASSERT_TRUE(sim.Initialize());
    sim.StageCommand(0, Mode::kPdFeedforward, kTarget, kFeedforward, kKp, kKd, kVelocity);
    sim.StepForTest();
    ASSERT_NE(Bias0(sim, 0), 0.0);

    sim.StageCommand(0, mode, kTarget, kFeedforward, kKp, kKd, kVelocity);
    sim.StepForTest();
    EXPECT_DOUBLE_EQ(Bias0(sim, 0), 0.0) << static_cast<int>(mode);
    EXPECT_DOUBLE_EQ(Bias0(sim, 1), 0.0) << static_cast<int>(mode);
  }
}

TEST(ServoVelocityTarget, TheActuatorForceLimitBoundsTheServoWithIt) {
  // a_vel (joint j2) carries forcerange +-30. With kp 0 and the joint at rest
  // the servo is kd v_t alone, 10 * 5 = 50: the actuator gives 30.
  auto cfg = test::HeadlessConfig(SERVO_ARM_CTRL_LIMITED_MJCF_PATH, 10.0);
  cfg.groups.push_back(test::RobotGroup("arm", {"j1", "j2", "j3"}));
  MuJoCoSimulator sim(std::move(cfg));
  ASSERT_TRUE(sim.Initialize());
  ASSERT_EQ(sim.GetModel()->actuator_forcelimited[1], 1);
  ASSERT_DOUBLE_EQ(sim.GetModel()->actuator_forcerange[1 * 2 + 1], 30.0);

  const std::vector<double> zero{0.0, 0.0, 0.0};
  sim.StageCommand(0, Mode::kPdFeedforward, zero, zero, zero, {0.0, 10.0, 0.0}, {0.0, 5.0, 0.0});
  sim.StepForTest();

  EXPECT_DOUBLE_EQ(Bias0(sim, 1), 50.0);
  EXPECT_DOUBLE_EQ(sim.GetActuatorForceForTest(0, 1), 30.0);
}

}  // namespace
}  // namespace rtc
