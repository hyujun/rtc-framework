// ── test_reset_settle.cpp ────────────────────────────────────────────────────
// `settle_steps` — close a kinematic loop before the first published state
// (#991).
//
// WHY THIS EXISTS. Start and reset place the command joints only. In a
// closed-loop scene whose initial_qpos is not the qpos0 assembly, the passive
// joints stay at qpos0 and the loop starts open. The equality then shuts it in
// the first few steps, and every joint carries a velocity spike in the first
// samples a controller sees. settle_steps steps the scene with the actuators
// held, zeroes qvel and puts the clock back at 0 before the first publish.
//
// WHAT MAKES THESE ASSERTIONS BITE. The criterion is the largest |qvel| over
// every dof in the first kWatchSteps steps under the hold — not the first
// sample, which reads qvel = 0 with or without a settle (the reset clears
// it). Every settle case runs next to the same scene with settle_steps 0,
// and that control must exceed the same bound: a fixture whose loop never
// opened would pass the settle cases vacuously. The loop residual is computed
// from the fixture's geometry, independent of MuJoCo's equality.
// ──────────────────────────────────────────────────────────────────────────────
#include "rtc_mujoco_sim/mujoco_simulator.hpp"
#include "sim_config_fixture.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#ifndef CLOSURE_MJCF_PATH
#error "CLOSURE_MJCF_PATH must be defined by CMake"
#endif

namespace rtc {
namespace {

// Fixture values, mirrored so a change to the MJCF fails loudly.
constexpr std::size_t kNq = 3;  // crank, coupler, rocker
constexpr double kCrankLen = 0.1;
constexpr double kCouplerLen = 0.2;
constexpr double kGroundLen = 0.2;
constexpr double kCrank = 0.5;  // initial_qpos and the `assembled` keyframe

constexpr double kQvelBound = 0.1;   // rad/s, #991 acceptance
constexpr int kWatchSteps = 100;     // 0.2 s at the fixture's 2 ms
constexpr int kSettle = 250;         // 0.5 s (one substep per step here)
constexpr double kLoopTol = 1e-3;    // m
constexpr double kBranchTol = 1e-2;  // rad

MuJoCoSimulator::Config MakeClosureConfig(int settle_steps, bool yaml_initial_qpos = true) {
  auto cfg = test::HeadlessConfig(CLOSURE_MJCF_PATH, 10.0);
  cfg.groups.push_back(test::RobotGroup("arm", {"j_crank"}));
  if (yaml_initial_qpos) {
    cfg.groups[0].initial_qpos = {kCrank};
  }
  cfg.settle_steps = settle_steps;
  return cfg;
}

// Distance between the coupler tip and the rocker tip — what the equality
// holds at zero — from the parallelogram's geometry.
double LoopGap(const std::vector<double>& q) {
  const double cx = -kCrankLen * std::sin(q[0]) + kCouplerLen * std::cos(q[0] + q[1]);
  const double cy = kCrankLen * std::cos(q[0]) + kCouplerLen * std::sin(q[0] + q[1]);
  const double rx = kGroundLen - kCrankLen * std::sin(q[2]);
  const double ry = kCrankLen * std::cos(q[2]);
  return std::hypot(cx - rx, cy - ry);
}

double MaxAbs(const std::vector<double>& v) {
  double m = 0.0;
  for (const double x : v) {
    m = std::max(m, std::abs(x));
  }
  return m;
}

// The largest |qvel| over every dof in the next kWatchSteps steps. No command
// is sent, so ctrl stays at initial_qpos: the hold the start and reset leave.
double MaxQvelOverWatch(MuJoCoSimulator& sim) {
  double m = MaxAbs(sim.GetQvelForTest());
  for (int i = 0; i < kWatchSteps; ++i) {
    sim.StepForTest();
    m = std::max(m, MaxAbs(sim.GetQvelForTest()));
  }
  return m;
}

// Takes the scene away from its start, so the reset that follows has
// something to undo: the crank driven to another angle drags the loop along.
void MoveAway(MuJoCoSimulator& sim) {
  for (int i = 0; i < 200; ++i) {
    sim.SetCommand(0, {-0.4});
    sim.StepForTest();
  }
  ASSERT_GT(std::abs(sim.GetQposForTest()[0] - kCrank), 0.3)
      << "positive control: the crank never left the start";
}

// Closed on the parallelogram branch (θ, −θ, θ) the fixture is drawn for —
// LoopGap alone also accepts the crossed one.
void ExpectAssembled(const std::vector<double>& q) {
  ASSERT_EQ(q.size(), kNq);
  EXPECT_LT(LoopGap(q), kLoopTol);
  EXPECT_NEAR(q[0], kCrank, kBranchTol);
  EXPECT_NEAR(q[1], -kCrank, kBranchTol);
  EXPECT_NEAR(q[2], kCrank, kBranchTol);
}

// ── Initialize ─────────────────────────────────────────────────────────────

TEST(ResetSettle, StartWithoutSettleOpensTheLoop) {
  MuJoCoSimulator sim(MakeClosureConfig(0));
  ASSERT_TRUE(sim.Initialize());
  const auto q = sim.GetQposForTest();
  ASSERT_EQ(q.size(), kNq);
  EXPECT_GT(LoopGap(q), 0.02) << "the fixture must start with its loop open";
  EXPECT_GT(MaxQvelOverWatch(sim), kQvelBound)
      << "control: the loop closing must show as a velocity spike";
}

TEST(ResetSettle, StartWithSettleIsClosedAndAtRest) {
  MuJoCoSimulator sim(MakeClosureConfig(kSettle));
  ASSERT_TRUE(sim.Initialize());
  ExpectAssembled(sim.GetQposForTest());
  EXPECT_EQ(MaxAbs(sim.GetQvelForTest()), 0.0);
  // The settle is not part of the episode.
  EXPECT_EQ(sim.GetDataTimeForTest(), 0.0);
  EXPECT_EQ(sim.StepCount(), 0U);
  EXPECT_LT(MaxQvelOverWatch(sim), kQvelBound);
}

// ── HandleReset ────────────────────────────────────────────────────────────

TEST(ResetSettle, ResetWithSettleIsClosedAndAtRest) {
  MuJoCoSimulator sim(MakeClosureConfig(kSettle));
  ASSERT_TRUE(sim.Initialize());
  MoveAway(sim);

  sim.ResetForTest();
  ExpectAssembled(sim.GetQposForTest());
  EXPECT_EQ(MaxAbs(sim.GetQvelForTest()), 0.0);
  EXPECT_EQ(sim.GetDataTimeForTest(), 0.0);
  EXPECT_EQ(sim.SimTimeSec(), 0.0);
  EXPECT_LT(MaxQvelOverWatch(sim), kQvelBound);
}

TEST(ResetSettle, ResetWithoutSettleOpensTheLoop) {
  MuJoCoSimulator sim(MakeClosureConfig(0));
  ASSERT_TRUE(sim.Initialize());
  MoveAway(sim);

  sim.ResetForTest();
  EXPECT_GT(LoopGap(sim.GetQposForTest()), 0.02);
  EXPECT_GT(MaxQvelOverWatch(sim), kQvelBound);
}

// The same settled start every time: the settle is deterministic, so a reset
// stays a repeat of the same experiment.
TEST(ResetSettle, SettledStartIsTheSameAtStartAndAfterEveryReset) {
  MuJoCoSimulator sim(MakeClosureConfig(kSettle));
  ASSERT_TRUE(sim.Initialize());
  const auto start = sim.GetQposForTest();
  for (int round = 0; round < 2; ++round) {
    MoveAway(sim);
    sim.ResetForTest();
    ASSERT_EQ(sim.GetQposForTest(), start) << "round " << round;
  }
}

// ── settle_steps 0 is the historical start ─────────────────────────────────

// The default is no settle. With it, the code path is the historical one
// behind a single `settle_steps > 0` gate, so bit-identity with the old start
// rests on that gate and on every pre-existing test passing unchanged. What
// this adds: the default value itself, and that an explicit 0 runs the same
// as the default through start, steps and a reset.
TEST(ResetSettle, DefaultIsNoSettleAndZeroRunsAsTheDefault) {
  auto def_cfg = MakeClosureConfig(0);
  def_cfg.settle_steps = MuJoCoSimulator::Config{}.settle_steps;
  ASSERT_EQ(def_cfg.settle_steps, 0) << "the default must be no settle";
  MuJoCoSimulator a(std::move(def_cfg));
  MuJoCoSimulator b(MakeClosureConfig(0));
  ASSERT_TRUE(a.Initialize());
  ASSERT_TRUE(b.Initialize());

  const auto same = [&](const char* when) {
    EXPECT_EQ(a.GetQposForTest(), b.GetQposForTest()) << when;
    EXPECT_EQ(a.GetQvelForTest(), b.GetQvelForTest()) << when;
    EXPECT_EQ(a.GetDataTimeForTest(), b.GetDataTimeForTest()) << when;
  };
  same("start");
  for (int i = 0; i < 50; ++i) {
    a.StepForTest();
    b.StepForTest();
  }
  same("after steps");
  a.ResetForTest();
  b.ResetForTest();
  same("after reset");
}

// ── reset_keyframe ─────────────────────────────────────────────────────────

// A keyframe that carries the assembled pose needs no settle: the loop is
// closed from the first step. And a settle on top of it still holds.
TEST(ResetSettle, AssembledKeyframeNeedsNoSettleAndToleratesOne) {
  for (const int settle : {0, kSettle}) {
    auto cfg = MakeClosureConfig(settle, /*yaml_initial_qpos=*/false);
    cfg.reset_keyframe = "assembled";
    MuJoCoSimulator sim(std::move(cfg));
    ASSERT_TRUE(sim.Initialize()) << "settle " << settle;
    const auto key = sim.GetKeyQposForTest("assembled");
    ASSERT_EQ(key.size(), kNq) << "fixture keyframe not found";
    EXPECT_LT(LoopGap(key), 1e-9) << "the keyframe must be the assembled pose";

    EXPECT_LT(LoopGap(sim.GetQposForTest()), kLoopTol) << "settle " << settle;
    EXPECT_LT(MaxQvelOverWatch(sim), kQvelBound) << "settle " << settle << ", start";

    MoveAway(sim);
    sim.ResetForTest();
    EXPECT_LT(LoopGap(sim.GetQposForTest()), kLoopTol) << "settle " << settle;
    EXPECT_LT(MaxQvelOverWatch(sim), kQvelBound) << "settle " << settle << ", reset";
  }
}

// ── Guards ─────────────────────────────────────────────────────────────────

// In torque or pd_feedforward mode ctrl = initial_qpos is not a hold: the
// settle is skipped and the reset is the historical one (loop open, qvel 0).
TEST(ResetSettle, NonPositionModesSkipTheSettle) {
  for (const auto mode : {JointControlMode::kTorque, JointControlMode::kPdFeedforward}) {
    MuJoCoSimulator sim(MakeClosureConfig(kSettle));
    ASSERT_TRUE(sim.Initialize());
    sim.SetControlMode(0, mode);
    for (int i = 0; i < 5; ++i) {
      sim.SetCommand(0, {0.0});
      sim.StepForTest();
    }
    sim.ResetForTest();
    const auto q = sim.GetQposForTest();
    ASSERT_EQ(q.size(), kNq);
    const int m = static_cast<int>(mode);
    EXPECT_DOUBLE_EQ(q[0], kCrank) << "mode " << m;
    EXPECT_EQ(q[1], 0.0) << "mode " << m << ": a passive joint moved, the settle ran";
    EXPECT_EQ(q[2], 0.0) << "mode " << m << ": a passive joint moved, the settle ran";
  }
}

// The hold is the group's own servo: the YAML gains a group starts with are
// installed by the first physics-step preparation, and the settle must run
// on them, not on the gains the XML compiled to.
TEST(ResetSettle, SettleHoldsOnTheGroupsServoGains) {
  constexpr double kYamlKp = 20.0;
  auto cfg = MakeClosureConfig(kSettle);
  cfg.use_yaml_servo_gains = true;
  cfg.servo_kp = {kYamlKp};
  cfg.servo_kd = {0.5};
  MuJoCoSimulator sim(std::move(cfg));
  ASSERT_TRUE(sim.Initialize());
  EXPECT_DOUBLE_EQ(sim.GetActuatorGainForTest(0, 0), kYamlKp) << "the settle ran on the XML gains";
  EXPECT_LT(LoopGap(sim.GetQposForTest()), kLoopTol);
}

TEST(ResetSettle, NegativeFailsInitialize) {
  MuJoCoSimulator sim(MakeClosureConfig(-1));
  EXPECT_FALSE(sim.Initialize());
}

}  // namespace
}  // namespace rtc
