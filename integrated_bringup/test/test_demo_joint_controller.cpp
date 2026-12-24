// DemoJointController grasp-detection unit tests: force-derived detection,
// fingertip-count derivation, ToF sensor-lane gate, grasp_controller_type
// branches. No real URDF (empty urdf_path; the arm FK is guarded), so arm and
// task-space output are not asserted here.

#include "csv_log_fixture.hpp"
#include "integrated_bringup/controllers/demo_joint_controller.hpp"
#include "integrated_bringup/controllers/hand_sensor_layout.hpp"
#include "integrated_bringup/support/controller_log_registration.hpp"
#include "integrated_bringup/support/virtual_tcp_params.hpp"
#include <rtc_msgs/msg/robot_target.hpp>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <string>

namespace {

using integrated_bringup::DemoJointController;
using integrated_bringup::kHandInferenceValuesPerFingertipCapacity;
using integrated_bringup::kHandSensorValuesPerFingertipCapacity;
using rtc::ControllerOutput;
using rtc::ControllerState;

// Arm 6 joints, hand 10, both valid and at zero.
ControllerState MakeState(double dt = 0.002) {
  ControllerState state{};
  state.num_devices = 2;
  state.dt = dt;
  state.iteration = 1;

  auto& dev0 = state.devices[0];
  dev0.num_channels = 6;
  dev0.valid = true;

  auto& dev1 = state.devices[1];
  dev1.num_channels = 10;
  dev1.valid = true;

  return state;
}

// Fingertip force (Fz) + native-contact slot. The count fields
// (num_inference_groups / num_sensor_channels) are each test's to set.
void SetFingertipForce(ControllerState& s, int f, float fz, float contact = 0.0f) {
  auto& dev1 = s.devices[1];
  dev1.inference_enable[static_cast<std::size_t>(f)] = true;
  const int base = f * static_cast<int>(kHandInferenceValuesPerFingertipCapacity);
  dev1.inference_data[static_cast<std::size_t>(base)] = contact;   // native contact (slot 0)
  dev1.inference_data[static_cast<std::size_t>(base + 1)] = 0.0f;  // Fx
  dev1.inference_data[static_cast<std::size_t>(base + 2)] = 0.0f;  // Fy
  dev1.inference_data[static_cast<std::size_t>(base + 3)] = fz;    // Fz
}

// Force-only stream: inference groups, no raw sensor lane.
void SetForceOnlyLane(ControllerState& s, int groups = 2) {
  s.devices[1].num_inference_groups = groups;
  s.devices[1].num_sensor_channels = 0;
}

void SetPairForce(ControllerState& s, float fz) {
  SetFingertipForce(s, 0, fz);
  SetFingertipForce(s, 1, fz);
}

// n ticks numbered first, first+1, ...
void TickFrom(DemoJointController& ctrl, ControllerState& s, int first, int n) {
  for (int i = 0; i < n; ++i) {
    s.iteration = static_cast<uint64_t>(first + i);
    (void)ctrl.Compute(s);
  }
}

void SetHandMode(DemoJointController& ctrl, integrated_bringup::GraspHandMode mode) {
  auto g = ctrl.get_gains();
  g.grasp_hand_mode = mode;
  ctrl.set_gains(g);
}

rclcpp_lifecycle::State InactiveState() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

constexpr auto kSuccess = rtc::RTControllerInterface::CallbackReturn::SUCCESS;
constexpr auto kIdlePhase = static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle);

class JointGraspTest : public ::testing::Test {
 protected:
  DemoJointController ctrl_{""};
  ControllerState state_ = MakeState();

  void SetUp() override {
    // First Compute() runs self-init (fallback DoF, hold-trajectory seeding).
    (void)ctrl_.Compute(state_);
  }
};

// ── Fingertip-count derivation + force-only detection ──────────────────────

// p1b real-hw shape: force-only lane, native contact_flag=0. Detection falls back
// to |F| > grasp_force_threshold and derives a binary contact_flag.
TEST_F(JointGraspTest, ForceOnlyFallbackDetectsContactWithZeroContactFlag) {
  SetForceOnlyLane(state_);
  SetFingertipForce(state_, 0, 5.0f, /*contact=*/0.0f);
  SetFingertipForce(state_, 1, 5.0f, /*contact=*/0.0f);
  (void)ctrl_.Compute(state_);

  const auto& gs = ctrl_.GetGraspStateForTesting();
  EXPECT_EQ(gs.num_fingertips, 2);
  EXPECT_EQ(gs.num_active_contacts, 2);
  EXPECT_TRUE(gs.grasp_detected);
  EXPECT_NEAR(gs.force_magnitude[0], 5.0f, 1e-4f);
  // Derived flag, although the raw native slot was 0.
  EXPECT_NEAR(gs.contact_flag[0], 1.0f, 1e-5f);
  EXPECT_NEAR(gs.contact_flag[1], 1.0f, 1e-5f);
}

// Mock shape: no inference groups, count derived from the sensor-channel stride
// (num_inference_groups is preferred when present).
TEST_F(JointGraspTest, ChannelStrideFallbackStillWorks) {
  state_.devices[1].num_inference_groups = 0;
  state_.devices[1].num_sensor_channels =
      2 * static_cast<int>(kHandSensorValuesPerFingertipCapacity);
  SetPairForce(state_, 5.0f);
  (void)ctrl_.Compute(state_);

  const auto& gs = ctrl_.GetGraspStateForTesting();
  EXPECT_EQ(gs.num_fingertips, 2);
  EXPECT_EQ(gs.num_active_contacts, 2);
  EXPECT_TRUE(gs.grasp_detected);
}

// Neither lane populated → zero fingertips, no grasp, no crash.
TEST_F(JointGraspTest, ZeroChannelsZeroGroupsReportsZeroFingertips) {
  SetForceOnlyLane(state_, 0);
  (void)ctrl_.Compute(state_);

  const auto& gs = ctrl_.GetGraspStateForTesting();
  EXPECT_EQ(gs.num_fingertips, 0);
  EXPECT_EQ(gs.num_active_contacts, 0);
  EXPECT_FALSE(gs.grasp_detected);
}

// ── ToF snapshot sensor-lane gate ──────────────────────────────────────────

// Gated by the sensor-lane fingertip count, not the inference-group count, so a
// force-only stream never publishes a junk snapshot. (hand_handle_ is null here,
// so the gate counter is the observable contract.)
TEST_F(JointGraspTest, ToFSnapshotGateUsesSensorLaneCount) {
  SetForceOnlyLane(state_, 4);
  for (int f = 0; f < 4; ++f) {
    state_.devices[1].inference_enable[static_cast<std::size_t>(f)] = true;
  }
  (void)ctrl_.Compute(state_);

  EXPECT_EQ(ctrl_.GetGraspStateForTesting().num_fingertips, 4);
  EXPECT_EQ(ctrl_.GetNumSensorFingertipsForTesting(), 0);
  EXPECT_FALSE(ctrl_.GetToFSnapshotForTesting().populated);

  // With a sensor lane the counter tracks the channel stride.
  state_.devices[1].num_sensor_channels =
      4 * static_cast<int>(kHandSensorValuesPerFingertipCapacity);
  (void)ctrl_.Compute(state_);
  EXPECT_EQ(ctrl_.GetNumSensorFingertipsForTesting(), 4);
}

// ── grasp_controller_type branch behaviour ─────────────────────────────────

// Hand at 0.3 → 0.8 with contact: "none" passes the trajectory through,
// "contact_stop" freezes at the current position.
namespace {
constexpr double kHandStart = 0.3;
constexpr double kHandGoal = 0.8;

// Hand at kHandStart and commanded to kHandGoal, by default with 2 tips in firm
// contact.
void PrimeHandMotion(DemoJointController& ctrl, ControllerState& state, bool contact = true) {
  for (int i = 0; i < 10; ++i) {
    state.devices[1].positions[static_cast<std::size_t>(i)] = kHandStart;
  }
  SetForceOnlyLane(state);
  if (contact) {
    SetPairForce(state, 5.0f);
  }

  std::array<double, 10> tgt{};
  tgt.fill(kHandGoal);
  ctrl.SetDeviceTarget(1, tgt);
}

ControllerOutput RunHandTicks(DemoJointController& ctrl, ControllerState& state, int n) {
  ControllerOutput out{};
  for (int i = 0; i < n; ++i) {
    state.iteration = static_cast<uint64_t>(i + 2);
    out = ctrl.Compute(state);
  }
  return out;
}

// 0.5 N/s creep on both tips at 500 Hz, iterations continuing from 2. The
// stiffness estimator samples only while force changes.
void CreepForce(DemoJointController& ctrl, ControllerState& state, int ticks) {
  for (int i = 0; i < ticks; ++i) {
    SetPairForce(state, 0.5F + 0.001F * static_cast<float>(i));
    state.iteration = static_cast<uint64_t>(i + 2);
    (void)ctrl.Compute(state);
  }
}
}  // namespace

TEST_F(JointGraspTest, NoneTypeSkipsHandIntervention) {
  ctrl_.SetGraspControllerTypeForTesting("none");
  PrimeHandMotion(ctrl_, state_);
  // 300 ticks × 2 ms = 0.6 s > trajectory duration (~0.5 s): motion completes.
  auto out = RunHandTicks(ctrl_, state_, 300);

  // "none" does not suppress GraspState publishing.
  EXPECT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  // No freeze.
  EXPECT_GT(out.devices[1].commands[0], 0.5);
}

// The mode reaches the tick through the Gains SeqLock snapshot (B-1 RT handoff).
// Storage half: writers store where the tick reads. Behaviour half: needs a
// non-default mode, since contact_stop is what an ignored field leaves behind.
TEST_F(JointGraspTest, GraspModeTravelsThroughTheGainsSnapshot) {
  ctrl_.SetGraspControllerTypeForTesting("force_pi");
  EXPECT_EQ(ctrl_.get_gains().grasp_hand_mode, integrated_bringup::GraspHandMode::kForcePi);
  ctrl_.SetGraspControllerTypeForTesting("contact_stop");
  EXPECT_EQ(ctrl_.get_gains().grasp_hand_mode, integrated_bringup::GraspHandMode::kContactStop);

  // Behaviour half: PUBLIC gains path only, away from the default.
  auto g = ctrl_.get_gains();
  g.grasp_hand_mode = integrated_bringup::GraspHandMode::kNone;
  ctrl_.set_gains(g);
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);
  // A tick that ignored the Gains field would freeze the hand at 0.3.
  ASSERT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  EXPECT_GT(out.devices[1].commands[0], 0.5);
}

TEST_F(JointGraspTest, ContactStopFreezesHandAtCurrentPosition) {
  // Default grasp_controller_type is "contact_stop".
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);

  EXPECT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  // Held at the measured position; the hold LPF has unit DC gain.
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
}

// #162 latch: the hold persists after contact is lost, until an explicit release.
TEST_F(JointGraspTest, ContactStopLatchHoldsAfterContactLost) {
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 100);  // engage + latch

  SetPairForce(state_, 0.0f);  // contact gone, no release command
  auto out = RunHandTicks(ctrl_, state_, 300);

  EXPECT_FALSE(ctrl_.GetGraspStateForTesting().grasp_detected);
  // Latched: no snap to the 0.8 goal.
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3);
  EXPECT_LT(out.devices[1].commands[0], 0.5);
}

// #162 release gate: infers release intent from the goal direction and drops the
// latch even while contact persists.
TEST_F(JointGraspTest, ContactStopReleaseGateClearsLatch) {
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 100);  // latched at ~0.3, contact still 5 N

  // Opening motion satisfying every gate (idx {1,4,7}, signs {+1,-1,-1}).
  std::array<double, 10> open{};
  open.fill(kHandStart);
  open[1] = kHandStart + 0.3;  // sign +1 → target > actual ⇒ loosening
  open[4] = kHandStart - 0.3;  // sign -1 → target < actual ⇒ loosening
  open[7] = kHandStart - 0.3;  // sign -1 → target < actual ⇒ loosening
  ctrl_.SetDeviceTarget(1, open);
  auto out = RunHandTicks(ctrl_, state_, 300);

  // Latch dropped: gated joints track the opening trajectory off the hold.
  EXPECT_GT(out.devices[1].commands[1], kHandStart + 0.1);
  EXPECT_LT(out.devices[1].commands[4], kHandStart - 0.1);
}

// #162 the latched hold is the LPF output, not the raw measured position.
TEST_F(JointGraspTest, ContactStopHoldUsesFilteredPosition) {
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 200);  // filter settled to 0.3, latched

  // Object pushes finger 0 with contact present.
  state_.devices[1].positions[0] = 0.5;
  auto out = RunHandTicks(ctrl_, state_, 3);  // a few ticks of the step

  // LPF lag: moved off 0.3, not yet at 0.5.
  EXPECT_GT(out.devices[1].commands[0], kHandStart + 1e-4);
  EXPECT_LT(out.devices[1].commands[0], 0.5 - 1e-3);
}

// ── "contact_stop never runs the PI law" — at the compute level ─────────────
//
// ComputeControl must own this guarantee itself, even with the PI controller
// built: a non-null grasp_controller_ must not decide the branch.
namespace {
// Builds the Force-PI controller: whitelisted type AND a `force_pi_grasp` block
// (BuildGraspController ANDs them). arm_dof and arm_safe_position match
// MakeState's 6 channels (#340). No installed YAML is read.
const char* const kForcePiYaml = R"(
arm_dof: 6
estop:
  arm_safe_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
fsm:
  contact_stop_release_eps: 0.005
grasp_controller_type: "force_pi"
force_pi_grasp:
  f_target: 2.5
  fingers:
    thumb:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    index:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    middle:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
)";

class JointForcePiBuiltTest : public ::testing::Test {
 protected:
  DemoJointController ctrl_{""};
  ControllerState state_ = MakeState();

  // Mode from the FIRST tick. Overridable because some published grasp fields
  // are FSM latches: "never published" differs from "published, then switched".
  virtual integrated_bringup::GraspHandMode InitialMode() const {
    return integrated_bringup::GraspHandMode::kForcePi;
  }

  void SetUp() override {
    ctrl_.SetControlRate(1.0 / 0.002);
    ctrl_.LoadConfig(YAML::Load(kForcePiYaml));
    // Precondition: without a built PI controller every assertion below would
    // pass for the wrong reason.
    ASSERT_EQ(ctrl_.get_gains().grasp_hand_mode, integrated_bringup::GraspHandMode::kForcePi);
    SetHandMode(ctrl_, InitialMode());
    (void)ctrl_.Compute(state_);
  }
};

class JointContactStopWithPiBuiltTest : public JointForcePiBuiltTest {
 protected:
  integrated_bringup::GraspHandMode InitialMode() const override {
    return integrated_bringup::GraspHandMode::kContactStop;
  }
};
}  // namespace

// Control arm: under force_pi the freeze must NOT run; the FSM sits in kIdle, so
// the trajectory reaches its goal. target_force (2.5 from the YAML) is the PI
// branch's fingerprint in the published state.
TEST_F(JointForcePiBuiltTest, ForcePiModeSkipsTheFreezeAndPublishesPiDiagnostics) {
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);

  ASSERT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  EXPECT_GT(out.devices[1].commands[0], 0.5) << "contact_stop freeze ran under force_pi";
  EXPECT_NEAR(ctrl_.GetGraspStateForTesting().grasp_target_force, 2.5F, 1e-5F);
}

// The pin: same built PI controller, mode moved to contact_stop. The hand must
// freeze, which only the `else if` branch does.
TEST_F(JointForcePiBuiltTest, ContactStopModeFreezesEvenWhenThePiControllerExists) {
  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kContactStop);

  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);

  ASSERT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
}

// Other consumer of the mode: FillLogOutput reads grasp_hand_mode_cached_, not
// the Gains snapshot, so publishing is asserted separately. contact_stop from
// tick 1 because these fields are FSM latches a force_pi tick would leave stale.
TEST_F(JointContactStopWithPiBuiltTest, ContactStopModePublishesNoPiDiagnostics) {
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 300);

  const auto& gs = ctrl_.GetGraspStateForTesting();
  EXPECT_NEAR(gs.grasp_target_force, 0.0F, 1e-9F)
      << "PI target force published while the PI law was not running";
  EXPECT_EQ(gs.grasp_phase, 0U);
  for (std::size_t f = 0; f < 3; ++f) {
    EXPECT_NEAR(gs.finger_s[f], 0.0F, 1e-9F) << "finger " << f;
  }
}

// The config-time shape (contact_stop from tick 1) of the freeze; the test above
// covers the runtime switch.
TEST_F(JointContactStopWithPiBuiltTest, ContactStopFromTheFirstTickStillFreezes) {
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);

  ASSERT_TRUE(ctrl_.GetGraspStateForTesting().grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
}

// ── Mode-switch race closure (B-4a) ─────────────────────────────────────────

// The latch mirror the non-RT quiet gate reads. No command assertion can see a
// tick that freezes but never mirrors.
TEST_F(JointContactStopWithPiBuiltTest, LatchMirrorTracksTheLatchForTheQuietGate) {
  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting()) << "mirror set before any contact";

  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 100);
  EXPECT_TRUE(ctrl_.GetContactLatchedMirrorForTesting())
      << "hold engaged but the gate cannot see it";

  // Release intent on every gate joint drops the latch with contact present; the
  // mirror must follow that path too.
  std::array<double, 10> open{};
  open.fill(kHandStart);
  open[1] = kHandStart + 0.3;
  open[4] = kHandStart - 0.3;
  open[7] = kHandStart - 0.3;
  ctrl_.SetDeviceTarget(1, open);
  (void)RunHandTicks(ctrl_, state_, 300);
  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting());
}

// The latch across a stop (contract on contact_latched_). Contact is gone and
// its filter settled before the stop, so nothing can re-latch afterwards.
namespace {
template <typename Stop, typename Clear>
bool LatchedAfterAStop(DemoJointController& ctrl, ControllerState& state, Stop stop, Clear clear) {
  PrimeHandMotion(ctrl, state);
  (void)RunHandTicks(ctrl, state, 100);
  SetPairForce(state, 0.0F);
  (void)RunHandTicks(ctrl, state, 300);
  EXPECT_TRUE(ctrl.GetContactLatchedMirrorForTesting()) << "the hold must outlive the contact";

  stop();
  (void)RunHandTicks(ctrl, state, 1);
  clear();
  (void)RunHandTicks(ctrl, state, 1);
  return ctrl.GetContactLatchedMirrorForTesting();
}
}  // namespace

TEST_F(JointContactStopWithPiBuiltTest, AHandEstopDropsTheLatch) {
  EXPECT_FALSE(LatchedAfterAStop(
      ctrl_, state_, [&] { ctrl_.SetHandEstop(true); }, [&] { ctrl_.SetHandEstop(false); }));
}

// With the latch gone and no contact sensed, the only thing between the hand
// and the pre-contact goal is the goal itself.
TEST_F(JointContactStopWithPiBuiltTest, AfterAHandEstopTheHandStaysAtTheHold) {
  ASSERT_FALSE(LatchedAfterAStop(
      ctrl_, state_, [&] { ctrl_.SetHandEstop(true); }, [&] { ctrl_.SetHandEstop(false); }));
  const auto out = RunHandTicks(ctrl_, state_, 300);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3) << "resumed toward the old goal";
  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandStart, 1e-3) << "goal never re-seeded";
}

// EstopTickDoesNotSwallowTheModeEdge is why: the mode-switch closure re-seeds
// the hand goal off a latch that is still set after the clear.
TEST_F(JointContactStopWithPiBuiltTest, AnArmEstopKeepsTheLatch) {
  EXPECT_TRUE(
      LatchedAfterAStop(ctrl_, state_, [&] { ctrl_.TriggerEstop(); }, [&] { ctrl_.ClearEstop(); }));
}

// The gate's OTHER input, the FSM phase mirror: stuck at 0 it reads as an idle
// hand, the state the gate treats as safe to switch.
TEST_F(JointForcePiBuiltTest, PhaseMirrorLeavesIdleOnceAGraspIsCommanded) {
  ASSERT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));

  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0)) << "fixture built no PI controller";
  // CommandGrasp only arms; the FSM steps inside Update(), i.e. on a force_pi tick.
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);

  EXPECT_NE(ctrl_.GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle))
      << "the quiet gate would admit a mode change mid-grasp";
}

// #424 — the published stiffness must equal the controller's K_contact_est WHILE
// it is away from its seed: the shipped K_est_max pins it at 1.0 (#425), so lift
// the pin. The force must CREEP: the estimator samples only when delta_f and
// delta_s share a sign, so a constant force is silent like a dead estimator.
TEST_F(JointForcePiBuiltTest, PublishedStiffnessEstimateTracksTheControllersOwn) {
  ASSERT_TRUE(ctrl_.SetGraspKEstMaxForTesting(400.0)) << "fixture built no PI controller";
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);

  CreepForce(ctrl_, state_, 800);

  const auto fs = ctrl_.GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs.empty());
  const auto published = ctrl_.GetPublishedGraspStateForTesting();

  bool left_seed = false;
  for (std::size_t i = 0; i < fs.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], static_cast<float>(fs[i].K_contact_est))
        << "finger " << i;
    if (fs[i].K_contact_est != 1.0) {
      left_seed = true;
    }
  }
  EXPECT_TRUE(left_seed) << "estimate never left its 1.0 seed, so the equality above cannot "
                            "tell a live mirror from a constant";
}

// PROC-7 with the diagnostics populated first. The JointGraspTest sibling stays in
// contact_stop, where the zeros hold even if FillEstopPublishState clears
// nothing. A stale stiffness estimate reads as live (#424).
TEST_F(JointForcePiBuiltTest, EstopClearsAPopulatedForcePiDiagnostic) {
  ASSERT_TRUE(ctrl_.SetGraspKEstMaxForTesting(400.0)) << "fixture built no PI controller";
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  CreepForce(ctrl_, state_, 800);

  const auto fs = ctrl_.GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs.empty());
  const auto live = ctrl_.GetPublishedGraspStateForTesting();
  bool any_nonzero = false;
  for (std::size_t i = 0; i < fs.size(); ++i) {
    if (live.finger_s[i] != 0.0F || live.finger_filtered_force[i] != 0.0F ||
        live.finger_force_error[i] != 0.0F || live.finger_stiffness_est[i] != 0.0F) {
      any_nonzero = true;
    }
  }
  ASSERT_TRUE(any_nonzero) << "nothing was populated, so the E-STOP assertions below "
                              "would hold against a controller that never filled at all";

  ctrl_.TriggerEstop();
  state_.iteration = 1000;
  (void)ctrl_.Compute(state_);

  const auto published = ctrl_.GetPublishedGraspStateForTesting();
  for (std::size_t i = 0; i < published.finger_s.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_s[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_filtered_force[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_force_error[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], 0.0F) << "finger " << i;
  }
}

// The race the quiet gate cannot close: contact engages between its mirror check
// and the mode Store. The hand would fall back to a trajectory aimed at the
// PRE-CONTACT goal. set_gains() here IS the race (it skips the gate).
TEST_F(JointContactStopWithPiBuiltTest, SwitchingAwayWhileLatchedDoesNotSnapBackToTheOldGoal) {
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);
  ASSERT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4) << "fixture never latched";
  ASSERT_TRUE(ctrl_.GetContactLatchedMirrorForTesting());

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kForcePi);

  // First switched tick, then well past the old trajectory.
  out = RunHandTicks(ctrl_, state_, 1);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3) << "snapped back on the switch tick";
  out = RunHandTicks(ctrl_, state_, 300);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3) << "ramped toward the old goal after";

  // The goal is re-seeded too, or the next re-plan walks back to 0.8.
  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandStart, 1e-3);
  // And the closure dropped the latch.
  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting());
}

// ── Quiet-gate mirrors across a re-configure (review C3) ─────────────────────

// LoadConfig resets latch and PI controller, but the parameter callback reads
// only the mirrors: a stale one refuses every later switch.
TEST_F(JointContactStopWithPiBuiltTest, ReconfigureClearsTheLatchMirror) {
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 300);
  ASSERT_TRUE(ctrl_.GetContactLatchedMirrorForTesting()) << "fixture never latched";

  ctrl_.LoadConfig(YAML::Load(kForcePiYaml));

  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting())
      << "re-configure left the gate believing the old hand was still holding";
  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));
}

TEST_F(JointForcePiBuiltTest, ReconfigureClearsThePhaseMirror) {
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);
  ASSERT_NE(ctrl_.GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));

  ctrl_.LoadConfig(YAML::Load(kForcePiYaml));

  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle))
      << "re-configure left the gate waiting on the old FSM";
  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting());
}

// ── FSM ownership when the PI law is not running (review C2) ─────────────────

// A GRASP under force_pi followed by a mode switch left the FSM un-stepped: the
// phase mirror froze non-Idle and even RELEASE was refused. The non-force_pi
// ticks own the FSM.
TEST_F(JointForcePiBuiltTest, LeavingForcePiMidGraspReleasesTheQuietGate) {
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0)) << "fixture built no PI controller";
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);
  ASSERT_NE(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "fixture never left Idle — the lock cannot be constructed";

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kContactStop);
  (void)RunHandTicks(ctrl_, state_, 1);

  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "the quiet gate is still waiting on an FSM nobody steps";
}

// `none` is the other away-mode, and ur5e_p1b ships block + "none": the reset
// must key on "the PI law does not run", not on "the freeze runs".
TEST_F(JointForcePiBuiltTest, LeavingForcePiForNoneAlsoReleasesTheQuietGate) {
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);
  ASSERT_NE(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase);

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kNone);
  (void)RunHandTicks(ctrl_, state_, 1);

  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase) << "mode none left the gate locked";
}

// Coming back must not resume the interrupted grasp: UpdateIdle() consumes the
// request flags and there is no external cancel.
TEST_F(JointForcePiBuiltTest, ReturningToForcePiDoesNotResumeTheInterruptedGrasp) {
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kContactStop);
  (void)RunHandTicks(ctrl_, state_, 1);

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kForcePi);
  (void)RunHandTicks(ctrl_, state_, 50);

  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "the old grasp resumed itself on the way back";
}

// Flag-only shape: a request armed while another law owns the hand is invisible
// (phase stays Idle) until force_pi comes back.
TEST_F(JointContactStopWithPiBuiltTest, AGraspArmedUnderAnotherLawIsDisarmed) {
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 1);

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kForcePi);
  (void)RunHandTicks(ctrl_, state_, 50);

  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "a request armed under another law fired on the switch";
}

// No tick covers a deactivate mid-grasp, so on_activate resets (cf. #167).
TEST_F(JointForcePiBuiltTest, ActivationResetsTheFsmAndArmsTheServiceGate) {
  const auto inactive = InactiveState();
  // Activate FIRST: `false` on a never-activated controller passes on the initial
  // value and says nothing about on_deactivate.
  EXPECT_FALSE(ctrl_.IsActiveForTesting()) << "active before any activation";
  ASSERT_EQ(ctrl_.on_activate(inactive), kSuccess);
  ASSERT_TRUE(ctrl_.IsActiveForTesting()) << "activation did not open the service gate";

  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 5);
  ASSERT_NE(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase);

  ASSERT_EQ(ctrl_.on_deactivate(inactive), kSuccess);
  EXPECT_FALSE(ctrl_.IsActiveForTesting()) << "grasp_command still accepted while Inactive";
  ASSERT_EQ(ctrl_.on_activate(inactive), kSuccess);

  EXPECT_TRUE(ctrl_.IsActiveForTesting());
  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "re-activation resumed a mid-grasp FSM";
  // The armed request is gone, not merely paused.
  (void)RunHandTicks(ctrl_, state_, 50);
  EXPECT_EQ(ctrl_.GetGraspPhaseMirrorForTesting(), kIdlePhase);
}

// The mode edge must not be consumed by an E-STOP tick, which cannot run the
// closure. Edge and closure are both locals of ComputeControl here; this pins
// that against a hoist out of the hand lane (the task controller had one).
TEST_F(JointContactStopWithPiBuiltTest, EstopTickDoesNotSwallowTheModeEdge) {
  PrimeHandMotion(ctrl_, state_);
  auto out = RunHandTicks(ctrl_, state_, 300);
  ASSERT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4) << "fixture never latched";
  ASSERT_TRUE(ctrl_.GetContactLatchedMirrorForTesting());

  // The switch lands while the E-STOP owns the wire, then the E-STOP clears.
  ctrl_.TriggerEstop();
  auto g = ctrl_.get_gains();
  g.grasp_hand_mode = integrated_bringup::GraspHandMode::kForcePi;
  ctrl_.set_gains(g);
  (void)RunHandTicks(ctrl_, state_, 1);
  ctrl_.ClearEstop();

  out = RunHandTicks(ctrl_, state_, 1);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3)
      << "the E-STOP tick ate the edge — first live tick snapped back";
  out = RunHandTicks(ctrl_, state_, 300);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3);
  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandStart, 1e-3) << "goal never re-seeded";
  EXPECT_FALSE(ctrl_.GetContactLatchedMirrorForTesting());
}

// Quiet switch: the closure must stay out of the way, or every switch discards
// the operator's pending target. (The guard's `!run_contact_stop` term has no
// reachable test: a latch is only set while the hold is the law.)
TEST_F(JointContactStopWithPiBuiltTest, QuietSwitchKeepsTheOperatorsGoal) {
  PrimeHandMotion(ctrl_, state_, /*contact=*/false);  // the latch never engages
  (void)RunHandTicks(ctrl_, state_, 50);
  ASSERT_FALSE(ctrl_.GetContactLatchedMirrorForTesting()) << "fixture latched without contact";

  SetHandMode(ctrl_, integrated_bringup::GraspHandMode::kForcePi);
  auto out = RunHandTicks(ctrl_, state_, 300);

  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandGoal, 1e-9)
      << "quiet switch discarded the goal";
  EXPECT_NEAR(out.devices[1].commands[0], kHandGoal, 1e-3);
}

// ── virtual_tcp_* parameters (#847) ─────────────────────────────────────────
//
// Observe-only here, but the same inactive gate as the other two controllers. No
// URDF → no hand model, which also pins the hand flag the callback passes.
TEST_F(JointGraspTest, VtcpParamSetRefusedWhileActive) {
  const auto inactive = InactiveState();
  ASSERT_FALSE(ctrl_.IsActiveForTesting());
  auto r = ctrl_.OnGainParametersSetForTesting({rclcpp::Parameter(
      integrated_bringup::kVirtualTcpOffsetParam, std::vector<double>{0.0, 0.0, 0.05})});
  EXPECT_TRUE(r.successful) << r.reason;
  r = ctrl_.OnGainParametersSetForTesting(
      {rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "constant")});
  EXPECT_FALSE(r.successful) << "a hand-less controller accepted a mode it skips";
  EXPECT_NE(r.reason, integrated_bringup::kVtcpRefusedActiveReason);

  ASSERT_EQ(ctrl_.on_activate(inactive), kSuccess);
  const auto before = ctrl_.get_gains().vtcp;
  for (const auto& p : {
           rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "disabled"),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam,
                             std::vector<double>{0.0, 0.0, 0.09}),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOrientationParam,
                             std::vector<double>{0.0, 0.0, 0.1}),
       }) {
    r = ctrl_.OnGainParametersSetForTesting({p});
    EXPECT_FALSE(r.successful) << p.get_name() << " accepted while active";
    EXPECT_EQ(r.reason, integrated_bringup::kVtcpRefusedActiveReason);
  }
  const auto after = ctrl_.get_gains().vtcp;
  EXPECT_EQ(after.mode, before.mode);
  EXPECT_EQ(after.offset, before.offset);
  EXPECT_EQ(after.orientation, before.orientation);
}

// ── Deferred hand hold-seed (device-1 startup race) ─────────────────────────
// A hand not yet valid on the first tick must not latch a zero-initialised hold
// target (fingers driven to 0); it seeds from the first valid measurement.
TEST(JointHandSeedTest, DeferredHandSeedHoldsMeasuredWhenDeviceValidLate) {
  DemoJointController ctrl{""};

  // Tick 1: arm valid, hand NOT valid yet, at a non-zero rest pose (0.5 rad).
  ControllerState state = MakeState();
  state.devices[1].valid = false;
  for (int i = 0; i < 10; ++i) {
    state.devices[1].positions[static_cast<std::size_t>(i)] = 0.5;
  }
  (void)ctrl.Compute(state);  // arm seeds immediately; hand seed deferred

  // Tick 2: the hand now streams a valid measured state.
  state.devices[1].valid = true;
  state.iteration = 2;
  const auto out = ctrl.Compute(state);

  // Hand command holds the measured 0.5 rest pose, not a 0-collapse.
  ASSERT_GT(out.num_devices, 1);
  for (int i = 0; i < 10; ++i) {
    EXPECT_NEAR(out.devices[1].commands[static_cast<std::size_t>(i)], 0.5, 1e-6)
        << "finger " << i << " collapsed toward 0 instead of holding measured pose";
  }
}

// ── E-STOP telemetry freshness (#234 P-1) ──────────────────────────────────
//
// An E-STOP tick that stores nothing ships the pre-E-STOP body under the current
// stamp. Read through the SeqLock: only that tells "filled, never stored" apart.

TEST_F(JointGraspTest, EstopTickPublishesThisTicksBody) {
  state_.devices[1].num_inference_groups = 2;
  state_.devices[1].num_sensor_channels = 0;
  SetFingertipForce(state_, 0, 5.0f);
  SetFingertipForce(state_, 1, 5.0f);
  (void)ctrl_.Compute(state_);
  ASSERT_TRUE(ctrl_.GetPublishedGraspStateForTesting().grasp_detected);

  // Released *during* the E-STOP: the body must follow the sensors.
  ctrl_.TriggerEstop();
  SetFingertipForce(state_, 0, 0.0f);
  SetFingertipForce(state_, 1, 0.0f);
  state_.iteration = 2;
  (void)ctrl_.Compute(state_);

  const auto published = ctrl_.GetPublishedGraspStateForTesting();
  EXPECT_EQ(published.num_active_contacts, 0);
  EXPECT_FALSE(published.grasp_detected);
  EXPECT_NEAR(published.force_magnitude[0], 0.0f, 1e-4f);
  // Never a live-looking pull estimate under an E-STOP stamp.
  EXPECT_FALSE(published.pull.valid);
  EXPECT_FALSE(published.pull.slip_risk);
}

TEST_F(JointGraspTest, EstopTickClearsControlLawDerivedDiagnostics) {
  state_.devices[1].num_inference_groups = 2;
  state_.devices[1].num_sensor_channels = 0;
  SetFingertipForce(state_, 0, 5.0f);
  SetFingertipForce(state_, 1, 5.0f);
  (void)ctrl_.Compute(state_);

  ctrl_.TriggerEstop();
  state_.iteration = 2;
  (void)ctrl_.Compute(state_);

  // NOTE: no force_pi block here, so these zeros pin "never filled", not
  // "cleared" — EstopClearsAPopulatedForcePiDiagnostic pins the clearing.
  const auto published = ctrl_.GetPublishedGraspStateForTesting();
  for (std::size_t i = 0; i < published.finger_s.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_s[i], 0.0f) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_filtered_force[i], 0.0f) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_force_error[i], 0.0f) << "finger " << i;
    // A frozen stiffness estimate would read as live; 0.0 is unreachable while
    // the servo runs, so it marks not-computed (#424).
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], 0.0f) << "finger " << i;
  }
}

// ── contact_stop force LPF ───────────────────────────────────────────────────

// The freeze reads LPF'd force (one noisy sample must not latch) while published
// GraspState stays raw (BT consumers must not inherit the filter delay).
TEST_F(JointGraspTest, FilteredForceLagsRawWhilePublishedStaysRaw) {
  SetForceOnlyLane(state_);
  // Settle at 0 first, so the step starts from a primed filter, not a seed.
  SetPairForce(state_, 0.0f);
  TickFrom(ctrl_, state_, 1, 60);

  SetPairForce(state_, 5.0f);
  TickFrom(ctrl_, state_, 61, 1);

  EXPECT_NEAR(ctrl_.GetGraspStateForTesting().max_force, 5.0f, 1e-4f)
      << "published aggregate must stay raw";
  EXPECT_LT(ctrl_.GetContactStopAggregatesForTesting().max_force, 5.0f * 0.9f)
      << "contact_stop aggregate must lag the step";

  TickFrom(ctrl_, state_, 62, 120);
  EXPECT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 5.0f, 1e-2f);
}

// An invalid fingertip must not advance its filter with a zeroed force (the IIR
// would carry it after recovery). Re-entry seeds to the live force: an early
// freeze is the fail-safe direction.
TEST_F(JointGraspTest, InvalidFingertipFreezesFilterAndReEntrySeeds) {
  SetForceOnlyLane(state_);
  SetPairForce(state_, 5.0f);
  TickFrom(ctrl_, state_, 1, 150);
  ASSERT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 5.0f, 1e-2f);

  state_.devices[1].inference_enable[0] = false;
  state_.devices[1].inference_enable[1] = false;
  TickFrom(ctrl_, state_, 151, 5);
  EXPECT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 0.0f, 1e-6f)
      << "invalid fingertips report no force";

  // Seeded at a much lower force: no residue of the old 5 N.
  SetPairForce(state_, 0.2f);
  TickFrom(ctrl_, state_, 160, 1);
  EXPECT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 0.2f, 1e-4f);
}

// ── contact_stop force delta-spike guard ─────────────────────────────────────
//
// Wiring only (laws: test_fingertip_force_guard.cpp): the LPF gets the GUARDED
// triplet, the raw lane stays, and the verdict is observable.

// p1b failure mode: a 2-tick fz spike on a ~0.02 N lane, which unguarded left
// ~17 % of a 1 N contact threshold as filtered tail.
TEST_F(JointGraspTest, TwoTickForceSpikeIsHeldOutOfTheFilterWhileRawIsUntouched) {
  SetForceOnlyLane(state_);
  SetPairForce(state_, 0.02f);
  TickFrom(ctrl_, state_, 1, 80);
  const float settled = ctrl_.GetContactStopAggregatesForTesting().max_force;
  ASSERT_NEAR(settled, 0.02f, 1e-3f) << "filter must be settled before the spike";

  SetFingertipForce(state_, 0, 6.406f);
  state_.iteration = 81;
  (void)ctrl_.Compute(state_);
  EXPECT_TRUE(ctrl_.WasForceGuardRejectedForTesting(0));
  // Raw stays the wire value for grasp detection and BT consumers.
  EXPECT_NEAR(ctrl_.GetGraspStateForTesting().max_force, 6.406f, 1e-3f);
  // The LPF got the held triplet.
  EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 0.02f, 1e-4f);

  SetFingertipForce(state_, 0, 6.058f);
  state_.iteration = 82;
  (void)ctrl_.Compute(state_);
  EXPECT_TRUE(ctrl_.WasForceGuardRejectedForTesting(0))
      << "the second spike tick is compared against last_accepted, not the first spike";
  EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 0.02f, 1e-4f);

  SetFingertipForce(state_, 0, 0.04f);
  state_.iteration = 83;
  (void)ctrl_.Compute(state_);
  EXPECT_FALSE(ctrl_.WasForceGuardRejectedForTesting(0));
  EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 0.04f, 1e-4f);

  // No tail.
  for (int i = 0; i < 20; ++i) {
    state_.iteration = 84 + i;
    (void)ctrl_.Compute(state_);
    EXPECT_LT(ctrl_.GetContactStopAggregatesForTesting().max_force, 0.06f) << "tick " << i;
  }
}

// A persisting step is real: without the consecutive-hold cap a 6 N contact
// would be rejected every tick and contact_stop could never fire.
TEST_F(JointGraspTest, SustainedForceStepReachesTheFilterAfterTheHoldCap) {
  state_.devices[1].num_inference_groups = 2;
  state_.devices[1].num_sensor_channels = 0;
  SetFingertipForce(state_, 0, 0.0f);
  SetFingertipForce(state_, 1, 0.0f);
  for (int i = 0; i < 60; ++i) {
    state_.iteration = i + 1;
    (void)ctrl_.Compute(state_);
  }

  SetFingertipForce(state_, 0, 6.0f);
  SetFingertipForce(state_, 1, 6.0f);
  for (int i = 0; i < 2; ++i) {
    state_.iteration = 61 + i;
    (void)ctrl_.Compute(state_);
    EXPECT_TRUE(ctrl_.WasForceGuardRejectedForTesting(0)) << "hold tick " << i;
    EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 0.0f, 1e-6f) << "hold tick " << i;
  }
  state_.iteration = 63;
  (void)ctrl_.Compute(state_);
  EXPECT_FALSE(ctrl_.WasForceGuardRejectedForTesting(0)) << "hold cap must let a real step through";
  EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 6.0f, 1e-4f);

  for (int i = 0; i < 200; ++i) {
    state_.iteration = 64 + i;
    (void)ctrl_.Compute(state_);
  }
  EXPECT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 6.0f, 1e-2f);
}

// NaN gets no hold cap: one admitted sample poisons the IIR for good.
TEST_F(JointGraspTest, NonFiniteForceNeverReachesTheFilter) {
  SetForceOnlyLane(state_);
  SetPairForce(state_, 0.5f);
  TickFrom(ctrl_, state_, 1, 80);
  ASSERT_NEAR(ctrl_.GetContactStopAggregatesForTesting().max_force, 0.5f, 1e-3f);

  SetFingertipForce(state_, 0, std::numeric_limits<float>::quiet_NaN());
  for (int i = 0; i < 20; ++i) {
    state_.iteration = 81 + i;
    (void)ctrl_.Compute(state_);
    EXPECT_TRUE(ctrl_.WasForceGuardRejectedForTesting(0)) << "tick " << i;
    const float agg = ctrl_.GetContactStopAggregatesForTesting().max_force;
    EXPECT_TRUE(std::isfinite(agg)) << "tick " << i;
    EXPECT_NEAR(agg, 0.5f, 1e-3f) << "tick " << i;
  }

  SetFingertipForce(state_, 0, std::numeric_limits<float>::infinity());
  state_.iteration = 200;
  (void)ctrl_.Compute(state_);
  EXPECT_TRUE(ctrl_.WasForceGuardRejectedForTesting(0));
  EXPECT_TRUE(std::isfinite(ctrl_.GetContactStopAggregatesForTesting().max_force));

  // A finite in-band sample is accepted again immediately.
  SetFingertipForce(state_, 0, 0.6f);
  state_.iteration = 201;
  (void)ctrl_.Compute(state_);
  EXPECT_FALSE(ctrl_.WasForceGuardRejectedForTesting(0));
  EXPECT_NEAR(ctrl_.GetGuardedFingertipForceForTesting()[2], 0.6f, 1e-4f);
}

// ── Force-PI force feed: shared guard, own bank, own cutoff ──────────────────
//
// Per-axis filtering before the norm (else zero-mean noise rectifies into bias),
// the guard shared with contact_stop (wire spikes, NaN reaching joint commands;
// std::clamp passes NaN), but a cutoff of its own.

// Full 3-axis write; rectification does not exist in one axis.
void SetFingertipForceXyz(ControllerState& s, int f, float fx, float fy, float fz) {
  auto& dev1 = s.devices[1];
  dev1.inference_enable[static_cast<std::size_t>(f)] = true;
  const int base = f * static_cast<int>(kHandInferenceValuesPerFingertipCapacity);
  dev1.inference_data[static_cast<std::size_t>(base)] = 0.0f;
  dev1.inference_data[static_cast<std::size_t>(base + 1)] = fx;
  dev1.inference_data[static_cast<std::size_t>(base + 2)] = fy;
  dev1.inference_data[static_cast<std::size_t>(base + 3)] = fz;
}

// A rotating 200 Hz vector has |F| == A on every sample: a magnitude-domain
// filter returns A (1 N, above the 0.8 N contact threshold) at any cutoff;
// per-axis filtering removes it.
TEST_F(JointGraspTest, RotatingHighFrequencyForceIsConstantInMagnitudeButFiltersAway) {
  SetForceOnlyLane(state_);
  constexpr double kAmp = 1.0;
  constexpr double kFreqHz = 200.0;
  constexpr double kTickDt = 0.002;

  for (int i = 0; i < 400; ++i) {
    const double t = static_cast<double>(i) * kTickDt;
    const auto fx = static_cast<float>(kAmp * std::sin(2.0 * std::numbers::pi * kFreqHz * t));
    const auto fy = static_cast<float>(kAmp * std::cos(2.0 * std::numbers::pi * kFreqHz * t));
    SetFingertipForceXyz(state_, 0, fx, fy, 0.0f);
    SetFingertipForceXyz(state_, 1, fx, fy, 0.0f);
    state_.iteration = i + 1;
    (void)ctrl_.Compute(state_);
  }

  // Control group: what any magnitude-domain filter converges to.
  EXPECT_NEAR(ctrl_.GetGraspStateForTesting().force_magnitude[0], 1.0f, 1e-3f)
      << "raw |F| is constant, so filtering AFTER the norm cannot remove it";
  EXPECT_LT(ctrl_.GetForcePiFeedForTesting()[0], 0.02f);
  EXPECT_LT(ctrl_.GetContactStopAggregatesForTesting().max_force, 0.02f);
}

// The raw lane still carries the NaN: the guard is the only barrier.
TEST_F(JointGraspTest, NonFiniteForceNeverReachesTheForcePiFeed) {
  SetForceOnlyLane(state_);
  SetPairForce(state_, 0.5f);
  TickFrom(ctrl_, state_, 1, 150);
  ASSERT_NEAR(ctrl_.GetForcePiFeedForTesting()[0], 0.5f, 1e-3f);

  SetFingertipForce(state_, 0, std::numeric_limits<float>::quiet_NaN());
  for (int i = 0; i < 20; ++i) {
    state_.iteration = 151 + i;
    (void)ctrl_.Compute(state_);
    const float feed = ctrl_.GetForcePiFeedForTesting()[0];
    EXPECT_TRUE(std::isfinite(feed)) << "tick " << i;
    EXPECT_NEAR(feed, 0.5f, 1e-3f) << "tick " << i;
  }
  EXPECT_TRUE(std::isnan(ctrl_.GetGraspStateForTesting().force_magnitude[0]))
      << "raw stays raw — the guard, not the publisher, is what protects the servo";
}

// Peak Force-PI feed across the p1b spike. `max_hold_ticks == 0` disables the
// delta hold (NaN/Inf still rejected): the helper is its own control group.
float PeakForcePiFeedOverSpike(int max_hold_ticks) {
  DemoJointController ctrl{""};
  ControllerState st = MakeState();
  (void)ctrl.Compute(st);
  auto g = ctrl.get_gains();
  g.contact_stop_force_guard_max_hold_ticks = max_hold_ticks;
  ctrl.set_gains(g);

  SetForceOnlyLane(st);
  SetPairForce(st, 0.02f);
  TickFrom(ctrl, st, 1, 200);
  int tick = 201;

  float peak = 0.0F;
  for (const float v : {6.406f, 6.058f, 0.04f}) {
    SetFingertipForce(st, 0, v);
    st.iteration = tick++;
    (void)ctrl.Compute(st);
    peak = std::max(peak, ctrl.GetForcePiFeedForTesting()[0]);
  }
  for (int i = 0; i < 200; ++i) {
    st.iteration = tick++;
    (void)ctrl.Compute(st);
    peak = std::max(peak, ctrl.GetForcePiFeedForTesting()[0]);
  }
  return peak;
}

// Unguarded, the spike passes the 0.8 N contact threshold and its decay reads as
// slip, so the feedback fakes a contact and then tightens the grip.
TEST(JointForcePiFeedTest, TwoTickSpikeIsKeptOutOfTheForcePiFeed) {
  const float guarded = PeakForcePiFeedOverSpike(2);
  const float unguarded = PeakForcePiFeedOverSpike(0);
  EXPECT_LT(guarded, 0.06f) << "guarded peak " << guarded;
  // Control group, stated as "crosses the threshold": a ratio would still pass if
  // both collapsed to zero.
  EXPECT_GT(unguarded, 0.8f) << "guard off must let the spike past f_contact_threshold — guarded "
                             << guarded << " unguarded " << unguarded;
}

// contact_stop (a latch) and force_pi (a servo with a per-tick slip derivative)
// want opposite noise/latency trades, so each owns its cutoff.
std::string MakeCutoffYaml(double contact_stop_cutoff_hz, double force_pi_cutoff_hz) {
  return std::string(R"(
arm_dof: 6
estop:
  arm_safe_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
fsm:
  contact_stop_release_eps: 0.005
  contact_stop_force_lpf_cutoff_hz: )") +
         std::to_string(contact_stop_cutoff_hz) + R"(
grasp_controller_type: "force_pi"
force_pi_grasp:
  f_target: 2.5
  lpf_cutoff_hz: )" +
         std::to_string(force_pi_cutoff_hz) + R"(
  fingers:
    thumb:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    index:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    middle:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
)";
}

struct BankOutputs {
  float contact_stop{0.0F};
  float force_pi{0.0F};
};

// Sampled mid-transient after a 0 -> 5 N step, where a cutoff difference shows
// (the guard's hold delay is common to both banks).
BankOutputs RunStepWithCutoffs(double contact_stop_cutoff_hz, double force_pi_cutoff_hz) {
  DemoJointController ctrl{""};
  ctrl.SetControlRate(1.0 / 0.002);
  ctrl.LoadConfig(YAML::Load(MakeCutoffYaml(contact_stop_cutoff_hz, force_pi_cutoff_hz)));

  ControllerState st = MakeState();
  SetForceOnlyLane(st);
  SetPairForce(st, 0.0f);
  TickFrom(ctrl, st, 1, 80);
  SetPairForce(st, 5.0f);
  TickFrom(ctrl, st, 81, 12);
  return {ctrl.GetContactStopAggregatesForTesting().max_force, ctrl.GetForcePiFeedForTesting()[0]};
}

TEST(JointForcePiFeedTest, TheTwoBanksHaveIndependentCutoffs) {
  const auto base = RunStepWithCutoffs(50.0, 25.0);
  const auto slow_force_pi = RunStepWithCutoffs(50.0, 5.0);
  const auto slow_contact_stop = RunStepWithCutoffs(10.0, 25.0);

  EXPECT_FLOAT_EQ(slow_force_pi.contact_stop, base.contact_stop)
      << "the force_pi cutoff must not move the contact_stop decision variable";
  EXPECT_LT(slow_force_pi.force_pi, base.force_pi * 0.9f) << "...but it must move its own";

  EXPECT_FLOAT_EQ(slow_contact_stop.force_pi, base.force_pi)
      << "and the reverse: the contact_stop cutoff must not move the servo's feed";
  EXPECT_LT(slow_contact_stop.contact_stop, base.contact_stop * 0.9f);
}

}  // namespace

// ── grasp_diag.csv (#428) ───────────────────────────────────────────────────
//
// The only record of the Force-PI bank's force noise (#426). Pinned: lossless,
// gaps mean one thing, and k_est is the controller's own estimate.

namespace {

namespace fs = std::filesystem;

using integrated_bringup::testfx::ColumnIndex;
using integrated_bringup::testfx::ReadLines;
using integrated_bringup::testfx::SplitCsv;
using rtc::testing::ScopedSessionDir;

struct Entry {
  std::string msg_type;
  std::string instance;
};

// CSV path of the channel named `instance`; empty if it never registered.
fs::path ChannelPath(const rtc::ControllerLogSet& log_set, const std::string& instance) {
  for (const auto& ch : log_set.Channels()) {
    if (ch.first == instance) {
      return ch.second;
    }
  }
  return {};
}

// Binds a real grasp_diag channel through RegisterControllerLogs, so msg_type
// dispatch and the enable gate are on the tested path.
class JointGraspDiagLogTest : public JointForcePiBuiltTest {
 protected:
  ScopedSessionDir session_{"grasp_diag"};
  rtc::ControllerLogSet log_set_{"joint_diag_test"};
  std::vector<std::string> finger_names_{"thumb", "index", "middle"};

  void BindGraspDiag(bool enabled) {
    const std::vector<Entry> entries{{std::string(integrated_bringup::kGraspDiagLogMsgType),
                                      std::string(integrated_bringup::kGraspDiagLogInstance)}};
    integrated_bringup::LogRegistrationContext ctx{
        .logger = rclcpp::get_logger("grasp_diag_test"),
        .log_set = log_set_,
        .grasp_diag_enabled = enabled,
        .grasp_diag_finger_names = enabled ? finger_names_ : std::vector<std::string>{},
    };
    auto reg = integrated_bringup::RegisterControllerLogs(entries, ctx);
    ASSERT_EQ(reg.status, integrated_bringup::LogRegistrationStatus::kSuccess);
    bound_ = static_cast<bool>(reg.handles.grasp_diag);
    ctrl_.SetGraspDiagLogHandleForTesting(std::move(reg.handles.grasp_diag));
  }

  fs::path CsvPath() const {
    return ChannelPath(log_set_, std::string(integrated_bringup::kGraspDiagLogInstance));
  }

  bool bound_{false};
};

}  // namespace

// #440 end-to-end through RegisterControllerLogs, which alone spans both widths:
// the header was sized from the config, the row from the runtime pod. Config
// names 4 fingertips, the device reports 0.
TEST(DeviceSensorLogRegistration, HeaderAndRowWidthsAgreeWhenDeviceReportsNoFingertips) {
  ScopedSessionDir session{"grasp_diag"};
  rtc::ControllerLogSet log_set{"sensor_width_test"};

  const std::string instance = "p1b_sensor";
  const std::vector<Entry> entries{{"rtc_msgs/DeviceSensorLog", instance}};

  integrated_bringup::LogRegistrationContext ctx{
      .logger = rclcpp::get_logger("sensor_width_test"),
      .log_set = log_set,
      .sensor_logs = {{instance, {{"thumb", "index", "middle", "ring"}, /*values_per_group=*/0}}},
  };
  auto reg = integrated_bringup::RegisterControllerLogs(entries, ctx);
  ASSERT_EQ(reg.status, integrated_bringup::LogRegistrationStatus::kSuccess);
  auto it = reg.handles.sensor.find(instance);
  ASSERT_NE(it, reg.handles.sensor.end());
  ASSERT_TRUE(static_cast<bool>(it->second))
      << "channel did not register — the rest of this test is vacuous";

  // No fingertips reported, force_filtered_valid stuck at 1.
  integrated_bringup::DeviceSensorLogPod pod{};
  pod.num_fingertips = 0;
  pod.force_filtered_valid = true;
  for (int i = 0; i < 5; ++i) {
    pod.t_relative_s = 0.001 * i;
    it->second.Push(pod);
  }
  log_set.DrainAll();
  ASSERT_EQ(log_set.TotalDropCount(), 0U);

  const fs::path csv = ChannelPath(log_set, instance);
  ASSERT_FALSE(csv.empty());

  const auto lines = ReadLines(csv);
  ASSERT_GE(lines.size(), 2U);
  const auto header = SplitCsv(lines[0]);
  for (std::size_t i = 1; i < lines.size(); ++i) {
    EXPECT_EQ(SplitCsv(lines[i]).size(), header.size())
        << "row " << i << " does not match the header width";
  }

  // thumb contact must carry the absent-sensor 0, not the neighbouring flag.
  const auto contact_col = ColumnIndex(header, "ft_thumb_contact");
  ASSERT_LT(contact_col, header.size()) << lines[0];
  EXPECT_EQ(SplitCsv(lines[1])[contact_col], "0") << lines[1];

  // …and the row says why.
  const auto count_col = ColumnIndex(header, "num_fingertips");
  ASSERT_LT(count_col, header.size()) << lines[0];
  EXPECT_EQ(SplitCsv(lines[1])[count_col], "0") << lines[1];
}

// One row per tick: a skipped tick IS a dropped row, so a hardware gap is diagnosable.
TEST_F(JointGraspDiagLogTest, EveryTickProducesExactlyOneRowWithNoGaps) {
  BindGraspDiag(true);
  ASSERT_TRUE(bound_) << "channel did not register — the rest of this test is vacuous";
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);

  constexpr int kTicks = 200;
  const auto first_tick = static_cast<std::uint64_t>(state_.iteration) + 1U;
  for (int i = 0; i < kTicks; ++i) {
    SetFingertipForce(state_, 0, 0.5F + 0.001F * static_cast<float>(i));
    SetFingertipForce(state_, 1, 0.5F + 0.001F * static_cast<float>(i));
    state_.iteration = first_tick + static_cast<std::uint64_t>(i);
    (void)ctrl_.Compute(state_);
  }
  log_set_.DrainAll();
  EXPECT_EQ(log_set_.TotalDropCount(), 0U) << "SPSC overflow — rows are missing from the file";

  const auto lines = ReadLines(CsvPath());
  ASSERT_GE(lines.size(), 1U);
  EXPECT_EQ(lines.size(), static_cast<std::size_t>(kTicks) + 1U) << "header + one row per tick";

  const auto header = SplitCsv(lines[0]);
  const auto tick_col = ColumnIndex(header, "tick");
  ASSERT_LT(tick_col, header.size());
  for (std::size_t i = 1; i < lines.size(); ++i) {
    const auto row = SplitCsv(lines[i]);
    ASSERT_EQ(row.size(), header.size()) << "row " << i << " does not match the header width";
    EXPECT_EQ(std::stoull(row[tick_col]), first_tick + (i - 1U)) << "gap at row " << i;
  }
}

// PROC-7: an E-STOP tick is a logged tick (a gap would look like ring overflow);
// per-finger fields are zeroed, not frozen (#424).
TEST_F(JointGraspDiagLogTest, EstopTickIsAZeroedValidZeroRowNotAGap) {
  BindGraspDiag(true);
  ASSERT_TRUE(bound_);
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);

  auto tick = static_cast<std::uint64_t>(state_.iteration);
  for (int i = 0; i < 50; ++i) {
    SetFingertipForce(state_, 0, 0.5F + 0.001F * static_cast<float>(i));
    SetFingertipForce(state_, 1, 0.5F + 0.001F * static_cast<float>(i));
    state_.iteration = ++tick;
    (void)ctrl_.Compute(state_);
  }
  // Compute takes the ComputeEstop lane.
  ctrl_.TriggerEstop();
  state_.iteration = ++tick;
  (void)ctrl_.Compute(state_);
  log_set_.DrainAll();
  ASSERT_EQ(log_set_.TotalDropCount(), 0U) << "the ring overflowed; a missing row proves nothing";

  const auto lines = ReadLines(CsvPath());
  ASSERT_GE(lines.size(), 3U);
  const auto header = SplitCsv(lines[0]);
  const auto valid_col = ColumnIndex(header, "valid");
  const auto tick_col = ColumnIndex(header, "tick");
  const auto k_col = ColumnIndex(header, "k_est_thumb");
  ASSERT_LT(valid_col, header.size());
  ASSERT_LT(k_col, header.size());

  const auto last = SplitCsv(lines.back());
  const auto prev = SplitCsv(lines[lines.size() - 2U]);
  EXPECT_EQ(std::stoull(last[tick_col]), tick) << "the E-STOP tick left no row at all";
  EXPECT_EQ(last[valid_col], "0");
  EXPECT_EQ(prev[valid_col], "1")
      << "the preceding servo tick must be valid, or this proves nothing";
  EXPECT_FLOAT_EQ(std::stof(last[k_col]), 0.0F) << "estimate frozen instead of zeroed";
  EXPECT_GT(std::stof(prev[k_col]), 0.0F) << "the previous row must carry the live estimate";
}

// k_est must be the controller's own estimate: lift the K_est_max pin and creep
// the force (rationale on PublishedStiffnessEstimateTracksTheControllersOwn).
TEST_F(JointGraspDiagLogTest, KEstColumnTracksTheControllersOwnEstimate) {
  BindGraspDiag(true);
  ASSERT_TRUE(bound_);
  ASSERT_TRUE(ctrl_.SetGraspKEstMaxForTesting(400.0));
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);

  auto tick = static_cast<std::uint64_t>(state_.iteration);
  for (int i = 0; i < 800; ++i) {
    const float f = 0.5F + 0.001F * static_cast<float>(i);
    SetFingertipForce(state_, 0, f);
    SetFingertipForce(state_, 1, f);
    state_.iteration = ++tick;
    (void)ctrl_.Compute(state_);
    // Drain as production's 10 Hz timer does: the ring holds 512 pods, and a lost
    // tail would look like a k_est column hardcoded to the seed.
    if (i % 100 == 99) {
      log_set_.DrainAll();
    }
  }
  log_set_.DrainAll();
  ASSERT_EQ(log_set_.TotalDropCount(), 0U) << "dropped rows — the tail below is not the last tick";

  const auto fs_states = ctrl_.GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs_states.empty());
  const auto lines = ReadLines(CsvPath());
  ASSERT_GT(lines.size(), 1U);
  const auto header = SplitCsv(lines[0]);
  const auto last = SplitCsv(lines.back());

  bool left_seed = false;
  for (std::size_t i = 0; i < fs_states.size() && i < finger_names_.size(); ++i) {
    const auto col = ColumnIndex(header, "k_est_" + finger_names_[i]);
    ASSERT_LT(col, header.size());
    EXPECT_FLOAT_EQ(std::stof(last[col]), static_cast<float>(fs_states[i].K_contact_est))
        << "finger " << finger_names_[i];
    if (fs_states[i].K_contact_est != 1.0) {
      left_seed = true;
    }
  }
  EXPECT_TRUE(left_seed) << "estimate never left its 1.0 seed, so the equality above cannot "
                            "tell a live column from a constant";

  // k_inst_raw must differ from the EMA (the spread #426 needs).
  const auto raw_col = ColumnIndex(header, "k_inst_raw_thumb");
  ASSERT_LT(raw_col, header.size());
  bool raw_differs = false;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    const auto row = SplitCsv(lines[i]);
    const auto k = ColumnIndex(header, "k_est_thumb");
    if (std::stof(row[raw_col]) != 0.0F && std::stof(row[raw_col]) != std::stof(row[k])) {
      raw_differs = true;
      break;
    }
  }
  EXPECT_TRUE(raw_differs) << "k_inst_raw never differs from k_est — it is not the raw sample";
}

// Without a `force_pi_grasp` block there must be no file: an empty CSV reads as a
// logging bug.
TEST_F(JointGraspDiagLogTest, DisabledGateRegistersNoChannelAndWritesNoFile) {
  BindGraspDiag(false);
  EXPECT_FALSE(bound_);
  ASSERT_TRUE(ctrl_.CommandGraspForTesting(2.0));
  PrimeHandMotion(ctrl_, state_);
  (void)RunHandTicks(ctrl_, state_, 20);
  log_set_.DrainAll();

  EXPECT_TRUE(log_set_.empty()) << "a disabled gate must not register the channel";
  EXPECT_TRUE(CsvPath().empty());
}

// ── Three device groups: a second hand lane (#715) ──────────────────────────
//
// Each hand lane has its own seed, target, trajectory and readability gate: a
// second hand still coming up, or narrower than declared, must not be seeded
// from zeros when the first becomes readable (#291). No URDF: hand widths come
// from the declared joint_state_names.

namespace {

constexpr int kThreeArmDof = 6;
constexpr int kFirstHandDof = 10;
constexpr int kSecondHandDof = 4;
constexpr int kNarrowSecondHand = 3;

double MeasuredFirstHand(std::size_t i) {
  return 0.50 + 0.01 * static_cast<double>(i);
}

double MeasuredSecondHand(std::size_t i) {
  return 0.70 + 0.01 * static_cast<double>(i);
}

std::string ThreeGroupYaml() {
  return "arm_dof: " + std::to_string(kThreeArmDof) +
         "\n"
         // Fast hand gains so the 10 rad clamp case is reached within a few hundred ticks.
         "hand_trajectory_speed: 50.0\n"
         "hand_max_traj_velocity: 50.0\n"
         "estop:\n  arm_safe_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n"
         "fsm:\n  contact_stop_release_eps: 0.005\n  contact_stop_lpf_cutoff_hz: 20.0\n"
         "command_type: \"position\"\n"
         "topics:\n"
         "  arm:\n    subscribe:\n      - {topic: \"arm/joint_goal\", role: \"target\"}\n"
         "  hand:\n    subscribe:\n      - {topic: \"hand/joint_goal\", role: \"target\"}\n"
         "  hand2:\n    subscribe:\n      - {topic: \"hand2/joint_goal\", role: \"target\"}\n";
}

std::map<std::string, rtc::DeviceNameConfig> ThreeGroupConfigs() {
  std::map<std::string, rtc::DeviceNameConfig> configs;
  const auto declare = [&](const char* name, const char* prefix, int dof) {
    rtc::DeviceNameConfig cfg;
    cfg.device_name = name;
    for (int i = 0; i < dof; ++i) {
      cfg.joint_state_names.push_back(prefix + std::to_string(i));
    }
    configs[name] = std::move(cfg);
  };
  declare("arm", "a", kThreeArmDof);
  declare("hand", "h", kFirstHandDof);
  declare("hand2", "g", kSecondHandDof);
  return configs;
}

// Arm + two hands at non-zero rest poses. Only reported channels carry a
// measurement; the rest stay zero (the phantom-seed hazard).
ControllerState MakeThreeGroupState(int second_hand_channels = kSecondHandDof) {
  ControllerState state{};
  state.num_devices = 3;
  state.dt = 0.002;
  state.iteration = 1;
  auto& dev0 = state.devices[0];
  dev0.num_channels = kThreeArmDof;
  dev0.valid = true;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kThreeArmDof); ++i) {
    dev0.positions[i] = 0.10 + 0.02 * static_cast<double>(i);
  }
  auto& dev1 = state.devices[1];
  dev1.num_channels = kFirstHandDof;
  dev1.valid = true;
  for (std::size_t i = 0; i < static_cast<std::size_t>(kFirstHandDof); ++i) {
    dev1.positions[i] = MeasuredFirstHand(i);
  }
  auto& dev2 = state.devices[2];
  dev2.num_channels = second_hand_channels;
  dev2.valid = true;
  for (std::size_t i = 0; i < static_cast<std::size_t>(second_hand_channels); ++i) {
    dev2.positions[i] = MeasuredSecondHand(i);
  }
  return state;
}

void ExpectFirstHandHeld(const ControllerOutput& out) {
  ASSERT_EQ(out.devices[1].num_channels, kFirstHandDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kFirstHandDof); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredFirstHand(i), 1e-9) << "first hand " << i;
  }
}

void ExpectSecondHandHeld(const ControllerOutput& out) {
  ASSERT_EQ(out.devices[2].num_channels, kSecondHandDof);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSecondHandDof); ++i) {
    EXPECT_NEAR(out.devices[2].commands[i], MeasuredSecondHand(i), 1e-9) << "second hand " << i;
  }
}

class JointThreeGroupTest : public ::testing::Test {
 protected:
  DemoJointController ctrl_{""};

  void SetUp() override {
    ASSERT_NO_THROW(ctrl_.LoadConfig(YAML::Load(ThreeGroupYaml())));
    ctrl_.SetDeviceNameConfigs(ThreeGroupConfigs());
  }
};

}  // namespace

// The second hand arrives late and is seeded from ITS measurement.
TEST_F(JointThreeGroupTest, SecondHandSeedWaitsForItsOwnDevice) {
  ControllerState state = MakeThreeGroupState();
  state.devices[2].valid = false;
  ControllerOutput out = ctrl_.Compute(state);
  ExpectFirstHandHeld(out);
  EXPECT_EQ(out.devices[2].num_channels, 0) << "an invalid device gets no command";

  state.devices[2].valid = true;
  state.iteration = 2;
  out = ctrl_.Compute(state);
  ExpectFirstHandHeld(out);
  ExpectSecondHandHeld(out);
}

// A narrow second hand is gated to zero length, the first unaffected, and its
// seed waits for the full width.
TEST_F(JointThreeGroupTest, ANarrowSecondHandIsSilencedAndNotSeededFromPhantomZeros) {
  ControllerState narrow = MakeThreeGroupState(kNarrowSecondHand);
  ControllerOutput out = ctrl_.Compute(narrow);
  ExpectFirstHandHeld(out);
  EXPECT_EQ(out.devices[2].num_channels, 0);
  // The silenced lane's telemetry parks at the measurement it DID report.
  for (std::size_t i = 0; i < static_cast<std::size_t>(kNarrowSecondHand); ++i) {
    EXPECT_NEAR(out.devices[2].trajectory_positions[i], MeasuredSecondHand(i), 1e-9) << i;
  }

  ControllerState full = MakeThreeGroupState();
  full.iteration = 2;
  out = ctrl_.Compute(full);
  ExpectFirstHandHeld(out);
  ExpectSecondHandHeld(out);
  // The unreported channel is at its measurement, not a phantom 0.
  EXPECT_NEAR(out.devices[2].commands[kSecondHandDof - 1], MeasuredSecondHand(kSecondHandDof - 1),
              1e-9);
  EXPECT_NEAR(out.devices[2].goal_positions[kSecondHandDof - 1],
              MeasuredSecondHand(kSecondHandDof - 1), 1e-9);
}

// A second hand narrowing mid-session is silenced alone (separate gates).
TEST_F(JointThreeGroupTest, ASecondHandThatNarrowsIsSilencedAlone) {
  ControllerState state = MakeThreeGroupState();
  (void)ctrl_.Compute(state);

  ControllerState narrow = MakeThreeGroupState(kNarrowSecondHand);
  narrow.iteration = 2;
  const ControllerOutput out = ctrl_.Compute(narrow);
  EXPECT_EQ(out.devices[2].num_channels, 0);
  ExpectFirstHandHeld(out);
  EXPECT_EQ(out.devices[0].num_channels, kThreeArmDof);
}

TEST_F(JointThreeGroupTest, EstopHoldsBothHandsAtTheirOwnMeasurement) {
  ControllerState state = MakeThreeGroupState();
  (void)ctrl_.Compute(state);

  ctrl_.TriggerEstop();
  state.iteration = 2;
  const ControllerOutput out = ctrl_.Compute(state);
  ASSERT_TRUE(ctrl_.IsEstopped());
  ExpectFirstHandHeld(out);
  ExpectSecondHandHeld(out);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kSecondHandDof); ++i) {
    EXPECT_NEAR(out.devices[2].goal_positions[i], MeasuredSecondHand(i), 1e-9) << i;
  }
}

// The second lane moves alone and clamps at its own limits (±2π fallback here).
TEST_F(JointThreeGroupTest, SecondHandFollowsItsOwnGoalAndIsClampedByItsOwnLimits) {
  ControllerState state = MakeThreeGroupState();
  (void)ctrl_.Compute(state);

  const std::array<double, kSecondHandDof> goal = {0.9, -0.9, 1.2, 10.0};
  ctrl_.SetDeviceTarget(2, goal);
  ControllerOutput out{};
  for (int t = 0; t < 300; ++t) {
    state.iteration = static_cast<uint64_t>(t + 2);
    out = ctrl_.Compute(state);
  }
  ASSERT_EQ(out.devices[2].num_channels, kSecondHandDof);
  EXPECT_NEAR(out.devices[2].commands[0], 0.9, 1e-6);
  EXPECT_NEAR(out.devices[2].commands[1], -0.9, 1e-6);
  EXPECT_NEAR(out.devices[2].commands[2], 1.2, 1e-6);
  EXPECT_NEAR(out.devices[2].commands[3], 6.2832, 1e-6) << "clamped at the ±2π fallback";
  ExpectFirstHandHeld(out);
}

// A RobotTarget past the last hand lane is refused and counted at ingress; the
// control case (last lane) is accepted.
TEST_F(JointThreeGroupTest, AGoalForADevicePastTheLastLaneIsRefusedAndCounted) {
  ControllerState state = MakeThreeGroupState();
  (void)ctrl_.Compute(state);

  rtc_msgs::msg::RobotTarget msg;
  msg.goal_type = "joint";
  msg.joint_target = {0.1, 0.2, 0.3, 0.4};
  const auto before = ctrl_.GetTargetRejectCount();
  ctrl_.DeliverTargetMessage("hand2", 2, msg);
  EXPECT_EQ(ctrl_.GetTargetRejectCount(), before) << "the last lane takes a joint goal";
  ctrl_.DeliverTargetMessage("hand3", 3, msg);
  EXPECT_EQ(ctrl_.GetTargetRejectCount(), before + 1)
      << "a device past the last lane must be refused, not swallowed";
}

// A hand reporting MORE channels than declared holds the extras at measured, not
// at a fresh zero from the computed buffer (cf. #265 on the arm).
TEST_F(JointThreeGroupTest, AHandReportingMoreChannelsThanDeclaredHoldsTheExtraAtMeasured) {
  constexpr int kWideFirstHand = kFirstHandDof + 2;
  constexpr int kWideSecondHand = kSecondHandDof + 2;
  ControllerState state = MakeThreeGroupState(kWideSecondHand);
  state.devices[1].num_channels = kWideFirstHand;
  for (std::size_t i = static_cast<std::size_t>(kFirstHandDof);
       i < static_cast<std::size_t>(kWideFirstHand); ++i) {
    state.devices[1].positions[i] = MeasuredFirstHand(i);
  }

  ControllerOutput out = ctrl_.Compute(state);
  for (int t = 0; t < 5; ++t) {
    state.iteration = static_cast<uint64_t>(t + 2);
    out = ctrl_.Compute(state);
  }

  ASSERT_EQ(out.devices[1].num_channels, kWideFirstHand);
  ASSERT_EQ(out.devices[2].num_channels, kWideSecondHand);
  for (std::size_t i = 0; i < static_cast<std::size_t>(kWideFirstHand); ++i) {
    EXPECT_NEAR(out.devices[1].commands[i], MeasuredFirstHand(i), 1e-9) << "first hand " << i;
  }
  for (std::size_t i = 0; i < static_cast<std::size_t>(kWideSecondHand); ++i) {
    EXPECT_NEAR(out.devices[2].commands[i], MeasuredSecondHand(i), 1e-9) << "second hand " << i;
  }
}
