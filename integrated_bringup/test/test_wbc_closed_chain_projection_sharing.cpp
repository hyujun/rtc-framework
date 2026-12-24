// #175: the WBC controller runs the closed-chain projection ONCE per tick.
// Two things, both observable only at controller level:
//  1. 2→1: the reduced-dynamics provider and the fingertip FK read the same
//     projection; pose values cannot show how often it ran, a counter can.
//  2. Input provenance: the q cache HOLDS per block, so a projection that ran
//     this tick may carry last tick's input. Feeding two wrappers the same q_a
//     cannot show that; narrowing or holing the device can.
// Bring-up replays the shipped ur5e_p1b config with the real URDF/closure
// (test_device_readability_gate.cpp stands up no URDF, so no closure).
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"
#include "ur5e_p1b_test_fixture.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#ifndef RTC_WBC_CONFIG_DIR
#error "RTC_WBC_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using integrated_bringup::DemoWbcController;
using rtc::ControllerOutput;
using rtc::ControllerState;
namespace fx = integrated_bringup::testfx;

// The shipped config, not an inline copy that would keep passing after the
// shipped one changes.
YAML::Node ShippedWbcConfig(const char* robot) {
  const std::string path =
      std::string(RTC_WBC_CONFIG_DIR) + "/" + robot + "/controllers/demo_wbc_controller.yaml";
  YAML::Node root = YAML::LoadFile(path);
  return root["demo_wbc_controller"];
}

class ClosedChainProjectionTest : public ::testing::Test {
 protected:
  void SetUp() override {
    ctrl_ = std::make_unique<DemoWbcController>("");
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wbc_closed_chain_projection_test");

    // Production bring-up order (rt_controller_node_params.cpp). on_configure's
    // InitClik sets clik_tcp_frame_idx_, the fingertip block's entry gate.
    ctrl_->SetSystemModelConfig(fx::SharedUr5eP1bModelConfig());
    ctrl_->SetSharedModelBuilder(fx::SharedUr5eP1bBuilder());
    ctrl_->SetControlRate(1.0 / fx::kUr5eDt);
    const YAML::Node cfg = ShippedWbcConfig("ur5e_p1b");
    ASSERT_TRUE(cfg) << "shipped ur5e_p1b demo_wbc_controller.yaml 을 못 읽었다";
    ctrl_->LoadConfig(cfg);
    ctrl_->SetDeviceNameConfigs(fx::MakeUr5eP1bDeviceConfigs());
    configured_ = ctrl_->on_configure(rclcpp_lifecycle::State{}, node_, cfg) ==
                  DemoWbcController::CallbackReturn::SUCCESS;
    ASSERT_TRUE(configured_) << "on_configure 실패 — 이 파일의 모든 단언이 공허해진다";

    state_ = fx::MakeUr5eP1bState();
    // First tick: cache seed + one projection.
    last_out_ = ctrl_->Compute(state_);
  }

  void TearDown() override {
    ctrl_.reset();
    node_.reset();
  }

  void Tick() {
    state_.iteration += 1;
    last_out_ = ctrl_->Compute(state_);
  }

  /// #248 walk-in: the projection seed starts at the closure reference with a
  /// clamped per-tick step (0.05), so the fingertip is held until it arrives.
  /// Bounded, so "never" fails instead of hanging.
  void WarmUpUntilFingertipValid() {
    constexpr int kMaxWarmupTicks = 600;
    for (int i = 0; i < kMaxWarmupTicks && !last_out_.task_link_pose_valid[0]; ++i) {
      Tick();
    }
    ASSERT_TRUE(last_out_.task_link_pose_valid[0])
        << "walk-in 이 " << kMaxWarmupTicks << " tick 안에 안 끝났다 — 이후 단언이 공허해진다";
  }

  /// Moves the arm INSIDE the seed clamp; past it the tick holds regardless of
  /// the gate and a provenance test would pass for the wrong reason.
  void NudgeArm() {
    constexpr double kStep = 0.005;  // ‖Δ‖ ≈ 0.012 < 0.05
    for (int i = 0; i < fx::kUr5eArmDof; ++i) {
      state_.devices[0].positions[static_cast<std::size_t>(i)] += kStep;
    }
  }

  [[nodiscard]] static bool SamePosition(const ControllerOutput& a, const ControllerOutput& b) {
    return a.task_link_poses[0].position == b.task_link_poses[0].position;
  }

  std::unique_ptr<DemoWbcController> ctrl_;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  ControllerState state_{};
  ControllerOutput last_out_{};
  bool configured_{false};
};

// ── The 2→1 projection (structure + counter) ────────────────────────────────
TEST_F(ClosedChainProjectionTest, FingertipFkSharesTheReducedDynamicsProjection) {
  ASSERT_TRUE(ctrl_->HandFkSharesProjectionForTesting())
      << "closed-chain 로봇인데 fingertip FK 가 자기 사영을 갖고 있다 — 2→1 이 배선되지 않았다";

  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());

  const std::uint32_t seq0 = ctrl_->ReducedProjectionSeqForTesting();
  constexpr int kTicks = 20;
  for (int i = 0; i < kTicks; ++i) {
    Tick();
  }

  EXPECT_EQ(ctrl_->ReducedProjectionSeqForTesting() - seq0, static_cast<std::uint32_t>(kTicks))
      << "정상 tick 은 사영을 정확히 1회 돌려야 한다";
  EXPECT_EQ(ctrl_->HandFkProjectionCountForTesting(), 0U)
      << "fingertip FK 가 직접 사영하면 tick 당 2회로 돌아간 것이다";

  // The fingertip must also reach the publish surface: right counters with no
  // pose is a regression, not an optimisation.
  const ControllerOutput& out = last_out_;
  bool any_valid = false;
  for (std::size_t f = 0; f < out.task_link_pose_valid.size(); ++f) {
    any_valid = any_valid || out.task_link_pose_valid[f];
  }
  EXPECT_TRUE(any_valid) << "fingertip TF 가 하나도 안 실린다 — 공유가 pose 를 죽였다";
}

// ── Ticks with the arm gate closed (width) ──────────────────────────────────
// NOT a mutation sensor for the provenance gate: a closed arm gate makes the
// cache hold every block, so adopting and holding give the same value. It pins
// that the block-hold reaches the fingertip (the gate's own sensor is
// NeverFreshHandNeverPublishesAFingertipTf).
TEST_F(ClosedChainProjectionTest, NarrowArmDoesNotRefreshFingertipPose) {
  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());
  const ControllerOutput good = last_out_;

  // Close the gate and move inside the clamp.
  state_.devices[0].num_channels = fx::kUr5eArmDof - 1;
  NudgeArm();
  const std::uint32_t seq_before = ctrl_->ReducedProjectionSeqForTesting();
  Tick();
  const ControllerOutput narrow = last_out_;

  EXPECT_NE(ctrl_->ReducedProjectionSeqForTesting(), seq_before)
      << "전제: 좁은 tick 에도 사영 자체는 돈다 (그래서 실행 카운터만으로는 부족하다)";
  EXPECT_TRUE(SamePosition(narrow, good))
      << "cache 가 hold 한 블록으로 돌린 사영을 fingertip 이 fresh 로 채택했다";

  // Positive control: with the gate open the same perturbation MUST move the pose.
  state_.devices[0].num_channels = fx::kUr5eArmDof;
  Tick();
  EXPECT_FALSE(SamePosition(last_out_, good))
      << "positive control 실패 — 섭동 자체가 관측 불가능해서 위 단언이 공허하다";
}

// ── Ticks with the arm gate closed (hole, #284) ─────────────────────────────
// Width is fine but one slot was not written, which narrowing cannot reproduce.
// Likewise a sensor for "a hole closes the gate" reaching this path, not for
// the gate's mutation.
TEST_F(ClosedChainProjectionTest, HoledArmSlotDoesNotRefreshFingertipPose) {
  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());
  const ControllerOutput good = last_out_;

  state_.devices[0].hole_mask = (static_cast<std::uint64_t>(1) << 2);  // 슬롯 2 미기입
  NudgeArm();
  Tick();
  EXPECT_TRUE(SamePosition(last_out_, good))
      << "구멍 난 슬롯이 섞인 사영을 fingertip 이 채택했다 (#284 축)";

  state_.devices[0].hole_mask = 0;
  Tick();
  EXPECT_FALSE(SamePosition(last_out_, good))
      << "positive control 실패 — 구멍만 메웠는데도 pose 가 안 움직인다";
}

// ── ★ The gate's real line of defence: a never-fresh input yields no TF ─────
// The only observable split is a hand block that is NEVER updated again (arm
// gate or a moving arm cannot show it: fingertips are cached hand-root
// relative). SetUp's first tick seeds the hand block once; with the gate closed
// the projection still succeeds on it every tick, so without the provenance
// gate tick 1's hand shape would be published forever as a valid TF. Forcing
// the gate to `true` kills only this test.
// Closing the hand gate from the first tick would NOT work (PR #374 review,
// disproved by running it): the target slot is never seeded, the whole tick
// early-returns and the target-init gate, not provenance, would suppress TF.
TEST_F(ClosedChainProjectionTest, NeverFreshHandNeverPublishesAFingertipTf) {
  // Precondition: SetUp's first tick was full width.
  ASSERT_GT(ctrl_->ReducedProjectionSeqForTesting(), 0U)
      << "첫 tick 부터 사영이 안 돌면 이 테스트는 게이트가 아니라 target-init 을 잰다";

  // The hand gate stays closed; the arm keeps cache, projection and TSID running.
  state_.devices[1].num_channels = fx::kP1bHandDof - 1;

  constexpr int kTicks = 600;  // the warm-up budget
  for (int i = 0; i < kTicks; ++i) {
    Tick();
    ASSERT_FALSE(last_out_.task_link_pose_valid[0])
        << "tick " << i
        << ": 손이 한 번도 읽히지 않았는데 fingertip TF 가 발행됐다 — 측정된 적 없는 손 형상이 "
           "관측 lane 으로 나간다";
  }
  EXPECT_GT(ctrl_->ReducedProjectionSeqForTesting(), 0U)
      << "전제: 그 동안 사영 자체는 계속 돌았다 (실행 카운터만으로는 이 결함을 못 막는다)";

  // Reopening the gate publishes again: the withhold is not a latch.
  state_.devices[1].num_channels = fx::kP1bHandDof;
  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());
  EXPECT_TRUE(last_out_.task_link_pose_valid[0]);
}

// ── Recovery: the hold does not latch once provenance returns ───────────────
TEST_F(ClosedChainProjectionTest, FingertipRecoversAfterTheGateReopens) {
  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());
  const ControllerOutput good = last_out_;

  state_.devices[0].valid = false;
  Tick();
  EXPECT_TRUE(SamePosition(last_out_, good)) << "unreported device tick 은 직전 pose 를 지킨다";

  state_.devices[0].valid = true;
  NudgeArm();
  Tick();

  ASSERT_TRUE(last_out_.task_link_pose_valid[0]) << "복구 후에도 fingertip 이 안 실린다";
  EXPECT_FALSE(SamePosition(last_out_, good))
      << "게이트가 다시 열렸는데 fingertip 이 옛 pose 에 latch 됐다";
}

// ── Finite q + non-finite v: dynamics hold, the fingertip pose stays alive ──
// The fingertip reads the provider's handle, so the held that UpdateDynamics
// sets on the shared status must not drop a valid pose (kinematics snapshot).
TEST_F(ClosedChainProjectionTest, NonFiniteVelocityKeepsFingertipPoseAlive) {
  ASSERT_NO_FATAL_FAILURE(WarmUpUntilFingertipValid());
  const ControllerOutput good = last_out_;

  // Poison the measured velocity only; kinematics are still valid.
  for (int i = 0; i < fx::kUr5eArmDof; ++i) {
    state_.devices[0].velocities[static_cast<std::size_t>(i)] =
        std::numeric_limits<double>::quiet_NaN();
  }
  NudgeArm();
  Tick();
  const ControllerOutput& nan_v = last_out_;

  ASSERT_TRUE(nan_v.task_link_pose_valid[0])
      << "비유한 속도가 fingertip pose 를 죽였다 — 운동학 status 분리가 무너졌다";
  for (std::size_t k = 0; k < 3; ++k) {
    EXPECT_TRUE(std::isfinite(nan_v.task_link_poses[0].position[k])) << "NaN 이 pose 로 샜다";
  }
  EXPECT_FALSE(SamePosition(nan_v, good))
      << "위치는 움직였는데 pose 가 그대로면 dynamics 사유로 hold 된 것이다";
}

// ── Configure-time fallback: a serial robot does not share ──────────────────
TEST(ClosedChainProjectionSerialProfile, SerialRobotKeepsOwningPath) {
  auto ctrl = std::make_unique<DemoWbcController>("");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wbc_serial_profile_test");
  ctrl->SetSystemModelConfig(fx::SharedIiwa7LeapModelConfig());
  ctrl->SetSharedModelBuilder(fx::SharedIiwa7LeapBuilder());
  ctrl->SetControlRate(1.0 / fx::kDt);
  const YAML::Node cfg = ShippedWbcConfig("iiwa7_leap");
  ASSERT_TRUE(cfg);
  ctrl->LoadConfig(cfg);
  ctrl->SetDeviceNameConfigs(fx::MakeIiwa7LeapDeviceConfigs());
  ASSERT_EQ(ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg),
            DemoWbcController::CallbackReturn::SUCCESS);

  EXPECT_FALSE(ctrl->HandFkSharesProjectionForTesting())
      << "구속 없는 로봇에는 빌릴 사영이 없다 — owning(비활성) 경로여야 한다";
  ControllerState state = fx::MakeIiwa7LeapState();
  for (int i = 0; i < 5; ++i) {
    state.iteration += 1;
    (void)ctrl->Compute(state);
  }
  EXPECT_EQ(ctrl->ReducedProjectionSeqForTesting(), 0U) << "serial 로봇은 사영하지 않는다";
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
