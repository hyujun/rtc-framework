// DemoWbcController launch-profile activation gate (#350).
//
// A launch may drop the MPC core reservation, shrinking the cset shield, while
// the controller YAML (or a mid-session switch) still says mpc.enabled: true.
// Activating then puts SCHED_FIFO 60 on a core shared with user work. Pinned:
//   * an unknown profile reserves rather than refuses (a typo cannot block
//     activation on a box whose shield holds the cores);
//   * the refusal precedes on_activate's first side effect: the CM never calls
//     on_deactivate for a failed target, so anything earlier stays half-active.
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"
#include "rtc_base/testing/rlimit_nproc_guard.hpp"

#include <lifecycle_msgs/msg/state.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <memory>
#include <string_view>

namespace {

using integrated_bringup::DemoWbcController;
using rtc::RTControllerInterface;

// The gate does not care which transition `prev` names.
rclcpp_lifecycle::State InactiveState() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

// `mpc_enabled_` is set as deployment does, from YAML through ConfigureMpc. That
// runs after LoadConfig's model guard, hence the UR5e URDF. The shipped config
// with one key flipped: a hand-built node would copy the schema and rot.
// The controller is neither copyable nor movable, so it is configured in place.
void Configure(DemoWbcController& ctrl, bool mpc_enabled, std::string_view profile) {
  YAML::Node cfg = YAML::LoadFile(RTC_WBC_CONFIG_PATH)["demo_wbc_controller"];
  // tsid names hand contact frames absent from the arm-only URDF, and has no
  // bearing on which threads may spawn.
  cfg.remove("tsid");
  cfg["mpc"]["enabled"] = mpc_enabled;
  ctrl.LoadConfig(cfg);
  ctrl.SetLayoutProfile(profile);
}

// A controller whose LoadConfig can reach ConfigureMpc.
std::unique_ptr<DemoWbcController> MakeController() {
  return std::make_unique<DemoWbcController>(RTC_UR5E_URDF_PATH);
}

TEST(WbcLayoutProfileGate, OnlyTheDeclaredOptOutDropsMpc) {
  EXPECT_TRUE(DemoWbcController::LayoutProfileDropsMpc(DemoWbcController::kMpcOffLayoutProfile));

  // Everything else reserves; "" is what a node reports with no parameter set.
  EXPECT_FALSE(DemoWbcController::LayoutProfileDropsMpc(DemoWbcController::kDefaultLayoutProfile));
  EXPECT_FALSE(DemoWbcController::LayoutProfileDropsMpc(""));
  EXPECT_FALSE(DemoWbcController::LayoutProfileDropsMpc("mpc_offf"));
  EXPECT_FALSE(DemoWbcController::LayoutProfileDropsMpc("MPC_OFF"));
  EXPECT_FALSE(DemoWbcController::LayoutProfileDropsMpc("off"));
}

TEST(WbcLayoutProfileGate, RefusesMpcEnabledConfigUnderTheOptOutProfile) {
  auto owned = MakeController();
  auto& ctrl = *owned;
  Configure(ctrl, /*mpc_enabled=*/true, DemoWbcController::kMpcOffLayoutProfile);

  EXPECT_EQ(ctrl.on_activate(InactiveState()), RTControllerInterface::CallbackReturn::FAILURE);
}

TEST(WbcLayoutProfileGate, TsidOnlyConfigActivatesUnderTheOptOutProfile) {
  // The profile refuses a *configuration*, not a controller type (D13): the
  // TSID-only WBC is what an MPC-off launch runs.
  auto owned = MakeController();
  auto& ctrl = *owned;
  Configure(ctrl, /*mpc_enabled=*/false, DemoWbcController::kMpcOffLayoutProfile);

  EXPECT_NE(ctrl.on_activate(InactiveState()), RTControllerInterface::CallbackReturn::FAILURE);
}

TEST(WbcLayoutProfileGate, MpcEnabledConfigActivatesUnderTheDefaultProfile) {
  // Bit invariance: a launch that never mentions enable_mpc is unchanged (#350).
  auto owned = MakeController();
  auto& ctrl = *owned;
  Configure(ctrl, /*mpc_enabled=*/true, DemoWbcController::kDefaultLayoutProfile);

  EXPECT_NE(ctrl.on_activate(InactiveState()), RTControllerInterface::CallbackReturn::FAILURE);
}

TEST(WbcLayoutProfileGate, ProfileIsNotLatchedByARefusal) {
  // The operator's fix is to relaunch: a refusal must not stick.
  auto owned = MakeController();
  auto& ctrl = *owned;
  Configure(ctrl, /*mpc_enabled=*/true, DemoWbcController::kMpcOffLayoutProfile);
  ASSERT_EQ(ctrl.on_activate(InactiveState()), RTControllerInterface::CallbackReturn::FAILURE);

  ctrl.SetLayoutProfile(DemoWbcController::kDefaultLayoutProfile);
  EXPECT_NE(ctrl.on_activate(InactiveState()), RTControllerInterface::CallbackReturn::FAILURE);
}

// A multi-threaded solver (`mpc.solver.num_threads` > 1) needs worker slots from
// the launch profile. A factory refusal of one fails activation instead of
// falling back to the mock engine (which would look active with no solver);
// other failures keep the fallback. The arm-only fixture never reaches the
// handler engine, so the rule is pinned on its own.
TEST(WbcLayoutProfileGate, OnlyARefusedThreadedSolverSkipsTheMockFallback) {
  rtc::mpc::MPCFactoryStatus refused{};
  refused.error = rtc::mpc::MPCFactoryError::kHandlerInitFailed;
  refused.init_error = rtc::mpc::MPCInitError::kInvalidSolverConfig;
  refused.requested_threads = 2;
  EXPECT_TRUE(DemoWbcController::MpcFactoryFailureRefusesActivation(refused, false));

  rtc::mpc::MPCFactoryStatus one_thread = refused;
  one_thread.requested_threads = 1;
  EXPECT_FALSE(DemoWbcController::MpcFactoryFailureRefusesActivation(one_thread, false))
      << "a one-thread failure keeps the mock fallback";

  rtc::mpc::MPCFactoryStatus other = refused;
  other.init_error = rtc::mpc::MPCInitError::kOCPBuildFailed;
  EXPECT_FALSE(DemoWbcController::MpcFactoryFailureRefusesActivation(other, false))
      << "a failure that is not the solver config keeps the mock fallback";

  rtc::mpc::MPCFactoryStatus ok{};
  ok.requested_threads = 4;
  EXPECT_FALSE(DemoWbcController::MpcFactoryFailureRefusesActivation(ok, true));
}

// The MPC thread cannot be created (RLIMIT_NPROC lowered) during on_activate.
// SpawnMpcThreadIfNeeded is noexcept, so an escaping thread error terminates:
// a death test contains it. The child exits 0 when activation was refused, the
// refusal stays latched, and a reconfigure clears it.
TEST(WbcMpcSpawn, ThreadSpawnFailureRefusesActivation) {
  if (!rtc::testing::NprocLimitBites()) {
    RecordProperty("thread_create_failure_path",
                   "NOT_EVALUATED (privileged: RLIMIT_NPROC does not bind)");
    GTEST_SKIP() << "RLIMIT_NPROC does not refuse thread creation in this process";
  }
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
      {
        auto owned = MakeController();
        auto& ctrl = *owned;
        Configure(ctrl, /*mpc_enabled=*/true, DemoWbcController::kDefaultLayoutProfile);
        RTControllerInterface::CallbackReturn under_limit{};
        {
          rtc::testing::ScopedNprocLimit limit;
          if (!limit.Lowered()) {
            _exit(5);
          }
          under_limit = ctrl.on_activate(InactiveState());
        }
        if (under_limit != RTControllerInterface::CallbackReturn::FAILURE) {
          _exit(2);
        }
        if (ctrl.on_activate(InactiveState()) != RTControllerInterface::CallbackReturn::FAILURE) {
          _exit(3);  // the refusal must stay latched until a reconfigure
        }
        Configure(ctrl, /*mpc_enabled=*/true, DemoWbcController::kDefaultLayoutProfile);
        _exit(ctrl.on_activate(InactiveState()) != RTControllerInterface::CallbackReturn::FAILURE
                  ? 0
                  : 4);
      },
      ::testing::ExitedWithCode(0), "");
}

}  // namespace
