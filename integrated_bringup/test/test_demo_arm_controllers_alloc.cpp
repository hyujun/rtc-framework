// ── demo_joint / task / compliance / wbc: allocation on the RT tick (RT-1) ──
//
// Compute() is the control tick. Two gates, in this one translation unit: the
// operator-new gate sees every C++ allocation of the process; the C-level gate
// (rtc_base's malloc_gate) also sees Eigen's aligned allocator and allocations
// made inside libraries compiled elsewhere.
//
// Claimed, on the shipped iiwa7_leap configs: after the seed ticks, a hold tick,
// an E-STOP tick and the tick after its release make NO allocation under either
// gate. The WBC's TSID tick solves a QP whose solver allocates internally
// (invariants.md §알려진 위반 4): there only operator new is claimed and the
// malloc count is recorded; its kFallback tick, which solves nothing, is held to
// both. The positive control proves both gates see an allocation made inside a
// library.

#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "integrated_bringup/controllers/demo_joint_controller.hpp"
#include "integrated_bringup/controllers/demo_task_controller.hpp"
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"
#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_controllers/testing/alloc_gate.hpp"
#include "shipped_config_test_fixture.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/multibody/data.hpp>
#pragma GCC diagnostic pop

#include <cstddef>
#include <memory>
#include <string>

namespace {

using integrated_bringup::DemoComplianceController;
using integrated_bringup::DemoJointController;
using integrated_bringup::DemoTaskController;
using integrated_bringup::DemoWbcController;
using integrated_bringup::WbcPhase;
using namespace integrated_bringup::testfx;  // NOLINT(google-build-using-namespace)

const char* const kProfile = "iiwa7_leap";
constexpr int kSeedTicks = 5;

struct Counts {
  std::size_t op_new{0};
  std::size_t c_malloc{0};
};

template <typename Controller>
Counts GatedTick(Controller& ctrl, rtc::ControllerState& state) {
  state.iteration += 1;
  Counts counts;
  {
    rtc::testing::ScopedAllocGate new_gate;
    rtc::testing::ScopedMallocGate malloc_gate;
    const rtc::ControllerOutput out = ctrl.Compute(state);
    (void)out;
    counts.op_new = new_gate.count();
    counts.c_malloc = malloc_gate.count();
  }
  return counts;
}

YAML::Node ShippedConfig(const char* key) {
  YAML::Node cfg = ShippedControllerNode(kProfile, key);
  MergeShippedShared(cfg, kProfile);
  return cfg;
}

template <typename Controller>
void Prepare(Controller& ctrl, const YAML::Node& cfg) {
  ctrl.SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl.SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl.SetControlRate(1.0 / kDt);
  ctrl.LoadConfig(cfg);
  ctrl.SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
}

rclcpp_lifecycle::State InactiveState() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

TEST(DemoArmControllersAlloc, TheGatesSeeAnAllocationMadeInsideALibrary) {
  const auto model = SharedIiwa7LeapBuilder()->GetFullModel();
  std::size_t seen = 0;
  {
    rtc::testing::ScopedAllocGate new_gate;
    rtc::testing::ScopedMallocGate malloc_gate;
    const pinocchio::Data data(*model);  // allocates inside libpinocchio / Eigen
    (void)data;
    seen = new_gate.count() + malloc_gate.count();
  }
  EXPECT_GT(seen, 0U) << "neither gate saw a library allocation — the claims below are vacuous";
}

template <typename Controller>
struct ConfigKey;

template <>
struct ConfigKey<DemoJointController> {
  static constexpr const char* value = "demo_joint_controller";
};

template <>
struct ConfigKey<DemoTaskController> {
  static constexpr const char* value = "demo_task_controller";
};

template <>
struct ConfigKey<DemoComplianceController> {
  static constexpr const char* value = "demo_compliance_controller";
};

template <typename Controller>
class ArmControllerAlloc : public ::testing::Test {};

using ArmControllers =
    ::testing::Types<DemoJointController, DemoTaskController, DemoComplianceController>;
TYPED_TEST_SUITE(ArmControllerAlloc, ArmControllers);

TYPED_TEST(ArmControllerAlloc, HoldEstopAndReleaseTicksAreAllocationFree) {
  auto ctrl = std::make_unique<TypeParam>("", typename TypeParam::Gains{});
  Prepare(*ctrl, ShippedConfig(ConfigKey<TypeParam>::value));
  ASSERT_EQ(ctrl->on_activate(InactiveState()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  rtc::ControllerState state = MakeIiwa7LeapState();
  for (int i = 0; i < kSeedTicks; ++i) {
    state.iteration += 1;
    ASSERT_TRUE(ctrl->Compute(state).valid);  // seed + first-tick self-init: not the claim
  }

  const auto expect_clean = [&](const char* what) {
    const Counts c = GatedTick(*ctrl, state);
    EXPECT_EQ(c.op_new, 0U) << what << ": operator new on the tick (RT-1)";
    EXPECT_EQ(c.c_malloc, 0U) << what << ": malloc on the tick (RT-1)";
  };
  for (int i = 0; i < 20; ++i) {
    expect_clean("hold");
  }
  ctrl->TriggerEstop();
  expect_clean("estop");
  ctrl->ClearEstop();
  expect_clean("release");
}

TEST(WbcControllerAlloc, TheTsidTickMakesNoOperatorNewAndTheFallbackTickNoAllocationAtAll) {
  auto ctrl = std::make_unique<DemoWbcController>("");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("wbc_alloc_test");
  const YAML::Node cfg = ShippedConfig("demo_wbc_controller");
  Prepare(*ctrl, cfg);
  ASSERT_EQ(ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg),
            DemoWbcController::CallbackReturn::SUCCESS);
  rtc::ControllerState state = MakeIiwa7LeapState();
  for (int i = 0; i < kSeedTicks; ++i) {
    state.iteration += 1;
    ASSERT_TRUE(ctrl->Compute(state).valid);
  }

  std::size_t solver_malloc = 0;
  for (int i = 0; i < 20; ++i) {
    const Counts c = GatedTick(*ctrl, state);
    EXPECT_EQ(c.op_new, 0U) << "TSID tick " << i << ": operator new (RT-1)";
    solver_malloc += c.c_malloc;
  }
  ASSERT_TRUE(ctrl->GetWbcStateForTesting().tsid_solver_ok)
      << "the gated ticks did not solve the QP";
  RecordProperty("tsid_tick_malloc_over_20_ticks", std::to_string(solver_malloc));

  // kFallback leaves for kIdle on grasp_cmd 0, inside the same Compute: hold it.
  ctrl->SetGraspCmdForTesting(1);
  for (int i = 0; i < 5; ++i) {
    ctrl->ForcePhaseForTesting(WbcPhase::kFallback);
    const Counts c = GatedTick(*ctrl, state);
    ASSERT_EQ(ctrl->GetPhaseForTesting(), WbcPhase::kFallback)
        << "the tick was not a fallback tick";
    EXPECT_EQ(c.op_new, 0U) << "kFallback tick " << i << ": operator new (RT-1)";
    EXPECT_EQ(c.c_malloc, 0U) << "kFallback tick " << i << ": malloc (RT-1)";
  }
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
