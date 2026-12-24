// CombinedModelCache: the gate on the shared model scatter (#236 S7b).
//
// `ExtractFullState` turns a device reading into the configuration every FK /
// Jacobian / QP consumer runs on, and `q_curr_full_` PERSISTS across ticks: a
// bound of `min(arm_dof, nc0)` (#265) stops the out-of-range read only, leaving
// the skipped slots at their old value (zero on the first tick) — a partially
// stale or zero configuration. Only this file can show that, on a buffer that
// survives between calls. It needs a real model (the reorder map is built from
// joint names) but asserts configuration vectors only, never poses.

#include "integrated_bringup/support/combined_model_cache.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/logging.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include "rtc_base/types/types.hpp"
#include "rtc_controller_interface/device_readability.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "rtc_urdf_bridge/types.hpp"

namespace rub = rtc_urdf_bridge;

namespace {

using integrated_bringup::CombinedModelCache;
using rtc::ControllerState;

constexpr int kArmDof = 7;  // iiwa7

const std::vector<std::string>& ArmJointNames() {
  // devices.iiwa7.joint_state_names from config/iiwa7_leap/sim.yaml.
  static const std::vector<std::string> names{"A1", "A2", "A3", "A4", "A5", "A6", "A7"};
  return names;
}

double MeasuredArm(std::size_t i) {
  return 0.11 + 0.07 * static_cast<double>(i);
}

double SecondReading(std::size_t i) {
  return -0.41 - 0.03 * static_cast<double>(i);
}

ControllerState MakeState(int arm_channels, double (*value)(std::size_t)) {
  ControllerState state{};
  state.num_devices = 1;
  state.dt = 0.002;
  auto& dev0 = state.devices[0];
  dev0.num_channels = arm_channels;
  dev0.valid = true;
  // Reported channels only: an unreported joint presents as a finite zero.
  for (std::size_t i = 0; i < static_cast<std::size_t>(arm_channels); ++i) {
    dev0.positions[i] = value(i);
    dev0.velocities[i] = 0.0;
  }
  return state;
}

// MakeState plus a velocity lane with its own per-slot record (#446); MakeState
// itself leaves the masks zero (a producer that predates the field).
ControllerState MakeStateWithVelocity(int arm_channels, double (*pos)(std::size_t),
                                      double (*vel)(std::size_t), uint64_t velocity_holes) {
  ControllerState state = MakeState(arm_channels, pos);
  auto& dev0 = state.devices[0];
  for (std::size_t i = 0; i < static_cast<std::size_t>(arm_channels); ++i) {
    dev0.velocities[i] = vel(i);
  }
  dev0.velocity_hole_mask = velocity_holes;
  return state;
}

double MeasuredVel(std::size_t i) {
  return 0.9 - 0.13 * static_cast<double>(i);
}

double SecondVel(std::size_t i) {
  return -2.4 + 0.21 * static_cast<double>(i);
}

// The iiwa7_leap model both fixtures load.
rub::ModelConfig CombinedModelConfig() {
  rub::ModelConfig cfg;
  cfg.urdf_path = ament_index_cpp::get_package_share_directory("robot_descriptions") +
                  "/robots/iiwa7_leap/urdf/iiwa7_with_leap_right.urdf.xacro";
  cfg.root_joint_type = "fixed";
  cfg.sub_models.push_back({"iiwa7", "link_0", "ee_link"});
  cfg.tree_models.push_back(
      {"wbc", "link_0", {"thumb_tip_head", "index_tip_head", "middle_tip_head", "ring_tip_head"}});
  return cfg;
}

class CombinedModelCacheGateTest : public ::testing::Test {
 protected:
  CombinedModelCache cache_;
  std::shared_ptr<rub::PinocchioModelBuilder> builder_;
  rclcpp::Logger logger_ = rclcpp::get_logger("combined_model_cache_gate_test");

  void SetUp() override {
    ASSERT_NO_THROW(builder_ = std::make_shared<rub::PinocchioModelBuilder>(CombinedModelConfig()));

    ASSERT_TRUE(cache_.InitModel(*builder_, {}, "[test]", logger_));
    cache_.BuildReorderMap(&ArmJointNames(), nullptr, kArmDof, "[test]", logger_);
    ASSERT_TRUE(cache_.reorder_valid()) << "fixture precondition: the arm joint names must map";
  }

  // The value the model currently holds for external arm index `i`.
  double ModelValue(int i) const { return cache_.q()[cache_.ext_to_pin_q(i)]; }

  double ModelVelocity(int i) const { return cache_.v()[cache_.ext_to_pin_v(i)]; }
};

// The velocity lane is judged separately (#446): h(q, v) must not be fed a
// velocity nobody wrote. The first case is what makes the other two mean
// anything.

TEST_F(CombinedModelCacheGateTest, AReportedVelocityLaneIsScattered) {
  ControllerState full = MakeStateWithVelocity(kArmDof, MeasuredArm, MeasuredVel, 0);
  cache_.ExtractFullState(full, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelVelocity(i), MeasuredVel(static_cast<std::size_t>(i)), 1e-12) << "joint " << i;
  }
}

TEST_F(CombinedModelCacheGateTest, AHoledVelocityLaneScattersNothingRatherThanASplice) {
  ControllerState full = MakeStateWithVelocity(kArmDof, MeasuredArm, MeasuredVel, 0);
  cache_.ExtractFullState(full, kArmDof, 0);

  // Only the velocity lane is one slot short. Writing the slots this message
  // reached would splice this tick's velocity with history, with nothing to
  // mark the seam.
  ControllerState holed =
      MakeStateWithVelocity(kArmDof, SecondReading, SecondVel, 1ULL << (kArmDof - 1));
  cache_.ExtractFullState(holed, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    // The POSITIONS gate is untouched by the velocity hole: fails if the lane
    // term is folded into IsDeviceReadable instead of asked separately.
    EXPECT_NEAR(ModelValue(i), SecondReading(static_cast<std::size_t>(i)), 1e-12)
        << "joint " << i << " lost a fresh position to a velocity-lane hole";
    EXPECT_NEAR(ModelVelocity(i), MeasuredVel(static_cast<std::size_t>(i)), 1e-12)
        << "joint " << i << " took part of a holed velocity lane";
  }
}

TEST_F(CombinedModelCacheGateTest, AnUnreportedVelocityLaneLeavesTheModelVelocityAtZero) {
  // The first-tick form, the one that reaches hardware: shipped drivers omit
  // JointState's `velocity`, so the lane arrives all holes. Zero is honest here;
  // the device's zero-initialised array must not be scattered as a measurement.
  ControllerState no_vel = MakeStateWithVelocity(kArmDof, MeasuredArm, MeasuredVel, ~0ULL);
  cache_.ExtractFullState(no_vel, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12) << "joint " << i;
    EXPECT_NEAR(ModelVelocity(i), 0.0, 1e-12) << "joint " << i;
  }
  // And a consumer that cannot live with that can see it.
  EXPECT_TRUE(rtc::IsDeviceReadable(no_vel.devices[0], kArmDof));
  EXPECT_FALSE(rtc::IsLaneReadable(no_vel.devices[0], rtc::StateLane::kVelocity, kArmDof));
}

TEST_F(CombinedModelCacheGateTest, AReadableDeviceIsScattered) {
  // Positive control: the "unchanged" assertions below would otherwise pass on
  // a helper that never writes.
  ControllerState full = MakeState(kArmDof, MeasuredArm);
  cache_.ExtractFullState(full, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12) << "joint " << i;
  }
}

TEST_F(CombinedModelCacheGateTest, ANarrowDeviceScattersNothingRatherThanAPrefix) {
  // Seed the persistent buffer.
  ControllerState full = MakeState(kArmDof, MeasuredArm);
  cache_.ExtractFullState(full, kArmDof, 0);

  // A narrower reading: the bound alone would splice its first nc0 entries with
  // the previous tick's values, so the gate refuses the whole update.
  ControllerState narrow = MakeState(kArmDof - 3, SecondReading);
  cache_.ExtractFullState(narrow, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12)
        << "joint " << i << " took part of an unreadable device's reading";
  }
}

TEST_F(CombinedModelCacheGateTest, ANarrowFirstReadingLeavesTheModelAtItsInitialisedValue) {
  // The first-tick form: slots past nc0 are the zeros SelectModel allocated, so
  // scattering the prefix would give a partially-ZERO configuration (§3.7).
  ControllerState narrow = MakeState(kArmDof - 3, MeasuredArm);
  cache_.ExtractFullState(narrow, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), 0.0, 1e-12)
        << "joint " << i << " was scattered from a device that never reported it";
  }
}

TEST_F(CombinedModelCacheGateTest, AnUnreportedDeviceScattersNothing) {
  ControllerState full = MakeState(kArmDof, MeasuredArm);
  cache_.ExtractFullState(full, kArmDof, 0);

  ControllerState invalid = MakeState(kArmDof, SecondReading);
  invalid.devices[0].valid = false;
  cache_.ExtractFullState(invalid, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12) << "joint " << i;
  }
}

TEST_F(CombinedModelCacheGateTest, AWideDeviceIsScatteredAndBounded) {
  // Over-reporting is a normal input, bounded at arm_dof_.
  ControllerState wide = MakeState(rtc::kMaxDeviceChannels, MeasuredArm);
  cache_.ExtractFullState(wide, kArmDof, 0);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12) << "joint " << i;
  }
}

// The HAND half (#291): a partial hand refresh would splice fingers [0, nc1)
// from this tick with the rest from whenever they were last written, and every
// consumer (fingertip FK, closed-chain blocks) is a function of the whole hand.
// A coherent configuration one tick old is defensible; a splice is not.

constexpr int kHandDof = 16;  // leap right

const std::vector<std::string>& HandJointNames() {
  // devices.leap.joint_state_names from config/iiwa7_leap/sim.yaml — thumb
  // first, matching the shipped controller-facing order.
  static const std::vector<std::string> names{"12", "13", "14", "15", "0", "1", "2",  "3",
                                              "4",  "5",  "6",  "7",  "8", "9", "10", "11"};
  return names;
}

double MeasuredHand(std::size_t i) {
  return -0.23 - 0.05 * static_cast<double>(i);
}

double SecondHandReading(std::size_t i) {
  return 0.37 + 0.02 * static_cast<double>(i);
}

ControllerState MakeTwoDeviceState(int arm_channels, int hand_channels,
                                   double (*arm_value)(std::size_t),
                                   double (*hand_value)(std::size_t)) {
  ControllerState state = MakeState(arm_channels, arm_value);
  state.num_devices = 2;
  auto& dev1 = state.devices[1];
  dev1.num_channels = hand_channels;
  dev1.valid = true;
  for (std::size_t i = 0; i < static_cast<std::size_t>(hand_channels); ++i) {
    dev1.positions[i] = hand_value(i);
    dev1.velocities[i] = 0.0;
  }
  return state;
}

class CombinedModelCacheHandGateTest : public ::testing::Test {
 protected:
  CombinedModelCache cache_;
  std::shared_ptr<rub::PinocchioModelBuilder> builder_;
  rclcpp::Logger logger_ = rclcpp::get_logger("combined_model_cache_hand_gate_test");

  void SetUp() override {
    ASSERT_NO_THROW(builder_ = std::make_shared<rub::PinocchioModelBuilder>(CombinedModelConfig()));

    ASSERT_TRUE(cache_.InitModel(*builder_, {}, "[test]", logger_));
    cache_.BuildReorderMap(&ArmJointNames(), &HandJointNames(), kArmDof + kHandDof, "[test]",
                           logger_);
    ASSERT_TRUE(cache_.reorder_valid())
        << "fixture precondition: arm AND hand joint names must both map";
  }

  double ModelValue(int i) const { return cache_.q()[cache_.ext_to_pin_q(i)]; }

  double HandModelValue(int i) const { return cache_.q()[cache_.ext_to_pin_q(kArmDof + i)]; }
};

TEST_F(CombinedModelCacheHandGateTest, AReadableHandIsScattered) {
  // Positive control: the "unchanged" assertions below would otherwise pass on
  // a helper that stopped writing the hand block.
  ControllerState full = MakeTwoDeviceState(kArmDof, kHandDof, MeasuredArm, MeasuredHand);
  cache_.ExtractFullState(full, kArmDof, kHandDof);

  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_NEAR(HandModelValue(i), MeasuredHand(static_cast<std::size_t>(i)), 1e-12)
        << "finger " << i;
  }
}

TEST_F(CombinedModelCacheHandGateTest, ANarrowHandScattersNothingRatherThanAPrefix) {
  ControllerState full = MakeTwoDeviceState(kArmDof, kHandDof, MeasuredArm, MeasuredHand);
  cache_.ExtractFullState(full, kArmDof, kHandDof);

  // A narrower hand: by ModelChannelBound alone six fingers would take the new
  // reading and ten keep the old — a posture the robot was never in.
  ControllerState narrow = MakeTwoDeviceState(kArmDof, 6, MeasuredArm, SecondHandReading);
  cache_.ExtractFullState(narrow, kArmDof, kHandDof);

  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_NEAR(HandModelValue(i), MeasuredHand(static_cast<std::size_t>(i)), 1e-12)
        << "finger " << i << " took part of an unreadable hand's reading";
  }
}

TEST_F(CombinedModelCacheHandGateTest, ANarrowFirstHandReadingLeavesTheHandBlockAtZero) {
  // The first-tick form: a prefix scatter would give six real fingers and ten at
  // the origin.
  ControllerState narrow = MakeTwoDeviceState(kArmDof, 6, MeasuredArm, MeasuredHand);
  cache_.ExtractFullState(narrow, kArmDof, kHandDof);

  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_NEAR(HandModelValue(i), 0.0, 1e-12)
        << "finger " << i << " was scattered from a hand that never reported it";
  }
}

TEST_F(CombinedModelCacheHandGateTest, AnUnreadableHandDoesNotBlockTheArmScatter) {
  // The asymmetry of the gate placement (§3.7 secondary passthrough): an
  // unreadable ARM returns early and invalidates the hand too (one model), an
  // unreadable HAND must leave the arm scatter intact.
  ControllerState narrow = MakeTwoDeviceState(kArmDof, 6, MeasuredArm, MeasuredHand);
  cache_.ExtractFullState(narrow, kArmDof, kHandDof);

  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(ModelValue(i), MeasuredArm(static_cast<std::size_t>(i)), 1e-12)
        << "arm joint " << i << " was withheld because the HAND was narrow";
  }
}

TEST_F(CombinedModelCacheHandGateTest, AWideHandIsScatteredAndBounded) {
  // Over-reporting is a normal input on this axis too.
  ControllerState wide = MakeTwoDeviceState(kArmDof, kHandDof + 8, MeasuredArm, MeasuredHand);
  cache_.ExtractFullState(wide, kArmDof, kHandDof);

  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_NEAR(HandModelValue(i), MeasuredHand(static_cast<std::size_t>(i)), 1e-12)
        << "finger " << i;
  }
}

}  // namespace
