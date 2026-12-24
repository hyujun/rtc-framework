// MujocoNativeBackend lanes: fingertip wrench (+ moment), WriteCommand direct
// copy and PD gains, joint-state reorder and receipt stamp, floating base and
// IMU (verdict, stamp and counter; shared or split subscriptions; configure
// refusals).

#include "integrated_bringup/backends/floating_base_conventions.hpp"
#include "integrated_bringup/backends/mujoco_native_backend.hpp"
#include "integrated_bringup/controllers/hand_sensor_layout.hpp"
#include "rtc_base/types/types.hpp"
#include "rtc_controller_manager/device_backend.hpp"
#include "rtc_controller_manager/device_state_cache.hpp"
#include <rtc_msgs/msg/joint_command.hpp>
#include <rtc_msgs/msg/sim_sensor.hpp>
#include <rtc_msgs/msg/sim_sensor_state.hpp>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;

// Per-fingertip inference stride, from the package's own SSoT.
constexpr std::size_t kInferStride = integrated_bringup::kHandInferenceValuesPerFingertipCapacity;

constexpr const char* kGroupName = "test_leap";
constexpr int kMaxMissedTicks = 5;
const std::vector<std::string> kWrenchTopics = {
    "/test_mujoco/ft0/contact_wrench",
    "/test_mujoco/ft1/contact_wrench",
    "/test_mujoco/ft2/contact_wrench",
    "/test_mujoco/ft3/contact_wrench",
};

/// The config of a mujoco_native group whose topics live under `ns`.
rtc::DeviceBackendConfig Config(const std::string& group, const std::string& ns) {
  rtc::DeviceBackendConfig cfg;
  cfg.group_name = group;
  cfg.type = "mujoco_native";
  cfg.state_topic = ns + "/joint_states";
  cfg.command_topic = ns + "/joint_command";
  return cfg;
}

rclcpp::QoS BestEffortQos() {
  rclcpp::QoS qos{1};
  qos.best_effort();
  return qos;
}

class MujocoNativeBackendTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::NodeOptions options;
    // Overrides are picked up by Configure's declare_parameter.
    const std::string prefix = std::string("devices.") + kGroupName + ".backend";
    options.parameter_overrides({
        rclcpp::Parameter(prefix + ".fingertip_wrench_topics", kWrenchTopics),
        rclcpp::Parameter(prefix + ".max_consecutive_missed_ticks",
                          static_cast<int64_t>(kMaxMissedTicks)),
    });
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_backend", options);
    state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    const auto cfg = Config(kGroupName, "/test_mujoco");
    backend_ = std::make_unique<rtc::MujocoNativeBackend>();
    if (MomentLane()) {
      // As CM forwards it: before Configure.
      rtc::DeviceSensorLayout layout;
      layout.inference_values_per_group = static_cast<int>(kInferStride);
      layout.has_native_moment = true;
      backend_->SetSensorLayout(layout);
    }
    backend_->Configure(node_.get(), cfg, state_cb_group_);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    for (const auto& topic : kWrenchTopics) {
      wrench_pubs_.push_back(node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
          topic, rclcpp::SensorDataQoS()));
    }
  }

  void TearDown() override {
    wrench_pubs_.clear();
    executor_->remove_node(node_->get_node_base_interface());
    executor_.reset();
    backend_.reset();
    node_.reset();
  }

  // The fixture's backend has no moment lane; the moment fixture below does.
  virtual bool MomentLane() const { return false; }

  void PublishWrench(int finger, float fx, float fy, float fz) {
    PublishWrench(finger, fx, fy, fz, 0.0, 0.0, 0.0);
  }

  void PublishWrench(int finger, float fx, float fy, float fz, double tx, double ty, double tz) {
    geometry_msgs::msg::WrenchStamped msg;
    msg.header.stamp = node_->now();
    msg.wrench.force.x = static_cast<double>(fx);
    msg.wrench.force.y = static_cast<double>(fy);
    msg.wrench.force.z = static_cast<double>(fz);
    msg.wrench.torque.x = tx;
    msg.wrench.torque.y = ty;
    msg.wrench.torque.z = tz;
    wrench_pubs_[static_cast<std::size_t>(finger)]->publish(msg);
    SpinUntilDelivered();
  }

  rtc::DeviceStateCache Sensors() {
    rtc::DeviceStateCache cache{};
    backend_->ReadSensorState(cache);
    return cache;
  }

  void SpinUntilDelivered() {
    // Delivery may take a few spin cycles: spin up to a small budget.
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    for (int i = 0; i < 20; ++i) {
      executor_->spin_some(20ms);
      if (std::chrono::steady_clock::now() >= deadline) {
        break;
      }
    }
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr state_cb_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<rtc::MujocoNativeBackend> backend_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr> wrench_pubs_;
};

TEST_F(MujocoNativeBackendTest, HasSensorState_ReturnsTrue) {
  EXPECT_TRUE(backend_->HasSensorState());
}

TEST_F(MujocoNativeBackendTest, ReadSensorState_BeforeAnyMessage_DisablesAll) {
  rtc::DeviceStateCache cache = Sensors();
  EXPECT_EQ(cache.num_inference_groups, 0);
  for (std::size_t i = 0; i < cache.inference_enable.size(); ++i) {
    EXPECT_FALSE(cache.inference_enable[i]) << "fingertip " << i;
  }
}

TEST_F(MujocoNativeBackendTest, ReadSensorState_AfterWrenchMessage_PopulatesForce) {
  PublishWrench(0, 1.0F, 2.0F, 3.0F);

  rtc::DeviceStateCache cache = Sensors();

  ASSERT_GE(cache.num_inference_groups, 1);
  EXPECT_TRUE(cache.inference_enable[0]);
  EXPECT_FLOAT_EQ(cache.inference_data[1], 1.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[2], 2.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[3], 3.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[0], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[4], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[5], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[6], 0.0F);
}

// Each fingertip maps to its own stride block.
TEST_F(MujocoNativeBackendTest, AllFingertips_IndependentSubscriptions) {
  PublishWrench(0, 1.0F, 0.0F, 0.0F);
  PublishWrench(1, 0.0F, 2.0F, 0.0F);
  PublishWrench(2, 0.0F, 0.0F, 3.0F);
  PublishWrench(3, 4.0F, 5.0F, 6.0F);

  rtc::DeviceStateCache cache = Sensors();

  ASSERT_GE(cache.num_inference_groups, 4);
  for (int f = 0; f < 4; ++f) {
    EXPECT_TRUE(cache.inference_enable[static_cast<std::size_t>(f)]) << "f=" << f;
  }
  EXPECT_FLOAT_EQ(cache.inference_data[0 * kInferStride + 1], 1.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[1 * kInferStride + 2], 2.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[2 * kInferStride + 3], 3.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[3 * kInferStride + 1], 4.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[3 * kInferStride + 2], 5.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[3 * kInferStride + 3], 6.0F);
}

// A non-finite force is rejected: the mirror keeps the last valid value.
TEST_F(MujocoNativeBackendTest, NaN_InForce_Rejected_LastValuePreserved) {
  PublishWrench(0, 7.0F, 8.0F, 9.0F);
  rtc::DeviceStateCache before = Sensors();
  ASSERT_TRUE(before.inference_enable[0]);

  PublishWrench(0, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F);

  rtc::DeviceStateCache after = Sensors();
  EXPECT_FLOAT_EQ(after.inference_data[1], 7.0F);
  EXPECT_FLOAT_EQ(after.inference_data[2], 8.0F);
  EXPECT_FLOAT_EQ(after.inference_data[3], 9.0F);
}

// After max_consecutive_missed_ticks empty reads the enable flag drops but the
// cached force is kept (the controller may keep using it).
TEST_F(MujocoNativeBackendTest, Stale_AfterMaxMissedTicks_DisablesEnable) {
  PublishWrench(0, 10.0F, 0.0F, 0.0F);

  rtc::DeviceStateCache cache = Sensors();
  EXPECT_TRUE(cache.inference_enable[0]);

  // miss_count progresses 1..(max-1) — still fresh.
  for (int i = 0; i < kMaxMissedTicks - 1; ++i) {
    backend_->ReadSensorState(cache);
    EXPECT_TRUE(cache.inference_enable[0]) << "after " << (i + 1) << " misses";
  }
  // Crossing the threshold — enable flips, force preserved.
  backend_->ReadSensorState(cache);
  EXPECT_FALSE(cache.inference_enable[0]);
  EXPECT_FLOAT_EQ(cache.inference_data[1], 10.0F);
}

TEST_F(MujocoNativeBackendTest, Recovery_AfterStale_ReenablesOnNewMessage) {
  PublishWrench(0, 1.0F, 0.0F, 0.0F);
  rtc::DeviceStateCache cache{};
  for (int i = 0; i < kMaxMissedTicks + 1; ++i) {
    backend_->ReadSensorState(cache);
  }
  ASSERT_FALSE(cache.inference_enable[0]);

  PublishWrench(0, 11.0F, 12.0F, 13.0F);
  backend_->ReadSensorState(cache);
  EXPECT_TRUE(cache.inference_enable[0]);
  EXPECT_FLOAT_EQ(cache.inference_data[1], 11.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[2], 12.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[3], 13.0F);
}

TEST_F(MujocoNativeBackendTest, PerFingertip_MissCount_Independent) {
  PublishWrench(0, 1.0F, 0.0F, 0.0F);
  PublishWrench(1, 2.0F, 0.0F, 0.0F);

  rtc::DeviceStateCache cache = Sensors();
  ASSERT_TRUE(cache.inference_enable[0]);
  ASSERT_TRUE(cache.inference_enable[1]);

  // Refresh finger 0 each tick; let finger 1 starve past the threshold.
  for (int i = 0; i < kMaxMissedTicks + 2; ++i) {
    PublishWrench(0, 1.0F, 0.0F, 0.0F);
    backend_->ReadSensorState(cache);
  }
  EXPECT_TRUE(cache.inference_enable[0]);
  EXPECT_FALSE(cache.inference_enable[1]);
}

// The miss counter saturates: many empty ticks must not wrap.
TEST_F(MujocoNativeBackendTest, SaturatingMissCount_NoOverflow) {
  PublishWrench(0, 1.0F, 0.0F, 0.0F);

  rtc::DeviceStateCache cache{};
  for (int i = 0; i < 1000; ++i) {
    backend_->ReadSensorState(cache);
  }
  EXPECT_FALSE(cache.inference_enable[0]);

  // Single recovery still works after long starvation.
  PublishWrench(0, 2.0F, 0.0F, 0.0F);
  backend_->ReadSensorState(cache);
  EXPECT_TRUE(cache.inference_enable[0]);
  EXPECT_FLOAT_EQ(cache.inference_data[1], 2.0F);
}

TEST_F(MujocoNativeBackendTest, Stride7_DeadSlotsAreZero) {
  PublishWrench(1, 9.0F, 9.0F, 9.0F);

  rtc::DeviceStateCache cache = Sensors();
  ASSERT_GE(cache.num_inference_groups, 2);
  EXPECT_FLOAT_EQ(cache.inference_data[1 * kInferStride + 0], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[1 * kInferStride + 4], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[1 * kInferStride + 5], 0.0F);
  EXPECT_FLOAT_EQ(cache.inference_data[1 * kInferStride + 6], 0.0F);
}

// Torques that do not round-trip through float, so anything but the float of the
// published value shows.
constexpr double kTx = 0.123456789012;
constexpr double kTy = -4.56789012345;
constexpr double kTz = 7.89012345678;

// Without the flag the torque is not read: slots 4..6 stay 0, force unchanged.
TEST_F(MujocoNativeBackendTest, NoMomentLane_IgnoresANonZeroTorque) {
  PublishWrench(1, 1.5F, -2.5F, 3.5F, kTx, kTy, kTz);

  rtc::DeviceStateCache cache = Sensors();
  ASSERT_GE(cache.num_inference_groups, 2);
  const std::array<float, 7> want = {0.0F, 1.5F, -2.5F, 3.5F, 0.0F, 0.0F, 0.0F};
  for (std::size_t k = 0; k < want.size(); ++k) {
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cache.inference_data[1 * kInferStride + k]),
              std::bit_cast<std::uint32_t>(want[k]))
        << "slot " << k;
  }
}

// ...and a non-finite torque does not drop the sample.
TEST_F(MujocoNativeBackendTest, NoMomentLane_AcceptsANonFiniteTorque) {
  PublishWrench(0, 1.0F, 2.0F, 3.0F, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);

  rtc::DeviceStateCache cache = Sensors();
  ASSERT_GE(cache.num_inference_groups, 1);
  EXPECT_TRUE(cache.inference_enable[0]);
  EXPECT_EQ(cache.inference_data[3], 3.0F);
  EXPECT_EQ(cache.inference_data[4], 0.0F);
}

class MujocoNativeBackendMomentTest : public MujocoNativeBackendTest {
 protected:
  bool MomentLane() const override { return true; }
};

TEST_F(MujocoNativeBackendMomentTest, SupportsNativeMoment) {
  EXPECT_TRUE(backend_->SupportsNativeMoment());
}

// Slots 4..6 carry the float of the published torque; 0..3 are unchanged.
TEST_F(MujocoNativeBackendMomentTest, MomentLane_CarriesTheTorque) {
  PublishWrench(1, 1.5F, -2.5F, 3.5F, kTx, kTy, kTz);

  rtc::DeviceStateCache cache = Sensors();
  ASSERT_GE(cache.num_inference_groups, 2);
  const std::array<float, 7> want = {0.0F,
                                     1.5F,
                                     -2.5F,
                                     3.5F,
                                     static_cast<float>(kTx),
                                     static_cast<float>(kTy),
                                     static_cast<float>(kTz)};
  for (std::size_t k = 0; k < want.size(); ++k) {
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cache.inference_data[1 * kInferStride + k]),
              std::bit_cast<std::uint32_t>(want[k]))
        << "slot " << k;
  }
  // Group 0 never reported: its slots are still 0.
  for (std::size_t k = 0; k < kInferStride; ++k) {
    EXPECT_EQ(cache.inference_data[k], 0.0F) << "group 0 slot " << k;
  }
}

// A non-finite torque drops the whole sample (wrench, stamp and sequence stay),
// as a non-finite force does.
TEST_F(MujocoNativeBackendMomentTest, MomentLane_NonFiniteTorqueDropsTheSample) {
  PublishWrench(0, 7.0F, 8.0F, 9.0F, kTx, kTy, kTz);
  rtc::DeviceStateCache before = Sensors();

  for (const double bad :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    PublishWrench(0, 1.0F, 1.0F, 1.0F, 0.0, bad, 0.0);
    rtc::DeviceStateCache cache = Sensors();
    for (std::size_t k = 0; k < kInferStride; ++k) {
      EXPECT_EQ(std::bit_cast<std::uint32_t>(cache.inference_data[k]),
                std::bit_cast<std::uint32_t>(before.inference_data[k]))
          << "slot " << k;
    }
    EXPECT_EQ(cache.inference_sequence[0], before.inference_sequence[0]);
    EXPECT_EQ(cache.inference_recv_steady_ns[0], before.inference_recv_steady_ns[0]);
  }
}

// The moment is held across stale ticks with the force, like it.
TEST_F(MujocoNativeBackendMomentTest, MomentLane_StaleTickKeepsTheTorque) {
  PublishWrench(0, 1.0F, 2.0F, 3.0F, kTx, kTy, kTz);
  rtc::DeviceStateCache cache{};
  for (int i = 0; i < kMaxMissedTicks + 2; ++i) {
    backend_->ReadSensorState(cache);
  }
  EXPECT_FALSE(cache.inference_enable[0]);
  EXPECT_EQ(cache.inference_data[4], static_cast<float>(kTx));
  EXPECT_EQ(cache.inference_data[5], static_cast<float>(kTy));
  EXPECT_EQ(cache.inference_data[6], static_cast<float>(kTz));
}

// Command-ordering convention: slot.commands is already in joint_command_names
// order, so there is no command-side reorder; the receiver reorders by name.

const std::vector<std::string> kCmdNames = {"j2", "j0", "j3", "j1"};

class MujocoBackendWriteCommandTest : public ::testing::Test {
 protected:
  void SetUp() override {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_backend_cmd");
    state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    auto cfg = Config("test_leap_cmd", "/test_mujoco_cmd");
    cfg.joint_command_names = kCmdNames;
    backend_ = std::make_unique<rtc::MujocoNativeBackend>();
    backend_->Configure(node_.get(), cfg, state_cb_group_);
    backend_->Activate();  // LifecyclePublisher publishes only when active.

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    cmd_sub_ = node_->create_subscription<rtc_msgs::msg::JointCommand>(
        cfg.command_topic, BestEffortQos(),
        [this](rtc_msgs::msg::JointCommand::SharedPtr msg) { received_.push_back(*msg); });
  }

  void TearDown() override {
    cmd_sub_.reset();
    executor_->remove_node(node_->get_node_base_interface());
    executor_.reset();
    backend_.reset();
    node_.reset();
  }

  void SpinUntilReceived() {
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (received_.empty() && std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(20ms);
    }
  }

  // Publishes via the backend and spins until the sub delivers (or timeout).
  rtc_msgs::msg::JointCommand WriteAndReceive(const rtc::PublishSnapshot::GroupCommandSlot& slot,
                                              rtc::CommandType command_type) {
    received_.clear();
    backend_->WriteCommand(slot, command_type);
    SpinUntilReceived();
    EXPECT_FALSE(received_.empty()) << "JointCommand not delivered within timeout";
    return received_.empty() ? rtc_msgs::msg::JointCommand{} : received_.back();
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr state_cb_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<rtc::MujocoNativeBackend> backend_;
  rclcpp::Subscription<rtc_msgs::msg::JointCommand>::SharedPtr cmd_sub_;
  std::vector<rtc_msgs::msg::JointCommand> received_;
};

// Position command: names in config order, values copied index for index,
// feedforward zeroed.
TEST_F(MujocoBackendWriteCommandTest, WriteCommand_DirectCopy_PositionMode) {
  rtc::PublishSnapshot::GroupCommandSlot slot{};
  slot.num_channels = static_cast<int>(kCmdNames.size());
  const std::vector<double> cmds = {0.1, -0.2, 0.3, -0.4};
  for (std::size_t i = 0; i < cmds.size(); ++i) {
    slot.commands[i] = cmds[i];
    slot.feedforward[i] = 100.0 + static_cast<double>(i);  // must NOT leak out
  }

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPosition);

  EXPECT_EQ(msg.joint_names, kCmdNames);
  ASSERT_EQ(msg.values.size(), kCmdNames.size());
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.values[i], cmds[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], 0.0) << "i=" << i;
  }
}

TEST_F(MujocoBackendWriteCommandTest, WriteCommand_DirectCopy_PdFeedforwardMode) {
  rtc::PublishSnapshot::GroupCommandSlot slot{};
  slot.num_channels = static_cast<int>(kCmdNames.size());
  const std::vector<double> cmds = {1.0, 2.0, 3.0, 4.0};
  const std::vector<double> ffs = {-0.5, 0.25, -0.125, 0.0625};
  for (std::size_t i = 0; i < cmds.size(); ++i) {
    slot.commands[i] = cmds[i];
    slot.feedforward[i] = ffs[i];
  }

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPdFeedforward);

  EXPECT_EQ(msg.joint_names, kCmdNames);
  ASSERT_EQ(msg.values.size(), kCmdNames.size());
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.values[i], cmds[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], ffs[i]) << "i=" << i;
  }
}

// PD gains ride only when the receiver applies them: kPdFeedforward, claimed and
// covering every command joint (it drops a partial set). Empty kp/kd means
// "keep the gains you have".

rtc::PublishSnapshot::GroupCommandSlot MakeGainSlot() {
  rtc::PublishSnapshot::GroupCommandSlot slot{};
  slot.num_channels = static_cast<int>(kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    slot.commands[i] = 0.1 * static_cast<double>(i + 1);
    slot.feedforward[i] = -1.0 - static_cast<double>(i);
    slot.pd_kp[i] = 20.0 + static_cast<double>(i);
    slot.pd_kd[i] = 0.5 + static_cast<double>(i);
    slot.pd_velocities[i] = (i % 2 == 0 ? 1.0 : -1.0) * (0.25 + static_cast<double>(i));
  }
  slot.has_pd_gains = true;
  return slot;
}

TEST_F(MujocoBackendWriteCommandTest, ClaimedPdGainsAreCarriedForPdFeedforward) {
  const auto slot = MakeGainSlot();

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPdFeedforward);

  ASSERT_EQ(msg.kp.size(), kCmdNames.size());
  ASSERT_EQ(msg.kd.size(), kCmdNames.size());
  ASSERT_EQ(msg.velocities.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.kp[i], slot.pd_kp[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.kd[i], slot.pd_kd[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.velocities[i], slot.pd_velocities[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.values[i], slot.commands[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], slot.feedforward[i]) << "i=" << i;
  }
  EXPECT_EQ(msg.command_type, "pd_feedforward");
}

TEST_F(MujocoBackendWriteCommandTest, PdGainsAreWithheldUnlessTheReceiverWouldApplyThem) {
  struct Case {
    const char* what;
    rtc::CommandType type;
    bool claimed;
    int num_channels;
  };

  const int full = static_cast<int>(kCmdNames.size());
  for (const Case& c : {Case{"not claimed", rtc::CommandType::kPdFeedforward, false, full},
                        Case{"position mode", rtc::CommandType::kPosition, true, full},
                        Case{"partial slot", rtc::CommandType::kPdFeedforward, true, full - 1}}) {
    auto slot = MakeGainSlot();
    slot.has_pd_gains = c.claimed;
    slot.num_channels = c.num_channels;

    const auto msg = WriteAndReceive(slot, c.type);

    EXPECT_TRUE(msg.kp.empty()) << c.what;
    EXPECT_TRUE(msg.kd.empty()) << c.what;
    EXPECT_TRUE(msg.velocities.empty()) << c.what;
    ASSERT_EQ(msg.values.size(), kCmdNames.size()) << c.what;
    EXPECT_DOUBLE_EQ(msg.values[0], slot.commands[0]) << c.what;
  }
}

TEST_F(MujocoBackendWriteCommandTest, DroppingTheClaimSendsNoGainsAndKeepsTheTail) {
  auto slot = MakeGainSlot();
  ASSERT_FALSE(WriteAndReceive(slot, rtc::CommandType::kPdFeedforward).kp.empty());

  // No claim and one joint short: the last joint keeps the gains message's value.
  auto next = MakeGainSlot();
  next.has_pd_gains = false;
  next.num_channels = static_cast<int>(kCmdNames.size()) - 1;
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    next.commands[i] = 5.0 + static_cast<double>(i);
  }
  const auto msg = WriteAndReceive(next, rtc::CommandType::kPdFeedforward);

  EXPECT_TRUE(msg.kp.empty());
  EXPECT_TRUE(msg.kd.empty());
  EXPECT_TRUE(msg.velocities.empty());  // the receiver's target is 0 again
  const std::size_t last = kCmdNames.size() - 1;
  EXPECT_DOUBLE_EQ(msg.values[0], next.commands[0]);
  EXPECT_DOUBLE_EQ(msg.values[last], slot.commands[last]);
  EXPECT_DOUBLE_EQ(msg.feedforward[last], slot.feedforward[last]);
}

TEST_F(MujocoBackendWriteCommandTest, SafeCommandRepublishesTheLastMessageWithItsGains) {
  const auto slot = MakeGainSlot();
  ASSERT_FALSE(WriteAndReceive(slot, rtc::CommandType::kPdFeedforward).kp.empty());

  received_.clear();
  backend_->WriteSafeCommand();
  SpinUntilReceived();
  ASSERT_FALSE(received_.empty());
  const auto& msg = received_.back();
  ASSERT_EQ(msg.kp.size(), kCmdNames.size());
  EXPECT_DOUBLE_EQ(msg.kp[0], slot.pd_kp[0]);
  EXPECT_DOUBLE_EQ(msg.values[0], slot.commands[0]);
  // The message as it went out, its velocity target with its feedforward.
  ASSERT_EQ(msg.velocities.size(), kCmdNames.size());
  EXPECT_DOUBLE_EQ(msg.velocities[1], slot.pd_velocities[1]);
}

// slot.stamp_ns (wall-clock ns) reaches the header: the wall-clock axis
// contract of /<key>/joint_command (rosbag, tf2, message_filters).
TEST_F(MujocoBackendWriteCommandTest, WriteCommand_PropagatesStampToHeader) {
  rtc::PublishSnapshot::GroupCommandSlot slot{};
  slot.num_channels = static_cast<int>(kCmdNames.size());
  const std::vector<double> cmds = {0.1, 0.2, 0.3, 0.4};
  for (std::size_t i = 0; i < cmds.size(); ++i)
    slot.commands[i] = cmds[i];
  // Arbitrary wall-clock ns with a non-zero sub-second remainder.
  constexpr int64_t kStampNs = 1'752'000'000'123'456'789LL;
  slot.stamp_ns = kStampNs;

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPosition);

  EXPECT_EQ(msg.header.stamp.sec, static_cast<int32_t>(kStampNs / 1'000'000'000LL));
  EXPECT_EQ(msg.header.stamp.nanosec, static_cast<uint32_t>(kStampNs % 1'000'000'000LL));
}

// #156: a shuffled named JointState lands in device order in ReadState(). The
// reorder helper is unit-tested; this locks topic→callback→SeqLock wiring.
TEST(MujocoNativeBackendReorderTest, NamedShuffledJointState_ReadsBackInDeviceOrder) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_reorder");
  auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto cfg = Config("test_leap_reorder", "/test_mujoco_reorder");
  cfg.joint_command_names = {"j0", "j1", "j2"};

  auto backend = std::make_unique<rtc::MujocoNativeBackend>();
  backend->Configure(node.get(), cfg, cb_group);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());

  auto pub = node->create_publisher<sensor_msgs::msg::JointState>(
      cfg.state_topic, rclcpp::SensorDataQoS().keep_last(1));
  // A LifecyclePublisher silently drops until on_activate().
  pub->on_activate();

  sensor_msgs::msg::JointState msg;
  msg.name = {"j2", "j0", "j1"};
  msg.position = {12.0, 10.0, 11.0};
  msg.velocity = {22.0, 20.0, 21.0};
  msg.effort = {32.0, 30.0, 31.0};

  rtc::DeviceStateCache cache{};
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    exec.spin_some(20ms);
    if (backend->ReadState(cache))
      break;
  }

  ASSERT_TRUE(cache.valid) << "state message never delivered";
  EXPECT_EQ(cache.num_channels, 3);
  EXPECT_DOUBLE_EQ(cache.positions[0], 10.0);
  EXPECT_DOUBLE_EQ(cache.positions[1], 11.0);
  EXPECT_DOUBLE_EQ(cache.positions[2], 12.0);
  EXPECT_DOUBLE_EQ(cache.velocities[0], 20.0);
  EXPECT_DOUBLE_EQ(cache.velocities[2], 22.0);
  EXPECT_DOUBLE_EQ(cache.efforts[0], 30.0);
  EXPECT_DOUBLE_EQ(cache.efforts[2], 32.0);

  exec.remove_node(node->get_node_base_interface());
}

// Receipt stamp and sample counter let a consumer apply its OWN staleness
// deadline (a catch deadline in ms) instead of `inference_enable`, which is this
// backend's verdict in ticks.

TEST_F(MujocoNativeBackendTest, ReadSensorState_BeforeAnyMessage_ClaimsNoReceipt) {
  rtc::DeviceStateCache cache = Sensors();
  // Zero is "never received", so a consumer fails closed on an unwired lane.
  for (std::size_t i = 0; i < cache.inference_recv_steady_ns.size(); ++i) {
    EXPECT_EQ(cache.inference_recv_steady_ns[i], 0) << "fingertip " << i;
    EXPECT_EQ(cache.inference_sequence[i], 0U) << "fingertip " << i;
  }
}

TEST_F(MujocoNativeBackendTest, ReadSensorState_StampsReceiptAndAdvancesSequence) {
  const int64_t before = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();
  PublishWrench(0, 1.0F, 0.0F, 0.0F);
  const int64_t after = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();

  rtc::DeviceStateCache first = Sensors();
  // Bracketed on the steady clock: a wall or ROS stamp lands outside, and its
  // age would be silently meaningless.
  EXPECT_GE(first.inference_recv_steady_ns[0], before);
  EXPECT_LE(first.inference_recv_steady_ns[0], after);
  EXPECT_EQ(first.inference_sequence[0], 1U);
  // The lane is per tip: one finger can go quiet while others report.
  EXPECT_EQ(first.inference_recv_steady_ns[1], 0);
  EXPECT_EQ(first.inference_sequence[1], 0U);

  PublishWrench(0, 2.0F, 0.0F, 0.0F);
  rtc::DeviceStateCache second = Sensors();
  EXPECT_EQ(second.inference_sequence[0], 2U);
  EXPECT_GE(second.inference_recv_steady_ns[0], first.inference_recv_steady_ns[0]);
}

TEST_F(MujocoNativeBackendTest, DroppedNaNWrench_DoesNotRefreshReceipt) {
  PublishWrench(0, 7.0F, 8.0F, 9.0F);
  rtc::DeviceStateCache before = Sensors();
  ASSERT_GT(before.inference_recv_steady_ns[0], 0);

  PublishWrench(0, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F);

  rtc::DeviceStateCache after = Sensors();
  // EXACT: a stamp refreshed by the rejected sample would report the old force
  // as fresh, and an inequality would still pass.
  EXPECT_EQ(after.inference_recv_steady_ns[0], before.inference_recv_steady_ns[0]);
  // The sequence counts ACCEPTED samples; it is also the miss detector's
  // counter, so a bump would hide the miss.
  EXPECT_EQ(after.inference_sequence[0], before.inference_sequence[0]);
}

TEST_F(MujocoNativeBackendTest, StaleTip_KeepsReceiptSoAgeStaysComputable) {
  PublishWrench(0, 10.0F, 0.0F, 0.0F);
  rtc::DeviceStateCache fresh = Sensors();
  ASSERT_TRUE(fresh.inference_enable[0]);
  // Non-vacuity: a backend that never stamps would compare two zeros below.
  ASSERT_GT(fresh.inference_recv_steady_ns[0], 0);

  rtc::DeviceStateCache stale{};
  for (int i = 0; i <= kMaxMissedTicks; ++i) {
    stale = rtc::DeviceStateCache{};
    backend_->ReadSensorState(stale);
  }
  ASSERT_FALSE(stale.inference_enable[0]) << "miss counter did not trip";
  // Kept after the flag drops: a consumer needs HOW stale, and a zeroed stamp
  // reads as "never existed".
  EXPECT_EQ(stale.inference_recv_steady_ns[0], fresh.inference_recv_steady_ns[0]);
  EXPECT_EQ(stale.inference_sequence[0], fresh.inference_sequence[0]);
}

// Floating base: MJCF sensor names looked up in SimSensorState, guarded and
// converted by floating_base_conventions.hpp (which has its own test).

// The lane is not claimed by the fixture above (no base_state.* params).
TEST_F(MujocoNativeBackendTest, HasFloatingBase_FalseWithoutBaseStateConfig) {
  EXPECT_FALSE(backend_->HasFloatingBase());
  rtc::DeviceStateCache cache{};
  backend_->ReadBaseState(cache);
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 0U);
  EXPECT_EQ(cache.base_recv_steady_ns, 0);
}

constexpr const char* kBaseGroup = "test_floating";
constexpr const char* kBaseTopic = "/test_mujoco_base/sim_sensors";
// Robot-neutral stand-ins: names reach the backend only through YAML (ARCH-1).
constexpr const char* kPosName = "root_pos";
constexpr const char* kQuatName = "root_quat";
constexpr const char* kLinvelName = "root_linvel";
constexpr const char* kAngvelName = "root_angvel";
const std::vector<std::string> kGyroNames = {"imu_a_gyro", "imu_b_gyro"};
const std::vector<std::string> kAccelNames = {"imu_a_accel", "imu_b_accel"};
const std::vector<std::string> kSiteNames = {"site_a", "site_b"};

struct BaseInputs {
  std::array<double, 3> pos{0.1, -0.2, 0.75};
  // (w, x, y, z), unit, all components distinct and non-zero.
  std::array<double, 4> quat_wxyz{0.8, 0.2, -0.4, 0.4};  // |q|² = 0.64+0.04+0.16+0.16 = 1
  std::array<double, 3> linvel_w{1.0, -2.0, 0.5};
  std::array<double, 3> angvel_w{0.3, 0.6, -0.9};
  std::array<std::array<double, 3>, 2> gyro{{{1.0, 2.0, 3.0}, {-1.0, -2.0, -3.0}}};
  std::array<std::array<double, 3>, 2> accel{{{4.0, 5.0, 6.0}, {-4.0, -5.0, -6.0}}};
};

rtc_msgs::msg::SimSensor Sensor(const std::string& name, const std::vector<double>& values) {
  rtc_msgs::msg::SimSensor s;
  s.name = name;
  s.values = values;
  return s;
}

// Shuffled, with an unrelated sensor first: a backend that trusted positions
// instead of names would read the wrong quantity.
rtc_msgs::msg::SimSensorState BaseMessage(const BaseInputs& in, int num_imu = 2) {
  rtc_msgs::msg::SimSensorState msg;
  msg.sensors.push_back(Sensor("unrelated_touch", {42.0}));
  msg.sensors.push_back(Sensor(kAngvelName, {in.angvel_w[0], in.angvel_w[1], in.angvel_w[2]}));
  for (int s = 0; s < num_imu; ++s) {
    const auto su = static_cast<std::size_t>(s);
    msg.sensors.push_back(
        Sensor(kAccelNames[su], {in.accel[su][0], in.accel[su][1], in.accel[su][2]}));
    msg.sensors.push_back(Sensor(kGyroNames[su], {in.gyro[su][0], in.gyro[su][1], in.gyro[su][2]}));
  }
  msg.sensors.push_back(
      Sensor(kQuatName, {in.quat_wxyz[0], in.quat_wxyz[1], in.quat_wxyz[2], in.quat_wxyz[3]}));
  msg.sensors.push_back(Sensor(kPosName, {in.pos[0], in.pos[1], in.pos[2]}));
  msg.sensors.push_back(Sensor(kLinvelName, {in.linvel_w[0], in.linvel_w[1], in.linvel_w[2]}));
  return msg;
}

void Remove(rtc_msgs::msg::SimSensorState& msg, const char* name) {
  for (auto it = msg.sensors.begin(); it != msg.sensors.end(); ++it) {
    if (it->name == name) {
      msg.sensors.erase(it);
      break;
    }
  }
}

class MujocoBaseLaneTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::NodeOptions options;
    const std::string prefix = std::string("devices.") + kBaseGroup + ".backend";
    options.parameter_overrides({
        rclcpp::Parameter(prefix + ".max_consecutive_missed_ticks",
                          static_cast<int64_t>(kMaxMissedTicks)),
        rclcpp::Parameter(prefix + ".base_state.sensor_topic", std::string(kBaseTopic)),
        rclcpp::Parameter(prefix + ".base_state.pos", std::string(kPosName)),
        rclcpp::Parameter(prefix + ".base_state.quat", std::string(kQuatName)),
        rclcpp::Parameter(prefix + ".base_state.linvel", std::string(kLinvelName)),
        rclcpp::Parameter(prefix + ".base_state.angvel", std::string(kAngvelName)),
        rclcpp::Parameter(prefix + ".imu_state.sensor_topic", std::string(kBaseTopic)),
        rclcpp::Parameter(prefix + ".imu_state.site_names", kSiteNames),
        rclcpp::Parameter(prefix + ".imu_state.gyro", kGyroNames),
        rclcpp::Parameter(prefix + ".imu_state.accel", kAccelNames),
    });
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_base_lane", options);
    state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    const auto cfg = Config(kBaseGroup, "/test_mujoco_base");
    backend_ = std::make_unique<rtc::MujocoNativeBackend>();
    backend_->Configure(node_.get(), cfg, state_cb_group_);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    pub_ = node_->create_publisher<rtc_msgs::msg::SimSensorState>(kBaseTopic, BestEffortQos());
    pub_->on_activate();
  }

  void TearDown() override {
    pub_.reset();
    executor_->remove_node(node_->get_node_base_interface());
    executor_.reset();
    backend_.reset();
    node_.reset();
  }

  rtc::DeviceStateCache Base() {
    rtc::DeviceStateCache cache{};
    backend_->ReadBaseState(cache);
    return cache;
  }

  rtc::DeviceStateCache Imu() {
    rtc::DeviceStateCache cache{};
    backend_->ReadImuState(cache);
    return cache;
  }

  // Publishes and pumps until the backend's sequence moves past `seq_before`
  // (or, for a sample the backend must refuse, for a fixed grace period).
  void Publish(const rtc_msgs::msg::SimSensorState& msg, bool expect_accept) {
    rtc::DeviceStateCache probe = Base();
    const uint64_t seq_before = probe.base_sequence;
    pub_->publish(msg);
    const auto deadline = std::chrono::steady_clock::now() + (expect_accept ? 2000ms : 300ms);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(20ms);
      if (expect_accept) {
        backend_->ReadBaseState(probe);
        if (probe.base_sequence != seq_before)
          return;
      }
    }
    if (expect_accept) {
      FAIL() << "base sample never accepted";
    }
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr state_cb_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<rtc::MujocoNativeBackend> backend_;
  rclcpp_lifecycle::LifecyclePublisher<rtc_msgs::msg::SimSensorState>::SharedPtr pub_;
};

TEST_F(MujocoBaseLaneTest, HasFloatingBase_TrueWithBaseStateConfig) {
  EXPECT_TRUE(backend_->HasFloatingBase());
}

TEST_F(MujocoBaseLaneTest, BeforeAnyMessage_IdentityPoseInvalidNoReceipt) {
  rtc::DeviceStateCache cache = Base();
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 0U);
  EXPECT_EQ(cache.base_recv_steady_ns, 0);
  backend_->ReadImuState(cache);
  EXPECT_EQ(cache.num_imu_sites, 0);
  // The default is the identity pose (as DeviceState documents): copying before
  // checking the flag yields a rotation, not a zero quaternion.
  EXPECT_DOUBLE_EQ(cache.base_pose[6], 1.0);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(cache.base_pose[i], 0.0) << i;
  }
}

// Pose/twist equal the header's conversion, the receipt is on the steady clock,
// and the same message's IMU lane carries raw values.
TEST_F(MujocoBaseLaneTest, OneMessage_ConvertedValuesValidSequenceAndStamp) {
  const BaseInputs in;
  const int64_t before = rtc::SteadyNowNs();
  Publish(BaseMessage(in), /*expect_accept=*/true);
  const int64_t after = rtc::SteadyNowNs();

  rtc::DeviceStateCache cache = Base();
  ASSERT_TRUE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 1U);
  EXPECT_GE(cache.base_recv_steady_ns, before);
  EXPECT_LE(cache.base_recv_steady_ns, after);

  const auto expect = rtc::MujocoFrameToPinocchio(in.pos, in.quat_wxyz, in.linvel_w, in.angvel_w);
  for (std::size_t i = 0; i < expect.pose.size(); ++i) {
    EXPECT_NEAR(cache.base_pose[i], expect.pose[i], 1e-12) << "pose[" << i << "]";
  }
  for (std::size_t i = 0; i < expect.twist.size(); ++i) {
    EXPECT_NEAR(cache.base_twist[i], expect.twist[i], 1e-12) << "twist[" << i << "]";
  }
  // Independent of the header: q_xyzw ends with w = 0.8 and the twist is NOT the
  // world vector.
  EXPECT_DOUBLE_EQ(cache.base_pose[6], 0.8);
  EXPECT_DOUBLE_EQ(cache.base_pose[3], 0.2);
  EXPECT_GT(std::abs(cache.base_twist[0] - in.linvel_w[0]) +
                std::abs(cache.base_twist[1] - in.linvel_w[1]),
            1e-3);

  backend_->ReadImuState(cache);
  ASSERT_EQ(cache.num_imu_sites, 2);
  for (std::size_t s = 0; s < 2; ++s) {
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_DOUBLE_EQ(cache.imu[s][i], in.gyro[s][i]) << "site " << s << " gyro " << i;
      EXPECT_DOUBLE_EQ(cache.imu[s][3 + i], in.accel[s][i]) << "site " << s << " accel " << i;
    }
  }
}

TEST_F(MujocoBaseLaneTest, SecondMessage_AdvancesSequenceByOne) {
  BaseInputs in;
  Publish(BaseMessage(in), true);
  in.pos[2] = 0.5;
  Publish(BaseMessage(in), true);
  rtc::DeviceStateCache cache = Base();
  EXPECT_EQ(cache.base_sequence, 2U);
  EXPECT_DOUBLE_EQ(cache.base_pose[2], 0.5);
}

// Stale: base_valid drops, values and stamp stay (the flag is a verdict, not a
// gate).
TEST_F(MujocoBaseLaneTest, Stale_AfterMaxMissedTicks_ClearsValidKeepsValues) {
  const BaseInputs in;
  Publish(BaseMessage(in), true);
  rtc::DeviceStateCache fresh = Base();
  ASSERT_TRUE(fresh.base_valid);
  ASSERT_GT(fresh.base_recv_steady_ns, 0);

  // Publish()'s probe was miss 0 and `fresh` miss 1; the verdict flips AT
  // miss == max.
  rtc::DeviceStateCache cache{};
  for (int i = 0; i < kMaxMissedTicks - 2; ++i) {
    backend_->ReadBaseState(cache);
    EXPECT_TRUE(cache.base_valid) << "after " << (i + 2) << " misses";
  }
  backend_->ReadBaseState(cache);  // miss == kMaxMissedTicks
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_pose, fresh.base_pose);
  EXPECT_EQ(cache.base_twist, fresh.base_twist);
  EXPECT_EQ(cache.base_recv_steady_ns, fresh.base_recv_steady_ns);
  EXPECT_EQ(cache.base_sequence, fresh.base_sequence);

  // Recovery on the next accepted sample.
  Publish(BaseMessage(in), true);
  backend_->ReadBaseState(cache);
  EXPECT_TRUE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 2U);
}

// A non-finite base component drops the WHOLE base sample; a non-finite IMU
// value drops only that IMU site and the base is accepted.
TEST_F(MujocoBaseLaneTest, NonFiniteSample_DroppedValuesAndStampUnchanged) {
  const BaseInputs good;
  Publish(BaseMessage(good), true);
  rtc::DeviceStateCache before = Base();
  ASSERT_TRUE(before.base_valid);

  BaseInputs bad = good;
  bad.pos[0] = 9.0;  // would be visible if the sample got through …
  bad.linvel_w[1] = std::numeric_limits<double>::quiet_NaN();  // … but this refuses it
  Publish(BaseMessage(bad), /*expect_accept=*/false);

  rtc::DeviceStateCache after = Base();
  EXPECT_EQ(after.base_sequence, before.base_sequence);
  EXPECT_EQ(after.base_recv_steady_ns, before.base_recv_steady_ns);
  EXPECT_EQ(after.base_pose, before.base_pose);
  EXPECT_EQ(after.base_twist, before.base_twist);

  backend_->ReadImuState(before);
  BaseInputs bad_imu = good;
  bad_imu.pos[0] = 8.0;
  bad_imu.gyro[1][2] = std::numeric_limits<double>::infinity();
  Publish(BaseMessage(bad_imu), /*expect_accept=*/true);

  rtc::DeviceStateCache after_imu = Base();
  EXPECT_EQ(after_imu.base_sequence, before.base_sequence + 1);
  EXPECT_DOUBLE_EQ(after_imu.base_pose[0], 8.0);
  backend_->ReadImuState(after_imu);
  EXPECT_EQ(after_imu.imu[1], before.imu[1]);
  EXPECT_EQ(after_imu.imu_sequence[1], before.imu_sequence[1]);
  EXPECT_EQ(after_imu.imu_recv_steady_ns[1], before.imu_recv_steady_ns[1]);
}

TEST_F(MujocoBaseLaneTest, ZeroQuaternion_Dropped) {
  const BaseInputs good;
  Publish(BaseMessage(good), true);
  BaseInputs bad = good;
  bad.quat_wxyz = {0.0, 0.0, 0.0, 0.0};
  Publish(BaseMessage(bad), false);
  rtc::DeviceStateCache cache = Base();
  EXPECT_EQ(cache.base_sequence, 1U);
  EXPECT_DOUBLE_EQ(cache.base_pose[6], 0.8);
}

// A configured base name missing from the message: the base lane never becomes
// valid and its counter never moves.
TEST_F(MujocoBaseLaneTest, MissingConfiguredName_LaneStaysInvalid) {
  const BaseInputs in;
  // No IMU sensors, so the IMU lane has received nothing before the last case.
  auto msg = BaseMessage(in, /*num_imu=*/0);
  Remove(msg, kLinvelName);
  Publish(msg, /*expect_accept=*/false);

  rtc::DeviceStateCache cache = Base();
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 0U);
  EXPECT_EQ(cache.base_recv_steady_ns, 0);

  // A wrong dimension under the right name is the same failure.
  auto msg2 = BaseMessage(in, /*num_imu=*/0);
  for (auto& s : msg2.sensors) {
    if (s.name == kQuatName)
      s.values = {1.0, 0.0, 0.0};  // 3 values, not 4
  }
  Publish(msg2, false);
  backend_->ReadBaseState(cache);
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 0U);

  // A missing IMU sensor: base accepted, that site never valid.
  auto msg3 = BaseMessage(in, /*num_imu=*/1);
  Publish(msg3, /*expect_accept=*/true);
  backend_->ReadBaseState(cache);
  EXPECT_TRUE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 1U);
  backend_->ReadImuState(cache);
  EXPECT_FALSE(cache.imu_valid[1]);
  EXPECT_EQ(cache.imu_sequence[1], 0U);
}

// base_state.max_consecutive_missed_ticks (2) overrides the shared key (5); the
// fixture above leaves it unset and so pins the fallback.
TEST(MujocoBaseLaneBudgetTest, OwnMissBudgetOverridesSharedOne) {
  constexpr const char* kGroup = "test_floating_budget";
  constexpr const char* kTopic = "/test_mujoco_base_budget/sim_sensors";
  rclcpp::NodeOptions options;
  const std::string prefix = std::string("devices.") + kGroup + ".backend";
  options.parameter_overrides({
      rclcpp::Parameter(prefix + ".max_consecutive_missed_ticks",
                        static_cast<int64_t>(kMaxMissedTicks)),
      rclcpp::Parameter(prefix + ".base_state.max_consecutive_missed_ticks",
                        static_cast<int64_t>(2)),
      rclcpp::Parameter(prefix + ".base_state.sensor_topic", std::string(kTopic)),
      rclcpp::Parameter(prefix + ".base_state.pos", std::string(kPosName)),
      rclcpp::Parameter(prefix + ".base_state.quat", std::string(kQuatName)),
      rclcpp::Parameter(prefix + ".base_state.linvel", std::string(kLinvelName)),
      rclcpp::Parameter(prefix + ".base_state.angvel", std::string(kAngvelName)),
  });
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_base_budget", options);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto cfg = Config(kGroup, "/test_mujoco_base_budget");
  auto backend = std::make_unique<rtc::MujocoNativeBackend>();
  backend->Configure(node.get(), cfg, group);
  ASSERT_TRUE(backend->HasFloatingBase());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  auto pub = node->create_publisher<rtc_msgs::msg::SimSensorState>(kTopic, BestEffortQos());
  pub->on_activate();

  // No IMU names configured → a message without IMU sensors is complete.
  const BaseInputs in;
  rtc::DeviceStateCache cache{};
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline) {
    pub->publish(BaseMessage(in, /*num_imu=*/0));
    exec.spin_some(20ms);
    backend->ReadBaseState(cache);  // this read, on arrival, is miss 0
    if (cache.base_sequence > 0)
      break;
  }
  ASSERT_TRUE(cache.base_valid) << "base sample never accepted";
  EXPECT_EQ(cache.num_imu_sites, 0);

  backend->ReadBaseState(cache);  // miss 1
  EXPECT_TRUE(cache.base_valid);
  backend->ReadBaseState(cache);  // miss 2 == own budget → invalid (shared would allow 5)
  EXPECT_FALSE(cache.base_valid);

  exec.remove_node(node->get_node_base_interface());
}

// IMU lane: raw values in each site's frame; verdict, stamp and counter per
// SITE, independent of the other site and of the base.

class MujocoImuLaneTest : public MujocoBaseLaneTest {
 protected:
  // Publishes and pumps until IMU site `site`'s counter moves (or, for a
  // sample that site must refuse, for a fixed grace period).
  void PublishForImu(const rtc_msgs::msg::SimSensorState& msg, std::size_t site,
                     bool expect_accept) {
    rtc::DeviceStateCache probe = Imu();
    const uint64_t seq_before = probe.imu_sequence[site];
    pub_->publish(msg);
    const auto deadline = std::chrono::steady_clock::now() + (expect_accept ? 2000ms : 300ms);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(20ms);
      if (expect_accept) {
        backend_->ReadImuState(probe);
        if (probe.imu_sequence[site] != seq_before)
          return;
      }
    }
    if (expect_accept) {
      FAIL() << "IMU site " << site << " sample never accepted";
    }
  }
};

TEST_F(MujocoImuLaneTest, HasImuState_TrueWithImuStateConfig) {
  EXPECT_TRUE(backend_->HasImuState());
  EXPECT_TRUE(backend_->HasFloatingBase());
}

// Each site's six values are the message's own. One subscription reads the clock
// once per message, so both sites and the base share a stamp.
TEST_F(MujocoImuLaneTest, OneMessage_RawPerSiteValuesValidSequenceAndStamp) {
  const BaseInputs in;
  Publish(BaseMessage(in), /*expect_accept=*/true);

  rtc::DeviceStateCache cache = Base();
  backend_->ReadImuState(cache);
  ASSERT_EQ(cache.num_imu_sites, 2);
  for (std::size_t s = 0; s < 2; ++s) {
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_EQ(cache.imu[s][i], in.gyro[s][i]) << "site " << s << " gyro " << i;
      EXPECT_EQ(cache.imu[s][3 + i], in.accel[s][i]) << "site " << s << " accel " << i;
    }
    EXPECT_TRUE(cache.imu_valid[s]) << "site " << s;
    EXPECT_EQ(cache.imu_sequence[s], 1U) << "site " << s;
    EXPECT_GT(cache.imu_recv_steady_ns[s], 0) << "site " << s;
    EXPECT_EQ(cache.imu_recv_steady_ns[s], cache.base_recv_steady_ns) << "site " << s;
  }
}

// No fusion filter in the simulator: orientation is zeros with the flag down.
// PREFILLED cache, because a value-initialised one cannot tell "wrote zeros"
// from "left the slot alone".
TEST_F(MujocoImuLaneTest, AcceptedSample_WritesNoProducerOrientation) {
  Publish(BaseMessage(BaseInputs{}), true);

  rtc::DeviceStateCache cache{};
  for (std::size_t s = 0; s < 2; ++s) {
    cache.imu_orientation[s] = {0.25, -0.5, 0.125, 0.75};
    cache.imu_orientation_valid[s] = true;
  }
  backend_->ReadImuState(cache);
  for (std::size_t s = 0; s < 2; ++s) {
    ASSERT_TRUE(cache.imu_valid[s]) << "site " << s;
    for (std::size_t i = 0; i < cache.imu_orientation[s].size(); ++i) {
      EXPECT_EQ(cache.imu_orientation[s][i], 0.0) << "site " << s << " q " << i;
    }
    EXPECT_FALSE(cache.imu_orientation_valid[s]) << "site " << s;
  }
}

TEST_F(MujocoImuLaneTest, SecondMessage_AdvancesEverySiteByOne) {
  BaseInputs in;
  Publish(BaseMessage(in), true);
  in.gyro[0][0] = 7.0;
  Publish(BaseMessage(in), true);
  rtc::DeviceStateCache cache = Imu();
  EXPECT_EQ(cache.imu_sequence[0], 2U);
  EXPECT_EQ(cache.imu_sequence[1], 2U);
  EXPECT_EQ(cache.imu[0][0], 7.0);
}

// An RT read is not a sample: it moves neither counter nor stamp.
TEST_F(MujocoImuLaneTest, RepeatedReadsWithoutMessage_SequenceAndStampUnchanged) {
  Publish(BaseMessage(BaseInputs{}), true);
  rtc::DeviceStateCache first = Imu();
  ASSERT_EQ(first.imu_sequence[0], 1U);
  for (int i = 0; i < 3; ++i) {
    rtc::DeviceStateCache again = Imu();
    EXPECT_EQ(again.imu_sequence, first.imu_sequence);
    EXPECT_EQ(again.imu_recv_steady_ns, first.imu_recv_steady_ns);
  }
}

// A non-finite value on site 1 drops site 1 only.
TEST_F(MujocoImuLaneTest, NonFiniteOnOneSite_DropsThatSiteOnly) {
  const BaseInputs good;
  Publish(BaseMessage(good), true);
  rtc::DeviceStateCache before = Base();
  backend_->ReadImuState(before);

  BaseInputs bad = good;
  bad.gyro[1][0] = std::numeric_limits<double>::infinity();
  bad.gyro[0][0] = 5.0;
  bad.pos[0] = 3.0;
  PublishForImu(BaseMessage(bad), 0, /*expect_accept=*/true);

  rtc::DeviceStateCache after = Base();
  backend_->ReadImuState(after);
  EXPECT_EQ(after.imu_sequence[0], before.imu_sequence[0] + 1);
  EXPECT_EQ(after.imu[0][0], 5.0);
  EXPECT_GT(after.imu_recv_steady_ns[0], before.imu_recv_steady_ns[0]);
  EXPECT_EQ(after.imu_sequence[1], before.imu_sequence[1]);
  EXPECT_EQ(after.imu_recv_steady_ns[1], before.imu_recv_steady_ns[1]);
  EXPECT_EQ(after.imu[1], before.imu[1]);
  EXPECT_EQ(after.base_sequence, before.base_sequence + 1);
  EXPECT_DOUBLE_EQ(after.base_pose[0], 3.0);
}

// What a lane-wide counter would pass: site 1 refused budget + 1 times goes
// stale alone and only site 0's counter moves.
TEST_F(MujocoImuLaneTest, OneSiteRefusedPastBudget_OnlyThatSiteGoesStale) {
  const BaseInputs good;
  Publish(BaseMessage(good), true);
  rtc::DeviceStateCache cache = Imu();
  ASSERT_TRUE(cache.imu_valid[0]);
  ASSERT_TRUE(cache.imu_valid[1]);
  const auto held = cache.imu[1];

  BaseInputs bad = good;
  bad.gyro[1][2] = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kMaxMissedTicks + 1; ++i) {
    PublishForImu(BaseMessage(bad), 0, /*expect_accept=*/true);
  }
  backend_->ReadImuState(cache);
  EXPECT_TRUE(cache.imu_valid[0]);
  EXPECT_FALSE(cache.imu_valid[1]);
  EXPECT_EQ(cache.imu_sequence[0], 1U + static_cast<uint64_t>(kMaxMissedTicks + 1));
  EXPECT_EQ(cache.imu_sequence[1], 1U);
  EXPECT_EQ(cache.imu[1], held);
}

// A zero base quaternion refuses the base only.
TEST_F(MujocoImuLaneTest, ZeroBaseQuaternion_DropsBaseOnlyImuAccepted) {
  const BaseInputs good;
  Publish(BaseMessage(good), true);
  BaseInputs bad = good;
  bad.quat_wxyz = {0.0, 0.0, 0.0, 0.0};
  bad.accel[0][2] = 9.5;
  PublishForImu(BaseMessage(bad), 0, /*expect_accept=*/true);
  rtc::DeviceStateCache cache = Base();
  backend_->ReadImuState(cache);
  EXPECT_EQ(cache.base_sequence, 1U);
  EXPECT_EQ(cache.imu_sequence[0], 2U);
  EXPECT_EQ(cache.imu_sequence[1], 2U);
  EXPECT_EQ(cache.imu[0][5], 9.5);
}

// A site absent from the message never becomes valid; the rest do.
TEST_F(MujocoImuLaneTest, MissingImuName_ThatSiteNeverValidBaseValid) {
  Publish(BaseMessage(BaseInputs{}, /*num_imu=*/1), true);
  rtc::DeviceStateCache cache = Base();
  backend_->ReadImuState(cache);
  EXPECT_TRUE(cache.base_valid);
  EXPECT_TRUE(cache.imu_valid[0]);
  EXPECT_EQ(cache.imu_sequence[0], 1U);
  EXPECT_FALSE(cache.imu_valid[1]);
  EXPECT_EQ(cache.imu_sequence[1], 0U);
  EXPECT_EQ(cache.imu_recv_steady_ns[1], 0);
}

// A missing base sensor keeps the base invalid; the IMU is accepted.
TEST_F(MujocoImuLaneTest, MissingBaseName_BaseNeverValidImuValid) {
  auto msg = BaseMessage(BaseInputs{});
  Remove(msg, kPosName);
  PublishForImu(msg, 0, /*expect_accept=*/true);
  rtc::DeviceStateCache cache = Base();
  backend_->ReadImuState(cache);
  EXPECT_FALSE(cache.base_valid);
  EXPECT_EQ(cache.base_sequence, 0U);
  EXPECT_TRUE(cache.imu_valid[0]);
  EXPECT_TRUE(cache.imu_valid[1]);
}

// Past the budget every site goes stale, data held; the next message recovers.
TEST_F(MujocoImuLaneTest, Stale_AfterMaxMissedTicks_ClearsValidKeepsValuesRecovers) {
  const BaseInputs in;
  Publish(BaseMessage(in), true);
  rtc::DeviceStateCache fresh = Imu();
  ASSERT_TRUE(fresh.imu_valid[0]);

  rtc::DeviceStateCache cache{};
  for (int i = 0; i < kMaxMissedTicks; ++i) {
    backend_->ReadImuState(cache);
  }
  for (std::size_t s = 0; s < 2; ++s) {
    EXPECT_FALSE(cache.imu_valid[s]) << "site " << s;
    EXPECT_EQ(cache.imu[s], fresh.imu[s]) << "site " << s;
    EXPECT_EQ(cache.imu_recv_steady_ns[s], fresh.imu_recv_steady_ns[s]) << "site " << s;
    EXPECT_EQ(cache.imu_sequence[s], fresh.imu_sequence[s]) << "site " << s;
  }

  Publish(BaseMessage(in), true);
  backend_->ReadImuState(cache);
  EXPECT_TRUE(cache.imu_valid[0]);
  EXPECT_TRUE(cache.imu_valid[1]);
  EXPECT_EQ(cache.imu_sequence[0], 2U);
}

// A backend configured from `params` alone.
class LaneRig {
 public:
  LaneRig(const std::string& tag, const std::vector<rclcpp::Parameter>& params) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_lane_" + tag, options);
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    const auto cfg = Config(kGroup, "/test_mujoco_lane_" + tag);
    backend_ = std::make_unique<rtc::MujocoNativeBackend>();
    backend_->Configure(node_.get(), cfg, group_);
    exec_.add_node(node_->get_node_base_interface());
  }

  ~LaneRig() { exec_.remove_node(node_->get_node_base_interface()); }

  LaneRig(const LaneRig&) = delete;
  LaneRig& operator=(const LaneRig&) = delete;

  static constexpr const char* kGroup = "test_lane_cfg";

  static std::string Key(const std::string& leaf) {
    return std::string("devices.") + kGroup + ".backend." + leaf;
  }

  // Publishes `msg` on `topic` until `done` holds (or 2 s pass).
  template <typename Pred>
  [[nodiscard]] bool PublishUntil(const std::string& topic,
                                  const rtc_msgs::msg::SimSensorState& msg, Pred done) {
    auto pub = node_->create_publisher<rtc_msgs::msg::SimSensorState>(topic, BestEffortQos());
    pub->on_activate();
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      pub->publish(msg);
      exec_.spin_some(20ms);
      if (done()) {
        return true;
      }
    }
    return false;
  }

  // Waits until `topic` has `expected` subscriptions, then holds a moment so
  // a late extra one would show.
  [[nodiscard]] std::size_t SubscriptionsOn(const std::string& topic, std::size_t expected) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (node_->count_subscribers(topic) < expected &&
           std::chrono::steady_clock::now() < deadline) {
      exec_.spin_some(10ms);
    }
    std::this_thread::sleep_for(100ms);
    exec_.spin_some(10ms);
    return node_->count_subscribers(topic);
  }

  rtc::MujocoNativeBackend& backend() { return *backend_; }

 private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::unique_ptr<rtc::MujocoNativeBackend> backend_;
};

std::vector<rclcpp::Parameter> BaseParams(const std::string& topic) {
  return {
      rclcpp::Parameter(LaneRig::Key("base_state.sensor_topic"), topic),
      rclcpp::Parameter(LaneRig::Key("base_state.pos"), std::string(kPosName)),
      rclcpp::Parameter(LaneRig::Key("base_state.quat"), std::string(kQuatName)),
      rclcpp::Parameter(LaneRig::Key("base_state.linvel"), std::string(kLinvelName)),
      rclcpp::Parameter(LaneRig::Key("base_state.angvel"), std::string(kAngvelName)),
  };
}

std::vector<rclcpp::Parameter> ImuParams(const std::string& topic,
                                         const std::vector<std::string>& sites = kSiteNames,
                                         const std::vector<std::string>& gyro = kGyroNames,
                                         const std::vector<std::string>& accel = kAccelNames) {
  return {
      rclcpp::Parameter(LaneRig::Key("imu_state.sensor_topic"), topic),
      rclcpp::Parameter(LaneRig::Key("imu_state.site_names"), sites),
      rclcpp::Parameter(LaneRig::Key("imu_state.gyro"), gyro),
      rclcpp::Parameter(LaneRig::Key("imu_state.accel"), accel),
  };
}

std::vector<rclcpp::Parameter> Join(std::vector<rclcpp::Parameter> a,
                                    const std::vector<rclcpp::Parameter>& b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

TEST(MujocoLaneConfigTest, ImuOnlyConfig_ClaimsImuNotBase) {
  const std::string topic = "/test_mujoco_lane_imu_only/sim_sensors";
  LaneRig rig("imu_only", ImuParams(topic));
  EXPECT_TRUE(rig.backend().HasImuState());
  EXPECT_FALSE(rig.backend().HasFloatingBase());
  ASSERT_TRUE(rig.PublishUntil(topic, BaseMessage(BaseInputs{}), [&rig] {
    rtc::DeviceStateCache c{};
    rig.backend().ReadImuState(c);
    return c.imu_sequence[0] == 1U;
  })) << "IMU sample never accepted";
  rtc::DeviceStateCache cache{};
  rig.backend().ReadImuState(cache);
  EXPECT_EQ(cache.imu_sequence[1], 1U);
  rig.backend().ReadBaseState(cache);
  EXPECT_EQ(cache.base_sequence, 0U);
}

TEST(MujocoLaneConfigTest, BaseOnlyConfig_ClaimsBaseNotImu) {
  const std::string topic = "/test_mujoco_lane_base_only/sim_sensors";
  LaneRig rig("base_only", BaseParams(topic));
  EXPECT_TRUE(rig.backend().HasFloatingBase());
  EXPECT_FALSE(rig.backend().HasImuState());
  ASSERT_TRUE(rig.PublishUntil(topic, BaseMessage(BaseInputs{}), [&rig] {
    rtc::DeviceStateCache c{};
    rig.backend().ReadBaseState(c);
    return c.base_sequence == 1U;
  })) << "base sample never accepted";
  rtc::DeviceStateCache cache{};
  rig.backend().ReadImuState(cache);
  EXPECT_EQ(cache.num_imu_sites, 0);
  EXPECT_EQ(cache.imu_sequence[0], 0U);
  EXPECT_EQ(cache.imu_sequence[1], 0U);
}

// One topic → one subscription decoding both lanes; two topics → one each, and
// each lane takes only its own.
TEST(MujocoLaneConfigTest, SharedTopic_OneSubscription) {
  const std::string topic = "/test_mujoco_lane_shared/sim_sensors";
  LaneRig rig("shared", Join(BaseParams(topic), ImuParams(topic)));
  ASSERT_TRUE(rig.backend().HasFloatingBase());
  ASSERT_TRUE(rig.backend().HasImuState());
  EXPECT_EQ(rig.SubscriptionsOn(topic, 1), 1U);
}

TEST(MujocoLaneConfigTest, TwoTopics_TwoSubscriptionsEachLaneAccepts) {
  const std::string base_topic = "/test_mujoco_lane_two/base_sensors";
  const std::string imu_topic = "/test_mujoco_lane_two/imu_sensors";
  LaneRig rig("two", Join(BaseParams(base_topic), ImuParams(imu_topic)));
  ASSERT_TRUE(rig.backend().HasFloatingBase());
  ASSERT_TRUE(rig.backend().HasImuState());
  EXPECT_EQ(rig.SubscriptionsOn(base_topic, 1), 1U);
  EXPECT_EQ(rig.SubscriptionsOn(imu_topic, 1), 1U);

  ASSERT_TRUE(rig.PublishUntil(base_topic, BaseMessage(BaseInputs{}), [&rig] {
    rtc::DeviceStateCache c{};
    rig.backend().ReadBaseState(c);
    return c.base_sequence == 1U;
  })) << "base sample never accepted on its own topic";
  rtc::DeviceStateCache cache{};
  rig.backend().ReadImuState(cache);
  EXPECT_EQ(cache.imu_sequence[0], 0U) << "the IMU lane read the base topic";

  ASSERT_TRUE(rig.PublishUntil(imu_topic, BaseMessage(BaseInputs{}), [&rig] {
    rtc::DeviceStateCache c{};
    rig.backend().ReadImuState(c);
    return c.imu_sequence[0] == 1U;
  })) << "IMU sample never accepted on its own topic";
  rig.backend().ReadBaseState(cache);
  EXPECT_EQ(cache.base_sequence, 1U) << "the base lane read the IMU topic";
}

// Leftover IMU keys under base_state refuse BOTH lanes: claiming the base alone
// would lose the IMU silently.
TEST(MujocoLaneConfigTest, LeftoverBaseStateImuKeys_RefuseBothLanes) {
  const std::string topic = "/test_mujoco_lane_leftover/sim_sensors";
  auto params = Join(BaseParams(topic), ImuParams(topic));
  params.emplace_back(LaneRig::Key("base_state.imu_gyro"), kGyroNames);
  LaneRig rig("leftover", params);
  EXPECT_FALSE(rig.backend().HasFloatingBase());
  EXPECT_FALSE(rig.backend().HasImuState());

  auto accel_only = BaseParams(topic);
  accel_only.emplace_back(LaneRig::Key("base_state.imu_accel"), kAccelNames);
  LaneRig rig2("leftover_accel", accel_only);
  EXPECT_FALSE(rig2.backend().HasFloatingBase());
  EXPECT_FALSE(rig2.backend().HasImuState());
}

// An IMU config error refuses the IMU lane only; the first case is the passing
// twin.
TEST(MujocoLaneConfigTest, ImuConfigError_RefusesImuOnlyBaseKept) {
  const std::string topic = "/test_mujoco_lane_err/sim_sensors";

  struct Case {
    const char* what;
    std::vector<std::string> sites;
    std::vector<std::string> gyro;
    std::vector<std::string> accel;
    bool imu_claimed;
  };

  const std::vector<Case> cases = {
      {"valid", kSiteNames, kGyroNames, kAccelNames, true},
      {"no sites", {}, {}, {}, false},
      {"duplicate site", {"site_a", "site_a"}, kGyroNames, kAccelNames, false},
      {"over capacity", {"a", "b", "c"}, {"g0", "g1", "g2"}, {"a0", "a1", "a2"}, false},
      {"gyro length", kSiteNames, {"imu_a_gyro"}, kAccelNames, false},
      {"accel length", kSiteNames, kGyroNames, {"imu_a_accel"}, false},
      {"empty name", kSiteNames, {"imu_a_gyro", ""}, kAccelNames, false},
      {"gyro is accel", kSiteNames, {"imu_a_gyro", "imu_b_accel"}, kAccelNames, false},
      {"gyro on two sites", kSiteNames, {"imu_a_gyro", "imu_a_gyro"}, kAccelNames, false},
      {"accel on two sites", kSiteNames, kGyroNames, {"imu_b_accel", "imu_b_accel"}, false},
      {"gyro is the other site's accel",
       kSiteNames,
       {"imu_a_gyro", "imu_a_accel"},
       kAccelNames,
       false},
  };
  int i = 0;
  for (const Case& c : cases) {
    LaneRig rig("err" + std::to_string(i++),
                Join(BaseParams(topic), ImuParams(topic, c.sites, c.gyro, c.accel)));
    EXPECT_EQ(rig.backend().HasImuState(), c.imu_claimed) << c.what;
    EXPECT_TRUE(rig.backend().HasFloatingBase()) << c.what;
  }
}

// The reverse: a base config error refuses the base lane only.
TEST(MujocoLaneConfigTest, BaseConfigError_RefusesBaseOnlyImuKept) {
  const std::string topic = "/test_mujoco_lane_base_err/sim_sensors";
  auto params = Join(BaseParams(topic), ImuParams(topic));
  params.erase(params.begin() + 2);  // base_state.linvel
  LaneRig rig("base_err", params);
  EXPECT_FALSE(rig.backend().HasFloatingBase());
  EXPECT_TRUE(rig.backend().HasImuState());
}

TEST(MujocoJointReceiptTest, StampsReceiptAndCountsEveryMessage) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mujoco_joint_receipt");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto cfg = Config("test_joint_receipt", "/test_mujoco_joint_receipt");
  cfg.joint_command_names = {"j0", "j1"};
  rtc::MujocoNativeBackend backend;
  backend.Configure(node.get(), cfg, group);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  auto pub = node->create_publisher<sensor_msgs::msg::JointState>(cfg.state_topic, BestEffortQos());
  pub->on_activate();

  sensor_msgs::msg::JointState msg;
  msg.name = {"j0", "j1"};
  msg.position = {1.0, 2.0};
  const auto deliver = [&](uint64_t want) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    rtc::DeviceStateCache c{};
    pub->publish(msg);
    while (std::chrono::steady_clock::now() < deadline) {
      exec.spin_some(20ms);
      static_cast<void>(backend.ReadState(c));
      if (c.joint_sequence >= want)
        return c;
    }
    return c;
  };

  rtc::DeviceStateCache before{};
  static_cast<void>(backend.ReadState(before));
  EXPECT_EQ(before.joint_sequence, 0U);
  EXPECT_EQ(before.joint_recv_steady_ns, 0);

  const rtc::DeviceStateCache first = deliver(1);
  ASSERT_EQ(first.joint_sequence, 1U);
  EXPECT_GT(first.joint_recv_steady_ns, 0);
  // The same clock read as the watchdog stamp.
  EXPECT_EQ(first.joint_recv_steady_ns, std::chrono::duration_cast<std::chrono::nanoseconds>(
                                            backend.LastStateStamp().time_since_epoch())
                                            .count());

  const rtc::DeviceStateCache second = deliver(2);
  ASSERT_EQ(second.joint_sequence, 2U);
  EXPECT_GE(second.joint_recv_steady_ns, first.joint_recv_steady_ns);

  rtc::DeviceStateCache read1{};
  rtc::DeviceStateCache read2{};
  static_cast<void>(backend.ReadState(read1));
  static_cast<void>(backend.ReadState(read2));
  EXPECT_EQ(read1.joint_sequence, 2U);
  EXPECT_EQ(read2.joint_sequence, 2U);
  EXPECT_EQ(read1.joint_recv_steady_ns, second.joint_recv_steady_ns);
  EXPECT_EQ(read2.joint_recv_steady_ns, second.joint_recv_steady_ns);

  exec.remove_node(node->get_node_base_interface());
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
