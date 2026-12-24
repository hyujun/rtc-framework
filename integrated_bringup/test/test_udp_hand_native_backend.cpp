// ── UdpHandNativeBackend sensor lane ─────────────────────────────────────────
//
// The fingertip lane carries a per-group receipt time and sample counter. The
// joint callback's `last_state_ns_` cannot stand in: joints keep arriving while
// the sensor stream stops, and an old force would read as a new contact.
//
// The packing assertions make the receipt assertions meaningful (a stamp on a
// lane that decoded nothing proves nothing). The other producer's suite is
// test_mujoco_native_backend.cpp; the backend → controller seam
// (DeviceStateCache → DeviceState) is rtc_controller_manager's
// test_rt_loop_pipeline.
//
// Command lane: a pd_feedforward command carries slot.feedforward (N·m)
// name-aligned with values, every other mode carries same-length zeros (the
// driver reads that as "no feedforward"), and both modes are declared to the
// controller manager's pairing check.

#include "integrated_bringup/backends/udp_hand_native_backend.hpp"
#include <rtc_msgs/msg/hand_sensor_state.hpp>
#include <rtc_msgs/msg/joint_command.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace {

using namespace std::chrono_literals;

constexpr const char* kGroupName = "test_hand";
constexpr const char* kSensorTopic = "/test_udp_hand/sensor_state";
constexpr int kNumFingertips = 4;
// The shipped p1b layout: 8 barometers + 3 ToF per fingertip, and the
// 7-value inference block (contact, f[3], u[3]) the decode path requires.
constexpr int kPrimaryPerGroup = 8;
constexpr int kSecondaryPerGroup = 3;
constexpr int kInferPerGroup = 7;

class UdpHandNativeBackendTest : public ::testing::Test {
 protected:
  void SetUp() override {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_udp_hand_backend");
    state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rtc::DeviceSensorLayout layout;
    layout.primary_count_per_group = kPrimaryPerGroup;
    layout.secondary_count_per_group = kSecondaryPerGroup;
    layout.values_per_group = kPrimaryPerGroup + kSecondaryPerGroup;
    layout.inference_values_per_group = kInferPerGroup;

    rtc::DeviceBackendConfig cfg;
    cfg.group_name = kGroupName;
    cfg.type = "udp_hand_native";
    cfg.sensor_topic = kSensorTopic;

    backend_ = std::make_unique<rtc::UdpHandNativeBackend>();
    // Layout BEFORE Configure — the header states that order, and OnSensorState
    // returns early without one, which would make every assertion here vacuous.
    backend_->SetSensorLayout(layout);
    backend_->Configure(node_.get(), cfg, state_cb_group_);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    rclcpp::QoS qos{1};
    qos.best_effort();
    sensor_pub_ = node_->create_publisher<rtc_msgs::msg::HandSensorState>(kSensorTopic, qos);
  }

  void TearDown() override {
    sensor_pub_.reset();
    executor_->remove_node(node_->get_node_base_interface());
    executor_.reset();
    backend_.reset();
    node_.reset();
  }

  /// One message carrying `n_tips` fingertips. `enable_mask` bit f sets that
  /// fingertip's `inference_enable`; the force is f-dependent so a mis-indexed
  /// decode is visible rather than plausible.
  void PublishSensorState(int n_tips, unsigned enable_mask) {
    rtc_msgs::msg::HandSensorState msg;
    msg.header.stamp = node_->now();
    msg.fingertips.resize(static_cast<std::size_t>(n_tips));
    for (int f = 0; f < n_tips; ++f) {
      auto& ft = msg.fingertips[static_cast<std::size_t>(f)];
      ft.inference_enable = ((enable_mask >> static_cast<unsigned>(f)) & 1U) != 0U;
      ft.contact_flag = static_cast<float>(f) + 0.5F;
      for (int j = 0; j < 3; ++j) {
        ft.f[static_cast<std::size_t>(j)] = static_cast<float>((f * 10) + j);
        ft.u[static_cast<std::size_t>(j)] = static_cast<float>((f * 100) + j);
      }
      for (int b = 0; b < kPrimaryPerGroup; ++b) {
        ft.barometer[static_cast<std::size_t>(b)] = static_cast<float>((f * 8) + b);
      }
    }
    sensor_pub_->publish(msg);
    SpinUntilDelivered();
  }

  void SpinUntilDelivered() {
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    for (int i = 0; i < 20; ++i) {
      executor_->spin_some(20ms);
      if (std::chrono::steady_clock::now() >= deadline) {
        break;
      }
    }
  }

  rtc::DeviceStateCache ReadSensors() {
    rtc::DeviceStateCache cache{};
    backend_->ReadSensorState(cache);
    return cache;
  }

  static int64_t SteadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr state_cb_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<rtc::UdpHandNativeBackend> backend_;
  rclcpp::Publisher<rtc_msgs::msg::HandSensorState>::SharedPtr sensor_pub_;
};

TEST_F(UdpHandNativeBackendTest, BeforeAnyMessage_ClaimsNoReceipt) {
  const rtc::DeviceStateCache cache = ReadSensors();
  EXPECT_EQ(cache.num_inference_groups, 0);
  for (std::size_t i = 0; i < cache.inference_recv_steady_ns.size(); ++i) {
    // 0 = never received. A consumer reads that as "no claim" and withholds
    // the lane, rather than computing an age against the steady epoch.
    EXPECT_EQ(cache.inference_recv_steady_ns[i], 0) << "fingertip " << i;
    EXPECT_EQ(cache.inference_sequence[i], 0U) << "fingertip " << i;
  }
}

TEST_F(UdpHandNativeBackendTest, DecodesInferenceBlockPerFingertip) {
  PublishSensorState(kNumFingertips, /*enable_mask=*/0xFU);

  const rtc::DeviceStateCache cache = ReadSensors();

  ASSERT_EQ(cache.num_inference_groups, kNumFingertips);
  for (int f = 0; f < kNumFingertips; ++f) {
    const auto base = static_cast<std::size_t>(f * kInferPerGroup);
    EXPECT_TRUE(cache.inference_enable[static_cast<std::size_t>(f)]) << "f=" << f;
    EXPECT_FLOAT_EQ(cache.inference_data[base], static_cast<float>(f) + 0.5F);
    EXPECT_FLOAT_EQ(cache.inference_data[base + 1], static_cast<float>(f * 10));
    EXPECT_FLOAT_EQ(cache.inference_data[base + 4], static_cast<float>(f * 100));
  }
}

TEST_F(UdpHandNativeBackendTest, StampsReceiptAndAdvancesSequencePerGroup) {
  const int64_t before = SteadyNowNs();
  PublishSensorState(kNumFingertips, /*enable_mask=*/0xFU);
  const int64_t after = SteadyNowNs();

  const rtc::DeviceStateCache first = ReadSensors();
  for (int f = 0; f < kNumFingertips; ++f) {
    const auto fu = static_cast<std::size_t>(f);
    // Bracketed by the field's clock: a ROS-time or `header.stamp` stamp would fall
    // outside (header.stamp is not what freshness is judged on here).
    EXPECT_GE(first.inference_recv_steady_ns[fu], before) << "f=" << f;
    EXPECT_LE(first.inference_recv_steady_ns[fu], after) << "f=" << f;
    EXPECT_EQ(first.inference_sequence[fu], 1U) << "f=" << f;
  }

  PublishSensorState(kNumFingertips, /*enable_mask=*/0xFU);
  const rtc::DeviceStateCache second = ReadSensors();
  for (int f = 0; f < kNumFingertips; ++f) {
    const auto fu = static_cast<std::size_t>(f);
    EXPECT_EQ(second.inference_sequence[fu], 2U) << "f=" << f;
    EXPECT_GE(second.inference_recv_steady_ns[fu], first.inference_recv_steady_ns[fu]) << "f=" << f;
  }
}

TEST_F(UdpHandNativeBackendTest, DisabledFingertipStillRecordsReceipt) {
  // Every fingertip arrives; only fingertip 1 carries a usable estimate.
  PublishSensorState(kNumFingertips, /*enable_mask=*/0x2U);

  const rtc::DeviceStateCache cache = ReadSensors();

  EXPECT_FALSE(cache.inference_enable[0]);
  EXPECT_TRUE(cache.inference_enable[1]);
  // The flag is the firmware's verdict on the VALUE, the stamp is when a sample
  // ARRIVED: a disabled tip still records receipt, else it looks like a dead lane.
  EXPECT_GT(cache.inference_recv_steady_ns[0], 0);
  EXPECT_EQ(cache.inference_sequence[0], 1U);
}

TEST_F(UdpHandNativeBackendTest, ShortMessageLeavesAbsentFingertipsUntouched) {
  PublishSensorState(kNumFingertips, /*enable_mask=*/0xFU);
  const rtc::DeviceStateCache full = ReadSensors();
  ASSERT_EQ(full.inference_sequence[3], 1U);

  // A message that stops reporting the last two fingertips — a per-finger quiet lane.
  PublishSensorState(/*n_tips=*/2, /*enable_mask=*/0x3U);
  const rtc::DeviceStateCache partial = ReadSensors();

  EXPECT_EQ(partial.inference_sequence[0], 2U);
  EXPECT_EQ(partial.inference_sequence[1], 2U);
  // Fingertip 3's counter and stamp stay put, so its age grows — the only signal
  // that it went quiet (the force stays cached and `inference_enable` stays true).
  EXPECT_EQ(partial.inference_sequence[3], full.inference_sequence[3]);
  EXPECT_EQ(partial.inference_recv_steady_ns[3], full.inference_recv_steady_ns[3]);
}

// ── Command lane — WriteCommand ──

const std::vector<std::string> kCmdNames = {"j_a", "j_b", "j_c", "j_d"};

class UdpHandBackendWriteCommandTest : public ::testing::Test {
 protected:
  void SetUp() override {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_udp_hand_backend_cmd");
    state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rtc::DeviceBackendConfig cfg;
    cfg.group_name = "test_hand_cmd";
    cfg.type = "udp_hand_native";
    cfg.state_topic = "/test_udp_hand_cmd/joint_states";
    cfg.command_topic = "/test_udp_hand_cmd/joint_command";
    cfg.joint_command_names = kCmdNames;
    backend_ = std::make_unique<rtc::UdpHandNativeBackend>();
    backend_->Configure(node_.get(), cfg, state_cb_group_);
    backend_->Activate();  // LifecyclePublisher publishes only when active.

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());

    rclcpp::QoS qos{1};
    qos.best_effort();
    cmd_sub_ = node_->create_subscription<rtc_msgs::msg::JointCommand>(
        cfg.command_topic, qos,
        [this](rtc_msgs::msg::JointCommand::SharedPtr msg) { received_.push_back(*msg); });
  }

  void TearDown() override {
    cmd_sub_.reset();
    executor_->remove_node(node_->get_node_base_interface());
    executor_.reset();
    backend_.reset();
    node_.reset();
  }

  // Spins until a command arrives (500 ms at most).
  void SpinUntilReceived() {
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (received_.empty() && std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(20ms);
    }
  }

  rtc_msgs::msg::JointCommand WriteAndReceive(const rtc::PublishSnapshot::GroupCommandSlot& slot,
                                              rtc::CommandType command_type) {
    received_.clear();
    backend_->WriteCommand(slot, command_type);
    SpinUntilReceived();
    EXPECT_FALSE(received_.empty()) << "JointCommand not delivered within timeout";
    return received_.empty() ? rtc_msgs::msg::JointCommand{} : received_.back();
  }

  static rtc::PublishSnapshot::GroupCommandSlot FullWidthSlot() {
    rtc::PublishSnapshot::GroupCommandSlot slot{};
    slot.num_channels = static_cast<int>(kCmdNames.size());
    return slot;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr state_cb_group_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::unique_ptr<rtc::UdpHandNativeBackend> backend_;
  rclcpp::Subscription<rtc_msgs::msg::JointCommand>::SharedPtr cmd_sub_;
  std::vector<rtc_msgs::msg::JointCommand> received_;
};

// A position command sends a same-length ZERO feedforward, never the slot's
// content and never empty.
TEST_F(UdpHandBackendWriteCommandTest, PositionMode_ZeroesFeedforwardAtCommandWidth) {
  auto slot = FullWidthSlot();
  const std::vector<double> cmds = {0.1, -0.2, 0.3, -0.4};
  for (std::size_t i = 0; i < cmds.size(); ++i) {
    slot.commands[i] = cmds[i];
    slot.feedforward[i] = 100.0 + static_cast<double>(i);  // must NOT leak out
  }

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPosition);

  EXPECT_EQ(msg.command_type, "position");
  EXPECT_EQ(msg.joint_names, kCmdNames);
  ASSERT_EQ(msg.values.size(), kCmdNames.size());
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.values[i], cmds[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], 0.0) << "i=" << i;
  }
}

// pd_feedforward: index-aligned with values (the driver re-orders both by
// joint_names, so alignment keeps a torque on its joint).
TEST_F(UdpHandBackendWriteCommandTest, PdFeedforwardMode_CopiesFeedforward) {
  auto slot = FullWidthSlot();
  const std::vector<double> cmds = {1.0, 2.0, 3.0, 4.0};
  const std::vector<double> ffs = {-0.05, 0.025, -0.0125, 0.00625};
  for (std::size_t i = 0; i < cmds.size(); ++i) {
    slot.commands[i] = cmds[i];
    slot.feedforward[i] = ffs[i];
  }

  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPdFeedforward);

  EXPECT_EQ(msg.command_type, "pd_feedforward");
  ASSERT_EQ(msg.values.size(), kCmdNames.size());
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.values[i], cmds[i]) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], ffs[i]) << "i=" << i;
  }
}

// The message object is reused across ticks: a position command after
// pd_feedforward must not carry the stale torque.
TEST_F(UdpHandBackendWriteCommandTest, PositionAfterPdFeedforward_ClearsStaleFeedforward) {
  auto slot = FullWidthSlot();
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    slot.commands[i] = 0.5;
    slot.feedforward[i] = 0.07;
  }
  (void)WriteAndReceive(slot, rtc::CommandType::kPdFeedforward);
  const auto msg = WriteAndReceive(slot, rtc::CommandType::kPosition);
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.feedforward[i], 0.0) << "i=" << i;
  }
}

// The safe output replays the last position target but never the last torque (it
// was computed for an earlier pose and would be held open-loop).
TEST_F(UdpHandBackendWriteCommandTest, SafeCommand_ReplaysPositionWithZeroFeedforward) {
  auto slot = FullWidthSlot();
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    slot.commands[i] = 0.3 + static_cast<double>(i);
    slot.feedforward[i] = 0.07;
  }
  (void)WriteAndReceive(slot, rtc::CommandType::kPdFeedforward);
  received_.clear();
  backend_->WriteSafeCommand();
  SpinUntilReceived();
  ASSERT_FALSE(received_.empty());
  const auto& msg = received_.back();
  ASSERT_EQ(msg.values.size(), kCmdNames.size());
  ASSERT_EQ(msg.feedforward.size(), kCmdNames.size());
  for (std::size_t i = 0; i < kCmdNames.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.values[i], 0.3 + static_cast<double>(i)) << "i=" << i;
    EXPECT_DOUBLE_EQ(msg.feedforward[i], 0.0) << "i=" << i;
  }
}

// The pairing check: both position-bearing modes are declared, torque is not.
TEST(UdpHandNativeBackendCommandTypes, AcceptsPositionAndPdFeedforwardOnly) {
  rtc::UdpHandNativeBackend backend;
  EXPECT_TRUE(backend.AcceptsCommandType(rtc::CommandType::kPosition));
  EXPECT_TRUE(backend.AcceptsCommandType(rtc::CommandType::kPdFeedforward));
  EXPECT_FALSE(backend.AcceptsCommandType(rtc::CommandType::kTorque));
}

// ── Joint-lane receipt stamp and counter ──
//
// Stamped and counted once per message that reaches the cache, from the same
// clock read as the watchdog stamp; an RT read leaves them alone.
TEST(UdpHandNativeBackendJointReceipt, StampsReceiptAndCountsEveryMessage) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_udp_hand_joint_receipt");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rtc::DeviceBackendConfig cfg;
  cfg.group_name = "test_hand_joint_receipt";
  cfg.type = "udp_hand_native";
  cfg.state_topic = "/test_udp_hand_joint_receipt/joint_states";
  cfg.command_topic = "/test_udp_hand_joint_receipt/joint_command";
  cfg.joint_command_names = {"j0", "j1"};
  rtc::UdpHandNativeBackend backend;
  backend.Configure(node.get(), cfg, group);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  auto pub = node->create_publisher<sensor_msgs::msg::JointState>(cfg.state_topic,
                                                                  rclcpp::QoS(1).reliable());
  pub->on_activate();

  sensor_msgs::msg::JointState msg;
  msg.name = {"j0", "j1"};
  msg.position = {1.0, 2.0};
  const auto deliver = [&](uint64_t want) {
    rtc::DeviceStateCache c{};
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    pub->publish(msg);
    while (std::chrono::steady_clock::now() < deadline) {
      exec.spin_some(20ms);
      static_cast<void>(backend.ReadState(c));
      if (c.joint_sequence >= want) {
        break;
      }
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
  EXPECT_EQ(first.joint_recv_steady_ns, std::chrono::duration_cast<std::chrono::nanoseconds>(
                                            backend.LastStateStamp().time_since_epoch())
                                            .count());

  const rtc::DeviceStateCache second = deliver(2);
  ASSERT_EQ(second.joint_sequence, 2U);
  EXPECT_GE(second.joint_recv_steady_ns, first.joint_recv_steady_ns);

  for (int i = 0; i < 2; ++i) {
    rtc::DeviceStateCache read{};
    static_cast<void>(backend.ReadState(read));
    EXPECT_EQ(read.joint_sequence, 2U) << "read " << i;
    EXPECT_EQ(read.joint_recv_steady_ns, second.joint_recv_steady_ns) << "read " << i;
  }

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
