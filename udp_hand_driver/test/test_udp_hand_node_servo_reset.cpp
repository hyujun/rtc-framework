// The servo and fault reset services of UdpHandNode, end to end: the node on vcan0 against
// FakeHandFirmware. The state machines' own branches are test_hand_servo_reset's
// and test_hand_fault_reset's;
// here it is the service reply, the failure detector during the silence, and who
// sends servo-on when a reset is cut short.

#include "rtc_communication/can/canfd_transport.hpp"
#include "rtc_communication/testing/can_test_support.hpp"
#include "udp_hand_driver/fake_hand_firmware.hpp"
#include "udp_hand_driver/hand_canfd_packets.hpp"
#include "udp_hand_driver/udp_hand_node.hpp"
#include "warn_capture.hpp"
#include <rtc_msgs/msg/joint_command.hpp>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <gtest/gtest.h>
#include <linux/can.h>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using lifecycle_msgs::msg::State;
using std_srvs::srv::Trigger;
using udp_hand_driver::FakeHandFirmware;
namespace canfd = udp_hand_driver::canfd;

constexpr const char* kService = "/servo_test/right/servo_reset";
constexpr const char* kFaultService = "/servo_test/right/fault_reset";
constexpr const char* kEstopTopic = "/servo_test/estop";
constexpr const char* kJointTopic = "/servo_test/right/joint_states";
constexpr const char* kCommandTopic = "/servo_test/right/joint_command";
constexpr double kLoopHz = 250.0;  // a slot the peer thread keeps up with

// The right hand behind its own socket on a thread. Counts every motor driver
// control frame on the bus, whoever it is addressed to.
class VcanHand {
 public:
  explicit VcanHand(FakeHandFirmware::Config cfg) : firmware_(cfg), transport_(Config()) {
    open_ = transport_.Open();
    if (open_)
      thread_ = std::thread([this] { Run(); });
  }

  ~VcanHand() {
    stop_ = true;
    if (thread_.joinable())
      thread_.join();
  }

  [[nodiscard]] bool open() const { return open_; }

  void GoSilent() { silent_ = true; }

  [[nodiscard]] int offs() const { return offs_; }

  [[nodiscard]] int ons() const { return ons_; }

  [[nodiscard]] int faults() const { return faults_; }

  [[nodiscard]] int fault_command() const { return fault_command_; }

  [[nodiscard]] int positions_after_fault() const { return positions_after_fault_; }

  [[nodiscard]] int far_positions_after_fault() const { return far_positions_after_fault_; }

  [[nodiscard]] int misaddressed() const { return misaddressed_; }

  [[nodiscard]] bool servos_on() {
    std::lock_guard lock(mutex_);
    return firmware_.servos_on();
  }

 private:
  static rtc::CanFdTransportConfig Config() {
    rtc::CanFdTransportConfig cfg{};
    cfg.interface_name = rtc::test::kVcanInterface;
    cfg.extended_frame = true;
    cfg.bitrate_switch = true;
    return cfg;
  }

  void Run() {
    canfd_frame rx{};
    std::array<FakeHandFirmware::CanFdFrame, canfd::kNumRespFrames> out{};
    const timespec poll{0, 5'000'000};
    while (!stop_) {
      if (transport_.RecvFrameWithTimeout(rx, poll) <= 0)
        continue;
      const std::uint32_t id = rx.can_id & canfd::kExtIdMask;
      if (canfd::MsgTypeOf(id) == static_cast<std::uint8_t>(canfd::MsgType::kCmd) &&
          canfd::FrameIndexOf(id) == canfd::kDriverControlIdx) {
        if (id != canfd::CmdId(canfd::kNodeRightHand, canfd::kDriverControlIdx))
          ++misaddressed_;
        if (rx.data[0] == 5 || rx.data[0] == 7) {
          fault_command_ = rx.data[0];
          ++faults_;
        } else
          ++(rx.data[0] == 1 ? ons_ : offs_);
      }
      if (faults_ > 0 && id == canfd::CmdId(canfd::kNodeRightHand, canfd::kCmdPositionIdx)) {
        float first = 0.0f;
        std::memcpy(&first, rx.data, sizeof(first));
        ++positions_after_fault_;
        // The model is at 0 after homing.
        if (std::abs(first) > 0.1f)
          ++far_positions_after_fault_;
      }
      if (silent_)
        continue;
      std::size_t count = 0;
      {
        std::lock_guard lock(mutex_);
        count = firmware_.BuildCanFdResponse(rx.can_id, rx.data, rx.len, out.data(), out.size());
      }
      for (std::size_t i = 0; i < count; ++i) {
        canfd_frame tx{};
        tx.can_id = out[i].can_id | CAN_EFF_FLAG;
        tx.len = static_cast<__u8>(out[i].len);
        tx.flags = CANFD_BRS;
        std::memcpy(tx.data, out[i].data.data(), out[i].len);
        (void)transport_.SendFrame(tx);
      }
    }
  }

  FakeHandFirmware firmware_;
  rtc::CanFdTransport transport_;
  bool open_{false};
  std::mutex mutex_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> silent_{false};
  std::atomic<int> offs_{0};
  std::atomic<int> ons_{0};
  std::atomic<int> faults_{0};
  std::atomic<int> fault_command_{0};
  std::atomic<int> positions_after_fault_{0};
  std::atomic<int> far_positions_after_fault_{0};
  std::atomic<int> misaddressed_{0};
  std::thread thread_;
};

rclcpp::NodeOptions Options(const std::vector<rclcpp::Parameter>& extra) {
  std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("sil_mode", "off"),
      rclcpp::Parameter("protocol_version", "2"),
      rclcpp::Parameter("communication_mode", "bulk"),
      rclcpp::Parameter("can_interface", rtc::test::kVcanInterface),
      rclcpp::Parameter("recv_timeout_ms", 1.8),
      rclcpp::Parameter("loop_rate_hz", kLoopHz),
      rclcpp::Parameter("check_sensor", false),
      rclcpp::Parameter("estop_topic", kEstopTopic),
      rclcpp::Parameter("servo_reset_service", kService),
  };
  // Later entries win: replace, since duplicate overrides are not merged.
  for (const auto& p : extra) {
    std::erase_if(params, [&p](const auto& q) { return q.get_name() == p.get_name(); });
    params.push_back(p);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides(params);
  return options;
}

FakeHandFirmware::Config HandConfig() {
  FakeHandFirmware::Config cfg;
  cfg.cmd_ack = canfd::CmdAck::kNone;
  return cfg;
}

class ServoResetNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void TearDown() override {
    if (node_) {
      exec_.remove_node(node_->get_node_base_interface());
      exec_.remove_node(probe_);
    }
    client_.reset();
    node_.reset();
    hand_.reset();
  }

  void Start(FakeHandFirmware::Config hand, const std::vector<rclcpp::Parameter>& extra = {}) {
    hand_ = std::make_unique<VcanHand>(hand);
    ASSERT_TRUE(hand_->open());
    node_ = std::make_shared<UdpHandNode>(Options(extra));
    probe_ = std::make_shared<rclcpp::Node>("servo_reset_probe");
    client_ = probe_->create_client<Trigger>(kService);
    estop_pub_ =
        probe_->create_publisher<std_msgs::msg::Bool>(kEstopTopic, rclcpp::QoS(1).reliable());
    exec_.add_node(node_->get_node_base_interface());
    exec_.add_node(probe_);
    ASSERT_EQ(node_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_TRUE(SpinUntil(
        [&] { return client_->service_is_ready() && estop_pub_->get_subscription_count() > 0; },
        10s));
  }

  void Activate() {
    ASSERT_EQ(node_->activate().id(), State::PRIMARY_STATE_ACTIVE);
    SpinFor(200ms);
  }

  template <typename Pred>
  bool SpinUntil(Pred&& pred, std::chrono::nanoseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!pred()) {
      if (std::chrono::steady_clock::now() >= deadline)
        return false;
      exec_.spin_once(5ms);
    }
    return true;
  }

  void SpinFor(std::chrono::nanoseconds d) {
    (void)SpinUntil([] { return false; }, d);
  }

  using Future = rclcpp::Client<Trigger>::SharedFuture;

  Future Call() {
    return client_->async_send_request(std::make_shared<Trigger::Request>()).future.share();
  }

  Trigger::Response::SharedPtr Wait(const Future& f) {
    if (!SpinUntil([&] { return f.wait_for(0s) == std::future_status::ready; }, 5s)) {
      ADD_FAILURE() << "the service never answered";
      return std::make_shared<Trigger::Response>();
    }
    return f.get();
  }

  static bool Has(const Trigger::Response::SharedPtr& r, const std::string& text) {
    return r->message.find(text) != std::string::npos;
  }

  void PublishEstop() {
    std_msgs::msg::Bool msg;
    msg.data = true;
    estop_pub_->publish(msg);
  }

  std::unique_ptr<VcanHand> hand_;
  std::shared_ptr<UdpHandNode> node_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Client<Trigger>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

constexpr const char* kLinkLatched = "Hand link failure latched";

// 300 ms without telemetry — three times link_fail_timeout_ms — is the reset's
// own doing and latches nothing; a hand that goes silent afterwards does.
TEST_F(ServoResetNodeTest, SucceedsThroughASilenceTheDetectorWouldLatchOn) {
  SKIP_IF_NO_FD_VCAN();
  auto cfg = HandConfig();
  cfg.servo_silence_reqs = static_cast<int>(0.3 * kLoopHz);
  ASSERT_NO_FATAL_FAILURE(Start(cfg));
  auto refused = Wait(Call());
  EXPECT_FALSE(refused->success);
  EXPECT_TRUE(Has(refused, "reason=not_running")) << refused->message;

  ASSERT_NO_FATAL_FAILURE(Activate());
  udp_hand_driver::test_support::WarnCapture capture;
  for (int i = 1; i <= 2; ++i) {
    const auto r = Wait(Call());
    EXPECT_TRUE(r->success) << r->message;
    EXPECT_TRUE(Has(r, "outcome=done")) << r->message;
    EXPECT_EQ(hand_->offs(), i);
    EXPECT_EQ(hand_->ons(), i);
    EXPECT_TRUE(hand_->servos_on());
    SpinFor(200ms);
  }
  EXPECT_EQ(hand_->misaddressed(), 0);
  EXPECT_EQ(capture.Count(kLinkLatched), 0);

  hand_->GoSilent();
  EXPECT_TRUE(SpinUntil([&] { return capture.Count(kLinkLatched) > 0; }, 3s));
}

// A hand that never comes back: the reset fails, and only then the link latches.
TEST_F(ServoResetNodeTest, NoTelemetryAfterwardsFailsAndThenLatchesTheLink) {
  SKIP_IF_NO_FD_VCAN();
  auto cfg = HandConfig();
  cfg.servo_silence_reqs = std::numeric_limits<int>::max();
  ASSERT_NO_FATAL_FAILURE(Start(cfg));
  ASSERT_NO_FATAL_FAILURE(Activate());
  udp_hand_driver::test_support::WarnCapture capture;
  const auto r = Wait(Call());
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=no_telemetry")) << r->message;
  EXPECT_TRUE(SpinUntil([&] { return capture.Count(kLinkLatched) > 0; }, 3s));
}

TEST_F(ServoResetNodeTest, SecondCallWhileBusyIsRefusedAndTheFirstStillAnswers) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(Start(HandConfig()));
  ASSERT_NO_FATAL_FAILURE(Activate());
  const auto first = Call();
  const auto second = Call();
  const auto r2 = Wait(second);
  EXPECT_FALSE(r2->success);
  EXPECT_TRUE(Has(r2, "reason=busy")) << r2->message;
  EXPECT_TRUE(Wait(first)->success);
  EXPECT_EQ(hand_->offs(), 1);
}

TEST_F(ServoResetNodeTest, UnansweredOnFailsAndTheStopPathSendsItAgain) {
  SKIP_IF_NO_FD_VCAN();
  auto cfg = HandConfig();
  cfg.servo_lost_on_replies = 1000;
  ASSERT_NO_FATAL_FAILURE(Start(cfg));
  ASSERT_NO_FATAL_FAILURE(Activate());
  const auto r = Wait(Call());
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=on_no_reply")) << r->message;
  EXPECT_TRUE(Has(r, "on_sends=3")) << r->message;
  EXPECT_EQ(hand_->ons(), 3);
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  SpinFor(50ms);
  EXPECT_EQ(hand_->ons(), 6);
}

// Long off time, so that whatever cuts the reset short lands inside it.
const std::vector<rclcpp::Parameter> kLongOff = {
    rclcpp::Parameter("servo_reset_off_wait_s", 0.4),
    rclcpp::Parameter("servo_reset_on_retries", 0),
    rclcpp::Parameter("servo_reset_resp_timeout_s", 0.1),
    rclcpp::Parameter("servo_reset_resume_timeout_s", 0.2),
};

TEST_F(ServoResetNodeTest, DeactivateMidResetSwitchesTheServosBackOnAndAnswers) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(Start(HandConfig(), kLongOff));
  ASSERT_NO_FATAL_FAILURE(Activate());
  const auto f = Call();
  ASSERT_TRUE(SpinUntil([&] { return hand_->offs() == 1; }, 2s));
  ASSERT_EQ(hand_->ons(), 0);
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  const auto r = Wait(f);
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=aborted servo_on=sent")) << r->message;
  EXPECT_EQ(hand_->ons(), 1);
  EXPECT_TRUE(hand_->servos_on());
}

TEST_F(ServoResetNodeTest, EstopMidResetNeverSendsOnAndStillAnswers) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(Start(HandConfig(), kLongOff));
  ASSERT_NO_FATAL_FAILURE(Activate());
  const auto f = Call();
  ASSERT_TRUE(SpinUntil([&] { return hand_->offs() == 1; }, 2s));
  PublishEstop();
  const auto r = Wait(f);
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=aborted") || Has(r, "outcome=estop")) << r->message;
  SpinFor(500ms);
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  SpinFor(50ms);
  EXPECT_EQ(hand_->ons(), 0);

  // The way back: a new run sends nothing by itself, a new reset does.
  ASSERT_NO_FATAL_FAILURE(Activate());
  EXPECT_EQ(hand_->ons(), 0);
  EXPECT_TRUE(Wait(Call())->success);
  EXPECT_TRUE(hand_->servos_on());
}

// The E-Stop is in the subscription's queue but the executor never got to it:
// the stop path must look before it sends servo-on.
TEST_F(ServoResetNodeTest, EstopStillQueuedAtDeactivateSendsNoOn) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(Start(HandConfig(), kLongOff));
  ASSERT_NO_FATAL_FAILURE(Activate());
  const auto f = Call();
  ASSERT_TRUE(SpinUntil([&] { return hand_->offs() == 1; }, 2s));
  PublishEstop();
  std::this_thread::sleep_for(100ms);  // delivered, not spun
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(Has(Wait(f), "outcome=aborted servo_on=not_sent"));
  EXPECT_EQ(hand_->ons(), 0);
}

// ── Fault reset ─────────────────────────────────────────────────────────────

class FaultResetNodeTest : public ServoResetNodeTest {
 protected:
  void TearDown() override {
    timer_.reset();
    command_pub_.reset();
    joint_sub_.reset();
    fault_client_.reset();
    ServoResetNodeTest::TearDown();
  }

  // The node with a commander on it, which holds `stale` until it sees a joint
  // state after the fault clear and follows the measured pose from then on
  // (`follows` false: never).
  void StartFault(FakeHandFirmware::Config hand, bool follows = true,
                  const std::string& method = "fault_clear") {
    ASSERT_NO_FATAL_FAILURE(
        Start(hand, {
                        rclcpp::Parameter("fault_reset_service", kFaultService),
                        rclcpp::Parameter("fault_reset_complete_timeout_s", 2.0),
                        rclcpp::Parameter("fault_reset_method", method),
                        rclcpp::Parameter("joint_state_topic", kJointTopic),
                        rclcpp::Parameter("command_topic", kCommandTopic),
                    }));
    fault_client_ = probe_->create_client<Trigger>(kFaultService);
    joint_sub_ = probe_->create_subscription<sensor_msgs::msg::JointState>(
        kJointTopic, rclcpp::SensorDataQoS().keep_last(1),
        [this, follows](const sensor_msgs::msg::JointState& msg) {
          if (hand_->faults() == 0)
            return;
          ++joints_after_fault_;
          first_joint_ = joints_after_fault_ == 1 ? msg.position[0] : first_joint_;
          if (follows)
            command_.assign(msg.position.begin(), msg.position.end());
        });
    command_pub_ = probe_->create_publisher<rtc_msgs::msg::JointCommand>(
        kCommandTopic, rclcpp::QoS(1).best_effort());
    timer_ = probe_->create_wall_timer(4ms, [this] {
      rtc_msgs::msg::JointCommand msg;
      msg.values.assign(command_.begin(), command_.end());
      command_pub_->publish(msg);
    });
    ASSERT_NO_FATAL_FAILURE(Activate());
    ASSERT_TRUE(SpinUntil([&] { return fault_client_->service_is_ready(); }, 10s));
  }

  Future CallFault() {
    return fault_client_->async_send_request(std::make_shared<Trigger::Request>()).future.share();
  }

  static FakeHandFirmware::Config Homing(double seconds, bool silent = true) {
    auto cfg = HandConfig();
    cfg.fault_homing_reqs = static_cast<int>(seconds * kLoopHz);
    cfg.fault_homing_silent = silent;
    return cfg;
  }

  rclcpp::Client<Trigger>::SharedPtr fault_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<rtc_msgs::msg::JointCommand>::SharedPtr command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<double> command_ = std::vector<double>(udp_hand_driver::kNumHandMotors, 0.6);
  int joints_after_fault_{0};
  double first_joint_{-1.0};
};

TEST_F(FaultResetNodeTest, OnlyRealPosesAndCommandsOnThemPassAndTheReplyComesLast) {
  SKIP_IF_NO_FD_VCAN();
  for (const bool silent : {true, false}) {
    SCOPED_TRACE(silent ? "silent" : "false positions");
    joints_after_fault_ = 0;
    command_.assign(command_.size(), 0.6);
    ASSERT_NO_FATAL_FAILURE(StartFault(Homing(0.6, silent)));
    udp_hand_driver::test_support::WarnCapture capture;
    const auto f = CallFault();
    ASSERT_TRUE(SpinUntil([&] { return hand_->faults() == 1; }, 2s));
    SpinFor(50ms);
    const int positions = hand_->positions_after_fault();
    joints_after_fault_ = 0;
    SpinFor(300ms);
    EXPECT_EQ(joints_after_fault_, 0);
    EXPECT_EQ(hand_->positions_after_fault(), positions);
    const auto r = Wait(f);
    EXPECT_TRUE(r->success) << r->message;
    EXPECT_TRUE(Has(r, "outcome=done accepted=yes completed=yes")) << r->message;
    EXPECT_NEAR(first_joint_, 0.0, 0.01);
    SpinFor(100ms);
    EXPECT_GT(hand_->positions_after_fault(), positions);
    EXPECT_EQ(hand_->far_positions_after_fault(), 0);
    EXPECT_EQ(hand_->misaddressed(), 0);
    EXPECT_EQ(capture.Count(kLinkLatched), 0);
    TearDown();
  }
}

TEST_F(FaultResetNodeTest, ACommanderThatKeepsTheOldPoseNeverReachesTheHand) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(StartFault(Homing(0.2), /*follows=*/false));
  const auto r = Wait(CallFault());
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=command_far")) << r->message;
  SpinFor(200ms);
  EXPECT_EQ(hand_->far_positions_after_fault(), 0);
}

TEST_F(FaultResetNodeTest, DriverResetUsesSubcommandSevenAndCompletes) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(StartFault(Homing(0.2), true, "driver_reset"));
  const auto r = Wait(CallFault());
  EXPECT_TRUE(r->success) << r->message;
  EXPECT_TRUE(Has(r, "outcome=done accepted=yes completed=yes")) << r->message;
  EXPECT_EQ(hand_->faults(), 1);
  EXPECT_EQ(hand_->fault_command(), 7);
  EXPECT_EQ(hand_->far_positions_after_fault(), 0);
  EXPECT_EQ(hand_->misaddressed(), 0);
}

// The accept is lost while the hand homes: one reset, and the completion ends it.
TEST_F(FaultResetNodeTest, DriverResetWithALostAcceptIsSentOnceAndCompletes) {
  SKIP_IF_NO_FD_VCAN();
  auto hand = Homing(0.8);
  hand.fault_lost_accepts = 1;
  ASSERT_NO_FATAL_FAILURE(StartFault(hand, true, "driver_reset"));
  const auto r = Wait(CallFault());
  EXPECT_TRUE(r->success) << r->message;
  EXPECT_EQ(hand_->faults(), 1);
  EXPECT_EQ(hand_->fault_command(), 7);
  EXPECT_EQ(hand_->far_positions_after_fault(), 0);
}

// The silence is the reset's own doing until it gives up; a hand still silent
// then latches the link, and no servo command may go to it.
TEST_F(FaultResetNodeTest, AHandThatNeverAnswersLatchesTheLinkOnlyAfterTheReset) {
  SKIP_IF_NO_FD_VCAN();
  auto hand = Homing(60.0);
  hand.fault_lost_accepts = 1;
  ASSERT_NO_FATAL_FAILURE(StartFault(hand, true, "driver_reset"));
  udp_hand_driver::test_support::WarnCapture capture;
  const auto f = CallFault();
  ASSERT_TRUE(SpinUntil([&] { return hand_->faults() == 1; }, 2s));
  SpinFor(1s);
  EXPECT_EQ(capture.Count(kLinkLatched), 0);
  const auto r = Wait(f);
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=no_reply")) << r->message;
  EXPECT_TRUE(SpinUntil([&] { return capture.Count(kLinkLatched) > 0; }, 3s));
  EXPECT_TRUE(Has(Wait(Call()), "reason=commands_withheld"));
  EXPECT_EQ(hand_->faults(), 1);
  EXPECT_EQ(hand_->offs(), 0);
}

TEST_F(FaultResetNodeTest, EstopWhileHomingAnswersAndSendsNoDriverCommand) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(StartFault(Homing(1.5), true, "driver_reset"));
  const auto f = CallFault();
  ASSERT_TRUE(SpinUntil([&] { return hand_->faults() == 1; }, 2s));
  PublishEstop();
  const auto r = Wait(f);
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=aborted") || Has(r, "outcome=estop")) << r->message;
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  SpinFor(50ms);
  EXPECT_EQ(hand_->faults(), 1);
  EXPECT_EQ(hand_->offs() + hand_->ons(), 0);
}

TEST_F(FaultResetNodeTest, FailuresOfTheHandAreNamed) {
  SKIP_IF_NO_FD_VCAN();
  auto failed = Homing(0.1);
  failed.fault_result = 2;
  ASSERT_NO_FATAL_FAILURE(StartFault(failed));
  auto r = Wait(CallFault());
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=failed") && Has(r, "result=2")) << r->message;
  TearDown();

  auto lost = Homing(0.1);
  lost.fault_lost_completion = true;
  ASSERT_NO_FATAL_FAILURE(StartFault(lost));
  r = Wait(CallFault());
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=no_completion")) << r->message;
}

TEST_F(FaultResetNodeTest, BusyRefusesBothServicesAndDeactivateAnswers) {
  SKIP_IF_NO_FD_VCAN();
  ASSERT_NO_FATAL_FAILURE(StartFault(Homing(1.5)));
  const auto first = CallFault();
  ASSERT_TRUE(SpinUntil([&] { return hand_->faults() == 1; }, 2s));
  EXPECT_TRUE(Has(Wait(CallFault()), "reason=busy"));
  EXPECT_TRUE(Has(Wait(Call()), "reason=busy"));
  EXPECT_EQ(hand_->offs(), 0);
  ASSERT_EQ(node_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  const auto r = Wait(first);
  EXPECT_FALSE(r->success);
  EXPECT_TRUE(Has(r, "outcome=aborted")) << r->message;
  EXPECT_EQ(hand_->ons(), 0);
}

// ── Configuration (no bus needed) ───────────────────────────────────────────

std::uint8_t Configure(const std::vector<rclcpp::Parameter>& extra, bool* has_service = nullptr) {
  std::vector<rclcpp::Parameter> params = {rclcpp::Parameter("sil_mode", "loopmodel")};
  params.insert(params.end(), extra.begin(), extra.end());
  auto node = std::make_shared<UdpHandNode>(Options(params));
  const auto id = node->configure().id();
  if (has_service != nullptr)
    *has_service = node->get_service_names_and_types().count(kService) != 0;
  return id;
}

TEST_F(ServoResetNodeTest, BadConfigurationsAreRefused) {
  using P = rclcpp::Parameter;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::vector<P>> bad = {
      {P("servo_reset_off_wait_s", 0.5)},  // over the 0.9 s budget
      {P("servo_reset_on_retries", 9)},
      {P("servo_reset_on_retries", std::int64_t{1} << 32)},
      {P("servo_reset_on_retries", -1)},
      {P("servo_reset_off_wait_s", -0.1)},
      {P("servo_reset_off_wait_s", nan)},
      {P("servo_reset_resp_timeout_s", 0.0)},
      {P("servo_reset_resume_timeout_s", nan)},
      {P("protocol_version", "1a")},
      {P("hand_sides", std::vector<std::string>{"right", "left"})},
  };
  for (std::size_t i = 0; i < bad.size(); ++i)
    EXPECT_EQ(Configure(bad[i]), State::PRIMARY_STATE_UNCONFIGURED) << "case " << i;
}

TEST_F(ServoResetNodeTest, BadFaultResetConfigurationsAreRefused) {
  using P = rclcpp::Parameter;
  const P service("fault_reset_service", kFaultService);
  const P no_servo("servo_reset_service", "");
  EXPECT_EQ(Configure({service}), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(Configure({service, P("fault_reset_method", "driver_reset")}),
            State::PRIMARY_STATE_INACTIVE);
  const std::vector<std::vector<P>> bad = {
      {service, P("fault_reset_method", "unknown")},
      {service, P("fault_reset_complete_timeout_s", 0.5)},
      {service, P("fault_reset_complete_timeout_s", 61.0)},
      {service, P("fault_reset_complete_timeout_s", std::numeric_limits<double>::quiet_NaN())},
      {service, no_servo, P("protocol_version", "1a")},
      {service, no_servo, P("hand_sides", std::vector<std::string>{"right", "left"})},
  };
  for (std::size_t i = 0; i < bad.size(); ++i)
    EXPECT_EQ(Configure(bad[i]), State::PRIMARY_STATE_UNCONFIGURED) << "case " << i;
}

// The robot profiles name the service; under loopmodel they must still configure.
TEST_F(ServoResetNodeTest, LoopmodelConfiguresWithoutTheService) {
  bool has_service = true;
  EXPECT_EQ(Configure({}, &has_service), State::PRIMARY_STATE_INACTIVE);
  EXPECT_FALSE(has_service);
}

}  // namespace
