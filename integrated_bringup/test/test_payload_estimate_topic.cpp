// ── #135 D12: the PayloadEstimate wire surface ───────────────────────────────
// The risk is transcription from the flat POD to the message, not arithmetic
// (the estimator's tests): a swapped `wrench` half (force-first POD), an
// off-by-one `residual` bound (width chosen at configure), or dropped
// `joint_names` (the residual's device order, else paired with a pinocchio-order
// Jacobian) all give a well-formed, wrong message. Asymmetric values make a
// transposition fail.
//
// Drives SetupPayloadEstimatePublisher → PublishOwnedTopicsFromSnapshot on a
// real LifecycleNode and reads the handle's pre-filled message: the fill is what
// is under test, so no DDS round trip.

#include "integrated_bringup/logging/momentum_observer_log_pod.hpp"
#include "integrated_bringup/support/owned_topics.hpp"
#include <rtc_base/types/types.hpp>
#include <rtc_controller_interface/rt_controller_interface.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace integrated_bringup {

// Minimal stub: the publisher helpers only need `get_lifecycle_node()`.
class PayloadTopicMockController : public rtc::RTControllerInterface {
 public:
  PayloadTopicMockController() = default;

  [[nodiscard]] rtc::ControllerOutput Compute(const rtc::ControllerState&) noexcept override {
    return {};
  }

  void SetDeviceTarget(int, std::span<const double>) noexcept override {}

  [[nodiscard]] std::string_view Name() const noexcept override { return "payload_topic_mock"; }

  void SetNodeForTest(rclcpp_lifecycle::LifecycleNode::SharedPtr node) { node_ = std::move(node); }
};

namespace {

const std::vector<std::string>& ArmJointNames() {
  static const std::vector<std::string> kNames{"j1", "j2", "j3", "j4", "j5", "j6", "j7"};
  return kNames;
}

/// A row whose every field is distinct and whose wrench halves are asymmetric,
/// so a force/torque transposition or a shifted residual bound cannot pass.
MomentumObserverLogPod DistinctRow() {
  MomentumObserverLogPod pod{};
  pod.t_relative_s = 12.5;
  pod.tick = 4321;
  for (std::size_t i = 0; i < ArmJointNames().size(); ++i) {
    pod.residual[i] = 1.0 + static_cast<double>(i);  // 1..7, no repeats
  }
  pod.residual_inf_norm = 7.0;
  pod.ticks_since_seed = 91;
  pod.invalid_reason = 0;
  pod.valid = true;
  pod.payload_wrench = {1.5, 2.5, 3.5, -4.5, -5.5, -6.5};  // force > 0, torque < 0
  pod.payload_mass = 0.75;
  pod.payload_sigma_min = 0.031;
  pod.payload_lambda_sq = 0.0;
  pod.payload_fit_error = 0.048;
  pod.payload_reason = 0;
  pod.payload_valid = true;
  return pod;
}

rtc::PublishSnapshot SnapshotAt(std::int64_t stamp_ns) {
  rtc::PublishSnapshot snap{};
  snap.stamp_ns = stamp_ns;
  return snap;
}

class PayloadEstimateTopicTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    node_ =
        std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_payload_estimate_node", "", opts);
    ctrl_ = std::make_unique<PayloadTopicMockController>();
    ctrl_->SetNodeForTest(node_);
  }

  void TearDown() override {
    ResetOwnedTopics(handles_);
    ctrl_.reset();
    node_.reset();
  }

  void Setup(const std::vector<std::string>& joint_names, const std::string& payload_frame) {
    SetupPayloadEstimatePublisher(*ctrl_, handles_, "payload_estimate", joint_names, payload_frame);
  }

  void Publish(const MomentumObserverLogPod& pod) {
    PublishOwnedTopicsFromSnapshot(SnapshotAt(1'000'000'000L), handles_, /*grasp=*/nullptr,
                                   /*wbc=*/nullptr, /*tof=*/nullptr, /*payload=*/&pod);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<PayloadTopicMockController> ctrl_;
  ControllerTopicHandles handles_;
};

// ── Configure-time pre-fill ──────────────────────────────────────────────────

TEST_F(PayloadEstimateTopicTest, PrefillsJointNamesAndSizesTheResidualToMatch) {
  Setup(ArmJointNames(), "ee_link");

  ASSERT_TRUE(handles_.payload_pub);
  EXPECT_EQ(handles_.payload_msg.joint_names, ArmJointNames());
  // Consumers read the two arrays zipped.
  EXPECT_EQ(handles_.payload_msg.residual.size(), ArmJointNames().size());
  EXPECT_EQ(handles_.payload_msg.payload_frame, "ee_link");
}

TEST_F(PayloadEstimateTopicTest, TruncatesToTheChannelCeilingRatherThanNamingAbsentColumns) {
  std::vector<std::string> too_many;
  for (std::size_t i = 0; i < MomentumObserverLogPod::kMaxArmJoints + 4; ++i) {
    too_many.push_back("j" + std::to_string(i));
  }
  Setup(too_many, "ee_link");

  // The POD carries kMaxArmJoints entries; more names would promise absent values.
  EXPECT_EQ(handles_.payload_msg.joint_names.size(), MomentumObserverLogPod::kMaxArmJoints);
  EXPECT_EQ(handles_.payload_msg.residual.size(), MomentumObserverLogPod::kMaxArmJoints);
}

TEST_F(PayloadEstimateTopicTest, PayloadFrameIsEmptyWhenTheEstimatorIsNotConfigured) {
  // The residual half stays live: the publisher is gated on the observer.
  Setup(ArmJointNames(), "");

  ASSERT_TRUE(handles_.payload_pub);
  EXPECT_TRUE(handles_.payload_msg.payload_frame.empty());
  EXPECT_EQ(handles_.payload_msg.joint_names.size(), ArmJointNames().size());
}

TEST_F(PayloadEstimateTopicTest, SetupIsIdempotent) {
  Setup(ArmJointNames(), "ee_link");
  const auto* first = handles_.payload_pub.get();
  Setup(ArmJointNames(), "other_link");

  EXPECT_EQ(handles_.payload_pub.get(), first);
  EXPECT_EQ(handles_.payload_msg.payload_frame, "ee_link");  // not re-filled
}

TEST_F(PayloadEstimateTopicTest, StateFrameIdStampsTheWrenchAxisFrame) {
  Setup(ArmJointNames(), "ee_link");
  SetOwnedStateFrameId(handles_, "base_link");

  // Two different frames: header.frame_id is the axis convention
  // (LOCAL_WORLD_ALIGNED), payload_frame the point the wrench acts at.
  EXPECT_EQ(handles_.payload_msg.header.frame_id, "base_link");
  EXPECT_EQ(handles_.payload_msg.payload_frame, "ee_link");
}

// ── Publish-time transcription ───────────────────────────────────────────────

TEST_F(PayloadEstimateTopicTest, CopiesTheRowIntoTheMessage) {
  Setup(ArmJointNames(), "ee_link");
  const auto pod = DistinctRow();
  Publish(pod);

  const auto& msg = handles_.payload_msg;
  EXPECT_EQ(msg.tick, pod.tick);
  EXPECT_DOUBLE_EQ(msg.t_relative_s, pod.t_relative_s);

  ASSERT_EQ(msg.residual.size(), ArmJointNames().size());
  for (std::size_t i = 0; i < msg.residual.size(); ++i) {
    EXPECT_DOUBLE_EQ(msg.residual[i], pod.residual[i]) << "column " << i;
  }
  EXPECT_DOUBLE_EQ(msg.residual_inf_norm, pod.residual_inf_norm);
  EXPECT_EQ(msg.ticks_since_seed, pod.ticks_since_seed);
  EXPECT_EQ(msg.residual_reason, pod.invalid_reason);
  EXPECT_TRUE(msg.residual_valid);

  EXPECT_DOUBLE_EQ(msg.mass, pod.payload_mass);
  EXPECT_DOUBLE_EQ(msg.sigma_min, pod.payload_sigma_min);
  EXPECT_DOUBLE_EQ(msg.lambda_sq, pod.payload_lambda_sq);
  EXPECT_DOUBLE_EQ(msg.fit_error, pod.payload_fit_error);
  EXPECT_EQ(msg.payload_reason, pod.payload_reason);
  EXPECT_TRUE(msg.payload_valid);
}

TEST_F(PayloadEstimateTopicTest, WrenchKeepsForceBeforeTorque) {
  Setup(ArmJointNames(), "ee_link");
  const auto pod = DistinctRow();
  Publish(pod);

  // A swapped half would derive a mass from a torque; the fixture signs the
  // halves oppositely.
  const auto& w = handles_.payload_msg.wrench;
  EXPECT_DOUBLE_EQ(w.force.x, pod.payload_wrench[0]);
  EXPECT_DOUBLE_EQ(w.force.y, pod.payload_wrench[1]);
  EXPECT_DOUBLE_EQ(w.force.z, pod.payload_wrench[2]);
  EXPECT_DOUBLE_EQ(w.torque.x, pod.payload_wrench[3]);
  EXPECT_DOUBLE_EQ(w.torque.y, pod.payload_wrench[4]);
  EXPECT_DOUBLE_EQ(w.torque.z, pod.payload_wrench[5]);
}

TEST_F(PayloadEstimateTopicTest, HeldTickIsPublishedCarryingTheFrozenResidual) {
  Setup(ArmJointNames(), "ee_link");
  auto pod = DistinctRow();
  pod.valid = false;
  pod.invalid_reason = 2;  // MomentumInvalidReason::kHeld — E-STOP included
  pod.payload_valid = false;
  pod.payload_reason = 2;  // PayloadInvalidReason::kHeld
  Publish(pod);

  // A held tick must not be a gap on the wire: reason + frozen residual tells
  // "observer stopped" from "publisher late"; zeros would claim nothing pushes.
  const auto& msg = handles_.payload_msg;
  EXPECT_FALSE(msg.residual_valid);
  EXPECT_EQ(msg.residual_reason, 2);
  EXPECT_FALSE(msg.payload_valid);
  EXPECT_EQ(msg.payload_reason, 2);
  ASSERT_EQ(msg.residual.size(), ArmJointNames().size());
  EXPECT_DOUBLE_EQ(msg.residual[0], pod.residual[0]);
  EXPECT_DOUBLE_EQ(msg.residual_inf_norm, pod.residual_inf_norm);
}

TEST_F(PayloadEstimateTopicTest, NoPublisherLeavesTheMessageUntouched) {
  // Setup deliberately not called — a controller whose observer is disabled.
  const auto pod = DistinctRow();
  Publish(pod);

  EXPECT_FALSE(handles_.payload_pub);
  EXPECT_TRUE(handles_.payload_msg.joint_names.empty());
  EXPECT_TRUE(handles_.payload_msg.residual.empty());
  EXPECT_EQ(handles_.payload_msg.tick, 0U);
}

TEST_F(PayloadEstimateTopicTest, ResetReleasesThePublisher) {
  Setup(ArmJointNames(), "ee_link");
  ASSERT_TRUE(handles_.payload_pub);

  ResetOwnedTopics(handles_);

  // on_configure must be able to rebuild the channel.
  EXPECT_FALSE(handles_.payload_pub);
}

}  // namespace
}  // namespace integrated_bringup
