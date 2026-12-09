// Tier 2 — RT-loop pipeline tests for RtControllerNode (rt_loop.cpp).
//
// Drives the real lifecycle with the pipeline fixtures (controller with an
// "arm" group + backend stub providing joint/motor/sensor/inference lanes) so
// ControlLoop's per-capability copy blocks, the publish-snapshot fill, and the
// inline WriteCommand hand-off run on a live RT tick. Also covers the
// boundary/abort branches the issue-#149 scope calls out:
//   - init-timeout FATAL → E-STOP ("init_timeout")
//   - sim-sync mode: CV proceed path + timeout abort → E-STOP ("sim_sync_timeout")
//   - consecutive-overrun → E-STOP ("consecutive_overrun")
//
// The abort tests call rclcpp::shutdown() from inside the node (by design), so
// every test re-inits rclcpp in SetUp and the shutdown-triggering tests run
// LAST (gtest executes in declaration order within a TU).

#include "rt_cm_pipeline_fixtures.hpp"
#include "rt_cm_test_access.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace rtc {
namespace {

using CallbackReturn = RtControllerNode::CallbackReturn;
using namespace std::chrono_literals;

RTC_REGISTER_CONTROLLER(rtc_cm_cfg_test, "", "rtc_controller_manager",
                        std::make_unique<PipelineTestController>())
RTC_REGISTER_DEVICE_BACKEND(cm_pipe_backend, std::make_unique<PipelineStubBackend>())

// A channel count comfortably past every fixed array capacity in the tick path.
constexpr int kOverCapacityChannels = 999;

rclcpp_lifecycle::State StateUnconfigured() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                 "unconfigured");
}

rclcpp_lifecycle::State StateInactive() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

rclcpp_lifecycle::State StateActive() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
}

// Poll until `pred` holds or `budget` elapses. The abort branches are driven
// by wall-clock deadlines inside the RT thread, so tests wait generously and
// assert the outcome, never the latency.
template <typename Pred>
bool WaitFor(Pred pred, std::chrono::milliseconds budget) {
  const auto deadline = std::chrono::steady_clock::now() + budget;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}

class RtLoopPipelineTest : public ::testing::Test {
 protected:
  // Abort tests shut the context down; re-init per test.
  void SetUp() override {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    PipelineTestController::ResetCaptured();
    PipelineStubBackend::ResetCaptured();
  }

  static std::shared_ptr<RtControllerNode> MakeNode(double control_rate) {
    auto node = std::make_shared<RtControllerNode>("test_rt_loop_pipeline_node");
    node->declare_parameter("enable_logging", false);
    node->declare_parameter("enable_timing_log", false);
    node->declare_parameter("control_rate", control_rate);
    node->declare_parameter("config_variant", std::string("test_fixtures"));
    node->declare_parameter("initial_controller", std::string("rtc_cm_cfg_test"));
    // Full arm device: backend binding + sensor layout with an inference lane
    // so the kMotorState/kSensorData/kInference copy blocks all run.
    node->declare_parameter("devices.arm.joint_state_names", std::vector<std::string>{"j1", "j2"});
    node->declare_parameter("devices.arm.backend.type", std::string("cm_pipe_backend"));
    node->declare_parameter("devices.arm.backend.state_topic", std::string("/arm/state"));
    node->declare_parameter("devices.arm.backend.command_topic", std::string("/arm/cmd"));
    node->declare_parameter("devices.arm.backend.motor_topic", std::string("/arm/motor"));
    node->declare_parameter("devices.arm.backend.sensor_topic", std::string("/arm/sensor"));
    node->declare_parameter("devices.arm.sensor_layout.primary_count_per_group", 1);
    node->declare_parameter("devices.arm.sensor_layout.secondary_count_per_group", 1);
    node->declare_parameter("devices.arm.sensor_layout.inference_values_per_group", 1);
    // Device group entry so the startup readiness gate is armed.
    node->declare_parameter("device_timeout_names", std::vector<std::string>{"arm"});
    node->declare_parameter("device_timeout_values", std::vector<double>{60000.0});
    return node;
  }

  static PipelineStubBackend* Backend(RtControllerNode& node) {
    return dynamic_cast<PipelineStubBackend*>(ControllerLifecycleTestAccess::GetBackend(node, 0));
  }
};

// ── Happy path: full tick pipeline over a live device group ──────────────────

TEST_F(RtLoopPipelineTest, TickCopiesStateAndWritesCommandInline) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  // Release the init gate — the watchdog entry keeps ticks idle until the
  // backend reports its first state.
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  // Phase 2 → Phase 3 → WriteCommand: the controller's fixed command vector
  // arrives at the backend verbatim, alongside the state read in Phase 1.
  EXPECT_EQ(2, backend->LastNumChannels());
  EXPECT_DOUBLE_EQ(PipelineTestController::kCmd0, backend->LastCommands()[0]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kCmd1, backend->LastCommands()[1]);
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos0, backend->LastActualPositions()[0]);
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos1, backend->LastActualPositions()[1]);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// A controller that has to be observed before it commands cannot be the one
// the manager starts on: nothing would hold the robot while it gets ready.
TEST_F(RtLoopPipelineTest, AnInitialControllerThatAsksForStandbyObservationIsRefused) {
  PipelineTestController::wants_standby.store(true);
  auto node = MakeNode(/*control_rate=*/250.0);
  EXPECT_EQ(CallbackReturn::FAILURE, node->on_configure(StateUnconfigured()));
  // The same node configures once the controller no longer asks: the refusal
  // left nothing behind.
  PipelineTestController::wants_standby.store(false);
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── The tick's phase split leaves a post-publish tail (issue #222) ───────────
//
// cm_timing_log.csv used to report a tick that stalled ANYWHERE after Compute()
// as time spent publishing, because t_publish_us ran to the end of the tick and
// the three phases summed to t_total_us by construction. That is how a traced
// 3.4 ms CM tick whose actuator publish took 28 us got filed under "publish".
// ControlLoop now ends the publish phase at the SPSC/eventfd hand-off, so the
// leftover is the tail — and this asserts on what a live tick actually pushed,
// not on the stamping call, because deleting that one line is exactly the
// regression and it leaves every other test in this file green.
TEST_F(RtLoopPipelineTest, TickTimingLeavesAPostPublishResidual) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 2; }, 2000ms));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));

  const auto samples = ControllerLifecycleTestAccess::DrainTimingSamples(*node);
  ASSERT_FALSE(samples.empty());

  int with_residual = 0;
  for (const auto& s : samples) {
    const double summed = s.payload.t_state_us + s.payload.t_compute_us + s.payload.t_publish_us;
    // Idle ticks (readiness gate, pre-first-state) stamp nothing and keep the
    // legacy identity, so the floor is the assertion that holds for every row.
    EXPECT_GE(s.payload.t_total_us, summed - 1e-3);
    if (s.payload.t_total_us > summed + 1e-3)
      ++with_residual;
  }
  EXPECT_GT(with_residual, 0)
      << "no tick left a post-publish residual — t_publish_us still runs to the "
         "end of the tick, so a stall after WriteCommand reads as publish time";

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Per-slot freshness survives the cache→state copy (issue #284) ────────────
//
// hole_mask is produced by the backends and consumed by IsDeviceReadable in
// the controllers, but DeviceStateCache and DeviceState are two SEPARATE PODs
// joined by a field-by-field copy in ControlLoop. That copy is the one place
// the field can go missing without breaking a build or any ingress test — the
// controllers would simply read a permanent 0, which this field's polarity
// spells "no holes", handing back the exact gap #284 closed. Every other test
// of this field lives on one side of that seam or the other; this one spans it.
//
// The injected value holes slot 0 (inside the reported width) AND slot 63
// (past it) on purpose. The low bit is what the gate reads. The high bit pins
// that the mask is copied WHOLE rather than clipped to num_channels — the
// clipped variant looks more careful and is wrong, because the slots past the
// width are where the persistent cache's stale values actually sit.
TEST_F(RtLoopPipelineTest, PerSlotFreshnessReachesTheControllerUnclipped) {
  constexpr uint64_t kHoles = (1ULL << 0) | (1ULL << 63);
  PipelineStubBackend::state_hole_mask.store(kHoles, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  // A completed write means a full tick ran, so Compute() has observed this
  // tick's ControllerState — the loop reads state before it dispatches.
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(kHoles, PipelineTestController::observed_hole_mask.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The same seam for the velocity and effort lanes (#446).
//
// A SEPARATE TEST RATHER THAN THREE MASKS IN THE ONE ABOVE, and the reason is
// what this seam fails like: dropping a field from RtControllerNode's copy
// compiles and keeps every ingress test green, so the only thing that catches
// it is an assertion on THAT field. Three DISTINCT patterns are used for the
// same reason — a copy that assigns the position mask to all three would pass
// a test that gave them equal values, and that is a plausible way to get this
// wrong once the fields are adjacent lines.
TEST_F(RtLoopPipelineTest, PerLaneFreshnessReachesTheControllerUnclipped) {
  constexpr uint64_t kPosHoles = (1ULL << 0) | (1ULL << 63);
  constexpr uint64_t kVelHoles = (1ULL << 1) | (1ULL << 5);
  constexpr uint64_t kEffHoles = ~static_cast<uint64_t>(0);  // lane absent entirely
  PipelineStubBackend::state_hole_mask.store(kPosHoles, std::memory_order_relaxed);
  PipelineStubBackend::state_velocity_hole_mask.store(kVelHoles, std::memory_order_relaxed);
  PipelineStubBackend::state_effort_hole_mask.store(kEffHoles, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(kPosHoles, PipelineTestController::observed_hole_mask.load(std::memory_order_relaxed));
  EXPECT_EQ(kVelHoles,
            PipelineTestController::observed_velocity_hole_mask.load(std::memory_order_relaxed));
  EXPECT_EQ(kEffHoles,
            PipelineTestController::observed_effort_hole_mask.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The same seam for the fingertip lane's receipt time and sample counter.
//
// A THIRD test rather than more assertions in the two above, because this pair
// fails differently from the masks. A mask dropped from ControlLoop's copy
// reads as "no holes" — permissive, and the gate silently opens. These two
// read as "never received", which is the fail-CLOSED direction: the consumer
// withholds the lane forever and the symptom is a catching controller stuck
// reporting a stale fingertip, with nothing in any build or ingress test to
// say why. Both failures are invisible without an assertion on this exact
// field at this exact end, and they are not the same bug.
//
// GROUP 1 is read on both sides on purpose. The copy is bounded by the group
// count, so a version that fills only element 0 — or that copies one scalar
// where an array was meant — would pass an assertion on group 0 and lose every
// other finger, which on a four-finger hand is the defect that matters.
TEST_F(RtLoopPipelineTest, SensorLaneReceiptReachesTheControllerPerGroup) {
  constexpr int64_t kRecvNs = 1'234'567'890LL;
  constexpr uint64_t kSeq = 99U;
  PipelineStubBackend::sensor_recv_steady_ns_g1.store(kRecvNs, std::memory_order_relaxed);
  PipelineStubBackend::sensor_sequence_g1.store(kSeq, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(kRecvNs,
            PipelineTestController::observed_inference_recv_ns_g1.load(std::memory_order_relaxed));
  EXPECT_EQ(kSeq,
            PipelineTestController::observed_inference_sequence_g1.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The same seam for the floating-base lane.
//
// A FOURTH seam test, for the same reason the third was not folded into the
// first two: this lane has its own copy block, gated on its own capability
// bit, and a field dropped from it reads here as 0 / false — the pose as the
// origin with a zero (not identity) quaternion, the stamp as "never received".
// Every field is asserted, bit-exact (EXPECT_EQ on the doubles, not NEAR):
// the seam is a copy, and a copy that changes a bit is a different defect from
// one that drops a field, but both are defects.
//
// The IMU arrays are NOT asserted here: they are their own lane, under their
// own capability, and ImuLaneReachesTheControllerBitExact below pins them.
TEST_F(RtLoopPipelineTest, FloatingBaseLaneReachesTheControllerBitExact) {
  constexpr int64_t kRecvNs = 2'345'678'901LL;
  constexpr uint64_t kSeq = 7U;
  PipelineStubBackend::has_floating_base.store(true, std::memory_order_relaxed);
  PipelineStubBackend::base_recv_steady_ns.store(kRecvNs, std::memory_order_relaxed);
  PipelineStubBackend::base_sequence.store(kSeq, std::memory_order_relaxed);
  PipelineStubBackend::base_valid.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  for (std::size_t i = 0; i < PipelineStubBackend::kBasePose.size(); ++i) {
    EXPECT_EQ(PipelineStubBackend::kBasePose[i],
              PipelineTestController::observed_base_pose[i].load(std::memory_order_relaxed))
        << "base_pose[" << i << "]";
  }
  for (std::size_t i = 0; i < PipelineStubBackend::kBaseTwist.size(); ++i) {
    EXPECT_EQ(PipelineStubBackend::kBaseTwist[i],
              PipelineTestController::observed_base_twist[i].load(std::memory_order_relaxed))
        << "base_twist[" << i << "]";
  }
  EXPECT_EQ(kRecvNs, PipelineTestController::observed_base_recv_ns.load(std::memory_order_relaxed));
  EXPECT_EQ(kSeq, PipelineTestController::observed_base_sequence.load(std::memory_order_relaxed));
  EXPECT_TRUE(PipelineTestController::observed_base_valid.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The same seam for the IMU lane — a FIFTH seam test, for the base lane's
// reason: its own copy block under its own capability bit.
//
// Site 1's values with site 0's left zero by the stub, and num_imu_sites = 2,
// so the bounded copy is pinned at BOTH ends: a copy of one site passes site 0
// and fails on site 1; a count clipped to 1 fails on num_imu_sites. The
// per-site stamp, counter and flag differ per site — and site 0's flag is the
// one that is DOWN — so a copy that crosses sites, or one that copies a single
// lane-wide value, fails on whichever site it got wrong.
TEST_F(RtLoopPipelineTest, ImuLaneReachesTheControllerBitExact) {
  constexpr std::array<int64_t, kMaxImuSites> kRecvNs{1'111'111'111LL, 2'222'222'222LL};
  constexpr std::array<uint64_t, kMaxImuSites> kSeq{3U, 7U};
  constexpr std::array<bool, kMaxImuSites> kValid{false, true};
  PipelineStubBackend::has_imu_state.store(true, std::memory_order_relaxed);
  for (std::size_t s = 0; s < kRecvNs.size(); ++s) {
    PipelineStubBackend::imu_recv_steady_ns[s].store(kRecvNs[s], std::memory_order_relaxed);
    PipelineStubBackend::imu_sequence[s].store(kSeq[s], std::memory_order_relaxed);
    PipelineStubBackend::imu_valid[s].store(kValid[s], std::memory_order_relaxed);
  }

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  for (std::size_t i = 0; i < PipelineStubBackend::kImuSite1.size(); ++i) {
    EXPECT_EQ(PipelineStubBackend::kImuSite1[i],
              PipelineTestController::observed_imu_site1[i].load(std::memory_order_relaxed))
        << "imu[1][" << i << "]";
    EXPECT_EQ(0.0, PipelineTestController::observed_imu_site0[i].load(std::memory_order_relaxed))
        << "imu[0][" << i << "]";
  }
  EXPECT_EQ(2, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  for (std::size_t s = 0; s < kRecvNs.size(); ++s) {
    EXPECT_EQ(kRecvNs[s],
              PipelineTestController::observed_imu_recv_ns[s].load(std::memory_order_relaxed))
        << "imu_recv_steady_ns[" << s << "]";
    EXPECT_EQ(kSeq[s],
              PipelineTestController::observed_imu_sequence[s].load(std::memory_order_relaxed))
        << "imu_sequence[" << s << "]";
    EXPECT_EQ(kValid[s],
              PipelineTestController::observed_imu_valid[s].load(std::memory_order_relaxed))
        << "imu_valid[" << s << "]";
  }

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The producer orientation crosses the same seam — a separate test rather
// than more assertions in the one above, because that test's flags put site 0
// DOWN, and an orientation flag up on a site whose raw flag is down breaks the
// lane's contract (orientation_valid implies imu_valid).
//
// Both raw flags are up and the orientation flags differ — site 0 up, site 1
// down — so each wrong copy fails on a different site: a dropped copy reads
// false on site 0, a copy of `imu_valid` into the orientation flag reads true
// on site 1, and a copy that crosses sites fails on the quaternions, which
// the stub makes distinct per site and NOT unit-norm (a seam that
// renormalised fails bit-exactness).
TEST_F(RtLoopPipelineTest, ImuOrientationReachesTheControllerBitExact) {
  constexpr std::array<bool, kMaxImuSites> kImuValid{true, true};
  constexpr std::array<bool, kMaxImuSites> kOrientationValid{true, false};
  PipelineStubBackend::has_imu_state.store(true, std::memory_order_relaxed);
  for (std::size_t s = 0; s < kImuValid.size(); ++s) {
    PipelineStubBackend::imu_valid[s].store(kImuValid[s], std::memory_order_relaxed);
    PipelineStubBackend::imu_orientation_valid[s].store(kOrientationValid[s],
                                                        std::memory_order_relaxed);
  }

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(2, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  for (std::size_t s = 0; s < kImuValid.size(); ++s) {
    for (std::size_t i = 0; i < PipelineStubBackend::kImuOrientation[s].size(); ++i) {
      EXPECT_EQ(
          PipelineStubBackend::kImuOrientation[s][i],
          PipelineTestController::observed_imu_orientation[s][i].load(std::memory_order_relaxed))
          << "imu_orientation[" << s << "][" << i << "]";
    }
    EXPECT_EQ(kOrientationValid[s], PipelineTestController::observed_imu_orientation_valid[s].load(
                                        std::memory_order_relaxed))
        << "imu_orientation_valid[" << s << "]";
    EXPECT_EQ(kImuValid[s],
              PipelineTestController::observed_imu_valid[s].load(std::memory_order_relaxed))
        << "imu_valid[" << s << "]";
  }

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// An out-of-contract site count is bounded before the IMU copy, the way the
// joint channel count is (issue #196 §4): a backend reporting more sites than
// the lane has arrays must neither index past them nor hand the controller a
// count it cannot index by.
TEST_F(RtLoopPipelineTest, ImuSiteCountIsBoundedBeforeTheCopy) {
  PipelineStubBackend::has_imu_state.store(true, std::memory_order_relaxed);
  PipelineStubBackend::imu_num_sites.store(5, std::memory_order_relaxed);
  PipelineStubBackend::imu_sequence[1].store(9U, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(kMaxImuSites,
            PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  EXPECT_EQ(PipelineStubBackend::kImuSite1[3],
            PipelineTestController::observed_imu_site1[3].load(std::memory_order_relaxed));
  EXPECT_EQ(9U, PipelineTestController::observed_imu_sequence[1].load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The orientation arrays are bounded by the same site count as the raw ones:
// a backend reporting one site gets site 0's orientation through and site 1's
// stays at the zero / false default even though the stub filled it and set
// its flag — a copy that ignored the count would hand the controller an
// orientation for a site it was told does not exist.
TEST_F(RtLoopPipelineTest, ImuOrientationCopyIsBoundedBySiteCount) {
  PipelineStubBackend::has_imu_state.store(true, std::memory_order_relaxed);
  PipelineStubBackend::imu_num_sites.store(1, std::memory_order_relaxed);
  for (std::size_t s = 0; s < static_cast<std::size_t>(kMaxImuSites); ++s) {
    PipelineStubBackend::imu_valid[s].store(true, std::memory_order_relaxed);
    PipelineStubBackend::imu_orientation_valid[s].store(true, std::memory_order_relaxed);
  }

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(1, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  EXPECT_EQ(PipelineStubBackend::kImuOrientation[0][3],
            PipelineTestController::observed_imu_orientation[0][3].load(std::memory_order_relaxed));
  EXPECT_TRUE(
      PipelineTestController::observed_imu_orientation_valid[0].load(std::memory_order_relaxed));
  for (std::size_t i = 0; i < static_cast<std::size_t>(kImuOrientationDim); ++i) {
    EXPECT_EQ(
        0.0, PipelineTestController::observed_imu_orientation[1][i].load(std::memory_order_relaxed))
        << "imu_orientation[1][" << i << "] crossed past the site count";
  }
  EXPECT_FALSE(
      PipelineTestController::observed_imu_orientation_valid[1].load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The joint lane's receipt stamp and counter cross the seam bit-exact. They
// are copied unconditionally, like the joint values they describe, so the
// stub claims no optional lane here.
TEST_F(RtLoopPipelineTest, JointLaneReceiptReachesTheController) {
  constexpr int64_t kRecvNs = 3'456'789'012LL;
  constexpr uint64_t kSeq = 11U;
  PipelineStubBackend::joint_recv_steady_ns.store(kRecvNs, std::memory_order_relaxed);
  PipelineStubBackend::joint_sequence.store(kSeq, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(kRecvNs,
            PipelineTestController::observed_joint_recv_ns.load(std::memory_order_relaxed));
  EXPECT_EQ(kSeq, PipelineTestController::observed_joint_sequence.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The two lanes are independent claims. A backend with an IMU and no base
// source gets the IMU through and the base lane stays at "never received"
// with its identity pose; ReadBaseState is not even called.
TEST_F(RtLoopPipelineTest, ImuOnlyClaimLeavesTheBaseLaneNeverReceived) {
  PipelineStubBackend::has_imu_state.store(true, std::memory_order_relaxed);
  PipelineStubBackend::has_floating_base.store(false, std::memory_order_relaxed);
  PipelineStubBackend::imu_recv_steady_ns[1].store(4'000, std::memory_order_relaxed);
  PipelineStubBackend::imu_sequence[1].store(5U, std::memory_order_relaxed);
  PipelineStubBackend::imu_valid[1].store(true, std::memory_order_relaxed);
  PipelineStubBackend::base_recv_steady_ns.store(1, std::memory_order_relaxed);
  PipelineStubBackend::base_sequence.store(1, std::memory_order_relaxed);
  PipelineStubBackend::base_valid.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_EQ(2, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  EXPECT_EQ(PipelineStubBackend::kImuSite1[0],
            PipelineTestController::observed_imu_site1[0].load(std::memory_order_relaxed));
  EXPECT_EQ(4'000, PipelineTestController::observed_imu_recv_ns[1].load(std::memory_order_relaxed));
  EXPECT_EQ(5U, PipelineTestController::observed_imu_sequence[1].load(std::memory_order_relaxed));
  EXPECT_TRUE(PipelineTestController::observed_imu_valid[1].load(std::memory_order_relaxed));

  EXPECT_FALSE(PipelineTestController::observed_base_valid.load(std::memory_order_relaxed));
  EXPECT_EQ(0U, PipelineTestController::observed_base_sequence.load(std::memory_order_relaxed));
  EXPECT_EQ(0, PipelineTestController::observed_base_recv_ns.load(std::memory_order_relaxed));
  EXPECT_EQ(1.0, PipelineTestController::observed_base_pose[6].load(std::memory_order_relaxed));
  EXPECT_EQ(0.0, PipelineTestController::observed_base_twist[0].load(std::memory_order_relaxed));
  EXPECT_EQ(0, PipelineStubBackend::read_base_calls.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The reverse: a base-only backend gets the base through and the IMU lane
// stays at "never received". The stub's ReadBaseState writes the IMU arrays
// the way a producer from before the lane split did, so this is what pins
// that the base copy no longer carries them — and ReadImuState is not called.
TEST_F(RtLoopPipelineTest, BaseOnlyClaimLeavesTheImuLaneNeverReceived) {
  PipelineStubBackend::has_floating_base.store(true, std::memory_order_relaxed);
  PipelineStubBackend::has_imu_state.store(false, std::memory_order_relaxed);
  PipelineStubBackend::base_recv_steady_ns.store(6'000, std::memory_order_relaxed);
  PipelineStubBackend::base_sequence.store(2U, std::memory_order_relaxed);
  PipelineStubBackend::base_valid.store(true, std::memory_order_relaxed);
  PipelineStubBackend::imu_recv_steady_ns[1].store(1, std::memory_order_relaxed);
  PipelineStubBackend::imu_sequence[1].store(1U, std::memory_order_relaxed);
  PipelineStubBackend::imu_valid[1].store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_TRUE(PipelineTestController::observed_base_valid.load(std::memory_order_relaxed));
  EXPECT_EQ(2U, PipelineTestController::observed_base_sequence.load(std::memory_order_relaxed));
  EXPECT_EQ(6'000, PipelineTestController::observed_base_recv_ns.load(std::memory_order_relaxed));
  EXPECT_EQ(PipelineStubBackend::kBasePose[0],
            PipelineTestController::observed_base_pose[0].load(std::memory_order_relaxed));

  EXPECT_EQ(0, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  for (std::size_t i = 0; i < PipelineStubBackend::kImuSite1.size(); ++i) {
    EXPECT_EQ(0.0, PipelineTestController::observed_imu_site1[i].load(std::memory_order_relaxed))
        << "imu[1][" << i << "] crossed under the base capability";
  }
  for (std::size_t s = 0; s < static_cast<std::size_t>(kMaxImuSites); ++s) {
    EXPECT_EQ(0, PipelineTestController::observed_imu_recv_ns[s].load(std::memory_order_relaxed));
    EXPECT_EQ(0U, PipelineTestController::observed_imu_sequence[s].load(std::memory_order_relaxed));
    EXPECT_FALSE(PipelineTestController::observed_imu_valid[s].load(std::memory_order_relaxed));
    for (std::size_t i = 0; i < static_cast<std::size_t>(kImuOrientationDim); ++i) {
      EXPECT_EQ(0.0, PipelineTestController::observed_imu_orientation[s][i].load(
                         std::memory_order_relaxed))
          << "imu_orientation[" << s << "][" << i << "] crossed under the base capability";
    }
    EXPECT_FALSE(
        PipelineTestController::observed_imu_orientation_valid[s].load(std::memory_order_relaxed));
  }
  EXPECT_EQ(0, PipelineStubBackend::read_imu_calls.load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The capability gate on that lane. CM derives kFloatingBase from
// HasFloatingBase() at configure and must neither call ReadBaseState nor copy
// the block without it — otherwise a fixed-base backend's zero-initialised
// cache would still be "copied" and the gate would be decoration. The stub's
// knobs are set as if a sample had landed; only the capability is withheld.
//
// The two gates get SEPARATE assertions. The copy gate is pinned by the
// controller-side observers (an un-gated copy of an un-read cache is still all
// zeros, so those alone cannot see the read gate); the read gate is pinned by
// the stub's call counter. The pose observer reads q_w and expects the
// IDENTITY default, 1.0 — the lane's one non-zero default, and the value a
// consumer that ignores `base_valid` would hand pinocchio.
TEST_F(RtLoopPipelineTest, FloatingBaseLaneIsWithheldWithoutTheCapability) {
  PipelineStubBackend::has_floating_base.store(false, std::memory_order_relaxed);
  PipelineStubBackend::base_recv_steady_ns.store(1, std::memory_order_relaxed);
  PipelineStubBackend::base_sequence.store(1, std::memory_order_relaxed);
  PipelineStubBackend::base_valid.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  EXPECT_FALSE(PipelineTestController::observed_base_valid.load(std::memory_order_relaxed));
  EXPECT_EQ(0U, PipelineTestController::observed_base_sequence.load(std::memory_order_relaxed));
  EXPECT_EQ(0, PipelineTestController::observed_base_recv_ns.load(std::memory_order_relaxed));
  EXPECT_EQ(0, PipelineTestController::observed_num_imu_sites.load(std::memory_order_relaxed));
  EXPECT_EQ(1.0, PipelineTestController::observed_base_pose[6].load(std::memory_order_relaxed));
  EXPECT_EQ(0, PipelineStubBackend::read_base_calls.load(std::memory_order_relaxed));
  // The IMU orientation's default is the opposite of the base pose's: all
  // zeros, q_w included, with its flag down (types.hpp says why).
  EXPECT_EQ(0.0,
            PipelineTestController::observed_imu_orientation[0][3].load(std::memory_order_relaxed));
  EXPECT_FALSE(
      PipelineTestController::observed_imu_orientation_valid[0].load(std::memory_order_relaxed));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Out-of-contract channel counts are bounded before any copy (issue #196) ──
//
// ControllerOutput::num_channels and DeviceStateCache::num_channels are filled
// by out-of-tree implementations. Before the fix both were cast straight to
// size_t and handed to copy_n, so a negative count wrapped to a huge length and
// an over-capacity count walked past the fixed array — an out-of-bounds copy on
// the RT thread.
//
// Two layers now cover that, and the split matters for reading these tests:
//
//   - BoundedCount (this issue's memory-safety hotfix) still clamps every
//     count used as a copy length. It is unconditional and remains the
//     guarantee that no length can ever run off an array.
//   - ValidateControllerOutput (Phase 4) sits in front of it and *rejects* an
//     output whose counts are out of contract, so it never reaches the wire
//     at all.
//
// The two output-side cases below therefore assert the reject contract, not
// the clamp: an out-of-contract count means the tick is held, not truncated
// and forwarded. That is a deliberate contract change — forwarding a
// silently-shortened command vector to an actuator was never safe, it was
// only memory-safe. The state-side case keeps asserting the clamp, because a
// faulty *backend* count is not grounds for rejecting the controller.

TEST_F(RtLoopPipelineTest, OverlargeOutputChannelCountIsRejectedAndHeld) {
  PipelineTestController::output_num_channels.store(kOverCapacityChannels,
                                                    std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  // The count on the wire comes from the device state, not from the rejected
  // output — and the controller's commands never arrive.
  EXPECT_EQ(2, backend->LastNumChannels());
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos0, backend->LastCommands()[0]);
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos1, backend->LastCommands()[1]);
  EXPECT_GT(ControllerLifecycleTestAccess::GetRejectedOutputCount(*node), 0U);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(RtLoopPipelineTest, NegativeOutputChannelCountIsRejectedAndHeld) {
  PipelineTestController::output_num_channels.store(-1, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  // Previously this asserted a zero-length command reached the backend. A
  // zero-length write is a well-formed message that commands nothing, which
  // some backends read as "hold" and others as "no update" — the hold makes
  // the intent explicit instead of leaving it to the backend.
  EXPECT_EQ(2, backend->LastNumChannels());
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos0, backend->LastCommands()[0]);
  EXPECT_GT(ControllerLifecycleTestAccess::GetRejectedOutputCount(*node), 0U);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(RtLoopPipelineTest, OverlargeBackendStateChannelCountIsClampedToCapacity) {
  PipelineStubBackend::state_num_channels.store(kOverCapacityChannels, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  // Bounded on the read path, so the state count mirrored into the snapshot
  // (and the DeviceState the controller sees) never exceeds capacity.
  EXPECT_EQ(kMaxDeviceChannels, backend->LastActualNumChannels());
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos0, backend->LastActualPositions()[0]);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Invalid ControllerOutput → hold + reject counter + E-STOP (issue #196) ───
//
// Nothing an in-tree controller emits reaches the validator's reject branches
// (the pre-audit for this phase found zero call sites that set valid=false or
// disagree with state.num_devices), so every case below is driven by the
// fixture's fault-injection knobs. Without them these tests would be green
// against an empty implementation.
//
// The hold value is what makes the assertions load-bearing: the stub backend
// reports positions kPos0/kPos1 (0.11/0.22) while the controller commands
// kCmd0/kCmd1 (1.5/-2.5). The two never coincide, so "hold was written"
// cannot be satisfied by the un-validated output slipping through.

using OutputFault = PipelineTestController::OutputFault;

// Brings a node up to the first backend write with `fault` active on every
// tick, and returns it with the backend already holding an observation.
class OutputValidationTest : public RtLoopPipelineTest {
 protected:
  static_assert(PipelineStubBackend::kPos0 != PipelineTestController::kCmd0,
                "hold and normal command must differ or the assertions prove nothing");
  static_assert(PipelineStubBackend::kPos1 != PipelineTestController::kCmd1,
                "hold and normal command must differ or the assertions prove nothing");
};

void ExpectHeldAtMeasuredPosition(PipelineStubBackend* backend) {
  // Channel count comes from the device state, not the rejected output.
  EXPECT_EQ(2, backend->LastNumChannels());
  // kPosition hold → servo to the measured position.
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos0, backend->LastCommands()[0]);
  EXPECT_DOUBLE_EQ(PipelineStubBackend::kPos1, backend->LastCommands()[1]);
  // Explicitly: the controller's own command never reached the wire.
  EXPECT_NE(PipelineTestController::kCmd0, backend->LastCommands()[0]);
  EXPECT_NE(PipelineTestController::kCmd1, backend->LastCommands()[1]);
}

class OutputFaultParamTest : public OutputValidationTest,
                             public ::testing::WithParamInterface<OutputFault> {};

TEST_P(OutputFaultParamTest, RejectedOutputIsReplacedByHoldAtTheBackend) {
  PipelineTestController::output_fault.store(GetParam(), std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  ExpectHeldAtMeasuredPosition(backend);
  EXPECT_GT(ControllerLifecycleTestAccess::GetRejectedOutputCount(*node), 0U);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

INSTANTIATE_TEST_SUITE_P(AllRejectShapes, OutputFaultParamTest,
                         ::testing::Values(OutputFault::kInvalidFlag, OutputFault::kDeviceCount,
                                           OutputFault::kChannelCount,
                                           OutputFault::kNonFiniteCommand,
                                           OutputFault::kInvalidPdGain),
                         [](const ::testing::TestParamInfo<OutputFault>& param_info) {
                           switch (param_info.param) {
                             case OutputFault::kInvalidFlag:
                               return "InvalidFlag";
                             case OutputFault::kDeviceCount:
                               return "DeviceCountMismatch";
                             case OutputFault::kChannelCount:
                               return "ChannelCountPastDeviceReport";
                             case OutputFault::kNonFiniteCommand:
                               return "NonFiniteCommand";
                             case OutputFault::kInvalidPdGain:
                               return "InvalidPdGain";
                             case OutputFault::kNone:
                               return "None";
                           }
                           return "Unknown";
                         });

TEST_F(OutputValidationTest, ValidOutputIsForwardedUnchangedAfterAFaultClears) {
  // The hold must not latch: once the controller recovers, its own command
  // reaches the backend again on the very next tick.
  PipelineTestController::output_fault.store(OutputFault::kNonFiniteCommand,
                                             std::memory_order_relaxed);
  PipelineTestController::output_fault_ticks.store(3, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineTestController::kCmd0; }, 2000ms));

  EXPECT_DOUBLE_EQ(PipelineTestController::kCmd1, backend->LastCommands()[1]);
  // Exactly the injected ticks were rejected, and the consecutive counter
  // cleared when the good output landed.
  EXPECT_EQ(3U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetConsecutiveRejectedOutputCount(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsEstopped(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, RejectCounterMatchesInjectedFaultTicks) {
  constexpr int kFaultTicks = 7;
  PipelineTestController::output_fault.store(OutputFault::kInvalidFlag, std::memory_order_relaxed);
  PipelineTestController::output_fault_ticks.store(kFaultTicks, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor(
      [&] {
        return PipelineTestController::injected_fault_ticks.load(std::memory_order_relaxed) ==
                   kFaultTicks &&
               ControllerLifecycleTestAccess::GetConsecutiveRejectedOutputCount(*node) == 0U;
      },
      2000ms));

  // Ground truth (what the controller emitted) against the node's own tally —
  // neither over- nor under-counts.
  EXPECT_EQ(static_cast<uint64_t>(kFaultTicks),
            ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── E-STOP escalation threshold (N = max(10, lround(0.1 * control_rate))) ────

TEST_F(OutputValidationTest, EstopThresholdIsDerivedFromControlRate) {
  // A fixed tick count would mean 100 ms at 100 Hz and 2 ms at 5 kHz. The
  // floor takes over at the low end of the supported rate range.
  auto slow = MakeNode(/*control_rate=*/100.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, slow->on_configure(StateUnconfigured()));
  EXPECT_EQ(10U, ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(
                     *slow));  // 0.1 * 100 = 10, at the floor
  EXPECT_EQ(CallbackReturn::SUCCESS, slow->on_cleanup(StateInactive()));

  auto mid = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, mid->on_configure(StateUnconfigured()));
  EXPECT_EQ(25U, ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*mid));
  EXPECT_EQ(CallbackReturn::SUCCESS, mid->on_cleanup(StateInactive()));

  auto fast = MakeNode(/*control_rate=*/1000.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, fast->on_configure(StateUnconfigured()));
  EXPECT_EQ(100U, ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*fast));
  EXPECT_EQ(CallbackReturn::SUCCESS, fast->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, OneTickBelowThresholdDoesNotEstop) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);
  ASSERT_EQ(25U, threshold);

  // The fault budget is what pins "exactly N-1": the RT loop free-runs, so the
  // bad-tick count has to be bounded by the producer, not by trying to catch
  // the consumer at the right moment.
  PipelineTestController::output_fault.store(OutputFault::kInvalidFlag, std::memory_order_relaxed);
  PipelineTestController::output_fault_ticks.store(static_cast<int>(threshold) - 1,
                                                   std::memory_order_relaxed);

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineTestController::kCmd0; }, 2000ms));

  EXPECT_EQ(threshold - 1, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsEstopped(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, ThresholdConsecutiveRejectsTriggerEstop) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);

  PipelineTestController::output_fault.store(OutputFault::kInvalidFlag, std::memory_order_relaxed);
  PipelineTestController::output_fault_ticks.store(static_cast<int>(threshold),
                                                   std::memory_order_relaxed);

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 2000ms));
  EXPECT_EQ(threshold, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, ValidationKeepsHoldingAfterEstop) {
  // Fail-closed must survive into the terminal state: a controller whose
  // E-STOP path also emits bad output still gets held, not forwarded.
  PipelineTestController::output_fault.store(OutputFault::kNonFiniteCommand,
                                             std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 3000ms));

  const uint64_t after_estop = ControllerLifecycleTestAccess::GetRejectedOutputCount(*node);
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetRejectedOutputCount(*node) > after_estop; },
      2000ms));
  ExpectHeldAtMeasuredPosition(backend);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Resolved per-device command type vs backend capability (issue #342) ──────
//
// The configure gate (#198) judges the controller-global GetCommandType().
// What the tick hands to WriteCommand is the per-device override resolved on
// the RT path, which the gate cannot see — so a controller that passes
// configure could still put newton-metres on a position-only wire.
//
// PipelineTestController leaves GetCommandType() at the kPosition default and
// PipelineStubBackend leaves AcceptsCommandType at the position-only default,
// so the violating configuration was already assembled here: only the override
// was missing. That is also why these tests need no binary of their own the
// way the configure-gate tests do — nothing registered here emits a
// torque-mode *controller*, so no other node built in this TU changes.

TEST_F(OutputValidationTest, PositionOnlyBackendMaskExcludesTorque) {
  // The mask the RT check reads, taken once at configure. Asserted directly:
  // if it were empty the guard below would reject every tick and still look
  // like it was working.
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  const uint8_t mask = ControllerLifecycleTestAccess::GetSlotCommandTypeMask(*node, 0);
  EXPECT_NE(0U, mask & (1U << static_cast<unsigned>(CommandType::kPosition)));
  EXPECT_EQ(0U, mask & (1U << static_cast<unsigned>(CommandType::kTorque)));
  EXPECT_EQ(0U, mask & (1U << static_cast<unsigned>(CommandType::kPdFeedforward)));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, PerDeviceTorqueOverrideNeverReachesTheBackend) {
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  // A count, not "the last write was not torque": the guard's claim is that no
  // tick ever carried it, and only a tally over the whole run can say that.
  EXPECT_EQ(0, backend->TorqueWriteCount());
  EXPECT_EQ(CommandType::kPosition, backend->LastCommandType());
  ExpectHeldAtMeasuredPosition(backend);

  // Counters diverge, which is what tells this guard from the validator that
  // emits the identical hold.
  EXPECT_GT(ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node), 0U);
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, PerDeviceFeedforwardOverrideIsForwardedUnchanged) {
  // The documented graceful fallback, and the one the shipped WBC→hand lane
  // rides on: kPdFeedforward's commands[] carries a position target, so a
  // position-only backend reading it as one loses the overlay, not the
  // meaning. Rejecting this would break a shipping configuration; demoting it
  // to kPosition would erase the controller's intent from the wire and the
  // rosbag, since backends stamp the resolved mode into the message.
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kPdFeedforward),
                                                     std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineTestController::kCmd0; }, 2000ms));

  // The controller's own output reached the wire — no hold, no substitution.
  EXPECT_DOUBLE_EQ(PipelineTestController::kCmd1, backend->LastCommands()[1]);
  EXPECT_EQ(CommandType::kPdFeedforward, backend->LastCommandType());
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node));
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsEstopped(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Per-joint PD gains ──────────────────────────────────────────────────────

TEST_F(OutputValidationTest, ClaimedPdGainsReachTheBackendUnchanged) {
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kPdFeedforward),
                                                     std::memory_order_relaxed);
  PipelineTestController::emit_pd_gains.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  // One predicate over every field: the stub's fields are written one by one,
  // so a check after a wait on one of them could read a different tick's rest.
  ASSERT_TRUE(WaitFor(
      [&] {
        return backend->LastCommands()[0] == PipelineTestController::kCmd0 &&
               backend->LastHasPdGains() &&
               backend->LastPdKd()[1] == PipelineTestController::kKd1 &&
               backend->LastPdVelocities()[1] == PipelineTestController::kDq1;
      },
      2000ms));

  EXPECT_DOUBLE_EQ(PipelineTestController::kKp0, backend->LastPdKp()[0]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kKp1, backend->LastPdKp()[1]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kKd0, backend->LastPdKd()[0]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kKd1, backend->LastPdKd()[1]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kDq0, backend->LastPdVelocities()[0]);
  EXPECT_DOUBLE_EQ(PipelineTestController::kDq1, backend->LastPdVelocities()[1]);
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// The hold rebuilds each device and claims no gains, whichever path built it —
// the rejected output's gains are as untrusted as its commands, and the
// E-STOP hold has no gains of its own to offer.
class PdGainHoldTest : public OutputValidationTest {
 protected:
  void ExpectHoldClaimsNoPdGains(bool via_estop) {
    PipelineTestController::emit_pd_gains.store(true, std::memory_order_relaxed);

    auto node = MakeNode(/*control_rate=*/250.0);
    ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
    auto* backend = Backend(*node);
    ASSERT_NE(nullptr, backend);
    ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
    backend->FireStateReady();
    // Baseline: the claimed gains do reach the wire, so their absence below is
    // the hold's doing.
    ASSERT_TRUE(WaitFor(
        [&] {
          return backend->LastCommands()[0] == PipelineTestController::kCmd0 &&
                 backend->LastHasPdGains();
        },
        2000ms));

    if (via_estop) {
      ControllerLifecycleTestAccess::CallTriggerEstop(*node, "test_estop");
    } else {
      PipelineTestController::output_fault.store(OutputFault::kNonFiniteCommand,
                                                 std::memory_order_relaxed);
    }
    ASSERT_TRUE(WaitFor(
        [&] {
          return backend->LastCommands()[0] == PipelineStubBackend::kPos0 &&
                 !backend->LastHasPdGains();
        },
        2000ms));
    ExpectHeldAtMeasuredPosition(backend);

    EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
    EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
  }
};

TEST_F(PdGainHoldTest, RejectedOutputHoldClaimsNoPdGains) {
  ExpectHoldClaimsNoPdGains(/*via_estop=*/false);
}

TEST_F(PdGainHoldTest, EstopHoldClaimsNoPdGains) {
  ExpectHoldClaimsNoPdGains(/*via_estop=*/true);
}

TEST_F(OutputValidationTest, TorqueOverrideBelowThresholdDoesNotEstopAndDoesNotLatch) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);
  ASSERT_EQ(25U, threshold);

  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);
  PipelineTestController::device0_command_type_ticks.store(static_cast<int>(threshold) - 1,
                                                           std::memory_order_relaxed);

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  // The hold does not latch: once the override stops, the controller's command
  // reaches the backend again on the very next tick.
  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineTestController::kCmd0; }, 2000ms));

  EXPECT_EQ(threshold - 1, ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node));
  EXPECT_EQ(static_cast<int>(threshold) - 1,
            PipelineTestController::injected_command_type_ticks.load(std::memory_order_relaxed));
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetConsecutiveRejectedOutputCount(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsEstopped(*node));
  EXPECT_EQ(0, backend->TorqueWriteCount());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, SustainedTorqueOverrideEscalatesWithItsOwnReason) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);

  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);
  PipelineTestController::device0_command_type_ticks.store(static_cast<int>(threshold),
                                                           std::memory_order_relaxed);

  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 2000ms));
  // The reason names this guard and the offending mode. A shared token would
  // leave the operator unable to tell a NaN command from a mis-paired mode.
  EXPECT_EQ("unhonoured_command_type_torque", ControllerLifecycleTestAccess::GetEstopReason(*node));
  EXPECT_EQ(threshold, ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node));
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));
  EXPECT_EQ(0, backend->TorqueWriteCount());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, RejectionLineNamesTheControllerGroupAndMode) {
  // The sub-escalation window has no other trace: a rejection that clears
  // before the threshold never reaches TriggerGlobalEstop, and a counter
  // cannot say which controller put which mode on which group.
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);
  PipelineTestController::device0_command_type_ticks.store(1, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node); }, 2000ms));

  const std::string line = ControllerLifecycleTestAccess::GetCommandTypeRejectReason(*node);
  EXPECT_NE(std::string::npos, line.find("rtc_cm_cfg_test")) << line;
  EXPECT_NE(std::string::npos, line.find("torque")) << line;
  EXPECT_NE(std::string::npos, line.find(backend->GroupName())) << line;

  // Draining re-arms the RT side, which is what keeps a persistent fault
  // reprinting instead of falling silent after one line.
  ControllerLifecycleTestAccess::CallDrainLog(*node);
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, TeardownDoesNotCarryAQueuedLineIntoTheNextSession) {
  // drain_timer_ is destroyed by on_cleanup, so a line formatted in the last
  // few milliseconds of a session would otherwise be printed by the FIRST
  // drain of the next one — naming a controller/group pairing from a
  // configuration that no longer exists, with no rejection having occurred in
  // the session that reports it. The teardown paths flush it instead of
  // dropping it: the rejection did happen, it just has to be attributed to the
  // session it happened in.
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  // Vacuity guard: a line must actually be queued, or the assertions below
  // hold of a lane that never fired.
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node); }, 2000ms));

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node));
  EXPECT_TRUE(ControllerLifecycleTestAccess::GetCommandTypeRejectReason(*node).empty());

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node));
}

TEST_F(OutputValidationTest, ReprintOfAPersistentRejectionIsBoundedInTicks) {
  // Re-arming on drain is the reprint mechanism; it is not the rate limit.
  // DrainLog runs at 100 Hz, so without a deadline a mis-paired mode — which
  // persists by nature, it is a deployment fault — prints ~100 lines/second
  // for the life of the process, and the E-STOP does not stop it (only
  // TriggerGlobalEstop is latch-guarded; this check keeps running in the
  // terminal state by design).
  //
  // Asserted in TICKS, not wall-clock: the deadline is denominated in
  // loop_count_, so the number of rejected ticks between two formats is
  // invariant to how slowly the host runs the loop. Every tick is rejected
  // here, so the reject counter IS the tick count.
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t interval = ControllerLifecycleTestAccess::GetCommandTypeLogIntervalTicks(*node);
  ASSERT_EQ(250U, interval);  // 1 s at 250 Hz — rate-derived, not a magic number
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node); }, 2000ms));

  const uint64_t at_first_line = ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node);
  ControllerLifecycleTestAccess::CallDrainLog(*node);
  ASSERT_FALSE(ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node));

  // The RT side is re-armed and rejecting every tick, yet must stay silent for
  // an interval's worth of them.
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node); }, 8000ms));
  const uint64_t at_second_line = ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node);

  // Half the interval, not the whole of it: `at_first_line` is sampled a few
  // ticks after the format it observes. The old behaviour reprinted on the
  // very next tick, so any bound of this order separates them.
  EXPECT_GE(at_second_line - at_first_line, interval / 2)
      << "reprinted after " << (at_second_line - at_first_line) << " rejected ticks";

  // The dropped ticks are reported, not lost — that is what tells a bounded
  // cadence from a fault that fired once.
  const std::string line = ControllerLifecycleTestAccess::GetCommandTypeRejectReason(*node);
  EXPECT_NE(std::string::npos, line.find("further rejected ticks suppressed")) << line;
  EXPECT_EQ(std::string::npos, line.find("(0 further")) << line;

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, UnholdableUnhonouredCommandTypeEscalatesOnTheFirstTick) {
  // The other half of the reason format, and the one whose misbehaviour is
  // least recoverable: it escalates immediately instead of riding out the
  // window, because the window's premise — the hold keeps the interim safe —
  // is exactly what fails when no hold can be built.
  //
  // Reachable because ValidateControllerOutput screens the OUTPUT's finiteness,
  // never the device state's: a backend reporting NaN leaves validation Ok,
  // so the command-type check still runs and BuildHoldOutput still comes back
  // incomplete.
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);
  PipelineStubBackend::state_position_nan.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 2000ms));
  EXPECT_LT(ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node), threshold);
  EXPECT_EQ("unholdable_unhonoured_command_type_torque",
            ControllerLifecycleTestAccess::GetEstopReason(*node));
  // Still nothing on the wire in the mode the backend cannot honour.
  EXPECT_EQ(0, backend->TorqueWriteCount());
  EXPECT_EQ(0, backend->LastNumChannels());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, SilencedDeviceKeepsItsModeSelectorUnjudged) {
  // A zero-length device is SilenceDeviceOutput's "no update" answer (F5), and
  // every backend early-returns on it — its mode selector names a quantity for
  // an array of length zero. Judging it would replace the WHOLE output with a
  // hold and escalate to a global E-STOP over a device that put nothing on a
  // wire, which is why ValidateControllerOutput already bounds its own
  // finiteness loop by num_channels rather than screening silenced devices.
  PipelineTestController::output_num_channels.store(0, std::memory_order_relaxed);
  PipelineTestController::device0_command_type.store(static_cast<int>(CommandType::kTorque),
                                                     std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 3; }, 2000ms));

  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node));
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsEstopped(*node));
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetCommandTypeLogPending(*node));
  // The silence itself reached the backend — the output was forwarded, not
  // substituted, so this is "nothing to send" and not "the guard held it".
  EXPECT_EQ(0, backend->LastNumChannels());
  EXPECT_EQ(0, backend->SafeWriteCount());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, CommandTypeOutsideTheEnumIsRejectedFailClosed) {
  // ValidateControllerOutput screens the valid flag, the counts and finiteness
  // — never the mode selector. So a value the enum never named reaches the
  // guard, and it used to reach a shift by that value: `1U << 200` is
  // undefined behaviour inside the RT tick, not merely a wrong answer.
  // Screened to zero bits, which fails every mask test.
  PipelineTestController::device0_command_type.store(200, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetRejectedCommandTypeCount(*node) > 0U; },
      2000ms));

  ExpectHeldAtMeasuredPosition(backend);
  EXPECT_EQ(0, backend->TorqueWriteCount());
  // The token degrades to CommandTypeToString's fallback rather than printing
  // a number the operator cannot look up.
  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 2000ms));
  EXPECT_EQ("unhonoured_command_type_unknown",
            ControllerLifecycleTestAccess::GetEstopReason(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── E-STOP command substitution (issue #198 Phase 3) ─────────────────────────
//
// PipelineTestController never overrides TriggerEstop / ClearEstop, so the
// base no-op runs and Compute() keeps emitting its normal command under
// E-STOP. That is the fixture the acceptance criterion asks for: a controller
// whose E-STOP hook does nothing must still not reach the actuator.

TEST_F(OutputValidationTest, EstopSubstitutesHoldEvenWhenTheControllerOutputIsValid) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  // Baseline: with no fault and no E-STOP, the controller's own command is
  // what reaches the wire — so the substitution below is the only thing that
  // can change it.
  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineTestController::kCmd0; }, 2000ms));
  ASSERT_EQ(0U, ControllerLifecycleTestAccess::GetEstopSubstitutedOutputCount(*node));

  ControllerLifecycleTestAccess::CallTriggerEstop(*node, "test_estop");

  ASSERT_TRUE(
      WaitFor([&] { return backend->LastCommands()[0] == PipelineStubBackend::kPos0; }, 2000ms));
  ExpectHeldAtMeasuredPosition(backend);
  EXPECT_GT(ControllerLifecycleTestAccess::GetEstopSubstitutedOutputCount(*node), 0U);
  // The output was never invalid — this is the E-STOP guard acting, not the
  // validator. Without a separate counter the two are indistinguishable at
  // the backend, since both emit the same hold.
  EXPECT_EQ(0U, ControllerLifecycleTestAccess::GetRejectedOutputCount(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, EstopSubstitutionComposesAfterValidationRatherThanReplacingIt) {
  // The Phase 2b block owns "terminal state is still validated" (#196). The
  // E-STOP substitution is layered behind it, so the reject counter must keep
  // climbing while estopped — an implementation that short-circuits the
  // validator once the latch is set would leave it frozen.
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();
  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 0; }, 2000ms));

  ControllerLifecycleTestAccess::CallTriggerEstop(*node, "test_estop");
  ASSERT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetEstopSubstitutedOutputCount(*node) > 0U; },
      2000ms));

  // Now make the controller's E-STOP-time output invalid too.
  const uint64_t rejects_before = ControllerLifecycleTestAccess::GetRejectedOutputCount(*node);
  PipelineTestController::output_fault.store(OutputFault::kNonFiniteCommand,
                                             std::memory_order_relaxed);
  EXPECT_TRUE(WaitFor(
      [&] { return ControllerLifecycleTestAccess::GetRejectedOutputCount(*node) > rejects_before; },
      2000ms));
  // Both guards agree on the command, which is why the counters have to
  // disagree for either to be testable.
  ExpectHeldAtMeasuredPosition(backend);

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, EstopStatusPublishIsDeferredOffTheRtThread) {
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  ASSERT_FALSE(ControllerLifecycleTestAccess::GetEstopStatusPending(*node));
  ControllerLifecycleTestAccess::CallTriggerEstop(*node, "test_estop");
  // TriggerGlobalEstop is reachable from the RT loop, so it must hand the
  // /system/estop_status publish to the aux lane instead of doing it inline.
  EXPECT_TRUE(ControllerLifecycleTestAccess::GetEstopStatusPending(*node));

  ControllerLifecycleTestAccess::CallDrainLog(*node);
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetEstopStatusPending(*node));

  // The clear takes the same lane, and the lifecycle teardown flush is what
  // keeps the final transition from dying with the drain timer.
  ControllerLifecycleTestAccess::CallClearEstop(*node);
  EXPECT_TRUE(ControllerLifecycleTestAccess::GetEstopStatusPending(*node));
  ControllerLifecycleTestAccess::CallFlushEstopStatus(*node);
  EXPECT_FALSE(ControllerLifecycleTestAccess::GetEstopStatusPending(*node));

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, UnbuildableHoldHandsTheDecisionToTheBackend) {
  // The zero-length command CM emits when the hold cannot be built was treated
  // as fail-closed, but every backend early-returns on it — so what reached
  // the hardware was silence, which reads as "carry on, motors still driven"
  // (issue #198 Phase 4). The device now gets an explicit safe-output call
  // instead. At the wire on today's backends this leaves the actuator where
  // the silent path left it; what changes is that the intent is stated rather
  // than inferred, and that a backend which can do better has somewhere to
  // put it.
  PipelineTestController::output_fault.store(OutputFault::kInvalidFlag, std::memory_order_relaxed);
  PipelineStubBackend::state_position_nan.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return backend->SafeWriteCount() > 0; }, 2000ms));
  // And it is the safe path, not the normal one: a zero-length WriteCommand
  // would have been indistinguishable at the backend, which is exactly why
  // the counter is separate.
  EXPECT_EQ(0, backend->LastNumChannels());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, HealthyTicksNeverReachTheSafeOutputPath) {
  // Guards the inverse: the safe path must stay reserved for the unbuildable
  // case, or the test above would pass on a backend that got a safe write
  // every tick.
  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return backend->WriteCount() > 5; }, 2000ms));
  EXPECT_EQ(0, backend->SafeWriteCount());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

TEST_F(OutputValidationTest, NonFiniteStateMakesTheHoldUnbuildableAndEstopsImmediately) {
  // The hold is only as good as the state it is rebuilt from. A backend
  // reporting NaN would otherwise make the replacement command carry the very
  // value the validator just rejected — and 0.0 is no substitute, since for a
  // position command it means "go to the origin". The device is dropped to a
  // zero-length command and the escalation fires on the first tick instead of
  // riding out the window, because the window only makes sense while the hold
  // is actually holding.
  PipelineTestController::output_fault.store(OutputFault::kInvalidFlag, std::memory_order_relaxed);
  PipelineStubBackend::state_position_nan.store(true, std::memory_order_relaxed);

  auto node = MakeNode(/*control_rate=*/250.0);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  const uint64_t threshold = ControllerLifecycleTestAccess::GetOutputRejectEstopTicks(*node);
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 2000ms));
  // Escalated well before the consecutive-reject window would have expired.
  EXPECT_LT(ControllerLifecycleTestAccess::GetRejectedOutputCount(*node), threshold);
  EXPECT_EQ("unholdable_controller_output_valid_flag_false",
            ControllerLifecycleTestAccess::GetEstopReason(*node));
  // Nothing commanded: a zero-length write, not a NaN and not a zero command.
  EXPECT_EQ(0, backend->LastNumChannels());

  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Consecutive deadline overruns → E-STOP ───────────────────────────────────

TEST_F(RtLoopPipelineTest, ConsecutiveOverrunsTriggerEstop) {
  auto node = MakeNode(/*control_rate=*/500.0);  // 2 ms budget
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  // Every Compute sleeps 5× the budget → guaranteed overrun each tick,
  // regardless of host load (load only makes the overrun larger).
  PipelineTestController::compute_sleep_us.store(10000, std::memory_order_relaxed);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  backend->FireStateReady();

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 5000ms));
  EXPECT_EQ("consecutive_overrun", ControllerLifecycleTestAccess::GetEstopReason(*node));

  PipelineTestController::compute_sleep_us.store(0, std::memory_order_relaxed);
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_deactivate(StateActive()));
  EXPECT_EQ(CallbackReturn::SUCCESS, node->on_cleanup(StateInactive()));
}

// ── Sim-sync mode: CV proceed path, then timeout abort ───────────────────────
// NOTE: aborts call rclcpp::shutdown() → keep the shutdown-triggering tests
// (this one and InitTimeout below) after every non-aborting test.

TEST_F(RtLoopPipelineTest, SimSyncProceedsOnStateThenAbortsOnTimeout) {
  auto node = MakeNode(/*control_rate=*/250.0);
  node->declare_parameter("use_sim_time_sync", true);
  node->declare_parameter("sim_sync_timeout_sec", 0.3);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));
  auto* backend = Backend(*node);
  ASSERT_NE(nullptr, backend);

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));

  // Feed the CV a few times — WaitForNextTick's kProceed path runs a tick per
  // notification (lock-step with the "simulator").
  for (int i = 0; i < 5; ++i) {
    backend->FireStateReady();
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_GT(backend->WriteCount(), 0);

  // Stop feeding → sim-sync timeout → OnLoopAborted → E-STOP + shutdown.
  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 5000ms));
  EXPECT_EQ("sim_sync_timeout", ControllerLifecycleTestAccess::GetEstopReason(*node));
  EXPECT_TRUE(WaitFor([] { return !rclcpp::ok(); }, 2000ms));
}

// ── Init timeout: no device state ever arrives → FATAL + E-STOP ──────────────

TEST_F(RtLoopPipelineTest, InitTimeoutTriggersEstopAndShutdown) {
  auto node = MakeNode(/*control_rate=*/200.0);
  node->declare_parameter("init_timeout_sec", 0.2);
  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_configure(StateUnconfigured()));

  ASSERT_EQ(CallbackReturn::SUCCESS, node->on_activate(StateInactive()));
  // Never fire the backend's state-ready hook: the device never reports, so
  // ticks idle in the startup gate until init_timeout_ticks_ elapse.

  ASSERT_TRUE(WaitFor([&] { return ControllerLifecycleTestAccess::IsEstopped(*node); }, 5000ms));
  // The reason names the device that held the gate shut. It was the bare
  // "init_timeout" while readiness was a single global flag — there was no
  // device to name. Per-device readiness (issue #198 §1) makes the offender
  // identifiable, and an E-STOP that says which device is silent is the point
  // of tracking them separately; a fleet operator reading only "init_timeout"
  // has to guess. Deliberate contract change, not a weakened assertion.
  EXPECT_EQ("arm_init_timeout", ControllerLifecycleTestAccess::GetEstopReason(*node));
  EXPECT_TRUE(WaitFor([] { return !rclcpp::ok(); }, 2000ms));
}

}  // namespace
}  // namespace rtc
