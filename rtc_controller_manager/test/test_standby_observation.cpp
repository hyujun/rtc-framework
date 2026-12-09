// Standby observation and the takeover wait (RTControllerInterface::
// WantsStandbyObservation / ObserveStandby / ReadyForTakeover).
//
// Two controllers on two device groups, hosted the way test_estop_hold_latch
// hosts them (the state bring-up leaves behind, no YAML, no RT thread), ticked
// with the production ControlLoop() on the test thread:
//   - a controller that asked is observed once per tick while another is
//     active, with its OWN devices, after the tick's command was written, and
//     never on a tick it computes;
//   - a controller that did not ask is never observed;
//   - a switch waits for the target's readiness, is refused at the timeout
//     with nothing changed, ends on an E-STOP, and puts a target back that
//     lost its readiness while it was being activated.

#include "rclcpp_suite_fixture.hpp"
#include "rt_cm_test_access.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace rtc {
namespace {

using Access = ControllerLifecycleTestAccess;
using namespace std::chrono_literals;

// One channel at a fixed position; counts the writes it is handed.
class FixedBackend : public DeviceBackend {
 public:
  explicit FixedBackend(double position) : position_(position) {}

  void Configure(rclcpp_lifecycle::LifecycleNode* /*node*/, const DeviceBackendConfig& /*config*/,
                 rclcpp::CallbackGroup::SharedPtr /*group*/) override {}

  void Activate() override {}

  void Deactivate() override {}

  bool ReadState(DeviceStateCache& cache) noexcept override {
    cache.num_channels = 1;
    cache.positions[0] = position_;
    cache.valid = true;
    return true;
  }

  void WriteCommand(const PublishSnapshot::GroupCommandSlot& /*slot*/,
                    CommandType /*ct*/) noexcept override {
    writes_.fetch_add(1, std::memory_order_relaxed);
  }

  void WriteSafeCommand() noexcept override {}

  std::chrono::steady_clock::time_point LastStateStamp() const noexcept override {
    return std::chrono::steady_clock::now();
  }

  [[nodiscard]] int Writes() const { return writes_.load(std::memory_order_relaxed); }

 private:
  double position_;
  std::atomic<int> writes_{0};
};

// Records every Compute() and ObserveStandby() it is handed, and the backend
// write count at that moment (so "after the command was written" is a number).
class StandbyController : public RTControllerInterface {
 public:
  StandbyController(std::string name, bool wants) : name_(std::move(name)), wants_(wants) {}

  CallbackReturn on_activate(const rclcpp_lifecycle::State& prev) noexcept override {
    activate_count.fetch_add(1, std::memory_order_relaxed);
    if (on_activate_hook) {
      on_activate_hook();
    }
    return RTControllerInterface::on_activate(prev);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& prev) noexcept override {
    deactivate_count.fetch_add(1, std::memory_order_relaxed);
    return RTControllerInterface::on_deactivate(prev);
  }

  ControllerOutput Compute(const ControllerState& state) noexcept override {
    ++compute_count;
    compute_iteration = state.iteration;
    ControllerOutput out{};
    out.num_devices = state.num_devices;
    for (int d = 0; d < state.num_devices; ++d) {
      auto& dout = out.devices[static_cast<std::size_t>(d)];
      dout.num_channels = state.devices[static_cast<std::size_t>(d)].num_channels;
      dout.commands[0] = 1.0;
    }
    return out;
  }

  bool WantsStandbyObservation() const noexcept override { return wants_; }

  void ObserveStandby(const ControllerState& state) noexcept override {
    ++observe_count;
    observed_iteration = state.iteration;
    observed_num_devices = state.num_devices;
    observed_position = state.devices[0].positions[0];
    observed_dt = state.dt;
    if (watched != nullptr) {
      writes_when_observed = watched->Writes();
    }
  }

  bool ReadyForTakeover() const noexcept override { return ready.load(std::memory_order_acquire); }

  void SetDeviceTarget(int /*device_idx*/, std::span<const double> /*target*/) noexcept override {}

  std::string_view Name() const noexcept override { return name_; }

  int compute_count{0};
  int observe_count{0};
  std::uint64_t compute_iteration{0};
  std::uint64_t observed_iteration{0};
  int observed_num_devices{-1};
  double observed_position{0.0};
  double observed_dt{0.0};
  int writes_when_observed{-1};
  const FixedBackend* watched{nullptr};
  std::atomic<bool> ready{true};
  std::atomic<int> activate_count{0};
  std::atomic<int> deactivate_count{0};
  std::function<void()> on_activate_hook;

 private:
  std::string name_;
  bool wants_;
};

constexpr double kArmPosition = 0.5;
constexpr double kHandPosition = -0.3;

class StandbyObservationTest : public RclcppSuiteTest {
 protected:
  // ctrl_a on "arm" (slot 0) is active; ctrl_b on "hand" (slot 1) stands by.
  void Host(bool a_wants, bool b_wants) {
    node_ = std::make_shared<RtControllerNode>("test_standby_observation_node");
    std::vector<std::unique_ptr<RTControllerInterface>> ctrls;
    auto a = std::make_unique<StandbyController>("ctrl_a", a_wants);
    auto b = std::make_unique<StandbyController>("ctrl_b", b_wants);
    a_ = a.get();
    b_ = b.get();
    ctrls.push_back(std::move(a));
    ctrls.push_back(std::move(b));
    Access::InjectControllers(*node_, std::move(ctrls), {"type_a", "type_b"});
    Access::HostGroups(*node_, 0, {"arm"}, {0});
    Access::HostGroups(*node_, 1, {"hand"}, {1});
    auto arm = std::make_unique<FixedBackend>(kArmPosition);
    auto hand = std::make_unique<FixedBackend>(kHandPosition);
    arm_ = arm.get();
    hand_ = hand.get();
    Access::InjectBackend(*node_, 0, std::move(arm));
    Access::InjectBackend(*node_, 1, std::move(hand));
    Access::CacheCommandTypeMasks(*node_);
    Access::EnsureEstopPublisher(*node_);
    Access::BringServicesOnline(*node_);
    Access::MarkActive(*node_, 0);
    a_->watched = arm_;
    b_->watched = arm_;
  }

  void Tick() { Access::Tick(*node_); }

  bool Switch(const std::string& name) { return Access::CallSwitch(*node_, name, message_); }

  std::shared_ptr<RtControllerNode> node_;
  StandbyController* a_{nullptr};
  StandbyController* b_{nullptr};
  FixedBackend* arm_{nullptr};
  FixedBackend* hand_{nullptr};
  std::string message_;
};

// ── the tick ────────────────────────────────────────────────────────────────

TEST_F(StandbyObservationTest, AStandbyControllerIsObservedOncePerTickWithItsOwnDevices) {
  Host(/*a_wants=*/false, /*b_wants=*/true);
  ASSERT_EQ(1U, Access::StandbyObserverCount(*node_));
  for (int t = 1; t <= 3; ++t) {
    Tick();
    ASSERT_EQ(t, a_->compute_count);
    ASSERT_EQ(t, b_->observe_count) << "one observation per tick";
    EXPECT_EQ(a_->compute_iteration, b_->observed_iteration) << "the same tick's state";
    EXPECT_EQ(1, b_->observed_num_devices);
    EXPECT_DOUBLE_EQ(kHandPosition, b_->observed_position) << "its own group, not the active one";
    EXPECT_GT(b_->observed_dt, 0.0);
    EXPECT_EQ(t, b_->writes_when_observed) << "observed before this tick's command was written";
  }
  EXPECT_EQ(0, b_->compute_count);
  EXPECT_EQ(0, a_->observe_count) << "a controller that did not ask";
  EXPECT_EQ(3, arm_->Writes());
  EXPECT_EQ(0, hand_->Writes()) << "an observer commands nothing";
}

TEST_F(StandbyObservationTest, TheActiveControllerIsNeverObservedOnATickItComputes) {
  Host(/*a_wants=*/true, /*b_wants=*/true);
  ASSERT_EQ(2U, Access::StandbyObserverCount(*node_));
  Tick();
  EXPECT_EQ(1, a_->compute_count);
  EXPECT_EQ(0, a_->observe_count);
  EXPECT_EQ(1, b_->observe_count);

  // The tick a switch lands on: b computes, a is the one observed.
  b_->watched = hand_;
  Access::MarkActive(*node_, 1);
  Tick();
  EXPECT_EQ(1, a_->compute_count);
  EXPECT_EQ(1, a_->observe_count);
  EXPECT_DOUBLE_EQ(kArmPosition, a_->observed_position);
  EXPECT_EQ(1, b_->compute_count);
  EXPECT_EQ(1, b_->observe_count) << "Compute() and ObserveStandby() on one tick";
}

TEST_F(StandbyObservationTest, NoControllerAsksAndNothingIsObserved) {
  Host(/*a_wants=*/false, /*b_wants=*/false);
  EXPECT_EQ(0U, Access::StandbyObserverCount(*node_));
  Tick();
  Tick();
  EXPECT_EQ(2, a_->compute_count);
  EXPECT_EQ(0, a_->observe_count);
  EXPECT_EQ(0, b_->observe_count);
}

// ── the switch ──────────────────────────────────────────────────────────────

TEST_F(StandbyObservationTest, AReadyTargetIsSwitchedToWithoutAWait) {
  Host(false, true);
  Access::SetTakeoverTimeout(*node_, 30.0);
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(Switch("ctrl_b")) << message_;
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 5s);
  EXPECT_EQ(1, Access::GetActiveIdx(*node_));
}

TEST_F(StandbyObservationTest, AnUnreadyTargetIsRefusedAtTheTimeoutAndNothingHasChanged) {
  Host(false, true);
  b_->ready.store(false);
  Access::SetTakeoverTimeout(*node_, 0.05);
  EXPECT_FALSE(Switch("ctrl_b"));
  EXPECT_NE(std::string::npos, message_.find("not ready for takeover")) << message_;
  EXPECT_EQ(0, Access::GetActiveIdx(*node_));
  EXPECT_EQ(0, b_->activate_count.load()) << "refused before anything was activated";
  EXPECT_EQ(0, a_->deactivate_count.load());
}

TEST_F(StandbyObservationTest, ASwitchWaitsForATargetThatBecomesReady) {
  Host(false, true);
  b_->ready.store(false);
  Access::SetTakeoverTimeout(*node_, 30.0);
  std::thread later([this] {
    std::this_thread::sleep_for(50ms);
    b_->ready.store(true);
  });
  const bool ok = Switch("ctrl_b");
  later.join();
  ASSERT_TRUE(ok) << message_;
  EXPECT_EQ(1, Access::GetActiveIdx(*node_));
  EXPECT_EQ(1, b_->activate_count.load());
  EXPECT_EQ(1, a_->deactivate_count.load());
}

TEST_F(StandbyObservationTest, AnEstopEndsTheWait) {
  Host(false, true);
  b_->ready.store(false);
  Access::SetTakeoverTimeout(*node_, 30.0);
  std::thread later([this] {
    std::this_thread::sleep_for(50ms);
    Access::CallTriggerEstop(*node_, "test_estop");
  });
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = Switch("ctrl_b");
  later.join();
  EXPECT_FALSE(ok);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 10s) << "waited out the timeout instead";
  EXPECT_NE(std::string::npos, message_.find("E-STOP")) << message_;
  EXPECT_EQ(0, Access::GetActiveIdx(*node_));
  EXPECT_EQ(0, b_->activate_count.load());
}

TEST_F(StandbyObservationTest, ATargetThatLosesItsReadinessWhileActivatingIsPutBack) {
  Host(false, true);
  b_->on_activate_hook = [this] { b_->ready.store(false); };
  EXPECT_FALSE(Switch("ctrl_b"));
  EXPECT_NE(std::string::npos, message_.find("lost its takeover readiness")) << message_;
  EXPECT_EQ(0, Access::GetActiveIdx(*node_));
  EXPECT_EQ(1, b_->activate_count.load());
  EXPECT_EQ(1, b_->deactivate_count.load()) << "the refused target was left active";
  EXPECT_EQ(0, a_->deactivate_count.load());
}

}  // namespace
}  // namespace rtc
