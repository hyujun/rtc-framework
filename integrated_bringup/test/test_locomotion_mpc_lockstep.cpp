// LocomotionController — the MPC lock-step (mpc.sync.mode: lockstep, #1168).
// The RT tick requests a solve every N ticks and waits for it L ticks later, so
// every plan is taken at exactly L ticks of age however long the solve took.
// Pinned on the stub handler through the rig's immediate ticks: the sim-synced
// refusal (cm_sim_time_sync) and sync keys; plan age and trigger spacing; the
// wait timeout fault (mpc_wait); deactivation releasing a waiting tick; a stale
// grid tick; and free_run (the control: not that age; same state grid, its own
// poll timer, no wait, overruns as missed states; poll_period_s).

#include "locomotion_mpc_stub.hpp"

#include <geometry_msgs/msg/twist.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace loco_rig;  // NOLINT(google-build-using-namespace) — the shared rig
using integrated_bringup::LocomotionDiagLogPod;
using Source = LocomotionController::ReferenceSource;
using Cause = LocomotionDiagLogPod::FaultCause;
using Access = integrated_bringup::LocomotionControllerTestAccess;
using namespace std::chrono_literals;

constexpr std::int64_t kTickUs = 2000;  // 500 Hz

YAML::Node LockstepConfig(double wait_timeout_s = 2.0, int delivery_ticks = 0) {
  YAML::Node cfg = MpcConfig();
  cfg["mpc"]["sync"]["mode"] = "lockstep";
  cfg["mpc"]["sync"]["delivery_ticks"] = delivery_ticks;
  cfg["mpc"]["sync"]["wait_timeout_s"] = wait_timeout_s;
  return cfg;
}

YAML::Node FreeRunConfig() {
  YAML::Node cfg = MpcConfig();
  cfg["mpc"]["sync"]["mode"] = "free_run";
  return cfg;
}

/// A node as a sim-synced controller manager builds it: the fact declared true.
rclcpp::NodeOptions SimSyncedNode() {
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  opts.parameter_overrides({rclcpp::Parameter("cm_sim_time_sync", true)});
  return opts;
}

struct Row {
  std::uint64_t tick{0};
  std::uint64_t plan_id{0};
  double policy_age_us{0.0};
  std::uint64_t trigger_tick{0};
  double wait_us{0.0};
};

class LocomotionMpcLockstepTest : public LocomotionControllerTest {
 protected:
  void BringUpLockstep(YAML::Node cfg = LockstepConfig()) {
    Configure(cfg, SimSyncedNode(), "test_locomotion_mpc_lockstep");
    ASSERT_TRUE(ctrl_->MpcEnabled());
    ASSERT_TRUE(ctrl_->MpcLockstep());
    stub_ = SpawnStandingStub(*ctrl_);
    ASSERT_NE(stub_, nullptr);
    Activate();
    MakeStanding();
    n_ = ctrl_->MpcGridTicks();
    l_ = ctrl_->MpcDeliveryTicks();
    ASSERT_EQ(n_, 35) << "2 nodes of 35 ms at 500 Hz";
  }

  Row Record() {
    static_cast<void>(Tick());
    const auto& d = ctrl_->LastDiag();
    return Row{d.tick, d.plan_id, d.policy_age_us, d.mpc_trigger_tick, d.mpc_wait_us};
  }

  /// @p count rows; remembers the plan active before for ExpectLockstepInvariants.
  std::vector<Row> Ticks(int count) {
    plan_before_ = ctrl_->LastDiag().plan_id;
    std::vector<Row> rows;
    for (int i = 0; i < count; ++i) {
      rows.push_back(Record());
    }
    return rows;
  }

  /// Every plan that first appears in @p rows has the delivery age on its first
  /// row (the pre-recording plan is not judged), and triggers are a period apart.
  void ExpectLockstepInvariants(const std::vector<Row>& rows) const {
    std::uint64_t last_plan = plan_before_;
    std::uint64_t last_trigger = 0;
    int plans = 0;
    for (const Row& r : rows) {
      if (r.plan_id != 0 && r.plan_id != last_plan) {
        EXPECT_EQ(r.policy_age_us, static_cast<double>(l_ * kTickUs)) << "tick " << r.tick;
        last_plan = r.plan_id;
        ++plans;
      }
      if (r.trigger_tick != 0 && r.trigger_tick != last_trigger) {
        if (last_trigger != 0) {
          EXPECT_EQ(r.trigger_tick - last_trigger, static_cast<std::uint64_t>(n_))
              << "tick " << r.tick;
        }
        last_trigger = r.trigger_tick;
      }
    }
    EXPECT_GE(plans, 2) << "too few plans to judge";
  }

  /// Stand, walk to the tick before a grid tick, fail the source on it: that
  /// trigger is skipped and the next one is on the next grid tick.
  void ExpectAStaleGridTickKeepsTheGrid() {
    ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
    const std::uint64_t trigger = ctrl_->LastDiag().mpc_trigger_tick;
    ASSERT_NE(trigger, 0U);
    while (ctrl_->LastDiag().tick + 1 < trigger + static_cast<std::uint64_t>(n_)) {
      static_cast<void>(Tick());
    }
    static_cast<void>(StaleTick());  // the grid tick with the source failed
    EXPECT_EQ(ctrl_->LastDiag().mpc_trigger_tick, trigger) << "no state to send: no trigger";
    const std::uint64_t skipped_grid = ctrl_->LastDiag().tick;
    // The next trigger is the next grid tick, not the next good tick.
    ASSERT_TRUE(
        TickUntil([this, trigger] { return ctrl_->LastDiag().mpc_trigger_tick != trigger; }));
    EXPECT_EQ(ctrl_->LastDiag().mpc_trigger_tick, skipped_grid + static_cast<std::uint64_t>(n_));
  }

  StandingStub* stub_{nullptr};
  std::int64_t n_{0};
  std::int64_t l_{0};
  std::uint64_t plan_before_{0};
};

// ── Configure ───────────────────────────────────────────────────────────────

TEST_F(LocomotionMpcLockstepTest, LockstepIsRefusedWithoutASimSyncedCm) {
  const YAML::Node cfg = LockstepConfig();
  rclcpp::NodeOptions opts;
  opts.use_global_arguments(false);
  node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_lockstep_refused", "", opts);
  ctrl_ = MakeController();
  ASSERT_EQ(ctrl_->PreConfigure(node_, cfg), CallbackReturn::SUCCESS) << "the schema is fine";
  ctrl_->SetDeviceNameConfigs(ShippedDevices(cfg));
  EXPECT_EQ(ctrl_->on_configure(rclcpp_lifecycle::State{}, node_, cfg), CallbackReturn::FAILURE)
      << "no cm_sim_time_sync: real hardware";
  EXPECT_FALSE(ctrl_->MpcChannel().Opened());
}

TEST_F(LocomotionMpcLockstepTest, FreeRunNeedsNoSimSyncedCm) {
  YAML::Node cfg = FreeRunConfig();
  Configure(cfg);  // the rig's plain node
  EXPECT_FALSE(ctrl_->MpcLockstep());
  EXPECT_FALSE(ctrl_->MpcChannel().Opened()) << "a free run's MPC thread polls: no channel";
  EXPECT_EQ(ctrl_->MpcPollPeriodS(), 0.002) << "the shipped poll period";
}

// Absent, the poll period is the control tick.
TEST_F(LocomotionMpcLockstepTest, AFreeRunWithoutAPollPeriodPollsEveryTick) {
  YAML::Node cfg = FreeRunConfig();
  cfg["mpc"]["sync"].remove("poll_period_s");
  Configure(cfg);
  EXPECT_DOUBLE_EQ(ctrl_->MpcPollPeriodS(), static_cast<double>(kTickUs) * 1e-6);
}

TEST_F(LocomotionMpcLockstepTest, TheSyncKeysAreChecked) {
  const auto refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    ExpectRefused(LockstepConfig(), spoil, what);
  };
  refused([](YAML::Node& c) { c["mpc"]["sync"]["mode"] = "hop"; }, "unknown mode");
  refused([](YAML::Node& c) { c["mpc"]["sync"]["bogus"] = 1; }, "unknown sync key");
  refused([](YAML::Node& c) { c["mpc"]["sync"].remove("mode"); }, "no mode");
  refused([](YAML::Node& c) { c["mpc"]["sync"]["delivery_ticks"] = -1; }, "negative delivery");
  refused([](YAML::Node& c) { c["mpc"]["sync"]["wait_timeout_s"] = 0.0; }, "zero wait");
  // The tick counts need the control rate: checked at the controller's Pass 1.
  const auto pass1_refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    YAML::Node cfg = LockstepConfig();
    spoil(cfg);
    auto ctrl = MakeController();
    EXPECT_THROW(ctrl->LoadConfig(cfg), std::invalid_argument) << what;
  };
  pass1_refused([](YAML::Node& c) { c["mpc"]["sync"]["delivery_ticks"] = 36; },
                "delivery past the period (35 ticks)");
  // A period that is no whole number of ticks is accepted (MpcGridTick); the
  // delivery is bounded by its whole ticks.
  YAML::Node half_tick = LockstepConfig();
  half_tick["mpc"]["period_nodes"] = 1;
  {
    auto ctrl = MakeController();
    EXPECT_NO_THROW(ctrl->LoadConfig(half_tick)) << "a period of 17.5 ticks";
    EXPECT_EQ(ctrl->MpcGridTicks(), 17);
    EXPECT_EQ(ctrl->MpcDeliveryTicks(), 17) << "L = 0 means the period's whole ticks";
  }
  half_tick["mpc"]["sync"]["delivery_ticks"] = 18;
  EXPECT_THROW(MakeController()->LoadConfig(half_tick), std::invalid_argument)
      << "delivery past the shortest trigger interval (17 ticks)";
  refused([](YAML::Node& c) { c["mpc"]["sync"]["poll_period_s"] = 0.0; }, "zero poll period");
  refused([](YAML::Node& c) { c["mpc"]["sync"]["poll_period_s"] = -0.002; }, "negative poll");
  refused([](YAML::Node& c) { c["mpc"]["sync"]["poll_period_s"] = "fast"; }, "poll not a number");
  // The poll period is bounded by the MPC period (70 ms), a free run's only:
  // lock-step does not read the key (as free_run does not read the delivery).
  YAML::Node slow_poll = FreeRunConfig();
  slow_poll["mpc"]["sync"]["poll_period_s"] = 0.071;
  EXPECT_THROW(MakeController()->LoadConfig(slow_poll), std::invalid_argument)
      << "a poll longer than the MPC period";
  slow_poll["mpc"]["sync"]["poll_period_s"] = 0.070;
  EXPECT_NO_THROW(MakeController()->LoadConfig(slow_poll)) << "the period itself is allowed";
  YAML::Node lockstep_poll = LockstepConfig();
  lockstep_poll["mpc"]["sync"]["poll_period_s"] = 0.071;
  EXPECT_NO_THROW(MakeController()->LoadConfig(lockstep_poll)) << "not read under lockstep";
  // free_run writes on the same grid: a period off the tick grid is accepted there too.
  YAML::Node free_run = FreeRunConfig();
  free_run["mpc"]["period_nodes"] = 1;
  EXPECT_NO_THROW(MakeController()->LoadConfig(free_run)) << "a free-run period of 17.5 ticks";
  // Pass control: the shipped values parse, and L = 0 means the period.
  const auto parsed = ParseLocomotionControllerConfig(LockstepConfig());
  EXPECT_TRUE(parsed.mpc.lockstep);
  EXPECT_EQ(parsed.mpc.delivery_ticks, 0);
  EXPECT_EQ(parsed.mpc.wait_timeout_s, 2.0);
  EXPECT_EQ(parsed.mpc.poll_period_s, 0.002);
  EXPECT_FALSE(ParseLocomotionControllerConfig(MpcConfig()).mpc.lockstep)
      << "the shipped mode is free_run";
}

// ── The tick ────────────────────────────────────────────────────────────────

// MpcGridTick: with a period of N whole ticks the grid is every N-th tick.
TEST(MpcGridTick, AWholeTickPeriodIsEveryNthTick) {
  for (const std::uint64_t n : {1U, 2U, 17U, 35U}) {
    for (std::uint64_t e = 0; e < 4 * n + 3; ++e) {
      EXPECT_EQ(integrated_bringup::MpcGridTick(e, n * 2'000'000U, 2'000'000U), e % n == 0)
          << "N " << n << " tick " << e;
    }
  }
}

// Off the tick grid, trigger k is the first tick at or after k periods: the
// intervals are ⌊N⌋ or ⌈N⌉ ticks and the lateness stays under one tick.
TEST(MpcGridTick, AFractionalPeriodTriggersOnTheFirstTickAtOrAfterEachPeriod) {
  constexpr std::uint64_t kTick = 2'000'000U;
  for (const std::uint64_t period : {35'000'000U, 3'000'000U, 33'333'333U, 2'000'001U}) {
    std::uint64_t k = 0;
    std::uint64_t last = 0;
    for (std::uint64_t e = 0; e < 5000; ++e) {
      if (!integrated_bringup::MpcGridTick(e, period, kTick)) {
        continue;
      }
      ASSERT_GE(e * kTick, k * period) << "period " << period << " trigger " << k;
      EXPECT_LT(e * kTick - k * period, kTick) << "period " << period << " trigger " << k;
      if (k > 0) {
        const std::uint64_t gap = e - last;
        EXPECT_TRUE(gap == period / kTick || gap == period / kTick + 1)
            << "period " << period << " gap " << gap;
      }
      last = e;
      ++k;
    }
    EXPECT_GE(k, 100U);
  }
}

// A lock-step period of 17.5 ticks: triggers 17 or 18 ticks apart, 35 ticks
// over any two, each plan delivered L ticks after its state.
TEST_F(LocomotionMpcLockstepTest, APeriodOffTheTickGridTriggersOnAlternatingIntervals) {
  YAML::Node cfg = LockstepConfig();
  cfg["mpc"]["period_nodes"] = 1;
  Configure(cfg, SimSyncedNode(), "test_locomotion_mpc_lockstep");
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  Activate();
  MakeStanding();
  n_ = ctrl_->MpcGridTicks();
  l_ = ctrl_->MpcDeliveryTicks();
  ASSERT_EQ(n_, 17);
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  plan_before_ = ctrl_->LastDiag().plan_id;
  std::vector<std::uint64_t> triggers;
  std::uint64_t last_plan = plan_before_;
  int plans = 0;
  for (int i = 0; i < 200; ++i) {
    const Row r = Record();
    if (r.trigger_tick != 0 && (triggers.empty() || triggers.back() != r.trigger_tick)) {
      triggers.push_back(r.trigger_tick);
    }
    if (r.plan_id != 0 && r.plan_id != last_plan) {
      EXPECT_EQ(r.policy_age_us, static_cast<double>(l_ * kTickUs)) << "tick " << r.tick;
      last_plan = r.plan_id;
      ++plans;
    }
  }
  ASSERT_GE(triggers.size(), 6U);
  for (std::size_t i = 1; i < triggers.size(); ++i) {
    const std::uint64_t gap = triggers[i] - triggers[i - 1];
    EXPECT_TRUE(gap == 17U || gap == 18U) << "trigger " << i << " gap " << gap;
    if (i >= 2) {
      EXPECT_EQ(triggers[i] - triggers[i - 2], 35U) << "two periods are 35 ticks";
    }
  }
  EXPECT_GE(plans, 4);
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U);
}

TEST_F(LocomotionMpcLockstepTest, APlanArrivesExactlyLTicksAfterItsStateAndTriggersAreNTicksApart) {
  BringUpLockstep();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  const std::vector<Row> rows = Ticks(static_cast<int>(4 * n_));
  ExpectLockstepInvariants(rows);
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U);
  EXPECT_GE(ctrl_->LastDiag().mpc_wait_count, 4U);
  EXPECT_EQ(ctrl_->MpcChannel().IgnoredRequests(), 0U);
  EXPECT_EQ(ctrl_->MpcManager().SupersededPendingCount(), 0U);
}

// The delivery tick holds the loop until the plan is there, so trigger tick to
// delivery tick (L later) spans at least the solve's time. Wall time on both
// sides: a slower tick only lengthens the span; not waiting ends it far short.
TEST_F(LocomotionMpcLockstepTest, ASlowSolveChangesTheWaitNotTheTiming) {
  BringUpLockstep();
  constexpr int kSolveUs = 30000;  // 15 ticks of solve: the tick waits for it
  stub_->sleep_us = kSolveUs;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  plan_before_ = ctrl_->LastDiag().plan_id;
  std::vector<Row> rows;
  std::vector<std::chrono::steady_clock::time_point> begin;
  std::vector<std::chrono::steady_clock::time_point> end;
  for (int i = 0; i < 3 * n_; ++i) {
    begin.push_back(std::chrono::steady_clock::now());
    rows.push_back(Record());
    end.push_back(std::chrono::steady_clock::now());
  }
  ExpectLockstepInvariants(rows);
  int judged = 0;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    if (rows[i].trigger_tick != rows[i].tick) {
      continue;  // not a trigger tick
    }
    for (std::size_t j = i + 1; j < rows.size(); ++j) {
      if (rows[j].tick != rows[i].tick + static_cast<std::uint64_t>(l_)) {
        continue;
      }
      const double span_us = std::chrono::duration<double, std::micro>(end[j] - begin[i]).count();
      EXPECT_GE(span_us, static_cast<double>(kSolveUs)) << "trigger tick " << rows[i].tick;
      EXPECT_GT(rows[j].wait_us, 0.0) << "delivery tick " << rows[j].tick;
      ++judged;
    }
  }
  EXPECT_GE(judged, 2) << "the delivery ticks waited for the solve";
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U);
  EXPECT_EQ(ctrl_->Source(), Source::kStand);
}

TEST_F(LocomotionMpcLockstepTest, AWaitPastTheTimeoutLatchesTheFault) {
  BringUpLockstep(LockstepConfig(/*wait_timeout_s=*/0.05));
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  stub_->sleep_us = 300000;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kFault; }, 5s));
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kMpcWait);
  EXPECT_EQ(LastMode(), LocomotionDiagLogPod::Mode::kFault);
}

// The overrun under lock-step is a wait that held the tick past its period. (The
// rig ticks without waiting, so even a quick solve may hold one on a loaded
// host: count against each row's own wait, not zero.)
TEST_F(LocomotionMpcLockstepTest, AWaitThatHeldTheTickPastItsPeriodIsTheOverrun) {
  BringUpLockstep();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  const std::uint64_t before = Access::Overruns(*ctrl_);
  std::vector<Row> rows = Ticks(static_cast<int>(2 * n_));
  stub_->sleep_us = 30000;  // 15 ticks of solve: every delivery tick waits for it
  const std::vector<Row> slow = Ticks(static_cast<int>(3 * n_));
  rows.insert(rows.end(), slow.begin(), slow.end());
  std::uint64_t held = 0;
  std::uint64_t slow_held = 0;
  for (const Row& r : rows) {
    held += r.wait_us > static_cast<double>(kTickUs) ? 1U : 0U;
  }
  for (const Row& r : slow) {
    slow_held += r.wait_us > static_cast<double>(kTickUs) ? 1U : 0U;
  }
  ASSERT_GE(slow_held, 2U) << "the slow solves held the tick";
  EXPECT_EQ(Access::Overruns(*ctrl_) - before, held) << "one per wait that held the tick";
  EXPECT_EQ(Access::WaitTimeouts(*ctrl_), 0U);
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U);
}

// The RT tick cannot log the timeout it latches; the 1 Hz timer names it once.
TEST_F(LocomotionMpcLockstepTest, AWaitTimeoutIsNamedOnceByTheTimerAndForgottenWithTheThread) {
  BringUpLockstep(LockstepConfig(/*wait_timeout_s=*/0.05));
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  stub_->sleep_us = 300000;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kFault; }, 5s));
  ASSERT_EQ(Access::WaitTimeouts(*ctrl_), 1U);
  EXPECT_GE(Access::LastTimeoutWaitNs(*ctrl_), 50'000'000U);
  EXPECT_EQ(Access::LastTimeoutTriggerTick(*ctrl_), ctrl_->LastDiag().mpc_trigger_tick)
      << "the timed-out solve's trigger tick";
  EXPECT_TRUE(Access::LastTimeoutLatched(*ctrl_)) << "nothing else was latched";
  EXPECT_GE(Access::Overruns(*ctrl_), 1U) << "a timeout held the tick too";
  EXPECT_EQ(Access::TimeoutsReported(*ctrl_), 0U);
  Access::LogMpcTick(*ctrl_);
  EXPECT_EQ(Access::TimeoutsReported(*ctrl_), 1U) << "named";
  TickFor(5);  // the latched fault waits for nothing more
  EXPECT_EQ(Access::WaitTimeouts(*ctrl_), 1U);
  Deactivate();  // the MPC paused: the line does not depend on it running
  ASSERT_EQ(ctrl_->on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  EXPECT_EQ(Access::TimeoutsReported(*ctrl_), 0U) << "a later thread's first timeout is named";
  stub_ = nullptr;
}

TEST_F(LocomotionMpcLockstepTest, ARequestBehindATimedOutSolveAfterAResetIsAnOverrun) {
  // A timeout clears the outstanding flag while the solve goes on; after the
  // reset the next grid request lands behind it and is coalesced — late, never
  // waited on.
  BringUpLockstep(LockstepConfig(/*wait_timeout_s=*/0.05));
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  stub_->sleep_us = 1'500'000;  // outlives the timeout, the reset and a grid period
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kFault; }, 5s));
  ASSERT_EQ(Access::WaitTimeouts(*ctrl_), 1U);
  const std::uint64_t before = Access::Overruns(*ctrl_);
  const std::uint64_t trigger = ctrl_->LastDiag().mpc_trigger_tick;
  ctrl_->ResetFault();
  ASSERT_TRUE(TickUntil([this, trigger] { return ctrl_->LastDiag().mpc_trigger_tick != trigger; }))
      << "no request after the reset";
  EXPECT_EQ(Access::Overruns(*ctrl_), before + 1U) << "the request behind the timed-out solve";
  // The stub is still inside its solve; the fixture's teardown joins it.
}

TEST_F(LocomotionMpcLockstepTest, ADeactivationReleasesATickWaitingOnTheSolve) {
  BringUpLockstep(LockstepConfig(/*wait_timeout_s=*/5.0));
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  stub_->sleep_us = 600000;  // a solve the wait would sit on for 0.6 s
  std::atomic<bool> stop{false};
  std::thread ticker([this, &stop] {
    // Ticks until told to stop — the one inside the wait when the stop comes
    // is the last (no tick runs on the deactivated controller).
    for (std::int64_t i = 0; i < n_ + 2 && !stop.load(std::memory_order_acquire); ++i) {
      static_cast<void>(Tick());
    }
  });
  std::this_thread::sleep_for(100ms);  // the ticker is inside the wait by now
  stop.store(true, std::memory_order_release);
  const auto t0 = std::chrono::steady_clock::now();
  Deactivate();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms) << "the deactivation did not wait";
  ticker.join();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 1s) << "the tick was released";
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U) << "cancelled, not timed out";
  // The stub is still inside its 0.6 s solve; the fixture's teardown joins it.
}

TEST_F(LocomotionMpcLockstepTest, AStaleTickOnTheGridSkipsTheTriggerAndKeepsTheGrid) {
  BringUpLockstep();
  ASSERT_NO_FATAL_FAILURE(ExpectAStaleGridTickKeepsTheGrid());
}

// ── The command filter on the tick ──────────────────────────────────────────

/// A Twist straight into the subscription's slot (as the executor would).
void SendTwist(LocomotionController& ctrl, double v_x) {
  geometry_msgs::msg::Twist twist;
  twist.linear.x = v_x;
  integrated_bringup::LocomotionControllerTestAccess::OnTwist(ctrl, twist);
}

// The filter steps every K = tick rate / sample_rate_hz ticks on the RT tick,
// its input's age on the tick clock: a command decays after t_stale of ticks
// without a message, however fast they run on the wall clock.
TEST_F(LocomotionMpcLockstepTest, TheCommandFilterStepsOnTheTickClock) {
  BringUpLockstep();
  ASSERT_TRUE(ctrl_->VelocityCommandSubscribed());
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  const auto seq0 = ctrl_->LastCommand().sequence;
  const auto planner0 = stub_->horizon_command_sequence.load();
  // A publisher at 20 Hz of ticks (every 25 ticks) for a second of ticks —
  // well past the Bessel settling, never stale.
  const int kTicks = 500;
  for (int i = 0; i < kTicks; ++i) {
    if (i % 25 == 0) {
      SendTwist(*ctrl_, 0.3);
    }
    static_cast<void>(Tick());
  }
  const auto cmd = ctrl_->LastCommand();
  EXPECT_EQ(cmd.sequence - seq0, static_cast<std::uint64_t>(kTicks / 5)) << "one step per 5 ticks";
  EXPECT_TRUE(cmd.valid);
  EXPECT_TRUE(cmd.fresh);
  EXPECT_NEAR(cmd.v_x, 0.3, 0.02) << "the Bessel stage settled on the command";
  EXPECT_EQ(cmd.nonfinite_count, 0U);
  // The planner read the filter's output on the trigger ticks: its command
  // sequence is a step's, no later than the last trigger.
  const auto planner_seq = stub_->horizon_command_sequence.load();
  EXPECT_GT(planner_seq, planner0);
  EXPECT_LE(planner_seq, cmd.sequence);
  EXPECT_GE(planner_seq + static_cast<std::uint64_t>(n_ / 5) + 1, cmd.sequence)
      << "no older than the last trigger's step";
  EXPECT_NEAR(stub_->horizon_base_vx.load(), cmd.v_x, 0.02);

  // No message for t_stale (0.5 s) of ticks, then the Bessel decay (another
  // half second of ticks) — a few wall milliseconds in all.
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 700; ++i) {
    static_cast<void>(Tick());
  }
  const auto wall_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
          .count();
  const auto stale = ctrl_->LastCommand();
  EXPECT_FALSE(stale.fresh) << "stale on the tick clock after " << wall_ms << " wall ms";
  EXPECT_GT(stale.stale_count, 0U);
  EXPECT_NEAR(stale.v_x, 0.0, 1e-3) << "decayed to rest";
  EXPECT_TRUE(stale.valid);
}

// mpc.activation_height: measured — the activation's first latch puts the
// command at the height the robot stands at. Moving the base moves the soles
// with it, so the height over them is posture: both legs bent a little further
// stands lower.
void Crouch(rtc::ControllerState& state, double by) {
  auto& body = state.devices[kBody];
  for (int c = 0; c < 12; ++c) {
    body.positions[static_cast<std::size_t>(c)] *= 1.0 + by;
  }
}

YAML::Node MeasuredHeightConfig() {
  YAML::Node cfg = LockstepConfig();
  cfg["mpc"]["activation_height"] = "measured";
  return cfg;
}

TEST_F(LocomotionMpcLockstepTest, TheActivationHeightKeyIsChecked) {
  ExpectRefused(
      LockstepConfig(), [](YAML::Node& c) { c["mpc"]["activation_height"] = "latched"; },
      "unknown source");
  ExpectRefused(
      LockstepConfig(), [](YAML::Node& c) { c["mpc"]["activation_height"] = YAML::Node(); },
      "no value");
  YAML::Node absent = LockstepConfig();
  absent["mpc"].remove("activation_height");
  EXPECT_FALSE(ParseLocomotionControllerConfig(absent).mpc.activation_height_measured)
      << "absent = config";
  YAML::Node config = LockstepConfig();
  config["mpc"]["activation_height"] = "config";
  EXPECT_FALSE(ParseLocomotionControllerConfig(config).mpc.activation_height_measured);
  EXPECT_TRUE(
      ParseLocomotionControllerConfig(MeasuredHeightConfig()).mpc.activation_height_measured);
}

TEST_F(LocomotionMpcLockstepTest, AConfiguredActivationHeightIsTheCommandsBaseHeight) {
  YAML::Node cfg = LockstepConfig();
  cfg["mpc"]["activation_height"] = "config";
  BringUpLockstep(cfg);
  const double configured = cfg["command"]["base_height"].as<double>();
  ASSERT_NE(HeightOverSoles(), configured) << "the rig stands elsewhere";
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  EXPECT_EQ(ctrl_->LastCommand().base_height, configured);
  EXPECT_EQ(ctrl_->LastDiag().cmd_h, configured);
}

TEST_F(LocomotionMpcLockstepTest, AMeasuredActivationHeightIsWhereTheRobotStands) {
  const YAML::Node cfg = MeasuredHeightConfig();
  BringUpLockstep(cfg);
  const double stands = HeightOverSoles();
  ASSERT_NE(stands, cfg["command"]["base_height"].as<double>());
  ASSERT_GT(stands, cfg["command"]["h_min"].as<double>());
  ASSERT_LT(stands, cfg["command"]["h_max"].as<double>());
  EXPECT_EQ(ctrl_->LastCommand().base_height, cfg["command"]["base_height"].as<double>())
      << "before the first tick: the activation's reset";
  static_cast<void>(Tick());  // the latch
  EXPECT_EQ(ctrl_->LastCommand().base_height, stands);
  EXPECT_EQ(ctrl_->LastCommand().sequence, 0U) << "a reset, not a step";
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  EXPECT_EQ(ctrl_->LastCommand().base_height, stands) << "the steps keep it";
  EXPECT_EQ(ctrl_->LastDiag().cmd_h, stands);
}

// Only the activation's latch: an E-STOP edge restarts the reference with the
// robot elsewhere and the commanded height stays.
TEST_F(LocomotionMpcLockstepTest, ALaterLatchKeepsTheCommandedHeight) {
  BringUpLockstep(MeasuredHeightConfig());
  const double stands = HeightOverSoles();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  ctrl_->TriggerEstop();
  static_cast<void>(Tick());
  Crouch(state_, 0.05);
  ASSERT_GT(std::abs(HeightOverSoles() - stands), 1e-3) << "the rig stands elsewhere now";
  ctrl_->ClearEstop();
  for (int i = 0; i < 2 * static_cast<int>(n_); ++i) {
    static_cast<void>(Tick());
  }
  EXPECT_EQ(ctrl_->LastCommand().base_height, stands);
}

TEST_F(LocomotionMpcLockstepTest, AMeasuredActivationHeightIsClampedIntoTheCommandRange) {
  YAML::Node cfg = MeasuredHeightConfig();
  cfg["command"]["h_max"] = 0.76;  // under where the rig stands over its soles
  cfg["command"]["base_height"] = 0.75;
  BringUpLockstep(cfg);
  ASSERT_GT(HeightOverSoles(), 0.76);
  static_cast<void>(Tick());
  EXPECT_EQ(ctrl_->LastCommand().base_height, 0.76);
}

// A second activation latches again, at where the robot stands then.
TEST_F(LocomotionMpcLockstepTest, EachActivationLatchesItsOwnHeight) {
  BringUpLockstep(MeasuredHeightConfig());
  const double first = HeightOverSoles();
  static_cast<void>(Tick());
  ASSERT_EQ(ctrl_->LastCommand().base_height, first);
  Deactivate();
  Crouch(state_, 0.05);
  const double second = HeightOverSoles();
  ASSERT_GT(std::abs(second - first), 1e-3);
  Activate();
  static_cast<void>(Tick());
  EXPECT_NEAR(ctrl_->LastCommand().base_height, second, 1e-12);
}

// The height is over the soles: standing on a surface 0.3 m up (or with the
// estimator's world origin elsewhere) latches the same command.
TEST_F(LocomotionMpcLockstepTest, AMeasuredActivationHeightIsOverTheSolesNotOverTheWorldOrigin) {
  const YAML::Node cfg = MeasuredHeightConfig();
  BringUpLockstep(cfg);
  const double stands = HeightOverSoles();
  state_.devices[kBody].base_pose[2] += 0.3;
  ASSERT_GT(state_.devices[kBody].base_pose[2], cfg["command"]["h_max"].as<double>())
      << "the world height alone would clamp";
  static_cast<void>(Tick());
  EXPECT_NEAR(ctrl_->LastCommand().base_height, stands, 1e-12);
}

TEST_F(LocomotionMpcLockstepTest, ACommandRateOffTheTickGridIsRefusedUnderLockstep) {
  YAML::Node cfg = LockstepConfig();
  cfg["command"]["sample_rate_hz"] = 300.0;  // 500 / 300 ticks a step
  auto ctrl = MakeController();
  EXPECT_THROW(ctrl->LoadConfig(cfg), std::invalid_argument);
  YAML::Node free_run = MpcConfig();
  free_run["command"]["sample_rate_hz"] = 300.0;
  auto other = MakeController();
  EXPECT_NO_THROW(other->LoadConfig(free_run)) << "the wall timer takes any rate";
}

// Control: free-run publishes on the wall clock and the rig's ticks are
// immediate, so a plan's age at its first row is whatever the race gave.
TEST_F(LocomotionMpcLockstepTest, FreeRunPlansDoNotArriveAtTheDeliveryAge) {
  YAML::Node cfg = FreeRunConfig();
  Configure(cfg, SimSyncedNode(), "test_locomotion_mpc_free_run");
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  Activate();
  MakeStanding();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  int plans = 0;
  int at_delivery_age = 0;
  std::uint64_t last_plan = 0;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (plans < 10 && std::chrono::steady_clock::now() < deadline) {
    static_cast<void>(Tick());
    const auto& d = ctrl_->LastDiag();
    if (d.plan_id != 0 && d.plan_id != last_plan) {
      last_plan = d.plan_id;
      ++plans;
      at_delivery_age += d.policy_age_us == 35.0 * kTickUs ? 1 : 0;
    }
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_GE(plans, 5);
  EXPECT_LT(at_delivery_age * 10, plans * 9) << "free-run ages are not the delivery's";
  EXPECT_FALSE(ctrl_->LastDiag().mpc_sync_lockstep);
}

// ── free_run: the same grid, no wait ────────────────────────────────────────

class LocomotionMpcFreeRunGridTest : public LocomotionMpcLockstepTest {
 protected:
  void BringUpFreeRun() {
    YAML::Node cfg = FreeRunConfig();
    Configure(cfg, SimSyncedNode(), "test_locomotion_mpc_free_run_grid");
    ASSERT_FALSE(ctrl_->MpcLockstep());
    stub_ = SpawnStandingStub(*ctrl_);
    ASSERT_NE(stub_, nullptr);
    Activate();
    MakeStanding();
    n_ = ctrl_->MpcGridTicks();
    ASSERT_EQ(n_, 35) << "the grid in either mode";
  }

  /// Rows at about the wall rate of the robot's ticks, so a solve has time to
  /// land between two grid ticks.
  std::vector<Row> PacedTicks(int count) {
    std::vector<Row> rows;
    for (int i = 0; i < count; ++i) {
      rows.push_back(Record());
      std::this_thread::sleep_for(1ms);
    }
    return rows;
  }
};

// The MPC thread polls on its own timer (no channel, so nothing else can have
// produced a plan). The slow half (solves longer than a period) is what tells a
// grid-only write from a write on every tick.
TEST_F(LocomotionMpcFreeRunGridTest, EveryPlanIsObservedOnAGridTickAndTheTickNeverWaits) {
  BringUpFreeRun();
  EXPECT_FALSE(ctrl_->MpcChannel().Opened()) << "a free run has no trigger channel";
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  ASSERT_NE(ctrl_->MpcThread(), nullptr);
  const std::uint64_t missed = ctrl_->MpcThread()->MissedStates();
  std::uint64_t last_plan = ctrl_->LastDiag().plan_id;  // in force before the rows: not judged
  std::vector<Row> rows = PacedTicks(static_cast<int>(4 * n_));
  stub_->sleep_us = 60000;  // longer than a period of paced rows
  const std::vector<Row> slow = PacedTicks(static_cast<int>(10 * n_));
  stub_->sleep_us = 0;
  rows.insert(rows.end(), slow.begin(), slow.end());
  std::vector<std::uint64_t> triggers;
  int plans = 0;
  for (const Row& r : rows) {
    if (r.trigger_tick != 0 && (triggers.empty() || r.trigger_tick != triggers.back())) {
      triggers.push_back(r.trigger_tick);
    }
    EXPECT_EQ(r.wait_us, 0.0) << "tick " << r.tick;
  }
  ASSERT_GE(triggers.size(), 4U);
  for (std::size_t i = 1; i < triggers.size(); ++i) {
    EXPECT_EQ(triggers[i] - triggers[i - 1], static_cast<std::uint64_t>(n_));
  }
  for (const Row& r : rows) {
    if (r.plan_id == 0 || r.plan_id == last_plan) {
      continue;
    }
    last_plan = r.plan_id;
    ++plans;
    // The plan's observation: its first row's tick less its age, in ticks.
    const double age_ticks = r.policy_age_us / static_cast<double>(kTickUs);
    ASSERT_EQ(age_ticks, std::round(age_ticks)) << "tick " << r.tick;
    const auto observed = static_cast<std::int64_t>(r.tick) - static_cast<std::int64_t>(age_ticks);
    EXPECT_EQ((observed - static_cast<std::int64_t>(triggers.front())) % n_, 0)
        << "plan " << r.plan_id << " observed at tick " << observed << ", off the grid";
  }
  EXPECT_GE(plans, 6) << "too few plans to judge";
  EXPECT_GT(ctrl_->MpcThread()->MissedStates(), missed) << "the slow half overran";
  EXPECT_EQ(ctrl_->LastDiag().mpc_wait_count, 0U);
  EXPECT_EQ(ctrl_->LastDiag().fault_count, 0U);

  Deactivate();
  EXPECT_FALSE(ctrl_->MpcChannel().Opened());
}

TEST_F(LocomotionMpcFreeRunGridTest, ASolveLongerThanThePeriodMissesTheStatesBehindIt) {
  BringUpFreeRun();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kStand; }));
  ASSERT_NE(ctrl_->MpcThread(), nullptr);
  const std::uint64_t missed = ctrl_->MpcThread()->MissedStates();
  stub_->sleep_us = 1000000;  // far longer than the rows below take
  const auto t0 = std::chrono::steady_clock::now();
  const std::vector<Row> rows = Ticks(static_cast<int>(4 * n_));
  // The rows ran four grid ticks while one solve slept: the tick did not wait
  // for it (the 1 s would show).
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 800ms) << "the tick waited for the solve";
  for (const Row& r : rows) {
    EXPECT_EQ(r.wait_us, 0.0) << "tick " << r.tick;
  }
  stub_->sleep_us = 0;
  // The thread counts the states it never saw when it takes the next one.
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (ctrl_->MpcThread()->MissedStates() < missed + 1U &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_GE(ctrl_->MpcThread()->MissedStates(), missed + 1U);
}

TEST_F(LocomotionMpcFreeRunGridTest, AStaleTickOnTheGridSkipsTheTriggerAndKeepsTheGrid) {
  BringUpFreeRun();
  ASSERT_NO_FATAL_FAILURE(ExpectAStaleGridTickKeepsTheGrid());
}

}  // namespace
