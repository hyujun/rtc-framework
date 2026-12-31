/// @file test_mpc_thread_publish.cpp
/// @brief The MPC thread's publish rules and its overrun count, on a stub
///        handler (no solver): a solve past the deadline (every solve,
///        converged or not) and a budget-exhausted solve whose consumed
///        segment is over the tolerance are not published and not counted
///        as failures; a converged solve within the deadline is always
///        published; both rules are off by default; a solve that started
///        cold is published only once converged; an overrun is one count,
///        failed solve or not. With `require_fresh_state`, a snapshot is
///        solved once, always; the phase manager's time is the snapshot's stamp, re-anchored where
///        it left off on a new state epoch or a stamp that went back.
///
/// The model is the generic Panda fixture (the thread runs forward
/// kinematics every tick); nothing here solves an OCP.

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>
#pragma GCC diagnostic pop

#include "rtc_base/testing/wait_until.hpp"
#include "rtc_mpc/comm/triple_buffer.hpp"
#include "rtc_mpc/handler/mpc_handler_base.hpp"
#include "rtc_mpc/manager/mpc_solution_manager.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/phase/phase_manager_base.hpp"
#include "rtc_mpc/thread/handler_mpc_thread.hpp"
#include "rtc_mpc/thread/solve_trigger_channel.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"
#include "test_utils/panda_fixture.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <thread>

namespace {

using rtc::mpc::HandlerMPCThread;
using rtc::mpc::MPCSolution;
using rtc::mpc::MPCSolveError;
using rtc::mpc::MPCSolverConfig;
using rtc::mpc::MPCStateSnapshot;
using rtc::mpc::PhaseContext;
using namespace std::chrono_literals;

constexpr int kStubHorizon = 10;
constexpr double kStubDt = 0.035;

/// A handler that solves nothing: each `Solve` sleeps, then packs a finite
/// solution whose status, cold flag and per-node residuals the test sets.
class StubHandler final : public rtc::mpc::MPCHandlerBase {
 public:
  StubHandler(int nq, int nv, MPCSolverConfig cfg) : nq_(nq), nv_(nv), cfg_(cfg) {}

  rtc::mpc::MPCInitError Init(const MPCSolverConfig&, const rtc::mpc::RobotModelHandler&,
                              const rtc::mpc::OCPLimits&, const PhaseContext&) noexcept override {
    return rtc::mpc::MPCInitError::kNoError;
  }

  MPCSolveError Solve(const PhaseContext&, const MPCStateSnapshot& state,
                      MPCSolution& out) noexcept override {
    last_sequence.store(state.sequence);
    entered.fetch_add(1);
    while (hold.load()) {
      std::this_thread::sleep_for(200us);
    }
    std::this_thread::sleep_for(std::chrono::microseconds(sleep_us.load()));
    calls.fetch_add(1);
    if (error.load() != 0) {
      return static_cast<MPCSolveError>(error.load());
    }
    out.horizon_length = kStubHorizon;
    out.dt_node = kStubDt;
    out.nq = nq_;
    out.nv = nv_;
    out.nu = nv_;
    out.nx = nq_ + nv_;
    out.ndx = 2 * nv_;
    rtc::mpc::MarkSolved(out, converged.load());
    out.cold_start = cold.load();
    for (std::size_t k = 0; k < out.node_prim_inf.size(); ++k) {
      out.node_prim_inf[k] = static_cast<int>(k) < big_from.load() ? small_residual.load() : 5.0;
    }
    return MPCSolveError::kNoError;
  }

  /// The continuation: counted; `refine_fixes` brings every residual under
  /// the tolerance, `refine_error` fails it.
  MPCSolveError Refine(const PhaseContext&, const MPCStateSnapshot&,
                       MPCSolution& out) noexcept override {
    refines.fetch_add(1);
    if (refine_error.load() != 0) {
      return static_cast<MPCSolveError>(refine_error.load());
    }
    if (refine_fixes.load()) {
      out.node_prim_inf.fill(small_residual.load());
    }
    return MPCSolveError::kNoError;
  }

  [[nodiscard]] bool Initialised() const noexcept override { return true; }

  [[nodiscard]] const MPCSolverConfig& solver_config() const noexcept override { return cfg_; }

  [[nodiscard]] std::string_view ocp_type() const noexcept override { return "stub"; }

  [[nodiscard]] int horizon_length() const noexcept override { return kStubHorizon; }

  [[nodiscard]] int nq() const noexcept override { return nq_; }

  [[nodiscard]] int nv() const noexcept override { return nv_; }

  [[nodiscard]] int nu() const noexcept override { return nv_; }

  [[nodiscard]] int n_contact_vars() const noexcept override { return 0; }

  void SeedWarmStart(const MPCSolution&) noexcept override { seeds.fetch_add(1); }

  std::atomic<int> sleep_us{0};
  std::atomic<bool> converged{false};
  std::atomic<bool> cold{false};
  std::atomic<int> error{0};  ///< an MPCSolveError to return instead of a solution
  std::atomic<int> big_from{kStubHorizon + 1};  ///< first node with residual 5.0
  std::atomic<double> small_residual{0.01};
  std::atomic<std::uint64_t> calls{0};
  std::atomic<std::uint64_t> seeds{0};
  std::atomic<std::uint64_t> refines{0};        ///< `Refine` calls
  std::atomic<bool> refine_fixes{false};        ///< a `Refine` leaves every residual small
  std::atomic<int> refine_error{0};             ///< an MPCSolveError a `Refine` returns
  std::atomic<bool> hold{false};                ///< a solve stays inside until cleared
  std::atomic<std::uint64_t> entered{0};        ///< solves begun (calls counts the ended)
  std::atomic<std::uint64_t> last_sequence{0};  ///< the state the last begun solve read

 private:
  int nq_;
  int nv_;
  MPCSolverConfig cfg_;
};

/// A phase manager whose context always names the stub handler's type.
class StubPhaseManager final : public rtc::mpc::PhaseManagerBase {
 public:
  StubPhaseManager() = default;

  void Init(const YAML::Node&) override {}

  PhaseContext Update(const Eigen::VectorXd&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                      const pinocchio::SE3&, double) override {
    PhaseContext ctx;
    ctx.ocp_type = "stub";
    return ctx;
  }

  void SetTaskTarget(const YAML::Node&) override {}

  [[nodiscard]] int CurrentPhaseId() const override { return 0; }

  [[nodiscard]] std::string CurrentPhaseName() const override { return {}; }

  void ForcePhase(int) override {}
};

/// A stub phase manager that records the snapshot stamp, sequence and the
/// time it was handed on each tick (loop thread writes, the test reads after
/// a matching `count` load).
class RecordingPhaseManager final : public rtc::mpc::PhaseManagerBase {
 public:
  struct Tick {
    std::uint64_t stamp{0};
    std::uint64_t sequence{0};
    double t{0.0};
  };

  static constexpr std::size_t kCapacity = 4096;

  void Init(const YAML::Node&) override {}

  PhaseContext Update(const MPCStateSnapshot& state, const Eigen::VectorXd&, const Eigen::VectorXd&,
                      const Eigen::VectorXd&, const pinocchio::SE3&, double t) override {
    const std::size_t i = count.load(std::memory_order_relaxed);
    if (i < kCapacity) {
      ticks[i] = Tick{state.timestamp_ns, state.sequence, t};
      count.store(i + 1, std::memory_order_release);
    }
    PhaseContext ctx;
    ctx.ocp_type = "stub";
    return ctx;
  }

  PhaseContext Update(const Eigen::VectorXd&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                      const pinocchio::SE3&, double) override {
    PhaseContext ctx;
    ctx.ocp_type = "stub";
    return ctx;
  }

  void SetTaskTarget(const YAML::Node&) override {}

  [[nodiscard]] int CurrentPhaseId() const override { return 0; }

  [[nodiscard]] std::string CurrentPhaseName() const override { return {}; }

  void ForcePhase(int) override {}

  /// @return the time handed with the last tick that saw @p sequence, or
  ///         NaN when none did yet.
  [[nodiscard]] double TimeOf(std::uint64_t sequence) const {
    const std::size_t n = count.load(std::memory_order_acquire);
    double t = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t i = 0; i < n; ++i) {
      if (ticks[i].sequence == sequence) {
        t = ticks[i].t;
      }
    }
    return t;
  }

  std::array<Tick, kCapacity> ticks{};
  std::atomic<std::size_t> count{0};
};

class MpcThreadPublishTest : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!std::filesystem::exists(rtc::mpc::test_utils::kPandaUrdf)) {
      GTEST_SKIP() << "Panda URDF not installed — run ./install.sh verify";
    }
    pinocchio::urdf::buildModel(rtc::mpc::test_utils::kPandaUrdf, model_);
    ASSERT_EQ(model_handler_.Init(model_, YAML::Load(rtc::mpc::test_utils::kPandaTwoFingerYaml)),
              rtc::mpc::RobotModelInitError::kNoError);
    YAML::Node mgr_cfg;
    mgr_cfg["enabled"] = true;
    mgr_.Init(mgr_cfg, model_handler_.nq(), model_handler_.nv(), 0);
    mgr_.WriteState(pinocchio::neutral(model_), Eigen::VectorXd::Zero(model_handler_.nv()), 0);
  }

  /// Start a thread at @p hz over a stub handler with @p cfg; returns the stub.
  StubHandler* Start(HandlerMPCThread& thread, const MPCSolverConfig& cfg, double hz) {
    auto stub = std::make_unique<StubHandler>(model_handler_.nq(), model_handler_.nv(), cfg);
    StubHandler* raw = stub.get();
    thread.Configure(model_handler_, std::move(stub), std::make_unique<StubPhaseManager>());
    rtc::mpc::MpcThreadLaunchConfig launch{};
    launch.main.cpu_core = -1;
    launch.main.sched_policy = 0;
    launch.target_frequency_hz = hz;
    thread.Init(mgr_, launch);
    return raw;
  }

  /// Start a thread on an external trigger (@p channel, nominal 20 Hz) over a
  /// stub handler with @p cfg; returns the stub.
  StubHandler* StartExternal(HandlerMPCThread& thread, const MPCSolverConfig& cfg,
                             rtc::mpc::SolveTriggerChannel& channel, bool consumer_waits = true) {
    auto stub = std::make_unique<StubHandler>(model_handler_.nq(), model_handler_.nv(), cfg);
    StubHandler* raw = stub.get();
    thread.Configure(model_handler_, std::move(stub), std::make_unique<StubPhaseManager>());
    rtc::mpc::MpcThreadLaunchConfig launch{};
    launch.main.cpu_core = -1;
    launch.main.sched_policy = 0;
    launch.target_frequency_hz = 20.0;
    launch.trigger = rtc::mpc::SolveTrigger::kExternal;
    launch.channel = &channel;
    launch.consumer_waits = consumer_waits;
    thread.Init(mgr_, launch);
    return raw;
  }

  /// Start a polling thread (@p poll_hz schedule, nominal solve period 70 ms)
  /// over a stub handler with @p cfg; returns the stub.
  StubHandler* StartPolling(HandlerMPCThread& thread, const MPCSolverConfig& cfg, double poll_hz) {
    auto stub = std::make_unique<StubHandler>(model_handler_.nq(), model_handler_.nv(), cfg);
    StubHandler* raw = stub.get();
    thread.Configure(model_handler_, std::move(stub), std::make_unique<StubPhaseManager>());
    rtc::mpc::MpcThreadLaunchConfig launch{};
    launch.main.cpu_core = -1;
    launch.main.sched_policy = 0;
    launch.target_frequency_hz = 1.0 / 0.070;
    launch.poll_frequency_hz = poll_hz;
    thread.Init(mgr_, launch);
    return raw;
  }

  /// The timing samples the thread has pushed since the last call.
  static std::size_t DrainTiming(HandlerMPCThread& thread) {
    return thread.TimingProducer().Drain([](const auto&) {});
  }

  /// Start a thread at @p hz over a stub handler and a recording phase manager.
  StubHandler* StartRecording(HandlerMPCThread& thread, const MPCSolverConfig& cfg, double hz,
                              RecordingPhaseManager*& recorder) {
    auto stub = std::make_unique<StubHandler>(model_handler_.nq(), model_handler_.nv(), cfg);
    StubHandler* raw = stub.get();
    auto rec = std::make_unique<RecordingPhaseManager>();
    recorder = rec.get();
    thread.Configure(model_handler_, std::move(stub), std::move(rec));
    rtc::mpc::MpcThreadLaunchConfig launch{};
    launch.main.cpu_core = -1;
    launch.main.sched_policy = 0;
    launch.target_frequency_hz = hz;
    thread.Init(mgr_, launch);
    return raw;
  }

  /// Store a state stamped @p stamp_ns; @return its snapshot sequence.
  std::uint64_t Write(std::uint64_t stamp_ns) {
    mgr_.WriteState(pinocchio::neutral(model_), Eigen::VectorXd::Zero(model_handler_.nv()),
                    stamp_ns);
    return mgr_.ReadState().sequence;
  }

  [[nodiscard]] std::uint64_t Published() const { return mgr_.GetSolveStats().count; }

  pinocchio::Model model_;
  rtc::mpc::RobotModelHandler model_handler_;
  rtc::mpc::MPCSolutionManager mgr_;
};

// Both rules off (the default): a slow, budget-exhausted solve with a large
// residual everywhere is published.
TEST_F(MpcThreadPublishTest, WithTheRulesOffEverySolveIsPublished) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 50.0);
  stub->sleep_us = 5000;
  stub->big_from = 0;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 5U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.DeadlineMissCount(), 0U);
  EXPECT_EQ(thread.WithheldCount(), 0U);
  EXPECT_EQ(thread.FailedSolves(), 0U);
  EXPECT_EQ(Published(), thread.TotalSolves());
}

// A solve that returns 1 ms past the deadline is not published, counted as a
// deadline miss and not as a failure, and the handler is not touched (no
// seed: its iterates stay the next tick's warm start). Back inside the
// deadline, solves are published again.
TEST_F(MpcThreadPublishTest, ALateSolveIsNotPublishedAndNotAFailure) {
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 5.0;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->sleep_us = 6000;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.DeadlineMissCount() >= 3U; }));
  EXPECT_EQ(Published(), 0U);
  EXPECT_EQ(thread.FailedSolves(), 0U);
  EXPECT_EQ(thread.WithheldCount(), 0U);
  stub->sleep_us = 0;
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.DeadlineMissCount() + Published(), thread.TotalSolves());
  EXPECT_EQ(stub->seeds.load(), 0U);
  EXPECT_EQ(stub->calls.load(), thread.TotalSolves());
}

// Every solve is subject to the deadline: a slow solve that converged from a
// cold seed is a miss too, not published.
TEST_F(MpcThreadPublishTest, ASlowConvergedColdSolveIsADeadlineMissToo) {
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 2.0;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->sleep_us = 6000;
  stub->cold = true;
  stub->converged = true;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.DeadlineMissCount() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(Published(), 0U);
  EXPECT_EQ(thread.FailedSolves(), 0U);
  EXPECT_EQ(thread.ColdWithheldCount(), 0U) << "converged: the deadline is what withheld it";
}

// A budget-exhausted solve is published when the nodes a consumer reads
// before the next plan (0 … ⌈period / dt⌉ + 1 = 3 at 20 Hz, dt 0.035 s) are
// within the tolerance, whatever the rest of the horizon; withheld (not a
// failure) when one of them is not; a converged solve always is published.
TEST_F(MpcThreadPublishTest, ABudgetExhaustedSolveNeedsItsConsumedSegmentWithinTheTolerance) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 0.05;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->big_from = 4;  // nodes 0-3 at 0.01, the rest 5.0
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
  EXPECT_EQ(thread.WithheldCount(), 0U);

  stub->big_from = 3;  // node 3 over the tolerance
  const std::uint64_t published = Published();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.WithheldCount() >= 3U; }));
  EXPECT_LE(Published(), published + 1U) << "at most the tick in flight";

  stub->converged = true;  // a converged solve is published whatever its residual
  stub->big_from = 0;
  const std::uint64_t withheld = thread.WithheldCount();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= published + 4U; }));
  thread.StopAndJoin();
  EXPECT_LE(thread.WithheldCount(), withheld + 1U);
  EXPECT_EQ(thread.FailedSolves(), 0U);
  EXPECT_EQ(thread.DeadlineMissCount(), 0U);
}

// `refine_iters`: a warm, budget-exhausted solve the residual rule would
// withhold is continued once, and the rule judges what the continuation left.
TEST_F(MpcThreadPublishTest, ASolveOverTheToleranceIsContinuedAndJudgedByTheResult) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 0.05;
  cfg.refine_iters = 4;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->big_from = 3;  // node 3 over the tolerance
  stub->refine_fixes = true;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
  EXPECT_EQ(thread.WithheldCount(), 0U) << "the continued solve is within the tolerance";
  EXPECT_GE(thread.RefinedCount(), 3U);

  stub->refine_fixes = false;  // the continuation no longer helps: withheld as before
  const std::uint64_t published = Published();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.WithheldCount() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_LE(Published(), published + 1U) << "at most the tick in flight";
  EXPECT_EQ(stub->refines.load(), thread.RefinedCount());
  EXPECT_EQ(stub->refines.load(), stub->calls.load()) << "one continuation a solve, never two";
  EXPECT_EQ(thread.FailedSolves(), 0U);
}

// `refine_prim_tol`: the continuation's own trigger. With the residual rule
// off every solve is published, and the ones over the trigger are continued.
TEST_F(MpcThreadPublishTest, TheContinuationRunsOnItsOwnTriggerWithTheResidualRuleOff) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 0.0;
  cfg.refine_prim_tol = 0.05;
  cfg.refine_iters = 4;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->big_from = 3;          // node 3 over the trigger
  stub->refine_fixes = false;  // the continuation does not help: published all the same
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_GE(thread.RefinedCount(), 3U);
  EXPECT_EQ(thread.WithheldCount(), 0U);
  EXPECT_EQ(stub->refines.load(), thread.RefinedCount());
}

// Not continued: a solve within the tolerance, a converged one, a cold one
// (withheld by its own rule) — and none at all with `refine_iters` 0.
TEST_F(MpcThreadPublishTest, OnlyAWarmSolveOverTheToleranceIsContinued) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 0.05;
  cfg.refine_iters = 4;
  {
    HandlerMPCThread thread;
    StubHandler* stub = Start(thread, cfg, 20.0);
    stub->big_from = 4;  // the consumed nodes 0-3 within the tolerance
    thread.Start();
    EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
    stub->big_from = 0;
    stub->converged = true;
    const std::uint64_t published = Published();
    EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= published + 3U; }));
    stub->cold = true;
    stub->converged = false;
    const std::uint64_t cold_withheld = thread.ColdWithheldCount();
    EXPECT_TRUE(
        rtc::testing::WaitUntil([&] { return thread.ColdWithheldCount() >= cold_withheld + 3U; }));
    thread.StopAndJoin();
    EXPECT_EQ(thread.RefinedCount(), 0U);
    EXPECT_EQ(stub->refines.load(), 0U);
  }
  cfg.refine_iters = 0;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->big_from = 3;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.WithheldCount() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.RefinedCount(), 0U);
  EXPECT_EQ(stub->refines.load(), 0U);
}

// A continuation that fails is a failed solve: nothing is published.
TEST_F(MpcThreadPublishTest, AFailedContinuationIsAFailedSolve) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 0.05;
  cfg.refine_iters = 4;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 20.0);
  stub->big_from = 3;
  stub->refine_fixes = true;
  stub->refine_error = static_cast<int>(MPCSolveError::kSolverDiverged);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.FailedSolves() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(Published(), 0U);
  EXPECT_EQ(thread.WithheldCount(), 0U);
}

// The consumed segment: nodes 0 … ⌈period / dt⌉ + 1, a period of a whole
// number of nodes counting as that number, clamped to the horizon.
TEST(MpcThreadConsumedSegment, TheSegmentEndsOneNodePastThePeriod) {
  auto sol = std::make_unique<MPCSolution>();
  sol->horizon_length = 8;
  sol->dt_node = 0.035;
  for (int k = 0; k <= 8; ++k) {
    sol->node_prim_inf[static_cast<std::size_t>(k)] = 1.0 + k;  // the max is the last node's
  }
  sol->node_prim_inf[9] = 100.0;  // past the horizon: never read
  const auto ns = [](double s) { return static_cast<std::uint64_t>(s * 1e9 + 0.5); };
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(1.0 / 60.0)), 3.0);  // nodes 0-2
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.035)), 3.0);       // nodes 0-2
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.05)), 4.0);        // nodes 0-3
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.1)), 5.0);         // nodes 0-4
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(10.0)), 9.0);        // clamped: 0-8
  sol->dt_node = 0.0;
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.035)),
            std::numeric_limits<double>::infinity());
}

// With a delivery offset the segment starts at the node at or before the
// delivery and ends one node past the period after it: the nodes before the
// delivery are never sampled.
TEST(MpcThreadConsumedSegment, TheSegmentStartsAtTheDelivery) {
  auto sol = std::make_unique<MPCSolution>();
  sol->horizon_length = 8;
  sol->dt_node = 0.035;
  for (int k = 0; k <= 8; ++k) {
    sol->node_prim_inf[static_cast<std::size_t>(k)] = 1.0 + k;
  }
  sol->node_prim_inf[0] = 50.0;  // a bad node 0 is not read once delivered past it
  sol->node_prim_inf[1] = 40.0;
  const auto ns = [](double s) { return static_cast<std::uint64_t>(s * 1e9 + 0.5); };
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.070), 0), 50.0);          // nodes 0-3
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.070), ns(0.070)), 6.0);   // nodes 2-5
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.070), ns(0.035)), 40.0);  // nodes 1-4
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.070), ns(0.050)), 40.0);  // ⌊1.43⌋ = 1
  EXPECT_EQ(HandlerMPCThread::ConsumedPrimInf(*sol, ns(0.070), ns(10.0)), 9.0);    // clamped: 8
}

// An overrun is one count: the base's OverrunCount.
TEST_F(MpcThreadPublishTest, AnOverrunIsOneCount) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 100.0);
  stub->sleep_us = 25000;  // 2.5 periods: the wait after it finds an overrun
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.OverrunCount() >= 2U; }));
  thread.StopAndJoin();
  EXPECT_GE(thread.OverrunCount(), 2U);
}

// An online solve that started from a cold seed (a node-grid jump) and did
// not converge is not published and is counted apart; once converged it is.
TEST_F(MpcThreadPublishTest, AColdOnlineSolveIsPublishedOnlyOnceConverged) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 50.0);
  stub->cold = true;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.ColdWithheldCount() >= 3U; }));
  EXPECT_EQ(Published(), 0U);
  stub->converged = true;
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 3U; }));
  const std::uint64_t cold_withheld = thread.ColdWithheldCount();
  stub->converged = false;
  stub->cold = false;  // warm again: published as before
  const std::uint64_t published = Published();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= published + 3U; }));
  thread.StopAndJoin();
  EXPECT_LE(thread.ColdWithheldCount(), cold_withheld + 1U) << "at most the tick in flight";
  EXPECT_EQ(thread.WithheldCount(), 0U);
  EXPECT_EQ(thread.FailedSolves(), 0U);
}

// A tick whose solve fails still counts its overrun.
TEST_F(MpcThreadPublishTest, AFailedSolvesOverrunIsCounted) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 100.0);
  stub->sleep_us = 25000;
  stub->error = static_cast<int>(MPCSolveError::kSolverException);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.OverrunCount() >= 2U; }));
  thread.StopAndJoin();
  EXPECT_GT(thread.FailedSolves(), 0U);
}

// ── One solve per observation (`require_fresh_state`) ──────────────────────

// The state is stored once (SetUp): one solve, every later tick skipped
// before any work — the stub counts its calls, the loop its ticks.
TEST_F(MpcThreadPublishTest, AFreshStateRuleSolvesEachSnapshotOnce) {
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 200.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.RepeatedObservationSkips() >= 10U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 1U);
  EXPECT_EQ(thread.TotalSolves(), 1U) << "a skip is not a solve";
  EXPECT_EQ(thread.FailedSolves(), 0U) << "nor a failure";
  EXPECT_EQ(thread.RepeatedObservationSkips(), thread.TickCount() - 1U);
  EXPECT_EQ(Published(), 1U);
}

// Pass control for the rule: a new snapshot is solved.
TEST_F(MpcThreadPublishTest, AFreshStateRuleSolvesANewSnapshot) {
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 200.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  (void)Write(5'000'000);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 2U; }));
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.RepeatedObservationSkips() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 2U);
  EXPECT_EQ(thread.RepeatedObservationSkips(), thread.TickCount() - 2U);
}

// The rule off (the default): the same snapshot is solved every tick.
TEST_F(MpcThreadPublishTest, WithoutTheFreshStateRuleTheSameSnapshotIsSolvedEveryTick) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 200.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 5U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.RepeatedObservationSkips(), 0U);
  EXPECT_EQ(stub->calls.load(), thread.TickCount());
}

// A repeated snapshot is always skipped — also when the solve on it was an
// unconverged cold one that was withheld: no continuation on the same
// observation.
TEST_F(MpcThreadPublishTest, AWithheldColdSolveIsNotContinuedOnTheSameSnapshot) {
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 200.0);
  stub->cold = true;  // unconverged cold: withheld
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.RepeatedObservationSkips() >= 5U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 1U);
  EXPECT_EQ(thread.ColdWithheldCount(), 1U);
  EXPECT_EQ(Published(), 0U);
  EXPECT_EQ(thread.RepeatedObservationSkips(), thread.TickCount() - 1U);
}

// … nor after an attempt the solver rejected: that observation is not
// retried.
TEST_F(MpcThreadPublishTest, ARejectedAttemptIsNotRetriedOnTheSameSnapshot) {
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 200.0);
  stub->error = static_cast<int>(MPCSolveError::kSolverDiverged);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.RepeatedObservationSkips() >= 5U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 1U);
  EXPECT_EQ(thread.FailedSolves(), 1U);
  EXPECT_EQ(thread.RepeatedObservationSkips(), thread.TickCount() - 1U);
}

// ── Phase time on the snapshot clock ───────────────────────────────────────

// The phase manager's time is the snapshot stamp since the first snapshot,
// whatever the wall clock does: stamps advanced at 3× and at 0.3× the wall
// rate are handed through exactly (the same integer difference × 1e-9).
TEST_F(MpcThreadPublishTest, ThePhaseTimeIsTheSnapshotStampNotTheWallClock) {
  for (const double rate : {3.0, 0.3}) {
    HandlerMPCThread thread;
    RecordingPhaseManager* rec = nullptr;
    (void)StartRecording(thread, MPCSolverConfig{}, 200.0, rec);
    const std::uint64_t first = 2'000'000'000ULL;
    const std::uint64_t first_seq = Write(first);
    thread.Start();
    ASSERT_TRUE(rtc::testing::WaitUntil([&] { return !std::isnan(rec->TimeOf(first_seq)); }));
    std::uint64_t seq = first_seq;
    std::uint64_t stamp = first;
    for (int i = 1; i <= 6; ++i) {
      std::this_thread::sleep_for(20ms);
      stamp = first + static_cast<std::uint64_t>(rate * 20e6 * i);
      seq = Write(stamp);
      ASSERT_TRUE(rtc::testing::WaitUntil([&] { return !std::isnan(rec->TimeOf(seq)); }));
      EXPECT_EQ(rec->TimeOf(seq), static_cast<double>(stamp - first) * 1e-9) << "rate " << rate;
    }
    thread.StopAndJoin();
    EXPECT_EQ(rec->TimeOf(first_seq), 0.0);
  }
}

// A new state epoch, or a stamp earlier than the last one, continues the phase
// time from where the last tick left it — it never goes back — and stamps
// then count from the new anchor.
TEST_F(MpcThreadPublishTest, ThePhaseTimeReAnchorsOnANewStateEpochOrAStampThatWentBack) {
  HandlerMPCThread thread;
  RecordingPhaseManager* rec = nullptr;
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;  // one tick per snapshot: the anchor sees each once
  (void)StartRecording(thread, cfg, 200.0, rec);
  const std::uint64_t first_seq = Write(1'000'000'000ULL);  // the first snapshot the loop sees
  thread.Start();
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return !std::isnan(rec->TimeOf(first_seq)); }));
  EXPECT_EQ(rec->TimeOf(first_seq), 0.0);
  const auto expect_time = [&](std::uint64_t stamp, double want) {
    const std::uint64_t seq = Write(stamp);
    ASSERT_TRUE(rtc::testing::WaitUntil([&] { return !std::isnan(rec->TimeOf(seq)); }));
    EXPECT_EQ(rec->TimeOf(seq), want) << "stamp " << stamp;
  };
  expect_time(1'500'000'000ULL, static_cast<double>(500'000'000ULL) * 1e-9);
  const double at_reset = static_cast<double>(500'000'000ULL) * 1e-9;
  mgr_.SetStateEpoch(1);
  expect_time(200'000'000ULL, at_reset);
  expect_time(400'000'000ULL, at_reset + static_cast<double>(200'000'000ULL) * 1e-9);
  const double at_rewind = at_reset + static_cast<double>(200'000'000ULL) * 1e-9;
  expect_time(100'000'000ULL, at_rewind);  // same epoch, stamp went back
  expect_time(300'000'000ULL, at_rewind + static_cast<double>(200'000'000ULL) * 1e-9);
  // Back to a stamp still past the anchor (100 ms): a rewind all the same.
  const double before_back = at_rewind + static_cast<double>(4'900'000'000ULL) * 1e-9;
  expect_time(5'000'000'000ULL, before_back);
  expect_time(2'000'000'000ULL, before_back);
  // A new state epoch with a stamp that went forward re-anchors too.
  mgr_.SetStateEpoch(2);
  expect_time(2'500'000'000ULL, before_back);
  thread.StopAndJoin();
}

// ── The solve record (solve_record.hpp) ─────────────────────────────────────

using rtc::mpc::SolveOutcome;
using rtc::mpc::SolveRecord;

std::uint64_t CountOf(const SolveRecord& r, SolveOutcome o) {
  return r.counts[static_cast<std::size_t>(o)];
}

// Every outcome in one run: once the thread stops, the last record's counts are
// the thread's counters and the published plans; a reader polling while it runs
// never sees `seq` go back, and each record's fields are the attempt's.
TEST_F(MpcThreadPublishTest, TheSolveRecordCountsEveryAttemptByOutcome) {
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 5.0;
  cfg.publish_prim_tol = 0.05;
  rtc::mpc::TripleBuffer<SolveRecord> sink;
  sink.StartWrite() = SolveRecord{};
  sink.FinishWrite();
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, cfg, 50.0);
  thread.SetSolveRecordSink(&sink);
  thread.Start();

  std::uint64_t last_seq = 0;
  bool went_back = false;
  const auto poll = [&] {
    static_cast<void>(sink.TryAcquireLatest());
    const SolveRecord& r = sink.Current();
    went_back = went_back || r.seq < last_seq;
    last_seq = r.seq;
    return r;
  };
  // A different count per outcome, so counts filed under the wrong outcome
  // cannot agree with the counters by accident.
  const auto wait_for = [&](SolveOutcome o, std::uint64_t n) {
    return rtc::testing::WaitUntil([&] {
      const SolveRecord r = poll();
      return r.outcome == o && CountOf(r, o) >= n;
    });
  };
  ASSERT_TRUE(wait_for(SolveOutcome::kPublished, 3U));
  {
    const SolveRecord r = poll();
    EXPECT_GT(r.plan_id, 0U);
    EXPECT_EQ(r.err, 0);
    EXPECT_FALSE(r.converged);
    EXPECT_DOUBLE_EQ(r.consumed_prim, 0.01);
    EXPECT_GT(r.state_sequence, 0U);
  }
  stub->sleep_us = 6000;  // past the deadline
  ASSERT_TRUE(wait_for(SolveOutcome::kDeadline, 5U));
  EXPECT_EQ(poll().plan_id, 0U);
  stub->sleep_us = 0;
  stub->big_from = 0;  // every node over the tolerance
  ASSERT_TRUE(wait_for(SolveOutcome::kWithheld, 7U));
  EXPECT_DOUBLE_EQ(poll().consumed_prim, 5.0);
  stub->big_from = kStubHorizon + 1;
  stub->cold = true;
  ASSERT_TRUE(wait_for(SolveOutcome::kColdWithheld, 9U));
  stub->cold = false;
  stub->error = static_cast<int>(rtc::mpc::MPCSolveError::kSolverException);
  ASSERT_TRUE(wait_for(SolveOutcome::kFailed, 11U));
  {
    const SolveRecord r = poll();
    EXPECT_EQ(r.err, static_cast<int>(rtc::mpc::MPCSolveError::kSolverException));
    EXPECT_TRUE(std::isnan(r.prim_inf) && std::isnan(r.consumed_prim));
    EXPECT_EQ(r.iterations, 0);
  }
  thread.StopAndJoin();

  const SolveRecord r = poll();
  EXPECT_FALSE(went_back);
  EXPECT_EQ(CountOf(r, SolveOutcome::kFailed), thread.FailedSolves());
  EXPECT_EQ(CountOf(r, SolveOutcome::kDeadline), thread.DeadlineMissCount());
  EXPECT_EQ(CountOf(r, SolveOutcome::kWithheld), thread.WithheldCount());
  EXPECT_EQ(CountOf(r, SolveOutcome::kColdWithheld), thread.ColdWithheldCount());
  EXPECT_EQ(CountOf(r, SolveOutcome::kPublished), Published());
  std::uint64_t total = 0;
  for (const auto n : r.counts) {
    total += n;
  }
  EXPECT_EQ(r.seq, total) << "one record per attempt";
  EXPECT_EQ(total, thread.TotalSolves());
}

// A repeated observation is not an attempt: no record.
TEST_F(MpcThreadPublishTest, ARepeatedObservationWritesNoRecord) {
  MPCSolverConfig cfg;
  cfg.require_fresh_state = true;
  rtc::mpc::TripleBuffer<SolveRecord> sink;
  HandlerMPCThread thread;
  Start(thread, cfg, 50.0);
  thread.SetSolveRecordSink(&sink);
  thread.Start();
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return thread.RepeatedObservationSkips() >= 3U; }));
  thread.StopAndJoin();
  static_cast<void>(sink.TryAcquireLatest());
  EXPECT_EQ(sink.Current().seq, 1U) << "the one snapshot's single attempt";
  EXPECT_EQ(CountOf(sink.Current(), SolveOutcome::kPublished), 1U);
  EXPECT_EQ(sink.Current().plan_id, 1U) << "the manager's first plan";
  EXPECT_EQ(Published(), 1U);
}

// Without a handler every attempt is a failed record with err −1.
TEST_F(MpcThreadPublishTest, AThreadWithoutAHandlerRecordsFailures) {
  rtc::mpc::TripleBuffer<SolveRecord> sink;
  HandlerMPCThread thread;
  thread.Configure(model_handler_, nullptr, std::make_unique<StubPhaseManager>());
  rtc::mpc::MpcThreadLaunchConfig launch{};
  launch.main.cpu_core = -1;
  launch.main.sched_policy = 0;
  launch.target_frequency_hz = 50.0;
  thread.Init(mgr_, launch);
  thread.SetSolveRecordSink(&sink);
  thread.Start();
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return thread.FailedSolves() >= 3U; }));
  thread.StopAndJoin();
  static_cast<void>(sink.TryAcquireLatest());
  const SolveRecord& r = sink.Current();
  EXPECT_EQ(r.outcome, SolveOutcome::kFailed);
  EXPECT_EQ(r.err, -1);
  EXPECT_EQ(CountOf(r, SolveOutcome::kFailed), thread.FailedSolves());
}

// ── External trigger (SolveTriggerChannel) ──────────────────────────────────
//
// The loop sleeps on the channel and runs one tick per request, answering it
// after the publish; the periodic loop is the control that solves on its own.

TEST_F(MpcThreadPublishTest, AnExternalTriggerRunsOneSolvePerRequest) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, MPCSolverConfig{}, channel);
  thread.Start();
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(stub->calls.load(), 0U) << "no request, no solve";
  for (std::uint64_t m = 1; m <= 5; ++m) {
    channel.RequestSolve();
    ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle);
    EXPECT_EQ(stub->calls.load(), m);
    EXPECT_EQ(Published(), m) << "the answer comes after the publish";
  }
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(stub->calls.load(), 5U) << "nothing solves between requests";
  thread.StopAndJoin();
  EXPECT_EQ(thread.TotalSolves(), 5U);
}

// Requests behind a solve in progress collapse into one more solve; a request
// while the loop is paused is answered without a solve; a stop during the
// channel wait joins at once.
TEST_F(MpcThreadPublishTest, AnExternalTriggerCoalescesAndHonoursPauseAndStop) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, MPCSolverConfig{}, channel);
  stub->sleep_us = 30000;
  thread.Start();
  channel.RequestSolve();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  channel.RequestSolve();  // three during the solve in progress
  channel.RequestSolve();
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle);
  EXPECT_EQ(stub->calls.load(), 2U) << "one solve answers the three";
  EXPECT_EQ(channel.CoalescedRequests(), 2U);

  stub->sleep_us = 0;
  // The lifecycle contract: disarm, then pause; resume, then arm. A request
  // in between is refused by the channel, not left waiting for a parked loop.
  channel.Disarm();
  thread.Pause();
  channel.RequestSolve();
  EXPECT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kCancelled);
  EXPECT_EQ(channel.IgnoredRequests(), 1U);
  thread.Resume();
  channel.Arm();
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(stub->calls.load(), 2U) << "no ghost solve across the pause";
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle);
  EXPECT_EQ(stub->calls.load(), 3U);

  const auto t0 = std::chrono::steady_clock::now();
  thread.StopAndJoin();  // the loop is asleep on the channel
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms);
}

// A stop answers what is outstanding: a consumer that asked a loop in the
// middle of stopping is released, not left to its timeout; and a request to
// a loop that is gone is answered by the stop's monotonic completion too.
TEST_F(MpcThreadPublishTest, AStopAnswersTheOutstandingRequest) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, MPCSolverConfig{}, channel);
  stub->sleep_us = 50000;
  thread.Start();
  channel.RequestSolve();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  channel.RequestSolve();  // outstanding behind the solve in progress
  const auto t0 = std::chrono::steady_clock::now();
  thread.StopAndJoin();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms);
  EXPECT_EQ(channel.WaitIdle(0), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle)
      << "the stop answered it";
  EXPECT_TRUE(channel.Idle());
}

// A failed solve answers its request too, and the deadline is a count, not a
// gate: a solve past it is published.
TEST_F(MpcThreadPublishTest, AnExternalTriggerAnswersFailuresAndCountsTheDeadline) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 2.0;
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, cfg, channel);
  stub->sleep_us = 6000;
  thread.Start();
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle);
  EXPECT_EQ(Published(), 1U) << "late, published anyway";
  EXPECT_EQ(thread.UnenforcedDeadlineCount(), 1U);
  EXPECT_EQ(thread.DeadlineMissCount(), 0U);

  stub->error = static_cast<int>(MPCSolveError::kSolverDiverged);
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle)
      << "a failed solve still answers";
  EXPECT_EQ(thread.FailedSolves(), 1U);
  EXPECT_EQ(Published(), 1U);
  thread.StopAndJoin();
}

// `enforce_deadline_on_trigger`: the lock-step withholds a late solve as a
// free run would (still answering the request); an on-time one is published.
TEST_F(MpcThreadPublishTest, AnExternalTriggerWithholdsALateSolveWhenAskedTo) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 2.0;
  cfg.enforce_deadline_on_trigger = true;
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, cfg, channel);
  stub->sleep_us = 6000;
  thread.Start();
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle)
      << "a withheld solve still answers";
  EXPECT_EQ(Published(), 0U) << "late, withheld";
  EXPECT_EQ(thread.DeadlineMissCount(), 1U);
  EXPECT_EQ(thread.UnenforcedDeadlineCount(), 0U);

  stub->sleep_us = 0;
  channel.RequestSolve();
  ASSERT_EQ(channel.WaitIdle(2'000'000'000), rtc::mpc::SolveTriggerChannel::WaitStatus::kIdle);
  EXPECT_EQ(Published(), 1U) << "on time, published";
  EXPECT_EQ(thread.DeadlineMissCount(), 1U);
  thread.StopAndJoin();
}

// A consumer that only triggers (a free run on its own clock) does not wait
// for the solve, so its deadline is a gate as on the periodic loop: a late
// solve is withheld without enforce_deadline_on_trigger (and still answered),
// an on-time one is published.
TEST_F(MpcThreadPublishTest, ANonWaitingConsumerHasTheDeadlineEnforced) {
  rtc::mpc::SolveTriggerChannel channel;
  ASSERT_TRUE(channel.Open());
  channel.Arm();
  MPCSolverConfig cfg;
  cfg.publish_deadline_ms = 2.0;
  HandlerMPCThread thread;
  StubHandler* stub = StartExternal(thread, cfg, channel, /*consumer_waits=*/false);
  stub->sleep_us = 6000;
  thread.Start();
  channel.RequestSolve();
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return channel.Idle(); }));
  EXPECT_EQ(stub->calls.load(), 1U);
  EXPECT_EQ(Published(), 0U) << "late, withheld";
  EXPECT_EQ(thread.DeadlineMissCount(), 1U);
  EXPECT_EQ(thread.UnenforcedDeadlineCount(), 0U);

  stub->sleep_us = 0;
  channel.RequestSolve();
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return channel.Idle(); }));
  EXPECT_EQ(Published(), 1U) << "on time, published";
  EXPECT_EQ(thread.DeadlineMissCount(), 1U);
  thread.StopAndJoin();
}

// Control: the periodic loop solves without any request.
TEST_F(MpcThreadPublishTest, ThePeriodicLoopSolvesWithoutARequest) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 100.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 5U; }));
  thread.StopAndJoin();
}

// An external trigger without a channel is refused at Init: Start is a no-op.
TEST_F(MpcThreadPublishTest, AnExternalTriggerWithoutAChannelIsRefused) {
  HandlerMPCThread thread;
  auto stub =
      std::make_unique<StubHandler>(model_handler_.nq(), model_handler_.nv(), MPCSolverConfig{});
  thread.Configure(model_handler_, std::move(stub), std::make_unique<StubPhaseManager>());
  rtc::mpc::MpcThreadLaunchConfig launch{};
  launch.main.cpu_core = -1;
  launch.main.sched_policy = 0;
  launch.trigger = rtc::mpc::SolveTrigger::kExternal;
  thread.Init(mgr_, launch);
  thread.Start();
  EXPECT_FALSE(thread.Running());
}

// ── Polling (`poll_frequency_hz`) ───────────────────────────────────────────

// The fresh-state rule is off in the config: the polling loop itself solves a
// stored state once. A tick without a new state is nothing — no solve, no
// record of a skip, no timing sample — however many of them pass.
TEST_F(MpcThreadPublishTest, APollingLoopSolvesEachStoredStateOnce) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  const std::uint64_t ticks = thread.TickCount();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.TickCount() >= ticks + 20U; }));
  EXPECT_EQ(stub->calls.load(), 1U) << "polled the same state again";
  const std::uint64_t second = Write(70'000'000);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 2U; }));
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.TickCount() >= ticks + 40U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 2U);
  EXPECT_EQ(stub->last_sequence.load(), second);
  EXPECT_EQ(thread.TotalSolves(), 2U);
  EXPECT_EQ(Published(), 2U);
  EXPECT_EQ(thread.RepeatedObservationSkips(), 0U) << "an empty poll is not the handler's skip";
  EXPECT_EQ(thread.MissedStates(), 0U);
  EXPECT_EQ(DrainTiming(thread), 2U) << "one timing sample per solve, none per empty poll";
}

// Pass control: without polling the same loop solves the one state every tick.
TEST_F(MpcThreadPublishTest, WithoutPollingTheSameStateIsSolvedEveryTick) {
  HandlerMPCThread thread;
  StubHandler* stub = Start(thread, MPCSolverConfig{}, 500.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 5U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.MissedStates(), 0U);
}

// A solve held while the writer stores three states: the loop then solves
// the newest one only and counts the two it never saw.
TEST_F(MpcThreadPublishTest, APollingLoopCountsTheStatesOverwrittenUnderASolve) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  stub->hold = true;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->entered.load() >= 1U; }));
  (void)Write(70'000'000);
  (void)Write(140'000'000);
  const std::uint64_t newest = Write(210'000'000);
  stub->hold = false;
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 2U; }));
  const std::uint64_t ticks = thread.TickCount();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.TickCount() >= ticks + 10U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 2U) << "an overwritten state was solved after all";
  EXPECT_EQ(stub->last_sequence.load(), newest);
  EXPECT_EQ(thread.MissedStates(), 2U);
}

// A solve of several poll periods is no miss while every state is solved:
// the schedule's own overrun count rises (one per solve) and is not it.
TEST_F(MpcThreadPublishTest, ASolveLongerThanThePollPeriodIsNoMiss) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  stub->sleep_us = 12000;  // six poll periods
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  for (std::uint64_t i = 1; i <= 3; ++i) {
    (void)Write(i * 70'000'000);
    EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= i + 1U; }));
  }
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.OverrunCount() >= 3U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 4U);
  EXPECT_EQ(Published(), 4U);
  EXPECT_EQ(thread.MissedStates(), 0U);
  EXPECT_GE(thread.OverrunCount(), 3U) << "the schedule's count, which the loop does not report";
}

// The publish rules read the solve period, not the poll period: node 3 is
// inside the window a 70 ms period consumes (nodes 0 .. 3 at dt 35 ms) and
// outside the one a 2 ms period would (0 .. 2).
TEST_F(MpcThreadPublishTest, APollingLoopsPublishWindowIsTheSolvePeriod) {
  MPCSolverConfig cfg;
  cfg.publish_prim_tol = 1.0;
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, cfg, 500.0);
  stub->big_from = 3;
  thread.Start();
  EXPECT_EQ(thread.SolvePeriodNs(), 70'000'000U);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.WithheldCount() >= 1U; }));
  EXPECT_EQ(Published(), 0U) << "judged on the poll period's window";
  stub->big_from = 4;  // pass control: the residual just past the window
  (void)Write(70'000'000);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return Published() >= 1U; }));
  thread.StopAndJoin();
  EXPECT_EQ(thread.WithheldCount(), 1U);
}

// The store holds an earlier run's state when the loop starts: discarded, it
// is not solved; the first state stored after is, and no miss is counted up
// to it however many were stored in between runs.
TEST_F(MpcThreadPublishTest, APollingLoopDoesNotSolveADiscardedState) {
  (void)Write(70'000'000);
  (void)Write(140'000'000);  // SetUp's and these: an earlier run's states
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  thread.DiscardStoredState();
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.TickCount() >= 20U; }));
  EXPECT_EQ(stub->entered.load(), 0U) << "the earlier run's state was solved";
  const std::uint64_t first = Write(210'000'000);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->last_sequence.load(), first);
  EXPECT_EQ(stub->calls.load(), 1U);
  EXPECT_EQ(thread.MissedStates(), 0U);
}

// Pass control: without the discard the stored state is solved at the start.
TEST_F(MpcThreadPublishTest, APollingLoopSolvesAStoredStateItWasNotToldToDiscard) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->calls.load(), 1U);
}

// A discard while paused: the state stored under the pause is not solved on
// the resume, and the gap across the pause is no miss.
TEST_F(MpcThreadPublishTest, APollingLoopDiscardsWhatWasStoredUnderAPause) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 1U; }));
  thread.Pause();
  std::this_thread::sleep_for(10ms);  // past the tick in flight
  (void)Write(70'000'000);
  (void)Write(140'000'000);
  thread.DiscardStoredState();
  thread.Resume();
  const std::uint64_t ticks = thread.TickCount();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return thread.TickCount() >= ticks + 20U; }));
  EXPECT_EQ(stub->calls.load(), 1U) << "a state of the paused stretch was solved";
  const std::uint64_t next = Write(210'000'000);
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->calls.load() >= 2U; }));
  thread.StopAndJoin();
  EXPECT_EQ(stub->last_sequence.load(), next);
  EXPECT_EQ(thread.MissedStates(), 0U);
}

// A stop with a solve held ends once the solve does, and what was polled
// before the stop is all that was solved.
TEST_F(MpcThreadPublishTest, APollingLoopStopsBehindItsSolve) {
  HandlerMPCThread thread;
  StubHandler* stub = StartPolling(thread, MPCSolverConfig{}, 500.0);
  stub->hold = true;
  thread.Start();
  EXPECT_TRUE(rtc::testing::WaitUntil([&] { return stub->entered.load() >= 1U; }));
  (void)Write(70'000'000);
  std::thread stopper([&] { thread.StopAndJoin(); });
  std::this_thread::sleep_for(5ms);
  stub->hold = false;
  stopper.join();
  const std::uint64_t entered = stub->entered.load();
  const std::uint64_t published = Published();
  std::this_thread::sleep_for(10ms);
  EXPECT_EQ(stub->entered.load(), entered) << "a solve began after the join";
  EXPECT_EQ(Published(), published);
}

}  // namespace
