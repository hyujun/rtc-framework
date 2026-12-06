// Unit tests for rtc::PeriodicRtThread:
//   - Start/Stop lifecycle (idempotent Join, no-spawn on bad config).
//   - Pause/Resume halt & resume the tick stream; RequestStop wakes a
//     paused loop without deadlocking.
//   - SetTimingProducer<N> wires per-tick t0..t3 capture into the
//     ThreadTimingProducer ring.
//   - WaitForNextTick override is honoured (kAbort exits the loop and
//     fires OnLoopAborted).
//   - OnOverrun is invoked when the default deadline wait detects lag.
//
// The tests use a low frequency (≤ 100 Hz) and short waits so the suite
// remains fast on a busy CI host. Scheduler determinism isn't required —
// only that the lifecycle / counters / hooks behave as documented.

#include "rtc_base/testing/rlimit_nproc_guard.hpp"
#include "rtc_base/testing/wait_until.hpp"
#include "rtc_base/threading/periodic_rt_thread.hpp"
#include "rtc_base/threading/thread_config.hpp"
#include "rtc_base/threading/thread_utils.hpp"
#include "rtc_base/timing/rt_tick_timing_sample.hpp"

#include <gtest/gtest.h>
#include <pthread.h>
#include <sched.h>
#include <sys/types.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;

// Waiting is sleep-poll on rtc::testing::WaitUntil (1 ms poll, 2 s ceiling) —
// the suite reacts to observable progress (tick / overrun counters) instead of
// a fixed wall-clock guess, which removes timing flakiness on a busy CI host.
// The ceiling only bounds a genuine hang; the happy path returns in a few ms.
using rtc::testing::WaitUntil;

rtc::ThreadConfig MakeNonRtConfig(const char* name) {
  // SCHED_OTHER + nice 0 keeps the test runnable without RT permissions.
  rtc::ThreadConfig cfg{};
  cfg.cpu_core = 0;
  cfg.sched_policy = SCHED_OTHER;
  cfg.sched_priority = 0;
  cfg.nice_value = 0;
  cfg.name = name;
  return cfg;
}

rtc::PeriodicRtThreadConfig MakeCfg(const char* name, double hz) {
  rtc::PeriodicRtThreadConfig cfg{};
  cfg.thread_config = MakeNonRtConfig(name);
  cfg.frequency_hz = hz;
  return cfg;
}

// Minimal subclass that just counts ticks. Sleeps a tiny bit per tick to
// keep timing payloads non-zero in the producer test.
class CountingThread : public rtc::PeriodicRtThread {
 public:
  std::atomic<std::uint64_t> ticks{0};

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    std::this_thread::sleep_for(50us);
    MarkComputeDone();
    ticks.fetch_add(1, std::memory_order_relaxed);
  }
};

}  // namespace

TEST(PeriodicRtThread, StartStopRunsTicks) {
  CountingThread t;
  t.Start(MakeCfg("rtc_test_a", 100.0));
  EXPECT_TRUE(t.Running());
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() >= 5; }))
      << "thread did not reach 5 ticks within timeout";
  t.RequestStop();
  t.Join();
  EXPECT_FALSE(t.Running());
  EXPECT_GE(t.ticks.load(), 5u);
  EXPECT_GE(t.TickCount(), 5u);
}

TEST(PeriodicRtThread, StartIsNoopOnNonPositiveFrequency) {
  CountingThread t;
  t.Start(MakeCfg("rtc_test_b", 0.0));
  EXPECT_FALSE(t.Running());
  t.Start(MakeCfg("rtc_test_b", -10.0));
  EXPECT_FALSE(t.Running());
  EXPECT_EQ(t.ticks.load(), 0u);
}

namespace {

// Thread ids of this process whose comm is `name`, read once — no waiting.
std::vector<pid_t> TidsNamed(const std::string& name) {
  std::vector<pid_t> tids;
  for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
    std::ifstream comm(entry.path() / "comm");
    std::string line;
    if (std::getline(comm, line) && line == name) {
      tids.push_back(static_cast<pid_t>(std::stoi(entry.path().filename().string())));
    }
  }
  return tids;
}

// Whether thread `tid` may run on exactly one logical CPU, `cpu`, read once.
bool PinnedTo(pid_t tid, int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(tid, sizeof(set), &set) != 0) {
    return false;
  }
  return CPU_COUNT(&set) == 1 && CPU_ISSET(cpu, &set);
}

// Whether this process may run on logical CPU `cpu` at all (a taskset or a
// cpuset can leave it out, and then a pin there cannot take).
bool ProcessMayRunOn(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  return sched_getaffinity(0, sizeof(set), &set) == 0 && CPU_ISSET(cpu, &set);
}

}  // namespace

// The thread config is applied by the time Start() returns: the name and the
// pin are read right after it, with no wait, on every path that spawns.
TEST(PeriodicRtThread, StartReturnsWithTheThreadConfigApplied) {
  const int cpu = rtc::SlotToLogicalCpu(MakeNonRtConfig("").cpu_core);
  const bool pin_can_take = ProcessMayRunOn(cpu);
  CountingThread t;
  t.Start(MakeCfg("rtc_test_cfg1", 100.0));
  auto tids = TidsNamed("rtc_test_cfg1");
  ASSERT_EQ(tids.size(), 1u) << "Start() returned before the thread named itself";
  if (pin_can_take) {
    EXPECT_TRUE(PinnedTo(tids[0], cpu)) << "Start() returned before the thread pinned itself";
  }

  // Start() on a running loop is a no-op and returns without waiting.
  t.Start(MakeCfg("rtc_test_cfg_x", 100.0));
  EXPECT_TRUE(TidsNamed("rtc_test_cfg_x").empty());

  // A restart after Join() waits again.
  t.Join();
  t.Start(MakeCfg("rtc_test_cfg2", 100.0));
  EXPECT_EQ(TidsNamed("rtc_test_cfg2").size(), 1u) << "restart returned before the config";
  t.Join();
}

TEST(PeriodicRtThread, JoinIsIdempotent) {
  CountingThread t;
  t.Start(MakeCfg("rtc_test_c", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() >= 1; })) << "thread never ticked before Join";
  t.Join();
  // Second join must not block, throw, or restart anything.
  t.Join();
  EXPECT_FALSE(t.Running());
}

TEST(PeriodicRtThread, PauseHaltsTicksAndResumeRestarts) {
  CountingThread t;
  t.Start(MakeCfg("rtc_test_d", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() >= 1; })) << "thread never ticked before Pause";

  t.Pause();
  EXPECT_TRUE(t.Paused());
  std::this_thread::sleep_for(40ms);  // let the loop enter the cv wait
  const auto frozen = t.ticks.load();
  std::this_thread::sleep_for(120ms);
  EXPECT_EQ(t.ticks.load(), frozen) << "Paused loop must not advance ticks";

  t.Resume();
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() > frozen; }))
      << "Resume did not restart ticking within timeout";
  EXPECT_GT(t.ticks.load(), frozen) << "Resume must restart ticking";

  t.RequestStop();
  t.Join();
}

TEST(PeriodicRtThread, RequestStopWakesPausedLoop) {
  CountingThread t;
  t.Start(MakeCfg("rtc_test_e", 100.0));
  t.Pause();
  std::this_thread::sleep_for(40ms);

  // RequestStop must observe the cv and let Join return promptly.
  const auto t0 = std::chrono::steady_clock::now();
  t.RequestStop();
  t.Join();
  const auto elapsed = std::chrono::steady_clock::now() - t0;
  EXPECT_LT(elapsed, 500ms) << "RequestStop on a paused loop must not hang";
}

namespace {

// Subclass that binds a timing producer and lets the test inspect the
// drained samples.
class TimingThread : public rtc::PeriodicRtThread {
 public:
  rtc::CmTimingBuffer producer;

  TimingThread() { SetTimingProducer<rtc::kCmTimingBufferCapacity>(&producer); }

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    std::this_thread::sleep_for(100us);
    MarkComputeDone();
    std::this_thread::sleep_for(50us);
  }
};

}  // namespace

TEST(PeriodicRtThread, TimingProducerReceivesPerTickSamples) {
  TimingThread t;
  t.Start(MakeCfg("rtc_test_f", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.TickCount() >= 6; }))
      << "fewer than 6 ticks produced within timeout";
  t.RequestStop();
  t.Join();

  std::vector<rtc::RtTickTimingSample> samples;
  t.producer.Drain([&](const rtc::RtTickTimingSample& s) { samples.push_back(s); });
  ASSERT_GE(samples.size(), 5u);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    EXPECT_EQ(samples[i].tick_count, i + 1);
    EXPECT_GT(samples[i].t_wall_ns, 0u);
    EXPECT_GE(samples[i].payload.t_total_us, 0.0);
    // Compute / state phases each waited > 0; total >= sum of phases.
    const double summed = samples[i].payload.t_state_us + samples[i].payload.t_compute_us +
                          samples[i].payload.t_publish_us;
    EXPECT_GE(samples[i].payload.t_total_us, summed - 1e-3);
  }
  // First sample has no predecessor → jitter must be exactly zero.
  EXPECT_EQ(samples.front().payload.jitter_us, 0.0);
}

TEST(PeriodicRtThread, UnstampedPublishPhaseLeavesNoResidual) {
  // A producer that never calls MarkPublishDone() keeps the historical
  // identity t_state + t_compute + t_publish == t_total exactly, so its
  // residual carries no signal. Pinned because MPC / hand comm rely on it.
  TimingThread t;
  t.Start(MakeCfg("rtc_test_g", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.TickCount() >= 6; }))
      << "fewer than 6 ticks produced within timeout";
  t.RequestStop();
  t.Join();

  std::vector<rtc::RtTickTimingSample> samples;
  t.producer.Drain([&](const rtc::RtTickTimingSample& s) { samples.push_back(s); });
  ASSERT_GE(samples.size(), 5u);
  for (const auto& s : samples) {
    const double summed = s.payload.t_state_us + s.payload.t_compute_us + s.payload.t_publish_us;
    EXPECT_NEAR(s.payload.t_total_us, summed, 1e-3)
        << "unstamped tick must leave the phases summing to the total";
  }
}

namespace {

// Sleeps a known amount AFTER stamping the end of the publish phase, so the
// residual the payload leaves over is that sleep and nothing else.
inline constexpr auto kPublishSleep = 50us;
inline constexpr auto kTailSleep = 600us;

class PublishStampThread : public rtc::PeriodicRtThread {
 public:
  rtc::CmTimingBuffer producer;

  PublishStampThread() { SetTimingProducer<rtc::kCmTimingBufferCapacity>(&producer); }

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    std::this_thread::sleep_for(50us);
    MarkComputeDone();
    std::this_thread::sleep_for(kPublishSleep);
    MarkPublishDone();
    std::this_thread::sleep_for(kTailSleep);
  }
};

}  // namespace

TEST(PeriodicRtThread, PublishStampMovesTrailingWorkOutOfThePublishPhase) {
  // The point of the stamp (issue #222): without it a tick that stalls after
  // publishing is reported as time spent publishing. Here the tail is an
  // order of magnitude longer than the publish phase, and the payload has to
  // say so — t_publish_us must stay near kPublishSleep while the residual
  // carries kTailSleep.
  PublishStampThread t;
  t.Start(MakeCfg("rtc_test_h", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.TickCount() >= 6; }))
      << "fewer than 6 ticks produced within timeout";
  t.RequestStop();
  t.Join();

  std::vector<rtc::RtTickTimingSample> samples;
  t.producer.Drain([&](const rtc::RtTickTimingSample& s) { samples.push_back(s); });
  ASSERT_GE(samples.size(), 5u);
  for (const auto& s : samples) {
    const double summed = s.payload.t_state_us + s.payload.t_compute_us + s.payload.t_publish_us;
    const double residual = s.payload.t_total_us - summed;
    // sleep_for only ever overshoots, so these are one-sided bounds: the tail
    // is at least what we slept, and the publish phase is well under it.
    EXPECT_GE(residual, 300.0) << "post-publish tail did not land in the residual";
    EXPECT_LT(s.payload.t_publish_us, residual)
        << "t_publish_us absorbed the tail — the stamp did not take effect";
  }
}

namespace {

// Stamps on even ticks only — the shape CM actually has, where a tick that
// bails at the readiness gate reaches no publish phase to stamp.
class AlternatingStampThread : public rtc::PeriodicRtThread {
 public:
  rtc::CmTimingBuffer producer;

  AlternatingStampThread() { SetTimingProducer<rtc::kCmTimingBufferCapacity>(&producer); }

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    std::this_thread::sleep_for(50us);
    MarkComputeDone();
    std::this_thread::sleep_for(kPublishSleep);
    if (n_++ % 2 == 0) {
      MarkPublishDone();
      std::this_thread::sleep_for(kTailSleep);
    }
  }

 private:
  unsigned n_{0};
};

}  // namespace

TEST(PeriodicRtThread, UnstampedTickDoesNotInheritThePreviousTicksStamp) {
  // The stamp is per-tick state, so it has to be disarmed at the top of every
  // tick. Carried over, an unstamped tick measures its publish phase against
  // the PREVIOUS tick's stamp — which lies in the past, so t_publish_us goes
  // negative and the residual swallows the whole tick.
  AlternatingStampThread t;
  t.Start(MakeCfg("rtc_test_i", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.TickCount() >= 8; }))
      << "fewer than 8 ticks produced within timeout";
  t.RequestStop();
  t.Join();

  std::vector<rtc::RtTickTimingSample> samples;
  t.producer.Drain([&](const rtc::RtTickTimingSample& s) { samples.push_back(s); });
  ASSERT_GE(samples.size(), 6u);

  int stamped = 0;
  int unstamped = 0;
  for (const auto& s : samples) {
    const double summed = s.payload.t_state_us + s.payload.t_compute_us + s.payload.t_publish_us;
    const double residual = s.payload.t_total_us - summed;
    EXPECT_GE(s.payload.t_publish_us, 0.0) << "publish phase measured against a stale stamp";
    if (residual > 100.0) {
      ++stamped;
    } else {
      // The unstamped tick keeps the identity exactly, as before #222.
      EXPECT_NEAR(residual, 0.0, 1e-3) << "unstamped tick reported a residual";
      ++unstamped;
    }
  }
  EXPECT_GT(stamped, 0) << "no stamped tick observed — fixture did not exercise both paths";
  EXPECT_GT(unstamped, 0) << "no unstamped tick observed — fixture did not exercise both paths";
}

namespace {

class AbortingThread : public rtc::PeriodicRtThread {
 public:
  std::atomic<int> wait_calls{0};
  std::atomic<bool> aborted{false};

 protected:
  WaitResult WaitForNextTick() noexcept override {
    const int n = wait_calls.fetch_add(1) + 1;
    if (n >= 3) {
      return WaitResult::kAbort;
    }
    std::this_thread::sleep_for(5ms);
    return WaitResult::kProceed;
  }

  void OnTick() noexcept override {
    // No-op — just verify base loop dispatching.
  }

  void OnLoopAborted() noexcept override { aborted.store(true); }
};

}  // namespace

TEST(PeriodicRtThread, WaitForNextTickAbortStopsLoop) {
  AbortingThread t;
  t.Start(MakeCfg("rtc_test_g", 200.0));
  // The override returns kAbort on the 3rd call; the loop should exit on
  // its own without RequestStop(), and OnLoopAborted must fire once.
  EXPECT_TRUE(WaitUntil([&] { return t.aborted.load(); }))
      << "loop did not self-abort within timeout";
  t.Join();
  EXPECT_TRUE(t.aborted.load());
  EXPECT_GE(t.wait_calls.load(), 3);
  // 2 ticks ran before the abort.
  EXPECT_EQ(t.TickCount(), 2u);
}

namespace {

class OverrunThread : public rtc::PeriodicRtThread {
 public:
  std::atomic<int> overruns{0};
  std::atomic<std::uint64_t> last_consecutive{0};

 protected:
  void OnTick() noexcept override {
    // Sleep > period to force the next deadline wait to detect lag.
    std::this_thread::sleep_for(15ms);
  }

  void OnOverrun(std::uint64_t consecutive) noexcept override {
    overruns.fetch_add(1);
    last_consecutive.store(consecutive);
  }
};

}  // namespace

namespace {

// Subclass that disables jitter measurement (mirrors CM sim mode where the
// CV wakeup makes |actual_period − budget| meaningless).
class NoJitterTimingThread : public rtc::PeriodicRtThread {
 public:
  rtc::CmTimingBuffer producer;

  NoJitterTimingThread() { SetTimingProducer<rtc::kCmTimingBufferCapacity>(&producer); }

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    std::this_thread::sleep_for(100us);
    MarkComputeDone();
    std::this_thread::sleep_for(50us);
  }

  [[nodiscard]] bool JitterMeaningful() const noexcept override { return false; }
};

}  // namespace

TEST(PeriodicRtThread, JitterZeroWhenSubclassDisablesIt) {
  NoJitterTimingThread thr;
  thr.Start(MakeCfg("rtc_test_nj", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return thr.TickCount() >= 6; }))
      << "fewer than 6 ticks produced within timeout";
  thr.RequestStop();
  thr.Join();

  std::vector<rtc::RtTickTimingSample> samples;
  thr.producer.Drain([&](const rtc::RtTickTimingSample& smp) { samples.push_back(smp); });
  ASSERT_GE(samples.size(), 5U);
  for (const auto& smp : samples) {
    // Phase measurements remain real — only jitter is suppressed.
    EXPECT_GT(smp.payload.t_total_us, 0.0);
    EXPECT_GE(smp.payload.t_state_us, 0.0);
    EXPECT_GE(smp.payload.t_compute_us, 0.0);
    EXPECT_EQ(smp.payload.jitter_us, 0.0)
        << "JitterMeaningful()==false must zero jitter_us on every tick";
  }
}

TEST(PeriodicRtThread, OverrunHookFiresOnDeadlineMiss) {
  OverrunThread t;
  // 200 Hz → 5 ms period; OnTick sleeps 15 ms so every tick overruns.
  t.Start(MakeCfg("rtc_test_h", 200.0));
  EXPECT_TRUE(WaitUntil([&] { return t.overruns.load() >= 3; }))
      << "fewer than 3 overruns observed within timeout";
  t.RequestStop();
  t.Join();
  EXPECT_GE(t.overruns.load(), 3);
  EXPECT_GE(t.OverrunCount(), 3u);
  EXPECT_GT(t.SkipCount(), 0u);
  EXPECT_GE(t.last_consecutive.load(), 1u);
}

namespace {

// Subclass that self-exits from inside OnTick via RequestLoopExit() (the
// pure-atomic RT-safe exit) once `exit_after` ticks have run, and records how
// many times OnLoopAborted fired. Used to verify the terminal-exit path
// (mirrors the hand driver's E-Stop self-exit) and that the thread can be
// restarted afterwards (exit_from_loop_ cleared in Start()).
class ExitingThread : public rtc::PeriodicRtThread {
 public:
  std::atomic<int> ticks{0};
  std::atomic<int> aborts{0};
  std::atomic<int> exit_after{3};

 protected:
  void OnTick() noexcept override {
    const int n = ticks.fetch_add(1) + 1;
    if (n >= exit_after.load()) {
      SuppressTimingThisTick();  // terminal tick does no representative work
      RequestLoopExit();
    }
  }

  void OnLoopAborted() noexcept override { aborts.fetch_add(1); }
};

}  // namespace

TEST(PeriodicRtThread, RequestLoopExitStopsLoopAndFiresAbortOnce) {
  ExitingThread t;
  t.exit_after.store(3);
  t.Start(MakeCfg("rtc_test_le", 200.0));

  // The loop self-exits without RequestStop(); OnLoopAborted fires exactly once.
  EXPECT_TRUE(WaitUntil([&] { return t.aborts.load() >= 1; }))
      << "loop did not self-exit via RequestLoopExit within timeout";
  t.Join();
  EXPECT_EQ(t.aborts.load(), 1) << "OnLoopAborted must fire exactly once on a loop-exit";
  EXPECT_FALSE(t.Running());
  const int first_run_ticks = t.ticks.load();
  EXPECT_GE(first_run_ticks, 3);

  // Restart: Start() must clear exit_from_loop_ so the fresh loop runs again
  // rather than aborting immediately (regression for the hand driver's
  // deactivate→activate after an E-Stop self-exit).
  t.exit_after.store(first_run_ticks + 3);
  t.Start(MakeCfg("rtc_test_le2", 200.0));
  EXPECT_TRUE(t.Running());
  EXPECT_TRUE(WaitUntil([&] { return t.aborts.load() >= 2; }))
      << "restarted loop did not run and self-exit again";
  t.Join();
  EXPECT_EQ(t.aborts.load(), 2);
  EXPECT_GE(t.ticks.load(), first_run_ticks + 3);
}

TEST(PeriodicRtThread, SelfExitClearsRunningAndRestartsWithoutJoin) {
  // Regression (#8): a RequestLoopExit self-exit must clear running_ on the loop
  // thread — otherwise Running() reports a dead thread as alive and a Start()
  // BEFORE Join() silently no-ops on the exchange(true) guard. The prior test
  // Joins before checking, so it never exercised this precondition that the hand
  // driver's new self-exit feature imposes on all PeriodicRtThread users.
  ExitingThread t;
  t.exit_after.store(3);
  t.Start(MakeCfg("rtc_test_le_nojoin", 200.0));

  EXPECT_TRUE(WaitUntil([&] { return t.aborts.load() >= 1; }))
      << "loop did not self-exit via RequestLoopExit within timeout";
  // Running() must go false after the self-exit WITHOUT any Join().
  EXPECT_TRUE(WaitUntil([&] { return !t.Running(); }))
      << "Running() must be false after a self-exit, before any Join()";

  // Restart with NO intervening Join(): the guard must let it through and spawn a
  // fresh live loop (the new jthread move-assign joins the dead one first).
  const int ticks_before = t.ticks.load();
  t.exit_after.store(ticks_before + 1000);  // do not self-exit again immediately
  t.Start(MakeCfg("rtc_test_le_nojoin2", 200.0));
  EXPECT_TRUE(t.Running());
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() > ticks_before + 2; }))
      << "Start() before Join() did not spawn a live loop";
  t.Join();
  EXPECT_FALSE(t.Running());
}

TEST(PeriodicRtThread, RestartAfterSelfExitReturnsWithTheThreadConfigApplied) {
  ExitingThread t;
  t.exit_after.store(2);
  t.Start(MakeCfg("rtc_test_cfg3", 200.0));
  EXPECT_EQ(TidsNamed("rtc_test_cfg3").size(), 1u);
  ASSERT_TRUE(WaitUntil([&] { return !t.Running(); })) << "loop did not self-exit";

  // No Join(): the dead loop's flag must not release the fresh Start() early.
  t.exit_after.store(t.ticks.load() + 1000);
  t.Start(MakeCfg("rtc_test_cfg4", 200.0));
  EXPECT_EQ(TidsNamed("rtc_test_cfg4").size(), 1u) << "restart returned before the config";
  t.Join();
}

namespace {

// Subclass that suppresses the per-tick timing push on even ticks, so exactly
// the odd ticks emit a timing sample. Verifies SuppressTimingThisTick()
// (used by the hand driver for decimated skip / E-Stop cycles).
class SuppressTimingThread : public rtc::PeriodicRtThread {
 public:
  rtc::CmTimingBuffer producer;

  SuppressTimingThread() { SetTimingProducer<rtc::kCmTimingBufferCapacity>(&producer); }

 protected:
  void OnTick() noexcept override {
    MarkStateAcquired();
    const int n = ticks_.fetch_add(1) + 1;
    if (n % 2 == 0) {
      SuppressTimingThisTick();
    }
    MarkComputeDone();
  }

 private:
  std::atomic<int> ticks_{0};
};

}  // namespace

TEST(PeriodicRtThread, SuppressTimingThisTickSkipsPush) {
  SuppressTimingThread t;
  t.Start(MakeCfg("rtc_test_st", 100.0));
  EXPECT_TRUE(WaitUntil([&] { return t.TickCount() >= 8; }))
      << "fewer than 8 ticks produced within timeout";
  t.RequestStop();
  t.Join();

  const std::uint64_t final_ticks = t.TickCount();
  std::vector<rtc::RtTickTimingSample> samples;
  t.producer.Drain([&](const rtc::RtTickTimingSample& s) { samples.push_back(s); });

  // Only odd-numbered ticks push; count of odd n in [1, final_ticks] = ceil/2.
  EXPECT_EQ(samples.size(), (final_ticks + 1) / 2)
      << "suppressed (even) ticks must not emit a timing sample";
  EXPECT_LT(samples.size(), final_ticks) << "some ticks must have been suppressed";
}

namespace {

// Records what OnLoopEntry saw and in which order relative to the first tick.
// `exit_in_entry` makes the hook refuse (RequestLoopExit) — the path a subclass
// takes when its per-thread setup fails and it must not run a single tick.
class EntryThread : public rtc::PeriodicRtThread {
 public:
  std::atomic<int> entries{0};
  std::atomic<int> ticks{0};
  std::atomic<int> aborts{0};
  std::atomic<bool> exit_in_entry{false};
  // Written by the loop thread inside OnLoopEntry, read after Join() (the join
  // is the synchronisation point).
  std::vector<bool> applied_seen;
  std::vector<std::string> name_seen;
  std::vector<int> ticks_before_entry;

 protected:
  void OnLoopEntry(bool thread_config_applied) noexcept override {
    applied_seen.push_back(thread_config_applied);
    char name[16] = {};
    pthread_getname_np(pthread_self(), name, sizeof(name));
    name_seen.emplace_back(name);
    ticks_before_entry.push_back(ticks.load());
    entries.fetch_add(1);
    if (exit_in_entry.load()) {
      RequestLoopExit();
    }
  }

  void OnTick() noexcept override { ticks.fetch_add(1); }

  void OnLoopAborted() noexcept override { aborts.fetch_add(1); }
};

}  // namespace

TEST(PeriodicRtThread, OnLoopEntryRunsOncePerStartAfterConfigBeforeFirstTick) {
  EntryThread t;
  t.Start(MakeCfg("rtc_test_en1", 200.0));
  ASSERT_TRUE(WaitUntil([&] { return t.ticks.load() >= 3; }));
  t.Join();
  EXPECT_EQ(t.entries.load(), 1) << "one entry per Start(), not per tick";
  const int first_run_ticks = t.ticks.load();

  // Restart re-runs the hook on the new loop thread.
  t.Start(MakeCfg("rtc_test_en2", 200.0));
  ASSERT_TRUE(WaitUntil([&] { return t.ticks.load() >= first_run_ticks + 3; }));
  t.Join();
  ASSERT_EQ(t.entries.load(), 2);

  ASSERT_EQ(t.name_seen.size(), 2U);
  // The thread name is set by ApplyThreadConfig, so seeing it inside the hook
  // proves the config was applied first.
  EXPECT_EQ(t.name_seen[0], "rtc_test_en1");
  EXPECT_EQ(t.name_seen[1], "rtc_test_en2");
  // SCHED_OTHER on slot 0 needs no privilege, so the config reports success —
  // unless this process may not run on slot 0's CPU at all (a container or a
  // taskset-restricted runner), where the pin fails with EINVAL by design.
  cpu_set_t allowed;
  CPU_ZERO(&allowed);
  ASSERT_EQ(sched_getaffinity(0, sizeof(allowed), &allowed), 0);
  const int slot0_cpu = rtc::SlotToLogicalCpu(0);
  if (slot0_cpu >= 0 && CPU_ISSET(slot0_cpu, &allowed)) {
    EXPECT_TRUE(t.applied_seen[0]);
    EXPECT_TRUE(t.applied_seen[1]);
  }
  // Before the first tick of each run.
  EXPECT_EQ(t.ticks_before_entry[0], 0);
  EXPECT_EQ(t.ticks_before_entry[1], first_run_ticks);
  EXPECT_EQ(t.aborts.load(), 0);
}

TEST(PeriodicRtThread, OnLoopEntryReportsAFailedThreadConfig) {
  // An unrepresentable slot makes ApplyThreadConfig fail on any host; the hook
  // must be told rather than the result being discarded.
  EntryThread t;
  rtc::PeriodicRtThreadConfig cfg = MakeCfg("rtc_test_enf", 200.0);
  cfg.thread_config.cpu_core = 100000;
  t.Start(cfg);
  ASSERT_TRUE(WaitUntil([&] { return t.ticks.load() >= 1; }))
      << "the base keeps running the loop after a failed config";
  t.Join();
  ASSERT_EQ(t.applied_seen.size(), 1U);
  EXPECT_FALSE(t.applied_seen[0]);
}

TEST(PeriodicRtThread, RequestLoopExitInOnLoopEntryRunsNoTick) {
  EntryThread t;
  t.exit_in_entry.store(true);
  t.Start(MakeCfg("rtc_test_enx", 200.0));
  ASSERT_TRUE(WaitUntil([&] { return t.aborts.load() >= 1; }));
  EXPECT_TRUE(WaitUntil([&] { return !t.Running(); }));
  // Give a would-be tick several periods to show up.
  std::this_thread::sleep_for(30ms);
  t.Join();
  EXPECT_EQ(t.entries.load(), 1);
  EXPECT_EQ(t.ticks.load(), 0) << "a refusal in the entry hook must precede every tick";
  EXPECT_EQ(t.aborts.load(), 1);
  EXPECT_EQ(t.TickCount(), 0U);

  // The refusal does not poison the next Start().
  t.exit_in_entry.store(false);
  t.Start(MakeCfg("rtc_test_enx2", 200.0));
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() >= 2; }));
  t.Join();
  EXPECT_EQ(t.entries.load(), 2);
}

// ── Thread creation failure ─────────────────────────────────────────────────
// A Start() whose std::jthread cannot be created (pthread_create → EAGAIN) must
// not leave running_ latched: Running() stays honest, and a retry without
// Join() spawns. The throw alone proves nothing — the old code threw too; what
// it got wrong was the flag, and the retry it then silently ignored.
TEST(PeriodicRtThread, FailedThreadCreationDoesNotLatchRunning) {
  if (!rtc::testing::NprocLimitBites()) {
    RecordProperty("thread_create_failure_path",
                   "NOT_EVALUATED (privileged: RLIMIT_NPROC does not bind)");
    GTEST_SKIP() << "RLIMIT_NPROC does not refuse thread creation in this process";
  }
  CountingThread t;
  bool threw = false;
  {
    rtc::testing::ScopedNprocLimit limit;
    ASSERT_TRUE(limit.Lowered());
    try {
      t.Start(MakeCfg("rtc_test_nproc", 100.0));
    } catch (const std::system_error&) {
      threw = true;
    }
  }
  EXPECT_TRUE(threw) << "Start() should surface the thread-creation failure";
  EXPECT_FALSE(t.Running()) << "Running() reports a thread that was never created";

  // Retry WITHOUT Join(): a latched running_ would make this a silent no-op.
  t.Start(MakeCfg("rtc_test_nproc", 100.0));
  EXPECT_TRUE(t.Running());
  EXPECT_TRUE(WaitUntil([&] { return t.ticks.load() >= 3; }))
      << "the retry after a failed Start() never ticked";
  t.Join();
  EXPECT_FALSE(t.Running());
}
