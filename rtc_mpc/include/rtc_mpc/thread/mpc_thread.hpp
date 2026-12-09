#ifndef RTC_MPC_THREAD_MPC_THREAD_HPP_
#define RTC_MPC_THREAD_MPC_THREAD_HPP_

/// @file mpc_thread.hpp
/// @brief Abstract MPC solve loop.
///
/// `MPCThread` drives `Solve()` once per period on a dedicated thread and
/// publishes the result via @ref MPCSolutionManager::PublishSolution. The
/// fixed-frequency loop, lifecycle (Start / RequestStop / Join /
/// Pause / Resume), per-tick timing capture, and overrun bookkeeping are
/// all provided by @ref rtc::PeriodicRtThread base; this class only adds
/// MPC-specific concerns: the `Solve(state, out)` virtual and the wiring
/// of the timing producer onto the base.
///
/// Threading model:
/// - The solve thread is owned by @ref rtc::PeriodicRtThread; affinity /
///   priority come from the caller-supplied @ref rtc::ThreadConfig.
/// - Solve() runs on this thread, plus — when `solver_threads` > 1 — the
///   solver's OpenMP pool. OpenMP creates that pool from this thread, so its
///   workers start with this thread's affinity, policy and name; at loop
///   entry, before the first tick, the thread runs one parallel region in
///   which each worker renames itself `mpc_worker_<i>` and pins itself to
///   `workers.slots[i]`. libgomp keeps the same pool for later regions of the
///   same size, so the solver's regions run on those pinned threads. A pool
///   that does not come up exactly as configured is a refusal: the loop ends
///   before its first tick and @ref PoolState reports `kFailed` — never a
///   solve on a misplaced pool.
/// - Every MPC thread sets its OpenMP ICVs at loop entry — dynamic off,
///   default team size 1 — the one-thread case included. Only regions that
///   name their team size (the loop entry's, the solver's) use the pool; a
///   region sized by default (Eigen's own products) stays serial. That keeps
///   the layout's thread set exact: libgomp retires surplus pool threads when
///   a smaller team runs and spawns fresh, unpinned ones for the next full
///   one, so a default-sized region would undo the pinning.
///
/// Trigger (`MpcThreadLaunchConfig::trigger`):
/// - `kPeriodic` (default): the base's clock_nanosleep schedule at
///   `target_frequency_hz`, overruns counted by the base.
///   With `poll_frequency_hz` > 0 the schedule runs at that (short) period
///   instead and a tick solves only a state it has not solved: the writer
///   sets the solve cadence by when it stores a state, the poll period only
///   bounds how late the loop notices one. A tick that finds no new state
///   does nothing — no solve, no publish, no record, no timing sample. A
///   solve outlasts many poll periods, so the base's overrun count (one per
///   solve, the schedule moved past the ticks it covered) says nothing about
///   lateness there; what the loop missed is @ref MPCThread::MissedStates —
///   the states overwritten before it solved them. `target_frequency_hz`
///   stays the nominal solve period (`SolvePeriodNs`), jitter not meaningful.
///   The state store outlives a pause and a thread: what it holds when the
///   consumer starts or resumes the loop is an earlier run's, and the consumer
///   says so with @ref MPCThread::DiscardStoredState — a polling loop would
///   otherwise solve it as new.
/// - `kExternal`: the loop sleeps on a @ref SolveTriggerChannel and runs one
///   tick per request (several requests behind one wake collapse into one
///   solve of the latest id), answering each with the channel's completion
///   after the publish. The consumer's tick triggers on that channel and,
///   with `consumer_waits` (the simulator's lock-step), waits on it; without,
///   it only triggers — the solve starts on the consumer's tick, the plan is
///   read when it arrives (a free run on the consumer's clock). A request
///   that arrives while the loop is paused is answered without a solve; a
///   stop nudges the channel. No overrun bookkeeping (the period is the
///   consumer's: a request that arrives while one is outstanding is the
///   channel's @ref SolveTriggerChannel::CoalescedRequests), jitter not
///   meaningful. `target_frequency_hz` still names the nominal period the
///   publish rules read (`SolvePeriodNs`). The consumer disarms the channel
///   before it pauses or stops this thread and arms it after a resume (the
///   channel's file comment): a parked loop answers nothing. Whatever is
///   outstanding when the loop stops or aborts is answered without a solve.
///
/// Lifecycle:
///   1. Construct subclass.
///   2. @ref Init with the @ref MPCSolutionManager and launch config.
///   3. @ref Start — spawns the base main loop.
///   4. @ref RequestStop / destructor — base joins cleanly.

#include "rtc_base/threading/periodic_rt_thread.hpp"
#include "rtc_base/threading/thread_config.hpp"
#include "rtc_mpc/manager/mpc_solution_manager.hpp"
#include "rtc_mpc/thread/solve_trigger_channel.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <sys/types.h>

#include <array>
#include <atomic>
#include <cstdint>

namespace rtc::mpc {

/// @brief What wakes the MPC loop for a solve (the file comment).
enum class SolveTrigger : std::uint8_t {
  kPeriodic,  ///< the base's fixed-frequency schedule
  kExternal,  ///< one tick per SolveTriggerChannel request
};

/// Configuration struct for launching an MPC thread. Populated by the
/// caller (typically from `rtc::SystemThreadConfigs::mpc`) and passed into
/// @ref MPCThread::Init.
struct MpcThreadLaunchConfig {
  /// Main solve thread scheduling / affinity.
  rtc::ThreadConfig main{};
  /// Target solve frequency in Hz — the schedule under `kPeriodic`, the
  /// nominal period under `kExternal`.
  double target_frequency_hz{20.0};
  SolveTrigger trigger{SolveTrigger::kPeriodic};
  /// Under `kPeriodic`: > 0 runs the schedule at this frequency and solves
  /// each stored state once (polling — the file comment); 0 (default) runs
  /// it at `target_frequency_hz` and solves every tick. Ignored under
  /// `kExternal`.
  double poll_frequency_hz{0.0};
  /// Under `kExternal`: whether the consumer waits for each solve it
  /// requests (the lock-step). The publish rules read it
  /// (`HandlerMPCThread`: a waiting consumer's late solve is counted, not
  /// withheld). Ignored under `kPeriodic`.
  bool consumer_waits{true};
  /// The channel a `kExternal` loop sleeps on; owned by the consumer and
  /// outliving the thread. Required under `kExternal` (Init refuses without
  /// it), ignored under `kPeriodic`.
  SolveTriggerChannel* channel{nullptr};
  /// Solver threads, this one included — must equal the handler's
  /// `MPCSolverConfig::num_threads`. 1 = no pool.
  int solver_threads{1};
  /// Slots for the pool's `solver_threads - 1` workers
  /// (`rtc::SelectMpcWorkerSlots(profile)`); worker i takes `slots[i]`.
  rtc::MpcWorkerSlots workers{};
};

/// @brief Whether the MPC thread's OpenMP pool came up as configured.
enum class SolverPoolState : std::uint8_t {
  kPending,  ///< not started, or the loop entry has not finished
  kReady,    ///< pool (or the single thread) set up; ticks run
  kFailed,   ///< refused before the first tick; the loop has ended
};

class MPCThread : public rtc::PeriodicRtThread {
 public:
  MPCThread() = default;
  ~MPCThread() override;

  MPCThread(const MPCThread&) = delete;
  MPCThread& operator=(const MPCThread&) = delete;
  MPCThread(MPCThread&&) = delete;
  MPCThread& operator=(MPCThread&&) = delete;

  /// @brief Configure the thread before @ref Start.
  /// @param manager        shared solution manager (state read, solution
  ///                       publish)
  /// @param launch_config  thread affinity / priority / frequency
  void Init(MPCSolutionManager& manager, const MpcThreadLaunchConfig& launch_config) noexcept;

  /// @brief Spawn the base main solve loop. No-op if already running or
  ///        not initialised.
  ///
  /// Throws what PeriodicRtThread::Start() throws when the loop thread cannot
  /// be created (std::system_error, std::bad_alloc), with Running() false.
  /// After that the object is only started again or destroyed: the pool
  /// verdict reads kPending until then, and the next Start() resets it and
  /// stop_nudged_ anew.
  void Start();

  /// @brief Stop and join the main loop. Idempotent.
  void StopAndJoin() noexcept;

  /// @brief The loop entry's verdict on the solver pool (acquire). Reset to
  ///        `kPending` by @ref Start. `Running()` is not a substitute: it is
  ///        true from Start until a refused loop has finished unwinding.
  [[nodiscard]] SolverPoolState PoolState() const noexcept {
    return pool_state_.load(std::memory_order_acquire);
  }

  // ── Per-tick timing producer ───────────────────────────────────────────
  //
  // Base captures t0..t3 around OnTick (which delegates to Solve()) and
  // pushes one rtc::RtTickTimingPayload onto this SPSC ring per iteration.
  // A non-RT consumer (e.g. the controller LifecycleNode's 1 Hz aux timer)
  // drains via Drain(...) into <session>/timing/mpc_timing_log.csv.
  // Push is wait-free; on overflow the sample is dropped (DropCount()
  // increments).

  /// @brief Direct accessor for the per-tick MPC-loop timing producer.
  [[nodiscard]] rtc::MpcTimingBuffer& TimingProducer() noexcept { return timing_producer_; }

  [[nodiscard]] const rtc::MpcTimingBuffer& TimingProducer() const noexcept {
    return timing_producer_;
  }

  // Overruns: the base's one count (PeriodicRtThread::OverrunCount — the
  // wait found the deadline missed by more than one period, after the tick
  // that caused it). Any thread. Under polling that count is one per solve;
  // MissedStates is the loop's lateness there.

  /// @brief Polling only: the states the writer stored and overwrote before
  ///        this loop solved them (sequence gaps between the states it
  ///        solved), since @ref Start. 0 without polling. Any thread.
  [[nodiscard]] std::uint64_t MissedStates() const noexcept {
    return missed_states_.load(std::memory_order_relaxed);
  }

  /// @brief Polling only: the state stored now is not this run's — the loop
  ///        does not solve it and starts with the first one stored after
  ///        (its sequence differs), counting no miss across the call. For the
  ///        consumer, with the loop not started or paused and the writer
  ///        quiet (before it resumes either). Needs @ref Init. Not RT-bound.
  void DiscardStoredState() noexcept;

  /// @brief The nominal solve period [ns] — `1 / target_frequency_hz`,
  ///        whatever period the schedule runs at. Valid after @ref Init.
  [[nodiscard]] std::uint64_t SolvePeriodNs() const noexcept { return solve_period_ns_; }

 protected:
  /// @brief Perform one MPC solve.
  ///
  /// @param state     latest RT-thread state snapshot.
  /// @param out_sol   solution buffer to populate.
  /// @return true if @p out_sol contains a usable solution (will be
  ///         published); false to skip publishing this cycle.
  virtual bool Solve(const MPCStateSnapshot& state, MPCSolution& out_sol) = 0;

  // PeriodicRtThread hook: drives one ReadState → Solve → PublishSolution
  // iteration on the base's thread. A tick that reads a snapshot the RT
  // side has never stored (`valid == false`) skips the solve; a polling
  // tick that reads no new state ends there (the file comment).
  void OnTick() noexcept override;

  /// @brief Last step of every tick, after the publish: @p published says
  ///        whether `Solve` returned true (and the solution went out as
  ///        @p plan_id; 0 otherwise). Default: nothing. Loop thread only.
  virtual void OnTickEnd(bool /*published*/, std::uint64_t /*plan_id*/) noexcept {}

  // PeriodicRtThread hook: set the OpenMP ICVs and, with solver_threads > 1,
  // create, name, pin and check the pool before the first tick.
  void OnLoopEntry(bool thread_config_applied) noexcept override;

  /// @brief Whether the solver this thread drives runs as many threads as the
  ///        launch config's `solver_threads` (the pool is built for that
  ///        count). Checked at loop entry; a mismatch refuses the loop.
  ///        Default true — a thread without a solver has nothing to match.
  [[nodiscard]] virtual bool SolverThreadsMatch() const noexcept { return true; }

  /// @brief The launch config given to @ref Init.
  [[nodiscard]] const MpcThreadLaunchConfig& LaunchConfig() const noexcept {
    return launch_config_;
  }

  /// @brief Whether the loop runs one tick per channel request.
  [[nodiscard]] bool ExternalTrigger() const noexcept {
    return launch_config_.trigger == SolveTrigger::kExternal;
  }

  /// @brief Whether the loop polls: a periodic schedule at
  ///        `poll_frequency_hz` that solves each stored state once.
  [[nodiscard]] bool Polling() const noexcept {
    return !ExternalTrigger() && launch_config_.poll_frequency_hz > 0.0;
  }

  /// @brief Whether the consumer waits for each solve (an external trigger
  ///        with `consumer_waits`).
  [[nodiscard]] bool ConsumerWaits() const noexcept {
    return ExternalTrigger() && launch_config_.consumer_waits;
  }

  // PeriodicRtThread hooks of the external trigger: sleep on the channel
  // (kPeriodic: the base's schedule), wake the channel and answer what is
  // outstanding on a stop or an abort, no jitter.
  WaitResult WaitForNextTick() noexcept override;
  void OnRequestStop() noexcept override;
  void OnLoopAborted() noexcept override;

  [[nodiscard]] bool JitterMeaningful() const noexcept override {
    return !ExternalTrigger() && !Polling();
  }

  /// @brief Write this thread's OpenMP ICVs (dynamic off, default team size
  ///        1). Loop thread only; no allocation. For a code path that may
  ///        have run something writing ICVs on this thread (a handler rebuilt
  ///        in place).
  static void ApplySolverThreadIcvs() noexcept;

 private:
  MPCSolutionManager* manager_{nullptr};
  MpcThreadLaunchConfig launch_config_{};
  bool initialised_{false};

  // External trigger: the stop seen from the channel wait (set by
  // OnRequestStop on the stopping thread, cleared by Start), and the request
  // id the current tick answers (loop thread only).
  std::atomic<bool> stop_nudged_{false};
  std::uint64_t in_flight_id_{0};

  // Polling: the sequence of the last state handed to Solve (loop thread
  // only; reset by Start) and the count of the states skipped between two.
  std::uint64_t solve_period_ns_{0};
  bool have_polled_{false};
  std::uint64_t last_polled_sequence_{0};
  std::atomic<std::uint64_t> missed_states_{0};
  // DiscardStoredState: the sequence not to solve (0 = the store was empty)
  // and whether the loop has yet to see a state past it.
  std::atomic<std::uint64_t> discard_sequence_{0};
  std::atomic<bool> discard_armed_{false};

  // Scratch solution buffer reused across ticks (trivially copyable POD).
  MPCSolution scratch_{};

  // Per-tick timing SPSC ring. Producer is the base main loop (inside
  // OnTick), consumer is the non-RT drain thread.
  rtc::MpcTimingBuffer timing_producer_;

  // What each worker found after naming and pinning itself, written inside
  // the loop entry's parallel region (relaxed) and read by this thread after
  // the region's implicit barrier.
  struct WorkerReport {
    std::atomic<int> apply_rc{-1};  // 0 = ApplyThreadConfig succeeded
    std::atomic<int> on_slot{0};    // 1 = affinity is exactly the slot's CPU
    std::atomic<int> policy{-1};    // sched policy after the pin
    std::atomic<pid_t> tid{0};
  };

  std::array<WorkerReport, rtc::kMaxMpcWorkers> worker_reports_{};
  std::atomic<SolverPoolState> pool_state_{SolverPoolState::kPending};

  [[nodiscard]] bool SetUpPool(bool thread_config_applied) noexcept;
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_THREAD_MPC_THREAD_HPP_
