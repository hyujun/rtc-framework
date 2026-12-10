#ifndef INTEGRATED_BRINGUP_CONTROLLERS_CATCHING_PLANNER_THREAD_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_CATCHING_PLANNER_THREAD_HPP_

// ── Catching planner thread ──────────────────────────────────────────────────
//
// A `rtc::PeriodicRtThread` sibling of `rtc::mpc::MPCThread`, not a subclass of
// it: the MPC thread's interface is built around `MPCSolution`, and forcing a
// PlanSnapshot through it would couple the two for nothing. The
// thread is thin on purpose — the whole iteration body is
// `rtc::catching::PlannerCycle::Run` (rtc_controllers, ROS-free), so what the
// thread adds is only the WAKE SOURCE and the scheduling.
//
// PLACEMENT. The planner plays the same role as
// the MPC solver — a solver thread feeding the RT loop — so it takes the
// existing `mpc` layout role (`SelectThreadConfigs().mpc.main`) and its thread
// name, `mpc_main`. There is no layout role of its own. A `ps -L` that shows
// two `mpc_main` rows while a catching controller is active is expected: one
// is this thread, the other a DemoWbc MPC thread paused by its controller's
// deactivation. CM keeps one controller active at a time and each pauses its
// solver on deactivate, so only one of them RUNS on that core.
//
// WAKE SOURCE. Its own timer, as the MPC thread's free run (#1267): the base
// schedule (`clock_nanosleep`, `planner.poll_period_s`) wakes it, and a wake
// plans only when there is something to plan — a trajectory the vision
// subscription accepted since the last plan (it bumps a counter after storing
// the pair), or `planner.wake_timeout_s` since the last plan started, so the
// planner also re-plans against a moving RT state when vision is quiet. Any
// other wake does nothing and leaves no timing or event row. Any number of
// trajectories between two plans are ONE plan, of the newest snapshot; the
// ones it never planned are counted (MissedSnapshotCount). The counter is read
// before the plan, so one accepted during it is planned at the next wake. The
// counter is only "plan now": PlannerCycle::Run pairs the boxes by token. The
// RT tick touches neither. A plan longer than the poll period moves the base
// schedule past the wakes it missed (its overrun count is one per such plan,
// and means nothing here).
//
// PAUSE DOES NOT STOP AN ITERATION IN FLIGHT. `Pause()` is a flag the loop
// checks at the top of the next iteration; a wake already past it runs to the
// end and can publish once after `on_deactivate`. The RT refuses that plan by
// its activation generation (JudgePlan), which is why this thread
// does not try to make Pause synchronous.

#include "integrated_bringup/logging/planner_events_csv.hpp"
#include "rtc_base/concurrency/spsc_queue.hpp"
#include "rtc_base/threading/periodic_rt_thread.hpp"
#include "rtc_base/threading/seqlock.hpp"
#include "rtc_base/timing/rt_tick_timing_sample.hpp"
#include "rtc_base/timing/thread_timing_producer.hpp"
#include "rtc_controllers/catching/planner_cycle.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace integrated_bringup {

class CatchingPlannerThread final : public rtc::PeriodicRtThread {
 public:
  /// Per-wake timing ring (drained by the controller's aux timer into
  /// `<session>/timing/planner_timing_log.csv`). One row per plan (an
  /// empty poll leaves none); sized for ~25 s of 20 Hz plans, several drain
  /// periods.
  static constexpr std::size_t kTimingCapacity = 512;
  using TimingBuffer = rtc::ThreadTimingProducer<rtc::RtTickTimingPayload, kTimingCapacity>;
  /// Per-wake records for planner_events.csv. Same drain as the
  /// timing ring; a full ring drops the NEWEST row and counts it.
  static constexpr std::size_t kEventCapacity = 512;
  using EventQueue = rtc::SpscQueue<rtc::catching::PlannerCycleRecord, kEventCapacity>;

  /// `cycle`, the accepted-trajectory counter and the timing ring are owned by
  /// the controller and outlive this thread (the controller joins it before
  /// destroying any of them). The ring lives with the controller, not here, so
  /// the aux drain timer never has to touch this object — it can be joined and
  /// replaced while the timer keeps running. `accepted` only grows; its value
  /// at StartWith is "nothing new". `poll_period_s` > 0 is the timer,
  /// `replan_interval_s` (planner.wake_timeout_s) the plan cadence without new
  /// trajectories.
  CatchingPlannerThread(rtc::catching::PlannerCycle& cycle,
                        const std::atomic<std::uint64_t>& accepted, double poll_period_s,
                        double replan_interval_s, TimingBuffer& timing,
                        EventQueue& events) noexcept;

  /// Joins BEFORE the members go: the base destructor also joins, but by then
  /// this class's members — and its OnTick override — are gone, and the loop
  /// could still be inside OnTick.
  ~CatchingPlannerThread() override;

  CatchingPlannerThread(const CatchingPlannerThread&) = delete;
  CatchingPlannerThread& operator=(const CatchingPlannerThread&) = delete;
  CatchingPlannerThread(CatchingPlannerThread&&) = delete;
  CatchingPlannerThread& operator=(CatchingPlannerThread&&) = delete;

  /// Start the loop with the layout role's thread config, on the base
  /// schedule at `1 / poll_period_s`. The trajectories accepted so far are
  /// not new to it.
  void StartWith(const rtc::ThreadConfig& thread_config);

  /// Resume after a Pause. The first wake after it plans the newest box at
  /// once (counted as an interval plan), whatever the re-plan interval: the
  /// trajectories accepted while paused are neither missed nor input. One
  /// accepted after this call is input.
  void ResumeFromNow() noexcept;

  // ── Observation (any thread, relaxed) ────────────────────────────────────
  /// Plans started for a newly accepted trajectory, and for the re-plan
  /// interval alone.
  [[nodiscard]] std::uint64_t InputWakeCount() const noexcept {
    return input_wakes_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] std::uint64_t IntervalWakeCount() const noexcept {
    return interval_wakes_.load(std::memory_order_relaxed);
  }

  /// Accepted trajectories a later one replaced before a plan started for
  /// them. Approximate by one: a trajectory that lands between a plan's
  /// counter read and its box read is read by that plan yet still counted
  /// when the next plan finds a newer one; and those accepted between the
  /// last plan and a Pause are dropped by ResumeFromNow, neither planned nor
  /// counted. InputWakeCount + MissedSnapshotCount is exact: the acceptances
  /// the plans have accounted for.
  [[nodiscard]] std::uint64_t MissedSnapshotCount() const noexcept {
    return missed_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] std::uint64_t PublishedCount() const noexcept {
    return published_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] std::uint64_t SupersededCount() const noexcept {
    return superseded_.load(std::memory_order_relaxed);
  }

  /// Plans that saw a trial reset in the RT state.
  [[nodiscard]] std::uint64_t ResetSeenCount() const noexcept {
    return resets_seen_.load(std::memory_order_relaxed);
  }

  /// Event rows the ring had no room for.
  [[nodiscard]] std::uint64_t EventDropCount() const noexcept {
    return event_drops_.load(std::memory_order_relaxed);
  }

  /// The last plan's record (SeqLock: a torn read is impossible).
  [[nodiscard]] rtc::catching::PlannerCycleRecord LastRecord() const noexcept {
    return last_record_.Load();
  }

 protected:
  void OnTick() noexcept override;

  /// A timing row is a plan, and plans follow vision and the re-plan
  /// interval, not the poll period: |actual period − budget| is not jitter.
  [[nodiscard]] bool JitterMeaningful() const noexcept override { return false; }

 private:
  rtc::catching::PlannerCycle& cycle_;
  const std::atomic<std::uint64_t>& accepted_;
  double frequency_hz_;
  std::int64_t replan_interval_ns_;
  TimingBuffer& timing_;
  EventQueue& events_;
  // The loop's own (written by it alone; StartWith seeds them before it runs).
  std::uint64_t last_planned_{0};  ///< `accepted_` as the last plan read it
  std::int64_t last_plan_start_ns_{0};
  bool planned_once_{false};
  std::atomic<bool> rebase_{false};          ///< ResumeFromNow → the next wake
  std::atomic<std::uint64_t> rebase_to_{0};  ///< `accepted_` at ResumeFromNow
  std::atomic<std::uint64_t> event_drops_{0};
  rtc::SeqLock<rtc::catching::PlannerCycleRecord> last_record_{};
  std::atomic<std::uint64_t> input_wakes_{0};
  std::atomic<std::uint64_t> interval_wakes_{0};
  std::atomic<std::uint64_t> missed_{0};
  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> superseded_{0};
  std::atomic<std::uint64_t> resets_seen_{0};
};

}  // namespace integrated_bringup

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_CATCHING_PLANNER_THREAD_HPP_
