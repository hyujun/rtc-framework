#include "integrated_bringup/controllers/catching/planner_thread.hpp"

#include "rtc_base/types/types.hpp"  // rtc::SteadyNowNs

#include <cmath>

namespace integrated_bringup {

CatchingPlannerThread::CatchingPlannerThread(rtc::catching::PlannerCycle& cycle,
                                             const std::atomic<std::uint64_t>& accepted,
                                             double poll_period_s, double replan_interval_s,
                                             TimingBuffer& timing, EventQueue& events) noexcept
    : cycle_(cycle),
      accepted_(accepted),
      // The base refuses a non-positive frequency (the parser bounds the period).
      frequency_hz_(poll_period_s > 0.0 ? 1.0 / poll_period_s : 0.0),
      replan_interval_ns_(std::llround(replan_interval_s * 1e9)),
      timing_(timing),
      events_(events) {}

CatchingPlannerThread::~CatchingPlannerThread() {
  Join();
}

void CatchingPlannerThread::StartWith(const rtc::ThreadConfig& thread_config) {
  SetTimingProducer(&timing_);
  // Before the loop exists: the trajectories accepted so far are not new to it.
  last_planned_ = accepted_.load(std::memory_order_acquire);
  planned_once_ = false;
  rtc::PeriodicRtThreadConfig cfg;
  cfg.thread_config = thread_config;
  cfg.frequency_hz = frequency_hz_;
  Start(cfg);
}

void CatchingPlannerThread::ResumeFromNow() noexcept {
  // The count NOW, not at the next wake: a trajectory accepted between this
  // call and that wake is new to it.
  rebase_to_.store(accepted_.load(std::memory_order_acquire), std::memory_order_relaxed);
  rebase_.store(true, std::memory_order_release);
  Resume();
}

void CatchingPlannerThread::OnTick() noexcept {
  // The rebase first: `seen` is then read after ResumeFromNow's count, so it
  // is never behind it.
  if (rebase_.exchange(false, std::memory_order_acq_rel)) {
    // Accepted while paused: not missed, not input — but planned now, by the
    // newest box: a pause shorter than the re-plan interval must not hold it.
    last_planned_ = rebase_to_.load(std::memory_order_relaxed);
    planned_once_ = false;
  }
  // Read BEFORE the plan: a trajectory accepted while it runs (a trial reset's
  // included) moves the counter past this value and is planned next wake.
  const std::uint64_t seen = accepted_.load(std::memory_order_acquire);
  const std::int64_t now = rtc::SteadyNowNs();
  const bool input = seen != last_planned_;
  const bool interval = !planned_once_ || now - last_plan_start_ns_ >= replan_interval_ns_;
  if (!input && !interval) {
    SuppressTimingThisTick();  // nothing to plan: not a tick of the planner
    return;
  }
  if (input) {
    if (seen - last_planned_ > 1U) {
      missed_.fetch_add(seen - last_planned_ - 1U, std::memory_order_relaxed);
    }
    input_wakes_.fetch_add(1, std::memory_order_relaxed);
  } else {
    interval_wakes_.fetch_add(1, std::memory_order_relaxed);
  }
  last_planned_ = seen;
  last_plan_start_ns_ = now;
  planned_once_ = true;

  const rtc::catching::NowReal wake{now};
  MarkStateAcquired();
  const rtc::catching::PlannerCycleRecord rec = cycle_.Run(wake);
  MarkComputeDone();
  // A reset needs nothing here: a trajectory accepted for the new trial during
  // this plan has moved the counter past `seen`, so the next wake plans it; a
  // plan computed for the ended trial is refused by the RT's reset floor
  // (JudgePlan (f)).
  if (rec.reset_seen) {
    resets_seen_.fetch_add(1, std::memory_order_relaxed);
  }
  if (rec.outcome == rtc::catching::CycleOutcome::kPublished) {
    published_.fetch_add(1, std::memory_order_relaxed);
  } else if (rec.outcome == rtc::catching::CycleOutcome::kSuperseded) {
    superseded_.fetch_add(1, std::memory_order_relaxed);
  }
  last_record_.Store(rec);
  if (PlannerEventWorthRecording(rec) && !events_.Push(rec)) {
    event_drops_.fetch_add(1, std::memory_order_relaxed);
  }
}

}  // namespace integrated_bringup
