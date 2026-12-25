#ifndef RTC_MPC_REFERENCE_GAIT_SCHEDULER_HPP_
#define RTC_MPC_REFERENCE_GAIT_SCHEDULER_HPP_

/// @file gait_scheduler.hpp
/// @brief Tiles gait templates over a moving window into a @ref ContactSchedule
///        and runs the automatic gait transition policy.
///
/// Owner: the MPC thread (SCHED_FIFO — RT path). `Init` is configure time;
/// `Advance` and the owner accessors run on the owner thread, allocate nothing
/// and throw nothing. `RequestGait`, `SetPolicyEnabled` and `RequestReset` may
/// be called from any thread (lock-free atomics, consumed by the next Advance).
///
/// Each `Advance(t, …)`:
///  1. a pending `RequestReset` re-anchors gait 0 at `t` (epoch +1); a step
///     (@ref RequestStep) whose touch-down is at or behind `t` is over;
///  2. a pending switch whose time `t_s ≤ t` completes: the target gait runs
///     from `t_s` (its entry phase, below);
///  3. a `RequestGait(i)` commits gait `i` (it also turned the policy off —
///     the request latches until `SetPolicyEnabled(true)`);
///  4. with the policy on and `t ≥ last commit + min_dwell`, the rule of
///     @ref GaitTemplate moves the target one gait up or down (faster first),
///     clamped to `[0, n_gaits − 1]`;
///  5. the window `[t, t + horizon + switch_lead)` is rebuilt.
///
/// A commit at `t_r` (epoch +1) fixes the switch time once:
/// `t_s` = the first event of the running gait at or after `t_r + switch_lead`
/// whose new mode is that gait's full support (@ref ModeUnion); a gait with a
/// single mode switches at `t_r + switch_lead`; if the window has no such
/// event, `t_s` = the window end at `t_r`. A later commit while the switch is
/// pending replaces its target (last request wins) and keeps `t_s`; a commit
/// back to the running gait cancels it.
///
/// At `t_s` the target gait enters at a full-support phase: one entered from
/// the running gait's mode just before `t_s` when it has one (the stride
/// carries on: the swing foot lands into double support and the other lifts
/// next), else its first full-support phase, else phase 0 (a single-mode gait
/// or one without full support). It is anchored so that phase starts at `t_s`.
///
/// `kCapacity` cannot occur after a successful Init (the Init bound); if it
/// did, the gait state would have advanced while the published schedule stays
/// the previous one.
///
/// Tiling: phase j of tile k starts at `anchor + k·T + switching_time[j]`
/// (integer tile index, no accumulated sums).
///
/// @ref ShiftClock runs the gait later by a given time from the next Advance on:
/// every event still to come — of the running gait, and the pending switch
/// with its target's tiling — moves by it, as does the time the running gait
/// took over (@ref SwingStart's floor). It is how a touch-down that came late
/// keeps the support that follows it as long as planned (the caller holds
/// the clock while it waits).
///
/// @ref StretchSupport makes one full support longer and leaves the touch-down
/// that starts it where it is: the gait's own time stands still for the added
/// time from just after that touch-down on (or from `t`, when it has passed),
/// so every event before it keeps its time and every event after it — the
/// lift-off that ends the support, a pending switch, all later ones — comes
/// that much later. The stretched support is the one under way at `t` when a
/// touch-down started it, else the one the next touch-down starts; its length
/// is counted once per touch-down and never taken back. The gait phase
/// (@ref GaitPhase) stands still with it.
///
/// @ref ShortenNextSwing makes one swing that has not started shorter: its
/// touch-down and every event after it come that much earlier, and every event
/// before that touch-down — its own lift-off too — keeps its time. No support
/// gets shorter and no event is passed over. One swing at a time: the next can
/// be shortened once that touch-down is behind. A reset or a completed switch
/// drops it. The gait phase jumps forward by the cut at that touch-down.
///
/// @ref RequestStep puts one swing of one contact into a gait that has a single
/// mode (standing), outside the gait table: that contact is off from the
/// lift-off to the touch-down and every other event is as it was. While that
/// step is under way — from the request to its touch-down — steps 3 and 4 of
/// Advance are skipped (a `RequestGait` stays latched and commits at the first
/// Advance at or after the touch-down), @ref StretchSupport changes nothing,
/// and @ref ShiftClock moves the touch-down, and the lift-off while it is still
/// to come. A reset or @ref DropStep drops it. The gait phase does not see it.
///
/// Two owner-thread readers for the reference builder: @ref PhaseInfo (the
/// running and pending gaits' anchors and periods, for @ref GaitPhase at any
/// node time) and @ref SwingStart (the lift-off of a swing already under way
/// at `t`, which the window — it starts at `t` — cannot show).

#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/gait_table.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace rtc::mpc {

/// @brief What @ref GaitPhase needs: the running gait's tiling, and the
///        pending switch's (its target applies from `t_switch` on).
struct GaitPhaseInfo {
  double anchor{0.0};       ///< [s] running gait, phase 0 of tile 0
  double period{0.0};       ///< [s] running gait
  double t_switch{0.0};     ///< [s] valid when `pending`
  double next_anchor{0.0};  ///< [s] target gait, valid when `pending`
  double next_period{0.0};  ///< [s] target gait, valid when `pending`
  bool pending{false};
  bool single_mode{false};       ///< running gait has one mode (no stride to phase)
  bool next_single_mode{false};  ///< target gait has one mode
  /// A stretched support (@ref GaitScheduler::StretchSupport): the anchors hold
  /// for `t ≥ pause_end`; before it the gait's own time is
  /// `min(t + pause, pause_end)`. 0 = none.
  double pause{0.0};      ///< [s]
  double pause_end{0.0};  ///< [s] valid when `pause > 0`
  /// A shortened swing (@ref GaitScheduler::ShortenNextSwing): from the gait
  /// time `cut_start` (its touch-down) on, the running gait is `cut` ahead of
  /// its anchor. 0 = none.
  double cut{0.0};        ///< [s]
  double cut_start{0.0};  ///< [s] valid when `cut > 0`
};

/// @brief The gait phase at `t`: `((t − anchor) mod period) / period ∈ [0, 1)`
///        of the running gait, or of the target gait for `t ≥ t_switch` when a
///        switch is pending. Tile-index arithmetic, strictly inside `[0, 1)`.
[[nodiscard]] double GaitPhase(const GaitPhaseInfo& info, double t) noexcept;

/// @brief Whether the gait in force at `t` (the target from `t_switch` on
///        when a switch is pending, else the running one) has a single mode.
[[nodiscard]] bool SingleModeAt(const GaitPhaseInfo& info, double t) noexcept;

/// @brief Measured planar base velocity (v_x, v_y in the yaw-aligned base frame).
struct PlanarVelocity {
  double v_x{0.0};      ///< [m/s]
  double v_y{0.0};      ///< [m/s]
  double omega_z{0.0};  ///< [rad/s]
};

enum class GaitSchedulerError {
  kNoError = 0,
  kInvalidTable,    ///< @ref ValidateGaitTable refused the table
  kInvalidHorizon,  ///< horizon not finite or ≤ 0
  kCapacity,        ///< `ceil((horizon + switch_lead) / MinPhase) + 2 > kMaxScheduleEvents`
  kNotInitialised,  ///< Advance before a successful Init
  kNonFiniteTime,   ///< `t` NaN / ±inf
  kTimeWentBack,    ///< `t` below the previous Advance
};

class GaitScheduler {
 public:
  /// @brief Take `table` (validated) and the MPC horizon. On failure nothing
  ///        changes. The first Advance after a successful Init anchors gait 0.
  [[nodiscard]] GaitSchedulerError Init(const GaitTable& table, double horizon_s) noexcept;

  /// @brief Run one step at `t` (see file comment). `cmd` with `valid == false`
  ///        reads as zero; only `v_x · v_y · omega_z · valid` are read. On error
  ///        the schedule stays as it was.
  [[nodiscard]] GaitSchedulerError Advance(double t, const FilteredCommand& cmd,
                                           const PlanarVelocity& measured) noexcept;

  [[nodiscard]] const ContactSchedule& schedule() const noexcept { return schedule_; }

  /// @brief Owner thread: run the gait `delay_s` later (file comment), seen by
  ///        the accessors at once and by the window at the next Advance. A
  ///        delay not finite or ≤ 0, or nothing anchored yet, changes nothing.
  void ShiftClock(double delay_s) noexcept;

  /// @brief Owner thread, before the Advance at `t`: the full support under way
  ///        at `t`, or the next one (file comment), is `total_s` longer than the
  ///        gait table's in all. A total at or below what that support already
  ///        has changes nothing; so do an input not finite, a total ≤ 0, `t`
  ///        before the last Advance, nothing anchored, a step under way
  ///        (@ref RequestStep), and a window without a touch-down into full
  ///        support that a lift-off follows.
  /// @return what was added [s].
  double StretchSupport(double t, double total_s) noexcept;

  /// @brief What is known at `t` of the swing that starts next.
  struct NextSwing {
    std::uint32_t contact{0};  ///< the contact that lifts
    double lift_off{0.0};      ///< [s]
    double touch_down{0.0};    ///< [s]
    bool full_support{false};  ///< every contact of the running gait is down at `t`
  };

  /// @brief Owner thread: the first lift-off after `t` of the running gait and
  ///        the touch-down that ends it. false (out untouched) when nothing is
  ///        anchored, `t` is not finite, a switch is pending, the gait has one
  ///        mode, or that lift-off takes more than one contact off.
  [[nodiscard]] bool FindNextSwing(double t, NextSwing& out) const noexcept;

  /// @brief Owner thread, before the Advance at `t` (after a StretchSupport):
  ///        the swing @ref FindNextSwing gives lands `cut_s` earlier, and as
  ///        much less as keeps it `min_swing_s` long (file comment). Nothing
  ///        changes when that swing starts less than `lead_s` after `t`, a
  ///        shortened swing has not landed yet, a stretched support's pause
  ///        is still ahead of that lift-off, the swing runs over more than
  ///        one phase of the table, an input is not finite or `cut_s ≤ 0`, or
  ///        `t` is before the last Advance.
  /// @return what was taken off [s].
  double ShortenNextSwing(double t, double cut_s, double lead_s, double min_swing_s) noexcept;

  /// @brief Owner thread, before the Advance at `t`: contact `contact` lifts at
  ///        `t + lead_s` and touches down `swing_s` later (file comment), epoch
  ///        +1. Refused (nothing changes) unless the running gait has a single
  ///        mode with that contact and at least one other in it, no switch is
  ///        pending, no `RequestGait` waits for the next Advance, and no step
  ///        is under way; also for an input not finite, `lead_s < 0`,
  ///        `swing_s ≤ 0`, `t` before the last Advance, a contact out of range
  ///        or nothing anchored.
  /// @return whether the step was taken on.
  [[nodiscard]] bool RequestStep(double t, std::uint32_t contact, double lead_s,
                                 double swing_s) noexcept;

  /// @brief Owner thread: the step under way is over, lifted or not — its
  ///        contact is on again from the next Advance (epoch +1). Nothing
  ///        changes when there is none.
  void DropStep() noexcept;

  /// @brief The step under way (@ref RequestStep).
  struct StepInfo {
    std::uint32_t contact{0};  ///< the contact that lifts
    double lift_off{0.0};      ///< [s]
    double touch_down{0.0};    ///< [s]
  };

  /// @brief Owner thread: whether a step is under way — requested and its
  ///        touch-down not yet at or behind the last Advance.
  [[nodiscard]] bool step_pending() const noexcept { return step_; }

  /// @brief Owner thread: the step under way. false (out untouched) when none.
  [[nodiscard]] bool PendingStep(StepInfo& out) const noexcept;

  /// @brief Owner thread: what a shortened swing still to land takes off [s]; 0 = none.
  [[nodiscard]] double pending_cut() const noexcept { return cut_; }

  // ── Any thread ──────────────────────────────────────────────────────────────
  /// @brief Force gait `index` and turn the policy off (latched). An index out
  ///        of range is dropped at the next Advance.
  void RequestGait(std::uint32_t index) noexcept;
  void SetPolicyEnabled(bool enabled) noexcept;
  void RequestReset() noexcept;

  [[nodiscard]] bool policy_enabled() const noexcept {
    return policy_enabled_.load(std::memory_order_acquire);
  }

  // ── Owner thread ────────────────────────────────────────────────────────────
  [[nodiscard]] std::uint32_t current_gait() const noexcept { return current_; }

  /// @brief The pending switch's target, else the running gait.
  [[nodiscard]] std::uint32_t target_gait() const noexcept { return pending_ ? target_ : current_; }

  [[nodiscard]] bool switch_pending() const noexcept { return pending_; }

  [[nodiscard]] double switch_time() const noexcept { return WallTime(t_switch_); }

  [[nodiscard]] bool initialized() const noexcept { return initialized_; }

  [[nodiscard]] const GaitTable& table() const noexcept { return table_; }

  /// @brief The tiling @ref GaitPhase reads. false (out untouched) before the
  ///        first Advance anchored a gait.
  [[nodiscard]] bool PhaseInfo(GaitPhaseInfo& out) const noexcept;

  /// @brief When contact `contact` is in swing at `t` (its bit off in the
  ///        running gait's mode), the time that swing started: the last phase
  ///        start in `(since, t]` where the bit went off, `since` being when
  ///        the running gait took over (its first anchoring, a reset, or the
  ///        last completed switch). If the bit was already off at `since` and
  ///        never went on → off after it, `t_lo = since` and `clamped` is set
  ///        (a gait without full support, or a reset into a swing phase).
  ///        For the contact of a step under way (@ref RequestStep) that has
  ///        lifted, `t_lo` is that lift-off.
  ///        false (outputs untouched) when the contact is in stance at `t`,
  ///        out of range, or nothing is anchored yet.
  [[nodiscard]] bool SwingStart(std::size_t contact, double t, double& t_lo,
                                bool& clamped) const noexcept;

 private:
  void Commit(std::uint32_t gait, double t) noexcept;
  [[nodiscard]] double SwitchTime(double t_r) const noexcept;
  [[nodiscard]] bool Build(double t, ContactSchedule& out) const noexcept;
  /// The pending target's entry phase (see file comment), which starts at t_s.
  [[nodiscard]] std::size_t EntryPhaseOfTarget() const noexcept;
  void CompleteIfDue(double t) noexcept;
  /// Every time of the tiling moved by `delay_s`.
  void ShiftTiling(double delay_s) noexcept;
  /// The running gait's touch-down that started the full support at the gait
  /// time `x`. false when `x` is in none, or no touch-down started it.
  [[nodiscard]] bool LandingUnder(double x, double& landing) const noexcept;
  /// A re-anchored tiling: no stretch, no shortened swing, and never moved.
  void ForgetStretch() noexcept;
  /// The shortened swing's touch-down is behind `t`: the anchors take the cut.
  void FoldCutIfPassed(double t) noexcept;
  /// The first lift-off of one contact after the gait time `x`, and the phase
  /// (tile, index) that touches it down.
  [[nodiscard]] bool NextSwingAfter(double x, NextSwing& out, std::int64_t& tile,
                                    std::size_t& phase) const noexcept;
  /// Just before the pending switch, clear of its own event's rounding.
  [[nodiscard]] double BeforeSwitch() const noexcept;
  /// The tiling below (anchors, switch, take-over) is in the gait's own time,
  /// which is the clock's from `pause_end_` on (@ref GaitPhaseInfo::pause):
  /// a clock time in gait time, and a gait time (of an event) on the clock.
  [[nodiscard]] double GaitTime(double t) const noexcept;
  [[nodiscard]] double WallTime(double x) const noexcept;

  /// `t + horizon + switch_lead`, summed in that order (the documented window end).
  [[nodiscard]] double WindowEnd(double t) const noexcept {
    return t + horizon_ + table_.switch_lead;
  }

  GaitTable table_{};
  ContactSchedule schedule_{};
  ContactSchedule scratch_{};
  double horizon_{0.0};
  double anchor_{0.0};
  double t_switch_{0.0};
  double next_anchor_{0.0};     ///< the pending target's anchor (its entry phase at t_s)
  std::size_t entry_phase_{0};  ///< the pending target's entry phase, set at commit
  /// After a completed switch: the running gait's entry phase starts at
  /// exactly `taken_start_` (t_s), not at the anchor's recomputation of it.
  bool entry_taken_{false};
  std::size_t taken_phase_{0};
  double taken_start_{0.0};
  bool entry_landing_{false};  ///< that phase started with a touch-down
  bool moved_{false};          ///< a shift or a stretch moved the tiling since it was anchored
  // The stretched support (file comment); pause_ 0 = none.
  double pause_{0.0};            ///< [s]
  double pause_end_{0.0};        ///< [s]
  double stretch_landing_{0.0};  ///< its touch-down, in gait time
  double stretch_total_{0.0};    ///< [s] how much longer it is in all; 0 = none yet
  // The shortened swing (file comment); cut_ 0 = none. From phase `cut_phase_`
  // of tile `cut_tile_` on, the running gait's events are `cut_` earlier.
  double cut_{0.0};  ///< [s]
  std::int64_t cut_tile_{0};
  std::size_t cut_phase_{0};
  // The step under way (file comment), on the clock (not in gait time: the
  // gait it is put into has one mode, so its own time moves no event).
  bool step_{false};
  std::uint32_t step_bit_{0};
  double step_lift_{0.0};  ///< [s]
  double step_land_{0.0};  ///< [s]
  double since_{0.0};      ///< when the running gait took over (SwingStart's floor)
  double last_commit_{0.0};
  double last_t_{0.0};
  std::uint64_t epoch_{0};
  std::uint32_t current_{0};
  std::uint32_t target_{0};
  bool pending_{false};
  bool anchored_{false};
  bool initialized_{false};

  std::atomic<std::int64_t> requested_gait_{-1};
  std::atomic<bool> policy_enabled_{true};
  std::atomic<bool> reset_requested_{false};
  static_assert(std::atomic<std::int64_t>::is_always_lock_free);
  static_assert(std::atomic<bool>::is_always_lock_free);
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_GAIT_SCHEDULER_HPP_
