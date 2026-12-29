#ifndef RTC_MPC_REFERENCE_CONTACT_MODE_MANAGER_HPP_
#define RTC_MPC_REFERENCE_CONTACT_MODE_MANAGER_HPP_

/// @file contact_mode_manager.hpp
/// @brief The one owner of the contact timing: a fixed list of contact phases
///        on the clock, from which the window (@ref ContactSchedule), the
///        lift-off of a swing under way and the stance after a landing are read.
///
/// Owner: the MPC thread (SCHED_FIFO — RT path). `Init` is configure time;
/// `Advance` and the owner accessors run on the owner thread, allocate nothing
/// and throw nothing. `RequestGait`, `SetPolicyEnabled` and `RequestReset` may
/// be called from any thread (lock-free atomics, consumed by the next Advance).
///
/// A **phase** is a stretch of one contact mode of one gait. The list holds the
/// phase under way and every later one up to the window's end; phases are
/// appended from the gait table as the window moves and dropped once over. A
/// phase of tile `k` starts at `anchor + k·T + switching_time[j]` (integer tile
/// index, no accumulated sums), so a long walk does not drift off its anchor.
///
/// Each `Advance(t, …)`:
///  1. a pending `RequestReset` (or the first Advance) starts gait 0 at `t`
///     (epoch +1);
///  2. phases over by `t` are dropped; a pending switch whose time `t_s ≤ t` is
///     thereby complete;
///  3. a `RequestGait(i)` commits gait `i` (it also turned the policy off —
///     the request latches until `SetPolicyEnabled(true)`);
///  4. with the policy on and `t ≥ last commit + min_dwell`, @ref NextGait moves
///     the target;
///  5. the window `[t, t + horizon + switch_lead)` is read off the list.
///
/// Three edits change the timing, and only what follows the edited event moves:
///  - **Switch.** A commit at `t_r` (epoch +1) fixes `t_s` once: the first event
///    of the running gait at or after `t_r + switch_lead` whose new mode is that
///    gait's full support (@ref ModeUnion); a gait with a single mode switches at
///    `t_r + switch_lead`; with no such event in the window, `t_s` = the window
///    end at `t_r`. The phases from `t_s` on are replaced by the target gait's,
///    entered at @ref EntryPhase. A later commit while the switch is pending
///    replaces the target (last request wins) and keeps `t_s`; a commit back to
///    the running gait cancels it: the running gait's own phases come back.
///  - **Stretch** (@ref StretchSupport). One full support gets longer: the
///    touch-down that starts it keeps its time, every later event comes that much
///    later. How much is kept with that support, so asking again for the same
///    total adds nothing. A switch replaced or cancelled at the touch-down that
///    starts a stretched support keeps the stretch.
///  - **Shift** (@ref ShiftLanding). The touch-down that ends the single support
///    under way, and every event after it, moves; the lift-off before it stays.
///
/// Each edit, and each start, counts one up in the **revision**
/// (`ScheduleView::revision`): two windows of one revision are two views of the
/// same events, the later one further along.
///
/// `kCapacity` cannot occur after a successful Init (the Init bound).

#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/gait_policy.hpp"
#include "rtc_mpc/reference/gait_table.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace rtc::mpc {

enum class ContactModeError {
  kNoError = 0,
  kInvalidTable,    ///< @ref ValidateGaitTable refused the table
  kInvalidHorizon,  ///< horizon not finite or ≤ 0
  kCapacity,        ///< `ceil((horizon + switch_lead) / MinPhase) + 2 > kMaxScheduleEvents`
  kNotInitialised,  ///< Advance before a successful Init
  kNonFiniteTime,   ///< `t` NaN / ±inf
  kTimeWentBack,    ///< `t` below the previous Advance
};

class ContactModeManager {
 public:
  /// @brief Take `table` (validated) and the MPC horizon. On failure nothing
  ///        changes. The first Advance after a successful Init starts gait 0.
  [[nodiscard]] ContactModeError Init(const GaitTable& table, double horizon_s) noexcept;

  /// @brief Run one step at `t` (see file comment). `cmd` with `valid == false`
  ///        reads as zero; only `v_x · v_y · omega_z · valid` are read. On error
  ///        the schedule stays as it was.
  [[nodiscard]] ContactModeError Advance(double t, const FilteredCommand& cmd,
                                         const PlanarVelocity& measured) noexcept;

  [[nodiscard]] const ContactSchedule& schedule() const noexcept { return schedule_; }

  /// @brief The current window with its two ends completed (@ref ScheduleView).
  ///        Valid until the next call that is not const.
  [[nodiscard]] ScheduleView View() const noexcept;

  /// @brief Owner thread, before the Advance at `t`: the full support under way
  ///        at `t` when a touch-down started it, else the next one a touch-down
  ///        starts, is `total_s` longer than the gait table's in all. A total at
  ///        or below what that support already has changes nothing; so do an
  ///        input not finite, a total ≤ 0, `t` before the last Advance, nothing
  ///        started, and a window without a touch-down into full support that a
  ///        lift-off follows.
  /// @return what was added [s].
  double StretchSupport(double t, double total_s) noexcept;

  /// @brief Owner thread, after the Advance at `t`: the touch-down that ends the
  ///        swing under way comes `by_s` later (negative: sooner), and every
  ///        event after it with it; the window is read anew. Nothing changes
  ///        (false) for an input not finite or 0, a `t` that is not the last
  ///        Advance's, a next event that is no touch-down into full support, and
  ///        a touch-down that would come at `t` or before.
  [[nodiscard]] bool ShiftLanding(double t, double by_s) noexcept;

  /// @brief When the full support under way at `t` started, if a touch-down
  ///        started it. false (output untouched): none, a stand, or `t` is before the
  ///        last Advance.
  [[nodiscard]] bool LandedAt(double t, double& touch_down) const noexcept;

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
  /// @brief The gait of the phase under way (0 before the first Advance).
  [[nodiscard]] std::uint32_t current_gait() const noexcept { return phases_[0].gait; }

  /// @brief The pending switch's target, else the running gait.
  [[nodiscard]] std::uint32_t target_gait() const noexcept { return phases_[switch_].gait; }

  [[nodiscard]] bool switch_pending() const noexcept { return switch_ != 0; }

  /// @brief When the pending or, without one, the last switch takes over [s]
  ///        (0 when there was none).
  [[nodiscard]] double switch_time() const noexcept { return t_switch_; }

  [[nodiscard]] bool initialized() const noexcept { return initialized_; }

  [[nodiscard]] const GaitTable& table() const noexcept { return table_; }

  /// @brief When contact `contact` is in swing at `t`, between the last Advance
  ///        and the window's end: the time that swing started. A contact off since
  ///        the gait under way then took over (its start, a reset or a switch
  ///        into a swing phase) has no lift-off: `t_lo` is the take-over and
  ///        `clamped` is set. false (outputs untouched) when the contact is in
  ///        stance at `t`, out of range, `t` is outside that range, or nothing is started yet.
  [[nodiscard]] bool SwingStart(std::size_t contact, double t, double& t_lo,
                                bool& clamped) const noexcept;

 private:
  /// Where a gait's tiling stands: what it takes to append its next phase.
  struct Tiling {
    double anchor{0.0};  ///< [s] phase 0 of tile 0
    std::int64_t tile{0};
    std::uint32_t index{0};  ///< the table's phase the last one appended starts with
    std::uint32_t gait{0};
  };

  struct Phase {
    double start{0.0};    ///< [s]
    double stretch{0.0};  ///< [s] how much longer than the table's it was made
    std::int64_t tile{0};
    std::uint32_t mode{0};
    std::uint32_t gait{0};
    std::uint32_t index{0};  ///< the table's phase it starts with
    bool entry{false};       ///< its gait took over here
    bool landing{false};     ///< full support a touch-down started
  };

  /// The start of a contact's swing (@ref SwingStart).
  struct Lift {
    double start{0.0};
    bool clamped{false};
  };

  /// `lift` once `phase`, which follows the mode `before`, has started.
  static void Track(const Phase& phase, std::uint32_t before, std::uint32_t bit,
                    Lift& lift) noexcept;

  /// The window's events, the phase under way, a switch without a mode change
  /// and the one phase a stretch leaves past the end.
  static constexpr std::size_t kMaxPhases = kMaxScheduleEvents + 3;

  void Start(double t) noexcept;
  /// Drops what is over by `t` and appends up to `end`. false: no room.
  [[nodiscard]] bool MoveTo(double t, double end) noexcept;
  void DropFirst() noexcept;
  /// `phase` is the one under way now, `before` the mode it follows.
  void Enter(std::uint32_t before, const Phase& phase) noexcept;
  /// Whole tiles between the only phase and `t` are skipped.
  void SkipTiles(double t) noexcept;
  [[nodiscard]] bool Extend(double end) noexcept;
  /// The next phase of `tiling` after its last one. false: it never ends.
  [[nodiscard]] bool Next(const Tiling& tiling, Phase& out) const noexcept;
  [[nodiscard]] bool Append(const Phase& phase) noexcept;
  /// Every event after phase `i`, and the tilings they come from, `delay_s` later.
  void Delay(std::size_t i, double delay_s) noexcept;
  [[nodiscard]] std::size_t PhaseAt(double t) const noexcept;
  /// The full support @ref StretchSupport works on at `t`, in a window that ends
  /// at `end`; `n_phases_` when there is none.
  [[nodiscard]] std::size_t LandingAt(double t, double end) const noexcept;
  [[nodiscard]] bool Commit(std::uint32_t gait, double t) noexcept;
  [[nodiscard]] double SwitchTime(double t_r) const noexcept;
  [[nodiscard]] bool Read(double t, ContactSchedule& out) const noexcept;
  /// Reads the window at `t` into `schedule_`, a new id when it differs. false: no room.
  [[nodiscard]] bool Refresh(double t) noexcept;

  /// `t + horizon + switch_lead`, summed in that order (the documented window end).
  [[nodiscard]] double WindowEnd(double t) const noexcept {
    return t + horizon_ + table_.switch_lead;
  }

  GaitTable table_{};
  ContactSchedule schedule_{};
  ContactSchedule scratch_{};
  std::array<Phase, kMaxPhases> phases_{};
  std::array<Lift, kMaxContactBits> lift_{};  ///< of the contacts up in phases_[0]
  Tiling running_{};  ///< of phases_[0]'s gait: up to the switch when one is pending
  Tiling next_{};     ///< the target's, when a switch is pending
  std::size_t n_phases_{0};
  std::uint32_t before_{0};  ///< the mode phases_[0] followed (its own when it followed none)
  std::size_t switch_{0};    ///< the pending target's first phase; 0 = none pending
  double t_switch_{0.0};
  double horizon_{0.0};
  double last_commit_{0.0};
  double last_t_{0.0};
  std::uint64_t epoch_{0};
  std::uint64_t revision_{0};  ///< keeps counting across Init, as the epoch
  bool initialized_{false};

  std::atomic<std::int64_t> requested_gait_{-1};
  std::atomic<bool> policy_enabled_{true};
  std::atomic<bool> reset_requested_{false};
  static_assert(std::atomic<std::int64_t>::is_always_lock_free);
  static_assert(std::atomic<bool>::is_always_lock_free);
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_CONTACT_MODE_MANAGER_HPP_
