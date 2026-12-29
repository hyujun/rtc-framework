#ifndef RTC_MPC_REFERENCE_STEP_DECISION_HPP_
#define RTC_MPC_REFERENCE_STEP_DECISION_HPP_

/// @file step_decision.hpp
/// @brief What the DCM step planner proposed on one MPC tick
///        (dcm_step_planner.hpp) and what the contact timing took of it — a
///        diagnostic read-out, never an input.

#include <cstdint>
#include <limits>
#include <type_traits>

namespace rtc::mpc {

/// @brief Why there is a proposal or not. Logged as a number: append only.
enum class StepDecisionReason : std::int32_t {
  kOff = -1,          ///< the planner is off, or that tick built no reference
  kProposed = 0,      ///< a proposal (its cut may be 0)
  kNoSwing = 1,       ///< no single support under way, or its landing is past the window
  kTooLate = 2,       ///< fewer nodes left than a shorter swing needs: the landing stands
  kInvalidState = 3,  ///< a non-finite input, or a CoM not above the stance contact
};

/// @brief Lengths on the heading axes [m]: `x` forward, `y` lateral, + to the
///        swing contact's side (away from the stance contact).
struct StepDecision {
  static constexpr double kNoValue = std::numeric_limits<double>::quiet_NaN();

  StepDecisionReason why{StepDecisionReason::kOff};
  std::int32_t cut_nodes{-1};       ///< nodes the landing comes forward by; −1 = no value
  std::int32_t least_cost_cut{-1};  ///< the least cost's own, before `cut_threshold`
  std::int32_t candidates{-1};      ///< allowed candidates, the schedule's own included
  double remaining_s{kNoValue};     ///< to the scheduled touch-down [s]
  double cost_now{kNoValue};        ///< the schedule's own
  double cost_best{kNoValue};       ///< the least one
  double dx{kNoValue};              ///< the proposed landing − the nominal one
  double dy{kNoValue};
  double dx_free{kNoValue};  ///< the same before the reach box cut it
  double dy_free{kNoValue};
  std::uint64_t schedule_id{0};  ///< the schedule it was made on; 0 = none
  /// Which candidates each limit held: bit `a` = the landing `a` nodes earlier;
  /// −1 = no value. A candidate short of time or of swing is not computed, so it
  /// shows in neither the speed's bits nor the box's.
  std::int32_t refused_time{-1};   ///< less than `handover_nodes + min_remaining_nodes` left
  std::int32_t refused_swing{-1};  ///< a swing under `min_swing_nodes`
  std::int32_t refused_speed{-1};  ///< a foot past `relative_foot_speed_max`
  std::int32_t reach_x{-1};        ///< a target the box cut forward (refused by the speed or not)
  std::int32_t reach_y{-1};        ///< the same to the side
  /// Set by the phase manager (`adjust_timing`; off, they stay as here).
  std::int32_t shift_nodes{0};  ///< nodes the touch-down was moved by on this tick: < 0 a cut
                                ///< taken, > 0 one taken back (both: the sum)
  std::int32_t awaiting{0};     ///< 1 = a cut is in the schedule, but not yet in the plan followed
  std::uint64_t schedule_revision{0};  ///< ScheduleView::revision after it; 0 = `adjust_timing` off
};

static_assert(std::is_trivially_copyable_v<StepDecision>,
              "StepDecision rides a SolveRecord and must be trivially copyable");

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_STEP_DECISION_HPP_
