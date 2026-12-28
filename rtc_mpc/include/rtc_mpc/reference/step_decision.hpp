#ifndef RTC_MPC_REFERENCE_STEP_DECISION_HPP_
#define RTC_MPC_REFERENCE_STEP_DECISION_HPP_

/// @file step_decision.hpp
/// @brief What the DCM step planner proposed on one MPC tick
///        (dcm_step_planner.hpp) — a diagnostic read-out, never an input.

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
};

static_assert(std::is_trivially_copyable_v<StepDecision>,
              "StepDecision rides a SolveRecord and must be trivially copyable");

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_STEP_DECISION_HPP_
