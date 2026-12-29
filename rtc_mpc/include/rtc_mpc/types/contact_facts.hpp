#ifndef RTC_MPC_TYPES_CONTACT_FACTS_HPP_
#define RTC_MPC_TYPES_CONTACT_FACTS_HPP_

/// @file contact_facts.hpp
/// @brief What the RT side tells the contact timing about the contacts: what
///        happened, not what to do about it. The rule that turns it into a
///        longer support (@ref SupportExtension) belongs to the MPC side.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace rtc::mpc {

/// @brief How the wait for a planned touch-down's load ended.
enum class LandingEnd : std::uint8_t {
  kNone = 0,  ///< no touch-down yet
  kLoaded,    ///< its load was seen
  kUnseen,    ///< nobody could say (or nobody was asked): held as planned
  kTimeout,   ///< no load within the time given
  kEarly,     ///< its load was seen before the plan's touch-down
};

/// @brief One touch-down the RT side holds a contact from.
struct ContactLanding {
  double wait_s{0.0};        ///< [s] how long after the plan's touch-down; 0 = on it, or before
  std::uint32_t contact{0};  ///< the contact's index (model-handler order)
  LandingEnd end{LandingEnd::kNone};
  double since_s{0.0};  ///< [s] how long ago the plan's touch-down was; for one held before it
                        ///< (kEarly), how long ago the load was seen
};

/// @brief The RT side's contact facts on one tick. All zero: a restarted
///        stream, or a side that observes no contact.
struct ContactFacts {
  std::array<ContactLanding, 2> landings{};  ///< the last two, newest first (any contact)
  double waiting_s{0.0};                     ///< [s] the longest wait under way; 0 = none
  std::uint32_t waiting{0};                  ///< bit c: contact c is down by the plan, its load
                                             ///< not seen yet
  /// The revision of the schedule the followed plan was made from
  /// (`WbcReference::schedule_revision`): the one these facts are about. 0 = no plan.
  std::uint64_t schedule_revision{0};
};

static_assert(std::is_trivially_copyable_v<ContactFacts>);

/// @brief The rule for a late touch-down: which waits are made up for.
struct SupportStretch {
  double grace_s{0.0};  ///< [s] a wait up to this is on time
  double max_s{0.0};    ///< [s] the most a support is made longer; ≤ 0 = off
};

/// @brief How much longer than planned the full support after the touch-down
///        under way, or the next one, is to be [s]: the wait under way or the
///        longest of the last two, whichever is more (a plan reaches the RT side
///        a solve later, so the next wait is expected, not only the last one
///        answered). 0 when that is within the grace time or the rule is off; a
///        value that is not finite counts as no wait.
[[nodiscard]] inline double SupportExtension(const ContactFacts& facts,
                                             const SupportStretch& rule) noexcept {
  double wait = 0.0;
  for (const double w : {facts.waiting_s, facts.landings[0].wait_s, facts.landings[1].wait_s}) {
    wait = std::isfinite(w) ? std::max(wait, w) : wait;
  }
  return rule.max_s > 0.0 && wait > rule.grace_s ? std::min(wait, rule.max_s) : 0.0;
}

}  // namespace rtc::mpc

#endif  // RTC_MPC_TYPES_CONTACT_FACTS_HPP_
