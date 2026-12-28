#ifndef RTC_MPC_REFERENCE_REFERENCE_TRACE_HPP_
#define RTC_MPC_REFERENCE_REFERENCE_TRACE_HPP_

/// @file reference_trace.hpp
/// @brief What the last `StageReferenceBuilder::Build` asked for at its first
///        knots — a diagnostic read-out, never an input.
///
/// Pure logging: filling it does not change a reference value. It is
/// trivially copyable so it rides a `SolveRecord` through a TripleBuffer.
///
/// "No value" convention: a default-constructed trace (`anchor_engaged` −1,
/// every double NaN) means no Build of this attempt succeeded — before the
/// first Build, after a Build that failed, or a phase manager without a
/// reference.

#include "rtc_mpc/reference/step_decision.hpp"

#include <limits>
#include <type_traits>

namespace rtc::mpc {

struct ReferenceTrace {
  static constexpr double kNoValue = std::numeric_limits<double>::quiet_NaN();

  double psi0{kNoValue};  ///< knot 0 yaw (the measured base yaw) [rad]
  double psi1{kNoValue};  ///< knot 1 yaw [rad]
  /// The part of `psi1 − psi0` contributed by extending the measured yaw rate,
  /// `fraction · H · w_m / 2` [rad]. The rest is the commanded yaw rate's
  /// and the heading hold's.
  double psi1_rate_extension{kNoValue};
  /// The heading hold's error, target − measured yaw after the leash [rad]; NaN
  /// also when the hold is off or the window is not a walking one.
  double heading_error{kNoValue};
  /// 1: the stand anchor put knots 0 and 1 over the contacts; 0: not; −1: no value.
  int anchor_engaged{-1};
  /// Knot 0 xy target − the measured base xy [m] when the anchor engaged;
  /// 0 when it did not (NaN: no value).
  double anchor_dx{kNoValue};
  double anchor_dy{kNoValue};
  double support_level0{kNoValue};    ///< node 0 support level z used for the height [m]
  double base_height_ref0{kNoValue};  ///< node 0 base z reference [m]
  /// The step planner's proposal of the same tick (the phase manager's, not the
  /// builder's; it moves no reference). `kOff` when that is off.
  StepDecision step{};
};

static_assert(std::is_trivially_copyable_v<ReferenceTrace>,
              "ReferenceTrace rides a SolveRecord and must be trivially copyable");

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_REFERENCE_TRACE_HPP_
