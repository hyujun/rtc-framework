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
  // The phase manager's step timing (its file comment), not the builder's:
  /// The predicted DCM past the sole centre of the contact that lifts next, on
  /// that contact's outward side [m]; NaN when the rule is off or had no swing
  /// to look at.
  double step_dcm_outward{kNoValue};
  /// What this tick did: n > 0 the nodes it took off the next swing, 0 below
  /// the threshold, −1 off, −2 over the threshold in full support, −3 no next
  /// swing (one mode, a pending switch, a state it cannot read), −4 over the
  /// threshold and the scheduler refused (too close to the lift-off, a
  /// shortened swing still to land, nothing left to take).
  int step_cut_nodes{-1};
  int step_cut_total{0};  ///< nodes taken off swings since the manager's Load
  // The phase manager's stand step (its file comment), not the builder's:
  /// The predicted DCM ahead of the contacts' mean origin on their forward
  /// axis [m]; NaN when the rule is off, the gait is not standing, or the
  /// state cannot be read.
  double stand_step_dcm{kNoValue};
  /// What this tick did: 1 a step was requested, 2 one is under way, 0 inside
  /// the region, −1 off, −2 outside and inhibited (the snapshot's
  /// `step_inhibit`), −3 no value (a state it cannot read), −4 outside and the
  /// scheduler refused, −5 outside with the steps of this excursion used up
  /// or within the cooldown, −6 not standing (a gait with a stride, or a
  /// pending switch).
  int stand_step{-1};
  /// Whole nodes from the tick that first saw the DCM outside the region (of
  /// the excursion under way) to this one; −1 when it is inside.
  int stand_step_outside_nodes{-1};
  int stand_step_total{0};  ///< steps requested since the manager's Load
};

static_assert(std::is_trivially_copyable_v<ReferenceTrace>,
              "ReferenceTrace rides a SolveRecord and must be trivially copyable");

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_REFERENCE_TRACE_HPP_
