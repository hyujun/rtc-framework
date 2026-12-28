#ifndef RTC_MPC_REFERENCE_GAIT_POLICY_HPP_
#define RTC_MPC_REFERENCE_GAIT_POLICY_HPP_

/// @file gait_policy.hpp
/// @brief What a gait table says about the next gait and the next phase. Pure
///        functions of the table: no clock and no state (@ref ContactModeManager
///        holds both). noexcept, heap-free, any thread.

#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/gait_table.hpp"

#include <cstddef>
#include <cstdint>

namespace rtc::mpc {

/// @brief Measured planar base velocity (v_x, v_y in the yaw-aligned base frame).
struct PlanarVelocity {
  double v_x{0.0};      ///< [m/s]
  double v_y{0.0};      ///< [m/s]
  double omega_z{0.0};  ///< [rad/s]
};

/// @brief The transition rule of @ref GaitTemplate from gait `gait`: one gait up
///        or down (faster first), clamped to the table, else `gait`. A command
///        with `valid == false` reads as zero.
[[nodiscard]] std::uint32_t NextGait(const GaitTable& table, std::uint32_t gait,
                                     const FilteredCommand& cmd,
                                     const PlanarVelocity& measured) noexcept;

/// @brief Whether every phase of the gait has one and the same mode.
[[nodiscard]] bool HasSingleMode(const GaitTemplate& g) noexcept;

/// @brief The mode before phase `j` of a running gait (the last phase's before
///        the first).
[[nodiscard]] std::uint32_t ModeBefore(const GaitTemplate& g, std::size_t j) noexcept;

/// @brief The phase a gait is entered at from a mode `before`: a full support
///        (@ref ModeUnion) the gait itself enters from `before` (the stride
///        carries on: the swing contact lands and the other lifts next), else its
///        first full support entered from another mode, else phase 0 (a
///        single-mode gait, or one without full support).
[[nodiscard]] std::uint32_t EntryPhase(const GaitTemplate& next, std::uint32_t before) noexcept;

/// @brief How long `contact` stays down from the start of phase `j` on [s]: one
///        period when the gait never lifts it, 0 when it is up in phase `j`.
[[nodiscard]] double StanceFrom(const GaitTemplate& g, std::size_t j, std::size_t contact) noexcept;

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_GAIT_POLICY_HPP_
