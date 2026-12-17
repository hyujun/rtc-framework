#ifndef RTC_MPC_REFERENCE_SUPPORT_LEVEL_HPP_
#define RTC_MPC_REFERENCE_SUPPORT_LEVEL_HPP_

/// @file support_level.hpp
/// @brief The support level of a contact set: the one height a "height over
///        the soles" is measured from.
///
/// No terrain is known to the locomotion reference: a base height is one over
/// the contacts the robot stands on (@ref StageReferenceBuilder, "levels").
/// Everything that states or checks such a height — the reference, a
/// plausibility check of a plan, the latch of a measured height — reads the
/// same level, this one. constexpr / noexcept and heap-free.

#include <cstddef>
#include <cstdint>

namespace rtc::mpc {

/// @brief The mean of `z[c]` [m] over the contacts `c < n` whose bit is set
///        in `stance_mask` (bit `c` = contact `c`).
/// @param[out] level the mean; untouched when no such contact exists.
/// @return false when `stance_mask` names none of the first `n` contacts (a
///         flight: the caller keeps the level it had).
[[nodiscard]] constexpr bool SupportLevel(const double* z, std::size_t n, std::uint32_t stance_mask,
                                          double& level) noexcept {
  double sum = 0.0;
  std::size_t count = 0;
  for (std::size_t c = 0; c < n && c < 32; ++c) {
    if ((stance_mask & (std::uint32_t{1} << c)) != 0) {
      sum += z[c];
      ++count;
    }
  }
  if (count == 0) {
    return false;
  }
  level = sum / static_cast<double>(count);
  return true;
}

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_SUPPORT_LEVEL_HPP_
