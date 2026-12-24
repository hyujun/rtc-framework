// Worst-case magnitude helpers for test comparisons.
//
// A non-finite element short-circuits to +infinity instead of being skipped.
// `std::max(m, d)` is `m < d ? d : m` and `m < NaN` is false, so a naive running
// max reports 0 for two commands that are entirely NaN — which makes every
// `MaxAbsDiff(...) == 0` or `< tol` assertion pass on a controller that has gone
// non-finite. A size mismatch reads as +infinity for the same reason.

#ifndef INTEGRATED_BRINGUP_TEST_MAX_ABS_HPP_
#define INTEGRATED_BRINGUP_TEST_MAX_ABS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace integrated_bringup::testfx {

/// max_i |a[i]|, or +infinity when any element is non-finite.
template <typename Range>
[[nodiscard]] double MaxAbs(const Range& a) {
  double m = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const double d = std::abs(static_cast<double>(a[i]));
    if (!std::isfinite(d)) {
      return std::numeric_limits<double>::infinity();
    }
    m = std::max(m, d);
  }
  return m;
}

/// max_i |a[i] - b[i]|, or +infinity when the sizes differ or any difference is
/// non-finite.
template <typename RangeA, typename RangeB>
[[nodiscard]] double MaxAbsDiff(const RangeA& a, const RangeB& b) {
  if (a.size() != b.size()) {
    return std::numeric_limits<double>::infinity();
  }
  double m = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const double d = std::abs(static_cast<double>(a[i]) - static_cast<double>(b[i]));
    if (!std::isfinite(d)) {
      return std::numeric_limits<double>::infinity();
    }
    m = std::max(m, d);
  }
  return m;
}

}  // namespace integrated_bringup::testfx

#endif  // INTEGRATED_BRINGUP_TEST_MAX_ABS_HPP_
