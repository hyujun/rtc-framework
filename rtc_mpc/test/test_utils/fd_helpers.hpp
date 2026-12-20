#pragma once

/// @file fd_helpers.hpp
/// @brief The derivative gates' shared checks: bitwise zero, relative
///        difference, and a central-difference gradient on a state tangent.
///        Not installed — test-local by design.

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <Eigen/Core>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace rtc::mpc::test_utils {

/// True for +0.0 only (−0.0 and every other value are not).
inline bool BitwiseZero(double v) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  return bits == 0U;
}

inline bool AllBitwiseZero(const Eigen::Ref<const Eigen::MatrixXd>& m) {
  for (Eigen::Index j = 0; j < m.cols(); ++j) {
    for (Eigen::Index i = 0; i < m.rows(); ++i) {
      if (!BitwiseZero(m(i, j))) {
        return false;
      }
    }
  }
  return true;
}

/// `|got − exp| / max(1, |exp|)`.
inline double RelDiff(double got, double exp) {
  return std::abs(got - exp) / std::max(1.0, std::abs(exp));
}

/// Central differences of a scalar @p f(x) on @p space's tangent, step @p h.
template <typename Space, typename F>
Eigen::VectorXd TangentGradientFd(const Space& space, const Eigen::VectorXd& x, double h, F&& f) {
  const int ndx = space.ndx();
  Eigen::VectorXd g(ndx);
  Eigen::VectorXd dx = Eigen::VectorXd::Zero(ndx);
  Eigen::VectorXd xp(x.size());
  Eigen::VectorXd xm(x.size());
  for (int j = 0; j < ndx; ++j) {
    dx[j] = h;
    space.integrate(x, dx, xp);
    dx[j] = -h;
    space.integrate(x, dx, xm);
    dx[j] = 0.0;
    g[j] = (f(xp) - f(xm)) / (2.0 * h);
  }
  return g;
}

}  // namespace rtc::mpc::test_utils
