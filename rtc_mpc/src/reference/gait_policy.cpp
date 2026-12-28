#include "rtc_mpc/reference/gait_policy.hpp"

#include <cmath>

namespace rtc::mpc {

std::uint32_t NextGait(const GaitTable& table, std::uint32_t gait, const FilteredCommand& cmd,
                       const PlanarVelocity& measured) noexcept {
  const GaitTemplate& g = table.gaits[gait];
  const double cx = cmd.valid ? std::abs(cmd.v_x) : 0.0;
  const double cy = cmd.valid ? std::abs(cmd.v_y) : 0.0;
  const double cw = cmd.valid ? std::abs(cmd.omega_z) : 0.0;
  const double mx = std::abs(measured.v_x);
  const double my = std::abs(measured.v_y);
  const double mw = std::abs(measured.omega_z);
  const double f_lin = g.faster_above[kLinearAxis];
  const double f_ang = g.faster_above[kAngularAxis];
  const double s_lin = g.slower_below[kLinearAxis];
  const double s_ang = g.slower_below[kAngularAxis];
  const double tol_lin = g.measured_tolerance[kLinearAxis];
  const double tol_ang = g.measured_tolerance[kAngularAxis];
  const bool faster = (cx > f_lin || cy > f_lin || cw > f_ang) &&
                      (mx > f_lin - tol_lin || my > f_lin - tol_lin || mw > f_ang - tol_ang);
  const bool slower = cx < s_lin && cy < s_lin && cw < s_ang && mx < s_lin + tol_lin &&
                      my < s_lin + tol_lin && mw < s_ang + tol_ang;
  if (faster && gait + 1 < table.n_gaits) {
    return gait + 1;
  }
  return slower && gait > 0 ? gait - 1 : gait;
}

bool HasSingleMode(const GaitTemplate& g) noexcept {
  for (std::size_t j = 1; j < g.n_phases; ++j) {
    if (g.mode[j] != g.mode[0]) {
      return false;
    }
  }
  return true;
}

std::uint32_t ModeBefore(const GaitTemplate& g, std::size_t j) noexcept {
  return g.mode[j == 0 ? g.n_phases - 1 : j - 1];
}

std::uint32_t EntryPhase(const GaitTemplate& next, std::uint32_t before) noexcept {
  const std::uint32_t full = ModeUnion(next);
  std::uint32_t first = next.n_phases;
  for (std::uint32_t j = 0; j < next.n_phases; ++j) {
    const std::uint32_t from = ModeBefore(next, j);
    if (next.mode[j] != full || from == full) {
      continue;
    }
    if (from == before) {
      return j;
    }
    if (first == next.n_phases) {
      first = j;
    }
  }
  return first < next.n_phases ? first : 0;
}

double StanceFrom(const GaitTemplate& g, std::size_t j, std::size_t contact) noexcept {
  const std::uint32_t bit = 1U << contact;
  double stance = 0.0;
  for (std::size_t m = 0; m < g.n_phases; ++m) {
    const std::size_t k = (j + m) % g.n_phases;
    if ((g.mode[k] & bit) == 0) {
      return stance;
    }
    stance += g.switching_time[k + 1] - g.switching_time[k];
  }
  return g.period;
}

}  // namespace rtc::mpc
