// ── The pose guard of locomotion_controller ──────────────────────────────────
//
// Before the controller latches a standing reference from the measured pose —
// at an activation, after a fault reset, after an E-STOP clear, and when a
// plan is lost — it asks whether that pose is one to stand on. A reference
// latched from a robot that is tipping over, or from a base lane that holds
// no real sample, would command the whole-body QP to hold a fall.
//
// EvaluatePoseGuard is a pure function of the measured base and the contact
// heights: no controller state, no clock, so the tests can hand it a NaN, the
// zero quaternion or a pose a millionth of a radian off the limit directly
// (the state source refuses most of those before the controller sees them).
// Every comparison is written in the POSITIVE form (`r22 >= cos_tilt`,
// `spread <= max`), so a NaN fails it. The verdict is a bit mask (0 = pass);
// the controller logs it as `pose_guard_mask`.
//
// Two uses, one function. The stance entries (activation · reset · clear)
// check the base lane, finiteness (of the contact heights among the rest),
// the unit norm and the tilt, and read nothing else of the contacts. A plan
// lost off the MPC also checks the stance the plan left behind
// (`check_stance`) — a swing foot or a moving base is not re-latched:
//   - spread: every contact within `max_spread_m` of the lowest, the heights
//     measured along the mean of the contact frames' z axes (the sole
//     normals), not world z — two soles flat on one slope are a stand, a sole
//     lifted off it is not. Level soles give the world heights exactly.
//   - normals: every two sole normals within the angle whose cosine is
//     `cos_normal_angle` — the mean normal stands for one surface under every
//     sole; a sole on another (an object's edge) is not judged on it.
//   - unloaded: a contact the contact observation has a verdict for this tick
//     (`observed_valid`) must carry load (`observed_loaded`). Without a
//     verdict (no observation, or none this tick) the geometry alone judges:
//     the observation only adds refusals.
//   - speed: the base slower than `max_speed` (world, gravity-free).
//
// The tilt: body z · world z = R(2,2) = 1 − 2 (x² + y²) / ‖q‖² of the quaternion
// (x, y, z, w), compared with cos(base_tilt_rad) computed once by the caller —
// written as ‖q‖² − 2 (x² + y²) ≥ cos θ · ‖q‖² (no division, NaN fails it), so
// a quaternion inside the norm tolerance is judged on its direction, not on
// how far off unit it is. At base_tilt_rad = π/2 (the largest limit accepted)
// a body is refused once it tips past horizontal; the exact horizontal is a
// rounding coin toss there.
#ifndef INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_POSE_GUARD_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_POSE_GUARD_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace integrated_bringup::locomotion {

/// Bits of a guard verdict (0 = the pose passes).
enum PoseGuardBit : std::uint32_t {
  kPoseGuardBaseInvalid = 1U << 0,  ///< the base lane holds no real sample
  kPoseGuardNonFinite =
      1U << 1,  ///< a quaternion component, base velocity or contact height is not finite
  kPoseGuardQuaternion =
      1U << 2,  ///< |‖q‖² − 1| ≥ kPoseGuardQuaternionTolerance (the zero quaternion included)
  kPoseGuardTilt = 1U << 3,  ///< body z · world z < cos(base_tilt_rad)
  kPoseGuardSpread =
      1U << 4,  ///< stance only: contact heights further apart than max_spread_m, or no contact
  kPoseGuardSpeed = 1U << 5,  ///< stance only: base speed ≥ max_speed
  kPoseGuardUnloaded =
      1U << 6,  ///< stance only: a contact with an observation verdict carries no load
  kPoseGuardNormals =
      1U << 7,  ///< stance only: two sole normals further apart than the normal angle
};

/// A unit quaternion to this tolerance on its squared norm.
inline constexpr double kPoseGuardQuaternionTolerance = 1e-6;

struct PoseGuardInput {
  bool base_valid{false};          ///< the base lane holds a real sample
  std::array<double, 4> q_xyzw{};  ///< measured base orientation
  std::array<double, 3> v_base{};  ///< measured base linear velocity (only its norm is read) [m/s]
  /// Contact frame origins, world [m]: x, y, z of each of num_contacts. The
  /// heights (z) are read on every entry, x and y by the stance checks only.
  const double* contact_p{nullptr};
  /// Contact frame z axes (the sole normals), world, unit: x, y, z of each of
  /// num_contacts. Read by the stance checks only.
  const double* contact_n{nullptr};
  int num_contacts{0};
  std::uint32_t observed_valid{
      0};  ///< bit c: the observation's verdict on contact c is this tick's
  std::uint32_t observed_loaded{0};  ///< bit c: that verdict is "carries load"
};

struct PoseGuardLimits {
  double cos_tilt{1.0};  ///< cos(base_tilt_rad)
  bool check_stance{false};
  double max_spread_m{0.0};  ///< every contact this close to the lowest, along the mean normal [m]
  double max_speed{0.0};     ///< the base slower than this [m/s]
  double cos_normal_angle{1.0};  ///< every two sole normals at least this aligned (cosine)
};

[[nodiscard]] inline std::uint32_t EvaluatePoseGuard(const PoseGuardInput& in,
                                                     const PoseGuardLimits& lim) noexcept {
  std::uint32_t mask = 0;
  if (!in.base_valid) {
    mask |= kPoseGuardBaseInvalid;
  }
  bool finite = true;
  for (const double x : in.q_xyzw) {
    finite = finite && std::isfinite(x);
  }
  for (const double x : in.v_base) {
    finite = finite && std::isfinite(x);
  }
  bool z_finite = true;
  for (int c = 0; c < in.num_contacts; ++c) {
    z_finite = z_finite && std::isfinite(in.contact_p[3 * c + 2]);
  }
  finite = finite && z_finite;
  if (!finite) {
    mask |= kPoseGuardNonFinite;
  }
  const double x = in.q_xyzw[0];
  const double y = in.q_xyzw[1];
  const double z = in.q_xyzw[2];
  const double w = in.q_xyzw[3];
  const double n2 = x * x + y * y + z * z + w * w;
  if (!(std::abs(n2 - 1.0) < kPoseGuardQuaternionTolerance)) {
    mask |= kPoseGuardQuaternion;
  }
  // R22 · ‖q‖² ≥ cos θ · ‖q‖² (header): the direction alone decides.
  if (!(n2 - 2.0 * (x * x + y * y) >= lim.cos_tilt * n2)) {
    mask |= kPoseGuardTilt;
  }
  if (lim.check_stance) {
    // The mean sole normal, unit: level soles give (0, 0, 1) exactly for any
    // count, so the heights below are then the world z bit for bit.
    bool geom_finite = in.num_contacts > 0;
    std::array<double, 3> n{0.0, 0.0, 0.0};
    for (int c = 0; c < in.num_contacts; ++c) {
      for (int k = 0; k < 3; ++k) {
        geom_finite = geom_finite && std::isfinite(in.contact_p[3 * c + k]) &&
                      std::isfinite(in.contact_n[3 * c + k]);
        n[static_cast<std::size_t>(k)] += in.contact_n[3 * c + k];
      }
    }
    const double n_norm = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    geom_finite = geom_finite && n_norm > 0.0;  // opposed normals: no surface
    if (geom_finite) {
      for (double& k : n) {
        k /= n_norm;
      }
    }
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    for (int c = 0; c < in.num_contacts && geom_finite; ++c) {
      const double* p = in.contact_p + 3 * c;
      const double h = p[0] * n[0] + p[1] * n[1] + p[2] * n[2];
      lo = std::min(lo, h);
      hi = std::max(hi, h);
    }
    // std::min / max skip a NaN, so the spread of NaN heights would read as a
    // stand: the finiteness is part of the check, not only of its own bit.
    if (!(geom_finite && hi - lo <= lim.max_spread_m)) {
      mask |= kPoseGuardSpread;
    }
    // n_a · n_b ≥ cos α ‖n_a‖ ‖n_b‖ for every pair: unit to rounding, and
    // judged on their directions alone (a NaN fails it; fewer than two
    // contacts have no pair — the spread bit judges those).
    bool aligned = true;
    for (int a = 0; a < in.num_contacts; ++a) {
      const double* na = in.contact_n + 3 * a;
      for (int b = a + 1; b < in.num_contacts; ++b) {
        const double* nb = in.contact_n + 3 * b;
        const double dot = na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2];
        const double norms = std::sqrt((na[0] * na[0] + na[1] * na[1] + na[2] * na[2]) *
                                       (nb[0] * nb[0] + nb[1] * nb[1] + nb[2] * nb[2]));
        aligned = aligned && dot >= lim.cos_normal_angle * norms;
      }
    }
    if (!aligned) {
      mask |= kPoseGuardNormals;
    }
    for (int c = 0; c < in.num_contacts; ++c) {
      const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
      if ((in.observed_valid & bit) != 0U && (in.observed_loaded & bit) == 0U) {
        mask |= kPoseGuardUnloaded;
      }
    }
    const double speed = std::hypot(in.v_base[0], in.v_base[1], in.v_base[2]);
    if (!(speed < lim.max_speed)) {
      mask |= kPoseGuardSpeed;
    }
  }
  return mask;
}

}  // namespace integrated_bringup::locomotion

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_POSE_GUARD_HPP_
