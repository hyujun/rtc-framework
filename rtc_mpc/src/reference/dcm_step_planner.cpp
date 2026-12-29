/// @file dcm_step_planner.cpp
/// @brief The DCM step proposal (header comment).

#include "rtc_mpc/reference/dcm_step_planner.hpp"

#include "reference/internal/yaml_fields.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rtc::mpc {

namespace {

constexpr double kGravity = 9.81;           // [m/s²]
constexpr double kMinPendulumHeight = 0.1;  // [m] below it the state is no walk's
constexpr double kPeakToMeanSpeed = 1.5;    // a cubic from rest to rest

// Below this ω·T the ratio (e^x − 1)/x is its limit 1.
constexpr double kSmallExponent = 1e-9;

/// `(e^x − 1)/x`.
[[nodiscard]] double MeanGrowth(double x) noexcept {
  return x > kSmallExponent ? std::expm1(x) / x : 1.0;
}

[[nodiscard]] Eigen::Vector2d Rotate(double angle, const Eigen::Vector2d& v) noexcept {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {c * v.x() - s * v.y(), s * v.x() + c * v.y()};
}

/// The landing under way and the ones the window holds after it.
struct Landing {
  double touch_down{0.0};
  double lift_off{0.0};    ///< the end of the double support after it (`lifts`)
  std::size_t contact{0};  ///< the contact that lands
  bool lifts{false};
};

constexpr std::size_t kMaxLandings = (kMaxScheduleEvents + 2) / 2;

/// The landings from `t` on while the two contacts take turns. 0 when no single
/// support is under way at `t` or it does not end in the window.
[[nodiscard]] std::size_t Landings(const ContactSchedule& s, double t,
                                   std::array<Landing, kMaxLandings>& out) noexcept {
  std::uint32_t mode = ModeAt(s, t + kEventSnap);
  if (s.schedule_id == 0 || s.n_contacts != 2 || (mode != 0b01U && mode != 0b10U)) {
    return 0;
  }
  std::size_t n = 0;
  double at = t + kEventSnap;
  std::size_t swing = mode == 0b01U ? 1 : 0;
  double t_event = 0.0;
  std::uint32_t after = 0;
  while (n < kMaxLandings && NextEvent(s, at, t_event, after)) {
    if (after != 0b11U) {
      break;  // no double support after it: not this walk
    }
    Landing& l = out[n++];
    l = Landing{t_event, 0.0, swing, false};
    at = t_event;
    if (!NextEvent(s, at, t_event, after)) {
      break;  // it stands to the window's end
    }
    l.lift_off = t_event;
    // The other foot lifts next; anything else ends the fold here.
    const std::uint32_t expected = 1U << swing;
    if (after != expected) {
      break;
    }
    l.lifts = true;
    swing = 1 - swing;
    at = t_event;
  }
  return n;
}

}  // namespace

StepPlannerError LoadStepPlannerConfig(const YAML::Node& node, StepPlannerConfig& out) noexcept {
  try {
    if (!node.IsDefined() || !node.IsMap()) {
      return StepPlannerError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(
            node, {"enabled", "adjust_timing", "max_cut_nodes", "handover_nodes",
                   "min_remaining_nodes", "min_swing_nodes", "weight_dcm", "weight_position",
                   "weight_time", "cut_threshold", "step_width", "forward_reach", "lateral_reach",
                   "cop_limit", "relative_foot_speed_max"})) {
      return StepPlannerError::kUnknownKey;
    }
    StepPlannerConfig c;
    if (const auto r = internal::ReadBool(internal::Child(node, "enabled"), c.enabled);
        r != internal::FieldRead::kOk) {
      return internal::ToError<StepPlannerError>(r);
    }
    if (const auto r = internal::ReadBool(internal::Child(node, "adjust_timing"), c.adjust_timing);
        r != internal::FieldRead::kOk) {
      return internal::ToError<StepPlannerError>(r);
    }
    if (c.adjust_timing && !c.enabled) {
      return StepPlannerError::kOutOfRange;  // nothing would be adjusted
    }

    struct Count {
      const char* key;
      int* value;
      int least;
    };

    for (const Count& f : {Count{"max_cut_nodes", &c.max_cut_nodes, 0},
                           Count{"handover_nodes", &c.handover_nodes, 0},
                           Count{"min_remaining_nodes", &c.min_remaining_nodes, 1},
                           Count{"min_swing_nodes", &c.min_swing_nodes, 1}}) {
      double x = 0.0;
      if (const auto r = internal::ReadScalar(internal::Child(node, f.key), x);
          r != internal::FieldRead::kOk) {
        return internal::ToError<StepPlannerError>(r);
      }
      if (x != std::floor(x)) {
        return StepPlannerError::kWrongType;
      }
      if (x < f.least || x > kMaxHorizon) {
        return StepPlannerError::kOutOfRange;
      }
      *f.value = static_cast<int>(x);
    }

    struct Scalar {
      const char* key;
      double* value;
      bool zero_ok;
    };

    for (const Scalar& f : {Scalar{"weight_dcm", &c.weight_dcm, false},
                            Scalar{"weight_position", &c.weight_position, false},
                            Scalar{"weight_time", &c.weight_time, true},
                            Scalar{"cut_threshold", &c.cut_threshold, true},
                            Scalar{"step_width", &c.step_width, false},
                            Scalar{"forward_reach", &c.forward_reach, false},
                            Scalar{"relative_foot_speed_max", &c.relative_foot_speed_max, false}}) {
      if (const auto r = internal::ReadScalar(internal::Child(node, f.key), *f.value);
          r != internal::FieldRead::kOk) {
        return internal::ToError<StepPlannerError>(r);
      }
      if (!(*f.value > 0.0) && !(f.zero_ok && *f.value == 0.0)) {
        return StepPlannerError::kOutOfRange;
      }
    }
    if (const auto r = internal::ReadArray(internal::Child(node, "lateral_reach"), c.lateral_reach);
        r != internal::FieldRead::kOk) {
      return internal::ToError<StepPlannerError>(r);
    }
    if (const auto r = internal::ReadArray(internal::Child(node, "cop_limit"), c.cop_limit);
        r != internal::FieldRead::kOk) {
      return internal::ToError<StepPlannerError>(r);
    }
    if (c.max_cut_nodes > kMaxStepCutNodes || !(c.lateral_reach[0] > 0.0) ||
        !(c.lateral_reach[1] > c.lateral_reach[0]) || !(c.cop_limit[0] >= 0.0) ||
        !(c.cop_limit[1] >= 0.0)) {
      return StepPlannerError::kOutOfRange;
    }
    out = c;
  } catch (...) {
    return StepPlannerError::kWrongType;  // only an allocation failure reaches here
  }
  return StepPlannerError::kNoError;
}

bool DcmStepPlanner::Init(const StepPlannerConfig& cfg, double dt) noexcept {
  if (!std::isfinite(dt) || !(dt > 0.0)) {
    return false;
  }
  cfg_ = cfg;
  dt_ = dt;
  return true;
}

StepDecision DcmStepPlanner::Plan(const ContactSchedule& schedule,
                                  const StepPlannerInput& in) const noexcept {
  StepDecision out;
  if (!cfg_.enabled || !(dt_ > 0.0)) {
    return out;
  }
  if (!std::isfinite(in.t) || !std::isfinite(in.node_time) || !std::isfinite(in.lift_off) ||
      !std::isfinite(in.heading) || !std::isfinite(in.v_x) || !std::isfinite(in.v_y) ||
      !std::isfinite(in.omega_z) || !in.com.allFinite() || !in.com_velocity.allFinite() ||
      !in.contact[0].allFinite() || !in.contact[1].allFinite()) {
    out.why = StepDecisionReason::kInvalidState;
    return out;
  }
  std::array<Landing, kMaxLandings> landings{};
  const std::size_t n = Landings(schedule, in.t, landings);
  if (n == 0 || !(in.lift_off <= in.t)) {
    out.why = StepDecisionReason::kNoSwing;
    return out;
  }
  const std::size_t swing = landings[0].contact;
  const std::size_t stance = 1 - swing;
  const double height = in.com.z() - in.contact[stance].z();
  if (!(height > kMinPendulumHeight)) {
    out.why = StepDecisionReason::kInvalidState;
    return out;
  }
  const double omega = std::sqrt(kGravity / height);
  const double t_td = landings[0].touch_down;

  // The nominal step of landing j, on the axes of the heading now.
  const auto side_of = [&](std::size_t contact) noexcept {
    return contact == 0 ? in.contact0_side : -in.contact0_side;
  };
  const auto step = [&](std::size_t j) noexcept -> Eigen::Vector2d {
    // This landing's own period is the next one's: the time since the last
    // landing is no longer in the window.
    const std::size_t i = j == 0 && n > 1 ? 1 : j;
    const double period =
        i == 0 ? t_td - in.lift_off : landings[i].touch_down - landings[i - 1].touch_down;
    const double width =
        std::max(cfg_.step_width, cfg_.lateral_reach[0] + std::fabs(in.v_y) * period);
    const Eigen::Vector2d d(in.v_x * period,
                            in.v_y * period + side_of(landings[j].contact) * width);
    return Rotate(in.omega_z * (landings[j].touch_down - in.t), d);
  };

  // The offset asked at the end of this landing's double support, folded back.
  double gain = 2.0;
  Eigen::Vector2d offset = Eigen::Vector2d::Zero();
  if (n > 1) {
    Eigen::Vector2d gamma = 0.5 * step(n - 1);
    for (std::size_t j = n - 1; j-- > 0;) {
      const double single = landings[j + 1].touch_down - landings[j].lift_off;
      const Eigen::Vector2d beta = std::exp(-omega * single) * gamma;
      const double x = omega * (landings[j].lift_off - landings[j].touch_down);
      const double kappa = MeanGrowth(x);
      if (j == 0) {
        gain = std::exp(x) / kappa;
        offset = beta / kappa;
      } else {
        gamma = std::exp(-x) * (kappa * step(j) + beta);
      }
    }
  }

  // Heading axes at the stance contact from here on.
  const Eigen::Vector2d origin = in.contact[stance].head<2>();
  const Eigen::Vector2d xi0 =
      Rotate(-in.heading, in.com.head<2>() + in.com_velocity / omega - origin);
  const Eigen::Vector2d foot = Rotate(-in.heading, in.contact[swing].head<2>() - origin);
  const Eigen::Vector2d body_velocity = Rotate(-in.heading, in.com_velocity);
  const Eigen::Vector2d nominal = step(0);
  const double side = side_of(swing);
  const double lateral_low = std::min(side * cfg_.lateral_reach[0], side * cfg_.lateral_reach[1]);
  const double lateral_high = std::max(side * cfg_.lateral_reach[0], side * cfg_.lateral_reach[1]);
  const double remaining = t_td - in.t;
  const double swing_length = t_td - in.lift_off;

  const auto cop = [&](std::size_t k) noexcept -> Eigen::Vector2d {
    if (k >= in.n_cop || k >= in.cop.size() || !in.cop[k].allFinite()) {
      return Eigen::Vector2d::Zero();
    }
    const Eigen::Vector2d p = Rotate(-in.heading, in.cop[k]);
    return {std::clamp(p.x(), -cfg_.cop_limit[0], cfg_.cop_limit[0]),
            std::clamp(p.y(), -cfg_.cop_limit[1], cfg_.cop_limit[1])};
  };

  double best_cost = std::numeric_limits<double>::infinity();
  double cost_now = best_cost;
  std::int32_t best = 0;
  std::int32_t allowed = 0;
  std::int32_t refused_time = 0;  // bit a = candidate a (StepDecision)
  std::int32_t refused_swing = 0;
  std::int32_t refused_speed = 0;
  std::int32_t reach_x = 0;
  std::int32_t reach_y = 0;
  std::array<Eigen::Vector2d, kMaxStepCutNodes + 1> target{};
  std::array<Eigen::Vector2d, kMaxStepCutNodes + 1> unbounded{};
  for (int a = 0; a <= std::min(cfg_.max_cut_nodes, kMaxStepCutNodes); ++a) {
    const double early = static_cast<double>(a) * dt_;
    const double left = remaining - early;
    const std::int32_t bit = 1 << a;
    if (a > 0) {
      const bool late = t_td - in.node_time - early <
                        (cfg_.handover_nodes + cfg_.min_remaining_nodes) * dt_ - kEventSnap;
      const bool brief = swing_length - early < cfg_.min_swing_nodes * dt_ - kEventSnap;
      refused_time |= late ? bit : 0;
      refused_swing |= brief ? bit : 0;
      if (late || brief) {
        continue;
      }
    }
    // The DCM at the touch-down, the CoP node by node.
    Eigen::Vector2d xi = xi0;
    Eigen::Vector2d p = cop(0);
    const double landing = in.t + left;
    double at = in.t;
    for (std::size_t k = 0; k <= in.cop.size() && at < landing - kEventSnap; ++k) {
      // Past the last entry the CoP is the centre up to the touch-down.
      const double end = k < in.cop.size()
                             ? std::min(landing, in.node_time + static_cast<double>(k + 1) * dt_)
                             : landing;
      if (!(end > at)) {
        continue;
      }
      p = cop(k);
      xi = p + std::exp(omega * (end - at)) * (xi - p);
      at = end;
    }
    const Eigen::Vector2d u = p + gain * (xi - p) - offset;
    const Eigen::Vector2d free = (cfg_.weight_dcm * u + cfg_.weight_position * nominal) /
                                 (cfg_.weight_dcm + cfg_.weight_position);
    const Eigen::Vector2d z(std::clamp(free.x(), -cfg_.forward_reach, cfg_.forward_reach),
                            std::clamp(free.y(), lateral_low, lateral_high));
    reach_x |= z.x() != free.x() ? bit : 0;
    reach_y |= z.y() != free.y() ? bit : 0;
    // |1.5·(z − foot)/left − v_com| against the bound, both sides times left.
    if (a > 0 && (kPeakToMeanSpeed * (z - foot) - left * body_velocity).norm() >
                     cfg_.relative_foot_speed_max * left) {
      refused_speed |= bit;
      continue;
    }
    const double cost = cfg_.weight_dcm * (z - u).squaredNorm() +
                        cfg_.weight_position * (z - nominal).squaredNorm() +
                        cfg_.weight_time * early * early;
    const auto i = static_cast<std::size_t>(a);
    target[i] = z;
    unbounded[i] = free;
    ++allowed;
    if (a == 0) {
      cost_now = cost;
    }
    if (cost < best_cost) {
      best_cost = cost;
      best = a;
    }
  }
  if (!std::isfinite(cost_now) || !std::isfinite(best_cost)) {
    out.why = StepDecisionReason::kInvalidState;  // finite but huge inputs overflowed
    return out;
  }
  const std::int32_t cut = cost_now - best_cost > cfg_.cut_threshold ? best : 0;
  const auto i = static_cast<std::size_t>(cut);
  out.why = allowed > 1 ? StepDecisionReason::kProposed : StepDecisionReason::kTooLate;
  out.cut_nodes = cut;
  out.least_cost_cut = best;
  out.candidates = allowed;
  out.remaining_s = remaining;
  out.cost_now = cost_now;
  out.cost_best = best_cost;
  out.dx = target[i].x() - nominal.x();
  out.dy = side * (target[i].y() - nominal.y());
  out.dx_free = unbounded[i].x() - nominal.x();
  out.dy_free = side * (unbounded[i].y() - nominal.y());
  out.schedule_id = schedule.schedule_id;
  out.refused_time = refused_time;
  out.refused_swing = refused_swing;
  out.refused_speed = refused_speed;
  out.reach_x = reach_x;
  out.reach_y = reach_y;
  return out;
}

}  // namespace rtc::mpc
