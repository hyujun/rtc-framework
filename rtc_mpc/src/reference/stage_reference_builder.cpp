#include "rtc_mpc/reference/stage_reference_builder.hpp"

#include "reference/internal/yaml_fields.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/support_level.hpp"

#include <Eigen/Geometry>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>

namespace rtc::mpc {
namespace {

using internal::FieldRead;

constexpr double kQuaternionTolerance = 1e-6;  ///< `|‖q‖² − 1|` the snapshot may carry

[[nodiscard]] bool Listed(std::span<const std::string> names, const std::string& name) noexcept {
  return std::find(names.begin(), names.end(), name) != names.end();
}

/// Joints after the root (id ≥ 2) must be 1-DoF; id 1 is the free-flyer.
[[nodiscard]] bool OneDof(const pinocchio::Model& model, pinocchio::JointIndex j) noexcept {
  return model.joints[j].nq() == 1 && model.joints[j].nv() == 1;
}

/// The yaw-only quaternion `(0, 0, sin ψ/2, cos ψ/2)` into `out[0 … 3]` (xyzw).
void YawQuaternion(double psi, double* out) noexcept {
  out[0] = 0.0;
  out[1] = 0.0;
  out[2] = std::sin(0.5 * psi);
  out[3] = std::cos(0.5 * psi);
}

/// `a + (b − a)·α` — the one interpolation form (an endpoint is reproduced exactly at α ∈ {0, 1}).
[[nodiscard]] constexpr double Lerp(double a, double b, double alpha) noexcept {
  return a + (b - a) * alpha;
}

/// The yaw of a rotation: `atan2(R10, R00)`.
[[nodiscard]] double Yaw(const Eigen::Matrix3d& R) noexcept {
  return std::atan2(R(1, 0), R(0, 0));
}

/// A touch-down is a phase start; node-time rounding may read it this far
/// before the start [s] (phases are milliseconds and longer).
constexpr double kPhaseSnap = 1e-6;

/// Within this many nodes of touch-down a stretch under way keeps its target (file comment).
constexpr double kLandingHoldNodes = 2.0;

/// The three base knots (file comment) and what continues them past `H`.
struct BaseKnots {
  double p0x, p0y, psi0, p1x, p1y, psi1, p2x, p2y, psi2;
  double f, H, vcx, vcy, wz;

  /// The base at `tk ∈ [0, H]` after node 0 (linear between the knots).
  void At(double tk, double& px, double& py, double& psi) const noexcept {
    if (tk <= f * H) {
      const double alpha = std::min(tk / (f * H), 1.0);
      px = Lerp(p0x, p1x, alpha);
      py = Lerp(p0y, p1y, alpha);
      psi = Lerp(psi0, psi1, alpha);
    } else {
      const double alpha = std::min((tk - f * H) / ((1.0 - f) * H), 1.0);
      px = Lerp(p1x, p2x, alpha);
      py = Lerp(p1y, p2y, alpha);
      psi = Lerp(psi1, psi2, alpha);
    }
  }

  /// As @ref At, continued past `H` at the commanded velocity.
  void AtExtended(double tk, double& px, double& py, double& psi) const noexcept {
    if (tk > H) {
      px = p2x + (tk - H) * vcx;
      py = p2y + (tk - H) * vcy;
      psi = psi2 + (tk - H) * wz;
    } else {
      At(tk, px, py, psi);
    }
  }
};

/// The gait table's stance of `contact` from its touch-down at `t_td` (file
/// comment): the run of phases with the contact's bit on from the phase that
/// holds `t_td` in the gait in force there; one period when it never lifts,
/// 0 when the table has it off there (or nothing is anchored).
[[nodiscard]] double TableStance(const GaitScheduler& scheduler, std::size_t contact,
                                 double t_td) noexcept {
  GaitPhaseInfo info{};
  if (!scheduler.PhaseInfo(info)) {
    return 0.0;
  }
  const std::uint32_t g =
      info.pending && t_td >= info.t_switch ? scheduler.target_gait() : scheduler.current_gait();
  const GaitTable& table = scheduler.table();
  if (g >= table.n_gaits) {
    return 0.0;
  }
  const GaitTemplate& gait = table.gaits[g];
  const std::uint32_t n = gait.n_phases;
  if (n == 0 || n > kMaxGaitPhases || !(gait.period > 0.0)) {
    return 0.0;
  }
  const std::uint32_t bit = 1U << contact;
  double tau = GaitPhase(info, t_td) * gait.period;
  std::uint32_t j = 0;
  while (j + 1 < n && gait.switching_time[j + 1] <= tau) {
    ++j;
  }
  if ((gait.mode[j] & bit) == 0 && gait.switching_time[j + 1] - tau <= kPhaseSnap) {
    j = (j + 1) % n;  // read just before the phase it starts
    tau = gait.switching_time[j];
  }
  if ((gait.mode[j] & bit) == 0) {
    return 0.0;
  }
  double stance = gait.switching_time[j + 1] - tau;
  for (std::uint32_t m = 1; m < n; ++m) {
    const std::uint32_t k = (j + m) % n;
    if ((gait.mode[k] & bit) == 0) {
      return stance;
    }
    stance += gait.switching_time[k + 1] - gait.switching_time[k];
  }
  return gait.period;  // the contact never lifts in this gait
}

}  // namespace

// ── YAML ──────────────────────────────────────────────────────────────────────

ReferenceError LoadReferenceConfig(const YAML::Node& node, std::span<const std::string> joint_names,
                                   ReferenceConfig& out) noexcept {
  try {
    if (!node.IsDefined() || !node.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(node, {"intermediate_fraction", "q_default", "arm_swing", "foothold",
                                      "stand_anchor", "heading_hold"})) {
      return ReferenceError::kUnknownKey;
    }
    ReferenceConfig c;
    const FieldRead f = internal::ReadScalar(internal::Child(node, "intermediate_fraction"),
                                             c.intermediate_fraction);
    if (f != FieldRead::kOk) {
      return internal::ToError<ReferenceError>(f);
    }
    if (!(c.intermediate_fraction > 0.0 && c.intermediate_fraction < 1.0)) {
      return ReferenceError::kInvalidFraction;
    }

    const YAML::Node qd = internal::Child(node, "q_default");
    if (!internal::Present(qd)) {
      return ReferenceError::kMissingKey;
    }
    if (!qd.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    for (const auto& kv : qd) {
      if (!kv.first.IsScalar()) {
        return ReferenceError::kWrongType;
      }
      const std::string name = kv.first.Scalar();
      if (!Listed(joint_names, name)) {
        return ReferenceError::kUnknownJoint;
      }
      double value = 0.0;
      const FieldRead r = internal::ReadScalar(kv.second, value);
      if (r != FieldRead::kOk) {
        return r == FieldRead::kMissing ? ReferenceError::kWrongType
                                        : internal::ToError<ReferenceError>(r);
      }
      c.q_default.emplace_back(name, value);
    }
    for (const std::string& name : joint_names) {
      const bool covered = std::any_of(c.q_default.begin(), c.q_default.end(),
                                       [&](const auto& e) { return e.first == name; });
      if (!covered) {
        return ReferenceError::kMissingJoint;
      }
    }

    const YAML::Node arm = internal::Child(node, "arm_swing");
    if (!internal::Present(arm)) {
      return ReferenceError::kMissingKey;
    }
    if (!arm.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(arm, {"enabled", "gain", "phase_offset", "joints"})) {
      return ReferenceError::kUnknownKey;
    }
    const FieldRead reads[] = {
        internal::ReadBool(internal::Child(arm, "enabled"), c.arm_swing_enabled),
        internal::ReadScalar(internal::Child(arm, "gain"), c.arm_swing_gain),
        internal::ReadScalar(internal::Child(arm, "phase_offset"), c.arm_swing_phase_offset),
    };
    for (const FieldRead r : reads) {
      if (r != FieldRead::kOk) {
        return internal::ToError<ReferenceError>(r);
      }
    }
    const YAML::Node joints = internal::Child(arm, "joints");
    if (!joints.IsDefined()) {
      return ReferenceError::kMissingKey;
    }
    if (!joints.IsNull() && !joints.IsSequence()) {
      return ReferenceError::kWrongType;
    }
    if (joints.IsSequence()) {
      for (const YAML::Node& item : joints) {
        if (!item.IsMap()) {
          return ReferenceError::kNotAMap;
        }
        if (!internal::HasOnlyKeys(item, {"name", "sign"})) {
          return ReferenceError::kUnknownKey;
        }
        const YAML::Node name = internal::Child(item, "name");
        if (!internal::Present(name)) {
          return ReferenceError::kMissingKey;
        }
        if (!name.IsScalar()) {
          return ReferenceError::kWrongType;
        }
        ArmSwingJoint j;
        j.name = name.Scalar();
        if (!Listed(joint_names, j.name)) {
          return ReferenceError::kUnknownJoint;
        }
        const FieldRead r = internal::ReadScalar(internal::Child(item, "sign"), j.sign);
        if (r != FieldRead::kOk) {
          return internal::ToError<ReferenceError>(r);
        }
        const bool twice = std::any_of(c.arm_swing_joints.begin(), c.arm_swing_joints.end(),
                                       [&](const ArmSwingJoint& a) { return a.name == j.name; });
        if (twice) {
          return ReferenceError::kDuplicateJoint;
        }
        c.arm_swing_joints.push_back(std::move(j));
      }
    }
    const YAML::Node foothold = internal::Child(node, "foothold");
    if (!internal::Present(foothold)) {
      return ReferenceError::kMissingKey;
    }
    if (!foothold.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(foothold, {"enabled", "min_lateral_spacing"})) {
      return ReferenceError::kUnknownKey;
    }
    if (const FieldRead r =
            internal::ReadBool(internal::Child(foothold, "enabled"), c.foothold_enabled);
        r != FieldRead::kOk) {
      return internal::ToError<ReferenceError>(r);
    }
    if (const FieldRead r = internal::ReadScalar(internal::Child(foothold, "min_lateral_spacing"),
                                                 c.foothold_min_lateral_spacing);
        r != FieldRead::kOk) {
      return internal::ToError<ReferenceError>(r);
    }
    const YAML::Node anchor = internal::Child(node, "stand_anchor");
    if (!internal::Present(anchor)) {
      return ReferenceError::kMissingKey;
    }
    if (!anchor.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(anchor, {"enabled", "still_below"})) {
      return ReferenceError::kUnknownKey;
    }
    if (const FieldRead r =
            internal::ReadBool(internal::Child(anchor, "enabled"), c.stand_anchor_enabled);
        r != FieldRead::kOk) {
      return internal::ToError<ReferenceError>(r);
    }
    if (const FieldRead r =
            internal::ReadArray(internal::Child(anchor, "still_below"), c.stand_anchor_still_below);
        r != FieldRead::kOk) {
      return internal::ToError<ReferenceError>(r);
    }
    const YAML::Node heading = internal::Child(node, "heading_hold");
    if (!internal::Present(heading)) {
      return ReferenceError::kMissingKey;
    }
    if (!heading.IsMap()) {
      return ReferenceError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(heading, {"gain", "rate_max", "leash"})) {
      return ReferenceError::kUnknownKey;
    }
    const FieldRead heading_reads[] = {
        internal::ReadScalar(internal::Child(heading, "gain"), c.heading_hold_gain),
        internal::ReadScalar(internal::Child(heading, "rate_max"), c.heading_hold_rate_max),
        internal::ReadScalar(internal::Child(heading, "leash"), c.heading_hold_leash),
    };
    for (const FieldRead r : heading_reads) {
      if (r != FieldRead::kOk) {
        return internal::ToError<ReferenceError>(r);
      }
    }
    const ReferenceError e = ValidateReferenceConfig(c);
    if (e == ReferenceError::kNoError) {
      out = std::move(c);
    }
    return e;
  } catch (...) {
    return ReferenceError::kWrongType;
  }
}

ReferenceError ValidateReferenceConfig(const ReferenceConfig& c) noexcept {
  if (!std::isfinite(c.intermediate_fraction) || !std::isfinite(c.arm_swing_gain) ||
      !std::isfinite(c.arm_swing_phase_offset) || !std::isfinite(c.heading_hold_gain) ||
      !std::isfinite(c.heading_hold_rate_max) || !std::isfinite(c.heading_hold_leash) ||
      !std::isfinite(c.foothold_min_lateral_spacing)) {
    return ReferenceError::kNonFinite;
  }
  if (!(c.intermediate_fraction > 0.0 && c.intermediate_fraction < 1.0)) {
    return ReferenceError::kInvalidFraction;
  }
  if (!(c.heading_hold_gain >= 0.0) || !(c.heading_hold_rate_max > 0.0) ||
      !(c.heading_hold_leash > 0.0 && c.heading_hold_leash < kMaxHeadingLeash)) {
    return ReferenceError::kInvalidHeadingHold;
  }
  if (!(c.foothold_min_lateral_spacing >= 0.0)) {
    return ReferenceError::kInvalidFootholdSpacing;
  }
  for (const ArmSwingJoint& j : c.arm_swing_joints) {
    if (j.sign != 1.0 && j.sign != -1.0) {
      return ReferenceError::kInvalidSign;
    }
  }
  if (c.arm_swing_enabled && c.arm_swing_joints.empty()) {
    return ReferenceError::kEmptyArmSwingJoints;
  }
  for (const double t : c.stand_anchor_still_below) {
    if (!std::isfinite(t)) {
      return ReferenceError::kNonFinite;
    }
    if (!(t > 0.0)) {
      return ReferenceError::kInvalidStillThreshold;
    }
  }
  return ReferenceError::kNoError;
}

// ── Init ──────────────────────────────────────────────────────────────────────

ReferenceError StageReferenceBuilder::Init(const RobotModelHandler& handler,
                                           const ReferenceConfig& cfg, const SwingConfig& swing,
                                           const SurfaceFrame& terrain, int n_nodes, double dt) {
  if (!handler.Initialised()) {
    return ReferenceError::kHandlerNotInitialised;
  }
  const pinocchio::Model& model = handler.model();
  // Capacity first: a handler over kMaxContacts carries an empty layout.
  if (n_nodes < 2 || n_nodes > kMaxHorizon + 1 || handler.nq() > kMaxNq || handler.nv() > kMaxNv ||
      handler.n_contacts() > kMaxContacts || handler.layout().n_contact_vars > kMaxContactVars) {
    return ReferenceError::kCapacity;
  }
  if (!handler.floating_base()) {
    return ReferenceError::kFixedBase;
  }
  if (!std::isfinite(dt) || dt < kMinReferenceTimeStep) {
    return ReferenceError::kInvalidTimeStep;
  }
  if (ValidateSwingConfig(swing) != SwingError::kNoError) {
    return ReferenceError::kInvalidSwingConfig;
  }
  if (ValidateSurfaceFrame(terrain) != SurfaceFrameError::kNoError) {
    return ReferenceError::kInvalidTerrain;
  }
  if (const ReferenceError e = ValidateReferenceConfig(cfg); e != ReferenceError::kNoError) {
    return e;
  }
  // The heading hold corrects at most K·H of the error over the horizon: K·H ≥ 1 would turn
  // the reference past its target.
  if (cfg.heading_hold_gain * static_cast<double>(n_nodes - 1) * dt >= 1.0) {
    return ReferenceError::kInvalidHeadingHold;
  }

  // q_default: every joint after the root is 1-DoF and has an entry inside its limits.
  std::vector<double> q_default(static_cast<std::size_t>(model.nq), 0.0);
  for (pinocchio::JointIndex j = 2; j < static_cast<pinocchio::JointIndex>(model.njoints); ++j) {
    if (!OneDof(model, j)) {
      return ReferenceError::kUnsupportedJoint;
    }
    const auto it = std::find_if(cfg.q_default.begin(), cfg.q_default.end(),
                                 [&](const auto& e) { return e.first == model.names[j]; });
    if (it == cfg.q_default.end()) {
      return ReferenceError::kMissingJoint;
    }
    const auto idx = static_cast<std::size_t>(model.joints[j].idx_q());
    if (!std::isfinite(it->second)) {
      return ReferenceError::kNonFinite;
    }
    if (it->second < model.lowerPositionLimit[static_cast<Eigen::Index>(idx)] ||
        it->second > model.upperPositionLimit[static_cast<Eigen::Index>(idx)]) {
      return ReferenceError::kOutOfLimits;
    }
    q_default[idx] = it->second;
  }
  std::vector<ArmJoint> arm;  // stays empty when arm swing is off
  for (std::size_t i = 0; cfg.arm_swing_enabled && i < cfg.arm_swing_joints.size(); ++i) {
    const ArmSwingJoint& a = cfg.arm_swing_joints[i];
    if (!model.existJointName(a.name)) {
      continue;  // a joint of a bigger model (the loader checked its name), like q_default's
    }
    const pinocchio::JointIndex j = model.getJointId(a.name);
    if (j < 2 || !OneDof(model, j)) {
      return ReferenceError::kUnsupportedJoint;
    }
    const Eigen::Index idx = model.joints[j].idx_q();
    arm.push_back(ArmJoint{static_cast<int>(idx), a.sign, model.lowerPositionLimit[idx],
                           model.upperPositionLimit[idx]});
  }

  auto data = std::make_unique<pinocchio::Data>(model);
  // Each contact's planar offset and yaw from the base at q_default (base at
  // the origin, level): the foothold's nominal stance.
  std::array<Nominal, kMaxContacts> nominal{};
  {
    Eigen::VectorXd qn = Eigen::Map<const Eigen::VectorXd>(q_default.data(), model.nq);
    qn[6] = 1.0;  // q_default carries the base as zeros: the identity quaternion
    pinocchio::forwardKinematics(model, *data, qn);
    for (std::size_t c = 0; c < static_cast<std::size_t>(handler.n_contacts()); ++c) {
      const auto fid = static_cast<pinocchio::FrameIndex>(handler.contact_frames()[c].frame_id);
      const pinocchio::SE3& oMf = pinocchio::updateFramePlacement(model, *data, fid);
      nominal[c] = Nominal{oMf.translation()[0], oMf.translation()[1], Yaw(oMf.rotation())};
    }
  }
  // The landings' least lateral spacing: which side of the other contact a contact
  // belongs on is read off the nominal stance, which must itself be that wide.
  if (cfg.foothold_enabled && cfg.foothold_min_lateral_spacing > 0.0 &&
      (handler.n_contacts() != 2 ||
       !(std::fabs(nominal[0].y - nominal[1].y) >= cfg.foothold_min_lateral_spacing))) {
    return ReferenceError::kInvalidFootholdSpacing;
  }
  // The stand anchor's forward offset: the base ahead of the contacts' midpoint at q_default.
  double anchor_forward = 0.0;
  for (std::size_t c = 0; c < static_cast<std::size_t>(handler.n_contacts()); ++c) {
    anchor_forward -= nominal[c].x / static_cast<double>(handler.n_contacts());
  }
  std::array<std::unique_ptr<HorizonReference>, 2> slots = {std::make_unique<HorizonReference>(),
                                                            std::make_unique<HorizonReference>()};
  handler_ = &handler;
  data_ = std::move(data);
  slots_ = std::move(slots);
  active_ = 0;
  q_default_ = std::move(q_default);
  arm_joints_ = std::move(arm);
  nominal_ = nominal;
  n_carried_.fill(0);  // a re-Init continues no curve
  lift_known_.fill(false);
  foothold_ = cfg.foothold_enabled;
  min_lateral_spacing_ = cfg.foothold_min_lateral_spacing;
  stand_anchor_ = cfg.stand_anchor_enabled;
  still_linear_ = cfg.stand_anchor_still_below[0];
  still_yaw_ = cfg.stand_anchor_still_below[1];
  anchor_forward_ = anchor_forward;
  heading_gain_ = cfg.heading_hold_gain;
  heading_rate_max_ = cfg.heading_hold_rate_max;
  heading_leash_ = cfg.heading_hold_leash;
  heading_known_ = false;  // a re-Init holds no heading
  swing_ = swing;
  terrain_ = terrain;
  n_nodes_ = n_nodes;
  dt_ = dt;
  weight_ = pinocchio::computeTotalMass(model) * model.gravity.linear().norm();
  fraction_ = cfg.intermediate_fraction;
  gain_ = cfg.arm_swing_gain;
  phase_offset_ = cfg.arm_swing_phase_offset;
  initialized_ = true;
  return ReferenceError::kNoError;
}

// ── Build ─────────────────────────────────────────────────────────────────────

ReferenceError StageReferenceBuilder::Build(const GaitScheduler& scheduler,
                                            const MPCStateSnapshot& snapshot,
                                            const FilteredCommand& cmd) noexcept {
  return BuildImpl(scheduler, snapshot, cmd, nullptr, 0);
}

ReferenceError StageReferenceBuilder::Build(const GaitScheduler& scheduler,
                                            const MPCStateSnapshot& snapshot,
                                            const FilteredCommand& cmd, const NodeGrid& grid,
                                            std::int64_t first_index) noexcept {
  if (initialized_ && (grid.dt != dt_ || scheduler.schedule().t0 != grid.Time(first_index))) {
    return ReferenceError::kOffGrid;
  }
  return BuildImpl(scheduler, snapshot, cmd, &grid, first_index);
}

ReferenceError StageReferenceBuilder::BuildImpl(const GaitScheduler& scheduler,
                                                const MPCStateSnapshot& snapshot,
                                                const FilteredCommand& cmd, const NodeGrid* grid,
                                                std::int64_t first_index) noexcept {
  trace_ = ReferenceTrace{};  // "no value" until this Build succeeds
  if (!initialized_) {
    return ReferenceError::kNotInitialised;
  }
  const ContactSchedule& schedule = scheduler.schedule();
  const pinocchio::Model& model = handler_->model();
  const int nq = handler_->nq();
  const int nv = handler_->nv();
  const auto n_contacts = static_cast<std::size_t>(handler_->n_contacts());
  if (schedule.schedule_id == 0) {
    return ReferenceError::kNoSchedule;
  }
  if (schedule.n_contacts != n_contacts) {
    return ReferenceError::kScheduleMismatch;
  }
  for (std::uint32_t i = 0; i <= schedule.n_events && i <= kMaxScheduleEvents; ++i) {
    if ((schedule.mode[i] >> n_contacts) != 0) {
      return ReferenceError::kScheduleMismatch;  // a bit beyond the model's contacts
    }
  }
  if (snapshot.nq != nq || snapshot.nv != nv) {
    return ReferenceError::kSnapshotMismatch;
  }
  for (int i = 0; i < nq; ++i) {
    if (!std::isfinite(snapshot.q[static_cast<std::size_t>(i)])) {
      return ReferenceError::kNonFiniteInput;
    }
  }
  for (int i = 0; i < nv; ++i) {
    if (!std::isfinite(snapshot.v[static_cast<std::size_t>(i)])) {
      return ReferenceError::kNonFiniteInput;
    }
  }
  if (!std::isfinite(cmd.v_x) || !std::isfinite(cmd.v_y) || !std::isfinite(cmd.omega_z) ||
      !std::isfinite(cmd.base_height)) {
    return ReferenceError::kNonFiniteInput;
  }
  const Eigen::Quaterniond quat(snapshot.q[6], snapshot.q[3], snapshot.q[4], snapshot.q[5]);
  if (std::fabs(quat.squaredNorm() - 1.0) > kQuaternionTolerance) {
    return ReferenceError::kSnapshotMismatch;
  }
  const auto horizon_nodes = static_cast<std::size_t>(n_nodes_ - 1);
  const std::span<std::uint32_t> modes(modes_.data(), static_cast<std::size_t>(n_nodes_));
  const bool sampled = grid != nullptr
                           ? SampleGridNodes(schedule, *grid, first_index, horizon_nodes, modes)
                           : SampleNodes(schedule, schedule.t0, dt_, horizon_nodes, modes);
  if (!sampled) {
    return ReferenceError::kWindowTooShort;
  }
  const double p0x = snapshot.q[0];
  const double p0y = snapshot.q[1];
  if (!(cmd.base_height > 0.0)) {
    return ReferenceError::kBaseBelowTerrain;  // a height over the soles
  }

  // Forward kinematics of the measured configuration: where each contact is.
  const Eigen::Map<const Eigen::VectorXd> q(snapshot.q.data(), nq);
  if (foothold_) {
    const Eigen::Map<const Eigen::VectorXd> v(snapshot.v.data(), nv);
    pinocchio::forwardKinematics(model, *data_, q, v);  // the contacts' velocity too
  } else {
    pinocchio::forwardKinematics(model, *data_, q);
  }

  struct Foot {
    double x, y, psi;
    double z;           ///< measured height of the contact frame (world)
    double vx, vy, wz;  ///< world velocity of the frame origin, ω_z (foothold only)
  };

  std::array<Foot, kMaxContacts> foot{};
  for (std::size_t c = 0; c < n_contacts; ++c) {
    const auto fid = static_cast<pinocchio::FrameIndex>(handler_->contact_frames()[c].frame_id);
    const pinocchio::SE3& oMf = pinocchio::updateFramePlacement(model, *data_, fid);
    foot[c].x = oMf.translation()[0];
    foot[c].y = oMf.translation()[1];
    foot[c].psi = Yaw(oMf.rotation());
    foot[c].z = oMf.translation()[2];
    if (foothold_) {
      const pinocchio::Motion vf =
          pinocchio::getFrameVelocity(model, *data_, fid, pinocchio::LOCAL_WORLD_ALIGNED);
      foot[c].vx = vf.linear()[0];
      foot[c].vy = vf.linear()[1];
      foot[c].wz = vf.angular()[2];
      if (!std::isfinite(foot[c].vx) || !std::isfinite(foot[c].vy) || !std::isfinite(foot[c].wz)) {
        return ReferenceError::kNonFiniteInput;  // finite joint velocities that overflowed
      }
    }
  }

  // The swing plan of every stretch in the window. A stretch under way at t0
  // is closed at the lift-off the scheduler reports; one clamped at the
  // gait's take-over (a reset or a switch into a swing phase) keeps the
  // open-start plan — the foot is in the air with no lift-off to plan from.
  // A stretch lifting off after the last node is never sampled and is not
  // planned: the window runs past the horizon, and an event that lands
  // within rounding of the window's end would leave a degenerate stretch
  // there.
  const double t_last = grid != nullptr ? grid->Time(first_index + n_nodes_ - 1)
                                        : schedule.t0 + static_cast<double>(n_nodes_ - 1) * dt_;
  std::array<std::array<SwingInterval, kMaxSwingsPerContact>, kMaxContacts> intervals{};
  std::array<std::size_t, kMaxContacts> n_swings{};
  for (std::size_t c = 0; c < n_contacts; ++c) {
    const std::size_t count = SwingIntervals(schedule, c, intervals[c]);
    if (count > kMaxSwingsPerContact) {
      return ReferenceError::kSwingCapacity;
    }
    n_swings[c] = count;
  }

  // Support levels (file comment). level0: the surface a contact stands on,
  // or stood on when it lifted off, at node 0. land: the surface each of its
  // swing stretches is taken to land on.
  std::array<double, kMaxContacts> level0{};
  {
    std::array<double, kMaxContacts> measured{};
    for (std::size_t c = 0; c < n_contacts; ++c) {
      measured[c] = foot[c].z;
    }
    double standing = 0.0;
    const bool stands = SupportLevel(measured.data(), n_contacts, modes_[0], standing);
    for (std::size_t c = 0; c < n_contacts; ++c) {
      if ((modes_[0] & (1U << c)) != 0) {
        level0[c] = measured[c];
      } else {
        // In the air: where it lifted off, else the standing contacts' level,
        // else (nothing stands and nothing was seen) where it is.
        level0[c] = lift_known_[c] ? lift_z_[c] : (stands ? standing : measured[c]);
      }
    }
  }
  std::array<std::array<double, kMaxSwingsPerContact>, kMaxContacts> land{};
  {
    const auto swinging_at = [&](std::size_t j, double t) noexcept {
      for (std::size_t i = 0; i < n_swings[j]; ++i) {
        const SwingInterval& iv = intervals[j][i];
        if (t >= iv.lift_off && (iv.open_end || t < iv.touch_down)) {
          return true;
        }
      }
      return false;
    };
    std::array<std::size_t, kMaxContacts> next{};
    for (;;) {
      // The earliest touch-down not yet placed: a landing reads the levels of
      // the contacts standing then, which earlier landings set. The contacts
      // landing at that same time are placed as one group, each from the
      // contacts outside it — none reads another's landing, so the result does
      // not depend on the contacts' order.
      double t_td = 0.0;
      bool any = false;
      for (std::size_t j = 0; j < n_contacts; ++j) {
        if (next[j] < n_swings[j] && (!any || intervals[j][next[j]].touch_down < t_td)) {
          t_td = intervals[j][next[j]].touch_down;
          any = true;
        }
      }
      if (!any) {
        break;
      }
      std::array<bool, kMaxContacts> landing{};
      std::array<double, kMaxContacts> placed{};
      for (std::size_t c = 0; c < n_contacts; ++c) {
        landing[c] = next[c] < n_swings[c] && intervals[c][next[c]].touch_down <= t_td + kEventSnap;
      }
      for (std::size_t c = 0; c < n_contacts; ++c) {
        if (!landing[c]) {
          continue;
        }
        const std::size_t i = next[c];
        const SwingInterval& iv = intervals[c][i];
        placed[c] = i == 0 ? level0[c] : land[c][i - 1];
        if (iv.open_end || swing_.touch_down_reference != TouchDownReference::kStance) {
          continue;
        }
        double sum = 0.0;
        std::size_t n = 0;
        for (std::size_t j = 0; j < n_contacts; ++j) {
          if (landing[j] || swinging_at(j, iv.touch_down)) {
            continue;
          }
          double level = level0[j];
          for (std::size_t m = 0; m < next[j]; ++m) {
            if (!intervals[j][m].open_end && intervals[j][m].touch_down <= iv.touch_down) {
              level = land[j][m];
            }
          }
          sum += level;
          ++n;
        }
        if (n > 0) {
          placed[c] = sum / static_cast<double>(n);
        }
      }
      for (std::size_t c = 0; c < n_contacts; ++c) {
        if (landing[c]) {
          land[c][next[c]++] = placed[c];
        }
      }
    }
  }
  for (std::size_t c = 0; c < n_contacts; ++c) {
    const std::size_t count = n_swings[c];
    for (std::size_t i = 0; i < count; ++i) {
      SwingInterval iv = intervals[c][i];
      if (iv.lift_off > t_last) {
        break;  // stretches are in time order: none after this one is sampled either
      }
      if (iv.open_start) {
        double t_lo = 0.0;
        bool clamped = false;
        if (scheduler.SwingStart(c, schedule.t0, t_lo, clamped) && !clamped) {
          iv.lift_off = t_lo;
          iv.open_start = false;
        }
      }
      const double lift = i == 0 ? level0[c] : land[c][i - 1];
      if (BuildSwing(iv, swing_, lift, land[c][i], swings_[c][i]) != SwingError::kNoError) {
        return ReferenceError::kSwingFailed;
      }
    }
  }

  // Base knots (file comment).
  const Eigen::Matrix3d R = quat.toRotationMatrix();
  const double psi0 = Yaw(R);
  const Eigen::Vector3d v_lin(snapshot.v[0], snapshot.v[1], snapshot.v[2]);
  const Eigen::Vector3d omega(snapshot.v[3], snapshot.v[4], snapshot.v[5]);
  const Eigen::Vector3d v_m = R * v_lin;
  const double w_m = (R * omega)[2];
  const double vx = cmd.valid ? cmd.v_x : 0.0;
  const double vy = cmd.valid ? cmd.v_y : 0.0;
  const double wz = cmd.valid ? cmd.omega_z : 0.0;
  const double c0 = std::cos(psi0);
  const double s0 = std::sin(psi0);
  const double vcx = c0 * vx - s0 * vy;
  const double vcy = s0 * vx + c0 * vy;
  const double f = fraction_;
  const double H = static_cast<double>(n_nodes_ - 1) * dt_;
  // Heading hold (file comment): the yaw reference's rate, ω_z plus a pull
  // toward the target heading ψ* while walking. Off, `wr` is `wz` itself.
  double wr = wz;
  bool heading_held = false;  // ψ* this Build (kept for the next one)
  double heading_target = 0.0;
  double heading_error = ReferenceTrace::kNoValue;
  if (heading_gain_ > 0.0) {
    bool walking = cmd.valid;
    bool swinging = false;
    for (std::size_t c = 0; walking && c < n_contacts; ++c) {
      swinging = swinging || (n_swings[c] > 0 && intervals[c][0].lift_off <= t_last);
    }
    if (walking && swinging) {
      const double step = schedule.t0 - heading_t0_;
      double target = psi0;
      if (heading_known_ && step >= 0.0 && step <= kHeadingMaxGap) {
        target = heading_target_ + step * wz;
      }
      double err = std::remainder(target - psi0, 2.0 * std::numbers::pi);
      if (std::fabs(err) > heading_leash_) {
        err = std::copysign(heading_leash_, err);  // no wind-up past the leash
      }
      heading_target = psi0 + err;
      heading_held = std::isfinite(heading_target);
      if (heading_held) {
        heading_error = err;
        wr = wz + std::clamp(heading_gain_ * err, -heading_rate_max_, heading_rate_max_);
      }
    }
  }
  // Stand anchor (file comment): a still command and every node in full
  // stance put knots 0 and 1 over the measured contacts.
  double a0x = p0x;
  double a0y = p0y;
  bool anchored = stand_anchor_ && n_contacts > 0 && std::fabs(vx) < still_linear_ &&
                  std::fabs(vy) < still_linear_ && std::fabs(wz) < still_yaw_;
  const std::uint32_t all_contacts = (std::uint32_t{1} << n_contacts) - 1U;
  for (int k = 0; anchored && k < n_nodes_; ++k) {
    anchored = modes_[static_cast<std::size_t>(k)] == all_contacts;
  }
  if (anchored) {
    double mx = 0.0;
    double my = 0.0;
    for (std::size_t c = 0; c < n_contacts; ++c) {
      mx += foot[c].x;
      my += foot[c].y;
    }
    mx /= static_cast<double>(n_contacts);
    my /= static_cast<double>(n_contacts);
    // The whole-body CoM from the kinematics above (positions only, no subtrees).
    const Eigen::Vector3d& com = pinocchio::centerOfMass(model, *data_, pinocchio::POSITION, false);
    const double lateral = -s0 * (p0x - com[0]) + c0 * (p0y - com[1]);  // base − CoM, lateral
    a0x = mx + c0 * anchor_forward_ - s0 * lateral;
    a0y = my + s0 * anchor_forward_ + c0 * lateral;
  }
  const double p1x = anchored ? a0x : p0x + f * H * (v_m[0] + vcx) / 2.0;
  const double p1y = anchored ? a0y : p0y + f * H * (v_m[1] + vcy) / 2.0;
  const double psi1 = psi0 + f * H * (w_m + wr) / 2.0;
  const double p2x = p1x + (1.0 - f) * H * vcx;
  const double p2y = p1y + (1.0 - f) * H * vcy;
  const double psi2 = psi1 + (1.0 - f) * H * wr;
  if (!std::isfinite(a0x) || !std::isfinite(a0y) || !std::isfinite(p1x) || !std::isfinite(p1y) ||
      !std::isfinite(psi1) || !std::isfinite(p2x) || !std::isfinite(p2y) || !std::isfinite(psi2)) {
    return ReferenceError::kNonFiniteInput;  // finite but huge velocities overflowed a knot
  }
  const BaseKnots knots{a0x, a0y, psi0, p1x, p1y, psi1, p2x, p2y, psi2, f, H, vcx, vcy, wr};

  // Foothold (file comment): every stretch the z plan above covers, in the
  // order of their touch-downs over all contacts, each lifting off where the
  // contact's one before landed: a landing reads where the other contact stands
  // then (min_lateral_spacing), which that one's earlier landings set.
  std::array<std::size_t, kMaxContacts> n_footholds{};

  struct Standing {
    double x, y, psi;  // the last landing planned, else the measured contact
    double landed_at;  // that landing's touch-down, -inf for the measured one
    std::size_t next;  // the first stretch not planned to a landing
    bool done;         // no stretch left to plan
  };

  std::array<Standing, kMaxContacts> at{};
  for (std::size_t c = 0; c < n_contacts; ++c) {
    at[c] = {foot[c].x, foot[c].y, foot[c].psi, -std::numeric_limits<double>::infinity(), 0, false};
  }
  while (foothold_) {
    std::size_t c = n_contacts;
    for (std::size_t j = 0; j < n_contacts; ++j) {
      // A stretch past t_last is not sampled (as the z plan), nor any after it.
      at[j].done =
          at[j].done || at[j].next >= n_swings[j] || intervals[j][at[j].next].lift_off > t_last;
      if (!at[j].done && (c == n_contacts || intervals[j][at[j].next].touch_down <
                                                 intervals[c][at[c].next].touch_down)) {
        c = j;
      }
    }
    if (c == n_contacts) {
      break;
    }
    double& cx = at[c].x;
    double& cy = at[c].y;
    double& cpsi = at[c].psi;
    const std::size_t i = at[c].next;
    const SwingInterval& iv = intervals[c][i];
    Foothold& fh = footholds_[c][i];
    n_footholds[c] = i + 1;
    fh.curve = false;
    fh.landing = false;
    fh.first = i == 0;
    fh.land_x = cx;
    fh.land_y = cy;
    fh.land_psi = cpsi;
    if (iv.open_end) {
      at[c].done = true;
      continue;  // no touch-down in the window: hold the lift-off pose
    }
    const double t_td = iv.touch_down;
    const double t_st =
        i + 1 < n_swings[c] ? intervals[c][i + 1].lift_off - t_td : TableStance(scheduler, c, t_td);
    double bx = 0.0, by = 0.0, bpsi = 0.0;
    knots.AtExtended(t_td - schedule.t0, bx, by, bpsi);
    const double cb = std::cos(bpsi);
    const double sb = std::sin(bpsi);
    const Nominal& nm = nominal_[c];
    double lx = bx + cb * nm.x - sb * nm.y + 0.5 * t_st * vcx;
    double ly = by + sb * nm.x + cb * nm.y + 0.5 * t_st * vcy;
    double lpsi = bpsi + nm.psi + 0.5 * t_st * wz;
    // The least lateral spacing (file comment), against the other contact where
    // it stands at t_td: landed before it (not with it) and not lifted off yet.
    for (std::size_t j = 0; min_lateral_spacing_ > 0.0 && j < n_contacts; ++j) {
      if (j == c || at[j].landed_at >= t_td - kEventSnap ||
          (at[j].next < n_swings[j] && intervals[j][at[j].next].lift_off < t_td - kEventSnap)) {
        continue;
      }
      const double side = nm.y > nominal_[j].y ? 1.0 : -1.0;
      const double spacing = side * (cb * (ly - at[j].y) - sb * (lx - at[j].x));
      if (spacing < min_lateral_spacing_) {
        const double out = side * (min_lateral_spacing_ - spacing);
        lx -= out * sb;
        ly += out * cb;
      }
    }
    // The start (file comment): lift-off at rest, or a stretch under way at
    // t0 where the last Build's curve is then, else the measured foot.
    const bool under_way = iv.open_start;
    const double ts = under_way ? schedule.t0 : iv.lift_off;
    double sx = cx, sy = cy, spsi = cpsi;
    double svx = 0.0, svy = 0.0, swz = 0.0;
    const Foothold* prev = under_way ? CarriedStretch(c, t_td) : nullptr;
    const bool continued =
        prev != nullptr && prev->curve && prev->x.t0 <= ts && ts < prev->x.t0 + prev->x.dt;
    if (continued) {
      double unused = 0.0;
      prev->x.Evaluate(ts, sx, svx, unused);
      prev->y.Evaluate(ts, sy, svy, unused);
      prev->psi.Evaluate(ts, spsi, swz, unused);
    } else if (under_way) {
      sx = foot[c].x;
      sy = foot[c].y;
      spsi = foot[c].psi;
      svx = foot[c].vx;
      svy = foot[c].vy;
      swz = foot[c].wz;
    }
    const bool closing = under_way && t_td - ts <= kLandingHoldNodes * dt_ + kPhaseSnap;
    if (closing && prev != nullptr) {
      lx = prev->land_x;
      ly = prev->land_y;
      lpsi = prev->land_psi;
    }
    if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lpsi)) {
      return ReferenceError::kNonFiniteInput;
    }
    lpsi = spsi + std::remainder(lpsi - spsi, 2.0 * std::numbers::pi);
    fh.land_x = lx;
    fh.land_y = ly;
    fh.land_psi = lpsi;
    fh.landing = true;
    fh.touch_down = t_td;
    if (t_td - ts > kMinSwingDuration && (continued || !closing)) {
      const SwingError ex = BuildCubicSegment(ts, sx, svx, t_td, lx, 0.0, fh.x);
      const SwingError ey = BuildCubicSegment(ts, sy, svy, t_td, ly, 0.0, fh.y);
      const SwingError ep = BuildCubicSegment(ts, spsi, swz, t_td, lpsi, 0.0, fh.psi);
      if (ex != SwingError::kNoError || ey != SwingError::kNoError || ep != SwingError::kNoError) {
        return ReferenceError::kNonFiniteInput;  // a start velocity overflowed a curve
      }
      fh.curve = true;
    }
    cx = lx;
    cy = ly;
    cpsi = lpsi;
    at[c].landed_at = t_td;
    at[c].next = i + 1;
  }

  GaitPhaseInfo phase{};
  const bool phased = !arm_joints_.empty() && scheduler.PhaseInfo(phase);
  const WbLayout& layout = handler_->layout();

  // The level contact `c` stands on at `t`: its last landing at or before
  // `t`, else its level at node 0.
  const auto LevelAt = [&](std::size_t c, double t) noexcept {
    double level = level0[c];
    for (std::size_t i = 0; i < n_swings[c]; ++i) {
      if (!intervals[c][i].open_end && intervals[c][i].touch_down <= t + kEventSnap) {
        level = land[c][i];
      }
    }
    return level;
  };
  // Before any stance node (a horizon that opens in flight): every contact's
  // level at node 0.
  double support = 0.0;
  static_cast<void>(SupportLevel(level0.data(), n_contacts, (1U << n_contacts) - 1U, support));

  ReferenceTrace trace{};
  trace.psi0 = psi0;
  trace.psi1 = psi1;
  trace.psi1_rate_extension = f * H * w_m / 2.0;
  trace.heading_error = heading_error;
  trace.anchor_engaged = anchored ? 1 : 0;
  trace.anchor_dx = anchored ? a0x - p0x : 0.0;
  trace.anchor_dy = anchored ? a0y - p0y : 0.0;

  HorizonReference& out = *slots_[1 - active_];
  for (int k = 0; k < n_nodes_; ++k) {
    StageReference& st = out.stages[static_cast<std::size_t>(k)];
    const double tk = static_cast<double>(k) * dt_;
    st.time = grid != nullptr ? grid->Time(first_index + k) : schedule.t0 + tk;
    st.mode = modes_[static_cast<std::size_t>(k)];
    st.n_stance = static_cast<std::uint32_t>(std::popcount(st.mode));

    // base
    double px = 0.0, py = 0.0, psi = 0.0;
    knots.At(tk, px, py, psi);
    st.q[0] = px;
    st.q[1] = py;
    // Height: the commanded one over the node's support — the mean level of
    // its stance contacts (a flight node keeps the node before's).
    {
      std::array<double, kMaxContacts> levels{};
      for (std::size_t c = 0; c < n_contacts; ++c) {
        levels[c] = LevelAt(c, st.time);
      }
      static_cast<void>(SupportLevel(levels.data(), n_contacts, st.mode, support));
    }
    st.q[2] = support + cmd.base_height;
    if (k == 0) {
      trace.support_level0 = support;
      trace.base_height_ref0 = st.q[2];
    }
    YawQuaternion(psi, &st.q[3]);
    const double cr = std::cos(psi0 - psi);
    const double sr = std::sin(psi0 - psi);
    st.v[0] = cr * vx - sr * vy;
    st.v[1] = sr * vx + cr * vy;
    st.v[2] = 0.0;
    st.v[3] = 0.0;
    st.v[4] = 0.0;
    st.v[5] = wr;

    // joints
    for (int i = 7; i < nq; ++i) {
      st.q[static_cast<std::size_t>(i)] = q_default_[static_cast<std::size_t>(i)];
    }
    for (int i = 6; i < nv; ++i) {
      st.v[static_cast<std::size_t>(i)] = 0.0;
    }
    if (phased && k < n_nodes_ - 1) {
      if (!SingleModeAt(phase, st.time)) {
        const double phi = GaitPhase(phase, st.time);
        const double swing = gain_ * std::sin(2.0 * std::numbers::pi * (phi - phase_offset_)) * vx;
        for (const ArmJoint& a : arm_joints_) {
          double& qj = st.q[static_cast<std::size_t>(a.idx_q)];
          qj = std::clamp(qj + a.sign * swing, a.lower, a.upper);
        }
      }
    }

    // contacts
    st.wrench.fill(0.0);
    for (std::size_t c = 0; c < n_contacts; ++c) {
      const bool stance = (st.mode & (1U << c)) != 0;
      SwingSample sample;
      sample.z = LevelAt(c, st.time);
      std::size_t pick = 0;
      const bool in_swing = !stance && n_swings[c] > 0;
      if (in_swing) {
        // The stretch this node is in: the last one starting at or before t_k
        // (an event up to kEventSnap after the node is on it, as in the mode).
        for (std::size_t i = 1; i < n_swings[c]; ++i) {
          if (intervals[c][i].lift_off <= st.time + kEventSnap) {
            pick = i;
          }
        }
        // A lift-off rounded just after its node reads the curve's start, not
        // the stance before it.
        const double lo = intervals[c][pick].lift_off;
        sample =
            swings_[c][pick].Evaluate(st.time < lo && lo - st.time <= kEventSnap ? lo : st.time);
      }
      double* pose = &st.contact_pose[7 * c];
      pose[0] = foot[c].x;
      pose[1] = foot[c].y;
      pose[2] = sample.z;
      YawQuaternion(foot[c].psi, &pose[3]);
      double* twist = &st.contact_twist[6 * c];
      double* acc = &st.contact_acceleration[6 * c];
      for (int i = 0; i < 6; ++i) {
        twist[i] = 0.0;
        acc[i] = 0.0;
      }
      twist[2] = sample.z_dot;
      acc[2] = sample.z_ddot;
      if (foothold_) {
        // Swing: its stretch's curve (or held pose). Stance: the last landing at
        // or before t_k, else the measured pose already written.
        const Foothold* fh = nullptr;
        if (in_swing && pick < n_footholds[c]) {
          fh = &footholds_[c][pick];
        } else if (stance) {
          for (std::size_t i = 0; i < n_footholds[c]; ++i) {
            if (footholds_[c][i].landing && intervals[c][i].touch_down <= st.time + kEventSnap) {
              fh = &footholds_[c][i];
            }
          }
        }
        if (fh != nullptr && in_swing && fh->curve) {
          double yaw = 0.0;
          fh->x.Evaluate(st.time, pose[0], twist[0], acc[0]);
          fh->y.Evaluate(st.time, pose[1], twist[1], acc[1]);
          fh->psi.Evaluate(st.time, yaw, twist[5], acc[5]);
          YawQuaternion(yaw, &pose[3]);
        } else if (fh != nullptr) {
          pose[0] = fh->land_x;
          pose[1] = fh->land_y;
          YawQuaternion(fh->land_psi, &pose[3]);
        }
      }
      st.impact_proximity[c] = sample.impact;
      if (stance) {
        const auto off = static_cast<std::size_t>(layout.contact_u_offset[c]);
        st.wrench[off + 2] = weight_ / static_cast<double>(st.n_stance);
      }
    }
  }

  out.terrain = terrain_;
  out.t0 = schedule.t0;
  out.dt = dt_;
  out.reference_id = slots_[active_]->reference_id + 1;
  out.schedule_id = schedule.schedule_id;
  out.schedule_epoch = schedule.epoch;
  out.observation_sequence = snapshot.sequence;
  out.command_sequence = cmd.sequence;
  out.n_stages = static_cast<std::uint32_t>(n_nodes_);
  out.n_contacts = static_cast<std::uint32_t>(n_contacts);
  out.model_epoch = snapshot.model_epoch;
  out.current_gait = scheduler.current_gait();
  out.target_gait = scheduler.target_gait();
  out.nq = static_cast<std::uint32_t>(nq);
  out.nv = static_cast<std::uint32_t>(nv);
  out.n_contact_vars = static_cast<std::uint32_t>(layout.n_contact_vars);
  active_ = 1 - active_;
  trace_ = trace;
  heading_known_ = heading_held;
  if (heading_held) {
    heading_target_ = heading_target;
    heading_t0_ = schedule.t0;
  }
  for (std::size_t c = 0; c < n_contacts; ++c) {
    if ((modes_[0] & (1U << c)) != 0) {
      lift_z_[c] = foot[c].z;  // where it will have lifted off from
      lift_known_[c] = true;
    }
  }
  for (std::size_t c = 0; foothold_ && c < n_contacts; ++c) {
    std::copy_n(footholds_[c].begin(), n_footholds[c], carried_[c].begin());
    n_carried_[c] = n_footholds[c];
  }
  return ReferenceError::kNoError;
}

const StageReferenceBuilder::Foothold* StageReferenceBuilder::CarriedStretch(
    std::size_t contact, double touch_down) const noexcept {
  if (n_carried_[contact] == 0) {
    return nullptr;
  }
  const Foothold& fh = carried_[contact][0];
  return fh.first && fh.landing && std::abs(fh.touch_down - touch_down) <= kPhaseSnap ? &fh
                                                                                      : nullptr;
}

}  // namespace rtc::mpc
