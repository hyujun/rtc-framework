/// @file locomotion_phase_manager.cpp
/// @brief The gait phase manager of the kinodynamic OCP (header comment).

#include "rtc_mpc/phase/locomotion_phase_manager.hpp"

#include "reference/internal/yaml_fields.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp.hpp"
#include "rtc_mpc/reference/gait_table.hpp"
#include "rtc_mpc/reference/surface_frame.hpp"
#include "rtc_mpc/reference/swing_trajectory.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <Eigen/Geometry>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace rtc::mpc {

namespace {

// The dispatch key is returned by value every tick: it must stay inside the
// library's short-string buffer, or every Update allocates.
static_assert(KinodynamicOCP::kType.size() <= 15, "the ocp_type must fit the short-string buffer");

// [s] how far before a node a tick time still counts as on it. The tick time
// (a phase base plus nanosecond stamps) and a node's time (anchor + i·dt) are
// rounded apart, so a tick on a node can come out an ulp short of it, which
// NodeIndexAt puts in the cell before (node 0 a whole dt behind the state).
// Stamps are whole nanoseconds, so a tick is on a node or 1 ns or more from
// it: within half a nanosecond it is on the node (the nearest whole ns). The
// half also bounds the handler's llround of the offset: a snapped tick's is
// +0, any other's below dt − 0.5 ns, so under the node interval in ns. The
// snap holds while the rounding of the phase time stays under 0.5 ns: up to
// about 2·10^6 s of phase time (where its ulp nears 0.5 ns), less as the MPC
// thread's re-anchors add up — each adds its rounding the same way (about
// 0.03 ns a hundred at 10^4 s).
constexpr double kNodeSnap = 0.5e-9;

// [s] a hold past this is no walk's (the cast below stays in range): none.
constexpr double kMaxHoldS = 1e6;

// The gait clock's hold in whole nodes, rounded down (file comment, step 3);
// within kNodeSnap of a node counts as on it. Not finite or ≤ 0: none.
[[nodiscard]] std::int64_t HeldNodes(double delay_s, double dt) noexcept {
  if (!std::isfinite(delay_s) || !(delay_s > 0.0) || delay_s > kMaxHoldS || !(dt > 0.0)) {
    return 0;
  }
  return static_cast<std::int64_t>(std::floor((delay_s + kNodeSnap) / dt));
}

// A support extension in whole nodes, rounded up (file comment, step 3b): the
// support is at least as long as asked. Not finite or ≤ 0: none.
[[nodiscard]] std::int64_t ExtensionNodes(double extension_s, double dt) noexcept {
  if (!std::isfinite(extension_s) || !(extension_s > 0.0) || extension_s > kMaxHoldS ||
      !(dt > 0.0)) {
    return 0;
  }
  return std::max<std::int64_t>(
      static_cast<std::int64_t>(std::ceil((extension_s - kNodeSnap) / dt)), 0);
}

/// `horizon_nodes`: an integer in [1, kMaxHorizon].
[[nodiscard]] bool ReadNodeCount(const YAML::Node& v, int& out) {
  if (!internal::Present(v) || !v.IsScalar()) {
    return false;
  }
  int n = 0;
  try {
    n = v.as<int>();
  } catch (...) {
    return false;
  }
  if (n < 1 || n > kMaxHorizon) {
    return false;
  }
  out = n;
  return true;
}

// [m] the centre of mass this low over a contact is no walk's: no rule.
constexpr double kMinDcmHeight = 0.1;

// [m] two contacts closer sideways than this at q_default have no outward side.
constexpr double kMinStanceWidth = 1e-3;

/// A whole number in [lo, hi].
[[nodiscard]] bool ReadCount(const YAML::Node& v, int lo, int hi, int& out) {
  if (!internal::Present(v) || !v.IsScalar()) {
    return false;
  }
  int n = 0;
  try {
    n = v.as<int>();
  } catch (...) {
    return false;
  }
  if (n < lo || n > hi) {
    return false;
  }
  out = n;
  return true;
}

/// `step_timing:` (header comment). Absent: off.
[[nodiscard]] bool ReadStepTiming(const YAML::Node& node, StepTimingConfig& out) {
  StepTimingConfig c;
  if (!internal::Present(node)) {
    out = c;
    return true;
  }
  if (!node.IsMap() ||
      !internal::HasOnlyKeys(node, {"enabled", "dcm_outward_threshold", "cut_nodes",
                                    "min_swing_nodes", "lead_nodes", "arrival_delay"})) {
    return false;
  }
  if (internal::ReadBool(internal::Child(node, "enabled"), c.enabled) != internal::FieldRead::kOk ||
      internal::ReadScalar(internal::Child(node, "dcm_outward_threshold"),
                           c.dcm_outward_threshold) != internal::FieldRead::kOk ||
      internal::ReadScalar(internal::Child(node, "arrival_delay"), c.arrival_delay) !=
          internal::FieldRead::kOk ||
      !(c.arrival_delay >= 0.0) || !(c.arrival_delay <= 1.0) ||
      !ReadCount(internal::Child(node, "cut_nodes"), 1, kMaxHorizon, c.cut_nodes) ||
      !ReadCount(internal::Child(node, "min_swing_nodes"), 1, kMaxHorizon, c.min_swing_nodes) ||
      !ReadCount(internal::Child(node, "lead_nodes"), 1, kMaxHorizon, c.lead_nodes)) {
    return false;
  }
  out = c;
  return true;
}

}  // namespace

LocomotionPhaseManager::LocomotionPhaseManager(const RobotModelHandler& model,
                                               std::vector<std::string> contact_names)
    : model_(&model), contact_names_(std::move(contact_names)) {}

LocomotionPhaseError LocomotionPhaseManager::Load(const YAML::Node& cfg) noexcept {
  initialised_ = false;
  SetLastError(LocomotionPhaseError::kNotInitialised);
  try {
    if (!cfg.IsDefined() || !cfg.IsMap()) {
      return LocomotionPhaseError::kNotAMap;
    }
    if (!internal::HasOnlyKeys(
            cfg, {"horizon_nodes", "dt", "gait", "swing", "reference", "step_timing"})) {
      return LocomotionPhaseError::kUnknownKey;
    }
    for (const char* key : {"horizon_nodes", "dt", "gait", "swing", "reference"}) {
      if (!internal::Present(internal::Child(cfg, key))) {
        return LocomotionPhaseError::kMissingKey;
      }
    }
    int nodes = 0;
    double dt = 0.0;
    if (!ReadNodeCount(internal::Child(cfg, "horizon_nodes"), nodes) ||
        internal::ReadScalar(internal::Child(cfg, "dt"), dt) != internal::FieldRead::kOk ||
        !(dt > 0.0)) {
      return LocomotionPhaseError::kInvalidHorizon;
    }
    if (!model_->Initialised()) {
      return LocomotionPhaseError::kModelNotInitialised;
    }
    if (static_cast<int>(contact_names_.size()) != model_->n_contacts()) {
      return LocomotionPhaseError::kContactNameMismatch;
    }

    GaitTable table;
    std::vector<std::string> gait_names;
    if (LoadGaitTable(internal::Child(cfg, "gait"), contact_names_, table, &gait_names) !=
        GaitTableError::kNoError) {
      return LocomotionPhaseError::kInvalidGait;
    }
    SwingConfig swing;
    if (LoadSwingConfig(internal::Child(cfg, "swing"), swing) != SwingError::kNoError) {
      return LocomotionPhaseError::kInvalidSwing;
    }
    // No terrain is configured: heights are read off the soles (the builder's
    // file comment). The surface carries the sole's target normal only.
    const SurfaceFrame terrain = FlatSurface(0.0);
    // The joints the reference names: every model joint after the root.
    const pinocchio::Model& model = model_->model();
    std::vector<std::string> joints;
    for (std::size_t j = 2; j < static_cast<std::size_t>(model.njoints); ++j) {
      joints.push_back(model.names[j]);
    }
    ReferenceConfig reference;
    if (LoadReferenceConfig(internal::Child(cfg, "reference"), joints, reference) !=
        ReferenceError::kNoError) {
      return LocomotionPhaseError::kInvalidReference;
    }

    StepTimingConfig step;
    if (!ReadStepTiming(internal::Child(cfg, "step_timing"), step)) {
      return LocomotionPhaseError::kInvalidStepTiming;
    }
    std::unique_ptr<pinocchio::Data> step_data;
    std::array<double, kMaxContacts> outward{};
    if (step.enabled) {
      // One contact down and one in swing, events on the nodes, and a swing
      // the table's shortest phase bounds from below (the schedule's capacity).
      if (model_->n_contacts() != 2 || !EventsOnNodeGrid(table, dt) ||
          static_cast<double>(step.min_swing_nodes) * dt < MinPhase(table) - kEventSnap) {
        return LocomotionPhaseError::kInvalidStepTiming;
      }
      // Each contact's outward side on its own lateral axis: away from the
      // other one as they stand at q_default. Fixed here — measured, it would
      // turn over when the feet cross.
      Eigen::VectorXd qn = pinocchio::neutral(model);
      for (const auto& [name, value] : reference.q_default) {
        const pinocchio::JointIndex j = model.getJointId(name);
        qn[model.joints[j].idx_q()] = value;
      }
      step_data = std::make_unique<pinocchio::Data>(model);
      pinocchio::forwardKinematics(model, *step_data, qn);
      std::array<pinocchio::SE3, 2> sole;
      for (std::size_t c = 0; c < 2; ++c) {
        const auto fid = static_cast<pinocchio::FrameIndex>(model_->contact_frames()[c].frame_id);
        sole[c] = pinocchio::updateFramePlacement(model, *step_data, fid);
      }
      for (std::size_t c = 0; c < 2; ++c) {
        const Eigen::Vector3d apart = sole[c].translation() - sole[1 - c].translation();
        const double across = sole[c].rotation().col(1).dot(apart);
        if (!(std::abs(across) > kMinStanceWidth)) {
          return LocomotionPhaseError::kInvalidStepTiming;  // not side by side on that axis
        }
        outward[c] = across > 0.0 ? 1.0 : -1.0;
      }
    }

    if (scheduler_.Init(table, static_cast<double>(nodes) * dt) != GaitSchedulerError::kNoError) {
      return LocomotionPhaseError::kSchedulerInitFailed;
    }
    if (builder_.Init(*model_, reference, swing, terrain, nodes + 1, dt) !=
        ReferenceError::kNoError) {
      return LocomotionPhaseError::kReferenceInitFailed;
    }
    gait_names_ = std::move(gait_names);
    horizon_nodes_ = nodes;
    dt_ = dt;
    grid_ = NodeGrid{0.0, dt};
    node_index_ = 0;
    anchored_ = false;
    hold_known_ = false;
    hold_base_s_ = 0.0;
    hold_last_s_ = 0.0;
    hold_applied_nodes_ = 0;
    stretched_nodes_ = 0;
    step_ = step;
    step_data_ = std::move(step_data);
    step_outward_ = outward;
    step_dcm_ = ReferenceTrace::kNoValue;
    step_cut_ = step.enabled ? 0 : -1;
    step_cut_total_ = 0;
  } catch (...) {
    return LocomotionPhaseError::kNotAMap;  // only an allocation failure reaches here
  }
  current_gait_.store(scheduler_.current_gait(), std::memory_order_relaxed);
  initialised_ = true;
  return LocomotionPhaseError::kNoError;
}

void LocomotionPhaseManager::Init(const YAML::Node& cfg) {
  const LocomotionPhaseError e = Load(cfg);
  if (e != LocomotionPhaseError::kNoError) {
    throw std::runtime_error("LocomotionPhaseManager::Init failed, error code " +
                             std::to_string(static_cast<int>(e)) +
                             " — see LocomotionPhaseError in locomotion_phase_manager.hpp");
  }
}

PlanarVelocity LocomotionPhaseManager::MeasuredPlanarVelocity(
    const MPCStateSnapshot& state) noexcept {
  const Eigen::Quaterniond quat(state.q[6], state.q[3], state.q[4], state.q[5]);
  if (!(quat.squaredNorm() > 0.0)) {
    return PlanarVelocity{};
  }
  const Eigen::Matrix3d R = quat.normalized().toRotationMatrix();
  const Eigen::Vector3d v_lin(state.v[0], state.v[1], state.v[2]);
  const Eigen::Vector3d omega(state.v[3], state.v[4], state.v[5]);
  const Eigen::Vector3d v_world = R * v_lin;
  const Eigen::Vector3d w_world = R * omega;
  const double psi = std::atan2(R(1, 0), R(0, 0));
  const double c = std::cos(psi);
  const double s = std::sin(psi);
  PlanarVelocity out;
  out.v_x = c * v_world.x() + s * v_world.y();
  out.v_y = -s * v_world.x() + c * v_world.y();
  out.omega_z = w_world.z();
  return out;
}

PhaseContext LocomotionPhaseManager::Context(const HorizonReference* horizon) const {
  PhaseContext ctx;
  ctx.phase_id = static_cast<int>(current_gait_.load(std::memory_order_relaxed));
  ctx.phase_changed = false;
  ctx.ocp_type = KinodynamicOCP::kType;
  ctx.cost_config.horizon_length = horizon_nodes_;
  ctx.cost_config.dt = dt_;
  ctx.horizon = horizon;
  return ctx;
}

PhaseContext LocomotionPhaseManager::Update(const MPCStateSnapshot& state,
                                            const Eigen::VectorXd& /*q*/,
                                            const Eigen::VectorXd& /*v*/,
                                            const Eigen::VectorXd& /*sensor*/,
                                            const pinocchio::SE3& /*tcp*/, double t) {
  if (!initialised_) {
    SetLastError(LocomotionPhaseError::kNotInitialised);
    return Context(nullptr);
  }
  builder_.ClearTrace();
  command_slot_.LoadInto(command_);
  measured_ = MeasuredPlanarVelocity(state);
  if (!anchored_ && std::isfinite(t)) {
    grid_.anchor = t;
    anchored_ = true;
  }
  std::int64_t m = 0;
  if (!anchored_ || !NodeIndexAt(grid_, t, m)) {
    SetLastError(LocomotionPhaseError::kAdvanceFailed);  // a non-finite tick time
    return Context(nullptr);
  }
  if (grid_.Time(m + 1) - t <= kNodeSnap) {
    ++m;  // on the next node, rounded short of it
  }
  const double t_q = grid_.Time(m);
  // The gait clock's hold (file comment, step 3): what was held since counting
  // began, rounded down — the base is a time, so a gain is never more than
  // the hold that came since; and a hold that stopped growing drops its part
  // short of a node, so the next wait's starts from a node.
  if (const double hold_s = state.schedule_delay_s; std::isfinite(hold_s)) {
    if (rebase_hold_.exchange(false, std::memory_order_acq_rel) || !hold_known_) {
      hold_base_s_ = hold_s;
      hold_applied_nodes_ = 0;
      hold_known_ = true;
    } else if (hold_s == hold_last_s_) {
      hold_base_s_ = hold_s - static_cast<double>(hold_applied_nodes_) * dt_;
    }
    hold_last_s_ = hold_s;
    std::int64_t held = HeldNodes(hold_s - hold_base_s_, dt_);
    if (held < hold_applied_nodes_) {
      hold_base_s_ = hold_s - static_cast<double>(hold_applied_nodes_) * dt_;
      held = hold_applied_nodes_;
    }
    if (held > hold_applied_nodes_) {
      scheduler_.ShiftClock(static_cast<double>(held - hold_applied_nodes_) * dt_);
      hold_applied_nodes_ = held;
    }
  }
  if (const std::int64_t n = ExtensionNodes(state.support_extension_s, dt_); n > 0) {
    const double added = scheduler_.StretchSupport(t_q, static_cast<double>(n) * dt_);
    stretched_nodes_ += std::llround(added / dt_);
  }
  if (step_.enabled) {
    AdjustStepTiming(state, t_q);
  }
  if (scheduler_.Advance(t_q, command_, measured_) != GaitSchedulerError::kNoError) {
    SetLastError(LocomotionPhaseError::kAdvanceFailed);
    return Context(nullptr);
  }
  if (step_cut_ > 0) {
    if (scheduler_.pending_cut() > 0.0) {
      step_cut_total_ += step_cut_;
    } else {
      step_cut_ = -3;  // this Advance re-anchored or switched the gait: dropped
    }
  }
  current_gait_.store(scheduler_.current_gait(), std::memory_order_relaxed);
  if (forget_levels_.exchange(false, std::memory_order_acq_rel)) {
    builder_.ForgetLevels();
  }
  if (builder_.Build(scheduler_, state, command_, grid_, m) != ReferenceError::kNoError) {
    SetLastError(LocomotionPhaseError::kReferenceBuildFailed);
    return Context(nullptr);
  }
  node_index_ = m;
  SetLastError(LocomotionPhaseError::kNoError);
  return GridContext(&builder_.active(), m, std::max(0.0, t - t_q));  // +0 after a snap
}

void LocomotionPhaseManager::AdjustStepTiming(const MPCStateSnapshot& state, double t_q) noexcept {
  step_dcm_ = ReferenceTrace::kNoValue;
  step_cut_ = -3;
  const pinocchio::Model& model = model_->model();
  if (state.nq != model.nq || state.nv != model.nv) {
    return;
  }
  for (int i = 0; i < state.nq; ++i) {
    if (!std::isfinite(state.q[static_cast<std::size_t>(i)])) {
      return;
    }
  }
  for (int i = 0; i < state.nv; ++i) {
    if (!std::isfinite(state.v[static_cast<std::size_t>(i)])) {
      return;
    }
  }
  GaitScheduler::NextSwing swing;
  if (!scheduler_.FindNextSwing(t_q, swing) || swing.contact >= 2) {
    return;
  }
  const Eigen::Map<const Eigen::VectorXd> q(state.q.data(), model.nq);
  const Eigen::Map<const Eigen::VectorXd> v(state.v.data(), model.nv);
  pinocchio::centerOfMass(model, *step_data_, q, v, false);  // world axes
  const auto fid =
      static_cast<pinocchio::FrameIndex>(model_->contact_frames()[swing.contact].frame_id);
  const pinocchio::SE3& sole = pinocchio::updateFramePlacement(model, *step_data_, fid);
  const Eigen::Vector3d up = -model.gravity.linear().normalized();
  const Eigen::Vector3d d = step_data_->com[0] - sole.translation();
  const double h = up.dot(d);
  if (!(h > kMinDcmHeight)) {
    return;
  }
  // The contact's lateral axis, level (across gravity).
  Eigen::Vector3d lateral = sole.rotation().col(1);
  lateral -= up * up.dot(lateral);
  if (!(lateral.norm() > 0.5)) {
    return;  // the contact lies on its side
  }
  lateral.normalize();
  const double omega = std::sqrt(model.gravity.linear().norm() / h);
  const double side = step_outward_[swing.contact];
  const double dcm = side * (lateral.dot(d) + lateral.dot(step_data_->vcom[0]) / omega);
  step_dcm_ = dcm * std::exp(omega * step_.arrival_delay);
  if (!(step_dcm_ > step_.dcm_outward_threshold)) {
    step_cut_ = std::isfinite(step_dcm_) ? 0 : -3;
    return;
  }
  if (swing.full_support) {
    step_cut_ = -2;
    return;
  }
  const double cut = scheduler_.ShortenNextSwing(t_q, static_cast<double>(step_.cut_nodes) * dt_,
                                                 static_cast<double>(step_.lead_nodes) * dt_,
                                                 static_cast<double>(step_.min_swing_nodes) * dt_);
  const auto n = static_cast<int>(std::llround(cut / dt_));
  step_cut_ = n > 0 ? n : -4;
}

PhaseContext LocomotionPhaseManager::GridContext(const HorizonReference* horizon,
                                                 std::int64_t index, double offset) const {
  PhaseContext ctx = Context(horizon);
  ctx.on_node_grid = true;
  ctx.node_index = index;
  ctx.horizon_offset = offset;
  return ctx;
}

PhaseContext LocomotionPhaseManager::Update(const Eigen::VectorXd& /*q*/,
                                            const Eigen::VectorXd& /*v*/,
                                            const Eigen::VectorXd& /*sensor*/,
                                            const pinocchio::SE3& /*tcp*/, double /*t*/) {
  SetLastError(initialised_ ? LocomotionPhaseError::kNoSnapshot
                            : LocomotionPhaseError::kNotInitialised);
  return Context(nullptr);
}

void LocomotionPhaseManager::SetTaskTarget(const YAML::Node& /*target*/) {}

int LocomotionPhaseManager::CurrentPhaseId() const {
  return static_cast<int>(current_gait_.load(std::memory_order_relaxed));
}

std::string LocomotionPhaseManager::CurrentPhaseName() const {
  const std::uint32_t i = current_gait_.load(std::memory_order_relaxed);
  return i < gait_names_.size() ? gait_names_[i] : std::string{};
}

void LocomotionPhaseManager::ForcePhase(int phase_id) {
  if (phase_id >= 0) {
    scheduler_.RequestGait(static_cast<std::uint32_t>(phase_id));
  }
}

}  // namespace rtc::mpc
