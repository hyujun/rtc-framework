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
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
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

// [s] an extension past this is no walk's (the cast below stays in range): none.
constexpr double kMaxExtensionS = 1e6;

// The share of the weight a contact must carry for its planned CoP to be read:
// below it the moments over the force are no point of the sole.
constexpr double kMinCopLoadShare = 0.05;

[[nodiscard]] double Yaw(const Eigen::Matrix3d& R) noexcept {
  return std::atan2(R(1, 0), R(0, 0));
}

// A support extension in whole nodes, rounded up (file comment, step 3): the
// support is at least as long as asked. Not finite or ≤ 0: none.
[[nodiscard]] std::int64_t ExtensionNodes(double extension_s, double dt) noexcept {
  if (!std::isfinite(extension_s) || !(extension_s > 0.0) || extension_s > kMaxExtensionS ||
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
            cfg, {"horizon_nodes", "dt", "gait", "swing", "reference", "step_planner"})) {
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

    StepPlannerConfig step_planner;
    if (const YAML::Node n = internal::Child(cfg, "step_planner");
        n.IsDefined() && LoadStepPlannerConfig(n, step_planner) != StepPlannerError::kNoError) {
      return LocomotionPhaseError::kInvalidStepPlanner;
    }

    if (contact_modes_.Init(table, static_cast<double>(nodes) * dt) != ContactModeError::kNoError) {
      return LocomotionPhaseError::kSchedulerInitFailed;
    }
    if (builder_.Init(*model_, reference, swing, terrain, nodes + 1, dt) !=
        ReferenceError::kNoError) {
      return LocomotionPhaseError::kReferenceInitFailed;
    }
    planner_data_.reset();
    if (step_planner.enabled) {
      const double apart = builder_.nominal_lateral(0) - builder_.nominal_lateral(1);
      if (model_->n_contacts() != 2 || !(std::fabs(apart) > 0.0) ||
          !planner_.Init(step_planner, dt)) {
        return LocomotionPhaseError::kInvalidStepPlanner;
      }
      contact0_side_ = std::copysign(1.0, apart);
      min_cop_load_ =
          kMinCopLoadShare * pinocchio::computeTotalMass(model) * model.gravity.linear().norm();
      planner_data_ = std::make_unique<pinocchio::Data>(model);
    }
    cop_ = PlannedCop{};
    step_ = StepDecision{};
    gait_names_ = std::move(gait_names);
    horizon_nodes_ = nodes;
    dt_ = dt;
    grid_ = NodeGrid{0.0, dt};
    node_index_ = 0;
    anchored_ = false;
    stretched_nodes_ = 0;
    planner_cfg_ = step_planner;
    ForgetCuts();
  } catch (...) {
    return LocomotionPhaseError::kNotAMap;  // only an allocation failure reaches here
  }
  current_gait_.store(contact_modes_.current_gait(), std::memory_order_relaxed);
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
  const double psi = Yaw(R);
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
  step_ = StepDecision{};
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
  if (const std::int64_t n = ExtensionNodes(
          SupportExtension(FactsForStretch(state.contacts, t, t_q), support_stretch_), dt_);
      n > 0) {
    const double added = contact_modes_.StretchSupport(t_q, static_cast<double>(n) * dt_);
    stretched_nodes_ += std::llround(added / dt_);
  }
  if (contact_modes_.Advance(t_q, command_, measured_) != ContactModeError::kNoError) {
    SetLastError(LocomotionPhaseError::kAdvanceFailed);
    return Context(nullptr);
  }
  current_gait_.store(contact_modes_.current_gait(), std::memory_order_relaxed);
  if (forget_levels_.exchange(false, std::memory_order_acq_rel)) {
    builder_.ForgetLevels();
    cop_.nodes = 0;
    ForgetCuts();
  }
  // Not from a state Build refuses below: a cut would outlive the tick.
  if (planner_data_ != nullptr && StageReferenceBuilder::Fits(*model_, state)) {
    const std::int32_t back =
        planner_cfg_.adjust_timing ? SettleCut(state.contacts.schedule_revision, t_q) : 0;
    step_ = ProposeStep(state, std::max(t, t_q), m);
    if (planner_cfg_.adjust_timing) {
      step_.shift_nodes = back - TakeCut(step_, t_q);
      step_.awaiting = cut_.revision != 0 ? 1 : 0;
      step_.schedule_revision = contact_modes_.View().revision;
    }
  }
  if (builder_.Build(contact_modes_.View(), state, command_, grid_, m) !=
      ReferenceError::kNoError) {
    step_ = StepDecision{};
    SetLastError(LocomotionPhaseError::kReferenceBuildFailed);
    return Context(nullptr);
  }
  node_index_ = m;
  SetLastError(LocomotionPhaseError::kNoError);
  return GridContext(&builder_.active(), m, std::max(0.0, t - t_q));  // +0 after a snap
}

ContactFacts LocomotionPhaseManager::FactsForStretch(const ContactFacts& facts, double t,
                                                     double t_q) const noexcept {
  ContactFacts out = facts;
  if (!planner_cfg_.adjust_timing) {
    return out;
  }
  // Two landings are nodes apart; the RT side's is the plan's to a tick.
  const double same = 0.5 * dt_;
  double under_way = std::numeric_limits<double>::quiet_NaN();
  static_cast<void>(contact_modes_.LandedAt(t_q, under_way));
  for (ContactLanding& l : out.landings) {
    const double landed = t - l.since_s;
    const bool cut = std::any_of(cut_landings_.begin(), cut_landings_.end(),
                                 [&](double c) { return std::fabs(c - landed) < same; });
    if (cut && !(std::fabs(under_way - landed) < same)) {
      l.wait_s = 0.0;
    }
  }
  return out;
}

void LocomotionPhaseManager::ForgetCuts() noexcept {
  cut_ = Cut{};
  cut_landings_.fill(std::numeric_limits<double>::quiet_NaN());
}

std::int32_t LocomotionPhaseManager::SettleCut(std::uint64_t followed_revision,
                                               double t_q) noexcept {
  if (cut_.revision == 0) {
    return 0;
  }
  if (followed_revision >= cut_.revision) {
    cut_ = Cut{};  // it stands
    return 0;
  }
  const double left = cut_.touch_down - t_q;
  if (left > planner_cfg_.handover_nodes * dt_ + kEventSnap) {
    return 0;  // this tick's plan can still bring it
  }
  const Cut gone = cut_;
  cut_ = Cut{};
  if (left <= kEventSnap || !contact_modes_.ShiftLanding(t_q, gone.nodes * dt_)) {
    return 0;  // the touch-down is over already
  }
  builder_.RestoreSwings();  // the foot follows the plan from before the cut
  if (std::isfinite(gone.before)) {
    cut_landings_[0] = gone.before;  // the swing had been cut before
  } else {
    std::copy(cut_landings_.begin() + 1, cut_landings_.end(), cut_landings_.begin());
    cut_landings_.back() = std::numeric_limits<double>::quiet_NaN();
  }
  return gone.nodes;
}

std::int32_t LocomotionPhaseManager::TakeCut(const StepDecision& step, double t_q) noexcept {
  if (cut_.revision != 0 || step.why != StepDecisionReason::kProposed || step.cut_nodes <= 0 ||
      !contact_modes_.ShiftLanding(t_q, -step.cut_nodes * dt_)) {
    return 0;
  }
  builder_.KeepSwings();
  double touch_down = 0.0;
  std::uint32_t mode = 0;
  static_cast<void>(NextEvent(contact_modes_.schedule(), t_q + kEventSnap, touch_down, mode));
  cut_ = Cut{.revision = contact_modes_.View().revision,
             .nodes = step.cut_nodes,
             .touch_down = touch_down,
             .before = std::numeric_limits<double>::quiet_NaN()};
  if (cut_landings_[0] > t_q) {
    cut_.before = cut_landings_[0];  // this swing's own
  } else {
    std::copy_backward(cut_landings_.begin(), cut_landings_.end() - 1, cut_landings_.end());
  }
  cut_landings_[0] = touch_down;
  return step.cut_nodes;
}

StepDecision LocomotionPhaseManager::ProposeStep(const MPCStateSnapshot& state, double t,
                                                 std::int64_t index) noexcept {
  const ContactSchedule& schedule = contact_modes_.schedule();
  StepDecision none;
  none.why = StepDecisionReason::kNoSwing;
  const std::uint32_t mode = ModeAt(schedule, t + kEventSnap);
  if (mode != 0b01U && mode != 0b10U) {
    return none;
  }
  const std::size_t stance = mode == 0b01U ? 0 : 1;
  StepPlannerInput in;
  bool clamped = false;
  if (!contact_modes_.SwingStart(1 - stance, t + kEventSnap, in.lift_off, clamped)) {
    return none;
  }
  // The caller checked the size and the quaternion; values that are not finite
  // reach the planner, which refuses them.
  const pinocchio::Model& model = model_->model();
  const Eigen::Map<const Eigen::VectorXd> q(state.q.data(), model.nq);
  const Eigen::Map<const Eigen::VectorXd> v(state.v.data(), model.nv);
  pinocchio::centerOfMass(model, *planner_data_, q, v, false);
  in.com = planner_data_->com[0];
  in.com_velocity = planner_data_->vcom[0].head<2>();
  for (std::size_t c = 0; c < 2; ++c) {
    const auto id = static_cast<pinocchio::FrameIndex>(model_->contact_frames()[c].frame_id);
    in.contact[c] = pinocchio::updateFramePlacement(model, *planner_data_, id).translation();
  }
  const Eigen::Quaterniond quat(state.q[6], state.q[3], state.q[4], state.q[5]);
  in.t = t;
  in.node_time = grid_.Time(index);
  in.heading = Yaw(quat.toRotationMatrix());
  in.contact0_side = contact0_side_;
  if (command_.valid) {
    in.v_x = command_.v_x;
    in.v_y = command_.v_y;
    in.omega_z = command_.omega_z;
  }
  const std::int64_t lag = index - cop_.first;
  if (cop_.state_epoch == state.state_epoch && lag >= 0) {
    for (std::int64_t k = lag; k < cop_.nodes; ++k) {
      in.cop[in.n_cop++] = cop_.offset[stance][static_cast<std::size_t>(k)];
    }
  }
  return planner_.Plan(schedule, in);
}

void LocomotionPhaseManager::ObservePlan(const MPCSolution& plan) noexcept {
  if (planner_data_ == nullptr) {
    return;
  }
  const WbLayout& layout = model_->layout();
  cop_.first = node_index_;
  cop_.nodes = std::clamp(plan.horizon_length, 0, kMaxHorizon);
  cop_.state_epoch = plan.state_epoch;
  for (std::size_t c = 0; c < 2; ++c) {
    const auto w = static_cast<std::size_t>(layout.contact_u_offset[c]);
    for (std::size_t k = 0; k < static_cast<std::size_t>(cop_.nodes); ++k) {
      Eigen::Vector2d& offset = cop_.offset[c][k];
      offset.setZero();
      if (layout.contact_dim[c] != 6 || (plan.node_mode[k] & (1U << c)) == 0) {
        continue;
      }
      const auto& lambda = plan.lambda_traj[k];
      if (const double fz = lambda[w + 2]; fz > min_cop_load_) {
        offset << -lambda[w + 4] / fz, lambda[w + 3] / fz;
      }
    }
  }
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
    contact_modes_.RequestGait(static_cast<std::uint32_t>(phase_id));
  }
}

}  // namespace rtc::mpc
