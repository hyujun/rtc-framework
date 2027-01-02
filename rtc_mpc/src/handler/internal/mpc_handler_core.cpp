/// @file mpc_handler_core.cpp
/// @brief Implementation of the shared MPC solve pipeline used by both
///        `ContactLightMPC` and `ContactRichMPC`.

#include "handler/internal/mpc_handler_core.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <aligator/core/traj-opt-problem.hpp>
#include <aligator/fwd.hpp>
#include <aligator/math.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody.hpp>
#pragma GCC diagnostic pop

#include "rtc_mpc/feedback/riccati_feedback.hpp"
#include "rtc_mpc/reference/stage_reference.hpp"

#include <omp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace rtc::mpc::internal {

namespace {

using Solver = aligator::SolverProxDDPTpl<double>;

/// @brief Clamp an int `v` against the compile-time capacity `cap`,
///        returning true when the input fit.
[[nodiscard]] bool CapacityOk(int v, int cap) noexcept {
  return v >= 0 && v <= cap;
}

/// @brief A node spacing the solution can carry: finite and positive. A NaN
///        passes every `dt <= 0` check downstream, so it is caught here.
[[nodiscard]] bool NodeDtValid(double dt) noexcept {
  return std::isfinite(dt) && dt > 0.0;
}

/// @brief Whether `cfg.num_threads` (> 1) can run as an OpenMP team: the
///        profile reserves a slot for every worker, Aligator was built with
///        its OpenMP paths, the runtime admits that many threads, and this is
///        not already a parallel region (a nested team would not be the pool
///        the MPC thread pins).
[[nodiscard]] bool SolverThreadsAvailable(const MPCSolverConfig& cfg) noexcept {
#ifdef ALIGATOR_MULTITHREADING
  return cfg.num_threads - 1 <= cfg.worker_capacity && cfg.num_threads <= omp_get_thread_limit() &&
         omp_in_parallel() == 0;
#else
  static_cast<void>(cfg);
  return false;
#endif
}

/// @brief The ranges of `MPCSolverConfig` (its field comments). A NaN
///        tolerance fails the `> 0` tests.
[[nodiscard]] bool SolverConfigValid(const MPCSolverConfig& cfg) noexcept {
  if (!(cfg.prim_tol > 0.0) || !(cfg.dual_tol > 0.0) || !(cfg.mu_init > 0.0) ||
      cfg.max_iters <= 0 || cfg.max_al_iters <= 0 || cfg.refine_iters < 0) {
    return false;
  }
  if (!std::isfinite(cfg.publish_deadline_ms) || cfg.publish_deadline_ms < 0.0 ||
      !std::isfinite(cfg.publish_prim_tol) || cfg.publish_prim_tol < 0.0 ||
      !std::isfinite(cfg.refine_prim_tol) || cfg.refine_prim_tol < 0.0) {
    return false;
  }
  if (cfg.linear_solver != MPCLinearSolver::kSerial || !cfg.force_initial_condition ||
      cfg.num_threads < 1 || cfg.worker_capacity < 0) {
    return false;
  }
  return cfg.num_threads == 1 || SolverThreadsAvailable(cfg);
}

/// @brief Restores the calling thread's OpenMP ICVs on scope exit.
///
/// Aligator's `setNumThreads` writes `omp_set_num_threads(n)` and
/// `omp_set_dynamic(true)` into the ICVs of whichever thread calls it — Init's
/// caller (a lifecycle thread, a test's main thread, or the MPC thread during
/// a cross-mode swap) — while the solver itself only needs its stored count.
/// Restoring keeps Init from changing how that thread's own parallel code (and
/// Eigen, which sizes its pool from these ICVs) behaves.
class OmpIcvGuard {
 public:
  OmpIcvGuard() noexcept : max_threads_(omp_get_max_threads()), dynamic_(omp_get_dynamic()) {}

  ~OmpIcvGuard() {
    omp_set_num_threads(max_threads_);
    omp_set_dynamic(dynamic_);
  }

  OmpIcvGuard(const OmpIcvGuard&) = delete;
  OmpIcvGuard& operator=(const OmpIcvGuard&) = delete;
  OmpIcvGuard(OmpIcvGuard&&) = delete;
  OmpIcvGuard& operator=(OmpIcvGuard&&) = delete;

 private:
  int max_threads_;
  int dynamic_;
};

}  // namespace

void ShiftWarmStart(aligator::ResultsTpl<double>& results,
                    const aligator::TrajOptProblemTpl<double>& problem, const Eigen::VectorXd& x0,
                    int shift, const OCPHandlerBase& ocp, bool reference_seed) {
  if (shift == 0) {
    results.xs.front() = x0;
  }
  for (int i = 0; i < shift; ++i) {
    results.cycleAppend(problem, x0);
  }
  if (reference_seed) {
    const auto n = static_cast<int>(results.us.size());
    for (int k = std::max(0, n - shift); k < n; ++k) {
      // Written only on success: a node without a reference keeps the copy.
      static_cast<void>(ocp.ReferenceControl(k, results.us[static_cast<std::size_t>(k)]));
    }
  }
}

void MPCHandlerCore::RecomputeContactVarDim(const RobotModelHandler& model) noexcept {
  int total = 0;
  for (const auto& frame : model.contact_frames()) {
    total += frame.dim;
  }
  n_contact_vars_ = total;
}

MPCInitError MPCHandlerCore::Init(const MPCSolverConfig& solver_cfg, const RobotModelHandler& model,
                                  const OCPLimits& limits, const PhaseContext& initial_ctx,
                                  OCPHandlerBase& ocp) noexcept {
  initialised_ = false;

  if (!model.Initialised()) {
    return MPCInitError::kModelNotInitialised;
  }
  // A joint-torque OCP (u = τ, nu == nv) cannot drive a free-flyer, and a
  // kinodynamic OCP has no wrench block without one.
  const ControlModel control = ocp.control_model();
  if (control == ControlModel::kJointTorque && model.floating_base()) {
    return MPCInitError::kFloatingBaseUnsupported;
  }
  if (control == ControlModel::kKinodynamicWrench && !model.floating_base()) {
    return MPCInitError::kFixedBaseUnsupported;
  }
  if (!SolverConfigValid(solver_cfg)) {
    return MPCInitError::kInvalidSolverConfig;
  }
  if (initial_ctx.ocp_type != ocp.ocp_type()) {
    return MPCInitError::kOcpTypeMismatch;
  }
  if (!NodeDtValid(initial_ctx.cost_config.dt)) {
    return MPCInitError::kOCPBuildFailed;
  }

  const OCPBuildError be = ocp.Build(initial_ctx, model, limits);
  if (be != OCPBuildError::kNoError) {
    return MPCInitError::kOCPBuildFailed;
  }

  try {
    solver_ = std::make_unique<Solver>(solver_cfg.prim_tol, solver_cfg.mu_init,
                                       static_cast<std::size_t>(solver_cfg.max_iters));
    solver_->setDualTolerance(solver_cfg.dual_tol);
    solver_->max_al_iters = static_cast<std::size_t>(solver_cfg.max_al_iters);
    solver_->verbose_ = solver_cfg.verbose ? aligator::VERBOSE : aligator::QUIET;
    // The thread count is set before setup(), which sizes the per-thread
    // workspaces. One thread leaves Aligator at its default (no call at all),
    // so the serial solve is exactly what it was before threads existed.
    // The guard spans setup() too, so nothing Aligator does while sizing those
    // workspaces outlives Init in the caller's ICVs.
    std::optional<OmpIcvGuard> icv_guard;
    if (solver_cfg.num_threads > 1) {
      icv_guard.emplace();
      solver_->setNumThreads(static_cast<std::size_t>(solver_cfg.num_threads));
    }
    solver_->rollout_type_ = solver_cfg.rollout_type == MPCRolloutType::kNonlinear
                                 ? aligator::RolloutType::NONLINEAR
                                 : aligator::RolloutType::LINEAR;
    solver_->linear_solver_choice = aligator::LQSolverChoice::SERIAL;
    solver_->force_initial_condition_ = true;
    solver_->setup(ocp.problem());
    if (solver_cfg.step_acceptance == MPCStepAcceptance::kFilter) {
      solver_->sa_strategy_ = aligator::StepAcceptanceStrategy::FILTER;
      // The filter keeps at most one pair an accepted step: sized here so a
      // solve does not grow it.
      // (a continued run starts from an emptied filter).
      solver_->filter_.filter_pairs_.reserve(
          static_cast<std::size_t>(std::max(solver_cfg.max_iters, solver_cfg.refine_iters)) + 1U);
    }
  } catch (...) {
    solver_.reset();
    return MPCInitError::kSolverSetupFailed;
  }

  model_ = &model;
  limits_ = limits;
  solver_cfg_ = solver_cfg;

  horizon_length_ = ocp.horizon_length();
  nq_ = model.nq();
  nv_ = model.nv();
  nu_ = model.nu();
  ndx_ = 2 * nv_;  // state tangent [dq; dv], fixed or floating base
  control_model_ = control;
  RecomputeContactVarDim(model);

  x_current_ = Eigen::VectorXd::Zero(nq_ + nv_);
  q_current_ = Eigen::VectorXd::Zero(nq_);
  tau_g_ = Eigen::VectorXd::Zero(nv_);
  pdata_ = std::make_unique<pinocchio::Data>(model.model());
  base_gain_ = BaseFeedbackGain{};
  if (control_model_ == ControlModel::kKinodynamicWrench) {
    (void)base_gain_.Init(model);
  }

  // Cache dt from the first cost_config so MPCSolution carries a valid
  // spacing; UpdateReferences / Build on later ticks may update it.
  dt_ = initial_ctx.cost_config.dt;

  // The OCP names its cold seed (gravity compensation is joint-torque only).
  use_gravity_comp_seed_ =
      ocp.cold_seed() == ColdSeed::kGravityCompensation && control == ControlModel::kJointTorque;
  use_reference_control_seed_ = ocp.cold_seed() == ColdSeed::kReferenceControl;

  // Allocate warm-start buffers matching the solver's internal shapes.
  xs_warm_.assign(static_cast<std::size_t>(horizon_length_ + 1), Eigen::VectorXd::Zero(nq_ + nv_));
  us_warm_.assign(static_cast<std::size_t>(horizon_length_), Eigen::VectorXd::Zero(nu_));

  first_solve_after_build_ = true;
  have_node_index_ = false;
  last_node_shift_ = 0;
  initialised_ = true;
  return MPCInitError::kNoError;
}

void MPCHandlerCore::ColdSeedGuess(const OCPHandlerBase& ocp, const Eigen::VectorXd& q_current,
                                   const Eigen::VectorXd& x_current) noexcept {
  // Populate xs_warm_: broadcast current state across every node.
  for (auto& x : xs_warm_) {
    if (x.size() == x_current.size()) {
      x = x_current;
    }
  }
  if (use_gravity_comp_seed_) {
    // Risk #14 mitigation for ContactRich: gravity-comp τ drives the
    // constraint-force equilibrium λ → 0 at neutral pose.
    pinocchio::computeGeneralizedGravity(model_->model(), *pdata_, q_current);
    tau_g_ = pdata_->g;
    for (auto& u : us_warm_) {
      if (u.size() == tau_g_.size()) {
        u = tau_g_;
      }
    }
  } else if (use_reference_control_seed_) {
    // The OCP's own per-node reference (UpdateReferences ran this tick):
    // a start that satisfies what its constraints ask of the input.
    for (std::size_t k = 0; k < us_warm_.size(); ++k) {
      if (!ocp.ReferenceControl(static_cast<int>(k), us_warm_[k])) {
        us_warm_[k].setZero();
      }
    }
  } else {
    // ContactLight: zero torque is the cheaper seed — no self-gravity
    // drift to wrestle the cost landscape against.
    for (auto& u : us_warm_) {
      u.setZero();
    }
  }
}

namespace {

/// `out` is a reused slot: a failed tick must leave it with a status that
/// matches the error it reports, so the slot never looks like a solve that
/// happened. Mapped once here, written once at Solve's exit.
[[nodiscard]] constexpr SolverStatus StatusForError(MPCSolveError err) noexcept {
  switch (err) {
    case MPCSolveError::kSolutionTruncated:
      return SolverStatus::kTruncated;
    case MPCSolveError::kSolverException:
      return SolverStatus::kException;
    case MPCSolveError::kSolverDiverged:
      return SolverStatus::kDiverged;
    default:
      return SolverStatus::kNotSolved;
  }
}

}  // namespace

MPCSolveError MPCHandlerCore::Solve(const PhaseContext& ctx, const MPCStateSnapshot& state,
                                    OCPHandlerBase& ocp, MPCSolution& out) noexcept {
  const MPCSolveError err = SolveImpl(ctx, state, ocp, out);
  if (err != MPCSolveError::kNoError) {
    out.status = StatusForError(err);
  }
  return err;
}

MPCSolveError MPCHandlerCore::SolveImpl(const PhaseContext& ctx, const MPCStateSnapshot& state,
                                        OCPHandlerBase& ocp, MPCSolution& out) noexcept {
  refinable_ = false;
  if (!initialised_ || solver_ == nullptr || model_ == nullptr) {
    return MPCSolveError::kNotInitialised;
  }
  if (state.nq != nq_ || state.nv != nv_) {
    return MPCSolveError::kStateDimMismatch;
  }
  if (ctx.ocp_type != ocp.ocp_type()) {
    return MPCSolveError::kRebuildRequired;
  }
  // Checked before the context reaches the OCP: its own validation is a
  // `dt <= 0` test, which a NaN passes.
  if (!NodeDtValid(ctx.cost_config.dt)) {
    return MPCSolveError::kOCPRebuildFailed;
  }
  if (!CapacityOk(horizon_length_, kMaxHorizon) || !CapacityOk(nq_, kMaxNq) ||
      !CapacityOk(nv_, kMaxNv) || !CapacityOk(nu_, kMaxNu) || !CapacityOk(ndx_, kMaxNdx) ||
      !CapacityOk(n_contact_vars_, kMaxContactVars)) {
    return MPCSolveError::kSolutionTruncated;
  }
  // A non-finite state would become the problem's initial condition, and the
  // solver can hand such a trajectory back as converged. Reject it before
  // anything is written, so the warm start of the next tick stays intact.
  if (!StateFinite(state)) {
    return MPCSolveError::kStateDimMismatch;
  }
  // A non-unit base quaternion gives a finite but wrong state, so it is
  // refused, not normalised (the solver's own steps renormalise).
  if (!model_->layout().BaseQuaternionIsUnit(
          Eigen::Map<const Eigen::VectorXd>(state.q.data(), nq_))) {
    return MPCSolveError::kStateDimMismatch;
  }

  // Copy RT-side state into pre-allocated Eigen buffers.
  for (int i = 0; i < nq_; ++i)
    q_current_[i] = state.q[static_cast<std::size_t>(i)];
  for (int i = 0; i < nq_; ++i)
    x_current_[i] = state.q[static_cast<std::size_t>(i)];
  for (int i = 0; i < nv_; ++i)
    x_current_[nq_ + i] = state.v[static_cast<std::size_t>(i)];

  // Attempt reference update; fall through to a full rebuild on topology
  // change. Every tick pays the ref-update cost so continuously-moving
  // references (EE target slewing within a phase) stay in sync.
  const OCPBuildError upd = ocp.UpdateReferences(ctx);
  if (upd == OCPBuildError::kInvalidPhaseContext) {
    // An OCP whose config fixes its topology cannot be rebuilt into another
    // one; trying would only allocate.
    if (!ocp.RebuildsOnContextChange()) {
      return MPCSolveError::kOCPRebuildFailed;
    }
    const OCPBuildError be = ocp.Build(ctx, *model_, limits_);
    if (be != OCPBuildError::kNoError) {
      return MPCSolveError::kOCPRebuildFailed;
    }
    try {
      solver_->setup(ocp.problem());
    } catch (...) {
      return MPCSolveError::kOCPRebuildFailed;
    }
    horizon_length_ = ocp.horizon_length();
    first_solve_after_build_ = true;
    have_node_index_ = false;
    // Re-size warm buffers in case horizon changed.
    xs_warm_.assign(static_cast<std::size_t>(horizon_length_ + 1),
                    Eigen::VectorXd::Zero(nq_ + nv_));
    us_warm_.assign(static_cast<std::size_t>(horizon_length_), Eigen::VectorXd::Zero(nu_));
  } else if (upd != OCPBuildError::kNoError) {
    return MPCSolveError::kOCPRebuildFailed;
  }
  dt_ = ctx.cost_config.dt;

  // Update the problem's initial-state constraint so the solver enforces
  // x_0 = x_current (force_initial_condition_ defaults to true).
  try {
    ocp.problem().setInitState(x_current_);
  } catch (...) {
    return MPCSolveError::kSolverException;
  }

  // A state from another state stream (the consumer reset or switched its
  // source) is not a continuation of the iterates: a cold seed, as after a
  // build.
  const bool state_epoch_changed = have_state_epoch_ && state.state_epoch != last_state_epoch_;
  have_state_epoch_ = true;
  last_state_epoch_ = state.state_epoch;
  if (state_epoch_changed && !first_solve_after_build_) {
    ClearDuals();
  }

  // How far the warm start moves: one node a tick, or on a node grid the
  // index difference since the iterates' solve. Going back, or by the horizon
  // or more, leaves nothing to shift: a cold seed.
  bool cold_seeded = first_solve_after_build_ || state_epoch_changed;
  int shift = 1;
  if (!cold_seeded && ctx.on_node_grid && have_node_index_) {
    const std::int64_t d = ctx.node_index - last_node_index_;
    if (d < 0 || d >= static_cast<std::int64_t>(horizon_length_)) {
      ClearDuals();
      cold_seeded = true;
    } else {
      shift = static_cast<int>(d);
    }
  }
  last_node_shift_ = 0;
  if (cold_seeded) {
    ColdSeedGuess(ocp, q_current_, x_current_);
    first_solve_after_build_ = false;
  } else {
    // Aligator's canonical shift-warm-start, `shift` times: rotates
    // xs/us/vs/lams/gains left by one node in-place (no alloc), re-seeds
    // xs.front() = x0. The nodes appended at the end start from the
    // reference control.
    try {
      ShiftWarmStart(solver_->results_, ocp.problem(), x_current_, shift, ocp,
                     use_reference_control_seed_);
    } catch (...) {
      DiscardIterates();  // the rotation may have stopped partway
      return MPCSolveError::kSolverException;
    }
    last_node_shift_ = shift;
  }
  have_node_index_ = ctx.on_node_grid;
  last_node_index_ = ctx.node_index;

  // Stage the warm-start in separate xs_warm_ / us_warm_ buffers so
  // Aligator's assign_no_resize doesn't alias results_.xs onto itself
  // inside check_initial_guess_and_assign.
  {
    auto& xs_r = solver_->results_.xs;
    auto& us_r = solver_->results_.us;
    if (cold_seeded || xs_warm_.size() != xs_r.size() || us_warm_.size() != us_r.size()) {
      // Cold path populated xs_warm_/us_warm_ directly (ColdSeedGuess).
      // Nothing extra to do.
    } else {
      // Shifted results_ already hold the warm-start (from cycleAppend);
      // mirror them into the separate buffers we pass to run().
      for (std::size_t i = 0; i < xs_warm_.size(); ++i) {
        if (xs_warm_[i].size() == xs_r[i].size())
          xs_warm_[i] = xs_r[i];
      }
      for (std::size_t i = 0; i < us_warm_.size(); ++i) {
        if (us_warm_[i].size() == us_r[i].size())
          us_warm_[i] = us_r[i];
      }
    }
  }

  // Aligator resets the line search's running average only when a solve's
  // inner loop returns early; the switch starts every solve from a clear one.
  if (solver_cfg_.reset_line_search) {
    solver_->linesearch_.reset();  // no allocation: two scalars
  }
  // Aligator never empties the filter, and its pairs belong to the last
  // solve's problem.
  if (solver_cfg_.step_acceptance == MPCStepAcceptance::kFilter) {
    solver_->filter_.resetFilter(0.0, solver_->ls_params.alpha_min,
                                 solver_->ls_params.max_num_steps);  // clear(): no allocation
  }
  const auto t0 = std::chrono::steady_clock::now();
  bool converged = false;
  try {
    converged = solver_->run(ocp.problem(), xs_warm_, us_warm_);
  } catch (...) {
    // Aligator accepts a step into results_ before its own NaN checks throw,
    // so a throw can leave the rejected iterate behind.
    DiscardIterates();
    return MPCSolveError::kSolverException;
  }
  const auto t1 = std::chrono::steady_clock::now();
  const auto dur_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());

  // A non-finite value anywhere in what PackSolution ships invalidates the
  // solve, converged or not: the solver's own criteria can pass with a
  // non-finite iterate (a control the dynamics never read, for one). A
  // finite, non-converged solve used its budget and is still usable.
  if (!SolutionFinite()) {
    DiscardIterates();
    return MPCSolveError::kSolverDiverged;
  }

  PackSolution(ocp, ctx, state, out, converged, dur_ns);
  out.cold_start = cold_seeded;
  out.horizon_offset_ns =
      ctx.on_node_grid ? static_cast<std::int64_t>(std::llround(ctx.horizon_offset * 1e9)) : 0;
  refinable_ = true;
  refinable_sequence_ = state.sequence;
  return MPCSolveError::kNoError;
}

MPCSolveError MPCHandlerCore::Refine(const PhaseContext& ctx, const MPCStateSnapshot& state,
                                     OCPHandlerBase& ocp, MPCSolution& out) noexcept {
  if (!initialised_ || solver_ == nullptr) {
    return MPCSolveError::kNotInitialised;
  }
  if (solver_cfg_.refine_iters <= 0 || !refinable_ || state.sequence != refinable_sequence_) {
    return MPCSolveError::kNoError;  // nothing to continue: `out` stays the Solve's
  }
  refinable_ = false;
  // The problem still holds this snapshot's initial state and references;
  // only the starting iterates move, staged as in SolveImpl (no aliasing).
  {
    const auto& xs_r = solver_->results_.xs;
    const auto& us_r = solver_->results_.us;
    for (std::size_t i = 0; i < xs_warm_.size() && i < xs_r.size(); ++i) {
      if (xs_warm_[i].size() == xs_r[i].size())
        xs_warm_[i] = xs_r[i];
    }
    for (std::size_t i = 0; i < us_warm_.size() && i < us_r.size(); ++i) {
      if (us_warm_[i].size() == us_r[i].size())
        us_warm_[i] = us_r[i];
    }
  }
  if (solver_cfg_.step_acceptance == MPCStepAcceptance::kFilter) {
    solver_->filter_.resetFilter(0.0, solver_->ls_params.alpha_min,
                                 solver_->ls_params.max_num_steps);  // clear(): no allocation
  }
  const int first_iterations = out.iterations;
  const std::uint64_t first_ns = out.solve_duration_ns;
  const bool cold_start = out.cold_start;
  const std::int64_t horizon_offset_ns = out.horizon_offset_ns;
  const std::size_t base_iters = solver_->max_iters;
  solver_->max_iters = static_cast<std::size_t>(solver_cfg_.refine_iters);
  const auto t0 = std::chrono::steady_clock::now();
  bool converged = false;
  try {
    converged = solver_->run(ocp.problem(), xs_warm_, us_warm_);
  } catch (...) {
    solver_->max_iters = base_iters;
    DiscardIterates();
    out.status = StatusForError(MPCSolveError::kSolverException);
    return MPCSolveError::kSolverException;
  }
  solver_->max_iters = base_iters;
  const auto dur_ns = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0)
          .count());
  if (!SolutionFinite()) {
    DiscardIterates();
    out.status = StatusForError(MPCSolveError::kSolverDiverged);
    return MPCSolveError::kSolverDiverged;
  }
  PackSolution(ocp, ctx, state, out, converged, first_ns + dur_ns);
  out.iterations += first_iterations;
  out.cold_start = cold_start;
  out.horizon_offset_ns = horizon_offset_ns;
  return MPCSolveError::kNoError;
}

bool MPCHandlerCore::SolutionFinite() const noexcept {
  const auto& results = solver_->results_;
  // The residual summary is shipped too.
  if (!std::isfinite(results.prim_infeas) || !std::isfinite(results.dual_infeas) ||
      !std::isfinite(results.traj_cost_) || !std::isfinite(results.merit_value_)) {
    return false;
  }
  for (const Eigen::VectorXd& x : results.xs) {
    if (!x.allFinite()) {
      return false;
    }
  }
  for (const Eigen::VectorXd& u : results.us) {
    if (!u.allFinite()) {
      return false;
    }
  }
  // Not shipped, but the next tick's warm start shifts them in.
  for (const Eigen::VectorXd& l : results.lams) {
    if (!l.allFinite()) {
      return false;
    }
  }
  for (const Eigen::VectorXd& v : results.vs) {
    if (!v.allFinite()) {
      return false;
    }
  }
  // The per-node residuals are shipped too.
  for (const Eigen::VectorXd& f : solver_->workspace_.dyn_slacks) {
    if (!f.allFinite()) {
      return false;
    }
  }
  if (!solver_->workspace_.stage_cstr_violations.allFinite()) {
    return false;
  }
  // Only the gain block PackRiccatiGain copies is shipped.
  const std::size_t gain_nodes = std::min(
      static_cast<std::size_t>(std::min(horizon_length_, kMaxGainNodes)), results.gains_.size());
  for (std::size_t k = 0; k < gain_nodes; ++k) {
    const Eigen::MatrixXd& gk = results.gains_[k];
    if (gk.rows() >= nu_ && gk.cols() >= ndx_ + 1 && !gk.topRightCorner(nu_, ndx_).allFinite()) {
      return false;
    }
  }
  return true;
}

void MPCHandlerCore::DiscardIterates() noexcept {
  // run() keeps results_' multipliers when it is given none, and a later
  // SeedWarmStart may overwrite only part of xs / us — so every slot is reset,
  // not just flagged: the measured state at every node, zero elsewhere.
  auto& results = solver_->results_;
  for (Eigen::VectorXd& x : results.xs) {
    if (x.size() == x_current_.size()) {
      x = x_current_;
    } else {
      x.setZero();
    }
  }
  for (Eigen::VectorXd& u : results.us) {
    u.setZero();
  }
  ClearDuals();
  first_solve_after_build_ = true;
  have_node_index_ = false;
}

void MPCHandlerCore::ClearDuals() noexcept {
  auto& results = solver_->results_;
  for (Eigen::VectorXd& l : results.lams) {
    l.setZero();
  }
  for (Eigen::VectorXd& v : results.vs) {
    v.setZero();
  }
  for (Eigen::MatrixXd& g : results.gains_) {
    g.setZero();
  }
}

void MPCHandlerCore::PackNodeResiduals(MPCSolution& out) const noexcept {
  const auto& ws = solver_->workspace_;
  const auto n_nodes = static_cast<std::size_t>(horizon_length_) + 1;
  for (std::size_t k = 0; k < out.node_prim_inf.size(); ++k) {
    double r = 0.0;
    if (k < n_nodes) {
      if (k < ws.dyn_slacks.size()) {
        r = aligator::math::infty_norm(ws.dyn_slacks[k]);
      }
      if (static_cast<Eigen::Index>(k) < ws.stage_cstr_violations.size()) {
        r = std::max(r, ws.stage_cstr_violations[static_cast<Eigen::Index>(k)]);
      }
    }
    out.node_prim_inf[k] = r;
  }
}

void MPCHandlerCore::SeedWarmStart(const MPCSolution& prev, OCPHandlerBase& ocp) noexcept {
  if (!initialised_ || solver_ == nullptr)
    return;
  if (!prev.IsValid())
    return;

  auto& xs = solver_->results_.xs;
  auto& us = solver_->results_.us;
  const int H = horizon_length_;
  const int Hp = std::min(prev.horizon_length, H);

  // Copy states (nodes 0..Hp). Dim mismatches silently truncate / pad.
  const int nq_copy = std::min(prev.nq, nq_);
  const int nv_copy = std::min(prev.nv, nv_);
  for (int k = 0; k <= Hp && static_cast<std::size_t>(k) < xs.size(); ++k) {
    if (xs[static_cast<std::size_t>(k)].size() != nq_ + nv_)
      continue;
    for (int i = 0; i < nq_copy; ++i) {
      xs[static_cast<std::size_t>(k)][i] =
          prev.q_traj[static_cast<std::size_t>(k)][static_cast<std::size_t>(i)];
    }
    for (int i = 0; i < nv_copy; ++i) {
      xs[static_cast<std::size_t>(k)][nq_ + i] =
          prev.v_traj[static_cast<std::size_t>(k)][static_cast<std::size_t>(i)];
    }
  }
  // Copy controls (nodes 0..Hp-1).
  const int nu_copy = std::min(prev.nu, nu_);
  for (int k = 0; k < Hp && static_cast<std::size_t>(k) < us.size(); ++k) {
    if (us[static_cast<std::size_t>(k)].size() != nu_)
      continue;
    for (int i = 0; i < nu_copy; ++i) {
      us[static_cast<std::size_t>(k)][i] =
          prev.u_traj[static_cast<std::size_t>(k)][static_cast<std::size_t>(i)];
    }
  }

  // Skip the cold-seed on the very next Solve — we have a warm trajectory
  // (of another handler: no node grid index to shift by). The seed's state
  // stream is the iterates' now: a snapshot of another one still starts cold.
  first_solve_after_build_ = false;
  have_node_index_ = false;
  have_state_epoch_ = true;
  last_state_epoch_ = prev.state_epoch;
  (void)ocp;
}

void MPCHandlerCore::PackRiccatiGain(std::size_t k, MPCSolution& out) const noexcept {
  // `out` is a reused slot, so a node we cannot pack must not keep the gain
  // of an earlier solve under this solve's dimensions: clear it instead.
  std::array<double, MPCSolution::kRiccatiGainFlatSize>& flat = out.K_riccati[k];
  const std::vector<Eigen::MatrixXd>& gains = solver_->results_.gains_;
  if (k >= gains.size()) {
    flat.fill(0.0);
    return;
  }
  const Eigen::MatrixXd& gk = gains[k];
  if (gk.rows() < nu_ || gk.cols() < ndx_ + 1) {
    flat.fill(0.0);
    return;
  }

  // gains_[k] is (nu + nc + ndx2) × (1 + ndx1) ColMajor: column 0 is the
  // feedforward term, the top-nu × right-ndx block is the feedback gain.
  // The flat layout (row-major, stride = actual ndx) is owned by
  // PackRiccatiGainRowMajor so writer and reader share one definition.
  // Solve() has already checked nu_ and ndx_ against the capacities, so a
  // false here means the capacity check and the pack disagree — clear.
  if (!PackRiccatiGainRowMajor(gk.topRightCorner(nu_, ndx_), flat.data(), flat.size())) {
    flat.fill(0.0);
  }
}

void MPCHandlerCore::PackSolution(const OCPHandlerBase& ocp, const PhaseContext& ctx,
                                  const MPCStateSnapshot& state, MPCSolution& out, bool converged,
                                  std::uint64_t solve_duration_ns) noexcept {
  const auto& results = solver_->results_;
  const auto& xs = results.xs;
  const auto& us = results.us;

  out.timestamp_ns =
      static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
  out.solve_duration_ns = solve_duration_ns;
  out.horizon_length = horizon_length_;
  out.dt_node = dt_;
  // The solver returned finite iterates (the caller rejected NaN), so a
  // non-converged solve is a budget-exhausted, still-usable one.
  MarkSolved(out, converged);
  out.iterations = static_cast<int>(results.num_iters);
  out.residuals.prim_inf = results.prim_infeas;
  out.residuals.dual_inf = results.dual_infeas;
  out.residuals.traj_cost = results.traj_cost_;
  out.residuals.merit = results.merit_value_;
  out.observation_stamp_ns = state.timestamp_ns;
  out.observation_sequence = state.sequence;
  out.observation_source_sequence = state.source_sequence;
  out.model_epoch = state.model_epoch;
  out.state_epoch = state.state_epoch;
  // plan_id is stamped by the publisher; the receive stamp by the consumer.
  out.nq = nq_;
  out.nv = nv_;
  out.nu = nu_;
  out.nx = nq_ + nv_;
  out.ndx = ndx_;
  out.n_contact_vars = n_contact_vars_;

  // State + control trajectories.
  const std::size_t H = static_cast<std::size_t>(horizon_length_);
  for (std::size_t k = 0; k <= H && k < xs.size(); ++k) {
    const auto& x = xs[k];
    if (x.size() == nq_ + nv_) {
      for (int i = 0; i < nq_; ++i) {
        out.q_traj[k][static_cast<std::size_t>(i)] = x[i];
      }
      for (int i = 0; i < nv_; ++i) {
        out.v_traj[k][static_cast<std::size_t>(i)] = x[nq_ + i];
      }
    }
  }
  for (std::size_t k = 0; k < H && k < us.size(); ++k) {
    const auto& u = us[k];
    if (u.size() == nu_) {
      for (int i = 0; i < nu_; ++i) {
        out.u_traj[k][static_cast<std::size_t>(i)] = u[i];
      }
    }
  }

  // Free-flyer quaternions on one hemisphere along the horizon: q and −q are
  // the same rotation, and the solver's iterates may hold either. Node 0 is
  // the measured state and stays as measured.
  if (model_->layout().floating_base()) {
    constexpr auto kQuat = static_cast<std::size_t>(kFreeFlyerQuatOffset);
    constexpr auto kQuatN = static_cast<std::size_t>(kFreeFlyerQuatSize);
    for (std::size_t k = 1; k <= H && k < xs.size(); ++k) {
      double dot = 0.0;
      for (std::size_t j = 0; j < kQuatN; ++j) {
        dot += out.q_traj[k - 1][kQuat + j] * out.q_traj[k][kQuat + j];
      }
      if (dot < 0.0) {
        for (std::size_t j = 0; j < kQuatN; ++j) {
          out.q_traj[k][kQuat + j] = -out.q_traj[k][kQuat + j];
        }
      }
    }
  }

  // The horizon's contact modes and schedule ids; a node past the horizon,
  // or an OCP without one, is 0 (`out` is a reused slot).
  const HorizonReference* horizon = ctx.horizon;
  out.schedule_id = horizon != nullptr ? horizon->schedule_id : 0;
  out.schedule_epoch = horizon != nullptr ? horizon->schedule_epoch : 0;
  out.schedule_revision = horizon != nullptr ? horizon->schedule_revision : 0;
  out.landing_support_s = horizon != nullptr ? horizon->landing_support_s : 0.0;
  for (std::size_t k = 0; k < out.node_mode.size(); ++k) {
    out.node_mode[k] =
        (horizon != nullptr && k <= H && k < horizon->n_stages) ? horizon->stages[k].mode : 0U;
  }

  // Feed-forward acceleration: a copy of τ for the joint-torque OCPs (the
  // whole-body layer downstream recomputes the mapping); for a kinodynamic
  // one the mean acceleration of each node interval, every tangent row
  // (the base rows difference the LOCAL twists, as the state does).
  // Contact forces: the wrench block at the front of a kinodynamic `u`
  // (inactive slots included — the consumer masks them by node mode); a
  // joint-torque OCP ships none.
  (void)ocp;
  const bool kinodynamic = control_model_ == ControlModel::kKinodynamicWrench;
  const std::size_t n_lambda = std::min(static_cast<std::size_t>(n_contact_vars_),
                                        static_cast<std::size_t>(kMaxContactVars));
  for (std::size_t k = 0; k < H; ++k) {
    for (int i = 0; i < nv_; ++i) {
      const auto ii = static_cast<std::size_t>(i);
      if (kinodynamic) {
        // dt_ was checked positive and finite before the solve.
        out.a_ff_traj[k][ii] = (out.v_traj[k + 1][ii] - out.v_traj[k][ii]) / dt_;
      } else {
        out.a_ff_traj[k][ii] = i >= nu_ ? 0.0 : out.u_traj[k][ii];
      }
    }
    for (std::size_t i = 0; i < n_lambda; ++i) {
      out.lambda_traj[k][i] = kinodynamic ? out.u_traj[k][i] : 0.0;
    }
  }

  PackNodeResiduals(out);

  // Riccati gains — only the leading nodes are shipped (see kMaxGainNodes).
  out.gain_nodes = std::min(horizon_length_, kMaxGainNodes);
  for (std::size_t k = 0; k < static_cast<std::size_t>(out.gain_nodes); ++k) {
    PackRiccatiGain(k, out);
  }
  PackBaseGain(out);
}

void MPCHandlerCore::PackBaseGain(MPCSolution& out) noexcept {
  out.base_gain = base_gain_.Ready() && out.gain_nodes > 0;
  for (std::size_t k = 0; out.base_gain && k < static_cast<std::size_t>(out.gain_nodes); ++k) {
    const Eigen::Map<const Eigen::VectorXd> q(out.q_traj[k].data(), nq_);
    out.base_gain = base_gain_.Compute(q, out.node_mode[k], out.K_riccati[k].data(),
                                       out.K_base[k].data(), out.base_of_joint_acc[k]);
  }
}

}  // namespace rtc::mpc::internal
