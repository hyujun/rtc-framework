#ifndef RTC_MPC_HANDLER_MPC_HANDLER_BASE_HPP_
#define RTC_MPC_HANDLER_MPC_HANDLER_BASE_HPP_

/// @file mpc_handler_base.hpp
/// @brief Abstract MPC solve orchestrator — owns an `OCPHandlerBase` plus an
///        Aligator `SolverProxDDP` instance and drives warm-started solves.
///
/// Phase 5 contract (`git log --grep='rtc_mpc Phase 5'`):
/// - `Init` (off-RT): build the underlying OCP via `OCPHandlerBase::Build`,
///   call `solver.setup(problem)`, pre-allocate every workspace vector used
///   by `Solve`. Must be called once before the MPC thread starts ticking.
/// - `Solve` (off-RT but latency-sensitive): consume the latest RT state
///   snapshot + current `PhaseContext`, run one Aligator solve, pack the
///   result into the trivially-copyable `MPCSolution` that the MPC thread
///   ships to the RT side via `TripleBuffer`.
/// - `Solve` must not allocate after `Init` on steady-state topology. It
///   must not throw — Aligator calls are wrapped in `try/catch` and
///   converted into `MPCSolveError` enum values.
///
/// Warm-start strategy (common across concrete handlers):
/// - First solve after `Init`: the OCP's cold seed (`ColdSeed` — zero,
///   gravity-comp τ for contact-rich handlers, or the kinodynamic OCP's
///   per-node reference control) + `solver.run(problem, xs, us)`.
/// - Subsequent solves on unchanged topology: shift `results_` left via
///   `ResultsTpl::cycleAppend(problem, x_current)` and call
///   `solver.run(problem)` with empty inits so the solver re-uses
///   `results_.xs/us/vs/lams` directly — this is Aligator's canonical MPC
///   shift-warm-start path and does not allocate. One node a tick, or — for
///   a context on a node grid (`PhaseContext::on_node_grid`) — as many as
///   the grid index advanced since the last solve: none (node 0 takes the
///   measured state, nothing else moves), two or more after an overrun, a
///   cold seed when it went back or by the horizon or more (such a plan is
///   marked `MPCSolution::cold_start`, and the MPC thread publishes it only
///   once converged). After the shift an OCP whose
///   cold seed is its reference control seeds the controls of the nodes the
///   shift appended with it (the states stay the last node's, the
///   multipliers 0).
/// - Budget: every solve runs on the one budget (`max_iters`,
///   `max_al_iters`) — `MPCSolverConfig`. The first solve after a build, a
///   rebuild or a rejected solve is cold-seeded, not differently budgeted —
///   so an OCP that rebuilds on every phase change (`RebuildsOnContextChange`:
///   contact_light / contact_rich) cold-seeds at every phase change, and the
///   MPC thread publishes that solve only if it converged.
/// - On topology change (`ctx.phase_changed` with new horizon / active
///   contacts / weight-zero crossing): concrete handler re-Builds the OCP
///   and re-`setup`s the solver, then seeds the new workspace from the
///   previous solution where compatible. Cross-OCP-type transitions are
///   the factory's job (destroy + construct a different handler).
///
/// Cross-phase invariants upheld:
/// - Robot-agnostic: no robot identifiers touched here; everything flows
///   via `RobotModelHandler` + `PhaseContext` + `OCPLimits` (AGENTS.md §3
///   ARCH-1).
/// - RT-safety on `Solve`: no heap alloc, no throw, no mutex after first
///   tick on steady-state topology (AGENTS.md §3 RT-1 · RT-2 · RT-4;
///   `.claude/rules/rt-path.md`).

#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/ocp_handler_base.hpp"
#include "rtc_mpc/phase/phase_context.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <yaml-cpp/yaml.h>

#include <string_view>

namespace rtc::mpc {

/// @brief How ProxDDP accepts a step.
///
/// The line search's slope leaves out the merit's dependence on the dynamics
/// multipliers, which step with the iterate. Where that term outweighs the
/// primal slope every step length raises the merit: the search ends at its
/// smallest step and the solve stalls short of the dual tolerance, from a
/// cold seed and from a converged warm start alike. The filter judges a step
/// by the merit and the primal infeasibility themselves and has no slope to
/// get wrong; the handler empties it before each solve.
enum class MPCStepAcceptance {
  kLineSearch,  ///< Aligator's nonmonotone merit line search
  kFilter,      ///< Aligator's filter on (merit, primal infeasibility)
};

/// @brief How the solver rolls a step out along the horizon (Aligator's
///        `RolloutType`).
enum class MPCRolloutType {
  kLinear,     ///< the step of the linearised dynamics
  kNonlinear,  ///< the step re-simulated through the dynamics
};

/// @brief Aligator's LQ backend. Only the serial one is accepted.
///
/// A multi-threaded solve (`num_threads` > 1) parallelises the per-stage
/// evaluation and derivatives, which reproduce the serial solve bit for bit,
/// and keeps the serial Riccati recursion. Aligator 0.19's parallel LQ backend
/// stays refused: its feedback gains are wrong past node 0 (only the first
/// block's gain is assembled), every backward pass leaks a small heap block
/// per worker, two runs of one solver on one iterate differ, and an exception
/// inside its parallel region terminates the process.
enum class MPCLinearSolver {
  kSerial,
  kParallel,  ///< refused (`kInvalidSolverConfig`)
};

/// @brief Non-cost solver + handler configuration loaded once at
///        `MPCHandlerBase::Init`.
///
/// Proximal-DDP tolerances mirror Aligator's `SolverProxDDPTpl` ctor args.
/// Defaults are intentionally looser than Phase 3/4 fixtures so the typical
/// 20-node Panda solve converges in tens of iterations rather than hundreds.
///
/// One budget: every solve — the first after `Init`, a rebuild or a rejected
/// solve (cold-seeded) as much as a warm one — runs with (`max_iters`,
/// `max_al_iters`). `max_iters` counts Newton iterations over the whole
/// solve; every AL outer iteration re-evaluates the problem and its
/// derivatives, so `max_al_iters` is a budget too. Aligator tests
/// convergence at the head of the next iteration, so a solve that converges
/// in N iterations reports it only when the ceiling is at least N + 1 — at
/// exactly N the same iterates come back as `kMaxIters`. A cold solve on a
/// budget that cannot converge is withheld by the MPC thread; the next solve
/// warm-starts from its iterates and is judged by the residual rule.
///
/// `refine_iters` (default 0 = off) adds a second, conditional budget: a warm
/// solve that used `max_iters` without converging and whose consumed
/// segment's residual is over `publish_prim_tol` is continued once from its
/// own iterates for at most `refine_iters` more Newton iterations
/// (`MPCHandlerBase::Refine`), and the publish rules judge the continued
/// result. The trigger is `refine_prim_tol` when that is > 0 and
/// `publish_prim_tol` otherwise — so the continuation can run with the
/// residual rule off (`publish_prim_tol` 0: every finite solve is published,
/// continued or not). With both 0 nothing is continued. It never applies to a
/// cold-seeded solve. The continuation is a new solver run from the
/// first one's iterates and multipliers, not the same run with a larger
/// ceiling: `max_iters + refine_iters` at once gives other iterates.
///
/// The step acceptance (non-monotone line search) and the Hessian
/// approximation (Gauss-Newton) are Aligator's defaults and are not keys.
/// `reset_line_search` (default false, an evaluation switch) clears the line
/// search's running average before each solve: Aligator resets it only when
/// a solve's inner loop returns early, so a budget-exhausted solve hands it
/// to the next one.
///
/// Two publish rules, applied by the MPC thread (`HandlerMPCThread`), both off
/// at 0: a solve whose tick took longer than `publish_deadline_ms` since the
/// thread's `Solve` entry is not published; a budget-exhausted solve (`kMaxIters`) is
/// published only when the primal residual of the segment the consumer reads
/// (`MPCSolution::node_prim_inf`, nodes 0 … ⌈period/dt⌉ + 1) is at most
/// `publish_prim_tol` — a converged one always is. Either way the iterates
/// stay the next tick's warm start. Under an external trigger whose consumer
/// waits for the solve (the sim lock-step) a late one is published and only
/// counted; `enforce_deadline_on_trigger` (default false, an evaluation
/// switch) withholds it there too, as a free-running thread would.
///
/// `step_acceptance` (default the line search) chooses how every solve
/// accepts its steps (`MPCStepAcceptance`).
///
/// `require_fresh_state` (default false) makes the MPC thread solve each
/// state snapshot once: a tick whose snapshot carries the `sequence` of the
/// last attempted one is skipped (`HandlerMPCThread::RepeatedObservationSkips`).
///
/// `MPCFactory::LoadSolverConfig` reads exactly these keys and refuses a
/// `solver:` map with any other (a key that no longer exists must not change
/// the budget silently).
struct MPCSolverConfig {
  double prim_tol{1e-3};  ///< primal infeasibility target
  double dual_tol{1e-2};  ///< dual infeasibility target
  double mu_init{1e-2};   ///< AL penalty initial value
  int max_iters{30};      ///< per-solve Newton iteration ceiling
  int max_al_iters{20};   ///< per-solve AL outer-loop ceiling
  int refine_iters{0};  ///< ≥ 0; extra Newton iterations of a continued solve, 0 = never continued
  MPCRolloutType rollout_type{MPCRolloutType::kLinear};
  MPCLinearSolver linear_solver{MPCLinearSolver::kSerial};  ///< `kParallel` is refused
  /// Solver threads, the calling (MPC) thread included. 1 = the serial solve,
  /// untouched. More is accepted only when `num_threads - 1 <= worker_capacity`
  /// and the OpenMP runtime allows that many threads; the extra threads are
  /// the OpenMP pool the MPC thread pins at its loop entry.
  int num_threads{1};
  /// OpenMP worker slots the launch layout profile reserves for this solver
  /// (`rtc::SelectMpcWorkerSlots(profile).count`). Not a YAML key: the caller
  /// that knows the profile sets it (`MPCFactory::Create`'s argument). 0 —
  /// the default, and every profile without workers — admits only 1 thread.
  int worker_capacity{0};
  bool force_initial_condition{true};  ///< false is refused: node 0 is the measured state
  bool verbose{false};                 ///< route Aligator's own stdout log
  double publish_deadline_ms{0.0};     ///< [ms] ≥ 0; 0 = no deadline
  double publish_prim_tol{0.0};        ///< ≥ 0; 0 = publish every finite solve
  double refine_prim_tol{0.0};         ///< ≥ 0; 0 = `refine_iters` triggers on publish_prim_tol
  bool require_fresh_state{false};     ///< skip a snapshot already attempted
  bool enforce_deadline_on_trigger{false};  ///< withhold a late solve under a waiting trigger
  bool reset_line_search{false};            ///< clear the line search before each solve
  MPCStepAcceptance step_acceptance{MPCStepAcceptance::kLineSearch};
};

/// @brief Failure modes for @ref MPCHandlerBase::Init. Allocation is
///        permitted on this path; callers inspect the enum and either
///        retry with corrected inputs or abort before entering the MPC
///        loop.
enum class MPCInitError {
  kNoError = 0,
  kModelNotInitialised,      ///< RobotModelHandler.Initialised() == false
  kOCPBuildFailed,           ///< underlying OCPHandlerBase::Build rejected, or the
                             ///< context's node dt is not finite and positive
  kSolverSetupFailed,        ///< Aligator's setup() threw (caught internally)
  kInvalidSolverConfig,      ///< tolerances / iteration ceilings out of range, or a
                             ///< parallel LQ backend, more threads than the worker
                             ///< capacity / OpenMP allows (or a call from inside a
                             ///< parallel region), a free node 0, a negative or
                             ///< non-finite publish deadline or tolerance
  kOcpTypeMismatch,          ///< ctx.ocp_type != this handler's dispatch key
  kFloatingBaseUnsupported,  ///< free-flyer root under a joint-torque OCP (the shipped OCPs)
  kFixedBaseUnsupported,     ///< fixed base under a kinodynamic-wrench OCP
};

/// @brief Failure modes for @ref MPCHandlerBase::Solve. **Never thrown** —
///        the solve path is `noexcept`; failures surface via this enum.
enum class MPCSolveError {
  kNoError = 0,
  kNotInitialised,     ///< Solve called before successful Init
  kStateDimMismatch,   ///< snapshot.{nq,nv} differ from handler's model, its
                       ///< q / v hold a non-finite value, or its free-flyer
                       ///< quaternion is not unit length
  kRebuildRequired,    ///< phase_changed with cross-mode OCP type — the
                       ///< MPCFactory / orchestration layer must swap the
                       ///< handler, not this instance
  kOCPRebuildFailed,   ///< in-handler topology rebuild (horizon / contacts
                       ///< / weight-zero crossing) failed, or the context's
                       ///< node dt is not finite and positive
  kSolverException,    ///< Aligator threw during `run()` (caught, logged
                       ///< once in Debug builds, returned as an error so
                       ///< the RT thread can fall back to its last valid
                       ///< solution)
  kSolverDiverged,     ///< `run()` returned a non-finite state, control,
                       ///< multiplier, shipped gain or residual (converged or
                       ///< not) — the produced `out` is NOT valid
  kSolutionTruncated,  ///< horizon_length or a dim exceeds the fixed
                       ///< `MPCSolution` capacity (kMaxHorizon, kMaxNu,
                       ///< …). Indicates a configuration mistake, not a
                       ///< runtime condition.
};

/// @brief Abstract MPC handler. Concrete implementations pin themselves to
///        a single OCP dispatch key (`"contact_light"`, `"contact_rich"`)
///        and own exactly one OCP + one solver. Cross-key transitions are
///        done at the orchestration layer via `MPCFactory`.
class MPCHandlerBase {
 public:
  MPCHandlerBase() = default;
  virtual ~MPCHandlerBase() = default;

  MPCHandlerBase(const MPCHandlerBase&) = delete;
  MPCHandlerBase& operator=(const MPCHandlerBase&) = delete;
  MPCHandlerBase(MPCHandlerBase&&) = delete;
  MPCHandlerBase& operator=(MPCHandlerBase&&) = delete;

  /// @brief Build the underlying OCP and set up the solver. Allocation-
  ///        heavy, called once off-RT before the MPC thread starts.
  ///
  /// @param solver_cfg  tolerances / iter ceilings (non-cost)
  /// @param limits      non-cost OCP limits (friction_mu, u_min/u_max)
  /// @param model       initialised RobotModelHandler (must outlive this)
  /// @param initial_ctx first phase context — the OCP is `Build()`ed
  ///                    against this and the solver is seeded from a
  ///                    gravity-comp control trajectory.
  /// @return `kNoError` on success; on failure the handler stays in the
  ///         uninitialised state (`Initialised() == false`).
  [[nodiscard]] virtual MPCInitError Init(const MPCSolverConfig& solver_cfg,
                                          const RobotModelHandler& model, const OCPLimits& limits,
                                          const PhaseContext& initial_ctx) noexcept = 0;

  /// @brief Run one MPC tick. Called off the RT path, but on a
  ///        latency-sensitive MPC thread — must be `noexcept` and must not
  ///        allocate after the first call on steady-state topology.
  ///
  /// @param ctx    current phase context (same `ocp_type` as this handler).
  ///               `phase_changed==true` + in-type topology change triggers
  ///               a rebuild; a cross-type change returns
  ///               `kRebuildRequired` so the orchestrator can swap handlers.
  /// @param state  latest RT-side state snapshot (q, v, nq, nv, timestamp)
  /// @param out    filled on success: `xs/us/λ/K_riccati/converged/iters`
  /// @return enum; `out` is only guaranteed valid when `kNoError`.
  [[nodiscard]] virtual MPCSolveError Solve(const PhaseContext& ctx, const MPCStateSnapshot& state,
                                            MPCSolution& out) noexcept = 0;

  /// @brief Continue the solve the last successful `Solve` left, from its
  ///        own iterates, for at most `MPCSolverConfig::refine_iters` more
  ///        Newton iterations, and pack the result into @p out. Same thread
  ///        and allocation rules as `Solve`.
  ///
  /// @param ctx    the context of that `Solve`
  /// @param state  the snapshot of that `Solve`
  /// @param out    the solution that `Solve` filled; on `kNoError` it holds
  ///               the continued one — `iterations` and `solve_duration_ns`
  ///               are the two runs' sums, `cold_start` and
  ///               `horizon_offset_ns` are kept. Unchanged when there is
  ///               nothing to continue (`refine_iters == 0`, no successful
  ///               `Solve` since the last `Refine`, another snapshot).
  /// @return `kNoError`, or the solver error of the continued run — then
  ///         the iterates are discarded as after a failed `Solve`.
  ///
  /// The default does nothing: a handler without a continuation keeps the
  /// one budget.
  [[nodiscard]] virtual MPCSolveError Refine(const PhaseContext& ctx, const MPCStateSnapshot& state,
                                             MPCSolution& out) noexcept {
    static_cast<void>(ctx);
    static_cast<void>(state);
    static_cast<void>(out);
    return MPCSolveError::kNoError;
  }

  /// @return true once `Init` has succeeded.
  [[nodiscard]] virtual bool Initialised() const noexcept = 0;

  /// @return the solver configuration `Init` accepted (the defaults before)
  ///         — the MPC thread reads its publish rules from it.
  [[nodiscard]] virtual const MPCSolverConfig& solver_config() const noexcept = 0;

  /// @return `"contact_light"` or `"contact_rich"` — matches the underlying
  ///         OCP handler. Used by `MPCFactory` for cross-handler dispatch.
  [[nodiscard]] virtual std::string_view ocp_type() const noexcept = 0;

  /// @return current horizon length (may differ from `Init` after an
  ///         in-type topology rebuild).
  [[nodiscard]] virtual int horizon_length() const noexcept = 0;

  /// @return model-side dim accessors, valid after `Init`.
  [[nodiscard]] virtual int nq() const noexcept = 0;
  [[nodiscard]] virtual int nv() const noexcept = 0;
  [[nodiscard]] virtual int nu() const noexcept = 0;
  [[nodiscard]] virtual int n_contact_vars() const noexcept = 0;

  /// @brief Seed the solver with the given state trajectory for the next
  ///        Solve call. Used by `MPCFactory` after a cross-mode swap to
  ///        transfer warm-start data from the outgoing handler.
  ///
  /// The caller supplies trajectories of length `horizon_length()+1` for
  /// xs and `horizon_length()` for us; sizes outside that range are
  /// silently truncated / zero-padded (best-effort cross-topology seed).
  /// No-op if not Initialised.
  virtual void SeedWarmStart(const MPCSolution& prev_solution) noexcept = 0;
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_HANDLER_MPC_HANDLER_BASE_HPP_
