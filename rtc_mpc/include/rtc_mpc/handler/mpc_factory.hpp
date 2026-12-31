#ifndef RTC_MPC_HANDLER_MPC_FACTORY_HPP_
#define RTC_MPC_HANDLER_MPC_FACTORY_HPP_

/// @file mpc_factory.hpp
/// @brief YAML-driven factory that dispatches on `ocp_type` to build a
///        concrete `MPCHandlerBase` subclass.
///
/// Expected YAML schema (loaded once at construction-time):
///
/// ```yaml
/// mpc:
///   ocp_type: "contact_light"   # or "contact_rich", "kinodynamic"
///   solver:
///     prim_tol: 1.0e-3
///     dual_tol: 1.0e-2
///     mu_init: 1.0e-2
///     max_iters: 30             # Newton iterations a solve
///     max_al_iters: 20          # AL outer iterations a solve
///     refine_iters: 0           # >= 0; 0 = off — more iterations for a solve over
///     publish_prim_tol rollout_type: "linear"    # or "nonlinear" linear_solver: "serial"   #
///     "parallel" is refused at Init num_threads: 1            # > 1 needs num_threads - 1 worker
///     slots (Create's arg) force_initial_condition: true   # false is refused at Init verbose:
///     false publish_deadline_ms: 0.0  # >= 0; 0 = off — the MPC thread's publish rules
///     publish_prim_tol: 0.0     # >= 0; 0 = off   (MPCSolverConfig)
///     refine_prim_tol: 0.0      # >= 0; 0 = refine_iters triggers on publish_prim_tol
///     require_fresh_state: false  # solve each state snapshot once
///     enforce_deadline_on_trigger: false  # withhold a late solve in the lock-step too
///     reset_line_search: false    # clear the line search before each solve
///     step_acceptance: "linesearch"  # or "filter" (MPCStepAcceptance)
///   limits:
///     friction_mu: 0.7          # only read by contact_rich; refused for
///                               # "kinodynamic" (its own constraints.friction.mu)
///     u_min: []                 # optional; size nu or empty
///     u_max: []                 # optional; size nu or empty
///   kinodynamic: { ... }        # required by (and only read for) "kinodynamic":
///                               # rtc_mpc/ocp/kinodynamic_ocp_config.hpp
/// ```
///
/// Unknown `ocp_type` strings are rejected — never silently fall back. Keys
/// of `solver:` other than those above are ignored; a value of the wrong
/// kind, or a rollout / LQ backend name outside the two above, fails the
/// parse (`kInvalidSolverConfig`). The value ranges are the handler's `Init`
/// checks (`MPCInitError::kInvalidSolverConfig`).
/// Robot identity is not part of this YAML; the caller supplies the
/// already-constructed `RobotModelHandler` + `PhaseContext`.

#include "rtc_mpc/handler/mpc_handler_base.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"

#include <yaml-cpp/yaml.h>

#include <memory>

namespace rtc::mpc {

/// @brief Failure modes for @ref MPCFactory::Create.
enum class MPCFactoryError {
  kNoError = 0,
  kMissingOcpTypeKey,    ///< YAML has no `mpc.ocp_type` entry
  kUnknownOcpType,       ///< `ocp_type` string not in the dispatch table
  kInvalidSolverConfig,  ///< nested `solver:` subtree failed validation
  kInvalidLimits,        ///< u_min / u_max size mismatch vs. model, or a
                         ///< `friction_mu` for the kinodynamic OCP
  kHandlerInitFailed,    ///< concrete handler's `Init` rejected (embedded
                         ///< MPCInitError available via the `last_*` probes)
  kInvalidOcpConfig,     ///< the OCP's own section (`mpc.kinodynamic:`) failed to load
};

/// @brief Holder for the out-of-band error context the factory cannot fit
///        in the primary enum. Written by `Create` on failure paths.
struct MPCFactoryStatus {
  MPCFactoryError error{MPCFactoryError::kNoError};
  MPCInitError init_error{MPCInitError::kNoError};  ///< set on kHandlerInitFailed
  /// Set on kInvalidOcpConfig.
  KinodynamicOCPConfigError ocp_config_error{KinodynamicOCPConfigError::kNoError};
  /// The YAML's `solver.num_threads` once the solver block parsed (1 before).
  /// Lets a caller tell a refused parallel configuration — which must not fall
  /// back to anything that runs — from an ordinary failure.
  int requested_threads{1};
};

/// @brief Static factory — no state, no instance.
class MPCFactory {
 public:
  MPCFactory() = delete;
  ~MPCFactory() = delete;

  /// @brief Read the `solver:` subtree onto @p out (keys it lacks keep
  ///        their value in @p out; an undefined node leaves all of them).
  /// @return false, leaving @p out unchanged, for a node that is not a map,
  ///         a value of the wrong kind or an unknown rollout / LQ backend
  ///         name. Value ranges are not checked here.
  [[nodiscard]] static bool LoadSolverConfig(const YAML::Node& solver_node,
                                             MPCSolverConfig& out) noexcept;

  /// @brief Parse YAML, construct the matching `MPCHandlerBase` subclass,
  ///        and run its `Init` against the supplied model + initial
  ///        phase context. On failure, `handler_out` stays null and the
  ///        returned status reflects the failure class.
  ///
  /// @param cfg           YAML root node (the `mpc:` key and everything
  ///                      below); accepts either a root with a nested
  ///                      `mpc:` map or the nested map directly.
  /// @param model         already-initialised `RobotModelHandler`
  /// @param initial_ctx   first phase context; its `ocp_type` MUST match
  ///                      the YAML's `ocp_type` (guard against config
  ///                      drift between phase manager and solver).
  /// @param handler_out   out-param: the created handler on success.
  /// @param worker_capacity  OpenMP worker slots the launch profile reserves
  ///                      (`rtc::SelectMpcWorkerSlots(profile).count`), written
  ///                      into `MPCSolverConfig::worker_capacity`. 0 admits a
  ///                      one-thread solver only; the YAML never carries it.
  /// @return              structured status; `kNoError` on success.
  [[nodiscard]] static MPCFactoryStatus Create(const YAML::Node& cfg,
                                               const RobotModelHandler& model,
                                               const PhaseContext& initial_ctx,
                                               std::unique_ptr<MPCHandlerBase>& handler_out,
                                               int worker_capacity = 0) noexcept;
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_HANDLER_MPC_FACTORY_HPP_
