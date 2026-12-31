#ifndef RTC_MPC_THREAD_HANDLER_MPC_THREAD_HPP_
#define RTC_MPC_THREAD_HANDLER_MPC_THREAD_HPP_

/// @file handler_mpc_thread.hpp
/// @brief Concrete `MPCThread` subclass that wires a `PhaseManagerBase` FSM
///        into an `MPCHandlerBase` solver.
///
/// Role in the pipeline (Phase 6 contract; `git log --grep='rtc_mpc Phase 6'`):
///
///   RT thread                      MPC thread (this class)
///   ──────────                     ──────────────────────────
///   WriteState ──► SeqLock ──►     ReadState
///                                    │
///                                    ▼
///                                  phase_manager_->Update(state,q,v,sensor,tcp,t)
///                                    │      (t: the snapshot's stamp, consumer clock)
///                                    ▼ ctx
///                                  handler_->Solve(ctx, state, out) (noexcept)
///                                    │
///                                    ▼ publish rules (deadline, residual)
///   ComputeReference ◄──TripleBuffer─ PublishSolution(out)
///
/// Publish rules — read each tick from the handler's `solver_config()`
/// (`MPCSolverConfig`, both off at 0): a solve that returned after
/// `publish_deadline_ms` since this class's `Solve` entry (after the state
/// read, before FK and the phase manager) is not published
/// (@ref DeadlineMissCount) — on an external trigger whose consumer waits
/// for the solve (`MpcThreadLaunchConfig::consumer_waits`), it is published
/// and counted instead
/// (@ref UnenforcedDeadlineCount) unless `enforce_deadline_on_trigger` is
/// set; a budget-exhausted solve whose consumed
/// segment's residual exceeds `publish_prim_tol` is not either
/// (@ref WithheldCount), nor a solve that started cold and did not converge
/// (@ref ColdWithheldCount). None is a failed solve, and none touches the
/// handler: its iterates warm-start the next tick. Every solve runs on the
/// handler's one budget — the first after a build, a rebuild or a rejection
/// is cold-seeded, not differently budgeted or exempted. With `refine_iters`
/// a warm solve the residual rule would withhold is first continued on that
/// second budget (@ref RefinedCount), and the rules judge the continued one.
///
/// Phase time — the `t` handed to the phase manager is the snapshot's
/// `timestamp_ns` (the consumer's clock) since the first snapshot, in
/// seconds, so the node grid, the gait and `horizon_offset` all run on the
/// clock the consumer samples the plan with (a simulator slower or faster
/// than wall time included). A snapshot of a new `state_epoch`, or a stamp
/// earlier than the last tick's, re-anchors it where the last tick left it, so
/// the phase time never goes back. The publish deadline stays on the steady
/// clock.
///
/// Repeated observations — with `MPCSolverConfig::require_fresh_state` of
/// the handler given to @ref Configure (a handler swapped in later does not
/// change it), a
/// tick whose snapshot `sequence` is the last attempted one returns before
/// FK and the solve (@ref RepeatedObservationSkips; not a solve, not
/// failed). A polling loop (`MpcThreadLaunchConfig::poll_frequency_hz`)
/// filters a repeated state before `Solve` is called at all, so the rule
/// never fires there and that count stays 0.
///
/// Ownership — `HandlerMPCThread` takes unique-ownership of both the handler
/// and the phase manager via `Configure`. The `RobotModelHandler` reference
/// is non-owning and must outlive this thread. `Solve` runs on this thread —
/// Aligator's shift-warm-start path included — and, for a handler with
/// `num_threads` > 1, on the pool the base thread pinned at loop entry
/// (`MPCThread`); the handler's count must equal the launch config's.
///
/// Cross-mode swap (stretch scope, §Phase 6 Step 6) — on phase transition
/// where `ctx.ocp_type` differs from the current handler's dispatch key,
/// `Solve` calls `MPCFactory::Create` with the matching pre-built YAML node
/// and re-seeds the new handler via `SeedWarmStart(prev_out_)`. The factory
/// call is wrapped in `try/catch (...)` so this method stays `noexcept`;
/// allocations during the swap are accepted as a one-tick cost (phase-
/// transition ticks are infrequent). This is a KNOWN RT-1/RT-2 deviation on
/// an RT thread, not an exemption — production (DemoWbc) passes both factory
/// YAMLs, so it runs on real phase changes (invariants.md §RT Path). In baseline mode
/// (`factory_cfg_light_` / `factory_cfg_rich_` both null), mismatches return `kRebuildRequired`
/// without swapping and increment `failed_solves_`.
///
/// RT-safety on the steady-state path —
/// - `Solve` is `noexcept`; the cross-mode branch is the only try-wrapped
///   section and it is skipped on unchanged-`ocp_type` ticks.
/// - No `new`/`push_back`/`throw`; `pdata_`, `q_scratch_`, `v_scratch_`,
///   `sensor_scratch_`, and `prev_out_` are pre-allocated in `Configure`.
/// - No logging or stderr I/O: the MPC thread is an RT context
///   (architecture.md §Execution Contexts). Failures only bump the atomics
///   below; a non-RT reader (the owning controller's aux timer) reports them.
///
/// Observability — `Last*` / `Total*` / `Failed*` / `NullHandlerHit` atomics
/// expose solve-loop counters to tests and diagnostics. All reads/writes use `relaxed` memory
/// ordering since the counters are not used for synchronisation.

#include "rtc_mpc/comm/triple_buffer.hpp"
#include "rtc_mpc/handler/mpc_handler_base.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/phase/phase_manager_base.hpp"
#include "rtc_mpc/thread/mpc_thread.hpp"
#include "rtc_mpc/thread/solve_record.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <pinocchio/multibody.hpp>
#pragma GCC diagnostic pop

#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

namespace rtc::mpc {

/// @brief Concrete `MPCThread` that drives a `PhaseManagerBase` +
///        `MPCHandlerBase` pair at the target frequency.
class HandlerMPCThread final : public MPCThread {
 public:
  HandlerMPCThread() = default;

  // Joins here, not only in ~MPCThread: the loop calls this class's Solve /
  // OnTickEnd, which must not run once its members are gone.
  ~HandlerMPCThread() override { StopAndJoin(); }

  HandlerMPCThread(const HandlerMPCThread&) = delete;
  HandlerMPCThread& operator=(const HandlerMPCThread&) = delete;
  HandlerMPCThread(HandlerMPCThread&&) = delete;
  HandlerMPCThread& operator=(HandlerMPCThread&&) = delete;

  /// @brief Install all runtime dependencies. Called once, off-RT, before
  ///        @ref MPCThread::Start. Takes ownership of @p handler and
  ///        @p phase_manager.
  ///
  /// @param model_handler       must outlive this thread; provides `nq` /
  ///                            `nv` / `ee_frame_id` for FK scratch sizing.
  /// @param handler             concrete MPC handler (`ContactLightMPC`
  ///                            or `ContactRichMPC`). Must be Init()'d
  ///                            already; this class does not re-Init.
  /// @param phase_manager       concrete FSM producing `PhaseContext` per
  ///                            tick. The mock or production FSM.
  /// @param factory_cfg_light   YAML node used if a cross-mode swap TO
  ///                            `"contact_light"` is requested. Pass
  ///                            `YAML::Node{}` to disable the swap branch.
  /// @param factory_cfg_rich    Likewise for `"contact_rich"`.
  ///
  /// @note Both factory YAMLs may be Null (default) — that disables cross-
  ///       mode swap and returns `kRebuildRequired` on mismatch ticks.
  void Configure(const RobotModelHandler& model_handler, std::unique_ptr<MPCHandlerBase> handler,
                 std::unique_ptr<PhaseManagerBase> phase_manager,
                 YAML::Node factory_cfg_light = YAML::Node{},
                 YAML::Node factory_cfg_rich = YAML::Node{}) noexcept;

  /// @brief The consumer's buffer for one SolveRecord per solve attempt
  ///        (solve_record.hpp says which attempts and what each holds).
  ///        Off-RT, before @ref MPCThread::Start; null (the default) writes
  ///        none. The consumer stores a `SolveRecord{}` into it first, so it
  ///        never reads another run's last record.
  void SetSolveRecordSink(TripleBuffer<SolveRecord>* sink) noexcept { record_sink_ = sink; }

  // ── Observability (lock-free atomics; safe from any thread) ─────────────

  /// @return the most recent `MPCSolveError` cast to int (0 on clean path).
  [[nodiscard]] int LastSolveErrorCode() const noexcept {
    return last_err_.load(std::memory_order_relaxed);
  }

  /// @return the phase id returned by the most recent `PhaseManager::Update`.
  [[nodiscard]] int LastPhaseId() const noexcept {
    return last_phase_id_.load(std::memory_order_relaxed);
  }

  /// @return solves attempted since @ref MPCThread::Start.
  [[nodiscard]] std::uint64_t TotalSolves() const noexcept {
    return total_solves_.load(std::memory_order_relaxed);
  }

  /// @return solves that returned non-`kNoError`.
  [[nodiscard]] std::uint64_t FailedSolves() const noexcept {
    return failed_solves_.load(std::memory_order_relaxed);
  }

  /// @return solves not published because the tick ran past the handler's
  ///        `publish_deadline_ms` (counted from this thread's `Solve` entry)
  ///        — not failed solves: the iterates stay the next tick's warm start.
  [[nodiscard]] std::uint64_t DeadlineMissCount() const noexcept {
    return deadline_misses_.load(std::memory_order_relaxed);
  }

  /// @return solves past `publish_deadline_ms` that were published anyway
  ///         because the loop runs on an external trigger whose consumer
  ///         waits for the solve (the deadline is counted, not enforced —
  ///         0 with `enforce_deadline_on_trigger`, which withholds them).
  [[nodiscard]] std::uint64_t UnenforcedDeadlineCount() const noexcept {
    return unenforced_deadlines_.load(std::memory_order_relaxed);
  }

  /// @return budget-exhausted solves not published because the primal
  ///        residual of the segment the consumer reads exceeded the handler's
  ///        `publish_prim_tol` (@ref ConsumedPrimInf) — not failed solves
  ///        either.
  [[nodiscard]] std::uint64_t WithheldCount() const noexcept {
    return withheld_.load(std::memory_order_relaxed);
  }

  /// @return solves continued on `refine_iters` (`MPCHandlerBase::Refine`):
  ///         warm, budget-exhausted, their consumed segment's residual over
  ///         `publish_prim_tol`. Each is still one solve in the other counts.
  [[nodiscard]] std::uint64_t RefinedCount() const noexcept {
    return refined_.load(std::memory_order_relaxed);
  }

  /// @return solves started from a cold seed (`MPCSolution::cold_start`: the
  ///         first after a build, a rebuild, a rejection or a node-grid jump)
  ///         that were not published because they had not converged — a plan
  ///         without a warm start is consumed only once it meets the
  ///         tolerance; the next solve warm-starts from its iterates. Not in
  ///         @ref WithheldCount, not failed.
  [[nodiscard]] std::uint64_t ColdWithheldCount() const noexcept {
    return cold_withheld_.load(std::memory_order_relaxed);
  }

  /// @return the largest `node_prim_inf` over the nodes a consumer samples
  ///         from @p sol: from `⌊offset / dt_node⌋` (the node at or before the
  ///         delivery, @p offset_ns after the observation; 0 without a delay)
  ///         to `⌈(offset + period) / dt_node⌉ + 1` (one past the node the
  ///         period after it ends on; a time within 1e-9 of a whole number of
  ///         nodes counts as that number), clamped to its horizon. +inf for a
  ///         solution without a valid horizon or node spacing.
  [[nodiscard]] static double ConsumedPrimInf(const MPCSolution& sol, std::uint64_t period_ns,
                                              std::uint64_t offset_ns = 0) noexcept;

  /// @brief The delivery delay the consumer runs with (the manager's
  ///        `SetDeliveryDelayNs`): the publish rule reads the nodes from the
  ///        delivery on, not from the observation. Off-RT, before
  ///        @ref MPCThread::Start.
  void SetConsumedWindowOffsetNs(std::uint64_t offset_ns) noexcept {
    consumed_offset_ns_ = offset_ns;
  }

  [[nodiscard]] std::uint64_t ConsumedWindowOffsetNs() const noexcept {
    return consumed_offset_ns_;
  }

  /// @return ticks skipped because their snapshot was already attempted
  ///         (`require_fresh_state`).
  [[nodiscard]] std::uint64_t RepeatedObservationSkips() const noexcept {
    return repeated_skips_.load(std::memory_order_relaxed);
  }

  /// @return true once the null-handler guard has rejected a solve.
  [[nodiscard]] bool NullHandlerHit() const noexcept {
    return null_handler_hit_.load(std::memory_order_relaxed);
  }

 protected:
  bool Solve(const MPCStateSnapshot& state, MPCSolution& out) override;

  // Writes the record Solve left for this tick (with the plan id when it
  // published) into the sink.
  void OnTickEnd(bool published, std::uint64_t plan_id) noexcept override;

  // The handler's MPCSolverConfig::num_threads against the launch config's
  // solver_threads: the pool is built for the latter, the solver runs the former.
  [[nodiscard]] bool SolverThreadsMatch() const noexcept override;

 private:
  /// @brief Execute the cross-mode handler swap. Non-noexcept internally;
  ///        the caller wraps in try/catch. On success, returns true and
  ///        `handler_` points at the new instance (seeded via SeedWarmStart).
  bool TryCrossModeSwap(const PhaseContext& ctx);

  // Owned dependencies.
  std::unique_ptr<MPCHandlerBase> handler_{};
  std::unique_ptr<PhaseManagerBase> phase_manager_{};
  std::unique_ptr<pinocchio::Data> pdata_{};

  // Non-owning; must outlive this thread.
  const RobotModelHandler* model_{nullptr};

  // Pre-built YAML nodes for cross-mode swap; Null → swap disabled.
  YAML::Node factory_cfg_light_{};
  YAML::Node factory_cfg_rich_{};

  // Scratch buffers (sized in Configure, reused each tick).
  Eigen::VectorXd q_scratch_{};
  Eigen::VectorXd v_scratch_{};
  Eigen::VectorXd sensor_scratch_{};  // zero-length in Phase 6

  // Last-published solution, used to seed the next handler on cross-mode swap.
  // MPCSolution is trivially copyable, so `=` is an alloc-free memcpy.
  MPCSolution prev_out_{};
  bool has_prev_out_{false};

  // Phase time on the snapshot clock (loop thread only).
  bool have_time_anchor_{false};
  std::uint64_t anchor_stamp_ns_{0};
  std::uint64_t last_stamp_ns_{0};
  std::uint32_t anchor_state_epoch_{0};
  double time_base_s_{0.0};
  double last_phase_t_{0.0};

  // The consumed window's start (loop thread reads; set before Start).
  std::uint64_t consumed_offset_ns_{0};

  // Repeated-observation rule (loop thread only; the switch set at Configure).
  bool require_fresh_state_{false};
  std::uint64_t last_attempted_sequence_{0};  // 0: none (sequences start at 1)

  // The verdict of this tick's attempt, for OnTickEnd (loop thread only).
  // `out` is null for a failed attempt: it has no iterates to summarise.
  void StashRecord(SolveOutcome outcome, int err, const MPCSolution* out,
                   const MPCStateSnapshot& state,
                   std::chrono::steady_clock::time_point entry) noexcept;
  TripleBuffer<SolveRecord>* record_sink_{nullptr};
  SolveRecord pending_record_{};
  bool record_pending_{false};
  std::uint64_t record_seq_{0};
  std::array<std::uint64_t, kSolveOutcomeCount> record_counts_{};

  // Observability counters (all `relaxed`).
  std::atomic<int> last_err_{0};
  std::atomic<int> last_phase_id_{-1};
  std::atomic<std::uint64_t> total_solves_{0};
  std::atomic<std::uint64_t> failed_solves_{0};
  std::atomic<std::uint64_t> deadline_misses_{0};
  std::atomic<std::uint64_t> unenforced_deadlines_{0};
  std::atomic<std::uint64_t> withheld_{0};
  std::atomic<std::uint64_t> refined_{0};
  std::atomic<std::uint64_t> cold_withheld_{0};
  std::atomic<std::uint64_t> repeated_skips_{0};
  std::atomic<bool> null_handler_hit_{false};
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_THREAD_HANDLER_MPC_THREAD_HPP_
