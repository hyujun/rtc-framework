#ifndef RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_
#define RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_

/// @file locomotion_phase_manager.hpp
/// @brief The phase manager of the kinodynamic OCP: each MPC tick it advances
///        the gait scheduler, builds the per-node horizon reference from the
///        measured state and the latest filtered command, and hands it to the
///        OCP through `PhaseContext::horizon`.
///
/// ## Per tick — `Update(state, q, v, sensor, tcp, t)`
///
///  1. the command: the latest @ref SetCommand (before the first, a
///     `FilteredCommand{}` — not valid, base height 0);
///  2. the node grid: anchored at the first tick's `t` (until the next
///     `Load`), node spacing `dt`; the tick runs at `t_q = Time(m)`, `m` the
///     grid cell holding `t` (@ref NodeIndexAt), or the next node when `t`
///     is within 0.5 ns before it — `t` and the node times are rounded
///     apart, and a tick time of whole nanoseconds that close to a node is
///     on it — so the horizon moves in whole nodes whatever the MPC period;
///  3. the gait clock's hold: the snapshot's `schedule_delay_s` since
///     counting began, in whole nodes (rounded down: an event moved by it
///     never lands after the time the hold was counted to, so a contact the
///     RT side already holds is not opened again); what it gained since the
///     last `Update` goes to `GaitScheduler::ShiftClock`. Counting begins at
///     the first `Update` after `Load` or a `RequestReset`, and goes on from
///     where the hold is when it went down (the RT side's count started anew).
///     An `Update` that sees the hold as the last one did (no wait since)
///     drops its part short of a node: carried on, a later wait would move
///     its touch-down past the time it waited. The RT side holds that part
///     itself (its support hold). A hold not finite is skipped;
///  3b. the support extension: the snapshot's `support_extension_s` in whole
///     nodes, rounded up, goes to `GaitScheduler::StretchSupport` at `t_q` —
///     the full support after the touch-down under way, or the next one, is
///     that much longer, its touch-down unmoved. 0 or not finite: none;
///  3c. step timing (`step_timing.enabled`): for the contact that lifts next,
///     the divergent component of motion — the centre of mass plus its
///     velocity over `ω = sqrt(g / h)`, `h` the centre of mass over that
///     contact's frame along gravity — past the frame's origin on its outward
///     side (its lateral axis, away from the other contact as they stand at
///     `q_default`), carried `arrival_delay` ahead (`· exp(ω · arrival_delay)`).
///     Over `dcm_outward_threshold` while that contact is the only one down,
///     its next swing loses `cut_nodes` (`GaitScheduler::ShortenNextSwing`,
///     `lead_nodes` before the lift-off at the latest, `min_swing_nodes`
///     left): it comes down that much earlier. Where the touch-down goes is
///     the OCP's;
///  3d. the stand step (`stand_step.enabled`), while the running gait has one
///     mode and no switch is pending: the divergent component of motion — the
///     centre of mass plus its velocity over `ω = sqrt(g / h)`, the velocity
///     term carried `arrival_delay` ahead (`· exp(ω · arrival_delay)`), `h`
///     the centre of mass over the mean of the two contact frames' origins
///     along gravity — ahead of that mean origin on the forward axis (the
///     mean of the two frames' x axes, level across gravity). Past
///     `support_front`, or behind `−support_back`, it is outside. Outside,
///     with the snapshot's `step_inhibit` false, fewer than `max_steps`
///     requested in this excursion and `cooldown_nodes` gone since the last
///     one's touch-down, one contact steps (`GaitScheduler::RequestStep`): it
///     lifts `lead_nodes` after `t_q` and comes down `swing_nodes` later. The
///     contact that steps is the one whose frame origin is farther sideways
///     from the DCM (the first on a tie). The excursion is over — the count
///     starts anew — once the DCM is inside by `rearm_margin`, or the gait is
///     no longer standing; a `RequestReset` also ends the cooldown. Where the
///     touch-down goes is the builder's foothold. `step_inhibit` keeps a new
///     step out and lets one under way run on; a snapshot with another
///     `stand_epoch` than the last ends the step (`GaitScheduler::DropStep`),
///     the excursion and the cooldown — after an RT-side restart no step of
///     the stand before is left, whichever solve took the reset's flag;
///  4. `GaitScheduler::Advance(t_q, command, measured)`, `measured` the
///     snapshot's base velocity on the yaw-aligned axes (`v_x`, `v_y`) and its
///     world yaw rate (`omega_z`);
///  5. `StageReferenceBuilder::Build(scheduler, state, command, grid, m)` —
///     node `k` at `Time(m + k)`;
///  6. the context: `ocp_type` `"kinodynamic"`, `cost_config.horizon_length` /
///     `dt` the configured ones, `horizon` the builder's active slot,
///     `phase_changed` false (a contact mode change is not a topology change
///     for this OCP), `phase_id` the running gait's index, `phase_name` empty
///     (no per-tick string), `on_node_grid` true with `node_index` `m` and
///     `horizon_offset` `t − t_q`, raised to +0 when the snap put it below.
///
/// A failure of step 2 or 4 gives a context with a null `horizon` (the OCP
/// refuses it, so nothing is solved from a stale reference) and is kept in
/// @ref LastUpdateError. So does the overload without a snapshot (the base
/// class one): the builder needs the snapshot's provenance. The owner stores
/// the command filter's output (its rest base height included) with
/// @ref SetCommand before the thread starts, or the builder refuses the zero
/// base height.
///
/// ## YAML (`Load` / `Init`; every key required but `step_timing` and
/// `stand_step`, an unknown key refused)
///
/// ```yaml
/// horizon_nodes: 32   # the OCP's node count (1 … kMaxHorizon)
/// dt: 0.035           # [s] the OCP's node spacing
/// gait: { … }         # LoadGaitTable — contact names given at construction
/// swing: { … }        # LoadSwingConfig
/// reference: { … }    # LoadReferenceConfig — the model's joints after the root
/// step_timing:        # optional (absent: off); present, every key required
///   enabled: false
///   dcm_outward_threshold: 0.02  # [m] finite
///   cut_nodes: 4                 # ≥ 1
///   min_swing_nodes: 8           # ≥ 1, and · dt at least the table's shortest phase
///   lead_nodes: 2                # ≥ 1
///   arrival_delay: 0.07          # [s] ≥ 0: from a solve's node time to its plan in use
/// stand_step:         # optional (absent: off); present, every key required
///   enabled: false
///   support_front: 0.05   # [m] ≥ 0: the region's front edge, from the contacts' mean origin
///   support_back: 0.05    # [m] ≥ 0: its rear edge
///   rearm_margin: 0.02    # [m] > 0, twice it under the region's length
///   arrival_delay: 0.07   # [s] in [0, 1]
///   lead_nodes: 5         # ≥ 1: from the request to the lift-off
///   swing_nodes: 8        # ≥ 1
///   cooldown_nodes: 10    # ≥ 0: after a touch-down
///   max_steps: 1          # 1 … 8: steps per excursion
/// ```
///
/// `step_timing` enabled, `Load` also needs two contacts, every gait event on
/// the node grid and each contact apart from the other along its own lateral
/// axis at `q_default`. `stand_step` enabled, it needs two contacts.
///
/// ## Threads and real time
///
/// `Load` / `Init` are configure time (they allocate) and run before the MPC
/// thread starts. `Update` runs on the MPC thread (an RT path): it allocates,
/// throws and locks nothing. `SetCommand` may be called from one other thread
/// at a time (a seqlock slot: single writer, the reader never blocks it).
/// `Update`'s read of that slot retries while a store is in progress, so
/// the writer must never be scheduled on the MPC thread's core: preempted
/// mid-store by the higher-priority reader, it would stall the tick. Two
/// concurrent writers can tear the slot — wire one caller only (a timer in
/// a mutually exclusive callback group).
/// `RequestGait`, `SetPolicyEnabled`, `RequestReset` and `ForcePhase` may be
/// called from any thread (the scheduler's atomics, applied by the next
/// `Update`); `CurrentPhaseId`, `CurrentPhaseName` and `LastUpdateError` too.

#include "rtc_base/threading/seqlock.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/phase/phase_manager_base.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/gait_scheduler.hpp"
#include "rtc_mpc/reference/stage_reference_builder.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rtc::mpc {

/// @brief Failure modes of @ref LocomotionPhaseManager::Load and of its
///        `Update` (@ref LocomotionPhaseManager::LastUpdateError).
enum class LocomotionPhaseError {
  kNoError = 0,
  // Load
  kNotAMap,              ///< the node is not a map
  kUnknownKey,           ///< a key outside the schema
  kMissingKey,           ///< a schema key without a value
  kInvalidHorizon,       ///< `horizon_nodes` not an integer in `[1, kMaxHorizon]`, or `dt`
                         ///< not finite and positive
  kModelNotInitialised,  ///< the model handler is not initialised
  kContactNameMismatch,  ///< not one contact name per model contact
  kInvalidGait,          ///< `LoadGaitTable` refused `gait:`
  kInvalidSwing,         ///< `LoadSwingConfig` refused `swing:`
  kInvalidTerrain,    ///< retired (no `terrain:` section); kept so later codes keep their numbers
  kInvalidReference,  ///< `LoadReferenceConfig` refused `reference:`
  kSchedulerInitFailed,  ///< `GaitScheduler::Init` refused the table or horizon
  kReferenceInitFailed,  ///< `StageReferenceBuilder::Init` refused
  // Update
  kNotInitialised,        ///< Update before a successful Load
  kNoSnapshot,            ///< the overload without a snapshot was called
  kAdvanceFailed,         ///< `GaitScheduler::Advance` refused the tick
  kReferenceBuildFailed,  ///< `StageReferenceBuilder::Build` refused the tick
  // Load (later codes keep their numbers)
  kInvalidStepTiming,  ///< `step_timing:` is malformed, or enabled on a setup it cannot run on
  kInvalidStandStep,   ///< `stand_step:` is malformed, or enabled on a setup it cannot run on
};

/// @brief `step_timing:` (file comment, step 3c).
struct StepTimingConfig {
  bool enabled{false};
  double dcm_outward_threshold{0.0};  ///< [m]
  int cut_nodes{0};
  int min_swing_nodes{0};
  int lead_nodes{0};
  double arrival_delay{0.0};  ///< [s]
};

/// @brief `stand_step:` (file comment, step 3d).
struct StandStepConfig {
  bool enabled{false};
  double support_front{0.0};  ///< [m]
  double support_back{0.0};   ///< [m]
  double rearm_margin{0.0};   ///< [m]
  double arrival_delay{0.0};  ///< [s]
  int lead_nodes{0};
  int swing_nodes{0};
  int cooldown_nodes{0};
  int max_steps{0};
};

/// @brief The gait phase manager (file comment).
class LocomotionPhaseManager final : public PhaseManagerBase {
 public:
  /// @param model          initialised before `Load`; must outlive this manager
  /// @param contact_names  the gait table's contact names, one per model
  ///                       contact in the model's contact order (bit k)
  LocomotionPhaseManager(const RobotModelHandler& model, std::vector<std::string> contact_names);

  /// @brief Load the YAML (file comment) and set the scheduler and the builder
  ///        up. Allocates. On failure the manager is uninitialised.
  ///        Configure time only: a Load restarts the node grid (anchored
  ///        again at the next Update), so re-loading while a handler keeps
  ///        iterates solved on the old grid is not supported — rebuild or
  ///        reset the handler with it.
  [[nodiscard]] LocomotionPhaseError Load(const YAML::Node& cfg) noexcept;

  /// @brief `Load`, throwing `std::runtime_error` on any error (this entry
  ///        returns void).
  void Init(const YAML::Node& cfg) override;

  /// @brief The tick with the snapshot (file comment). Does not allocate.
  PhaseContext Update(const MPCStateSnapshot& state, const Eigen::VectorXd& q,
                      const Eigen::VectorXd& v, const Eigen::VectorXd& sensor,
                      const pinocchio::SE3& tcp, double t) override;

  /// @brief Without a snapshot there is no reference: the context's horizon
  ///        is null and the error `kNoSnapshot`.
  PhaseContext Update(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                      const Eigen::VectorXd& sensor, const pinocchio::SE3& tcp, double t) override;

  /// @brief Ignored: the command arrives through @ref SetCommand.
  void SetTaskTarget(const YAML::Node& target) override;

  /// @return the running gait's index (as of the last `Update`).
  [[nodiscard]] int CurrentPhaseId() const override;

  /// @return the running gait's name (allocates — not for the MPC thread).
  [[nodiscard]] std::string CurrentPhaseName() const override;

  /// @brief `RequestGait(phase_id)`; a negative id is dropped.
  void ForcePhase(int phase_id) override;

  /// @brief The builder's trace of the last `Update` (no value when that tick
  ///        built no reference). Owner thread only.
  [[nodiscard]] bool LastReferenceTrace(ReferenceTrace& out) const noexcept override {
    out = builder_.trace();
    out.step_dcm_outward = step_dcm_;
    out.step_cut_nodes = step_cut_;
    out.step_cut_total = static_cast<int>(step_cut_total_);
    out.stand_step_dcm = stand_dcm_;
    out.stand_step = stand_code_;
    out.stand_step_outside_nodes =
        stand_outside_ ? static_cast<int>(node_index_ - stand_outside_node_) : -1;
    out.stand_step_total = static_cast<int>(stand_total_);
    return true;
  }

  // ── Any thread ──────────────────────────────────────────────────────────────

  /// @brief Store the command the next `Update` reads. One writer thread at a
  ///        time. Does not allocate.
  void SetCommand(const FilteredCommand& cmd) noexcept { command_slot_.Store(cmd); }

  /// @brief Forwarded to `GaitScheduler::RequestGait` (policy off, latched).
  void RequestGait(std::uint32_t index) noexcept { scheduler_.RequestGait(index); }

  void SetPolicyEnabled(bool enabled) noexcept { scheduler_.SetPolicyEnabled(enabled); }

  /// @brief Forwarded to `GaitScheduler::RequestReset`; the `Update` that
  ///        applies it also drops the builder's kept lift-off heights
  ///        (`StageReferenceBuilder::ForgetLevels`). The flag is set before the
  ///        scheduler's and read after its `Advance`, so it is never late.
  void RequestReset() noexcept {
    forget_levels_.store(true, std::memory_order_release);
    rebase_hold_.store(true, std::memory_order_release);
    stand_reset_.store(true, std::memory_order_release);
    scheduler_.RequestReset();
  }

  /// @return the outcome of the last `Update` (`kNotInitialised` before one).
  [[nodiscard]] LocomotionPhaseError LastUpdateError() const noexcept {
    return static_cast<LocomotionPhaseError>(last_update_error_.load(std::memory_order_relaxed));
  }

  // ── Owner thread (the MPC thread, or configure time) ───────────────────────

  [[nodiscard]] bool Initialised() const noexcept { return initialised_; }

  [[nodiscard]] const GaitScheduler& scheduler() const noexcept { return scheduler_; }

  [[nodiscard]] const StageReferenceBuilder& builder() const noexcept { return builder_; }

  /// @return the command the last `Update` read.
  [[nodiscard]] const FilteredCommand& command() const noexcept { return command_; }

  /// @return the measured velocity the last `Update` gave the scheduler.
  [[nodiscard]] const PlanarVelocity& measured() const noexcept { return measured_; }

  [[nodiscard]] int horizon_nodes() const noexcept { return horizon_nodes_; }

  [[nodiscard]] double dt() const noexcept { return dt_; }

  /// @return whether the loaded gait puts every contact event on a node
  ///        (@ref EventsOnNodeGrid with the loaded `dt`); false before `Load`.
  ///        When false the plan's contact mode reaches a touch-down up to one
  ///        `dt` late — a configuration to report, not an error.
  [[nodiscard]] bool events_on_node_grid() const noexcept {
    return initialised_ && EventsOnNodeGrid(scheduler_.table(), dt_);
  }

  /// @return the node grid (its anchor valid once an `Update` ran after `Load`).
  [[nodiscard]] const NodeGrid& grid() const noexcept { return grid_; }

  /// @return the grid index of the last successful `Update`'s node 0.
  [[nodiscard]] std::int64_t node_index() const noexcept { return node_index_; }

  /// @return the whole nodes the gait clock has been held by (step 3) since
  ///        the hold was last counted anew.
  [[nodiscard]] std::int64_t held_nodes() const noexcept { return hold_applied_nodes_; }

  /// @return the whole nodes full supports were stretched by (step 3b), since
  ///        `Load`.
  [[nodiscard]] std::int64_t stretched_nodes() const noexcept { return stretched_nodes_; }

  [[nodiscard]] const StepTimingConfig& step_timing() const noexcept { return step_; }

  /// @return the whole nodes taken off swings (step 3c), since `Load`.
  [[nodiscard]] std::int64_t cut_nodes() const noexcept { return step_cut_total_; }

  [[nodiscard]] const StandStepConfig& stand_step() const noexcept { return stand_; }

  /// @return the steps requested (step 3d), since `Load`.
  [[nodiscard]] std::int64_t stand_steps() const noexcept { return stand_total_; }

  /// @return the snapshot's base velocity as the scheduler reads it: the
  ///        LOCAL linear velocity rotated to the yaw-aligned axes, and the
  ///        world z of the angular velocity. Zero for a snapshot whose base
  ///        quaternion is the zero vector.
  [[nodiscard]] static PlanarVelocity MeasuredPlanarVelocity(
      const MPCStateSnapshot& state) noexcept;

 private:
  [[nodiscard]] PhaseContext Context(const HorizonReference* horizon) const;
  [[nodiscard]] PhaseContext GridContext(const HorizonReference* horizon, std::int64_t index,
                                         double offset) const;

  void SetLastError(LocomotionPhaseError e) noexcept {
    last_update_error_.store(static_cast<int>(e), std::memory_order_relaxed);
  }

  /// Step 3c at `t_q`; sets `step_dcm_` and `step_cut_`.
  void AdjustStepTiming(const MPCStateSnapshot& state, double t_q) noexcept;

  /// Step 3d at `t_q` (grid index `m`); sets `stand_dcm_` and `stand_code_`.
  void AdjustStandStep(const MPCStateSnapshot& state, double t_q, std::int64_t m) noexcept;

  const RobotModelHandler* model_;
  std::vector<std::string> contact_names_;
  std::vector<std::string> gait_names_{};

  GaitScheduler scheduler_{};
  StageReferenceBuilder builder_{};
  rtc::SeqLock<FilteredCommand> command_slot_{};
  FilteredCommand command_{};
  PlanarVelocity measured_{};

  int horizon_nodes_{0};
  double dt_{0.0};
  NodeGrid grid_{};
  std::int64_t node_index_{0};
  bool anchored_{false};  ///< the grid's anchor is set (first Update after Load)
  bool initialised_{false};
  // The gait clock's hold (file comment, step 3).
  double hold_base_s_{0.0};             ///< [s] the snapshot's hold where counting began
  double hold_last_s_{0.0};             ///< [s] the snapshot's hold at the last Update
  std::int64_t hold_applied_nodes_{0};  ///< given to the scheduler since then
  std::int64_t stretched_nodes_{0};     ///< step 3b, since Load
  bool hold_known_{false};              ///< counting has begun (first Update after Load)
  // Step timing (file comment, step 3c).
  StepTimingConfig step_{};
  std::unique_ptr<pinocchio::Data> step_data_{};     ///< made in Load when 3c or 3d is enabled
  std::array<double, kMaxContacts> step_outward_{};  ///< ±1: each contact's outward side
  double step_dcm_{ReferenceTrace::kNoValue};        ///< the last Update's (ReferenceTrace)
  int step_cut_{-1};                                 ///< the last Update's (ReferenceTrace)
  std::int64_t step_cut_total_{0};                   ///< since Load

  // The stand step (file comment, step 3d).
  StandStepConfig stand_{};
  double stand_dcm_{ReferenceTrace::kNoValue};  ///< the last Update's (ReferenceTrace)
  int stand_code_{-1};                          ///< the last Update's (ReferenceTrace)
  int stand_steps_{0};                          ///< requested in the excursion under way
  std::int64_t stand_total_{0};                 ///< since Load
  std::int64_t stand_ready_node_{0};            ///< the cooldown ends at this grid index
  std::int64_t stand_outside_node_{0};          ///< where the excursion under way began
  bool stand_outside_{false};                   ///< an excursion is under way
  std::uint32_t stand_epoch_{0};                ///< the last state's

  std::atomic<std::uint32_t> current_gait_{0};
  std::atomic<bool> forget_levels_{false};
  std::atomic<bool> rebase_hold_{false};  ///< RequestReset: count the hold anew
  std::atomic<bool> stand_reset_{false};  ///< RequestReset: the stand step starts anew
  std::atomic<int> last_update_error_{static_cast<int>(LocomotionPhaseError::kNotInitialised)};
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_
