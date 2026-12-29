#ifndef RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_
#define RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_

/// @file locomotion_phase_manager.hpp
/// @brief The phase manager of the kinodynamic OCP: each MPC tick it advances
///        the contact timing, builds the per-node horizon reference from the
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
///  3. the late touch-downs: @ref SupportExtension of the snapshot's contact
///     facts under the rule of @ref SetSupportStretch, in whole nodes, rounded
///     up, goes to `ContactModeManager::StretchSupport` at `t_q` — the full
///     support after the touch-down under way, or the next one, is that much
///     longer, its touch-down unmoved. A touch-down brought forward (step 5)
///     comes late more easily: its wait lengthens the support it starts and no
///     later one;
///  4. `ContactModeManager::Advance(t_q, command, measured)`, `measured` the
///     snapshot's base velocity on the yaw-aligned axes (`v_x`, `v_y`) and its
///     world yaw rate (`omega_z`);
///  5. with the step planner on, its proposal for the swing under way
///     (dcm_step_planner.hpp), from the snapshot, the schedule of step 4 and
///     the CoP of the last plan (@ref ObservePlan). It goes to
///     @ref LastReferenceTrace; with `adjust_timing` off nowhere else (the
///     schedule and the reference are the same with the planner on or off), on
///     it moves the touch-down (below);
///  6. `StageReferenceBuilder::Build(view, state, command, grid, m)` —
///     node `k` at `Time(m + k)`;
///  7. the context: `ocp_type` `"kinodynamic"`, `cost_config.horizon_length` /
///     `dt` the configured ones, `horizon` the builder's active slot,
///     `phase_changed` false (a contact mode change is not a topology change
///     for this OCP), `phase_id` the running gait's index, `phase_name` empty
///     (no per-tick string), `on_node_grid` true with `node_index` `m` and
///     `horizon_offset` `t − t_q`, raised to +0 when the snap put it below.
///
/// **The touch-down moved** (`step_planner.adjust_timing`). A proposed cut goes
/// into the schedule of the same tick (`ContactModeManager::ShiftLanding`) and
/// stands once the RT side follows a plan made with it — the snapshot's
/// `contacts.schedule_revision` is at or past the cut's. Until then no other cut
/// is taken, and it is taken back when the touch-down is `handover_nodes` or
/// less away: no plan of this tick would be followed before it, so the foot
/// lands with the plan that is (its own touch-down), and its reference goes on
/// from that plan's. A cut that stands is not
/// taken back; the swing may be cut again, by the solve that takes one back too.
/// Known
/// limits: a solve that outlasts its period reads facts from before its
/// predecessor's plan was followed, so a cut refused until that late can be taken
/// back as its first plan is taken; and with no solve in the last `handover_nodes`
/// before the touch-down (`handover_nodes` is at least the solves' period, the
/// caller's to check) a cut never followed stays.
///
/// A failure of step 2, 4 or 6 gives a context with a null `horizon` (the OCP
/// refuses it, so nothing is solved from a stale reference) and is kept in
/// @ref LastUpdateError. So does the overload without a snapshot (the base
/// class one): the builder needs the snapshot's provenance. The owner stores
/// the command filter's output (its rest base height included) with
/// @ref SetCommand before the thread starts, or the builder refuses the zero
/// base height.
///
/// ## YAML (`Load` / `Init`; every key but `step_planner` required, an unknown
/// key refused)
///
/// ```yaml
/// horizon_nodes: 32   # the OCP's node count (1 … kMaxHorizon)
/// dt: 0.035           # [s] the OCP's node spacing
/// gait: { … }         # LoadGaitTable — contact names given at construction
/// swing: { … }        # LoadSwingConfig
/// reference: { … }    # LoadReferenceConfig — the model's joints after the root
/// step_planner: { … } # LoadStepPlannerConfig — optional (absent = off); on
///                     # needs a model with two contacts
/// ```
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
/// called from any thread (the contact mode manager's atomics, applied by the next
/// `Update`); `CurrentPhaseId`, `CurrentPhaseName` and `LastUpdateError` too.

#include "rtc_base/threading/seqlock.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/phase/phase_manager_base.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_mode_manager.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/dcm_step_planner.hpp"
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
  kSchedulerInitFailed,  ///< `ContactModeManager::Init` refused the table or horizon
  kReferenceInitFailed,  ///< `StageReferenceBuilder::Init` refused
  // Update
  kNotInitialised,        ///< Update before a successful Load
  kNoSnapshot,            ///< the overload without a snapshot was called
  kAdvanceFailed,         ///< `ContactModeManager::Advance` refused the tick
  kReferenceBuildFailed,  ///< `StageReferenceBuilder::Build` refused the tick
  // Load (appended, so that the codes above keep their numbers)
  kInvalidStepPlanner,  ///< `LoadStepPlannerConfig` refused `step_planner:`, or it is on
                        ///< for other than two contacts, side by side at `q_default`
};

/// @brief The gait phase manager (file comment).
class LocomotionPhaseManager final : public PhaseManagerBase {
 public:
  /// @param model          initialised before `Load`; must outlive this manager
  /// @param contact_names  the gait table's contact names, one per model
  ///                       contact in the model's contact order (bit k)
  LocomotionPhaseManager(const RobotModelHandler& model, std::vector<std::string> contact_names);

  /// @brief Load the YAML (file comment) and set the contact timing and the builder
  ///        up. Allocates. On failure the manager is uninitialised.
  ///        Configure time only: a Load restarts the node grid (anchored
  ///        again at the next Update), so re-loading while a handler keeps
  ///        iterates solved on the old grid is not supported — rebuild or
  ///        reset the handler with it.
  [[nodiscard]] LocomotionPhaseError Load(const YAML::Node& cfg) noexcept;

  /// @brief `Load`, throwing `std::runtime_error` on any error (this entry
  ///        returns void).
  void Init(const YAML::Node& cfg) override;

  /// @return the loaded step planner's settings (all off without the section).
  [[nodiscard]] const StepPlannerConfig& step_planner() const noexcept { return planner_cfg_; }

  /// @brief The rule of step 3 (off until set; a Load keeps it). Configure time.
  void SetSupportStretch(const SupportStretch& rule) noexcept { support_stretch_ = rule; }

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
  ///        built no reference), with the step planner's proposal. Owner
  ///        thread only.
  [[nodiscard]] bool LastReferenceTrace(ReferenceTrace& out) const noexcept override {
    out = builder_.trace();
    out.step = step_;
    return true;
  }

  /// @brief Keeps the plan's CoP per contact and node for the step planner's
  ///        next proposals (nothing while it is off). Allocates nothing.
  void ObservePlan(const MPCSolution& plan) noexcept override;

  // ── Any thread ──────────────────────────────────────────────────────────────

  /// @brief Store the command the next `Update` reads. One writer thread at a
  ///        time. Does not allocate.
  void SetCommand(const FilteredCommand& cmd) noexcept { command_slot_.Store(cmd); }

  /// @brief Forwarded to `ContactModeManager::RequestGait` (policy off, latched).
  void RequestGait(std::uint32_t index) noexcept { contact_modes_.RequestGait(index); }

  void SetPolicyEnabled(bool enabled) noexcept { contact_modes_.SetPolicyEnabled(enabled); }

  /// @brief Forwarded to `ContactModeManager::RequestReset`; the `Update` that
  ///        applies it also drops the builder's kept lift-off heights
  ///        (`StageReferenceBuilder::ForgetLevels`). The flag is set before the
  ///        contact timing's and read after its `Advance`, so it is never late.
  void RequestReset() noexcept {
    forget_levels_.store(true, std::memory_order_release);
    contact_modes_.RequestReset();
  }

  /// @return the outcome of the last `Update` (`kNotInitialised` before one).
  [[nodiscard]] LocomotionPhaseError LastUpdateError() const noexcept {
    return static_cast<LocomotionPhaseError>(last_update_error_.load(std::memory_order_relaxed));
  }

  // ── Owner thread (the MPC thread, or configure time) ───────────────────────

  [[nodiscard]] bool Initialised() const noexcept { return initialised_; }

  [[nodiscard]] const ContactModeManager& contact_modes() const noexcept { return contact_modes_; }

  [[nodiscard]] const StageReferenceBuilder& builder() const noexcept { return builder_; }

  /// @return the command the last `Update` read.
  [[nodiscard]] const FilteredCommand& command() const noexcept { return command_; }

  /// @return the measured velocity the last `Update` gave the contact timing.
  [[nodiscard]] const PlanarVelocity& measured() const noexcept { return measured_; }

  [[nodiscard]] int horizon_nodes() const noexcept { return horizon_nodes_; }

  [[nodiscard]] double dt() const noexcept { return dt_; }

  /// @return whether the loaded gait puts every contact event on a node
  ///        (@ref EventsOnNodeGrid with the loaded `dt`); false before `Load`.
  ///        When false the plan's contact mode reaches a touch-down up to one
  ///        `dt` late — a configuration to report, not an error.
  [[nodiscard]] bool events_on_node_grid() const noexcept {
    return initialised_ && EventsOnNodeGrid(contact_modes_.table(), dt_);
  }

  /// @return the node grid (its anchor valid once an `Update` ran after `Load`).
  [[nodiscard]] const NodeGrid& grid() const noexcept { return grid_; }

  /// @return the grid index of the last successful `Update`'s node 0.
  [[nodiscard]] std::int64_t node_index() const noexcept { return node_index_; }

  /// @return the whole nodes full supports were stretched by (step 3), since
  ///        `Load`.
  [[nodiscard]] std::int64_t stretched_nodes() const noexcept { return stretched_nodes_; }

  /// @return whether the step planner moves the touch-downs (`adjust_timing`).
  [[nodiscard]] bool adjusts_timing() const noexcept { return planner_cfg_.adjust_timing; }

  /// @return the snapshot's base velocity as the gait policy reads it: the
  ///        LOCAL linear velocity rotated to the yaw-aligned axes, and the
  ///        world z of the angular velocity. Zero for a snapshot whose base
  ///        quaternion is the zero vector.
  [[nodiscard]] static PlanarVelocity MeasuredPlanarVelocity(
      const MPCStateSnapshot& state) noexcept;

 private:
  [[nodiscard]] PhaseContext Context(const HorizonReference* horizon) const;
  [[nodiscard]] PhaseContext GridContext(const HorizonReference* horizon, std::int64_t index,
                                         double offset) const;

  /// Step 3's facts: the waits of touch-downs step 5 brought forward count only
  /// for the support they started. `t` the state's time, `t_q` its node.
  [[nodiscard]] ContactFacts FactsForStretch(const ContactFacts& facts, double t,
                                             double t_q) const noexcept;

  /// Step 5 (file comment), at grid node `index`.
  [[nodiscard]] StepDecision ProposeStep(const MPCStateSnapshot& state, double t,
                                         std::int64_t index) noexcept;

  /// The cut not standing yet, before the proposal: it stands now, or is taken
  /// back. @return the nodes the touch-down went back by.
  std::int32_t SettleCut(std::uint64_t followed_revision, double t_q) noexcept;

  /// Takes the proposal's cut when none is waiting. @return the nodes cut.
  std::int32_t TakeCut(const StepDecision& step, double t_q) noexcept;

  void ForgetCuts() noexcept;

  void SetLastError(LocomotionPhaseError e) noexcept {
    last_update_error_.store(static_cast<int>(e), std::memory_order_relaxed);
  }

  const RobotModelHandler* model_;
  std::vector<std::string> contact_names_;
  std::vector<std::string> gait_names_{};

  ContactModeManager contact_modes_{};
  StageReferenceBuilder builder_{};
  rtc::SeqLock<FilteredCommand> command_slot_{};
  FilteredCommand command_{};
  PlanarVelocity measured_{};
  SupportStretch support_stretch_{};

  int horizon_nodes_{0};
  double dt_{0.0};
  NodeGrid grid_{};
  std::int64_t node_index_{0};
  bool anchored_{false};  ///< the grid's anchor is set (first Update after Load)
  bool initialised_{false};
  std::int64_t stretched_nodes_{0};  ///< step 3, since Load

  /// The last observed plan's CoP: each contact's offset from its frame
  /// origin (world axes) at the nodes from grid node `first` on; 0 where the
  /// plan does not load the contact.
  struct PlannedCop {
    std::array<std::array<Eigen::Vector2d, kMaxHorizon>, 2> offset{};
    std::int64_t first{0};
    std::int64_t nodes{0};  ///< 0 = no plan
    std::uint32_t state_epoch{0};
  };

  DcmStepPlanner planner_{};
  std::unique_ptr<pinocchio::Data> planner_data_{};  ///< null = the planner is off
  double contact0_side_{1.0};  ///< +1: contact 0 is the left one at `q_default`
  double min_cop_load_{0.0};   ///< [N] a contact's CoP below this load is no value
  PlannedCop cop_{};
  StepDecision step_{};  ///< the last `Update`'s

  /// The cut in the schedule that does not stand yet.
  struct Cut {
    std::uint64_t revision{0};  ///< the schedule's with it; 0 = none
    std::int32_t nodes{0};
    double touch_down{0.0};  ///< [s] with it
    double before{0.0};      ///< [s] `cut_landings_[0]` before it
  };

  StepPlannerConfig planner_cfg_{};
  Cut cut_{};
  /// The last touch-downs brought forward [s], newest first; NaN = none. Three:
  /// the swing under way and the two landings of `ContactFacts`.
  std::array<double, 3> cut_landings_{};

  std::atomic<std::uint32_t> current_gait_{0};
  std::atomic<bool> forget_levels_{false};
  std::atomic<int> last_update_error_{static_cast<int>(LocomotionPhaseError::kNotInitialised)};
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_PHASE_LOCOMOTION_PHASE_MANAGER_HPP_
