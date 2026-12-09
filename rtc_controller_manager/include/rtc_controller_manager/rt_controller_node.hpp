#pragma once

// ── Project headers
// ───────────────────────────────────────────────────────────
#include "rtc_base/threading/periodic_rt_thread.hpp"
#include "rtc_base/threading/publish_buffer.hpp"
#include "rtc_base/threading/thread_config.hpp"
#include "rtc_base/timing/rt_tick_timing_sample.hpp"
#include "rtc_controller_interface/rt_controller_interface.hpp"
#include "rtc_controller_manager/controller_timing_profiler.hpp"
#include "rtc_controller_manager/device_backend.hpp"
#include "rtc_controller_manager/device_state_cache.hpp"
#include "rtc_urdf_bridge/types.hpp"
// ── ROS2 ─────────────────────────────────────────────────────────────────────
#include <rtc_msgs/msg/robot_target.hpp>
#include <rtc_msgs/srv/clear_estop.hpp>
#include <rtc_msgs/srv/list_controllers.hpp>
#include <rtc_msgs/srv/reset_fault.hpp>
#include <rtc_msgs/srv/switch_controller.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <std_srvs/srv/trigger.hpp>

// ── C++ stdlib
// ────────────────────────────────────────────────────────────────
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

// ── RtControllerNode
// ──────────────────────────────────────────────────────────
//
// Configurable-rate (`control_rate` YAML, default 500 Hz) RT position
// controller node.
//
// Threading model (layout v4):
//   - rt_loop (jthread, rt_control): clock_nanosleep RT loop — ControlLoop()
//                          + CheckTimeouts() + inline DeviceBackend.WriteCommand
//                          (actuator command publish, controller↔hardware RT
//                          boundary, SCHED_FIFO 90 on Core 2).
//   - nrt_publish_thread (jthread, nrt_callback): SPSC drain →
//                          controller.PublishNonRtSnapshot (controller-owned
//                          non-RT topics: RobotTarget/Transforms/DigitalTwin,
//                          SCHED_OTHER nice 0). Off-RT lane because these
//                          publishes are outside the controller↔hardware RT
//                          boundary.
//   - cb_group_rt_callback_:   backend state/motor/sensor subs (created by each
//                          DeviceBackend, MutuallyExclusive, FIFO 70 on Core 2
//                          — controller↔hardware RT boundary only, layout
//                          v4.1). DDS recv thread co-pinned to the same core
//                          via launch taskset for cache locality.
//   - cb_group_nrt_logging_:   drain_timer_  (non-RT core)
//   - cb_group_nrt_callback_:  estop_pub_ + lifecycle services (aux core).
//                          RobotTarget (external intent input) is NOT here —
//                          issue #138 moved it to controller-owned subs on each
//                          controller LifecycleNode's default group, which
//                          main() attaches to the same nrt_callback_executor.
//                          Spec §0d's "off the RT path" intent is preserved.
// Forward declaration for friend access — defined in
// test/test_controller_lifecycle.cpp.
namespace rtc {
class ControllerLifecycleTestAccess;
}

class RtControllerNode : public rclcpp_lifecycle::LifecycleNode {
  // Test-only access to private lifecycle helpers (controller_states_,
  // ActivateController, DeactivateController, SwitchActiveController)
  // without exposing them as public API.
  friend class rtc::ControllerLifecycleTestAccess;

 public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  // Node name is supplied by the robot-specific bringup executable.
  // rtc_controller_manager is robot-agnostic — it does not own a runtime
  // identity. See agent_docs/design-principles.md.
  explicit RtControllerNode(const std::string& node_name);
  ~RtControllerNode() override;

  // ── Lifecycle callbacks ──────────────────────────────────────────────────
  CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& state) override;

  // Public accessors for main() to retrieve callback groups
  rclcpp::CallbackGroup::SharedPtr GetRtCallbackGroup() const { return cb_group_rt_callback_; }

  rclcpp::CallbackGroup::SharedPtr GetNrtLoggingGroup() const { return cb_group_nrt_logging_; }

  rclcpp::CallbackGroup::SharedPtr GetNrtCallbackGroup() const { return cb_group_nrt_callback_; }

  // Per-controller LifecycleNodes created in on_configure.  main() attaches
  // these to nrt_callback_executor so controller-owned subscriptions/publishers
  // are processed off the RT path.  Valid after CM's on_configure has
  // succeeded.
  [[nodiscard]] const std::vector<rclcpp_lifecycle::LifecycleNode::SharedPtr>& GetControllerNodes()
      const {
    return controller_nodes_;
  }

  // RtControllerMain calls this once Phase 3 has handed the callback groups
  // and the controller nodes to its dedicated executors. Those hand-offs are
  // one-time, so every later on_configure is refused (#935): the groups it
  // would create land on nrt_callback_executor whatever their lane, the
  // controller nodes it would create are served by no executor, and shutdown
  // could not detach them. Changing the configuration means restarting the
  // process.
  void MarkDedicatedExecutorsAttached() noexcept {
    dedicated_executors_attached_.store(true, std::memory_order_release);
  }

  // RT loop lifecycle — public until Step 8 (RtControllerMain redesign)
  void StartRtLoop(const rtc::ThreadConfig& rt_cfg);
  void StartNrtPublishLoop(const rtc::ThreadConfig& nrt_pub_cfg);
  void StopRtLoop();
  void StopNrtPublishLoop();

 private:
  // ── Teardown helpers ──────────────────────────────────────────────────────
  // Closes both wake-lane eventfds and leaves them at -1. Call ONLY after the
  // device backends have been released: their state-ready callback writes
  // these fds and outlives on_deactivate (issue #224). Shared by on_cleanup /
  // on_error / the destructor so the three paths cannot drift apart again.
  void CloseTeardownEventfds() noexcept;
  // Destroys the device backends without destroying one under its own state
  // callback (issue #941). Two passes: every backend's state lane is closed and
  // drained first (DeviceBackend::CloseStateLane), then every backend is
  // reset. A backend whose callback is still running at the bound is reported
  // and leaked instead — see the helper for why that is the safe failure.
  // Shared by on_cleanup / on_error / the configure refusals (via
  // ReleaseConfiguredResources) and the destructor.
  void DestroyDeviceBackends();
  // Shuts the drain lane (#935) — caller holds drain_mutex_. Disarms
  // DrainLog(), so a pass that starts later returns without touching anything;
  // reports what it would have reported (E-STOP status, the deferred E-STOP
  // and command-type lines); drops drain_timer_; and drains then closes both
  // timing CSVs (#932). The loggers are members, so the next configure
  // re-opens the same instances, and Open() on a still-open one is refused.
  // on_cleanup / on_error call it before they release anything a pass reads;
  // on_configure calls it first, because a configure refused after
  // CreateTimers() returns FAILURE and FAILURE skips on_cleanup.
  void ShutDrainLaneLocked();
  // Releases everything a configure built, in teardown order (#935): the
  // services, the parameter callback, the device backends and the CM-owned
  // publishers, then the eventfds the backends write (issue #224), and last
  // the controllers — each one's on_cleanup first (AbandonControllerBringUp()).
  // The caller has stopped the RT and publish threads, brought every Active
  // controller down to Inactive, and shut the drain lane. on_cleanup, on_error
  // and the configure refusals past CreatePublishers() all end here, because
  // FAILURE and on_error skip on_cleanup.
  void ReleaseConfiguredResources();

  // ── Session directory helpers ─────────────────────────────────────────────
  // Resolves session directory via rtc::ResolveSessionDir() 2-tier chain.
  std::filesystem::path ResolveAndSetupSessionDir();

  // ── Initialisation helpers ────────────────────────────────────────────────
  void CreateCallbackGroups();
  // Returns false when controller bring-up failed and the whole configure
  // must be refused (issue #196 §1 — fail-closed). A controller whose config
  // is invalid, or whose PreConfigure/on_configure reported non-SUCCESS, is
  // never left registered as an active/switch candidate.
  [[nodiscard]] bool DeclareAndLoadParameters();

  // Drops everything controller bring-up accumulates, device liveness entries
  // included. Destroys the controllers without driving their lifecycle — use
  // AbandonControllerBringUp() wherever they may already hold resources.
  void ResetControllerBringUpState();
  // Tears a refused bring-up down (#935): each controller's on_cleanup — the
  // one hook that releases what its on_configure allocated — then
  // ResetControllerBringUpState(). Called on every configure refusal, so a
  // failed configure leaves no controller behind as an active/switch
  // candidate, and before Pass 1, so a retry cannot register one twice.
  // Refusals past CreatePublishers() go through ReleaseConfiguredResources(),
  // which ends here.
  // FAILURE skips CM's own on_cleanup, which makes the refusal the last point
  // these controllers can be cleaned up.
  void AbandonControllerBringUp();
  // Fills controller_slot_mappings_ from controller_topic_configs_ +
  // group_slot_map_. Returns false when a controller declares more device
  // groups than the RT path's fixed arrays hold, or names a group that has no
  // device slot — either way configure is refused rather than routed to a
  // default slot. See the definition for why both are unreachable via YAML
  // today and defended anyway.
  [[nodiscard]] bool BuildControllerSlotMappings();
  // Issue #138: controller-YAML target subscriptions are controller-owned
  // (per-controller LifecycleNode, created in integrated_bringup owned_topics).
  // Device-wire state/motor/sensor lanes are owned by DeviceBackend impls
  // (CreateDeviceBackends). CM therefore creates no controller-target subs.
  void CreatePublishers();
  void CreateDigitalTwinPublishers();
  void CreateFixedSafetyPublishers();
  void CreateServices();
  void ExposeTopicParameters();
  void CreateTimers();

  // ── Device backends (state/command HW/sim adapters per group) ────────────
  // One backend per active device group. Owns the state / motor / sensor
  // subscriptions and the joint / ros2 command publishers, plus the reorder
  // maps that translate between wire formats and device-config order. Built
  // in on_configure after LoadDeviceNameConfigs (sensor_layout forwarding).
  // Phase 4: backend type + wire-format topics come from
  // devices.<group>.backend: in sim.yaml / robot.yaml (parsed into
  // DeviceNameConfig::backend).
  void CreateDeviceBackends();
  // Phase 4: capability per slot is unknown until backends are constructed
  // (HasMotorState / HasSensorState are backend-impl details). After
  // CreateDeviceBackends, this helper patches `controller_slot_mappings_`
  // with `slot_to_capability_` so the RT loop has correct gating bits.
  void PropagateCapabilitiesIntoMappings();
  // Judges every (controller, backend) pairing: refuses the ones no backend
  // behind the controller can honour, and warns about the one it accepts but
  // cannot hold safely (torque — see the sag advisory in the definition).
  // Runs after CreateDeviceBackends (which is when the backends exist) and
  // after controller on_configure (which is when GetCommandType() is final).
  [[nodiscard]] bool ValidateCommandTypePairing();
  // Caches slot_command_type_mask_ by asking each live backend about every
  // CommandType once. Must run after CreateDeviceBackends and before the RT
  // loop starts; AcceptsCommandType is documented "Not RT — called once during
  // configure", so querying it here is what keeps the tick-path check legal.
  void CacheSlotCommandTypeMasks() noexcept;

  // ── System model configuration (top-level "urdf:" YAML) ──────────────────
  void ParseSystemModelConfig(rtc_urdf_bridge::ModelConfig& config);
  void ParseSubModels(rtc_urdf_bridge::ModelConfig& config);
  // urdf.extra_frames.<name>.{parent, xyz, rpy, provisional} → config.extra_frames.
  // Unlike the sub/tree parsers an incomplete
  // entry THROWS: a silently dropped catch frame surfaces only much later.
  void ParseExtraFrames(rtc_urdf_bridge::ModelConfig& config);
  void ParseTreeModels(rtc_urdf_bridge::ModelConfig& config);

  // ── Device name configuration ────────────────────────────────────────────
  // Returns false when a device config cannot be represented by the RT path's
  // fixed-size arrays (e.g. more joint_state_names than kMaxDeviceChannels),
  // which refuses the whole configure — see DeclareAndLoadParameters.
  [[nodiscard]] bool LoadDeviceNameConfigs();

  // ── RT loop (rtc::PeriodicRtThread) ───────────────────────────────────────
  // The RT loop itself is owned by a nested PeriodicRtThread subclass that
  // forwards OnTick() into ControlLoop(), and overrides WaitForNextTick()
  // for the simulation-mode CV wakeup, OnOverrun() for E-STOP escalation,
  // OnLoopAborted() for sim-sync timeouts, OnRequestStop() to wake the
  // CV, and JitterMeaningful() to suppress jitter measurement in sim mode
  // where the CV cadence makes |actual_period − budget| meaningless.
  // RtControllerNode itself only owns the tick body and the CM-specific
  // counters / readiness gates.
  class ControlLoopThread : public rtc::PeriodicRtThread {
   public:
    explicit ControlLoopThread(RtControllerNode* owner) noexcept : owner_(owner) {}

    // Public forwarders so ControlLoop() (member of the enclosing class)
    // can stamp the per-phase timing breakpoints captured by the base.
    void StampStateAcquired() noexcept { MarkStateAcquired(); }

    void StampComputeDone() noexcept { MarkComputeDone(); }

    // Ends the publish phase at the SPSC/eventfd hand-off rather than at the
    // end of the tick, so cm_timing_log.csv's phase residual carries the
    // post-publish tail instead of being identically zero (issue #222).
    void StampPublishDone() noexcept { MarkPublishDone(); }

    // Re-arms the sim-sync tick barrier (issue #566) for a fresh loop thread:
    // the barrier's "seen" sequences restart from what has already arrived,
    // so a state that landed before activation cannot pay for the first tick
    // twice, and a stop nudge from the previous run is forgotten. Call from
    // StartRtLoop() only — before the thread exists, so there is no race.
    void ArmSimSync() noexcept;

   protected:
    void OnTick() noexcept override;
    WaitResult WaitForNextTick() noexcept override;
    void OnOverrun(std::uint64_t consecutive) noexcept override;
    void OnLoopAborted() noexcept override;
    void OnRequestStop() noexcept override;
    [[nodiscard]] bool JitterMeaningful() const noexcept override;

   private:
    // Sim-sync barrier bookkeeping (issue #566). sim_seen_seq_ is the
    // per-slot state sequence the last tick consumed — touched by this loop
    // thread only (ArmSimSync runs before it starts). stop_nudged_ lets the
    // barrier's re-poll tell OnRequestStop's wake from a state arrival: the
    // nudge is a single eventfd write, and waiting on for the rest of the
    // step would hold a stop until sim_sync_timeout_sec.
    std::array<std::uint32_t, rtc::kMaxDevices> sim_seen_seq_{};
    std::atomic<bool> stop_nudged_{false};
    RtControllerNode* owner_;
  };

  void CheckTimeouts();  // 50 Hz watchdog — called inline from RT loop
  void ControlLoop();    // RT control loop (period = 1 / control_rate)

  // ── Publish offload (SPSC drain → publish) ──────────────────────────────
  // Layout v4: actuator command publish is done inline in ControlLoop()
  // (rt_control thread). Only controller-owned non-RT topics use SPSC.
  void NrtPublishLoopEntry(const rtc::ThreadConfig& cfg);
  void WaitForNrtPublishWakeup();
  void DrainLog();  // Log drain (non-RT core)
  // RT. Closes the timing summary window (#935): switches the RT loop to the
  // other profiler buffer and hands the closed one to DrainLog(). If the drain
  // has not taken the previous window yet, the current buffer keeps filling
  // and the next boundary hands over both windows' samples together.
  void MarkTimingWindowBoundary() noexcept;

  // Digital-twin republish, drained on the nrt_publish thread. The device
  // state-lane callback (rt_callback, FIFO 70) only raises dt_dirty_[slot];
  // the actual ReadState + RELIABLE publish happens here, off the RT
  // boundary (issue #198 Phase 2). Returns true when at least one slot was
  // published, so the caller knows the drain did work this pass.
  bool DrainDigitalTwin();

  void PublishEstopStatus(bool estopped);
  // Publishes a pending /system/estop_status transition right away instead of
  // waiting for DrainLog(). Lifecycle teardown destroys drain_timer_, so the
  // last transition before teardown (notably on_error's "lifecycle_error"
  // trigger) would otherwise never reach the topic. Non-RT callers only.
  void FlushEstopStatus();
  // Emits the deferred GLOBAL E-STOP triggered / cleared line, if one is
  // queued. DrainLog calls it at the drain cadence; the teardown calls it so a
  // line queued by the closing session is not printed by the next one's first
  // pass. Non-RT, under drain_mutex_ — the cleared branch retires the reason,
  // and the lock keeps it the only writer of estop_reason_cleared_seq_.
  void FlushEstopLog();

  // ── E-STOP reason seqlock (#935) ──────────────────────────────────────────
  static constexpr std::size_t kEstopReasonBytes = 128;  // fixed — no heap on the RT path
  static constexpr std::size_t kEstopReasonWords = kEstopReasonBytes / sizeof(std::uint64_t);
  // Reads give up after this many torn or in-progress attempts.
  static constexpr int kEstopReasonReadAttempts = 8;
  // Records `reason` for the trigger that just raised the latch. RT-safe: one
  // snprintf into the stack, one CAS, plain word stores — no lock, no
  // allocation. When another writer holds the seqlock the reason is dropped;
  // the latch and its propagation never depend on it.
  void WriteEstopReason(std::string_view reason) noexcept;
  // Copies the reason in force into `out` ("" once FlushEstopLog() retired
  // it) and returns the generation it was read at. nullopt, with `out` empty,
  // when a writer held the seqlock through every retry — the read is bounded
  // because DrainLog() makes it while holding drain_mutex_. Non-RT.
  [[nodiscard]] std::optional<std::uint64_t> ReadEstopReason(
      std::array<char, kEstopReasonBytes>& out) const noexcept;

  // ── Controller-level lifecycle (aux thread only) ─────────────────────────
  // Activate / deactivate a single controller. Updates controller_states_
  // (release store) and invokes the controller's lifecycle hook. Aux-thread
  // only. Caller must hold lifecycle ordering invariants (e.g. don't
  // activate while another controller is active — use SwitchActiveController
  // for transitions).
  //
  // Hold-target initialisation is owned by the controller (not CM): on the
  // first Compute() tick after activation each controller seeds its target
  // slot from the current device state. CM therefore does not snapshot
  // device state at switch time.
  CallbackReturn ActivateController(std::size_t ctrl_idx,
                                    const rclcpp_lifecycle::State& prev_state);
  CallbackReturn DeactivateController(std::size_t ctrl_idx,
                                      const rclcpp_lifecycle::State& prev_state);

  // Swap the active controller to `name`. Sync sequence: precondition →
  // target.on_activate → store active idx → wait one RT tick →
  // previous.on_deactivate → publish active_controller_name.
  // Returns true on success; sets `message` on failure. Aux-thread only.
  bool SwitchActiveController(const std::string& name, std::string& message);

  /// Step 1b of the switch: polls the target's ReadyForTakeover() once per
  /// control period for up to switch_takeover_timeout_sec. Aux thread.
  /// @return false with `message` set when the target stays unready or an
  ///         E-STOP arrives while waiting
  [[nodiscard]] bool WaitForTakeover(std::size_t target_idx, const std::string& name,
                                     std::string& message);

  /// Trigger a global E-Stop that propagates to all subsystems.
  /// Safe to call from any thread. Idempotent — second call is a no-op.
  /// Returns true when THIS call raised the latch (won the CAS), false when it
  /// was already up. The RT callers ignore it; the operator service reports it
  /// and never pre-tests the latch, because a pre-test and the CAS can disagree.
  [[nodiscard]] bool TriggerGlobalEstop(std::string_view reason) noexcept;

  /// The reason the operator service latches with. One constant: the clear
  /// service's acknowledgement has to echo it exactly.
  static constexpr std::string_view kOperatorEstopReason = "operator_request";
  /// The reason the clear service re-latches with when its post-clear switch
  /// to the initial controller fails — the arm is held again, not left on a
  /// controller that may be half-activated.
  static constexpr std::string_view kPostClearSwitchFailedReason = "post_clear_switch_failed";

  /// What /rtc_cm/clear_estop does once a clear is VERIFIED (parameter
  /// `estop_on_clear`, read once at configure, read-only afterwards).
  enum class EstopOnClear : std::uint8_t {
    kResume,             ///< The controller that was active stays active (default).
    kInitialController,  ///< Switch to `initial_controller`; a failed switch re-latches.
  };

  /// What a ClearGlobalEstop() call actually did. The latch is only down after
  /// kCleared — the other two leave it exactly as it was found (issue #288).
  enum class EstopClearOutcome : std::uint8_t {
    kCleared,      ///< Latch was up, controllers were told, latch is now down.
    kNotLatched,   ///< Nothing was latched; no controller was touched.
    kRetriggered,  ///< A trigger arrived mid-propagation — latch LEFT UP.
  };

  /// Clear global E-Stop and re-enable all subsystems.
  /// Refuses (kRetriggered) if anything requested an E-STOP while the clear was
  /// propagating; see the implementation for why that request would otherwise
  /// be lost. Safe to call from any thread.
  [[nodiscard]] EstopClearOutcome ClearGlobalEstop() noexcept;

  [[nodiscard]] bool IsGlobalEstopped() const noexcept {
    return global_estop_.load(std::memory_order_acquire);
  }

  /// Opens a clear-verification window (issue #588, decision Q12 (a)). Call
  /// BEFORE ClearGlobalEstop(): from the moment the latch drops, the RT loop
  /// keeps substituting the E-STOP hold until it has counted
  /// EstopVerifyWindowTicks() ticks with the latch down, and only then lets the
  /// controller's output through. The RT loop ends the window; nothing else
  /// may, so a caller that times out or dies cannot leave the arm unheld.
  /// Returns the token that identifies this window. Service thread only.
  std::uint32_t BeginEstopClearVerification() noexcept;

  /// True while a clear-verification window is open. The window counts as
  /// E-STOP everywhere outside the latch itself: the hold, /system/estop_status
  /// and the controller-switch refusal all use IsEstopHoldActive().
  [[nodiscard]] bool IsEstopClearVerifying() const noexcept {
    return estop_verify_token_.load(std::memory_order_acquire) != 0U;
  }

  /// Latch up, or a clear still being verified.
  [[nodiscard]] bool IsEstopHoldActive() const noexcept {
    return IsGlobalEstopped() || IsEstopClearVerifying();
  }

  /// Latch-down ticks a clear must survive before the RT loop releases the
  /// hold: one full device-watchdog period plus the two-tick proof the
  /// /rtc_cm/clear_estop observation window has always used, so every cause
  /// detector has had a turn with the latch down (issue #288).
  [[nodiscard]] std::uint64_t EstopVerifyWindowTicks() const noexcept {
    return static_cast<std::uint64_t>(watchdog_check_divisor_) + kEstopVerifyProofTicks;
  }

  /// Every TriggerGlobalEstop() ENTRY, including the calls its CAS turns away
  /// because the latch is already up. Monotonic for the node's lifetime, never
  /// reset by a clear. ClearGlobalEstop() compares it across its propagation
  /// loop; that is the only thing that can see a trigger the CAS swallowed.
  [[nodiscard]] std::uint64_t EstopTriggerRequestCount() const noexcept {
    return estop_trigger_requests_.load(std::memory_order_acquire);
  }

  /// Copy of the reason captured by the most recent trigger ("" once a cleared
  /// latch has been drained). A seqlock read (#935): the copy is one whole
  /// reason, never two mixed, and comes back "" if a trigger kept rewriting it
  /// through every retry. Between a trigger's latch and its reason write it is
  /// still the previous reason. Callers use it for operator-facing text and
  /// confirmation, never for control flow that has to be exact. Non-RT.
  [[nodiscard]] std::string GlobalEstopReason() const;

  /// One configured control period. Every aux-thread wait that has to let the
  /// RT loop observe an off-RT store sizes itself from this, so the period has
  /// a single definition and the margin each caller adds is visible at its own
  /// call site (switch: 1.5 × this; reset_fault: a tick-counter deadline).
  [[nodiscard]] std::chrono::microseconds ControlPeriod() const noexcept {
    const double rate_hz = (control_rate_ > 0.0) ? control_rate_ : rtc::kDefaultControlRateHz;
    return std::chrono::microseconds(static_cast<long>(1'000'000.0 / rate_hz));
  }

  /// How often a service callback re-reads a value the RT loop stores: a
  /// quarter period, floored so a fast loop cannot turn the wait into a spin.
  [[nodiscard]] std::chrono::microseconds ServicePollInterval() const noexcept {
    return std::max(ControlPeriod() / 4, std::chrono::microseconds(100));
  }

  /// Completed RT ticks (loop_count_). Advances only at the END of a
  /// ControlLoop() that ran the full tick body, so an aux thread that sees it
  /// advance knows Compute() ran AND everything Compute() published this tick
  /// (the controllers' diagnostic SeqLock included) is visible to it — that is
  /// what the release/acquire pair on loop_count_ buys. Reading it is how
  /// /rtc_cm/reset_fault tells "nothing consumed the request" apart from "the
  /// fault cause is still present" (#260).
  [[nodiscard]] std::uint64_t RtTickCount() const noexcept {
    return loop_count_.load(std::memory_order_acquire);
  }

  /// Total ticks whose ControllerOutput failed actuator-boundary validation
  /// and was replaced by a hold command (issue #196 Phase 4). Monotonic for
  /// the node's lifetime — never reset, including across E-STOP clear.
  [[nodiscard]] uint64_t RejectedOutputCount() const noexcept {
    return rejected_output_count_.load(std::memory_order_relaxed);
  }

  /// Consecutive rejected ticks up to now (0 once a valid output lands).
  [[nodiscard]] uint64_t ConsecutiveRejectedOutputCount() const noexcept {
    return consecutive_rejected_outputs_.load(std::memory_order_relaxed);
  }

  /// Total ticks whose ControllerOutput was replaced by a hold *because the
  /// global E-STOP latch was set* (issue #198 Phase 3), counted separately
  /// from RejectedOutputCount so a test can tell which guard blocked the
  /// write — the two produce the same command and would otherwise be
  /// indistinguishable at the backend. Monotonic for the node's lifetime.
  [[nodiscard]] uint64_t EstopSubstitutedOutputCount() const noexcept {
    return estop_substituted_outputs_.load(std::memory_order_relaxed);
  }

  /// Total ticks held *because a clear was still being verified* — latch down,
  /// verification window open (issue #588). Separate from
  /// EstopSubstitutedOutputCount, which keeps meaning "the latch was up".
  [[nodiscard]] uint64_t EstopVerifyHeldOutputCount() const noexcept {
    return estop_verify_held_outputs_.load(std::memory_order_relaxed);
  }

  /// Total ticks whose output was replaced by a hold *because a device's
  /// resolved command type is one the backend on that slot cannot honour*
  /// (issue #342). Counted separately from RejectedOutputCount for the same
  /// reason EstopSubstitutedOutputCount is: all three emit the identical hold,
  /// so a test of any one of them needs its own counter to see which guard
  /// fired. Monotonic for the node's lifetime.
  [[nodiscard]] uint64_t RejectedCommandTypeCount() const noexcept {
    return rejected_command_type_count_.load(std::memory_order_relaxed);
  }

  /// Consecutive-reject count at which the hold escalates to a global E-STOP.
  /// Rate-derived — see invalid_output_estop_ticks_.
  [[nodiscard]] uint64_t OutputRejectEstopTicks() const noexcept {
    return invalid_output_estop_ticks_;
  }

  // ── ROS2 handles ──────────────────────────────────────────────────────────
  rclcpp::CallbackGroup::SharedPtr cb_group_rt_callback_;
  rclcpp::CallbackGroup::SharedPtr cb_group_nrt_logging_;
  rclcpp::CallbackGroup::SharedPtr cb_group_nrt_callback_;

  // No CM-owned subscription container lives here. Controller-YAML target subs
  // are controller-owned (integrated_bringup CreateOwnedTopics) and device-wire
  // state/motor/sensor subs are owned by DeviceBackend impls — see
  // CreatePublishers' comment for the issue #138 split.

  // Fixed publishers (always present)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr active_ctrl_name_pub_;

  // ── /rtc_cm/* services (Phase 3) ─────────────────────────────────────────
  // All callbacks run on cb_group_nrt_callback_ — never on the RT path. The switch
  // service is a thin wrapper around SwitchActiveController(name, message);
  // list_controllers builds its response from controller_states_ +
  // controller_topic_configs_ + controller_types_; reset_fault clears a
  // controller-local fault latch on the active controller (#260, E-8 — NOT the
  // global E-STOP latch, which ClearGlobalEstop owns).
  rclcpp::Service<rtc_msgs::srv::ListControllers>::SharedPtr list_controllers_srv_;
  rclcpp::Service<rtc_msgs::srv::SwitchController>::SharedPtr switch_controller_srv_;
  rclcpp::Service<rtc_msgs::srv::ResetFault>::SharedPtr reset_fault_srv_;
  rclcpp::Service<rtc_msgs::srv::ClearEstop>::SharedPtr clear_estop_srv_;
  // Operator E-STOP (std_srvs/Trigger, no request fields). Same group as the
  // other services, so it waits behind a clear_estop / reset_fault / switch in
  // progress — the README states that bound; it is not a hardware E-STOP.
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_estop_srv_;

  // Runs the `estop_on_clear` policy after a VERIFIED clear: switches to the
  // initial controller and prefixes `message` with the outcome. Sets `ok`
  // false — and re-latches with kPostClearSwitchFailedReason — when the
  // switch fails for a reason other than a re-latched E-STOP. `resume` is a
  // no-op that leaves both untouched. Service thread only.
  void ApplyEstopOnClearPolicy(bool& ok, std::string& message);

  // The controller-output publish role (kRobotTransforms — the only one left
  // after issue #196 Phase 5) is owned by each controller's LifecycleNode via
  // owned_topics.cpp + PublishNonRtSnapshot — CM does not host them.
  // GraspState / WbcState / ToFSnapshot bypass YAML role mapping and ride
  // per-controller SeqLock<T> handoffs.

  // ── Per-group JointState republishers (RELIABLE, depth 1) ───────────────
  // "/rtc_cm/{group}/joint_states" — single source of truth for the measured
  // joint state per device group, regardless of which controller is active.
  // rtc_digital_twin (or any external tool) merges these into a single
  // /joint_states for robot_state_publisher / RViz.
  //
  // Indexed by device slot, not keyed by topic name: the producer side is a
  // state-lane callback on the rt_callback executor, which must not do map
  // lookups (issue #198 Phase 2). The slot→entry resolution that used to
  // cost two unordered_map probes per state message is now the array index
  // itself, fixed at CreateDigitalTwinPublishers() time.
  struct DigitalTwinEntry {
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
    sensor_msgs::msg::JointState msg;  // pre-allocated with config joint_state_names
  };

  std::array<DigitalTwinEntry, rtc::kMaxDevices> digital_twin_by_slot_;

  // Raised by the state-lane callback, cleared by DrainDigitalTwin() on the
  // nrt_publish thread. A bit, not a queue: the payload is already in the
  // backend's SeqLock, so the drain always republishes the newest state.
  // Bursts that outrun the drain therefore coalesce rather than queue — a
  // twin that lags never shows a stale sample, only fewer of them.
  std::array<std::atomic<bool>, rtc::kMaxDevices> dt_dirty_{};

  // Per-controller topic config cache (index = controller index)
  std::vector<rtc::TopicConfig> controller_topic_configs_;

  // Controller name → index lookup (populated once at startup)
  // Maps both display names ("DemoJointController") and config keys
  // ("demo_joint_controller")
  std::unordered_map<std::string, int> controller_name_to_idx_;

  // Per-controller registry plugin name (config_key from
  // RTC_REGISTER_CONTROLLER), parallel to controllers_. Returned as the
  // `type` field by /rtc_cm/list_controllers.
  std::vector<std::string> controller_types_;

  // ── Dynamic device group management ──────────────────────────────────────
  std::set<std::string> active_groups_;        // union of all controller groups
  std::map<std::string, int> group_slot_map_;  // group name → PublishSnapshot slot index

  // Pre-resolved group→slot mapping per controller (avoids map lookup on RT
  // path). controller_slot_mappings_[ctrl_idx].slots[group_iteration_order] =
  // device slot index.
  struct ControllerSlotMapping {
    static constexpr int kMaxSlots = rtc::PublishSnapshot::kMaxGroups;
    std::array<int, kMaxSlots> slots{};
    std::array<uint16_t, kMaxSlots> capabilities{};  ///< DeviceCapability per group
    int num_groups{0};
  };

  std::vector<ControllerSlotMapping> controller_slot_mappings_;

  // ── Standby observation (RTControllerInterface::ObserveStandby) ───────────
  //
  // One entry per configured controller that asked for it
  // (WantsStandbyObservation()), built once at configure and never resized
  // while the RT loop runs. Each tick the loop reads an entry's own state
  // beside the active controller's (same samples, the entry's own group order
  // and capabilities) and hands it over after the tick's command is written;
  // the active controller's own entry is skipped. The state lives here, not on
  // the RT stack: one ControllerState per observer is too large to add to the
  // tick's frame.
  struct StandbyObserver {
    std::size_t ctrl_idx{0};
    rtc::ControllerState state{};
  };

  std::vector<StandbyObserver> standby_observers_;

  /// Rebuilds standby_observers_ from controllers_. Off the RT thread, with
  /// the loop stopped (configure, or a test's controller injection).
  void RebuildStandbyObservers();

  /// How long /rtc_cm/switch_controller waits for the target's
  /// ReadyForTakeover() before it refuses (`switch_takeover_timeout_sec`).
  double switch_takeover_timeout_sec_{2.0};

  /// Phase 1 of the tick for one controller: every device group of `tc`, in
  /// its order, into `state.devices` and `state.num_devices`. RT tick path.
  void ReadControllerDevices(const rtc::TopicConfig& tc, const ControllerSlotMapping& mapping,
                             rtc::ControllerState& state) noexcept;

  // ── Device liveness entries (startup gate + E-STOP watchdog) ──────────────
  //
  // One entry per CONFIGURED DEVICE GROUP, not per `device_timeout_names`
  // entry (issue #198 §1). Deriving the set from the groups that actually got
  // a backend is what makes "every required device" mean something: a group
  // left out of the timeout list used to be invisible to both the watchdog and
  // the startup gate, so forgetting one line of YAML silently disabled the
  // check for that device. The timeout list now supplies the *value* only.
  //
  // The entry carries no timestamp of its own. Liveness is read from
  // `backends_[slot]->LastStateStamp()`, which is atomic by contract — the
  // plain `steady_clock::time_point` that used to live here was written by the
  // state-lane callback and read by the RT thread with no synchronisation at
  // all (§2), and it duplicated a stamp every backend already maintained.
  struct DeviceTimeoutEntry {
    std::string group_name;
    std::string state_topic;
    std::chrono::milliseconds timeout{100};
    int slot{-1};  ///< index into backends_ — the liveness source for this group
  };

  std::vector<DeviceTimeoutEntry> device_timeouts_;

  /// Liveness of one entry: a state message has arrived AND it is within the
  /// group's timeout. Both the startup gate and the watchdog use this single
  /// predicate, so "ready to start" and "still alive" cannot drift apart — a
  /// re-activate after the device went quiet is refused for the same reason a
  /// running loop E-STOPs. RT-safe: atomic load plus comparisons.
  [[nodiscard]] bool DeviceLive(const DeviceTimeoutEntry& entry,
                                std::chrono::steady_clock::time_point now) const noexcept;

  /// Index of the first configured device that is not live, or -1 when all
  /// are. Returning the index (rather than a bool) is what lets the startup
  /// deadline name the device that never reported. RT-safe.
  [[nodiscard]] int FirstUnreadyDevice(std::chrono::steady_clock::time_point now) const noexcept;

  // ── Per-device backends (HW/sim adapters, indexed by group_slot_map_) ────
  // Each backend owns its own SeqLock<DeviceStateCache>; CM reads via
  // backend->ReadState/ReadMotorState/ReadSensorState in the RT loop.
  using DeviceStateCache = rtc::DeviceStateCache;
  static constexpr int kMaxDevices = rtc::kMaxDevices;

  std::array<std::unique_ptr<rtc::DeviceBackend>, kMaxDevices> backends_;

  // Read-only parameter guard handle (topic params immutable after init)
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  rclcpp::TimerBase::SharedPtr drain_timer_;  // log drain (log thread)

  // Set by MarkDedicatedExecutorsAttached() on main's thread, read by
  // on_configure on an executor thread.
  std::atomic<bool> dedicated_executors_attached_{false};

  // ── RT loop ────────────────────────────────────────────────────────────
  // The PeriodicRtThread owns the loop thread + clock_nanosleep cadence +
  // overrun bookkeeping; RtControllerNode keeps the CM-specific state below
  // (loop_count_, init_complete_, …).
  ControlLoopThread rt_loop_{this};

  // ── Publish offload (controller-owned non-RT lane only) ─────────────────
  // Layout v4: actuator command lane removed — RT loop calls
  // DeviceBackend.WriteCommand inline on the rt_control thread (Core 2
  // FIFO 90) at the end of each tick. Only controller-owned non-RT
  // publishes (RobotTarget/Transforms/DigitalTwin) ride an SPSC + dedicated
  // jthread because those publishes are outside the controller↔hardware RT
  // boundary and must not preempt RT work.
  rtc::NrtPublishBuffer nrt_publish_buffer_{};
  std::jthread nrt_publish_thread_;
  std::atomic<bool> nrt_publish_running_{false};
  // Atomic because the teardown paths (on_cleanup / on_error / destructor, on
  // the lifecycle executor) reset it to -1 while producers on other threads —
  // the rt_control loop and the backends' state-ready callback on
  // cb_group_rt_callback_ — read it as their write guard (issue #224). Since
  // #941 both producers are quiesced before the reset (the loop is joined, the
  // state lanes are drained by DestroyDeviceBackends()), so the atomic is the
  // second line, not the first. Producers must still load once into a local:
  // re-reading the member between the guard and the eventfd_write
  // reintroduces the check-then-use gap.
  std::atomic<int> nrt_publish_eventfd_{-1};

  // ── Domain objects ────────────────────────────────────────────────────────
  std::vector<std::unique_ptr<rtc::RTControllerInterface>> controllers_;
  // Owned in parallel with controllers_: nodes_[i] is the LifecycleNode
  // injected into controllers_[i] via on_configure().  Index-aligned so
  // switch/activate logic can pair them without extra lookup.
  std::vector<rclcpp_lifecycle::LifecycleNode::SharedPtr> controller_nodes_;
  std::atomic<int> active_controller_idx_{1};
  // Per-controller lifecycle state, parallel to controllers_. Values map
  // 1:1 to rtc_msgs::msg::ControllerState (0=Inactive, 1=Active). Single-
  // active is enforced by SwitchActiveController; the vector permits a
  // future relaxation to multi-active without a schema change.
  std::vector<std::atomic<int>> controller_states_;
  // Compute() timing, double-buffered by summary window (#935). The RT loop
  // records into timing_profilers_[timing_profiler_active_] and, at each
  // window boundary, switches to the other buffer before raising
  // print_timing_summary_; DrainLog() summarises and resets the buffer the
  // RT loop left, and lowers the flag last. So the summary never counts a
  // sample from after its boundary, and the drain's Reset() never discards
  // one. The RT loop is the only writer of the index.
  std::array<rtc::ControllerTimingProfiler, 2> timing_profilers_{};
  std::atomic<unsigned> timing_profiler_active_{0};

  // Per-tick RT-loop timing → <session>/timing/cm_timing_log.csv.
  // Producer (RT thread, ControlLoop) pushes one RtTickTimingPayload per
  // tick; consumer (log thread, DrainLog at 100 Hz) drains into the CSV
  // logger. Schema is shared with the MPC thread — see
  // rtc_base/timing/rt_tick_timing_sample.hpp. Both loggers below stamp the
  // same run_id (one process ⇒ one id), so a restart inside one session
  // directory is separable in both files (#376).
  rtc::CmTimingBuffer cm_timing_producer_{};
  rtc::ThreadTimingCsvLogger<rtc::RtTickTimingPayload> cm_timing_logger_{};

  // Per-callback rt_callback-lane timing → <session>/timing/rt_callback_timing_log.csv
  // (issue #349). Producer is the rt_callback thread (FIFO 70, slot 2): every
  // backend state callback pushes one row via DeviceBackend::StateLaneTimingScope.
  // Consumer is the same DrainLog() at 100 Hz that drains the CM lane.
  //
  // This lane exists because slot 2 is the thread #349 proposes to merge the
  // nrt lanes onto, and it was the one RT thread with no measurement channel —
  // the 93%-idle figure that motivated the merge is rt_control on slot 1, a
  // different core. Sharing RtTickTimingPayload keeps it joinable with
  // cm_timing_log.csv in the same analysis pass.
  rtc::RtCallbackTimingBuffer rt_callback_timing_producer_{};
  rtc::ThreadTimingCsvLogger<rtc::RtTickTimingPayload> rt_callback_timing_logger_{};

  // The drain lane's lock (#932, #935). DrainLog() runs its whole pass under
  // it on the logging lane while the lifecycle callbacks run on another thread
  // (after Phase 3 of RtControllerMain). Dropping drain_timer_ does not wait
  // for a pass already running, and a pass the executor has already picked up
  // can still start after the drop, so the lock — not the timer reset — is
  // what keeps a pass off what a teardown releases: the two loggers above
  // (not thread-safe), estop_pub_, controllers_. Aux lane and
  // lifecycle only, never the RT path (RT-4): the producers above are SPSC.
  std::mutex drain_mutex_;
  // Whether a DrainLog() pass may run, read and written only under
  // drain_mutex_. ShutDrainLaneLocked() lowers it and CreateTimers() raises
  // it, so a pass that outlives the teardown returns at once. Starts raised:
  // a node that was never configured has nothing torn down to protect.
  bool drain_armed_{true};

  // ── Shared state ──────────────────────────────────────────────────────────
  // Device state lives inside each DeviceBackend (per-device SeqLock,
  // lock-free single-writer/multi-reader). Writer: backend's own sub
  // callbacks (cb_group_rt_callback_, MutuallyExclusive). Readers: RT loop
  // (ControlLoop) via backend->ReadState.
  //
  // Per-controller target slots live on each controller (SeqLock<TargetSlot>
  // + SpscQueue marshal). The controller-owned target subscription forwards
  // into its own SetDeviceTarget (DeliverTargetMessage) — there is no CM-side
  // target subscription or mirror (issue #138).

  // Raised by MarkTimingWindowBoundary() (RT) once the closed window is ready
  // in the inactive buffer; lowered by DrainLog() after it has summarised and
  // reset that buffer. While raised, the RT loop does not switch buffers.
  std::atomic<bool> print_timing_summary_{false};

  // Wall-clock timestamp of the previous timing-summary print, used by
  // DrainLog() (log thread, single accessor) to compute the robot-mode
  // `elapsed=` field as a wall delta. Default-constructed (epoch) marks the
  // first print since (re)activation; reset in on_deactivate().
  std::chrono::steady_clock::time_point last_summary_wall_{};

  // ── System-level model configuration (top-level "urdf:" YAML section) ────
  rtc_urdf_bridge::ModelConfig system_model_config_;

  // ── Per-device name configuration ────────────────────────────────────────
  std::map<std::string, rtc::DeviceNameConfig> device_name_configs_;
  std::vector<std::string> slot_to_group_name_;  // reverse: slot index → group name

  // Per-slot sensor packing layout cache (resolved from device_name_configs_
  // at LoadDeviceNameConfigs time). Indexed by device slot. Empty optional
  // means the device exposes no packed sensor block.
  std::vector<std::optional<rtc::DeviceSensorLayout>> slot_to_sensor_layout_;

  // Per-slot DeviceCapability bitmask derived from the backend impl
  // (HasMotorState/HasSensorState + sensor_layout.inference_values_per_group)
  // in CreateDeviceBackends. Propagated into ControllerSlotMapping at the
  // same time so the RT loop can skip whole copy blocks per slot.
  std::vector<uint16_t> slot_to_capability_;

  // ── Simulation sync (eventfd wakeup) ────────────────────────────────────
  // Producer: device state-lane callback (rt_callback, FIFO 70) — one
  // non-blocking eventfd_write per state message. Consumer: WaitForNextTick()
  // on the rt_control thread (FIFO 90). It was a condition_variable, which
  // made the two RT-priority threads share a mutex (issue #198 §3 —
  // RT-4 + RT-10). An eventfd removes the mutex entirely, and because a
  // non-semaphore eventfd read drains the whole counter, a burst of state
  // messages still yields exactly one wake-up with no notification lost.
  bool use_sim_time_sync_{false};
  double sim_sync_timeout_sec_{5.0};
  // Atomic for the same reason as nrt_publish_eventfd_ — see there.
  std::atomic<int> sim_wake_eventfd_{-1};
  // One tick per simulator step (issue #566). The simulator publishes each
  // device group's joint state as its own message, so waking on every one of
  // them ran the loop up to N times per step — and every law that integrates
  // state.dt ran up to N× fast. The state callback bumps its slot's sequence
  // (before the eventfd write); WaitForNextTick() proceeds only once every
  // slot in sim_tick_slot_mask_ has moved past what the last tick consumed.
  // The mask is `sim_sync_tick_devices` (default: every device group) — a
  // group the simulator publishes at a decimated rate must be left out, and
  // is then read latest-value like any sensor lane.
  std::array<std::atomic<std::uint32_t>, kMaxDevices> sim_state_seq_{};
  std::uint32_t sim_tick_slot_mask_{0};
  // What the barrier waited on — so a misconfigured mask is loud rather than
  // just slow. A step whose last state arrived more than one period after its
  // first is a "slow step": a group published at a decimated rate, a
  // fake_response group (100 Hz wall timer) left in the mask, or a dropped
  // best-effort message. The RT thread counts them and ORs in the slots that
  // were late; DrainLog (aux) names them. On abort the slots that never
  // arrived are left for OnLoopAborted to name.
  std::atomic<std::uint64_t> sim_slow_steps_{0};
  std::atomic<std::uint32_t> sim_slow_mask_{0};
  std::atomic<std::uint32_t> sim_missing_mask_{0};
  std::uint64_t sim_slow_steps_reported_{0};  // DrainLog only
  static_assert(kMaxDevices <= 32, "sim_tick_slot_mask_ holds one bit per device slot");

  // ── Parameters ────────────────────────────────────────────────────────────
  // RT loop rate [Hz]. Loaded from the YAML `control_rate` parameter in
  // DeclareAndLoadParameters(); kDefaultControlRateHz is only the
  // declare_parameter default (used when YAML omits the field). The
  // framework is rate-agnostic — any kMin..kMaxControlRateHz value is
  // valid, and all derived quantities (budget_us_, init_timeout_ticks_,
  // ControllerState::dt, PeriodicRtThread::frequency_hz) are recomputed
  // from this rate at parameter load time.
  double control_rate_{rtc::kDefaultControlRateHz};
  bool enable_logging_{true};
  bool enable_estop_{true};
  // `estop_on_clear` and the controller it names, both fixed at configure:
  // the index is resolved there (the name is refused when it does not resolve)
  // so the clear service never looks a name up while the arm waits.
  EstopOnClear estop_on_clear_{EstopOnClear::kResume};
  int initial_controller_idx_{0};

  // "" when the index does not name a controller — a state configure refuses,
  // so the clear service treats it as any other unknown switch target.
  [[nodiscard]] std::string InitialControllerName() const {
    const auto idx = static_cast<std::size_t>(initial_controller_idx_);
    return initial_controller_idx_ >= 0 && idx < controllers_.size()
               ? std::string(controllers_[idx]->Name())
               : std::string{};
  }

  // Device-timeout watchdog cadence. CheckTimeouts() runs every Nth RT tick,
  // and the contract is a rate-independent kWatchdogCheckHz — a fixed divisor
  // would mean 10 Hz at the bottom of the supported range and 500 Hz at the
  // top, i.e. up to ~100 ms of extra detection latency where the loop is
  // slowest and a needless hot-path cost where it is fastest. Derived in
  // DeclareAndLoadParameters(); the floor of 1 keeps the watchdog running
  // every tick if the rate is ever configured at or below the check rate.
  static constexpr double kWatchdogCheckHz = 50.0;
  std::uint32_t watchdog_check_divisor_{
      static_cast<std::uint32_t>(rtc::kDefaultControlRateHz / kWatchdogCheckHz)};

  // Completed RT ticks. Written only by the RT thread (one relaxed-cost
  // release store per tick, wait-free), but read off-RT by RtTickCount() —
  // hence atomic rather than a plain counter. The release side is what makes
  // everything the tick published before the increment visible to an aux
  // thread that observes the new value.
  std::atomic<std::uint64_t> loop_count_{0};

  // ── Initialization timeout
  // ──────────────────────────────────────────────────
  bool init_complete_{false};
  uint64_t init_wait_ticks_{0};
  // Placeholder default; overwritten in DeclareAndLoadParameters() with
  // `init_timeout_sec * control_rate_` once the runtime rate is known.
  // (5 s × kDefaultControlRateHz at the default rate.)
  uint64_t init_timeout_ticks_{static_cast<uint64_t>(5.0 * rtc::kDefaultControlRateHz)};

  // Session-wide t=0 origin for ControllerState::t_relative_s (and the
  // legacy log timestamp). Captured on the very first ControlLoop()
  // iteration regardless of logging flags, NEVER reset on controller
  // switch — keeps cross-controller log alignment monotonic.
  std::chrono::steady_clock::time_point log_start_time_{};

  // ── Global E-Stop ──────────────────────────────────────────────────────────
  std::atomic<bool> global_estop_{false};
  // Every TriggerGlobalEstop() entry, counted before its CAS so the swallowed
  // calls are counted too (issue #288). See EstopTriggerRequestCount().
  std::atomic<std::uint64_t> estop_trigger_requests_{0};
  // The reason the latching trigger gave, as a seqlock (#935): TriggerGlobalEstop
  // writes it from the RT loop with no lock, while DrainLog() and the services
  // read it on other threads. Atomic words rather than a char array, so a read
  // that races a write is a retry, not a data race. An odd sequence is a write
  // in progress; the even value a reader saw it at names the reason it got.
  // FlushEstopLog() retires a cleared latch's reason by recording that value
  // in estop_reason_cleared_seq_ — the words stay, and the next write moves
  // the sequence past it.
  std::array<std::atomic<std::uint64_t>, kEstopReasonWords> estop_reason_words_{};
  std::atomic<std::uint64_t> estop_reason_seq_{0};
  std::atomic<std::uint64_t> estop_reason_cleared_seq_{0};
  std::atomic<bool> estop_log_pending_{false};  // deferred logging flag
  // Deferred /system/estop_status publish. TriggerGlobalEstop /
  // ClearGlobalEstop are reachable from the RT loop, where a plain
  // rclcpp::Publisher::publish is a RT-10 violation, so they raise this flag
  // and DrainLog() (nrt_logging, 100 Hz) publishes the current global_estop_
  // value. Eventual consistency by construction: the drain always publishes
  // the latch's value at drain time, so a trigger/clear pair that lands
  // between two drains collapses to the final state rather than a stale one.
  std::atomic<bool> estop_status_pending_{false};

  // ── Per-tick timing & overrun ────────────────────────────────────────────
  // Period budget kept here (us) for the timing summary log line (window
  // duration = count × period). overrun / skip / consecutive counters live
  // on the base (rt_loop_.OverrunCount() etc.); per-tick over-budget detail
  // is recoverable from cm_timing_log.csv.
  double budget_us_{2000.0};
  static constexpr uint64_t kMaxConsecutiveOverruns = 10;

  // ── ControllerOutput actuator-boundary validation (issue #196 Phase 4) ────
  //
  // A rejected output is replaced by a hold command rather than dropped: the
  // backend keeps receiving a well-formed command every tick, so a device that
  // interprets a gap in the command stream as "fault" or "free-run" never sees
  // one. Persistent rejection is a controller fault the hold cannot fix, hence
  // the escalation to E-STOP below.
  //
  // Pre-allocated so the RT path never constructs a ~28 kB ControllerOutput on
  // the tick stack. Written and read only by the rt_control thread.
  rtc::ControllerOutput hold_output_{};

  // Consecutive-reject threshold for E-STOP escalation. Derived from the
  // configured rate in DeclareAndLoadParameters(): a fixed tick count would
  // mean 100 ms at 100 Hz and 2 ms at 5 kHz — a 50× swing in how long bad
  // commands keep flowing. The 10-tick floor matches kMaxConsecutiveOverruns
  // so the two RT escalation paths stay comparable at low rates.
  static constexpr double kOutputRejectEstopSeconds = 0.1;
  uint64_t invalid_output_estop_ticks_{
      static_cast<uint64_t>(kOutputRejectEstopSeconds * rtc::kDefaultControlRateHz)};

  // Atomics for cross-thread test/telemetry reads only — the RT thread is the
  // sole writer, so relaxed ordering is sufficient.
  std::atomic<uint64_t> rejected_output_count_{0};
  std::atomic<uint64_t> consecutive_rejected_outputs_{0};
  std::atomic<uint64_t> estop_substituted_outputs_{0};
  std::atomic<uint64_t> estop_verify_held_outputs_{0};

  // ── E-STOP hold latch (issue #588) ────────────────────────────────────────
  //
  // Under E-STOP the hold commands a position captured ONCE per slot, not the
  // tick's measurement. A position servo with a steady-state error (gravity,
  // friction, PD lag) re-targeted to its own measurement every tick walks —
  // #588 measured ~3.4 mrad/s on a live hand joint in sim — so a
  // measurement-following "hold" is a zero-stiffness follower, the same defect
  // 6bbc4d22 fixed inside the inference controller.
  //
  // Keyed by SLOT, not by the active controller's device index, and captured
  // at each slot's FIRST substituted tick rather than once at the stop: the
  // switch service can pass its E-STOP check just before a trigger lands, so
  // the device index → slot map can change under a live hold, and an
  // index-keyed latch would then command one group's positions to another.
  //
  // RT thread only. The lifecycle resets them (ResetEstopHoldState) only while
  // the RT thread is joined. Fixed-size members — no allocation.
  static_assert(kMaxDevices <= 32, "estop_hold_latched_slots_ has one bit per slot");
  std::array<std::array<double, rtc::kMaxDeviceChannels>, kMaxDevices> estop_hold_positions_{};
  std::array<int, kMaxDevices> estop_hold_num_channels_{};
  std::uint32_t estop_hold_latched_slots_{0};
  // The last value each (slot, channel) reported while written and finite —
  // the latch source for a channel that is a hole (or non-finite) on the
  // capture tick: the one reading known to be untrustworthy is not a hold
  // target. Refreshed every tick whether or not anything is held.
  std::array<std::array<double, rtc::kMaxDeviceChannels>, kMaxDevices> last_readable_positions_{};
  std::array<uint64_t, kMaxDevices> last_readable_mask_{};

  // ── Clear verification (issue #588, decisions Q2 · Q12 (a) · Q13) ─────────
  //
  // 0 = no window open. /rtc_cm/clear_estop sets a fresh non-zero token BEFORE
  // lowering the latch; the RT loop counts EstopVerifyWindowTicks() latch-down
  // ticks and then clears it with a compare-exchange against the token it
  // counted for. A value rather than a bool because the RT side decides "the
  // window has passed" and clears in two steps: a trigger + a new clear landing
  // in between must not have ITS window erased — the token changed, so the CAS
  // fails, and the changed token also restarts the count.
  std::atomic<std::uint32_t> estop_verify_token_{0};
  /// The last token whose window the RT loop ran to its end (#608). A window
  /// can also go away because a lifecycle transition dropped it, and the two
  /// look the same from `estop_verify_token_` alone — this is how the service
  /// tells "verified" from "gone". RT writer, service reader.
  std::atomic<std::uint32_t> estop_verified_token_{0};
  // Service thread only (the clear_estop callback group is MutuallyExclusive).
  std::uint32_t estop_verify_last_token_{0};
  // RT thread only.
  std::uint32_t estop_verify_counted_token_{0};
  std::uint64_t estop_verify_ticks_{0};
  static constexpr std::uint64_t kEstopVerifyProofTicks = 2;

  // ── Resolved per-device command type vs backend capability (issue #342) ───
  //
  // ValidateCommandTypePairing() judges the controller-global GetCommandType()
  // at configure. What the RT loop actually hands to WriteCommand is
  // `dout.command_type.value_or(output.command_type)` — a per-device override
  // the controller is free to pick each tick, which the configure gate cannot
  // see. That override went to the wire unchecked, so the defect #198 closed
  // (newton-metres reinterpreted as joint angles, and a 0 N·m "hold" that
  // commands the arm to its zero configuration) was reachable again through
  // it. The tick-path check below closes that, and it is the only place it
  // can be closed: the value does not exist before the tick.
  //
  // Cached because AcceptsCommandType is a configure-time call by contract.
  // CommandType has three values, so a slot's answer is three bits and the RT
  // test is a bit test — not a virtual call.
  //
  // The enumerator set lives here rather than in CacheSlotCommandTypeMasks so
  // the walk that BUILDS a mask and the screen that INDEXES into one read the
  // same list: a fourth CommandType that reached only one of them would either
  // silently never be cached or silently shift out of range.
  static constexpr std::array<rtc::CommandType, 3> kAllCommandTypes{
      rtc::CommandType::kPosition, rtc::CommandType::kTorque, rtc::CommandType::kPdFeedforward};
  static_assert(static_cast<unsigned>(rtc::CommandType::kPosition) == 0U &&
                    static_cast<unsigned>(rtc::CommandType::kTorque) == 1U &&
                    static_cast<unsigned>(rtc::CommandType::kPdFeedforward) == 2U,
                "CommandTypeBit indexes a bit position by enumerator value — the enumerators must "
                "stay contiguous from 0, or the cached mask and the RT-path screen disagree.");

  // Zero for any value outside the enumerator set, which fails every mask test
  // and is therefore fail-closed.
  //
  // The screen is not defensive decoration: on the tick path `ct` comes from
  // ControllerOutput, and ValidateControllerOutput checks the `valid` flag,
  // the counts and finiteness — never the mode selector. An out-of-tree
  // controller filling it from a message field or a reinterpreted buffer can
  // hand us a value the enum never named, and `1U << 200` is undefined
  // behaviour inside the RT tick, not merely a wrong answer. Values that
  // truncate away (>= 8) were already fail-closed; this makes the whole range
  // so, and the reason token falls through to CommandTypeToString's "unknown".
  static constexpr uint8_t CommandTypeBit(rtc::CommandType ct) noexcept {
    const auto value = static_cast<unsigned>(ct);
    return value < kAllCommandTypes.size() ? static_cast<uint8_t>(1U << value) : uint8_t{0};
  }

  std::array<uint8_t, kMaxDevices> slot_command_type_mask_{};

  // Whether a backend advertising `mask` can be handed `ct` without the wire
  // changing meaning.
  //
  // Not simply `mask & bit`: kPosition and kPdFeedforward put the SAME thing
  // in commands[] — a position target — and the feedforward overlay is an
  // additive channel a position-only backend just does not transmit. That is
  // the graceful fallback types.hpp documents and the shipped WBC→hand lane
  // relies on, so it must stay legal. kTorque is the one mode whose commands[]
  // carries a different physical quantity, which is exactly the substitution
  // #198 named as the hazard. So the tolerance is a property of the enum, not
  // an allow-list of today's backends: it holds for out-of-tree pairings too.
  [[nodiscard]] static constexpr bool CommandTypeIsHonoured(uint8_t mask,
                                                            rtc::CommandType ct) noexcept {
    if ((mask & CommandTypeBit(ct)) != 0U) {
      return true;
    }
    return ct == rtc::CommandType::kPdFeedforward &&
           (mask & CommandTypeBit(rtc::CommandType::kPosition)) != 0U;
  }

  // First offending device of a tick, or `Rejected() == false`.
  struct CommandTypeRejection {
    int device_idx{-1};
    int slot{-1};
    rtc::CommandType resolved{rtc::CommandType::kPosition};

    [[nodiscard]] constexpr bool Rejected() const noexcept { return device_idx >= 0; }
  };

  // Screens the resolved per-device command types of `out` against
  // slot_command_type_mask_. RT-safe: bounded loop, bit tests, no allocation,
  // no logging. Returns on the first offender — the reaction (discard the
  // whole output) is the same however many there are, matching
  // ValidateControllerOutput.
  [[nodiscard]] CommandTypeRejection FindUnhonouredCommandType(
      const rtc::ControllerOutput& out, const ControllerSlotMapping& mapping) const noexcept;

  // Formats one deferred operator line for `rej` into
  // command_type_reject_reason_, or counts the tick as suppressed when a line
  // is still queued or the interval has not elapsed. RT-safe: fixed buffer,
  // scalar/string-literal format, no allocation, no logging macro.
  void ReportUnhonouredCommandType(const rtc::RTControllerInterface& controller,
                                   const CommandTypeRejection& rej) noexcept;

  // Emits the queued line, if any, and re-arms the RT-side writer. DrainLog
  // calls it at the drain cadence; the lifecycle teardown paths call it before
  // dropping drain_timer_, which is the only reason a queued line would
  // otherwise survive into the next activation and be attributed to it.
  // Non-RT (log thread / lifecycle thread) — it is the one that logs.
  void FlushCommandTypeLog();

  std::atomic<uint64_t> rejected_command_type_count_{0};

  // Deferred log for the sub-escalation window. A rejection that clears before
  // invalid_output_estop_ticks_ never reaches TriggerGlobalEstop, so without
  // this the only trace is a counter — and the counter cannot say WHICH
  // controller put WHICH mode on WHICH group, which is the whole content of
  // an operator's fix.
  //
  // Same lane as the E-STOP reason / estop_log_pending_ rather than a throttled
  // macro: RCLCPP_*_THROTTLE keeps its window in a static at the macro's
  // expansion point, which is process-global and would make two nodes in one
  // process silence each other. The pending flag is a node member, so it does
  // not.
  //
  // The pending flag alone is NOT the rate limit, which an earlier version of
  // this comment claimed. DrainLog clears it every 10 ms, so a fault that
  // persists — and a mis-paired mode always does, it is a deployment fault —
  // re-formats on the next rejected tick and prints ~100 lines/second for as
  // long as the node runs. That is not bounded by the escalation either: after
  // the latch trips, validation and this check keep running by design and only
  // TriggerGlobalEstop is guarded, so the flood outlives the E-STOP. Hence a
  // deadline in loop_count_ ticks, which is a node member and so keeps the
  // property that made the pending flag preferable to THROTTLE. The first
  // offending tick is never the one dropped, and the suppressed count rides on
  // the next line so "persistent" is still distinguishable from "once".
  static constexpr double kCommandTypeLogIntervalSeconds = 1.0;
  // Wider than kEstopReasonBufferSize because this line names the controller
  // and the group, not just a reason token. snprintf truncates and
  // NUL-terminates regardless, so an over-long name costs detail, not safety.
  static constexpr std::size_t kCommandTypeReasonBufferSize = 192;
  std::array<char, kCommandTypeReasonBufferSize> command_type_reject_reason_{};
  std::atomic<bool> command_type_log_pending_{false};
  // Rate-derived like invalid_output_estop_ticks_; final once
  // DeclareAndLoadParameters has run.
  uint64_t command_type_log_interval_ticks_{
      static_cast<uint64_t>(kCommandTypeLogIntervalSeconds * rtc::kDefaultControlRateHz)};
  // RT-thread-only (written and read in ReportUnhonouredCommandType), so plain
  // scalars: the drain side never touches them.
  uint64_t command_type_log_next_tick_{0};
  uint64_t command_type_log_suppressed_{0};

  // Size of the fixed E-STOP reason buffer built on the RT path. Sized to fit
  // the longest reason this file formats, with room to spare; std::snprintf
  // truncates and NUL-terminates regardless, and TriggerGlobalEstop copies
  // into its own fixed buffer.
  static constexpr std::size_t kEstopReasonBufferSize = 64;

  // Fills hold_output_ from `state` and `cmd_type` (the active controller's
  // configured type, YAML-derived). Deliberately ignores every field of the
  // rejected output, including its per-device command_type override: reading
  // a mode selector out of the data that just failed validation would make
  // the check meaningless. RT-safe — fixed-size writes, no allocation, no
  // logging.
  //
  // Returns false when a device's measured positions are not all finite, in
  // which case that device is given a zero-length command instead of a
  // position built from garbage. The state's *counts* are trustworthy (the
  // read path bounds them), but its *values* are copied verbatim from the
  // backend, so the hold cannot assume them finite.
  [[nodiscard]] bool BuildHoldOutput(const rtc::ControllerState& state,
                                     rtc::CommandType cmd_type) noexcept;

  // The E-STOP form of BuildHoldOutput (issue #588): same shape and the same
  // false-means-incomplete contract, but each device commands its slot's
  // LATCHED position, capturing it on the slot's first substituted tick (see
  // estop_hold_positions_). RT thread only.
  [[nodiscard]] bool BuildLatchedHoldOutput(const rtc::ControllerState& state,
                                            rtc::CommandType cmd_type,
                                            const ControllerSlotMapping& mapping) noexcept;

  // Captures `slot`'s hold position from `dev` — per channel the measurement
  // if written and finite, else the last readable value, else (never read)
  // the cache value if finite. False, and nothing latched, when some channel
  // has no finite value at all. RT thread only.
  [[nodiscard]] bool CaptureEstopHold(std::size_t slot, const rtc::DeviceState& dev) noexcept;

  // Refreshes last_readable_* from this tick's state. RT thread only.
  void RecordReadablePositions(const rtc::ControllerState& state,
                               const ControllerSlotMapping& mapping) noexcept;

  // Advances the clear-verification window for this tick and reports whether
  // it is still open. Clears the token (and schedules the estop_status
  // publish) on the tick the window completes. RT thread only.
  [[nodiscard]] bool AdvanceEstopClearVerification(bool estopped) noexcept;

  // Common fill of one held device: `nc` channels at `positions`.
  static void FillHoldDevice(rtc::DeviceOutput& dout, const double* positions, std::size_t nc,
                             rtc::CommandType cmd_type) noexcept;

  // Drops every latch, reading and window. Lifecycle thread, RT joined only.
  void ResetEstopHoldState() noexcept;

  // Value /system/estop_status reports: latch up OR a clear still being
  // verified (decision Q13), so a refused clear never shows a false edge.
  [[nodiscard]] bool EstopStatusValue() const noexcept { return IsEstopHoldActive(); }
};
