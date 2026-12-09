// Shared test helpers for RtControllerNode unit tests (Tier 1).
//
// Defines the friend accessor `rtc::ControllerLifecycleTestAccess` (name fixed
// by the friend declaration in rt_controller_node.hpp:71) plus a reusable
// MockController. Included only by NEW test files (test_estop.cpp,
// test_device_target_callback.cpp). The pre-existing test_controller_lifecycle
// .cpp / test_switch_service.cpp keep their own inline copies — each gtest
// binary is a separate TU, so the redefinition is ODR-safe across executables.
#pragma once

#include "rtc_controller_manager/rt_controller_node.hpp"
#include <rtc_msgs/msg/robot_target.hpp>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <sys/eventfd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <vector>

namespace rtc {

// Minimal RTControllerInterface stub. Records lifecycle / E-STOP / target
// dispatch so tests can assert CM forwarding behaviour.
class MockController : public RTControllerInterface {
 public:
  explicit MockController(std::string name) : name_(std::move(name)) {}

  CallbackReturn on_activate(const rclcpp_lifecycle::State& prev) noexcept override {
    activate_count_.fetch_add(1, std::memory_order_relaxed);
    return RTControllerInterface::on_activate(prev);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& /*prev*/) noexcept override {
    deactivate_count_.fetch_add(1, std::memory_order_relaxed);
    return CallbackReturn::SUCCESS;
  }

  ControllerOutput Compute(const ControllerState& /*state*/) noexcept override {
    return ControllerOutput{};
  }

  void SetDeviceTarget(int device_idx, std::span<const double> target) noexcept override {
    last_target_slot_ = device_idx;
    last_target_.assign(target.begin(), target.end());
    set_target_count_.fetch_add(1, std::memory_order_relaxed);
  }

  std::string_view Name() const noexcept override { return name_; }

  void TriggerEstop() noexcept override {
    trigger_estop_count_.fetch_add(1, std::memory_order_relaxed);
  }

  void ClearEstop() noexcept override {
    clear_estop_count_.fetch_add(1, std::memory_order_relaxed);
  }

  void SetHandEstop(bool enabled) noexcept override {
    hand_estop_.store(enabled, std::memory_order_relaxed);
    set_hand_estop_count_.fetch_add(1, std::memory_order_relaxed);
  }

  int ActivateCount() const { return activate_count_.load(std::memory_order_relaxed); }

  int DeactivateCount() const { return deactivate_count_.load(std::memory_order_relaxed); }

  int TriggerEstopCount() const { return trigger_estop_count_.load(std::memory_order_relaxed); }

  int ClearEstopCount() const { return clear_estop_count_.load(std::memory_order_relaxed); }

  int SetHandEstopCount() const { return set_hand_estop_count_.load(std::memory_order_relaxed); }

  bool HandEstop() const { return hand_estop_.load(std::memory_order_relaxed); }

  int SetTargetCount() const { return set_target_count_.load(std::memory_order_relaxed); }

  int LastTargetSlot() const { return last_target_slot_; }

  const std::vector<double>& LastTarget() const { return last_target_; }

 private:
  std::string name_;
  std::atomic<int> activate_count_{0};
  std::atomic<int> deactivate_count_{0};
  std::atomic<int> trigger_estop_count_{0};
  std::atomic<int> clear_estop_count_{0};
  std::atomic<int> set_hand_estop_count_{0};
  std::atomic<int> set_target_count_{0};
  std::atomic<bool> hand_estop_{false};
  int last_target_slot_{-1};
  std::vector<double> last_target_;
};

// Friend accessor — lives in rtc:: to match the friend declaration. Provides
// the private-member injection / call wrappers used by Tier 1 tests.
class ControllerLifecycleTestAccess {
 public:
  // Re-exported because the enum is private on the node and only a friend can
  // name it. Tests spell it ControllerLifecycleTestAccess::EstopClearOutcome.
  using EstopClearOutcome = RtControllerNode::EstopClearOutcome;

  static void InjectControllers(RtControllerNode& node,
                                std::vector<std::unique_ptr<RTControllerInterface>> ctrls,
                                const std::vector<std::string>& types) {
    node.controllers_ = std::move(ctrls);
    node.controller_states_ = std::vector<std::atomic<int>>(node.controllers_.size());
    node.controller_topic_configs_.assign(node.controllers_.size(), {});
    node.controller_slot_mappings_.assign(node.controllers_.size(), {});
    node.controller_name_to_idx_.clear();
    node.controller_types_.clear();
    for (std::size_t i = 0; i < node.controllers_.size(); ++i) {
      const std::string type = i < types.size() ? types[i] : "";
      // Mirror production (rt_controller_node_params.cpp): controller_name_to_idx_
      // is ONE namespace holding both Name() and config_key, and
      // switch_controller / initial_controller resolve through either. Injecting
      // only Name() left every fixture-driven test blind to the config_key half
      // — deleting the production config_key insert kept the whole suite green
      // (issue #205 B-2). `types` is the injected stand-in for config_key.
      node.controller_name_to_idx_[std::string(node.controllers_[i]->Name())] = static_cast<int>(i);
      if (!type.empty()) {
        node.controller_name_to_idx_[type] = static_cast<int>(i);
      }
      node.controller_types_.push_back(type);
    }
    // What bring-up does last: the observers follow the controllers.
    node.RebuildStandbyObservers();
  }

  static std::size_t StandbyObserverCount(const RtControllerNode& node) {
    return node.standby_observers_.size();
  }

  static void SetTakeoverTimeout(RtControllerNode& node, double seconds) {
    node.switch_takeover_timeout_sec_ = seconds;
  }

  static bool IsNrtPublishRunning(const RtControllerNode& node) {
    return node.nrt_publish_running_.load(std::memory_order_acquire);
  }

  static void SetActiveIdx(RtControllerNode& node, int idx) {
    node.active_controller_idx_.store(idx, std::memory_order_release);
  }

  // ── System model config (URDF / Extended-URDF closure resolution) ───────────
  // Exposes the closure sidecar path that DeclareAndLoadParameters resolved, so
  // tests can assert the Extended-URDF branch behaviour (set when a sidecar
  // exists, empty when missing/disabled) independent of which URDF source
  // branch — top-level or devices-fallback — won.
  static std::string GetResolvedClosureYamlPath(const RtControllerNode& node) {
    return node.system_model_config_.closure_yaml_path;
  }

  // ── Timing CSV loggers (#932) ───────────────────────────────────────────
  // Whether each per-tick timing CSV is open right now. A reconfigure must
  // leave both open again, and a teardown must leave both closed.
  static bool CmTimingLogOpen(const RtControllerNode& node) {
    return node.cm_timing_logger_.IsOpen();
  }

  static bool RtCallbackTimingLogOpen(const RtControllerNode& node) {
    return node.rt_callback_timing_logger_.IsOpen();
  }

  // ── Drain lane teardown (#935) ──────────────────────────────────────────
  // The lock DrainLog() runs under, taken from a test thread so a lifecycle
  // callback on another thread can be caught mid-teardown.
  [[nodiscard]] static std::unique_lock<std::mutex> LockDrainLane(RtControllerNode& node) {
    return std::unique_lock<std::mutex>(node.drain_mutex_);
  }

  // What CreateTimers() does once a configure has rebuilt what a pass reads —
  // for a test that rebuilds it by hand after a teardown shut the lane.
  static void ArmDrainLane(RtControllerNode& node) {
    const std::lock_guard<std::mutex> lock(node.drain_mutex_);
    node.drain_armed_ = true;
  }

  // A weak handle, so a test can see the timer go from another thread without
  // reading the member that thread resets.
  static std::weak_ptr<rclcpp::TimerBase> DrainTimer(const RtControllerNode& node) {
    return node.drain_timer_;
  }

  // Queues one CM-lane sample as the RT loop would, for a test with no loop.
  static bool PushCmTimingSample(RtControllerNode& node) {
    return node.cm_timing_producer_.Push(rtc::RtTickTimingPayload{});
  }

  // ── E-STOP ────────────────────────────────────────────────────────────────
  // estop_pub_ is a plain (non-lifecycle) publisher, so PublishEstopStatus()
  // works without driving on_activate.
  static void EnsureEstopPublisher(RtControllerNode& node) {
    if (!node.estop_pub_) {
      node.estop_pub_ = node.create_publisher<std_msgs::msg::Bool>("/rtc_cm/estop", 1);
    }
  }

  static bool HasEstopPublisher(const RtControllerNode& node) { return node.estop_pub_ != nullptr; }

  static void CallTriggerEstop(RtControllerNode& node, std::string_view reason) {
    static_cast<void>(node.TriggerGlobalEstop(reason));
  }

  // Returns the outcome (issue #288) — a test that only wants the side effects
  // may still discard it, but "was the clear refused?" is now an answer the
  // node gives rather than one inferred from the latch afterwards.
  static RtControllerNode::EstopClearOutcome CallClearEstop(RtControllerNode& node) {
    return node.ClearGlobalEstop();
  }

  static std::uint64_t GetEstopTriggerRequestCount(const RtControllerNode& node) {
    return node.EstopTriggerRequestCount();
  }

  static std::string GetGlobalEstopReason(const RtControllerNode& node) {
    return node.GlobalEstopReason();
  }

  // FlushEstopLog() as a DrainLog() pass runs it: under the drain lock.
  static void CallFlushEstopLog(RtControllerNode& node) {
    const std::lock_guard<std::mutex> lock(node.drain_mutex_);
    node.FlushEstopLog();
  }

  static bool IsEstopped(const RtControllerNode& node) { return node.IsGlobalEstopped(); }

  // Completed control ticks (gate-idle ticks excluded) — the sim-sync
  // barrier tests count steps with it (issue #566).
  static std::uint64_t RtTickCount(const RtControllerNode& node) { return node.RtTickCount(); }

  static std::uint64_t SimSlowSteps(const RtControllerNode& node) {
    return node.sim_slow_steps_.load(std::memory_order_relaxed);
  }

  static std::uint32_t SimSlowMask(const RtControllerNode& node) {
    return node.sim_slow_mask_.load(std::memory_order_relaxed);
  }

  static std::uint32_t SimMissingMask(const RtControllerNode& node) {
    return node.sim_missing_mask_.load(std::memory_order_acquire);
  }

  // The same seqlock read as GetGlobalEstopReason since #935 — the raw buffer
  // it used to copy is gone. Kept for the tests written against it.
  static std::string GetEstopReason(const RtControllerNode& node) {
    return GetGlobalEstopReason(node);
  }

  static bool GetEstopLogPending(const RtControllerNode& node) {
    return node.estop_log_pending_.load(std::memory_order_acquire);
  }

  // ── E-STOP status publish deferral (issue #198 Phase 3) ────────────────────
  // TriggerGlobalEstop / ClearGlobalEstop are reachable from the RT loop, so
  // they raise this instead of publishing; DrainLog (or FlushEstopStatus on
  // the lifecycle teardown paths) does the publish.
  static bool GetEstopStatusPending(const RtControllerNode& node) {
    return node.estop_status_pending_.load(std::memory_order_acquire);
  }

  static void CallFlushEstopStatus(RtControllerNode& node) { node.FlushEstopStatus(); }

  static uint64_t GetEstopSubstitutedOutputCount(const RtControllerNode& node) {
    return node.EstopSubstitutedOutputCount();
  }

  // ── ControllerOutput validation counters (issue #196 Phase 4) ─────────────
  // Test-only observability. Kept behind the friend rather than on the public
  // API: these are internal fault tallies, not part of the node's contract
  // with any runtime caller.
  static uint64_t GetRejectedOutputCount(const RtControllerNode& node) {
    return node.RejectedOutputCount();
  }

  static uint64_t GetConsecutiveRejectedOutputCount(const RtControllerNode& node) {
    return node.ConsecutiveRejectedOutputCount();
  }

  static uint64_t GetOutputRejectEstopTicks(const RtControllerNode& node) {
    return node.OutputRejectEstopTicks();
  }

  // Resolved per-device command type vs backend capability (issue #342). Its
  // own tally, because the guard emits the same hold as the two above.
  static uint64_t GetRejectedCommandTypeCount(const RtControllerNode& node) {
    return node.RejectedCommandTypeCount();
  }

  static uint8_t GetSlotCommandTypeMask(const RtControllerNode& node, std::size_t slot) {
    return node.slot_command_type_mask_[slot];
  }

  // Reprint interval of the deferred line, in RT ticks. Rate-derived, so a
  // test that pins a number instead would be pinning the control_rate it
  // happened to build the node with.
  static uint64_t GetCommandTypeLogIntervalTicks(const RtControllerNode& node) {
    return node.command_type_log_interval_ticks_;
  }

  // The deferred operator line, read without installing a process-global log
  // handler (which is what the #198 gate binary needs a whole TU of its own
  // for). The buffer's content is the load-bearing half — it is the only place
  // that names the controller, group and mode.
  //
  // Only sound while the pending flag reads true: that is exactly the interval
  // in which the RT side is barred from writing this buffer. Callers that read
  // it with the loop free-running and the flag down are racing the next
  // snprintf.
  static std::string GetCommandTypeRejectReason(const RtControllerNode& node) {
    return std::string(node.command_type_reject_reason_.data());
  }

  static bool GetCommandTypeLogPending(const RtControllerNode& node) {
    return node.command_type_log_pending_.load(std::memory_order_acquire);
  }

  static void ClearEstopLogPending(RtControllerNode& node) {
    node.estop_log_pending_.store(false, std::memory_order_release);
  }

  // ── Device-timeout watchdog ────────────────────────────────────────────────
  // Registers a watched device group bound to `slot`. Liveness comes from the
  // backend installed at that slot (see InjectBackend) — there is no CM-side
  // timestamp to stage any more.
  static void AddDeviceTimeout(RtControllerNode& node, const std::string& group,
                               std::chrono::milliseconds timeout, int slot) {
    node.device_timeouts_.emplace_back();
    auto& e = node.device_timeouts_.back();
    e.group_name = group;
    e.timeout = timeout;
    e.slot = slot;
  }

  static void InjectBackend(RtControllerNode& node, std::size_t slot,
                            std::unique_ptr<DeviceBackend> backend) {
    node.backends_[slot] = std::move(backend);
  }

  static bool CallDeviceLive(const RtControllerNode& node, std::size_t idx,
                             std::chrono::steady_clock::time_point now) {
    return node.DeviceLive(node.device_timeouts_[idx], now);
  }

  static int CallFirstUnreadyDevice(const RtControllerNode& node,
                                    std::chrono::steady_clock::time_point now) {
    return node.FirstUnreadyDevice(now);
  }

  static std::uint32_t GetWatchdogCheckDivisor(const RtControllerNode& node) {
    return node.watchdog_check_divisor_;
  }

  static double WatchdogCheckHz() { return RtControllerNode::kWatchdogCheckHz; }

  static void CallCheckTimeouts(RtControllerNode& node) { node.CheckTimeouts(); }

  static void InjectDeviceNameConfigs(RtControllerNode& node,
                                      std::map<std::string, DeviceNameConfig> configs) {
    node.device_name_configs_ = std::move(configs);
  }

  // ── Device-backend creation (CreateDeviceBackends / PropagateCapabilities) ──
  static void EnsureRtCallbackGroup(RtControllerNode& node) {
    if (!node.cb_group_rt_callback_) {
      node.cb_group_rt_callback_ =
          node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }
  }

  static void SetGroupSlotMap(RtControllerNode& node, std::map<std::string, int> m) {
    node.group_slot_map_ = std::move(m);
  }

  static void CallCreateDeviceBackends(RtControllerNode& node) { node.CreateDeviceBackends(); }

  // Bring the services online without driving the full lifecycle.
  // CreateServices() requires cb_group_nrt_callback_ to be bound first.
  static void BringServicesOnline(RtControllerNode& node) {
    if (!node.cb_group_nrt_callback_) {
      node.cb_group_nrt_callback_ =
          node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }
    // The switch helper publishes the active name unconditionally, and a
    // fixture that never ran on_configure has no publisher for it.
    if (!node.active_ctrl_name_pub_) {
      node.active_ctrl_name_pub_ =
          node.create_publisher<std_msgs::msg::String>("/rtc_cm/active_controller_name", 1);
    }
    node.CreateServices();
  }

  static void CallPropagateCapabilities(RtControllerNode& node) {
    node.PropagateCapabilitiesIntoMappings();
  }

  // Inject one controller slot mapping (num_groups=1, slots[0]=slot0) so the
  // PropagateCapabilitiesIntoMappings inner loop has work to patch.
  static void AddControllerSlotMapping(RtControllerNode& node, int slot0) {
    RtControllerNode::ControllerSlotMapping m;
    m.num_groups = 1;
    m.slots[0] = slot0;
    node.controller_slot_mappings_.push_back(m);
  }

  static std::uint16_t GetSlotCapability(const RtControllerNode& node, std::size_t slot) {
    return slot < node.slot_to_capability_.size() ? node.slot_to_capability_[slot]
                                                  : std::uint16_t{0};
  }

  static std::uint16_t GetMappingCapability(const RtControllerNode& node, std::size_t ctrl_idx,
                                            std::size_t group_idx) {
    return node.controller_slot_mappings_[ctrl_idx].capabilities[group_idx];
  }

  // Number of controllers the bring-up registered. Zero after a refused
  // configure (issue #196 fail-closed): nothing is left as an active or
  // switch candidate.
  static std::size_t GetControllerCount(const RtControllerNode& node) {
    return node.controllers_.size();
  }

  // The switch_controller / initial_controller namespace, exposed so a test can
  // assert that a name maps to the index of the controller that OWNS it. The
  // values index controllers_, which is not the registry entry order once an
  // entry can be skipped (ControllerEntry::config_required).
  static const std::unordered_map<std::string, int>& GetNameToIdx(const RtControllerNode& node) {
    return node.controller_name_to_idx_;
  }

  // ── Teardown eventfd ordering (issue #224) ────────────────────────────────
  // The state-ready callback writes these two fds, so they must outlive the
  // backends that own the subscriptions dispatching it. Exposed read-only (and
  // as a standalone opener) so a test can observe the fd from inside a
  // backend's destructor without driving a full on_configure.
  static int GetNrtPublishEventfd(const RtControllerNode& node) {
    return node.nrt_publish_eventfd_.load(std::memory_order_acquire);
  }

  static int GetSimWakeEventfd(const RtControllerNode& node) {
    return node.sim_wake_eventfd_.load(std::memory_order_acquire);
  }

  // ── Per-tick timing payload (issue #222) ──────────────────────────────────
  // Drains what the RT loop pushed, so a test can assert on the phase split a
  // live tick produced rather than on the stamping calls in isolation.
  static std::vector<rtc::RtTickTimingSample> DrainTimingSamples(RtControllerNode& node) {
    std::vector<rtc::RtTickTimingSample> out;
    node.cm_timing_producer_.Drain([&out](const rtc::RtTickTimingSample& s) { out.push_back(s); });
    return out;
  }

  // Opens both fds exactly as on_configure does. Returns false if either
  // eventfd() call failed, so a test can report that rather than assert on a
  // sentinel it never actually installed.
  [[nodiscard]] static bool OpenTeardownEventfds(RtControllerNode& node) {
    const int nrt_fd = ::eventfd(0, EFD_NONBLOCK);
    const int sim_fd = ::eventfd(0, EFD_NONBLOCK);
    node.nrt_publish_eventfd_.store(nrt_fd, std::memory_order_release);
    node.sim_wake_eventfd_.store(sim_fd, std::memory_order_release);
    return nrt_fd >= 0 && sim_fd >= 0;
  }

  static DeviceBackend* GetBackend(RtControllerNode& node, std::size_t slot) {
    return slot < static_cast<std::size_t>(RtControllerNode::kMaxDevices)
               ? node.backends_[slot].get()
               : nullptr;
  }

  // ── Read-only views for the full-pipeline tests (on_configure-driven) ──────
  static const std::map<std::string, DeviceNameConfig>& GetDeviceNameConfigs(
      const RtControllerNode& node) {
    return node.device_name_configs_;
  }

  static const rtc_urdf_bridge::ModelConfig& GetSystemModelConfig(const RtControllerNode& node) {
    return node.system_model_config_;
  }

  static void SetSlotSensorLayout(RtControllerNode& node, std::size_t slot,
                                  const DeviceSensorLayout& layout) {
    if (node.slot_to_sensor_layout_.size() <= slot) {
      node.slot_to_sensor_layout_.resize(slot + 1);
    }
    node.slot_to_sensor_layout_[slot] = layout;
  }

  static std::optional<DeviceSensorLayout> GetSlotSensorLayout(const RtControllerNode& node,
                                                               std::size_t slot) {
    return slot < node.slot_to_sensor_layout_.size() ? node.slot_to_sensor_layout_[slot]
                                                     : std::nullopt;
  }

  static int GetActiveIdx(const RtControllerNode& node) {
    return node.active_controller_idx_.load(std::memory_order_acquire);
  }

  static std::size_t GetDeviceTimeoutCount(const RtControllerNode& node) {
    return node.device_timeouts_.size();
  }

  static int MaxDevices() { return RtControllerNode::kMaxDevices; }

  static void CallCreateDigitalTwinPublishers(RtControllerNode& node) {
    node.CreateDigitalTwinPublishers();
  }

  // ── Slot-mapping build guards (issue #198 comment 16) ─────────────────────
  // Both refusals defend inputs the controller-interface parser currently
  // makes impossible, so they cannot be reached through YAML. Driving the
  // build directly with a hand-built TopicConfig is the only way to prove the
  // guards actually fire rather than being decorative.
  static void SetTopicConfigForController(RtControllerNode& node, std::size_t ctrl_idx,
                                          rtc::TopicConfig tc) {
    node.controller_topic_configs_[ctrl_idx] = std::move(tc);
  }

  static void SetGroupSlot(RtControllerNode& node, const std::string& group, int slot) {
    node.group_slot_map_[group] = slot;
  }

  static void ClearGroupSlots(RtControllerNode& node) { node.group_slot_map_.clear(); }

  static bool CallBuildControllerSlotMappings(RtControllerNode& node) {
    return node.BuildControllerSlotMappings();
  }

  static int GetMappedSlot(const RtControllerNode& node, std::size_t ctrl_idx,
                           std::size_t group_idx) {
    return node.controller_slot_mappings_[ctrl_idx].slots[group_idx];
  }

  static int GetMappedGroupCount(const RtControllerNode& node, std::size_t ctrl_idx) {
    return node.controller_slot_mappings_[ctrl_idx].num_groups;
  }

  static int MaxSlots() { return RtControllerNode::ControllerSlotMapping::kMaxSlots; }

  // ── Digital-twin lane (issue #198 Phase 2) ──────────────────────────────────
  // The state-lane callback only raises the dirty bit; DrainDigitalTwin runs
  // on the nrt_publish thread. Tests drive the drain by hand so the split is
  // observable without racing a live thread.
  static bool IsDigitalTwinDirty(const RtControllerNode& node, int slot) {
    return node.dt_dirty_[static_cast<std::size_t>(slot)].load(std::memory_order_acquire);
  }

  static bool CallDrainDigitalTwin(RtControllerNode& node) { return node.DrainDigitalTwin(); }

  static bool HasDigitalTwinPublisher(const RtControllerNode& node, int slot) {
    return node.digital_twin_by_slot_[static_cast<std::size_t>(slot)].publisher != nullptr;
  }

  // The drain skips non-activated publishers (a state message can land before
  // on_activate). Fixtures that never reach the Active state flip them here.
  static void ActivateDigitalTwinPublishers(RtControllerNode& node) {
    for (auto& entry : node.digital_twin_by_slot_) {
      if (entry.publisher) {
        entry.publisher->on_activate();
      }
    }
  }

  // ── Log drain (DrainLog) ────────────────────────────────────────────────────
  static void CallDrainLog(RtControllerNode& node) { node.DrainLog(); }

  // ── Timing summary window (#935) ────────────────────────────────────────────
  // One Compute() sample of `us` into the window the RT loop is filling.
  static void RecordComputeSample(RtControllerNode& node, double us) {
    node.timing_profilers_[node.timing_profiler_active_.load()].UpdateTotal(us);
  }

  // What ControlLoop() does every kTimingSummaryInterval ticks.
  static void CallMarkTimingWindowBoundary(RtControllerNode& node) {
    node.MarkTimingWindowBoundary();
  }

  // Samples in the window the RT loop is filling now.
  static std::uint64_t ActiveTimingWindowCount(const RtControllerNode& node) {
    return node.timing_profilers_[node.timing_profiler_active_.load()].GetStats().count;
  }

  // ── Hand-driven ticks (issue #588) ──────────────────────────────────────────
  // One production ControlLoop() on the calling thread — no RT thread, so a
  // test decides exactly what each tick reads and can assert on every write.
  static void Tick(RtControllerNode& node) { node.ControlLoop(); }

  // What on_configure leaves behind once the backends exist. Without it every
  // slot's command-type mask is empty and every output is rejected.
  static void CacheCommandTypeMasks(RtControllerNode& node) { node.CacheSlotCommandTypeMasks(); }

  // Controller `ctrl_idx` claims `groups` in that order, device i → slot
  // slots[i]. Mirrors what BuildControllerSlotMappings derives from YAML.
  static void HostGroups(RtControllerNode& node, std::size_t ctrl_idx,
                         const std::vector<std::string>& groups, const std::vector<int>& slots) {
    rtc::TopicConfig tc;
    RtControllerNode::ControllerSlotMapping mapping;
    for (std::size_t i = 0; i < groups.size(); ++i) {
      tc[groups[i]];
      mapping.slots[i] = slots[i];
    }
    mapping.num_groups = static_cast<int>(groups.size());
    node.controller_topic_configs_[ctrl_idx] = std::move(tc);
    node.controller_slot_mappings_[ctrl_idx] = mapping;
  }

  // ── Clear verification (issue #588) ─────────────────────────────────────────
  static std::uint32_t BeginClearVerification(RtControllerNode& node) {
    return node.BeginEstopClearVerification();
  }

  static bool IsClearVerifying(const RtControllerNode& node) {
    return node.IsEstopClearVerifying();
  }

  static bool EstopStatusValue(const RtControllerNode& node) { return node.EstopStatusValue(); }

  static bool IsHoldActive(const RtControllerNode& node) { return node.IsEstopHoldActive(); }

  static std::chrono::microseconds GetControlPeriod(const RtControllerNode& node) {
    return node.ControlPeriod();
  }

  static std::uint64_t GetEstopVerifyHeldOutputCount(const RtControllerNode& node) {
    return node.EstopVerifyHeldOutputCount();
  }

  static std::uint64_t VerifyWindowTicks(const RtControllerNode& node) {
    return node.EstopVerifyWindowTicks();
  }

  static bool CallSwitch(RtControllerNode& node, const std::string& name, std::string& message) {
    return node.SwitchActiveController(name, message);
  }

  // The real /system/estop_status publisher (QoS included), not the
  // EnsureEstopPublisher stand-in.
  static void CallCreateFixedSafetyPublishers(RtControllerNode& node) {
    node.CreateFixedSafetyPublishers();
  }

  static void MarkActive(RtControllerNode& node, int idx) {
    node.active_controller_idx_.store(idx, std::memory_order_release);
    node.controller_states_[static_cast<std::size_t>(idx)].store(1, std::memory_order_release);
  }

  // ── Operator E-STOP · estop_on_clear ──────────────────────────────────────
  using EstopOnClear = RtControllerNode::EstopOnClear;
  // The two reasons the services latch with, re-exported for the same reason
  // as the enum above.
  static constexpr std::string_view kOperatorEstopReason = RtControllerNode::kOperatorEstopReason;
  static constexpr std::string_view kPostClearSwitchFailedReason =
      RtControllerNode::kPostClearSwitchFailedReason;

  // The CAS result the operator service reports.
  static bool CallTriggerEstopRaised(RtControllerNode& node, std::string_view reason) {
    return node.TriggerGlobalEstop(reason);
  }

  // What DeclareAndLoadParameters leaves behind for the clear service.
  static void SetEstopOnClear(RtControllerNode& node, EstopOnClear policy) {
    node.estop_on_clear_ = policy;
  }

  static void SetInitialControllerIdx(RtControllerNode& node, int idx) {
    node.initial_controller_idx_ = idx;
  }

  // The policy step on its own, for the states the service cannot be made to
  // reach deterministically (a re-latch between the verification and the switch).
  static void CallApplyEstopOnClearPolicy(RtControllerNode& node, bool& ok, std::string& message) {
    node.ApplyEstopOnClearPolicy(ok, message);
  }

  static int GetControllerState(const RtControllerNode& node, std::size_t idx) {
    return node.controller_states_[idx].load(std::memory_order_acquire);
  }
};

}  // namespace rtc
