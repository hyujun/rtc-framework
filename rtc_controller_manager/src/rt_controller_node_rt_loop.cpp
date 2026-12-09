// ── RT control loop, timeout watchdog, log drain ──────────────────────
#include "rtc_controller_manager/rt_controller_node.hpp"
#include <rtc_base/threading/thread_utils.hpp>
#include <rtc_base/tracing/trace_scope.hpp>

#include <poll.h>         // poll (sim-sync wake wait)
#include <sys/eventfd.h>  // eventfd_write / eventfd_read
#include <time.h>         // clock_nanosleep, clock_gettime, CLOCK_MONOTONIC, TIMER_ABSTIME

#include <algorithm>  // std::min
#include <array>
#include <cmath>  // std::abs
#include <cstddef>
#include <cstdio>  // std::snprintf
#include <optional>
#include <string>

namespace urtc = rtc;

namespace {

// Bound a runtime channel/group count against the fixed array capacity that
// backs it before the count is used as a copy length.
//
// Both producers of these counts are out-of-tree contracts: DeviceBackend
// implementations fill DeviceStateCache, and controller Compute() fills
// ControllerOutput. A faulty producer reporting a negative count turns into a
// huge length on the size_t cast, and one past the capacity walks off the end
// of the fixed std::array — either way copy_n runs out of bounds on the RT
// thread (same defect class as issue #172). Clamping is branch-only: no
// allocation, no logging, no throw, so it is safe on the tick path.
[[nodiscard]] constexpr std::size_t BoundedCount(int count, int capacity) noexcept {
  if (count <= 0) {
    return 0;
  }
  return static_cast<std::size_t>(count < capacity ? count : capacity);
}

}  // namespace

// ── Hold command for a rejected ControllerOutput ─────────────────────────────
namespace {

// Top-level fields every hold shares. The resolved type is stamped once at the
// top level and every device is left inheriting it (command_type == nullopt).
// Per-device overrides exist for mixed-mode controllers, but reconstructing
// that mix would require trusting the rejected output — a hold is uniform by
// design.
void BeginHold(urtc::ControllerOutput& out, urtc::CommandType cmd_type, std::size_t nd) noexcept {
  out.valid = true;
  out.command_type = cmd_type;
  out.num_devices = static_cast<int>(nd);
}

// Shared lanes are cleared rather than carried over: a pose left from an
// earlier tick would be republished as if it were current.
void ClearSharedHoldLanes(urtc::ControllerOutput& out) noexcept {
  out.actual_task_positions.fill(0.0);
  out.task_goal_positions.fill(0.0);
  out.trajectory_task_positions.fill(0.0);
  out.trajectory_task_velocities.fill(0.0);
  out.arm_tip_pose_valid = false;
  out.virtual_tcp_pose_valid = false;
  out.task_link_pose_valid.fill(false);
}

// A device the hold has no honest position for: zero channels, which the
// WriteCommand dispatch turns into WriteSafeCommand().
void SilenceHoldDevice(urtc::DeviceOutput& dout) noexcept {
  dout.num_channels = 0;
  dout.command_type.reset();
  dout.goal_type = urtc::GoalType::kJoint;
}

}  // namespace

void RtControllerNode::FillHoldDevice(urtc::DeviceOutput& dout, const double* positions,
                                      std::size_t nc, urtc::CommandType cmd_type) noexcept {
  dout.num_channels = static_cast<int>(nc);
  dout.command_type.reset();
  dout.goal_type = urtc::GoalType::kJoint;
  // Only [0, nc) is written each tick — the snapshot fill copies exactly
  // that many entries, so entries past nc are never read and re-zeroing the
  // whole 64-wide array on every held tick would be wasted RT budget.
  for (std::size_t c = 0; c < nc; ++c) {
    const double held = positions[c];
    // kPosition / kPdFeedforward servo to where the joint already is, which
    // is a true stop. kTorque has no such command: the CM carries no dynamic
    // model, so it cannot synthesise a gravity-compensating torque and 0 N·m
    // is the only value it can honestly emit. That means a torque-mode arm
    // sags under gravity for up to kOutputRejectEstopSeconds before the
    // E-STOP escalation lands.
    //
    // That window is NOT tunable — kOutputRejectEstopSeconds is a
    // compile-time constant with no YAML knob, and above the tick floor a
    // higher control_rate leaves the wall-clock window unchanged. An earlier
    // version of this comment told torque configurations to "tune that window
    // down", which pointed at a knob that does not exist. What exists is the
    // configure-time advisory in ValidateCommandTypePairing() (issue #339):
    // the exposure is reported, not silently inherited. Making it tunable
    // would change when the latch trips and is therefore an E-8 decision, not
    // a comment fix.
    dout.commands[c] = (cmd_type == urtc::CommandType::kTorque) ? 0.0 : held;
    // Position-semantics telemetry stays position-valued in every mode so
    // the GUI/log lanes show where the hold is parked, not a 0 that would
    // read as "commanded to origin".
    dout.goal_positions[c] = held;
    dout.target_positions[c] = held;
    dout.trajectory_positions[c] = held;
    dout.target_velocities[c] = 0.0;
    dout.trajectory_velocities[c] = 0.0;
    dout.feedforward[c] = 0.0;
  }
}

bool RtControllerNode::BuildHoldOutput(const urtc::ControllerState& state,
                                       urtc::CommandType cmd_type) noexcept {
  bool complete = true;
  const auto nd = BoundedCount(state.num_devices, urtc::ControllerOutput::kMaxDevices);
  BeginHold(hold_output_, cmd_type, nd);
  for (std::size_t i = 0; i < nd; ++i) {
    const auto& dstate = state.devices[i];
    auto& dout = hold_output_.devices[i];
    const auto nc = BoundedCount(dstate.num_channels, urtc::kMaxDeviceChannels);

    // The hold is only as trustworthy as the state it is built from, and the
    // device read path bounds counts but copies the position doubles verbatim
    // — a backend publishing a non-finite position would otherwise make this
    // function emit the very thing the validator just rejected
    // (kNonFiniteCommand). There is no honest substitute for an unknown joint
    // position: 0.0 would command the joint to its origin. So the device is
    // dropped to a zero-length command (every backend treats that as "no
    // update") and the caller is told the hold is incomplete, which escalates
    // immediately rather than waiting out the consecutive-reject window.
    bool device_finite = true;
    for (std::size_t c = 0; c < nc; ++c) {
      if (!std::isfinite(dstate.positions[c])) {
        device_finite = false;
        break;
      }
    }
    if (!device_finite) {
      SilenceHoldDevice(dout);
      complete = false;
      continue;
    }
    FillHoldDevice(dout, dstate.positions.data(), nc, cmd_type);
  }
  ClearSharedHoldLanes(hold_output_);
  return complete;
}

// ── E-STOP hold latch (issue #588) ──────────────────────────────────────────
void RtControllerNode::RecordReadablePositions(const urtc::ControllerState& state,
                                               const ControllerSlotMapping& mapping) noexcept {
  const int nd = std::min(
      {state.num_devices, mapping.num_groups, static_cast<int>(ControllerSlotMapping::kMaxSlots)});
  for (int di = 0; di < nd; ++di) {
    const int slot = mapping.slots[static_cast<std::size_t>(di)];
    const auto& dev = state.devices[static_cast<std::size_t>(di)];
    if (slot < 0 || slot >= kMaxDevices || !dev.valid) {
      continue;
    }
    const auto uslot = static_cast<std::size_t>(slot);
    const auto nc = BoundedCount(dev.num_channels, urtc::kMaxDeviceChannels);
    for (std::size_t c = 0; c < nc; ++c) {
      if (((dev.hole_mask >> c) & 1U) == 0U && std::isfinite(dev.positions[c])) {
        last_readable_positions_[uslot][c] = dev.positions[c];
        last_readable_mask_[uslot] |= std::uint64_t{1} << c;
      }
    }
  }
}

bool RtControllerNode::CaptureEstopHold(std::size_t slot, const urtc::DeviceState& dev) noexcept {
  const auto nc = BoundedCount(dev.num_channels, urtc::kMaxDeviceChannels);
  auto& held = estop_hold_positions_[slot];
  for (std::size_t c = 0; c < nc; ++c) {
    const bool written = ((dev.hole_mask >> c) & 1U) == 0U;
    const double measured = dev.positions[c];
    if (written && std::isfinite(measured)) {
      held[c] = measured;
    } else if (((last_readable_mask_[slot] >> c) & 1U) != 0U) {
      // Unreadable NOW: the one value known to be untrustworthy is not a hold
      // target, so hold at the last reading instead (6bbc4d22's rule).
      held[c] = last_readable_positions_[slot][c];
    } else if (std::isfinite(measured)) {
      // Never read on this slot — the cache value is the only position there
      // is, and it is what the per-tick hold commanded before the latch. A
      // reorder map's permanently unmatched channels land here every time, so
      // silencing the whole device instead would make every E-STOP worse for
      // it than it was.
      held[c] = measured;
    } else {
      return false;  // no finite value of any kind — nothing honest to hold
    }
  }
  estop_hold_num_channels_[slot] = static_cast<int>(nc);
  estop_hold_latched_slots_ |= std::uint32_t{1} << slot;
  return true;
}

bool RtControllerNode::BuildLatchedHoldOutput(const urtc::ControllerState& state,
                                              urtc::CommandType cmd_type,
                                              const ControllerSlotMapping& mapping) noexcept {
  bool complete = true;
  const auto nd = BoundedCount(state.num_devices, urtc::ControllerOutput::kMaxDevices);
  BeginHold(hold_output_, cmd_type, nd);
  for (std::size_t i = 0; i < nd; ++i) {
    auto& dout = hold_output_.devices[i];
    const int slot = i < static_cast<std::size_t>(ControllerSlotMapping::kMaxSlots) &&
                             static_cast<int>(i) < mapping.num_groups
                         ? mapping.slots[i]
                         : -1;
    if (slot < 0 || slot >= kMaxDevices) {
      // No slot means no backend, so nothing of this device reaches a wire and
      // there is nothing to latch against.
      SilenceHoldDevice(dout);
      continue;
    }
    const auto uslot = static_cast<std::size_t>(slot);
    if (((estop_hold_latched_slots_ >> uslot) & 1U) == 0U &&
        !CaptureEstopHold(uslot, state.devices[i])) {
      // Retried next tick — a slot latches on its first tick with a value.
      SilenceHoldDevice(dout);
      complete = false;
      continue;
    }
    // Never wider than the device reports NOW: a driver that narrowed its
    // message since the capture must not be handed channels it did not send.
    const auto nc = std::min(static_cast<std::size_t>(estop_hold_num_channels_[uslot]),
                             BoundedCount(state.devices[i].num_channels, urtc::kMaxDeviceChannels));
    FillHoldDevice(dout, estop_hold_positions_[uslot].data(), nc, cmd_type);
  }
  ClearSharedHoldLanes(hold_output_);
  return complete;
}

bool RtControllerNode::AdvanceEstopClearVerification(bool estopped) noexcept {
  std::uint32_t token = estop_verify_token_.load(std::memory_order_acquire);
  if (token == 0U) {
    estop_verify_ticks_ = 0;
    return false;
  }
  // Latch up (the clear has not happened yet, or a detector re-latched) or a
  // new window since we last looked: count from zero. The token is never
  // cleared here — the service raises it BEFORE lowering the latch, so a tick
  // between the two sees "latch up, token set", and clearing it then would
  // let the latch drop with no window at all.
  if (estopped || token != estop_verify_counted_token_) {
    estop_verify_counted_token_ = token;
    estop_verify_ticks_ = 0;
    return true;
  }
  if (++estop_verify_ticks_ < EstopVerifyWindowTicks()) {
    return true;
  }
  // Survived the window. Fails, leaving the window open, if a new clear
  // replaced the token after the load above — its window starts over.
  const std::uint32_t closing = token;
  if (!estop_verify_token_.compare_exchange_strong(token, 0U, std::memory_order_acq_rel,
                                                   std::memory_order_acquire)) {
    return true;
  }
  // Only here, and only AFTER the close succeeded (#608): a window the
  // lifecycle dropped or a later clear replaced verified nothing, and saying
  // so first would let the service read "verified" for a window this CAS then
  // fails to close. The service allows for the gap between the two stores.
  estop_verified_token_.store(closing, std::memory_order_release);
  estop_verify_ticks_ = 0;
  // The reported value just fell to false (decision Q13) — the drain publishes
  // it; this is the only place the window closes on the RT side.
  estop_status_pending_.store(true, std::memory_order_release);
  return false;
}

// ── Resolved per-device command type vs backend capability (issue #342) ─────
//
// The configure gate (ValidateCommandTypePairing) judges the controller-global
// GetCommandType(). This judges what the tick actually hands to WriteCommand,
// which is the per-device override resolved below — a value that does not
// exist until Compute() returns, so no configure-time check can reach it.
//
// Runs on `raw_output`, before the substitution: on a substituted tick the
// command is BuildHoldOutput's, which clears every per-device override and
// stamps the controller-global type the configure gate already validated, so
// the hold cannot be the thing that violates this.
RtControllerNode::CommandTypeRejection RtControllerNode::FindUnhonouredCommandType(
    const urtc::ControllerOutput& out, const ControllerSlotMapping& mapping) const noexcept {
  const int nd = std::min({out.num_devices, mapping.num_groups,
                           static_cast<int>(ControllerSlotMapping::kMaxSlots),
                           static_cast<int>(urtc::ControllerOutput::kMaxDevices)});
  for (int di = 0; di < nd; ++di) {
    const int slot = mapping.slots[static_cast<std::size_t>(di)];
    if (slot < 0 || slot >= kMaxDevices || !backends_[static_cast<std::size_t>(slot)]) {
      continue;  // no backend on this group — nothing of this device reaches a wire
    }
    const auto& dout = out.devices[static_cast<std::size_t>(di)];
    // Same exemption, second cause: a zero-length device is SilenceDeviceOutput's
    // "no update" answer (F5), every backend early-returns on it, and this file
    // says so itself at the WriteCommand dispatch below. Its mode selector is
    // therefore inert — it names a quantity for an array of length zero.
    //
    // The precedent is not an analogy: ValidateControllerOutput bounds its own
    // finiteness loop by `dout.num_channels`, so a silenced device's commands[]
    // is already unscreened there. Judging it here would make this the one
    // guard that reads a field of a device that is not being commanded — and
    // the cost is not a spurious log line but the whole output replaced by a
    // hold, escalating after invalid_output_estop_ticks_ to a global E-STOP,
    // for a device that put nothing on a wire.
    if (dout.num_channels <= 0) {
      continue;
    }
    // The one line the configure gate cannot see — same resolution the
    // publish snapshot performs, kept identical on purpose.
    const urtc::CommandType resolved = dout.command_type.value_or(out.command_type);
    if (!CommandTypeIsHonoured(slot_command_type_mask_[static_cast<std::size_t>(slot)], resolved)) {
      return CommandTypeRejection{di, slot, resolved};
    }
  }
  return CommandTypeRejection{};
}

// Deferred operator line for a rejection that may never escalate. The counter
// says how often; only this says which controller put which mode on which
// group, which is the entire content of the fix.
void RtControllerNode::ReportUnhonouredCommandType(const urtc::RTControllerInterface& controller,
                                                   const CommandTypeRejection& rej) noexcept {
  // Two gates, and neither alone is the rate limit.
  //
  // The pending flag protects the BUFFER: while a line is queued the drain side
  // still owns those bytes. A relaxed load suffices — the store below is the
  // only writer of the flag on this side and it is this same thread.
  //
  // The deadline protects the OPERATOR. DrainLog clears the flag every 10 ms,
  // so the flag by itself admits ~100 lines/second for as long as the pairing
  // is wrong — which is forever, since it is a deployment fault, and the
  // escalation does not stop it (only TriggerGlobalEstop is latch-guarded;
  // this check keeps running in the terminal state on purpose). Ticks are the
  // clock rather than steady_clock because the RT loop already maintains one
  // and reading it costs a relaxed load.
  if (command_type_log_pending_.load(std::memory_order_relaxed)) {
    ++command_type_log_suppressed_;
    return;
  }
  const uint64_t tick = loop_count_.load(std::memory_order_relaxed);
  if (tick < command_type_log_next_tick_) {
    ++command_type_log_suppressed_;
    return;
  }

  // The format stays in the class the E-STOP reason line already uses on this
  // thread: a fixed destination buffer and %s / %.*s / %d conversions over
  // pointers the caller already holds. Nothing here builds a std::string or
  // takes a lock; the names come from a string_view and a std::string fixed at
  // configure (slot_to_group_name_ is cleared only after StopRtLoop joins).
  //
  // The suppressed tally rides on the line rather than being dropped: without
  // it a bounded reprint cadence cannot be told from a fault that fired once,
  // which is the distinction the whole lane exists to report.
  const auto uslot = static_cast<std::size_t>(rej.slot);
  const char* group = uslot < slot_to_group_name_.size() ? slot_to_group_name_[uslot].c_str() : "?";
  const auto name = controller.Name();
  static_cast<void>(std::snprintf(
      command_type_reject_reason_.data(), command_type_reject_reason_.size(),
      "controller '%.*s' set command_type '%s' on device %d (group '%s', slot %d), which that "
      "backend does not declare; output held (%lu further rejected ticks suppressed)",
      static_cast<int>(name.size()), name.data(), urtc::CommandTypeToString(rej.resolved),
      rej.device_idx, group, rej.slot, static_cast<unsigned long>(command_type_log_suppressed_)));
  command_type_log_suppressed_ = 0;
  command_type_log_next_tick_ = tick + command_type_log_interval_ticks_;
  command_type_log_pending_.store(true, std::memory_order_release);
}

// ── 50 Hz watchdog (E-STOP)
// ───────────────────────────────────────────────────
bool RtControllerNode::DeviceLive(const DeviceTimeoutEntry& entry,
                                  std::chrono::steady_clock::time_point now) const noexcept {
  if (entry.slot < 0 || entry.slot >= kMaxDevices) {
    return false;
  }
  const auto& backend = backends_[static_cast<std::size_t>(entry.slot)];
  if (!backend) {
    // Configured group whose backend failed to come up. Not live, and not
    // skippable: silently running the control law for a device that has no
    // driver at all is the failure mode this gate exists to prevent.
    return false;
  }
  const auto stamp = backend->LastStateStamp();
  if (stamp == std::chrono::steady_clock::time_point{}) {
    return false;  // never reported — see LastStateStamp's contract
  }
  return (now - stamp) <= entry.timeout;
}

int RtControllerNode::FirstUnreadyDevice(std::chrono::steady_clock::time_point now) const noexcept {
  for (std::size_t i = 0; i < device_timeouts_.size(); ++i) {
    if (!DeviceLive(device_timeouts_[i], now)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void RtControllerNode::CheckTimeouts() {
  if (device_timeouts_.empty()) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  for (auto& dt : device_timeouts_) {
    // A device that has never reported is the startup gate's business, not the
    // watchdog's: before init it is expected, and after init it cannot happen,
    // because the gate refuses to complete until every device has reported.
    // (It used to be skipped here with nothing else covering it — the fail-open
    // in §1.)
    if (dt.slot >= 0 && dt.slot < kMaxDevices && backends_[static_cast<std::size_t>(dt.slot)] &&
        backends_[static_cast<std::size_t>(dt.slot)]->LastStateStamp() ==
            std::chrono::steady_clock::time_point{}) {
      continue;
    }
    if (!DeviceLive(dt, now) && !IsGlobalEstopped()) {
      // Fixed-size buffer — concatenating the group name would have been the
      // only heap allocation left on the RT path (same pattern as the
      // actuator-boundary escalation below). group_name is const for the node
      // lifetime, so reading it here is a plain load, not a copy.
      std::array<char, kEstopReasonBufferSize> reason{};
      static_cast<void>(
          std::snprintf(reason.data(), reason.size(), "%s_timeout", dt.group_name.c_str()));
      static_cast<void>(TriggerGlobalEstop(reason.data()));
      return;
    }
  }
}

// ── RT control loop (period = 1 / control_rate)
// ───────────────────────────────────────────────────────
void RtControllerNode::ReadControllerDevices(const urtc::TopicConfig& tc,
                                             const ControllerSlotMapping& mapping,
                                             urtc::ControllerState& state) noexcept {
  std::size_t di = 0;
  for ([[maybe_unused]] const auto& [gname, ggroup] : tc.groups) {
    // Bound the iteration the same way the WriteCommand and snapshot-fill
    // loops below already do. Configure refuses a controller with more
    // groups than kMaxSlots (BuildControllerSlotMappings), so reaching this
    // break means that guard was bypassed — but the three loops walk the
    // same map with the same fixed arrays behind them, and this was the one
    // without a stop.
    if (di >= static_cast<std::size_t>(ControllerSlotMapping::kMaxSlots)) {
      break;
    }
    const int raw_slot = mapping.slots[di];
    const auto cap = mapping.capabilities[di];
    auto& dev = state.devices[di];
    urtc::DeviceStateCache cache{};
    const bool slot_in_range = raw_slot >= 0 && raw_slot < kMaxDevices;
    const auto slot = static_cast<std::size_t>(slot_in_range ? raw_slot : 0);
    if (slot_in_range && backends_[slot]) {
      (void)backends_[slot]->ReadState(cache);
      if (backends_[slot]->HasMotorState())
        backends_[slot]->ReadMotorState(cache);
      if (backends_[slot]->HasSensorState())
        backends_[slot]->ReadSensorState(cache);
      // The two optional lanes are read on the capability CM derived at
      // configure, not on a live Has*() answer: the copy blocks below are
      // gated on the same bit, so a read and its copy cannot disagree.
      if (urtc::HasCapability(cap, urtc::DeviceCapability::kFloatingBase))
        backends_[slot]->ReadBaseState(cache);
      if (urtc::HasCapability(cap, urtc::DeviceCapability::kImuState))
        backends_[slot]->ReadImuState(cache);
    }
    // The bounded count is written back into DeviceState, not just used as
    // the copy length: controllers read state.devices[i].num_channels and
    // would otherwise index past the array we just filled.
    const auto nc = BoundedCount(cache.num_channels, urtc::kMaxDeviceChannels);
    dev.num_channels = static_cast<int>(nc);
    std::copy_n(cache.positions.data(), nc, dev.positions.data());
    std::copy_n(cache.velocities.data(), nc, dev.velocities.data());
    std::copy_n(cache.efforts.data(), nc, dev.efforts.data());
    // Per-slot freshness travels with the values it describes (#284). Copied
    // whole rather than bounded by nc: the mask's own slots [nc, 64) are
    // legitimately "not written this message", and clipping them to 0 would
    // report the tail as hole-free precisely where the persistent cache is
    // most likely to be holding stale values from a wider earlier message.
    //
    // This assignment is the mirror seam between the two PODs. Dropping it
    // still compiles and still passes every ingress test — the controllers
    // would just read a permanent 0, which this field's polarity spells
    // "no holes" and hands the #284 gap straight back. The sensor for that
    // is PerSlotFreshnessReachesTheControllerUnclipped in this package's
    // test_rt_loop_pipeline.cpp — one of the seam tests listed in
    // docs/reference/architecture-rationale.md, one per lane copied here.
    dev.hole_mask = cache.hole_mask;
    dev.velocity_hole_mask = cache.velocity_hole_mask;
    dev.effort_hole_mask = cache.effort_hole_mask;
    // The joint lane's receipt stamp and counter ride with the joint values,
    // unconditionally like them. Seam test:
    // JointLaneReceiptReachesTheController (test_rt_loop_pipeline).
    dev.joint_recv_steady_ns = cache.joint_recv_steady_ns;
    dev.joint_sequence = cache.joint_sequence;
    if (urtc::HasCapability(cap, urtc::DeviceCapability::kMotorState) &&
        cache.num_motor_channels > 0) {
      const auto nmc = BoundedCount(cache.num_motor_channels, urtc::kMaxDeviceChannels);
      dev.num_motor_channels = static_cast<int>(nmc);
      std::copy_n(cache.motor_positions.data(), nmc, dev.motor_positions.data());
      std::copy_n(cache.motor_velocities.data(), nmc, dev.motor_velocities.data());
      std::copy_n(cache.motor_efforts.data(), nmc, dev.motor_efforts.data());
    }
    if (urtc::HasCapability(cap, urtc::DeviceCapability::kSensorData) &&
        cache.num_sensor_channels > 0) {
      const auto nsc = BoundedCount(cache.num_sensor_channels, urtc::kMaxSensorChannels);
      dev.num_sensor_channels = static_cast<int>(nsc);
      std::copy_n(cache.sensor_data.data(), nsc, dev.sensor_data.data());
      std::copy_n(cache.sensor_data_raw.data(), nsc, dev.sensor_data_raw.data());
    }
    if (urtc::HasCapability(cap, urtc::DeviceCapability::kInference) &&
        cache.num_inference_groups > 0 && slot < slot_to_sensor_layout_.size() &&
        slot_to_sensor_layout_[slot].has_value()) {
      const int infer_per_group = slot_to_sensor_layout_[slot]->inference_values_per_group;
      // Both factors are bounded before the multiply: the product is what
      // indexes inference_data, and a YAML-supplied per-group width times a
      // backend-supplied group count can otherwise overflow int outright.
      const auto ngrp = BoundedCount(cache.num_inference_groups, urtc::kMaxSensorGroups);
      const auto per_group = BoundedCount(infer_per_group, urtc::kMaxInferenceValues);
      const auto nif =
          std::min(ngrp * per_group, static_cast<std::size_t>(urtc::kMaxInferenceValues));
      dev.num_inference_groups = static_cast<int>(ngrp);
      std::copy_n(cache.inference_data.data(), nif, dev.inference_data.data());
      std::copy_n(cache.inference_enable.data(), ngrp, dev.inference_enable.data());
      // Per-group receipt time and sample counter. Copied on the
      // GROUP count like `inference_enable`, not on the value count `nif`:
      // these are per fingertip, not per value. A backend that does not fill
      // them leaves zeros, which the consumer side reads as "never
      // received" and fails closed.
      std::copy_n(cache.inference_recv_steady_ns.data(), ngrp, dev.inference_recv_steady_ns.data());
      std::copy_n(cache.inference_sequence.data(), ngrp, dev.inference_sequence.data());
    }
    if (urtc::HasCapability(cap, urtc::DeviceCapability::kFloatingBase)) {
      // Floating-base lane. Fixed-width, copied whole. `base_valid` travels
      // WITH the values rather than gating this copy: the contract is
      // "values held, flag down" for a stale lane, and withholding the
      // values here would turn "stale" into "never received" one package
      // away from the producer that knows the difference. Seam test:
      // FloatingBaseLaneReachesTheControllerBitExact (test_rt_loop_pipeline).
      dev.base_pose = cache.base_pose;
      dev.base_twist = cache.base_twist;
      dev.base_recv_steady_ns = cache.base_recv_steady_ns;
      dev.base_sequence = cache.base_sequence;
      dev.base_valid = cache.base_valid;
    }
    if (urtc::HasCapability(cap, urtc::DeviceCapability::kImuState)) {
      // IMU lane. Every per-site array is bounded by the site count the
      // backend reports, and that bounded count is written back for the
      // same reason num_channels is above. The per-site flag travels with
      // the values for the same reason `base_valid` does, and the
      // orientation and its flag travel with the raw sample they qualify.
      // Seam tests: ImuLaneReachesTheControllerBitExact and
      // ImuOrientationReachesTheControllerBitExact (test_rt_loop_pipeline).
      const auto nsites = BoundedCount(cache.num_imu_sites, urtc::kMaxImuSites);
      dev.num_imu_sites = static_cast<int>(nsites);
      std::copy_n(cache.imu.data(), nsites, dev.imu.data());
      std::copy_n(cache.imu_recv_steady_ns.data(), nsites, dev.imu_recv_steady_ns.data());
      std::copy_n(cache.imu_sequence.data(), nsites, dev.imu_sequence.data());
      std::copy_n(cache.imu_valid.data(), nsites, dev.imu_valid.data());
      std::copy_n(cache.imu_orientation.data(), nsites, dev.imu_orientation.data());
      std::copy_n(cache.imu_orientation_valid.data(), nsites, dev.imu_orientation_valid.data());
    }
    dev.valid = cache.valid;
    ++di;
  }
  state.num_devices = static_cast<int>(di);
}

void RtControllerNode::ControlLoop() {
  // Layer 0 span: the whole RT tick (raw clock_nanosleep thread — invisible to
  // ros2_tracing). All nested Compute spans stack under this. Early returns
  // below (not-ready / init-wait) close the span via RAII, so idle ticks show
  // as empty rt_control_tick slices.
  RTC_TRACE_SCOPE("rt_control_tick");
  // ── Phase 0: tick start + readiness check ──────────────────────────────
  const auto t0 = std::chrono::steady_clock::now();

  // Startup gate. EVERY configured device must have reported a state within
  // its timeout before the control law runs — one device's first packet used
  // to release the gate for all of them, so a device that was silent from the
  // start never blocked Compute()/WriteCommand() and was skipped by the
  // watchdog forever (issue #198 §1). Once the gate has opened it stays open;
  // staleness from then on is the watchdog's job.
  if (!init_complete_) {
    const int unready = FirstUnreadyDevice(t0);
    if (unready >= 0) {
      if (init_timeout_ticks_ > 0 && ++init_wait_ticks_ > init_timeout_ticks_) {
        // Terminal one-shot: names the device that held the gate shut, which
        // is the whole point of tracking readiness per device rather than
        // globally. Followed immediately by shutdown, so the log call is not
        // on a recurring tick path.
        RCLCPP_FATAL(get_logger(), "Initialization timeout (%.1f s): device '%s' has not reported",
                     static_cast<double>(init_timeout_ticks_) / control_rate_,
                     device_timeouts_[static_cast<std::size_t>(unready)].group_name.c_str());
        std::array<char, kEstopReasonBufferSize> reason{};
        static_cast<void>(
            std::snprintf(reason.data(), reason.size(), "%s_init_timeout",
                          device_timeouts_[static_cast<std::size_t>(unready)].group_name.c_str()));
        static_cast<void>(TriggerGlobalEstop(reason.data()));
        rclcpp::shutdown();
      }
      return;
    }
    init_complete_ = true;
  }

  // Global E-Stop: controller Compute() handles safe-position internally.
  // We still run the full loop to keep logging and timing active.

  // ── Phase 1: non-blocking state acquisition ────────────────────────────
  // Single atomic load — ensures the same controller index is used for
  // topic config lookup (Phase 1), Compute() dispatch (Phase 2), and
  // publish snapshot (Phase 3) within the same tick.
  const int active_idx = active_controller_idx_.load(std::memory_order_acquire);
  const auto& active_tc = controller_topic_configs_[static_cast<std::size_t>(active_idx)];

  const auto& slot_mapping = controller_slot_mappings_[static_cast<std::size_t>(active_idx)];

  urtc::ControllerState state{};
  {
    RTC_TRACE_SCOPE("CM::ReadDeviceState");
    ReadControllerDevices(active_tc, slot_mapping, state);

    // Per-controller targets are owned by the active controller (SeqLock +
    // SPSC marshal). CM no longer mirrors them — Compute() reads its own
    // SeqLock snapshot internally.
    state.dt = 1.0 / control_rate_;
    // The RT thread is loop_count_'s only writer, so a relaxed load is all it
    // needs of its own counter; the release side of the increment below is for
    // the off-RT readers (RtTickCount()).
    const std::uint64_t iteration = loop_count_.load(std::memory_order_relaxed);
    state.iteration = iteration;

    // Session origin (captured once on the very first tick — independent
    // of enable_logging_, never reset on controller switch). Controllers
    // read state.t_relative_s for any timestamp embedded in their own
    // logs/telemetry instead of calling chrono::*::now().
    //
    // In sim-sync mode the CM's own time is the tick count (issue #566): one
    // tick is one simulator step of state.dt, so the session time is
    // iteration × dt from 0 — the wall time the loop spent waiting on the
    // simulator (RTF, host stalls) is not time the controlled world lived
    // through. Interval measurements (phase timings, watchdog, message ages)
    // stay on the steady clock in both modes.
    if (iteration == 0) {
      log_start_time_ = t0;
    }
    state.t_relative_s = use_sim_time_sync_
                             ? static_cast<double>(iteration) * state.dt
                             : std::chrono::duration<double>(t0 - log_start_time_).count();

    // Standby observers read the same tick's samples as the active controller
    // (a read after the command is written could already see the simulator's
    // next step); they are handed over at the end of the tick.
    for (auto& observer : standby_observers_) {
      if (static_cast<int>(observer.ctrl_idx) == active_idx) {
        continue;
      }
      observer.state = urtc::ControllerState{};
      ReadControllerDevices(controller_topic_configs_[observer.ctrl_idx],
                            controller_slot_mappings_[observer.ctrl_idx], observer.state);
      observer.state.dt = state.dt;
      observer.state.iteration = state.iteration;
      observer.state.t_relative_s = state.t_relative_s;
    }
  }

  // Every tick, held or not: the last reading of each channel is what an
  // E-STOP latches when that channel is unreadable on the stop tick (#588).
  RecordReadablePositions(state, slot_mapping);

  rt_loop_.StampStateAcquired();

  // ── Phase 2: compute control law ───────────────────────────────────────
  // Measure Compute() wall-clock time via ControllerTimingProfiler.
  auto& active_controller = *controllers_[static_cast<std::size_t>(active_idx)];
  const urtc::ControllerOutput raw_output =
      timing_profilers_[timing_profiler_active_.load(std::memory_order_relaxed)].MeasuredCompute(
          active_controller, state);

  rt_loop_.StampComputeDone();

  // Clear-verification window (issue #588, decisions Q2 · Q12 (a)). Advanced
  // once per tick, before either hold is built, so both phases below agree on
  // whether this tick is still E-STOP. While it is open the latch is down but
  // the hold stays: /rtc_cm/clear_estop lowered the latch, and the controller's
  // output reaches the wire only after the cause detectors have had
  // EstopVerifyWindowTicks() to re-latch it.
  //
  // The latch is snapshotted BEFORE the token is read, and the snapshot is
  // part of every hold decision below. The service stores the token and only
  // then lowers the latch (both release), so a snapshot that already sees the
  // latch down is guaranteed to see the token too. Re-reading only the latch
  // later would let a whole clear land in between — token read as 0 here,
  // latch read as down in 2c — and forward one tick of output computed while
  // the controller was still estopped.
  const bool estopped_at_verify = IsGlobalEstopped();
  const bool verifying = AdvanceEstopClearVerification(estopped_at_verify);
  // Which hold Phase 2b built this tick, so 2c does not build it twice.
  bool hold_is_latched = false;

  // ── Phase 2b: actuator-boundary validation (issue #196 Phase 4) ────────
  //
  // Last gate before the output reaches DeviceBackend::WriteCommand. A
  // rejected tick is replaced wholesale by a hold command — see
  // BuildHoldOutput for why holding beats dropping the write, and why the
  // hold is rebuilt from `state` rather than salvaged from the output.
  //
  // Both consumers below (the publish snapshot and the WriteCommand loop)
  // read the same `output` reference, so this single substitution covers the
  // actuator lane and the telemetry lane together.
  const urtc::ControllerOutputValidation validation =
      urtc::ValidateControllerOutput(raw_output, state);
  // Second rejection cause, on the same lane (issue #342). Only asked when the
  // output is otherwise in contract: an output whose device/channel counts
  // already failed is discarded wholesale, and reading a mode selector out of
  // it would be reading data the check above just declared untrustworthy —
  // the same reason BuildHoldOutput refuses to salvage the override.
  const CommandTypeRejection ct_reject = validation.Ok()
                                             ? FindUnhonouredCommandType(raw_output, slot_mapping)
                                             : CommandTypeRejection{};
  if (!validation.Ok() || ct_reject.Rejected()) {
    // Under E-STOP (or a clear still being verified) a rejected output gets the
    // same latched hold the substitution below would give it — a per-tick
    // hold here would re-target the latched devices for this one tick.
    // Outside it the per-tick hold stays: the window it covers is at most
    // kOutputRejectEstopSeconds before the escalation hands over to the latch.
    hold_is_latched = verifying || estopped_at_verify || IsGlobalEstopped();
    const bool hold_complete =
        hold_is_latched
            ? BuildLatchedHoldOutput(state, active_controller.GetCommandType(), slot_mapping)
            : BuildHoldOutput(state, active_controller.GetCommandType());
    // Each guard keeps its own total: all of them emit the identical hold, so
    // a test of any one of them can only tell which fired from its counter.
    // The consecutive count is deliberately shared — both causes mean "this
    // tick's output cannot be sent", and sustained unusability is a safety
    // event whether or not the cause alternates between them.
    if (ct_reject.Rejected()) {
      rejected_command_type_count_.fetch_add(1, std::memory_order_relaxed);
      ReportUnhonouredCommandType(active_controller, ct_reject);
    } else {
      rejected_output_count_.fetch_add(1, std::memory_order_relaxed);
    }
    const uint64_t consecutive =
        consecutive_rejected_outputs_.fetch_add(1, std::memory_order_relaxed) + 1;
    // A hold masks a bad tick; it cannot fix a controller that keeps
    // producing them. Escalate on the same principle as the overrun watchdog:
    // sustained failure of the control law is a safety event, not a glitch.
    // An incomplete hold escalates on the very first tick instead of riding
    // out the window. The window is only defensible because the hold makes
    // the interim safe, and that premise is exactly what fails when no hold
    // can be built from the state.
    //
    // A command-type rejection inherits that window on the same premise, and
    // for it the premise is structural rather than argued: the hold clears
    // every per-device override and stamps the controller-global type, which
    // ValidateCommandTypePairing has already checked against every backend
    // this controller drives. The interim is inside the configure-validated
    // envelope by construction.
    if ((consecutive >= invalid_output_estop_ticks_ || !hold_complete) && !IsGlobalEstopped()) {
      // Fixed-size buffer, scalar-only format — no allocation on the RT path
      // (same pattern TriggerGlobalEstop uses for the reason string).
      std::array<char, kEstopReasonBufferSize> reason{};
      if (ct_reject.Rejected()) {
        static_cast<void>(std::snprintf(
            reason.data(), reason.size(), "%s_%s",
            hold_complete ? "unhonoured_command_type" : "unholdable_unhonoured_command_type",
            urtc::CommandTypeToString(ct_reject.resolved)));
      } else {
        static_cast<void>(std::snprintf(
            reason.data(), reason.size(), "%s_%s",
            hold_complete ? "invalid_controller_output" : "unholdable_controller_output",
            urtc::OutputRejectReasonToString(validation.reason)));
      }
      static_cast<void>(TriggerGlobalEstop(reason.data()));
    }
  } else {
    consecutive_rejected_outputs_.store(0, std::memory_order_relaxed);
  }
  // Validation keeps running after an E-STOP: the controller's ComputeEstop
  // path can produce a bad output too, and fail-closed must hold in the
  // terminal state as well.
  //
  // ── Phase 2c: E-STOP command substitution (issue #198 Phase 3) ─────────
  //
  // Composed *after* Phase 2b, never in place of it — the block above owns
  // the "terminal state is still validated" contract and this must not
  // become a path around it. Once the latch is set, nothing the controller
  // computed reaches DeviceBackend::WriteCommand: actuator safety cannot
  // depend on each controller implementing its E-STOP hook correctly. Two
  // in-tree counterexamples were measured before #236 S7c deleted them --
  // OperationalSpaceController's E-STOP path emitted a position-scale value
  // on a kTorque command by its own admission, and PController never
  // overrode SetHandEstop at all. Today's three bindings all override it,
  // but that is an observation about today's set, not a contract:
  // RTControllerInterface is loaded from a registry (out-of-tree
  // implementations are the point) and SetHandEstop's base is still a no-op,
  // so "no counterexample in tree" is not a reason to drop this guard.
  //
  // The substitution holds each slot at the position latched on its first
  // substituted tick (BuildLatchedHoldOutput, issue #588), not at this tick's
  // measurement: re-targeting a position servo to its own measurement every
  // tick is a zero-stiffness follower, and a live device walks by its
  // steady-state error for as long as the stop lasts. The latch is dropped on
  // the first tick that is neither latched nor verifying, so a stop inside a
  // verification window keeps the ORIGINAL latch (the hold never paused) and
  // the next stop after a verified clear latches afresh.
  //
  // It keeps separate counters from the invalid-output path — latch-up ticks
  // and verification-window ticks each have their own — because "which guard
  // stopped the write" is exactly what a test of either guard has to be able
  // to see.
  //
  // What this deliberately drops: every in-tree ComputeEstop slews toward a
  // configured `safe_position_` rather than holding. That retreat is a
  // controller-level policy expressed in a controller-level unit, and the
  // manager has no model with which to check it. Restoring it belongs in
  // the backend safe-output contract (Phase 4), where position / torque /
  // hand each get their own semantics — not in a manager that would have to
  // trust the output it just decided not to trust.
  // Re-read as well as the snapshot: a 2b escalation raises the latch on this
  // very tick, and that tick must already go out held.
  const bool estopped = estopped_at_verify || IsGlobalEstopped();
  const bool estop_hold = estopped || verifying;
  if (estop_hold) {
    (estopped ? estop_substituted_outputs_ : estop_verify_held_outputs_)
        .fetch_add(1, std::memory_order_relaxed);
    if (!hold_is_latched) {
      // Phase 2b already built the latched hold when it rejected the output
      // under E-STOP — for EITHER cause — and building it again would be
      // redundant, not different. It did NOT when it rejected before the
      // latch was up: a 2b escalation raises the latch this very tick, and
      // its per-tick hold must not go out as the first E-STOP command.
      static_cast<void>(
          BuildLatchedHoldOutput(state, active_controller.GetCommandType(), slot_mapping));
    }
  } else {
    estop_hold_latched_slots_ = 0;  // released — the next stop latches afresh
  }
  // Every cause that rebuilt hold_output_ above must appear here, or the hold
  // is built and then not used — the rejection would be counted, logged and
  // escalated while the offending output went to the wire anyway.
  const bool substituted = estop_hold || !validation.Ok() || ct_reject.Rejected();
  const urtc::ControllerOutput& output = substituted ? hold_output_ : raw_output;

  // ── Phase 3: push publish snapshot to SPSC buffer (lock-free, O(1)) ────
  // All ROS2 publish() calls are offloaded to the non-RT publish thread.
  {
    urtc::PublishSnapshot snap{};
    {
      RTC_TRACE_SCOPE("CM::FillPublishSnapshot");
      snap.actual_task_positions = output.actual_task_positions;
      // Topic-boundary header stamp is ROS wall clock (CLOCK_REALTIME) so
      // published headers (joint_command / grasp_state / transforms) share the
      // ecosystem time axis. VDSO-backed, no syscall/lock — RT-safe like the
      // steady_clock read used for internal timing (t0). Watchdog/staleness stay
      // on monotonic steady_clock elsewhere.
      snap.stamp_ns = std::chrono::system_clock::now().time_since_epoch().count();
      snap.active_controller_idx = active_idx;

      // Per-group commands → group_commands slots
      std::size_t gi = 0;
      for (const auto& [gname, ggroup] : active_tc.groups) {
        static_cast<void>(gname);
        if (gi >= static_cast<std::size_t>(urtc::PublishSnapshot::kMaxGroups))
          break;
        auto& gc = snap.group_commands[gi];
        const auto& dout = output.devices[gi];
        const auto& dstate = state.devices[gi];
        // `output` has already passed ValidateControllerOutput above (or is
        // the hold that replaced it), so these counts are in contract. The
        // bound stays as defence in depth: it is what makes the copy length
        // safe by construction rather than by an argument about an upstream
        // check, and it is the only guard on the day someone adds a second
        // path into this block. dstate was already bounded on the read path;
        // re-bounding keeps the invariant local.
        const auto onc = BoundedCount(dout.num_channels, urtc::kMaxDeviceChannels);
        const auto snc = BoundedCount(dstate.num_channels, urtc::kMaxDeviceChannels);
        gc.num_channels = static_cast<int>(onc);
        gc.actual_num_channels = static_cast<int>(snc);
        gc.stamp_ns = snap.stamp_ns;  // wall-clock ns for JointCommand header
        std::copy_n(dout.commands.data(), onc, gc.commands.data());
        std::copy_n(dout.goal_positions.data(), onc, gc.goal_positions.data());
        std::copy_n(dout.target_positions.data(), onc, gc.target_positions.data());
        std::copy_n(dout.target_velocities.data(), onc, gc.target_velocities.data());
        std::copy_n(dout.trajectory_positions.data(), onc, gc.trajectory_positions.data());
        std::copy_n(dout.trajectory_velocities.data(), onc, gc.trajectory_velocities.data());
        std::copy_n(dout.feedforward.data(), onc, gc.feedforward.data());
        // A hold never claims gains (its devices are rebuilt field by field),
        // so the actuator keeps the last set it was handed — see the
        // rtc_mujoco_sim README for what "keeps" means on the sim side.
        gc.has_pd_gains = dout.has_pd_gains;
        if (dout.has_pd_gains) {
          std::copy_n(dout.pd_kp.data(), onc, gc.pd_kp.data());
          std::copy_n(dout.pd_kd.data(), onc, gc.pd_kd.data());
          std::copy_n(dout.pd_velocities.data(), onc, gc.pd_velocities.data());
        }
        // Resolve per-device command type: nullopt inherits the global default,
        // so single-mode controllers keep their existing behaviour while mixed
        // controllers (WBC arm=kPosition, hand=kPdFeedforward) override per group.
        gc.command_type = dout.command_type.value_or(output.command_type);
        gc.goal_type = dout.goal_type;
        std::copy_n(dstate.positions.data(), snc, gc.actual_positions.data());
        std::copy_n(dstate.velocities.data(), snc, gc.actual_velocities.data());
        std::copy_n(dstate.efforts.data(), snc, gc.efforts.data());
        if (dstate.num_motor_channels > 0) {
          const auto nmc = BoundedCount(dstate.num_motor_channels, urtc::kMaxDeviceChannels);
          gc.num_motor_channels = static_cast<int>(nmc);
          std::copy_n(dstate.motor_positions.data(), nmc, gc.motor_positions.data());
          std::copy_n(dstate.motor_velocities.data(), nmc, gc.motor_velocities.data());
          std::copy_n(dstate.motor_efforts.data(), nmc, gc.motor_efforts.data());
        }
        if (dstate.num_sensor_channels > 0) {
          const auto nsc = BoundedCount(dstate.num_sensor_channels, urtc::kMaxSensorChannels);
          gc.num_sensor_channels = static_cast<int>(nsc);
          std::copy_n(dstate.sensor_data.data(), nsc, gc.sensor_data.data());
          std::copy_n(dstate.sensor_data_raw.data(), nsc, gc.sensor_data_raw.data());
        }
        // Inference output for DeviceSensorLog. Layout (values per inference
        // group) is configured via YAML per device — CM stays sensor-agnostic.
        if (dstate.num_inference_groups > 0) {
          const auto group_slot = static_cast<std::size_t>(slot_mapping.slots[gi]);
          if (group_slot < slot_to_sensor_layout_.size() &&
              slot_to_sensor_layout_[group_slot].has_value()) {
            const int infer_per_group =
                slot_to_sensor_layout_[group_slot]->inference_values_per_group;
            gc.inference_valid = true;
            // The copy loop below is already bounded by inference_output.size();
            // bounding the count itself keeps the value published downstream
            // (DeviceSensorLog) consistent with what was actually copied.
            const auto niv =
                std::min(BoundedCount(dstate.num_inference_groups, urtc::kMaxSensorGroups) *
                             BoundedCount(infer_per_group, urtc::kMaxInferenceValues),
                         static_cast<std::size_t>(urtc::kMaxInferenceValues));
            gc.num_inference_values = static_cast<int>(niv);
            for (std::size_t i = 0; i < niv && i < gc.inference_output.size(); ++i) {
              gc.inference_output[i] = dstate.inference_data[i];
            }
          }
        }
        // Controller-owned non-RT outputs (grasp / wbc / tof) are no longer
        // ferried through PublishSnapshot — each controller owns a per-output
        // SeqLock<T> and publishes via its own LifecyclePublisher. CM mirrors
        // only SE3 poses (kRobotTransforms) and per-group device data here.
        //
        // SE3 poses for kRobotTransforms are populated regardless of which
        // group hosts the TF publisher (D-10): owned_topics walks tf_slots[]
        // and reads from group_commands[slot.group_idx], so we mirror the
        // output's pose fields into every group slot. Controllers that don't
        // broadcast TF leave *_valid = false → publish path is a no-op.
        gc.arm_tip_pose = output.arm_tip_pose;
        gc.arm_tip_pose_valid = output.arm_tip_pose_valid;
        gc.virtual_tcp_pose = output.virtual_tcp_pose;
        gc.virtual_tcp_pose_valid = output.virtual_tcp_pose_valid;
        gc.task_link_poses = output.task_link_poses;
        gc.task_link_pose_valid = output.task_link_pose_valid;
        ++gi;
      }
      snap.num_groups = static_cast<int>(gi);
    }

    // Layout v4.1: actuator command publish is performed inline on the
    // rt_control thread (Core 1 FIFO 90). Removing the SPSC hand-off to
    // rt_outbound eliminates one rt_callback-core thread + eventfd and closes
    // the cross-core path between RT loop and actuator publish.
    //
    // The cost of keeping it inline is measured, not assumed (issue #222):
    // the rmw/CycloneDDS write allocates 156 B per call on this thread. It
    // does not block, because the lane is KEEP_LAST(1). Moving the publish
    // back off the RT thread would trade those 156 B for the non-RT lane's
    // scheduling — the same traces show non-RT callbacks running for
    // milliseconds — so the inline choice stands. See device_backend.hpp.
    //
    // Per-group device command publish is delegated to the backend bound to
    // each group's slot. Controller-owned non-RT topics still ride the SPSC
    // lane drained by NrtPublishLoopEntry on the nrt_callback core.
    // Reuses active_tc / slot_mapping resolved at the top of ControlLoop().
    {
      RTC_TRACE_SCOPE("CM::WriteCommand");
      std::size_t out_idx = 0;
      for ([[maybe_unused]] const auto& [group_name, group] : active_tc.groups) {
        if (out_idx >= static_cast<std::size_t>(urtc::PublishSnapshot::kMaxGroups))
          break;
        const int slot = slot_mapping.slots[out_idx];
        if (slot >= 0 && slot < kMaxDevices && backends_[static_cast<std::size_t>(slot)]) {
          auto& backend = *backends_[static_cast<std::size_t>(slot)];
          // A substituted output that came out zero-length for this device is
          // BuildHoldOutput reporting it had nothing honest to command — the
          // device's measured position was non-finite, so "servo to where you
          // are" has no value to servo to. CM used to write that zero-length
          // slot and call it fail-closed. Every backend early-returns on it,
          // so what actually reached the hardware was silence, which it reads
          // as "carry on" (issue #198 Phase 4). Hand the decision to the
          // backend, which is the only party still holding a value it knows
          // to be good.
          if (substituted && snap.group_commands[out_idx].num_channels == 0) {
            backend.WriteSafeCommand();
          } else {
            backend.WriteCommand(snap.group_commands[out_idx],
                                 snap.group_commands[out_idx].command_type);
          }
        }
        ++out_idx;
      }
    }
    {
      // L2 span: the non-RT hand-off. Split out from the surrounding phase
      // because the CSV cannot separate it — `t_publish_us` used to run to the
      // end of the tick, so a stall anywhere after Compute() was reported as
      // "publish" whether or not a publisher was involved (issue #222). With
      // this span the trace says which of the two it was: inside the hand-off
      // (the snapshot copy — PublishSnapshot is ~68 KB) or after it, in the
      // gap that no span covers, which is thread-not-running time.
      RTC_TRACE_SCOPE("CM::PublishHandoff");
      static_cast<void>(nrt_publish_buffer_.Push(snap));
      // Single load — see the note on nrt_publish_eventfd_ (issue #224).
      const int nrt_fd = nrt_publish_eventfd_.load(std::memory_order_acquire);
      if (nrt_fd >= 0) {
        static_cast<void>(eventfd_write(nrt_fd, 1));
      }
    }
  }

  // Ends the publish phase here, not at the end of the tick: everything below
  // (loop bookkeeping, the timing-summary nudge, the watchdog OnTick runs
  // after ControlLoop returns) is not publishing, and neither is time the
  // thread spends descheduled. What is left over lands in the CSV's phase
  // residual — see MarkPublishDone() / issue #222.
  rt_loop_.StampPublishDone();

  // ── Phase 4: standby observation ───────────────────────────────────────
  // After the command went out and the publish phase closed: an observer adds
  // nothing to the active controller's command latency, and its time lands in
  // the tick's residual, not in a phase that is not its own. Skipping the
  // active controller here is what keeps "Compute() or ObserveStandby(), never
  // both" true on the tick a switch lands.
  for (auto& observer : standby_observers_) {
    if (static_cast<int>(observer.ctrl_idx) != active_idx) {
      RTC_TRACE_SCOPE("CM::ObserveStandby");
      controllers_[observer.ctrl_idx]->ObserveStandby(observer.state);
    }
  }

  // Per-tick timing payload (t_state/t_compute/t_publish/t_total/jitter) is
  // captured by the base PeriodicRtThread automatically via the StampStateAcquired/
  // StampComputeDone/StampPublishDone breakpoints earlier in this function and the
  // cm_timing_producer_ wired through SetTimingProducer<> in StartRtLoop. Ticks that
  // return early (readiness gate / init wait) stamp none of the three, which leaves
  // the whole tick in t_publish_us and the residual at 0 — unchanged from before. Controller-owned
  // data CSVs are drained by each controller's own ControllerLogSet timer (Phase C).

  // Release: an aux thread that observes this new value (RtTickCount()) is
  // entitled to everything this tick published before it — the controllers'
  // diagnostic SeqLock above all, which is what /rtc_cm/reset_fault reads to
  // decide whether the latch actually cleared (#260).
  const std::uint64_t completed = loop_count_.fetch_add(1, std::memory_order_release) + 1;
  // Signal the log thread to print timing summary every 1 000 iterations.
  static constexpr std::uint64_t kTimingSummaryInterval = 1000;
  if (completed % kTimingSummaryInterval == 0) {
    MarkTimingWindowBoundary();
  }
}

void RtControllerNode::MarkTimingWindowBoundary() noexcept {
  // Acquire pairs with DrainLog()'s release: a lowered flag means the drain
  // has finished with — and reset — the buffer switched to below.
  if (print_timing_summary_.load(std::memory_order_acquire)) {
    return;
  }
  const unsigned active = timing_profiler_active_.load(std::memory_order_relaxed);
  timing_profiler_active_.store(active ^ 1U, std::memory_order_relaxed);
  // Release: the closed buffer's samples and the switch reach the drain
  // before the flag does.
  print_timing_summary_.store(true, std::memory_order_release);
}

// Deferred command-type rejection line (issue #342). WARN, not ERROR: the tick
// was held, so nothing unsafe reached the wire — but the pairing is a
// deployment fault that will keep repeating and escalate, and the escalation's
// reason token cannot carry the controller and group names.
//
// The read happens BEFORE the flag is cleared, and that order is the contract,
// not a style choice: clearing it is what re-arms the RT-side writer, so
// clearing first hands the RT thread permission to snprintf into this very
// buffer while RCLCPP_WARN is still reading it — one tick later at 500 Hz. The
// symptom would be a spliced line (controller name from one rejection, group
// from the previous), on top of being a data race on a plain char array. The
// E-STOP lane above gets away with clear-then-read only because its writer is
// CAS-guarded and fires once per latch transition; this one writes per tick.
//
// Separate from DrainLog so the lifecycle teardown paths can call it before
// they drop drain_timer_ — otherwise a line formatted in the last few
// milliseconds of a session is printed by the FIRST drain of the next one,
// naming a controller/group pairing that may no longer exist.
void RtControllerNode::FlushCommandTypeLog() {
  if (!command_type_log_pending_.load(std::memory_order_acquire)) {
    return;
  }
  RCLCPP_WARN(get_logger(), "Command-type rejected on the RT path: %s",
              command_type_reject_reason_.data());
  command_type_reject_reason_.fill('\0');
  command_type_log_pending_.store(false, std::memory_order_release);
}

// Drain deferred E-STOP log messages (set by TriggerGlobalEstop /
// ClearGlobalEstop).
void RtControllerNode::FlushEstopLog() {
  if (!estop_log_pending_.exchange(false, std::memory_order_acquire)) {
    return;
  }
  // The reason is read BEFORE the latch: a cleared latch retires the reason
  // at the sequence read here, and a trigger landing between a latch load and
  // a later read would have its live reason retired. A latch found up is
  // read again, so a trigger that landed after the first read is logged with
  // its own reason rather than the cleared one.
  std::array<char, kEstopReasonBytes> reason{};
  const std::optional<std::uint64_t> seq = ReadEstopReason(reason);
  if (global_estop_.load(std::memory_order_acquire)) {
    (void)ReadEstopReason(reason);
    RCLCPP_ERROR(get_logger(), "GLOBAL E-STOP triggered: %s", reason.data());
  } else {
    RCLCPP_INFO(get_logger(), "GLOBAL E-STOP cleared (was: %s)", reason.data());
    // Retire exactly the reason just logged (#935). A trigger that wrote
    // since has moved the sequence on, so its reason stays readable; one
    // still writing made the read fail, and retires nothing.
    if (seq.has_value()) {
      estop_reason_cleared_seq_.store(*seq, std::memory_order_release);
    }
  }
}

// File I/O and diagnostic logging stay exclusively in the log thread (Core 4).
void RtControllerNode::DrainLog() {
  // L2 under the log-timer executor's ros2:callback_* (L1) — the CSV drain +
  // deferred E-STOP log + timing-summary print body on the nrt_logging lane.
  RTC_TRACE_SCOPE("CM::DrainLog");
  // The whole pass holds the drain lock, and a pass that finds the lane shut
  // does nothing: the lifecycle teardown on another thread releases what the
  // pass reads, and a pass picked up before drain_timer_ went still runs
  // (#932, #935). This is the logging lane, not the RT path, and the
  // producers stay lock-free.
  const std::lock_guard<std::mutex> lock(drain_mutex_);
  if (!drain_armed_) {
    return;
  }

  // Drain per-tick CM timing samples → CSV. Producer is the RT thread; this
  // drain runs at the log-thread cadence (10 ms timer ⇒ ≤5 samples/drain
  // at the default 500 Hz; scales as control_rate / 100). Controller-owned
  // data CSVs are drained by each controller's
  // own ControllerLogSet timer (Phase C) — not from here.
  cm_timing_producer_.Drain(
      [this](const urtc::RtTickTimingSample& s) { cm_timing_logger_.Log(s); });

  // Drain the rt_callback lane the same way (issue #349). Producer is the
  // rt_callback thread rather than the RT loop, so this can outpace the CM
  // lane: one row per device state callback, i.e. per active state lane per
  // arrival, not one per tick.
  rt_callback_timing_producer_.Drain(
      [this](const urtc::RtTickTimingSample& s) { rt_callback_timing_logger_.Log(s); });

  // Drain the deferred /system/estop_status publish (issue #198 Phase 3).
  // The latch is what stops the actuators; this topic reports it, so it rides
  // the aux lane rather than a plain publish on the RT thread. Publishing the
  // latch's value at drain time (not a value captured at trigger time) is
  // what makes a trigger/clear pair landing between two drains converge on
  // the final state instead of a stale one. The value is latch OR an open
  // clear-verification window (issue #588, decision Q13): a clear the window
  // refuses never shows a false edge, and a verified one shows false only
  // once the controller's output is actually back on the wire.
  if (estop_status_pending_.exchange(false, std::memory_order_acquire)) {
    PublishEstopStatus(EstopStatusValue());
  }

  FlushEstopLog();

  // Drain the deferred command-type rejection line (issue #342).
  FlushCommandTypeLog();

  // Print timing summary when signalled by the RT thread. Each print is
  // followed by a Reset() so the reported mean/max reflect the most recent
  // kTimingSummaryInterval ticks (≈2 s at the default 500 Hz; scales
  // inversely with control_rate), not the whole session — old start-up
  // spikes would otherwise permanently skew the window stats. Detailed
  // per-tick percentiles / over-budget counts live in cm_timing_log.csv.
  // The rt_controller_node owns cumulative counters (overruns, skips,
  // pub_drops, timing_drops) separately, so they are unaffected by the
  // reset.
  //
  // The window that closed is the buffer the RT loop switched away from
  // (#935); it records into the other one meanwhile, and does not switch back
  // until the flag is lowered — after the Reset() below, never before.
  if (print_timing_summary_.load(std::memory_order_acquire)) {
    auto& closed_window =
        timing_profilers_[timing_profiler_active_.load(std::memory_order_relaxed) ^ 1U];
    int idx = active_controller_idx_.load(std::memory_order_acquire);
    const auto overruns = rt_loop_.OverrunCount();
    const auto skips = rt_loop_.SkipCount();
    const auto nrt_pub_drops = nrt_publish_buffer_.drop_count();
    const auto timing_drops = cm_timing_producer_.DropCount();
    const auto rt_callback_timing_drops = rt_callback_timing_producer_.DropCount();

    // Window elapsed semantics differ by mode:
    //   sim   — controller is in lock-step with the simulator step, so the
    //           controller-perceived window length is the nominal
    //           `samples × dt`, regardless of the wall-clock RTF
    //   robot — RT loop runs against wall-clock deadlines (clock_nanosleep
    //           TIMER_ABSTIME), so wall delta between consecutive prints is
    //           the meaningful "real time" the CM observed
    // First print since (re)activation falls through to the nominal form so
    // the very first line still reads as "≈2.0s" instead of the time elapsed
    // since steady_clock epoch.
    constexpr double kUsToS = 1e-6;
    const auto window_count = closed_window.GetStats().count;
    const auto wall_now = std::chrono::steady_clock::now();
    double elapsed_s = static_cast<double>(window_count) * budget_us_ * kUsToS;
    if (!use_sim_time_sync_ && last_summary_wall_.time_since_epoch().count() != 0) {
      elapsed_s = std::chrono::duration<double>(wall_now - last_summary_wall_).count();
    }
    last_summary_wall_ = wall_now;

    // Sim: WaitForNextTick runs the sim-sync barrier and never reaches the
    // base class's overrun bookkeeping (periodic_rt_thread.hpp: CV-driven
    // subclasses get none), so the counter is structurally 0 there and must
    // not read as "no overruns" (#551). The RT-budget sensor in sim is
    // cm_timing_log.csv (plot_rtc_log --stats, "Overruns" row).
    const std::string overruns_str =
        use_sim_time_sync_ ? std::string("n/a(sim)") : std::to_string(overruns);

    RCLCPP_INFO(get_logger(),
                "%s  overruns=%s  skips=%lu  nrt_pub_drops=%lu  timing_drops=%lu  "
                "rt_cb_timing_drops=%lu",
                closed_window
                    .Summary(idx >= 0 && static_cast<std::size_t>(idx) < controllers_.size()
                                 ? std::string(controllers_[static_cast<std::size_t>(idx)]->Name())
                                 : std::string("<none>"),
                             elapsed_s)
                    .c_str(),
                overruns_str.c_str(), static_cast<unsigned long>(skips),
                static_cast<unsigned long>(nrt_pub_drops), static_cast<unsigned long>(timing_drops),
                static_cast<unsigned long>(rt_callback_timing_drops));

    // Sim-sync barrier health (issue #566): steps whose partner state came
    // more than a period late. A handful from dropped messages is noise; a
    // steady stream names a group that should not be in the tick mask.
    const auto slow = sim_slow_steps_.load(std::memory_order_relaxed);
    if (use_sim_time_sync_ && slow != sim_slow_steps_reported_) {
      const std::uint32_t late = sim_slow_mask_.exchange(0, std::memory_order_relaxed);
      std::string names;
      for (std::size_t slot = 0; slot < slot_to_group_name_.size(); ++slot) {
        if (((late >> slot) & 1U) != 0U) {
          names += (names.empty() ? "'" : ", '") + slot_to_group_name_[slot] + "'";
        }
      }
      RCLCPP_WARN(get_logger(),
                  "sim sync: %lu step(s) waited more than one period for %s — a group published "
                  "at a decimated rate or as fake_response must be left out of "
                  "sim_sync_tick_devices; occasional ones are dropped state messages",
                  static_cast<unsigned long>(slow - sim_slow_steps_reported_),
                  names.empty() ? "a device" : names.c_str());
      sim_slow_steps_reported_ = slow;
    }
    closed_window.Reset();
    print_timing_summary_.store(false, std::memory_order_release);
  }
}

// ── RT loop (rtc::PeriodicRtThread) ─────────────────────────────────────────
//
// The base provides the deterministic clock_nanosleep TIMER_ABSTIME schedule
// + overrun detection + skip recovery + Pause/Resume scaffolding.
// ControlLoopThread overrides the wakeup primitive (CV in simulation mode),
// the overrun reaction (E-STOP at kMaxConsecutiveOverruns), the abort path
// (sim-sync timeout shutdown), and the stop wake (notify the CV). The tick
// body is forwarded into RtControllerNode::ControlLoop() + the 50 Hz
// watchdog; everything else is shared with the MPC solve thread.

void RtControllerNode::ControlLoopThread::OnTick() noexcept {
  owner_->ControlLoop();
  // kWatchdogCheckHz watchdog — the divisor is control_rate / kWatchdogCheckHz,
  // resolved at parameter load so the check cadence is the same wall-clock rate
  // at every supported control_rate (see watchdog_check_divisor_).
  static thread_local std::uint32_t timeout_tick = 0;
  if (owner_->enable_estop_ && ++timeout_tick % owner_->watchdog_check_divisor_ == 0) {
    RTC_TRACE_SCOPE("CM::CheckTimeouts");
    owner_->CheckTimeouts();
  }
}

rtc::PeriodicRtThread::WaitResult RtControllerNode::ControlLoopThread::WaitForNextTick() noexcept {
  if (!owner_->use_sim_time_sync_) {
    // Real-robot mode: defer to the base's clock_nanosleep schedule +
    // overrun bookkeeping.
    return rtc::PeriodicRtThread::WaitForNextTick();
  }

  // Simulation mode: block on /joint_states arrival. The base's deadline
  // overrun detection is intentionally bypassed here (sim cadence is
  // dictated by the simulator, not a fixed period).
  //
  // poll() on the wake eventfd rather than a condition_variable: the producer
  // is the device state callback on the rt_callback executor (FIFO 70) and
  // the consumer is this rt_control thread (FIFO 90). A shared mutex between
  // two SCHED_FIFO threads is exactly the inversion RT-4 forbids, and the
  // eventfd counter makes the wake edge impossible to miss without one
  // (issue #198 §3).
  if (!rclcpp::ok()) {
    return WaitResult::kAbort;
  }
  const int sim_fd = owner_->sim_wake_eventfd_.load(std::memory_order_acquire);
  if (sim_fd < 0) {
    return WaitResult::kAbort;
  }

  // One tick per simulator STEP, not per state message (issue #566). The
  // simulator publishes every device group's joint state as a separate
  // message, so a wake is only a prompt to look: proceed once every slot in
  // the tick mask has a sequence the last tick did not consume, otherwise
  // poll again for what is left of the timeout. The non-semaphore read still
  // collapses a burst into one look, and the sequences — not the eventfd
  // count — decide, so neither an early nor a late partner message can split
  // a step into two ticks.
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(owner_->sim_sync_timeout_sec_));
  const std::uint32_t mask = owner_->sim_tick_slot_mask_;
  // Slots of the mask that have / have not moved past the last tick.
  const auto advanced_slots = [this, mask](std::array<std::uint32_t, rtc::kMaxDevices>& seq) {
    std::uint32_t adv = 0;
    for (std::size_t slot = 0; slot < seq.size(); ++slot) {
      if (((mask >> slot) & 1U) == 0U) {
        continue;
      }
      seq[slot] = owner_->sim_state_seq_[slot].load(std::memory_order_acquire);
      if (seq[slot] != sim_seen_seq_[slot]) {
        adv |= 1U << slot;
      }
    }
    return adv;
  };
  std::array<std::uint32_t, rtc::kMaxDevices> seq{};
  // First wake of this step that saw some but not all of the mask.
  bool partial = false;
  std::chrono::steady_clock::time_point partial_since{};
  std::uint32_t late = 0;
  const auto abort_naming_missing = [&]() noexcept {
    owner_->sim_missing_mask_.store(mask & ~advanced_slots(seq), std::memory_order_release);
    return WaitResult::kAbort;
  };

  for (;;) {
    const auto left_ms =
        std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now())
            .count();
    if (left_ms <= 0) {
      return abort_naming_missing();  // the step never completed
    }

    struct pollfd pfd {};

    pfd.fd = sim_fd;
    pfd.events = POLLIN;
    const int rc = poll(&pfd, 1, static_cast<int>(left_ms));
    if (rc <= 0) {
      // 0 = the simulator went quiet for the whole timeout; <0 = poll error
      // (EINTR included — shutdown takes the same abort path as before).
      return abort_naming_missing();
    }

    eventfd_t val{};
    static_cast<void>(eventfd_read(sim_fd, &val));

    if (!rclcpp::ok()) {
      return WaitResult::kAbort;
    }
    if (stop_nudged_.load(std::memory_order_acquire)) {
      // RequestStop() has already requested the jthread stop; the base loop
      // observes it right after this returns and exits without a tick.
      return WaitResult::kProceed;
    }

    const std::uint32_t adv = advanced_slots(seq);
    if (adv == mask) {
      for (std::size_t slot = 0; slot < seq.size(); ++slot) {
        if (((mask >> slot) & 1U) != 0U) {
          sim_seen_seq_[slot] = seq[slot];
        }
      }
      if (partial && std::chrono::steady_clock::now() - partial_since >
                         std::chrono::nanoseconds(static_cast<std::int64_t>(PeriodNs()))) {
        owner_->sim_slow_steps_.fetch_add(1, std::memory_order_relaxed);
        owner_->sim_slow_mask_.fetch_or(late, std::memory_order_relaxed);
      }
      return WaitResult::kProceed;
    }
    if (adv != 0U && !partial) {
      partial = true;
      partial_since = std::chrono::steady_clock::now();
      late = mask & ~adv;
    }
  }
}

void RtControllerNode::ControlLoopThread::ArmSimSync() noexcept {
  for (std::size_t slot = 0; slot < sim_seen_seq_.size(); ++slot) {
    sim_seen_seq_[slot] = owner_->sim_state_seq_[slot].load(std::memory_order_acquire);
  }
  stop_nudged_.store(false, std::memory_order_release);
}

void RtControllerNode::ControlLoopThread::OnOverrun(std::uint64_t consecutive) noexcept {
  if (consecutive >= RtControllerNode::kMaxConsecutiveOverruns) {
    static_cast<void>(owner_->TriggerGlobalEstop("consecutive_overrun"));
  }
}

void RtControllerNode::ControlLoopThread::OnLoopAborted() noexcept {
  if (!owner_->use_sim_time_sync_) {
    return;
  }
  // Terminal one-shot (the loop has exited): name the device groups whose
  // state never completed the step, so a single silent group is not reported
  // as a crashed simulator (issue #566).
  std::array<char, 160> missing{};
  std::size_t used = 0;
  const std::uint32_t miss = owner_->sim_missing_mask_.load(std::memory_order_acquire);
  for (std::size_t slot = 0; slot < owner_->slot_to_group_name_.size(); ++slot) {
    if (((miss >> slot) & 1U) != 0U && used < missing.size()) {
      const int n = std::snprintf(missing.data() + used, missing.size() - used, "%s'%s'",
                                  used == 0 ? "" : ", ", owner_->slot_to_group_name_[slot].c_str());
      used += n > 0 ? static_cast<std::size_t>(n) : 0;
    }
  }
  RCLCPP_FATAL(owner_->get_logger(),
               "Simulation sync timeout (%.1f s): no complete step — state never arrived from "
               "%s. %s Shutting down.",
               owner_->sim_sync_timeout_sec_, used == 0 ? "any device group" : missing.data(),
               used == 0 ? "The simulator may have crashed."
                         : "A group the simulator publishes at a decimated rate or as "
                           "fake_response must be left out of sim_sync_tick_devices.");
  static_cast<void>(owner_->TriggerGlobalEstop("sim_sync_timeout"));
  rclcpp::shutdown();
}

void RtControllerNode::ControlLoopThread::OnRequestStop() noexcept {
  // Sim mode wait blocks on sim_wake_eventfd_; nudge it so RequestStop / Join
  // observe the stop_token without waiting out sim_sync_timeout_sec_.
  // The flag first: the barrier re-polls on a wake that did not complete a
  // step, and it must tell this wake from a state arrival (issue #566).
  stop_nudged_.store(true, std::memory_order_release);
  const int sim_fd = owner_->sim_wake_eventfd_.load(std::memory_order_acquire);
  if (sim_fd >= 0) {
    static_cast<void>(eventfd_write(sim_fd, 1));
  }
}

bool RtControllerNode::ControlLoopThread::JitterMeaningful() const noexcept {
  // Real-robot mode uses the deadline-driven default wait → |actual_period
  // − budget| is true RT jitter. Sim mode blocks on sim_wake_eventfd_ until the
  // simulator publishes /joint_states, so the cadence is dictated by
  // MuJoCo step completion (max_rtf, viewer load, OS schedule) rather than
  // a fixed period — comparing against a 2 ms budget would just report
  // sim-cadence noise as jitter. The base then leaves jitter_us at 0.0
  // for sim CSVs while the t_state/compute/publish/total_us measurements
  // (which run identically in both modes) stay live.
  return !owner_->use_sim_time_sync_;
}

void RtControllerNode::StartRtLoop(const urtc::ThreadConfig& rt_cfg) {
  rt_loop_.SetTimingProducer<urtc::kCmTimingBufferCapacity>(&cm_timing_producer_);
  if (use_sim_time_sync_) {
    RCLCPP_INFO(get_logger(), "RT loop: simulation sync mode (one tick per step, timeout=%.1f s)",
                sim_sync_timeout_sec_);
  }
  urtc::PeriodicRtThreadConfig pcfg{};
  pcfg.thread_config = rt_cfg;
  pcfg.frequency_hz = control_rate_;
  rt_loop_.ArmSimSync();
  rt_loop_.Start(pcfg);
}

void RtControllerNode::StopRtLoop() {
  rt_loop_.Join();
}
