#ifndef RTC_BASE_PUBLISH_BUFFER_HPP_
#define RTC_BASE_PUBLISH_BUFFER_HPP_

// Lock-free single-producer / single-consumer (SPSC) ring buffer for
// offloading ROS2 publish() calls from the RT control thread to a
// dedicated non-RT publish thread.
//
// Constraints:
//   - Exactly ONE producer thread (the RT loop).
//   - Exactly ONE consumer thread (the publish thread).
//   - Push() called only from the producer; Pop() called only from the
//   consumer.
//
// Design rationale:
//   DDS serialization and transport are unbounded-latency operations.
//   Moving all publish() calls off the RT path eliminates ~60-200 µs of
//   variable overhead per tick.  The publish thread consumes snapshots
//   and performs all DDS work on a non-RT core.

#include "rtc_base/types/types.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>

namespace rtc {

// Snapshot of all data needed for ROS2 publishing in one control tick.
// Populated by the RT loop (producer), consumed by the publish thread.
struct PublishSnapshot {
  // ── Per-group data slots (RT-safe fixed-size) ──────────────────────────
  static constexpr int kMaxGroups = 8;

  struct GroupCommandSlot {
    int num_channels{0};         // from controller output (command channels)
    int actual_num_channels{0};  // from device state (state channels for GUI)
    // Wall-clock nanoseconds (CLOCK_REALTIME) captured by the RT loop at tick
    // start, mirrored per-group from PublishSnapshot::stamp_ns. Backends stamp
    // the JointCommand header from this so /<key>/joint_command shares the ROS
    // wall-clock time axis (rosbag/tf2/message_filters compatible). NOT for
    // staleness/watchdog decisions — those use monotonic steady_clock.
    int64_t stamp_ns{0};
    std::array<double, kMaxDeviceChannels> commands{};
    std::array<double, kMaxDeviceChannels> goal_positions{};
    std::array<double, kMaxDeviceChannels> target_positions{};
    std::array<double, kMaxDeviceChannels> target_velocities{};
    std::array<double, kMaxDeviceChannels> trajectory_positions{};
    std::array<double, kMaxDeviceChannels> trajectory_velocities{};
    // Per-joint feedforward torque (Nm) — mirrors DeviceOutput::feedforward.
    // Consumed by the backend only when command_type == kPdFeedforward.
    std::array<double, kMaxDeviceChannels> feedforward{};
    // Per-joint PD gains and the servo's velocity target — mirror
    // DeviceOutput::pd_kp / pd_kd / pd_velocities / has_pd_gains. Copied only
    // when has_pd_gains is set; the backend forwards them only for
    // kPdFeedforward and only when they cover every command channel.
    std::array<double, kMaxDeviceChannels> pd_kp{};
    std::array<double, kMaxDeviceChannels> pd_kd{};
    std::array<double, kMaxDeviceChannels> pd_velocities{};
    bool has_pd_gains{false};
    // Resolved per-group command type (DeviceOutput::command_type override
    // collapsed against the global default by the RT loop). The backend reads
    // this — NOT the snapshot-global command_type — so mixed-command output
    // (arm=kPosition, hand=kPdFeedforward) dispatches correctly per group.
    CommandType command_type{CommandType::kPosition};
    std::array<double, kMaxDeviceChannels> actual_positions{};
    std::array<double, kMaxDeviceChannels> actual_velocities{};
    std::array<double, kMaxDeviceChannels> efforts{};
    // Motor-space data (hand motor encoder values)
    int num_motor_channels{0};
    std::array<double, kMaxDeviceChannels> motor_positions{};
    std::array<double, kMaxDeviceChannels> motor_velocities{};
    std::array<double, kMaxDeviceChannels> motor_efforts{};
    // Sensor data (hand device)
    std::array<int32_t, kMaxSensorChannels> sensor_data{};
    std::array<int32_t, kMaxSensorChannels> sensor_data_raw{};
    int num_sensor_channels{0};
    // Inference output
    std::array<float, kMaxInferenceValues> inference_output{};
    bool inference_valid{false};
    int num_inference_values{0};
    GoalType goal_type{GoalType::kJoint};

    // ── TF source poses for kRobotTransforms publish role ──────────────
    // RT loop fills these from FK results when the controller is configured
    // to broadcast a TFMessage. Publish thread reads them from
    // PublishOwnedTopicsFromSnapshot via the TfFrameSlot indirection in
    // owned_topics.cpp.
    //
    // Note: controller-owned non-RT data (grasp_state / wbc_state /
    // tof_snapshot) used to live in this slot too. As of the
    // PublishRole-owned isolation sprint, each controller owns its own
    // SeqLock<T> for those payloads — CM no longer mediates them.
    Pose arm_tip_pose{};
    bool arm_tip_pose_valid{false};
    Pose virtual_tcp_pose{};
    bool virtual_tcp_pose_valid{false};
    // Per-task-link world-frame poses (kMaxTaskLinks = 8). Generic — slot
    // meaning is controller-specific (fingertip, elbow, mounting plate, …).
    // Mirrors ControllerOutput::task_link_poses; RT loop copies output → snap.
    std::array<Pose, kMaxTaskLinks> task_link_poses{};
    std::array<bool, kMaxTaskLinks> task_link_pose_valid{};
  };

  std::array<GroupCommandSlot, kMaxGroups> group_commands{};
  int num_groups{0};

  // ── Shared data (group-independent) ────────────────────────────────────
  // Per-group command type now lives in GroupCommandSlot::command_type (mixed
  // commands need per-device modes); the dispatch reads that, not a top-level
  // field. No group-independent command_type is kept here.
  std::array<double, kTaskSpaceDim> actual_task_positions{};

  // Topic-boundary header stamp: wall-clock nanoseconds (CLOCK_REALTIME),
  // captured once per tick by the RT loop. Consumed by owned_topics.cpp for
  // grasp_state / wbc_state / transforms header.stamp and mirrored into each
  // GroupCommandSlot::stamp_ns for JointCommand. Internal timing/watchdog paths
  // keep using monotonic steady_clock — do NOT use this for staleness checks.
  int64_t stamp_ns{0};

  // Active controller index (for topic config lookup in publish thread)
  int active_controller_idx{0};
};

// SPSC ring buffer of capacity N entries (N must be a power of 2).
// Identical pattern to SpscLogBuffer — see log_buffer.hpp.
template <std::size_t N>
class SpscPublishBuffer {
  static_assert(N > 0 && (N & (N - 1)) == 0, "N must be a power of 2");

 public:
  // Called from the RT thread.  Returns false (and drops the entry) if the
  // buffer is full — no blocking, no allocation.
  [[nodiscard]] bool Push(const PublishSnapshot& entry) noexcept {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = (head + 1) & (N - 1);

    if (next == cached_tail_) [[unlikely]] {
      cached_tail_ = tail_.load(std::memory_order_acquire);
      if (next == cached_tail_) [[unlikely]] {
        drop_count_.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
    }

    buffer_[head] = entry;
    head_.store(next, std::memory_order_release);
    return true;
  }

  // Called from the publish thread.  Returns false when the buffer is empty.
  [[nodiscard]] bool Pop(PublishSnapshot& out) noexcept {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);

    if (tail == cached_head_) {
      cached_head_ = head_.load(std::memory_order_acquire);
      if (tail == cached_head_) {
        return false;
      }
    }

    out = buffer_[tail];
    tail_.store((tail + 1) & (N - 1), std::memory_order_release);
    return true;
  }

  [[nodiscard]] uint64_t drop_count() const noexcept {
    return drop_count_.load(std::memory_order_relaxed);
  }

 private:
  std::array<PublishSnapshot, N> buffer_{};

  // Separate cache lines to avoid false sharing between producer and consumer.
  alignas(kCacheLineSize) std::atomic<std::size_t> head_{0};
  std::size_t cached_tail_{0};

  alignas(kCacheLineSize) std::atomic<std::size_t> tail_{0};
  std::size_t cached_head_{0};

  alignas(kCacheLineSize) std::atomic<uint64_t> drop_count_{0};
};

// 512 slots ≈ 1 s at the default 500 Hz `control_rate` (proportionally less
// at higher rates; e.g. ~250 ms at 2 kHz).  Matches ControlLogBuffer capacity.
inline constexpr std::size_t kPublishBufferCapacity = 512;
using ControlPublishBuffer = SpscPublishBuffer<kPublishBufferCapacity>;

// Snapshot lane consumed by the nrt_callback core
// (controller.PublishNonRtSnapshot — controller-owned non-RT topics:
// kRobotTransforms, plus the SeqLock-owned ones).  Sized for a small
// burst margin only (16 slots ≈ 32 ms at 500 Hz, 3 ms at 5 kHz); the consumer
// drains every tick so deep queueing is wasted memory and adds publish
// latency.
//
// Producer-side fan-out invariant (RtControllerNode ControlLoop): the same
// PublishSnapshot is pushed by value into ControlPublishBuffer and
// NrtPublishBuffer in the same tick. Pop() then writes a fresh copy into each
// consumer's `out` parameter, so the two drain threads observe independent
// by-value copies — no aliasing or shared mutation between the actuator and
// non-RT publish lanes. Drop counters are tracked per-buffer.
inline constexpr std::size_t kNrtPublishBufferCapacity = 16;
using NrtPublishBuffer = SpscPublishBuffer<kNrtPublishBufferCapacity>;

}  // namespace rtc

#endif  // RTC_BASE_PUBLISH_BUFFER_HPP_
