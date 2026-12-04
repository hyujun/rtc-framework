#ifndef RTC_BASE_TYPES_HPP_
#define RTC_BASE_TYPES_HPP_

// Shared compile-time constants and plain-data structures used by all packages
// in the RTC framework.

#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

namespace rtc {

// ── Hardware cache line size (shared across all threading primitives)
// ───────── Use a fixed constant to avoid -Winterference-size across
// compiler/CPU combos.
inline constexpr std::size_t kCacheLineSize = 64;

// ── Compile-time constants
// ─────────────────────────────────────────────────────
//
// Naming convention (read carefully — the distinction is load-bearing for
// the framework's robot-agnostic property):
//
//   kNum*  : default value used when YAML omits the field. Per-device count
//            is set at runtime via DeviceState::num_channels (or analogous).
//            Code MUST NOT assume the actual count equals the kNum* default.
//   kMax*  : compile-time UPPER-BOUND capacity. Sized so that std::array
//            members of DeviceState/ControllerState etc. stay trivially
//            copyable (SeqLock-compatible) and avoid any heap allocation on
//            the RT path. New robots/devices stay within these bounds; if
//            you need to exceed one, raise the constant — never branch on it.
//
// kNumRobotJoints == 6 reflects the most common manipulator class (UR5/UR10/
// Franka-like 6/7-DOF). It is a default, not an assumption — algorithms in
// rtc_* packages must operate on runtime num_channels.
inline constexpr int kNumRobotJoints =
    6;  // default channel count; actual DOF from YAML (num_channels)
inline constexpr int kMaxRobotDOF = 12;         // upper-bound DOF (covers 7-DOF arms + redundancy)
inline constexpr int kMaxDeviceChannels = 64;   // upper-bound per DeviceState array
inline constexpr int kMaxSensorChannels = 128;  // upper-bound sensor channels per device
inline constexpr int kMaxInferenceValues = 64;  // upper-bound ONNX output values per device
inline constexpr int kTaskSpaceDim = 6;         // SE(3) DOF — geometry constant, not configurable

// Default fallback limits (used when device config is unavailable)
inline constexpr double kDefaultMaxJointVelocity = 2.0;  // rad/s
inline constexpr double kDefaultMaxJointTorque = 150.0;  // N·m

// ── RT control loop rate ────────────────────────────────────────────────────
//
// The RT control loop rate is a runtime YAML parameter (`control_rate`) — the
// framework is rate-agnostic and supports the entire range below. The values
// here are *defaults / bounds*, not assumptions. Code on the RT path that
// needs a per-tick dt MUST derive it from the configured rate (e.g. via
// `RTControllerInterface::GetDefaultDt()` or `ControllerState::dt` filled by
// the controller manager). Hard-coding `0.002` or `500.0` anywhere on the RT
// path violates the rate-agnostic contract.
//
// kDefaultControlRateHz is *only* used when:
//   1. YAML omits `control_rate` (declare_parameter default), or
//   2. A defensive fallback fires because `control_rate_` was somehow zero.
// The fallback path (2) is a misconfiguration signal — see callers for the
// log/error each invocation produces.
inline constexpr double kDefaultControlRateHz = 500.0;
inline constexpr double kMinControlRateHz = 100.0;                           // lower design bound
inline constexpr double kMaxControlRateHz = 5000.0;                          // upper design bound
inline constexpr double kDefaultControlDtSec = 1.0 / kDefaultControlRateHz;  // 2 ms

// Generic per-device array capacities used by rtc_* compile-time POD types.
// The runtime count comes from each device's YAML sensor_layout — these
// constants are only upper bounds for std::array dimensions on the RT path.
// Sized generously so future devices stay within the bound; if you need to
// exceed one, raise the constant — never branch on it.
//
// kMaxSensorGroups : DeviceState inference-enable / per-group sensor blocks.
// kMaxTaskLinks    : ControllerOutput task-link pose array (any FK frame the
//                    controller publishes alongside its joint command —
//                    fingertip, virtual TCP, elbow, mounting plate, etc.).
inline constexpr int kMaxSensorGroups = 8;
inline constexpr int kMaxTaskLinks = 8;

// Floating-base and IMU lane widths.
//
// kMaxImuSites        : IMU sites per device in `DeviceState::imu` — the one
//                       CAPACITY here. Two covers a trunk-mounted pair; a third
//                       site raises the constant, never a branch on it.
// kBasePoseDim        : p_xyz + q_xyzw — the free-flyer configuration width.
// kBaseTwistDim       : v_xyz + ω_xyz.
// kImuChannelsPerSite : gyro 3 + accelerometer 3.
// kImuOrientationDim  : q_xyzw — a producer-fused site orientation.
// The last four are geometry, not capacity: they name the layout a consumer
// indexes by, so they are spelled once here rather than as 7 / 6 / 6 / 4
// literals at the producer, the mirror seam and every reader.
inline constexpr int kMaxImuSites = 2;
inline constexpr int kBasePoseDim = 7;
inline constexpr int kBaseTwistDim = 6;
inline constexpr int kImuChannelsPerSite = 6;
inline constexpr int kImuOrientationDim = 4;

// ── C++20 Concepts
// ───────────────────────────────────────────────────────────── Constrains
// template parameters to floating-point types (double, float, etc.). Used for
// gain parameters and filter coefficients in downstream packages (e.g.
// bessel_filter.hpp, kalman_filter.hpp).
template <typename T>
concept FloatingPointType = std::floating_point<T>;

// Constrains types to be usable in lock-free primitives (SeqLock, SPSC
// buffers).
template <typename T>
concept TriviallyCopyableType = std::is_trivially_copyable_v<T>;

// ── Data structures (aggregate, zero-initialised by default)
// ──────────────────

// A per-slot device mask is one uint64_t, so the slot capacity must fit in it.
// Raising kMaxDeviceChannels past 64 is allowed by the "never branch on it"
// rule above, but it silently truncates every hole_mask — so it has to fail
// here instead, and the fix is a wider mask type, not a wider bound alone.
static_assert(kMaxDeviceChannels <= std::numeric_limits<uint64_t>::digits,
              "DeviceState::hole_mask is a uint64_t — widen it with kMaxDeviceChannels");

// Bits [0, n) of a per-slot device mask, saturating at both ends.
//
// The one place the two boundary rules of DeviceState::hole_mask live, because
// both the producer (integrated_bringup's WriteJointStateToCache) and the
// consumer (rtc_controller_interface's IsDeviceReadable) need the same answer
// and neither package includes the other:
//
//   n <= 0                    → 0         no slot is required / none was
//       written. For the gate this is what makes an unresolved model_dim
//       degrade to a plain validity check instead of demanding bits.
//   n >= kMaxDeviceChannels   → all ones  that many slots exist and no more,
//       so asking for more is asking for all of them. Writing the shift
//       directly would be undefined behaviour once n reaches the mask's width,
//       and at today's capacity those two bounds COINCIDE — the saturating
//       branch is the DEFAULT path for a full-width model, not a corner.
[[nodiscard]] constexpr uint64_t SlotMaskBelow(int n) noexcept {
  if (n <= 0)
    return 0;
  if (n >= kMaxDeviceChannels)
    return ~static_cast<uint64_t>(0);
  return (static_cast<uint64_t>(1) << n) - 1;
}

// Unified device state — used for all device groups (robot arm, hand, gripper,
// …)
struct DeviceState {
  int num_channels{0};
  std::array<double, kMaxDeviceChannels> positions{};
  std::array<double, kMaxDeviceChannels> velocities{};
  std::array<double, kMaxDeviceChannels> efforts{};  // torques for robot arm
  // Per-slot freshness of the `positions` lane (issue #284).
  //
  // Bit i set  ⇒ slot i was NOT written by the most recent state message, so
  //              positions[i] still holds whatever the PERSISTENT cache had
  //              before (initially 0).
  // Bit i clear⇒ no such claim.
  //
  // POSITIONS ONLY — the other two lanes have their own masks below. The three
  // are separate fields rather than one because the lanes have DIFFERENT hole
  // structures: a JointState carries `position`, `velocity` and `effort` at
  // three independent lengths, and WriteJointStateToCache copies each under its
  // own, so a slot can be fresh in q and stale in q_dot from the same message.
  //
  // #284 scoped this field to positions (2026-08-05) on the argument that every
  // consumer of the gate indexed q for FK/Jacobian/control-law. That premise
  // did not survive: CombinedModelCache::ExtractFullState reads `velocities`
  // immediately after passing the positions gate, so a lane the gate never
  // judged was already reaching a shipped control law (#446). The scoping
  // decision was right for the consumers of the day and is superseded, not
  // reversed — the gate still asks the positions question, and the lane axis
  // gets its own predicate (rtc::IsLaneReadable) rather than being folded in,
  // so a consumer that only reads q is not closed by a hole in q_dot.
  //
  // `num_channels` cannot express this: it is the WIRE length, and with an
  // active reorder map the slots actually written are the MATCHED reference
  // indices, so a message can be wide enough to pass the width gate while
  // leaving holes behind it. That is the whole of issue #284, and narrowing
  // `num_channels` to mean "fresh" was rejected (#265 decision B) because the
  // same field is already the egress bound in ValidateControllerOutput.
  //
  // POLARITY IS DELIBERATE — a set bit is BAD NEWS, so the aggregate's
  // zero-init means "no holes claimed", which is exactly the answer every
  // producer that predates this field should give. The opposite convention
  // (bit = written) would turn every `DeviceState{}` in the repository into a
  // fully-stale device and fail the gate closed on fixtures and future
  // backends alike. The cost of this choice is that a producer which forgets
  // to fill the mask is silently indistinguishable from a hole-free one; the
  // propagation test in rtc_controller_manager is what covers that.
  //
  // Produced by WriteJointStateToCache (integrated_bringup), carried across
  // the DeviceStateCache→DeviceState copy by RtControllerNode's ReadDeviceState,
  // and consumed by rtc::IsDeviceReadable. kMaxDeviceChannels == 64 is what
  // makes one uint64_t exactly enough — raise both together or not at all.
  uint64_t hole_mask{0};
  // Per-slot freshness of the `velocities` and `efforts` lanes (issue #446).
  //
  // Same polarity, same producer, same propagation seam and same "a producer
  // that never fills it is indistinguishable from a hole-free one" cost as
  // `hole_mask` above — read that comment for all of it. What is NOT the same
  // is the width term: `num_channels` is the POSITION wire length and bounds
  // none of these two, which is exactly why the lanes need their own record.
  //
  // An empty lane is the COMMON case, not a fault. `sensor_msgs/JointState`
  // makes `velocity` and `effort` optional and shipped drivers routinely omit
  // one or both, so a permanently all-ones mask here means "this device does
  // not report that lane" and a consumer of it must refuse rather than read
  // the zero-initialised array as a measurement (#446: an absent effort lane
  // reads as tau_m == 0, which a momentum observer resolves into a fabricated
  // payload rather than an error).
  uint64_t velocity_hole_mask{0};
  uint64_t effort_hole_mask{0};
  // Receipt time and sample counter of the joint lane — the joint-state twins
  // of `inference_recv_steady_ns` / `inference_sequence` below (read that
  // comment for the why of the steady axis, 0 = never received, and a counter
  // beside the clock).
  //
  // They exist so a consumer that fuses the joint lane with another lane (an
  // IMU, a base estimate) can say WHICH joint sample a tick read and how old
  // it is, on the same axis as the other lane's stamp. The only joint receipt
  // time before them was the backend's private watchdog stamp, which no
  // controller can reach.
  //
  // `joint_sequence` counts the state messages the producer wrote into the
  // cache — every one of them, including a message whose slots were all holes
  // (the hole masks above carry that verdict, not this counter), and with no
  // finiteness check of its own. It answers "did a new joint message land",
  // not "is the new message usable".
  int64_t joint_recv_steady_ns{0};
  uint64_t joint_sequence{0};
  // Motor-space data (separate from joint-space, e.g. hand motor encoder
  // values)
  int num_motor_channels{0};
  std::array<double, kMaxDeviceChannels> motor_positions{};
  std::array<double, kMaxDeviceChannels> motor_velocities{};
  std::array<double, kMaxDeviceChannels> motor_efforts{};     // motor currents
  std::array<int32_t, kMaxSensorChannels> sensor_data{};      // post-filter
  std::array<int32_t, kMaxSensorChannels> sensor_data_raw{};  // pre-filter
  int num_sensor_channels{0};
  // Per-sensor-group inference output (e.g. force / displacement per group)
  std::array<float, kMaxInferenceValues> inference_data{};  // device-specific layout × groups
  std::array<bool, kMaxSensorGroups> inference_enable{};    // per-group enable flag
  int num_inference_groups{0};
  // Per-group receipt time and sample counter of the inference (fingertip
  // sensor) lane.
  //
  // WHY, given `inference_enable` already exists. That flag is each backend's
  // OWN verdict, reached by its own rule (mujoco: a per-tip miss counter
  // against `max_consecutive_missed_ticks`; udp_hand: the firmware's
  // `inference_enable` bit copied through). A consumer that needs a DIFFERENT
  // staleness horizon than the backend's — one derived from a deadline rather
  // than a tick count — cannot express it, because the age the flag was
  // computed from is not in the POD. Before these fields, the only receipt
  // time anywhere on this path was the backend's `last_state_ns_`, which the
  // JOINT callback stamps: a device whose joints keep arriving while the
  // sensor lane stops looks fresh by every timestamp a controller can reach,
  // and an old force reads as a new contact.
  //
  // `inference_recv_steady_ns[g]` is CLOCK_MONOTONIC (steady) nanoseconds at
  // the moment the backend accepted that group's most recent sample, and 0
  // means "never received" — the same "no claim" zero-init polarity the hole
  // masks use, so a producer that predates these fields reports exactly what
  // it knows. `header.stamp` is NOT used here: the repo's clock rule keeps
  // freshness on the steady receipt axis (agent_docs/invariants.md).
  //
  // `inference_sequence[g]` counts accepted samples for that group and is
  // monotonic within a run. It answers "did a NEW sample land" without a clock
  // comparison, which is what a consumer needs when two ticks fall inside one
  // sensor period. It is not a wire field — a backend that has no counter of
  // its own leaves it at 0, and a consumer must then fall back to the age.
  //
  // Both are per GROUP (fingertip), not per value: a lane can go quiet on one
  // finger while the others keep reporting, and that is the case these fields
  // exist for. Same mirror-seam caveat as the hole masks — DeviceStateCache holds
  // the twin of each field and RtControllerNode copies them across; a field
  // dropped there compiles and hands controllers a permanent 0, which here
  // reads as "never received" and fails closed rather than silently fresh.
  std::array<int64_t, kMaxSensorGroups> inference_recv_steady_ns{};
  std::array<uint64_t, kMaxSensorGroups> inference_sequence{};
  // Floating-base lane: base pose and twist for a device group whose
  // description has a free-flyer root. A fixed-base group leaves every field
  // at its zero-init and `base_valid` false — the same "no claim" polarity the
  // hole masks and receipt stamps above use, so every producer and fixture
  // that predates this lane reports exactly what it knows.
  //
  // `base_pose` is p_xyz then q_xyzw — the pinocchio free-flyer configuration
  // order, so a consumer can copy it straight into the head of q. `base_twist`
  // is v then ω expressed in the BASE frame (pinocchio LOCAL), never world:
  // the PRODUCER converts, so every consumer reads one convention instead of
  // each guessing the frame.
  //
  // `base_pose` defaults to the IDENTITY pose (zero translation, q = (0,0,0,1))
  // rather than all zeros, the one departure from the zero-init rule above: a
  // zero quaternion is not a rotation, and a consumer that copies the lane
  // into q before looking at `base_valid` would hand pinocchio one. The
  // identity is wrong too — it is a pose the robot is not in — but it is a
  // well-formed wrong, and `base_recv_steady_ns == 0` (never received) is
  // the field that says so; `IsBaseFresh` below reads it.
  //
  // `base_recv_steady_ns` / `base_sequence` are the per-lane twins of
  // `inference_recv_steady_ns` / `inference_sequence` — same steady receipt
  // axis, same 0 = never received, same monotonic-within-a-run counter — read
  // that comment for the why. `base_valid` is the producer's OWN verdict (its
  // miss counter), the same split from the consumer's deadline that
  // `inference_enable` + age makes. Values are HELD under a false flag, not
  // zeroed: "stale" and "never received" are different answers.
  //
  // This lane carries an EXTERNAL base estimate — a simulator's ground truth,
  // a motion-capture system, a vehicle's localisation. A raw IMU is not part
  // of it: an IMU is an input an estimator turns INTO a base estimate, it
  // arrives on its own source at its own rate, and bundling the two under one
  // flag let a dropped IMU sample invalidate the external pose (and a pose
  // source leak in wherever the IMU was read). The IMU lane below is its own.
  //
  // Mirror seam: DeviceStateCache holds the twin of every field and
  // RtControllerNode copies them under DeviceCapability::kFloatingBase; the
  // test that spans the seam is named in architecture-rationale.md.
  std::array<double, kBasePoseDim> base_pose{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, kBaseTwistDim> base_twist{};
  int64_t base_recv_steady_ns{0};
  uint64_t base_sequence{0};
  bool base_valid{false};
  // IMU lane: raw gyro and accelerometer per IMU site, independent of the
  // floating-base lane above.
  //
  // `imu[s]` is gyro xyz [rad/s] then accelerometer xyz [m/s²] in site s's own
  // frame, for the first `num_imu_sites` sites; the rest stay zero. The
  // accelerometer reads SPECIFIC force (a = R_siteᵀ·(p̈ − g)), so a site at
  // rest reads +g along its up axis — the producer passes the sensor's own
  // reading through and does not rotate, debias or gravity-compensate it.
  //
  // Receipt stamp, counter and validity are PER SITE, not per lane, for the
  // same reason the inference lane's are per group: two IMUs on one body may
  // come from different drivers at different rates, and a non-finite sample
  // from one must not make the other unreadable. `imu_recv_steady_ns[s]` and
  // `imu_sequence[s]` follow the inference twins' contract (steady axis,
  // 0 = never received, monotonic within a run); `imu_valid[s]` is the
  // producer's own verdict for that site, with values HELD under a false flag.
  // A consumer that propagates on one site follows that site's counter; which
  // site that is, is the consumer's configuration, not this POD's.
  //
  // Mirror seam: DeviceStateCache holds the twin of every field and
  // RtControllerNode copies them under DeviceCapability::kImuState, the site
  // arrays bounded by `num_imu_sites`; the seam test is named in
  // architecture-rationale.md.
  std::array<std::array<double, kImuChannelsPerSite>, kMaxImuSites> imu{};
  int num_imu_sites{0};
  std::array<int64_t, kMaxImuSites> imu_recv_steady_ns{};
  std::array<uint64_t, kMaxImuSites> imu_sequence{};
  std::array<bool, kMaxImuSites> imu_valid{};
  // Producer orientation of each IMU site: the attitude an IMU's own fusion
  // filter reports beside its raw sample, for the sites whose driver has one.
  //
  // `imu_orientation[s]` is q = R_{R←S}, mapping site s's frame (the frame its
  // gyro and accelerometer read in) into a reference frame R whose z axis
  // points UP, against gravity; R's yaw origin is unspecified, so a consumer
  // treats yaw as a gauge. Hamilton, stored x, y, z, w (Eigen `coeffs()`
  // order — the constructor takes w first). The checkable invariant is that a
  // site at rest reads R_{R←S}·accel ≈ +g·e_z. The PRODUCER converts a
  // driver's own convention into this one, as `base_twist` above does —
  // conjugation, JPL to Hamilton, a fixed reference-axis rotation (NED to
  // z-up), RPY to quaternion — and does nothing else: no renormalisation, no
  // mounting extrinsic, no hemisphere choice (q and −q are one rotation). The
  // norm gate, with its tolerance, is the consumer's.
  //
  // The orientation QUALIFIES site s's raw sample rather than being a lane of
  // its own: a producer updates it only together with an accepted
  // gyro/accelerometer sample and then reports it like the raw values — on
  // every read, held between samples, its flag lowered whenever the site's
  // `imu_valid[s]` is (so `imu_orientation_valid[s]` implies `imu_valid[s]`).
  // It never advances `imu_recv_steady_ns[s]` or `imu_sequence[s]` by itself
  // (an estimator propagates once per new counter, and an orientation-only
  // update would propagate the same gyro sample twice). That makes it coherent
  // with the raw sample at RECEIPT, not at acquisition — a vendor filter's own
  // latency is not represented. `imu_orientation_valid[s]` is the producer's
  // verdict (the vendor's status and finiteness); whether yaw is magnetometer
  // referenced is the consumer's configuration, not this POD's.
  //
  // Unlike `base_pose`, the default is all zeros, not the identity: no
  // consumer copies this q into pinocchio's configuration, and an identity
  // would read as "level" to a tilt check that skipped the flag, where a zero
  // quaternion fails any norm gate. A producer without a fused orientation
  // writes zeros and false. Mirror seam and capability as for `imu` above.
  std::array<std::array<double, kImuOrientationDim>, kMaxImuSites> imu_orientation{};
  std::array<bool, kMaxImuSites> imu_orientation_valid{};
  bool valid{false};
};

// Read the RECEIVE AXIS — the one clock every `*_recv_steady_ns` field and
// every age helper below is measured against.
//
// It exists so the axis has a single spelling. The expression is three lines
// of `std::chrono` that every producer of a receipt stamp has to write, and
// by 2026-09-23 there were five copies of it across three packages, each with
// a comment claiming to use "the same clock the backends use" — true only by
// coincidence, and unverifiable without reading all five. A consumer that
// compares a stamp from one copy against `SensorGroupAgeNs` here is relying on
// that coincidence, so the read belongs next to the helpers that interpret it.
//
// steady_clock, never system_clock: this axis must not move when wall time is
// stepped, which is the whole reason freshness is judged on receipt rather
// than on `header.stamp` (invariants.md). RT-safe — a vDSO read, no allocation
// and no lock, so it is callable from a tick and from a driver callback alike.
[[nodiscard]] inline int64_t SteadyNowNs() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// Age of one sensor group's most recent sample, or a negative value when that
// group has never reported.
//
// The "never received" answer is deliberately NOT "infinitely old": those two
// states differ in what they license. An age says a sample existed and has
// since gone stale; the absence of one says the lane may not exist at all on
// this device, which is a configuration question, not a timing one. Callers
// that only need "is it fresh enough" use IsSensorGroupFresh below, which
// folds both into a single fail-closed bool.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
[[nodiscard]] constexpr int64_t SensorGroupAgeNs(const DeviceState& dev, int group,
                                                 int64_t now_steady_ns) noexcept {
  if (group < 0 || group >= static_cast<int>(kMaxSensorGroups)) {
    return -1;
  }
  const int64_t recv = dev.inference_recv_steady_ns[static_cast<size_t>(group)];
  if (recv <= 0) {
    return -1;
  }
  return now_steady_ns - recv;
}

// Whether a sensor group is both enabled by its backend AND younger than
// `max_age_ns` on the steady receipt axis.
//
// BOTH terms are required and neither subsumes the other: the flag carries the
// backend's own validity (firmware bit, miss counter) which a timestamp cannot
// reconstruct, and the age carries the CONSUMER's deadline, which the flag was
// never computed against. A group that never reported is not fresh, and a
// non-positive `max_age_ns` is treated as "no sample can satisfy this" rather
// than as "no limit" — a deadline of zero is a caller error and the safe
// reading of it is to withhold the lane.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
[[nodiscard]] constexpr bool IsSensorGroupFresh(const DeviceState& dev, int group,
                                                int64_t now_steady_ns,
                                                int64_t max_age_ns) noexcept {
  if (group < 0 || group >= static_cast<int>(kMaxSensorGroups) || max_age_ns <= 0) {
    return false;
  }
  if (!dev.inference_enable[static_cast<size_t>(group)]) {
    return false;
  }
  const int64_t age = SensorGroupAgeNs(dev, group, now_steady_ns);
  return age >= 0 && age <= max_age_ns;
}

// Age of the floating-base lane's most recent sample, or negative when it has
// never reported — SensorGroupAgeNs for the base lane. Spelled here,
// once, so the "never received is not infinitely old" distinction above is not
// re-derived by each consumer of `base_recv_steady_ns`.
[[nodiscard]] constexpr int64_t BaseAgeNs(const DeviceState& dev, int64_t now_steady_ns) noexcept {
  if (dev.base_recv_steady_ns <= 0) {
    return -1;
  }
  return now_steady_ns - dev.base_recv_steady_ns;
}

// Whether the floating-base lane is both valid by its producer's verdict AND
// younger than `max_age_ns` — IsSensorGroupFresh for the base lane, with the
// same two terms for the same reason (the flag carries the producer's miss
// counter, the age carries the consumer's deadline) and the same fail-closed
// readings: never received is not fresh, and a non-positive `max_age_ns`
// withholds the lane rather than lifting the limit.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
[[nodiscard]] constexpr bool IsBaseFresh(const DeviceState& dev, int64_t now_steady_ns,
                                         int64_t max_age_ns) noexcept {
  if (max_age_ns <= 0 || !dev.base_valid) {
    return false;
  }
  const int64_t age = BaseAgeNs(dev, now_steady_ns);
  return age >= 0 && age <= max_age_ns;
}

// Age of IMU site `site`'s most recent sample, or negative when that site has
// never reported or is not one of the device's `num_imu_sites` — the IMU-lane
// twin of SensorGroupAgeNs, with the same "never received is not infinitely
// old" reading.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
[[nodiscard]] constexpr int64_t ImuSiteAgeNs(const DeviceState& dev, int site,
                                             int64_t now_steady_ns) noexcept {
  if (site < 0 || site >= kMaxImuSites || site >= dev.num_imu_sites) {
    return -1;
  }
  const int64_t recv = dev.imu_recv_steady_ns[static_cast<size_t>(site)];
  if (recv <= 0) {
    return -1;
  }
  return now_steady_ns - recv;
}

// Whether IMU site `site` is both valid by its producer's verdict AND younger
// than `max_age_ns` — IsBaseFresh for one IMU site, with the same two terms
// and the same fail-closed readings (never received, a site outside the
// device's count, and a non-positive bound all withhold).
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
[[nodiscard]] constexpr bool IsImuSiteFresh(const DeviceState& dev, int site, int64_t now_steady_ns,
                                            int64_t max_age_ns) noexcept {
  if (max_age_ns <= 0 || site < 0 || site >= kMaxImuSites || site >= dev.num_imu_sites) {
    return false;
  }
  if (!dev.imu_valid[static_cast<size_t>(site)]) {
    return false;
  }
  const int64_t age = ImuSiteAgeNs(dev, site, now_steady_ns);
  return age >= 0 && age <= max_age_ns;
}

// Age of the joint lane's most recent message, or negative when none has
// arrived — the joint-lane twin of BaseAgeNs. There is no IsJointFresh beside
// it on purpose: the joint lane's usability verdict is the hole masks
// (rtc::IsLaneReadable), and this age is the axis a consumer aligns the
// joint lane against another lane's stamp on, not a second verdict.
[[nodiscard]] constexpr int64_t JointAgeNs(const DeviceState& dev, int64_t now_steady_ns) noexcept {
  if (dev.joint_recv_steady_ns <= 0) {
    return -1;
  }
  return now_steady_ns - dev.joint_recv_steady_ns;
}

// Which of the three joint-space lanes a freshness question is about (#446).
//
// Exists so the lane axis is one predicate with a parameter instead of three
// near-identical predicates: the copies would be where the next lane-shaped
// rule drifts, and `IsSlotFresh`'s history in device_readability.hpp is the
// repository's worked example of a hand-rolled copy staying behind after the
// original was strengthened.
enum class StateLane { kPosition, kVelocity, kEffort };

// The per-slot hole mask for `lane`. The one place the lane→field mapping
// lives, because the producer (WriteJointStateToCache) and the consumers
// (rtc::IsLaneReadable and the diagnostics beside it) must agree and neither
// package includes the other — the same reason SlotMaskBelow sits here.
//
// An unknown enumerator answers "all holes" rather than "no holes": this is a
// freshness claim, and the safe answer to a question this function does not
// understand is to withhold the lane, not to certify it.
[[nodiscard]] constexpr uint64_t LaneHoleMask(const DeviceState& dev, StateLane lane) noexcept {
  switch (lane) {
    case StateLane::kPosition:
      return dev.hole_mask;
    case StateLane::kVelocity:
      return dev.velocity_hole_mask;
    case StateLane::kEffort:
      return dev.effort_hole_mask;
  }
  return ~static_cast<uint64_t>(0);
}

struct ControllerState {
  static constexpr int kMaxDevices = 8;
  std::array<DeviceState, kMaxDevices> devices{};
  int num_devices{0};
  // Per-tick period [s]. Filled by RtControllerNode each tick from the
  // configured `control_rate` YAML parameter (1 / control_rate). The
  // initialiser here is a placeholder; controllers must NOT assume the
  // default value reflects the runtime rate. See kDefaultControlDtSec.
  double dt{kDefaultControlDtSec};
  uint64_t iteration{0};

  // Session-relative time in seconds, filled by CM RT loop before each
  // Compute() dispatch. Real robot: steady time since the first tick. Sim
  // (use_sim_time_sync): iteration × dt — one tick is one simulator step, and
  // the wall time spent waiting on the simulator is not time the controlled
  // world lived through (issue #566). Controllers must
  // read this for any timestamp embedded in logs/telemetry — calling
  // chrono::*::now() inside Compute() bypasses the shared session origin
  // and breaks cross-controller log alignment. The origin is captured at
  // the very first RT tick (loop_count_ == 0) and is NEVER reset on
  // controller switch.
  double t_relative_s{0.0};
};

// kPdFeedforward: PD position-servo backbone (values = position target) PLUS a
// per-joint feedforward torque overlay (DeviceOutput::feedforward). Used for the
// mixed-command case (e.g. WBC arm = kPosition, hand = kPdFeedforward). The wire
// format (rtc_msgs/JointCommand) carries the matching "pd_feedforward" string;
// mujoco_sim injects feedforward into qfrc_applied. Real position-only backends
// fall back to position tracking (they ignore the feedforward channel).
enum class CommandType { kPosition, kTorque, kPdFeedforward };
enum class GoalType : uint8_t { kJoint, kTask };

[[nodiscard]] inline constexpr const char* GoalTypeToString(GoalType g) noexcept {
  switch (g) {
    case GoalType::kJoint:
      return "joint";
    case GoalType::kTask:
      return "task";
  }
  return "unknown";
}

// Wire string for the JointCommand.command_type field. Single source for the
// CommandType→string mapping shared by every backend that encodes the mode on
// the wire (mujoco_native, udp_hand_native, …) — keeps the spelling identical.
[[nodiscard]] inline constexpr const char* CommandTypeToString(CommandType c) noexcept {
  switch (c) {
    case CommandType::kPosition:
      return "position";
    case CommandType::kTorque:
      return "torque";
    case CommandType::kPdFeedforward:
      return "pd_feedforward";
  }
  return "unknown";
}

// ── SE3 pose (RT-safe, trivially copyable) ─────────────────────────────────
// Generic free-standing pose carrier used by PublishSnapshot to ferry
// FK results from the RT loop to the publish thread (e.g. for tf publish).
// Hamilton quaternion convention (w, x, y, z) — identity = (1, 0, 0, 0).
struct Pose {
  std::array<double, 3> position{};
  std::array<double, 4> quaternion{1.0, 0.0, 0.0, 0.0};  // w, x, y, z
};

// Note: GraspStateData / WbcStateData / ToFSnapshotData used to live here.
// They were relocated to their natural domain packages in ARCH-1 Phase 4d:
//   - rtc::grasp::GraspStateData      → rtc_controllers/grasp/grasp_state.hpp
//   - integrated_bringup::WbcStateData → integrated_bringup/controllers/wbc/wbc_state.hpp
//   - integrated_bringup::ToFSnapshotData → integrated_bringup/controllers/tof_snapshot.hpp
// rtc_base keeps only robot-agnostic primitives (Pose, DeviceState, DeviceOutput).

// Unified device output — per-device commands, goals, and trajectory data
struct DeviceOutput {
  int num_channels{0};
  std::array<double, kMaxDeviceChannels> commands{};
  std::array<double, kMaxDeviceChannels> goal_positions{};
  std::array<double, kMaxDeviceChannels> target_positions{};   // controller-specific target
  std::array<double, kMaxDeviceChannels> target_velocities{};  // controller-specific target vel
  std::array<double, kMaxDeviceChannels>
      trajectory_positions{};  // pure trajectory reference position
  std::array<double, kMaxDeviceChannels>
      trajectory_velocities{};  // pure trajectory reference velocity
  // Per-joint feedforward torque (Nm), consumed only when the resolved command
  // type is kPdFeedforward. Zero-initialised; ignored by kPosition/kTorque.
  std::array<double, kMaxDeviceChannels> feedforward{};
  // Per-joint PD gains the controller wants the actuator servo to run with
  // (kp [N·m/rad], kd [N·m·s/rad], both >= 0), carried to the backend only when
  // has_pd_gains is set and the resolved command type is kPdFeedforward. Unset
  // (the default) leaves the gains to the backend: the wire carries none and
  // the actuator keeps whatever it last ran with. [0, num_channels) is read.
  std::array<double, kMaxDeviceChannels> pd_kp{};
  std::array<double, kMaxDeviceChannels> pd_kd{};
  // The servo's velocity target [rad/s], carried with the gains (has_pd_gains):
  // the servo then runs kp (commands - q) + kd (pd_velocities - dq) + feedforward.
  // Unlike the gains it does not persist — an output without gains leaves the
  // servo a velocity target of 0. Zero (the default) is the plain
  // kp (commands - q) - kd dq servo. [0, num_channels) is read.
  std::array<double, kMaxDeviceChannels> pd_velocities{};
  bool has_pd_gains{false};
  GoalType goal_type{GoalType::kJoint};
  // Per-device command type override. nullopt → inherit ControllerOutput::
  // command_type (the global default), so single-mode controllers need not set
  // it. Set explicitly for mixed-command output (e.g. WBC arm=kPosition,
  // hand=kPdFeedforward). std::optional<CommandType> stays trivially copyable.
  std::optional<CommandType> command_type{};
};

struct ControllerOutput {
  static constexpr int kMaxDevices = 8;
  std::array<DeviceOutput, kMaxDevices> devices{};
  int num_devices{0};

  // Shared fields (not per-device)
  std::array<double, kTaskSpaceDim> actual_task_positions{};  // TCP FK result
  std::array<double, kTaskSpaceDim> task_goal_positions{};    // task-space goal target from GUI
  std::array<double, kTaskSpaceDim>
      trajectory_task_positions{};  // task-space trajectory reference pose
  std::array<double, kTaskSpaceDim> trajectory_task_velocities{};  // task-space trajectory velocity
  bool valid{true};
  CommandType command_type{CommandType::kPosition};

  // Note: grasp_state / wbc_state / tof_snapshot fields used to live here as
  // a controller→publish staging area. They were removed in ARCH-1 Phase 4c
  // — each controller now owns a per-output SeqLock<T> and publishes through
  // its own LifecyclePublisher without going through ControllerOutput. Test
  // fixtures read internal state via Get*StateForTesting() accessors instead.

  // ── TF source poses for kRobotTransforms publish role ─────────────────
  // RT compute fills these in addition to actual_task_positions when the
  // controller broadcasts a TFMessage (independent of tof_snapshot, which
  // only populates when ToF is active). Mirrors the SE3 slots in
  // PublishSnapshot::GroupCommandSlot — CM's RT-loop copies output → snap.
  //
  // task_link_poses is a generic array of FK frames the controller publishes
  // alongside its joint command — fingertip, virtual TCP, elbow, mounting
  // plate, or any other link the controller's hand/arm tree_model exposes.
  // Index meaning is controller-specific (the controller fills slots
  // 0..N-1 and sets the matching _valid bits; consumers read in lockstep).
  Pose arm_tip_pose{};
  bool arm_tip_pose_valid{false};
  Pose virtual_tcp_pose{};
  bool virtual_tcp_pose_valid{false};
  std::array<Pose, kMaxTaskLinks> task_link_poses{};
  std::array<bool, kMaxTaskLinks> task_link_pose_valid{};
};

// ── Per-device name + URDF configuration ─────────────────────────────────────

struct DeviceUrdfConfig {
  std::string package;    // ament package name providing the URDF
  std::string path;       // relative to package share dir (e.g. "robots/<name>/urdf/<name>.urdf")
  std::string root_link;  // kinematic chain root link name
  std::string tip_link;   // end-effector link name (for FK/IK frame)
};

struct DeviceJointLimits {
  std::vector<double> max_velocity;    // per-joint (rad/s)
  std::vector<double> max_torque;      // per-joint (Nm), optional
  std::vector<double> position_lower;  // per-joint lower bound (rad)
  std::vector<double> position_upper;  // per-joint upper bound (rad)
};

// Per-device sensor packing layout — describes how `DeviceState::sensor_data`
// (a flat int32 array) is laid out for one logical "group" (e.g. one
// fingertip on a tactile hand, one strain-gauge cluster on a force sensor).
// rtc_* code uses these counts only for stride/offset arithmetic — it does
// NOT know what the values mean. The semantics (barometer vs ToF, etc.) are
// the device-driver's private concern and live in the driver package.
//
// `has_native_*` flags advertise *backend-provided* (vs controller-derived)
// signal availability. They are opaque bools to rtc_* code — only consumers
// (controllers) interpret them. Operator sets per device-group in yaml to
// match the active backend's runtime capability (e.g. udp_hand_native with
// `ft_inferencer.enabled=true` → has_native_contact=true, mujoco backend
// without contact emulation → false). Default false (assume derived path).
//
// `has_native_moment` says the backend puts the moment of a per-group wrench
// in inference values 4..6 of each group, where `has_native_displacement`
// puts a displacement — so a group declares at most one of the two, and CM
// refuses the pair, an inference stride below 7, and a backend that does not
// report `SupportsNativeMoment()`. Values 1..3 stay the force either way.
struct DeviceSensorLayout {
  int primary_count_per_group{0};       // first sensor block per group
  int secondary_count_per_group{0};     // second sensor block per group
  int values_per_group{0};              // = primary + secondary (per-group stride)
  int inference_values_per_group{0};    // ML inference output size per group
  bool has_native_contact{false};       // backend emits per-group contact signal
  bool has_native_displacement{false};  // backend emits per-group displacement signal
  bool has_native_moment{false};        // backend emits per-group wrench moment (values 4..6)
};

// Per-device backend binding — parsed from `devices.<group>.backend:` in
// sim.yaml / robot.yaml. SSoT for HW/sim adapter type + wire-format topics.
// Phase 4: replaces backend-type inference + topic harvesting from controller
// YAML lanes (state/joint_command/ros2_command/motor_state/sensor_state).
//
// `type` keys are registry tags (see DeviceBackendRegistry) — current values:
//   "mujoco_native"    — sim mode, JointState ↔ JointCommand
//   "ur_driver_native" — UR ros2_control driver (JointState ↔ Float64MultiArray)
//   "udp_hand_native"  — UDP hand driver (joint + motor + sensor lanes)
//
// Required: type, state_topic, command_topic.
// Optional: motor_topic (motor-space lane), sensor_topic (packed sensor lane),
// joint_command_names (output ordering for ur_driver_native).
struct DeviceBackendBinding {
  std::string type;
  std::string state_topic;
  std::string command_topic;
  std::string motor_topic;   // empty → backend has no motor lane
  std::string sensor_topic;  // empty → backend has no sensor lane
};

struct DeviceNameConfig {
  std::string device_name;
  std::vector<std::string> joint_state_names;
  std::vector<std::string> joint_command_names;  // empty → defaults to joint_state_names
  std::vector<std::string> motor_state_names;    // motor-space names (e.g. motor_1..10)
  std::vector<std::string> sensor_names;
  std::optional<DeviceUrdfConfig> urdf;             // nullopt if no URDF for this device
  std::optional<DeviceJointLimits> joint_limits;    // nullopt if no limits configured
  std::optional<DeviceSensorLayout> sensor_layout;  // nullopt if device has no sensor block
  std::optional<DeviceBackendBinding> backend;      // nullopt if no `backend:` block in YAML
  std::vector<double> safe_position;                // E-STOP target position (per-joint, rad)
};

// ── Device capability bitmask (selective data copy in RT loop) ───────────────
// Phase 4: derived from the DeviceBackend impl (HasMotorState / HasSensorState
// + presence of an inference layout) by RtControllerNode at backend create
// time, then propagated into ControllerSlotMapping::capabilities for RT-path
// gating. The RT loop checks capability bits instead of per-field count
// checks, enabling the compiler to eliminate entire copy blocks for devices
// that don't provide certain data types (e.g. robot arm has no sensor_data /
// inference).

enum class DeviceCapability : uint16_t {
  kNone = 0,
  kJointState = 1 << 0,    ///< positions / velocities / efforts
  kMotorState = 1 << 1,    ///< motor_positions / motor_velocities / motor_efforts
  kSensorData = 1 << 2,    ///< sensor_data / sensor_data_raw
  kInference = 1 << 3,     ///< inference_data / inference_enable
  kFloatingBase = 1 << 4,  ///< base_pose / base_twist and their stamp · counter · flag
  kImuState = 1 << 5,      ///< imu / num_imu_sites, the per-site stamp · counter · flag, and
                           ///< imu_orientation / imu_orientation_valid
};

[[nodiscard]] inline constexpr uint16_t operator|(DeviceCapability lhs,
                                                  DeviceCapability rhs) noexcept {
  return static_cast<uint16_t>(static_cast<uint16_t>(lhs) | static_cast<uint16_t>(rhs));
}

[[nodiscard]] inline constexpr bool HasCapability(uint16_t caps, DeviceCapability flag) noexcept {
  return (caps & static_cast<uint16_t>(flag)) != 0;
}

// ── Topic configuration for per-controller subscribe/publish routing ─────────

// Phase 4 trailing cleanup: SubscribeRole enum dropped — after the device-wire
// roles (state / motor_state / sensor_state) moved to `devices.<group>.backend`,
// the only remaining role was `kTarget`. A singleton enum carries no
// discrimination, so `SubscribeTopicEntry` no longer tags a role. The YAML
// parser still validates the `role:` string ("target" / "goal") as readable
// documentation + drift detection.

// Every value here must have a working publisher behind it. Issue #196 Phase 5
// removed kRobotTarget / kDigitalTwinState: the YAML parser mapped them, but no
// consumer ever created a publisher, so a controller declaring one came up with
// a silently dead topic. New controller-owned non-RT outputs use the
// SeqLock<T> + Setup*Publisher pattern instead of extending this enum
// (agent_docs/invariants.md E-11), so the set is expected to stay at one.
//
// Previously removed for the same or adjacent reasons: joint_command /
// ros2_command (Phase 4 — device-wire publication is owned by DeviceBackend
// impls via devices.<group>.backend), kGuiPosition (Phase 4 — consumers use
// /rtc_cm/<group>/joint_states and <config_key>/transforms), kDeviceStateLog /
// kDeviceSensorLog (Phase C — controller data CSVs flow through
// ControllerLogSet), kGraspState / kWbcState / kToFSnapshot (controller-owned
// isolation sprint — per-output SeqLock<T>).
enum class PublishRole {
  // Per-controller TF array — controller가 사용하는 frame들을 한 토픽에
  // tf2_msgs/TFMessage 로 묶어 발행. frame_id는 system YAML urdf.{sub,tree}_models
  // 의 root_link/tip_link 에서 자동 추출, child_frame_id는 "<link>_actual" suffix.
  kRobotTransforms,  // tf2_msgs/TFMessage (controller-owned)
};

// ── Topic entries ───────────────────────────────────────────────────────────
// Issue #138 (post-Phase 4): controller-YAML topic entries are controller-owned
// by contract — the per-controller LifecycleNode creates every subscribe/publish
// entry (external GUI / BT / planner traffic, relative paths inheriting the
// node's `/<config_key>/...` namespace). Device-wire state/command lanes live in
// `devices.<group>.backend` (DeviceBackend-owned); CM's own fixed topics are
// hard-coded, not YAML-declared. There is no manager-owned controller-YAML lane,
// so the former `TopicOwnership` tier no longer exists.

struct SubscribeTopicEntry {
  std::string topic_name;
};

// Issue #196 Phase 5: the `data_size` field was dropped. The parser read it
// from YAML and stored it, but no publisher ever pre-allocated from it, so it
// documented a capability the framework did not have.
struct PublishTopicEntry {
  std::string topic_name;
  PublishRole role;
};

// ── Device topic grouping ────────────────────────────────────────────────────

// Phase 4: `capability` field removed — DeviceCapability bitmask is now
// derived per device from DeviceBackendBinding by RtControllerNode and
// propagated into ControllerSlotMapping at backend create time.
struct DeviceTopicGroup {
  std::vector<SubscribeTopicEntry> subscribe;
  std::vector<PublishTopicEntry> publish;
};

// Dynamic topic configuration: groups keyed by device name (arbitrary strings
// chosen by YAML, e.g. arm/hand/gripper).
// Uses a vector of pairs to preserve YAML insertion order.  Device indices
// throughout the system (ControllerState, ControllerOutput, LogEntry, CSV)
// are derived from the iteration order of this container, so alphabetical
// reordering (as std::map would do) breaks the mapping.
struct TopicConfig {
  std::vector<std::pair<std::string, DeviceTopicGroup>> groups;

  // Insert-or-access by name (preserves insertion order for new entries).
  DeviceTopicGroup& operator[](const std::string& name) {
    for (auto& [n, g] : groups) {
      if (n == name)
        return g;
    }
    groups.emplace_back(name, DeviceTopicGroup{});
    return groups.back().second;
  }

  // True if the named group exists and has at least one topic entry.
  [[nodiscard]] bool HasGroup(const std::string& name) const noexcept {
    for (const auto& [n, g] : groups) {
      if (n == name)
        return !g.subscribe.empty() || !g.publish.empty();
    }
    return false;
  }

  // True if the named group has at least one subscribe entry.
  [[nodiscard]] bool HasSubscribeTopic(const std::string& group_name) const noexcept {
    for (const auto& [n, g] : groups) {
      if (n != group_name)
        continue;
      return !g.subscribe.empty();
    }
    return false;
  }

  // Returns the topic name for the first subscribe entry in the named group,
  // or an empty string if the group is missing or has no subscribe entries.
  //
  // WARNING: NOT RT-safe — returns std::string (potential heap allocation).
  // Call only during initialisation, not from the RT control loop.
  [[nodiscard]] std::string GetFirstSubscribeTopic(const std::string& group_name) const {
    for (const auto& [n, g] : groups) {
      if (n != group_name)
        continue;
      if (g.subscribe.empty())
        return {};
      return g.subscribe.front().topic_name;
    }
    return {};
  }
};

// ── Role → string conversion (for ROS2 parameter exposure) ──────────────────

[[nodiscard]] inline constexpr const char* PublishRoleToString(PublishRole role) noexcept {
  switch (role) {
    case PublishRole::kRobotTransforms:
      return "robot_transforms";
  }
  return "unknown";
}

}  // namespace rtc

#endif  // RTC_BASE_TYPES_HPP_
