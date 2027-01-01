#ifndef UDP_HAND_DRIVER_UDP_HAND_CONTROLLER_HPP_
#define UDP_HAND_DRIVER_UDP_HAND_CONTROLLER_HPP_

// High-level hand controller: self-clocked hand driver.
//
// All link I/O goes through the injected HandComm (hand_comm.hpp — the
// communication-cycle seam, epic #895 D25); the default is UdpHandComm over a
// single UDP socket. A self-clocked HandCommLoop (hand_comm_loop.hpp — the
// CommLoop) drives one RunCommCycle() per period at a fixed `loop_rate_hz`
// (default 500 Hz) — the read/state-publish cadence is autonomous and does NOT
// depend on how often commands arrive. The controller owns a loop of its own
// (Start() runs it), or joins one the caller owns (AttachLoop() — the node runs
// every hand of the process on one loop, epic #906 D69).
//
// Per comm cycle (bulk mode, UDP proto1 request names):
//   1. Write position (0x01) + recv echo — ONLY when a command is pending
//   2. Read all motors (0x10)            — every cycle (state)
//   3. Read all sensors (0x19)           — every sensor cycle (state)
// Per comm cycle (individual mode):
//   1. Write position (0x01) + recv echo — ONLY when a command is pending
//   2. Read position  (0x11)
//   3. Read velocity  (0x12)
//   4. Read sensor 0-3 (0x14..0x17) x 4
//
// Write gating: SendCommandAndRequestStates(cmd, ff) stages the command
// (SeqLock) and sets event_pending_. The next cycle latches it, writes once,
// and clears the pending flag (per-command, not a permanent latch). When no
// command has been staged since the last write, cycles are read-only — the
// firmware holds its last commanded position. Under integrated_bringup the
// controller-manager RT loop publishes /…/joint_command only while a
// controller is active, so writes track control_rate and stop on deactivate
// while reads/publishes continue at loop_rate_hz.
//
// RT safety:
//   - All hot-path operations are allocation-free.
//   - No printf/stdout on the CommLoop thread (THROTTLE-only, RT-safe msgs).
//   - Shared state uses rtc::SeqLock (lock-free) instead of mutex.
//   - Command handoff is a lock-free SeqLock store + release-ordered flag;
//     no eventfd / condition_variable on the RT producer path.

#include "rtc_base/threading/seqlock.hpp"
#include "rtc_base/threading/thread_config.hpp"
#include "rtc_base/threading/thread_utils.hpp"
#include "rtc_base/timing/rt_tick_timing_sample.hpp"
#include "rtc_base/tracing/trace_scope.hpp"
#include "rtc_base/types/types.hpp"
#include "udp_hand_driver/fake_hand_lpf.hpp"
#include "udp_hand_driver/fingertip_ft_inferencer.hpp"
#include "udp_hand_driver/hand_comm.hpp"
#include "udp_hand_driver/hand_comm_loop.hpp"
#include "udp_hand_driver/hand_fault_reset.hpp"
#include "udp_hand_driver/hand_servo_reset.hpp"
#include "udp_hand_driver/protocol/sensor_protocol.hpp"
#include "udp_hand_driver/udp_hand_comm.hpp"
#include "udp_hand_driver/udp_hand_constants.hpp"
#include "udp_hand_driver/udp_hand_logging.hpp"
#include "udp_hand_driver/udp_hand_packets.hpp"
#include "udp_hand_driver/udp_hand_sensor_processor.hpp"
#include "udp_hand_driver/udp_hand_state.hpp"
#include "udp_hand_driver/udp_hand_timing_profiler.hpp"

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>

#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace udp_hand_driver {

// HandCommunicationMode lives in hand_comm.hpp (seam header).

// ── Sensor calibration (matches rtc_msgs::msg::CalibrationCommand/Status) ─
// Kept independent of rtc_msgs to avoid adding a message dependency in this
// header. The ROS node is responsible for translating msg enums to these.
namespace calibration {
// Sensor types
constexpr uint8_t kSensorBarometer = 0;
constexpr uint8_t kSensorFtZero = 1;   // reserved
constexpr uint8_t kSensorTofDark = 2;  // reserved
// Actions
constexpr uint8_t kActionStart = 0;
constexpr uint8_t kActionAbort = 1;
// States
constexpr uint8_t kStateIdle = 0;
constexpr uint8_t kStateRunning = 1;
constexpr uint8_t kStateComplete = 2;
constexpr uint8_t kStateFailed = 3;
}  // namespace calibration

struct CalibrationStatusSnapshot {
  uint8_t sensor_type{0};
  uint8_t state{calibration::kStateIdle};
  uint16_t progress_count{0};
  uint16_t target_count{0};
};

// ── Cycle outcome ring (link-down forensics) ─────────────────────────────
// One entry per CommLoop cycle: which request kinds were attempted and which
// succeeded (bit i = RequestKindBit(RequestKind(i))). POD, single writer
// (CommLoop), exposed as a rtc::SeqLock snapshot so the non-RT failure
// detector can decode the last kCapacity cycles at link-down time.
struct CycleOutcomeEntry {
  uint32_t cycle_seq{0};
  uint8_t attempted_mask{0};
  uint8_t ok_mask{0};
};

struct CycleOutcomeRing {
  static constexpr uint32_t kCapacity = 64;
  std::array<CycleOutcomeEntry, kCapacity> entries{};
  uint32_t count{0};  ///< total cycles recorded; latest = entries[(count-1) % kCapacity]
};

// Hand-private UDP receive thread config (Phase 5 — was rtc::kUdpRecvConfig
// in SystemThreadConfigs prior to the SSoT cleanup). cpu_core = -1 means the
// receive thread inherits whatever affinity the launch script's process-level
// `taskset` set on the hand_driver process; SCHED_FIFO 65 preserves the prior
// priority hierarchy (rt_callback 70 > hand_comm 65 > mpc_main 60).
inline const rtc::ThreadConfig kHandCommThreadConfig{.cpu_core = -1,
                                                     .sched_policy = SCHED_FIFO,
                                                     .sched_priority = 65,
                                                     .nice_value = 0,
                                                     .name = "hand_comm"};

// Construction parameters for UdpHandController (same pattern as
// UdpHandSensorProcessorConfig). Field defaults preserve the historical
// constructor defaults; callers use designated initializers and set only
// what differs.
/// What one JointCommand stages for the CommLoop: the position (rad, firmware
/// slot order, joint offset already removed) and the per-motor feedforward
/// torque (Nm, same order, D39). One SeqLock payload so a cycle can never
/// latch the position of one command with the feedforward of another.
struct StagedHandCommand {
  HandMotorArray pos{};
  HandMotorArray ff{};
};

static_assert(std::is_trivially_copyable_v<StagedHandCommand>,
              "SeqLock payload must be trivially copyable");
static_assert(sizeof(StagedHandCommand) == 2 * sizeof(HandMotorArray),
              "StagedHandCommand is the two arrays and nothing else");

struct UdpHandControllerConfig {
  std::string target_ip{};
  int target_port{0};
  std::string local_ip{};
  std::string local_interface{};
  rtc::ThreadConfig thread_cfg{kHandCommThreadConfig};
  double recv_timeout_ms{10.0};
  int sensor_decimation{1};
  int num_fingertips{udp_hand_driver::kDefaultNumFingertips};
  bool use_fake_hand{false};
  std::vector<std::string> fingertip_names{};
  HandCommunicationMode communication_mode{HandCommunicationMode::kIndividual};
  bool tof_lpf_enabled{false};
  double tof_lpf_cutoff_hz{15.0};
  bool baro_lpf_enabled{false};
  double baro_lpf_cutoff_hz{30.0};
  FingertipFTInferencer::Config ft_config{};
  bool drift_detection_enabled{false};
  double drift_threshold{5.0};
  int drift_window_size{2500};
  int comm_decimation{1};
  double loop_rate_hz{500.0};
  // Fake-hand dynamics (use_fake_hand only). The commanded pose is driven
  // through a first-order LPF to produce the read-back position; velocity is
  // its numerical derivative and effort a PD-torque placeholder. Ignored when
  // use_fake_hand is false. See StepFakeModel().
  double fake_lpf_time_constant_s{0.1};  ///< LPF time constant τ (s)
  double fake_effort_stiffness{1.0};     ///< effort kp: kp·(cmd−pos)
  double fake_effort_damping{0.1};       ///< effort kd: −kd·vel
  /// Timing of RequestServoReset(). The caller validates it
  /// (IsValidServoResetConfig).
  ServoResetConfig servo_reset{};
  /// Timing of RequestFaultReset(). The caller validates it
  /// (IsValidFaultResetConfig).
  FaultResetConfig fault_reset{};
};

class UdpHandController final : public HandCommLoopMember {
 public:
  explicit UdpHandController(UdpHandControllerConfig cfg) noexcept
      : thread_cfg_(cfg.thread_cfg),
        loop_rate_hz_(cfg.loop_rate_hz),
        sensor_decimation_(cfg.sensor_decimation < 1 ? 1 : cfg.sensor_decimation),
        comm_decimation_(ClampCommDecimation(cfg.comm_decimation)),
        num_fingertips_(cfg.num_fingertips > kMaxFingertips
                            ? kMaxFingertips
                            : (cfg.num_fingertips < 0 ? 0 : cfg.num_fingertips)),
        use_fake_hand_(cfg.use_fake_hand),
        fake_lpf_tau_s_(cfg.fake_lpf_time_constant_s),
        fake_effort_stiffness_(cfg.fake_effort_stiffness),
        fake_effort_damping_(cfg.fake_effort_damping),
        servo_reset_cfg_(cfg.servo_reset),
        fault_reset_cfg_(cfg.fault_reset),
        fingertip_names_(cfg.fingertip_names.empty() ? kDefaultFingertipNames
                                                     : cfg.fingertip_names),
        communication_mode_(cfg.communication_mode),
        ft_config_(std::move(cfg.ft_config)),
        // Default link: UDP proto1 (socket is not opened until PrepareRun). The
        // node / tests may replace it through SetHandComm() before Start().
        comm_(std::make_unique<UdpHandComm>(std::move(cfg.target_ip), cfg.target_port,
                                            cfg.recv_timeout_ms, std::move(cfg.local_ip),
                                            std::move(cfg.local_interface))),
        sensor_processor_(UdpHandSensorProcessorConfig{
            num_fingertips_, sensor_decimation_, cfg.tof_lpf_enabled, cfg.tof_lpf_cutoff_hz,
            cfg.baro_lpf_enabled, cfg.baro_lpf_cutoff_hz, cfg.drift_detection_enabled,
            cfg.drift_threshold, cfg.drift_window_size}) {
    // The own loop runs exactly this hand. Cannot fail: empty, not running.
    (void)own_loop_.Add(this);
    const int name_count = static_cast<int>(fingertip_names_.size());
    if (name_count < num_fingertips_) {
      num_fingertips_ = name_count;
    }
  }

  ~UdpHandController() override {
    Stop();
    // Off the shared loop (joined by Stop()): its StopAll() must never reach a
    // destroyed hand, whatever order the hands are destroyed in.
    (void)loop_->Remove(this);
  }

  UdpHandController(const UdpHandController&) = delete;
  UdpHandController& operator=(const UdpHandController&) = delete;
  UdpHandController(UdpHandController&&) = delete;
  UdpHandController& operator=(UdpHandController&&) = delete;

  // ── Lifecycle ──────────────────────────────────────────────────────────

  // Shared setup for Start() and the test-only InitFakeForTest(): everything up
  // to (but not including) launching the CommLoop — protocol default, transport
  // verify modes, hoisted per-loop constants, FT init, socket open / fake LPF
  // init, and the per-run counter resets. Returns false on invalid loop rate or
  // socket-open failure. Off the RT path.
  [[nodiscard]] bool PrepareRun() {
    // Self-clock rate must be positive. PeriodicRtThread::Start() is a silent
    // no-op on a non-positive frequency, so validate explicitly here (off the
    // RT path) and fail Start() loudly rather than launch a dead loop.
    if (!(loop_rate_hz_ > 0.0)) {
      RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(),
                   "loop_rate_hz must be > 0 (got %.3f)", loop_rate_hz_);
      return false;
    }

    // Default to the 1a sensor protocol when the node did not inject one
    // (e.g. direct construction in unit tests). Off the RT path.
    if (!sensor_protocol_) {
      sensor_protocol_ = CreateSensorProtocol("1a");
    }

    // Propagate the protocol's MODE-echo capabilities to the comm before any
    // request runs (InitializeSensors below, then the CommLoop thread). The
    // joint / set-mode gate stays strict on both 1a and 1b; the bulk-sensor gate
    // is separate because 1b's 0x19 response echoes an arbitrary MODE byte (see
    // VerifiesBulkSensorResponseMode()). Set here (off the RT path) so there is
    // no race with the CommLoop thread started further down.
    comm_->set_verify_response_mode(sensor_protocol_->VerifiesResponseMode());
    comm_->set_verify_bulk_sensor_mode(sensor_protocol_->VerifiesBulkSensorResponseMode());

    // Hoist per-loop-lifetime constants off the RunCommCycle hot path. All are
    // fixed once sensor_protocol_ is set (above) and read every cycle:
    //   is_bulk_       — communication-mode branch (bulk vs individual)
    //   joint_io_mode_ — joint-space I/O MODE (1a=kJoint, 1b=kMotor); the comm
    //                    applies it to the command write, the joint read, and
    //                    the E-Stop zero-write
    //   read_plan_     — the per-run part of the HandComm read plan (only its
    //                    `sensors` field flips per cycle)
    is_bulk_ = (communication_mode_ == HandCommunicationMode::kBulk);
    // Individual mode is a UDP-only read sequence (epic #895 D25); a link that
    // does not implement it must be refused here, before the loop launches,
    // rather than run the unsupported default every tick until the failure
    // detector latches link-down (D16).
    if (!is_bulk_ && !comm_->SupportsIndividualMode()) {
      RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(),
                   "communication_mode=individual is not supported by this hand link");
      return false;
    }
    joint_io_mode_ = sensor_protocol_->JointIoMode();
    comm_->set_joint_io_mode(joint_io_mode_);
    read_plan_.motor_space_read = sensor_protocol_->HasMotorSpaceRead();
    read_plan_.sensors = false;
    read_plan_.num_fingertips = num_fingertips_;
    read_plan_.sensor_response_size = sensor_protocol_->ResponseSize();

    // F/T inferencer initialization. Non-RT init path — verbose diagnostics
    // here are intentional: when FT inference misbehaves at runtime, this
    // dump is the first thing the operator inspects.
    RCLCPP_INFO(::udp_hand_driver::logging::ControllerLogger(),
                "FT config: enabled=%d fingertips=%d paths=%zu cal=%s(%d samples)",
                ft_config_.enabled ? 1 : 0, num_fingertips_, ft_config_.model_paths.size(),
                ft_config_.calibration_enabled ? "on" : "off", ft_config_.calibration_samples);
    if (ft_config_.enabled && num_fingertips_ > 0) {
      for (std::size_t i = 0; i < ft_config_.model_paths.size(); ++i) {
        const auto& p = ft_config_.model_paths[i];
        RCLCPP_INFO(::udp_hand_driver::logging::ControllerLogger(), "FT model[%zu]=%s", i,
                    p.empty() ? "<skipped>" : p.c_str());
      }
      ft_inferencer_ = std::make_unique<FingertipFTInferencer>();
      try {
        ft_inferencer_->InitFT(ft_config_);
        ft_enabled_ = ft_inferencer_->is_initialized();
        RCLCPP_INFO(::udp_hand_driver::logging::ControllerLogger(),
                    "FT ready: active=%d/%d initialized=%d calibrated=%d",
                    ft_inferencer_->num_models(), num_fingertips_,
                    ft_inferencer_->is_initialized() ? 1 : 0,
                    ft_inferencer_->is_calibrated() ? 1 : 0);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(), "FT init FAILED: %s",
                     e.what());
        ft_enabled_ = false;
        ft_inferencer_.reset();
      } catch (...) {
        RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(),
                     "FT init FAILED: unknown exception");
        ft_enabled_ = false;
        ft_inferencer_.reset();
      }
    } else {
      RCLCPP_WARN(::udp_hand_driver::logging::ControllerLogger(),
                  "FT inference SKIPPED: enabled=%d, num_fingertips=%d", ft_config_.enabled ? 1 : 0,
                  num_fingertips_);
    }

    if (!use_fake_hand_) {
      if (!comm_->Open()) {
        RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(), "hand link open failed");
        return false;
      }

      // Sensor initialization (UDP: NN -> RAW mode)
      if (num_fingertips_ > 0) {
        sensor_init_ok_ = comm_->InitializeSensors();
        if (!sensor_init_ok_) {
          RCLCPP_WARN(::udp_hand_driver::logging::ControllerLogger(),
                      "Sensor initialization failed (sensor_init_ok=false)");
        }
      }
    } else {
      // Fake mode: skip the socket open + firmware sensor handshake, but let the
      // CommLoop RT thread start below exactly as in real mode (ros2_control
      // use_fake_hardware parity — the control PC's thread layout is exercised).
      // Derive the LPF coefficients once here, off the RT path: a fixed
      // dt = 1/loop_rate_hz avoids a per-cycle clock read in StepFakeModel().
      // τ ≤ 0 → alpha = 1 (instantaneous follow); loop_rate_hz_ is already
      // validated > 0 above.
      fake_dt_ = 1.0 / loop_rate_hz_;
      const double tau = fake_lpf_tau_s_ > 0.0 ? fake_lpf_tau_s_ : 0.0;
      fake_alpha_ = fake_dt_ / (tau + fake_dt_);
      fake_cmd_target_ = {};
      fake_pos_ = {};
      RCLCPP_WARN(::udp_hand_driver::logging::ControllerLogger(),
                  "UdpHandController FAKE mode: no UDP; LPF tau=%.3fs kp=%.3f kd=%.3f, "
                  "CommLoop self-clock=%.1f Hz (num_fingertips=%d)",
                  fake_lpf_tau_s_, fake_effort_stiffness_, fake_effort_damping_, loop_rate_hz_,
                  num_fingertips_);
    }

    // Sensor processor initialization (rate estimator, filters, drift detector)
    if (num_fingertips_ > 0) {
      sensor_processor_.Init();
      RCLCPP_DEBUG(::udp_hand_driver::logging::ControllerLogger(), "Sensor processor initialized");
    }

    // Reset per-run cycle state so a deactivate→activate restart begins clean:
    // no stale pending write, fresh decimation phase, write re-gated until the
    // first state read (startup no-jump contract).
    has_pending_write_ = false;
    event_pending_.store(false, std::memory_order_release);
    state_read_once_.store(false, std::memory_order_release);
    // Seed so the FIRST tick is a comm cycle (++counter reaches comm_decimation_
    // immediately), preserving the "first cycle always communicates" contract —
    // the initial state read is not delayed by comm_decimation_ periods. For
    // decimation=1 this is 0 (every cycle communicates).
    comm_cycle_counter_ = comm_decimation_ - 1;
    sensor_cycle_counter_ = 0;
    outcome_ring_working_ = CycleOutcomeRing{};
    cyc_ = CycleScratch{};
    read_outcome_ = HandReadOutcome{};
    cached_sensor_data_ = {};
    cached_sensor_force_ = {};
    cached_sensor_contact_ = {};

    // Reset per-run link/telemetry counters so a deactivate→activate restart
    // (including after an E-Stop self-exit) does not carry stale failure or
    // cycle history into the fresh run — otherwise the failure detector could
    // observe a non-zero consecutive_recv_failures_ / recv_error_count before
    // the first cycle and false-trigger a link-down E-STOP. Off the RT path.
    consecutive_recv_failures_.store(0, std::memory_order_relaxed);
    for (auto& c : channel_consec_fail_) {
      c.store(0, std::memory_order_relaxed);
    }
    cycle_count_.store(0, std::memory_order_relaxed);
    comm_skip_count_.store(0, std::memory_order_relaxed);
    sensor_seq_ = 0;  // CommLoop-thread-only; restart begins fresh at 0 so the
                      // detector's prev_sensor_seq_ (also 0) sees the first read.
    comm_->ResetCommStats();

    // No servo reset, reply or owed ON of the previous run reaches this one.
    servo_machine_.Configure(servo_reset_cfg_);
    servo_machine_.Reset();
    comm_->ClearServoReplies();
    servo_request_.store(false, std::memory_order_relaxed);
    servo_paused_.store(false, std::memory_order_relaxed);
    servo_link_hold_.store(false, std::memory_order_relaxed);
    servo_busy_.store(false, std::memory_order_release);
    fault_machine_.Configure(fault_reset_cfg_);
    fault_machine_.Reset();
    fault_withheld_.store(false, std::memory_order_relaxed);
    comm_->ClearFaultReplies();
    fault_request_.store(false, std::memory_order_relaxed);
    fault_link_hold_.store(false, std::memory_order_relaxed);
    fault_busy_.store(false, std::memory_order_release);
    return true;
  }

  /// Prepare and begin a run. On the own loop (no AttachLoop) this also
  /// launches the CommLoop thread; on an attached loop it does not — the loop
  /// owner starts that thread once every hand on it has started (a hand whose
  /// Start() failed must not leave the others transacting). Returns false when
  /// the run cannot be prepared or, on the own loop, when the CommLoop thread
  /// cannot be created — Stop() has then run, so IsRunning() is false and the
  /// comm is closed.
  [[nodiscard]] bool Start() {
    if (!PrepareRun()) {
      return false;
    }
    BeginRun();
    if (loop_ != &own_loop_) {
      return true;
    }

    // Self-clocked comm loop: HandCommLoop ticks RunCommCycle() at
    // loop_rate_hz_ (clock_nanosleep TIMER_ABSTIME + overrun recovery). The
    // per-tick RtTickTimingPayload is pushed by the base after each OnTick
    // (see MarkState/MarkCompute in RunCommCycle).
    own_loop_.SetTimingProducer(timing_producer_);
    try {
      own_loop_.Start({.thread_config = thread_cfg_, .frequency_hz = loop_rate_hz_});
    } catch (const std::exception& e) {
      RCLCPP_ERROR(::udp_hand_driver::logging::ControllerLogger(),
                   "CommLoop thread could not be created: %s", e.what());
      Stop();
      return false;
    }
    RCLCPP_INFO(::udp_hand_driver::logging::ControllerLogger(),
                "CommLoop thread started (mode=%s, loop_rate=%.1f Hz)",
                is_bulk_ ? "bulk" : "individual", loop_rate_hz_);

    return true;
  }

  // ── Test-only synchronous fake driving ──────────────────────────────────
  // These let failure-detector tests drive fake cycles deterministically WITHOUT
  // the self-clocked CommLoop (which advances counters autonomously): counters
  // move only when StepFakeCycleForTest() is called, so a test can "freeze" the
  // controller (running_ still true) simply by not calling it — reproducing the
  // hung-loop / frozen-seq scenarios the production self-clocked loop cannot.
  // Not for production use; the node always uses Start().

  /// Initialize fake mode WITHOUT launching the CommLoop. Mirrors Start()'s
  /// setup (PrepareRun) and marks the controller running. Requires use_fake_hand.
  [[nodiscard]] bool InitFakeForTest() {
    if (!use_fake_hand_) {
      return false;
    }
    if (!PrepareRun()) {
      return false;
    }
    BeginRun();
    return true;
  }

  /// Run exactly one fake comm cycle synchronously on the calling thread: stages
  /// `cmd`, drives the LPF model, publishes state + invokes the callback, and
  /// advances cycle_count / sensor_seq by one. Requires a prior InitFakeForTest().
  void StepFakeCycleForTest(const std::array<float, kNumHandMotors>& cmd) noexcept {
    staged_cmd_seqlock_.Store(StagedHandCommand{cmd, HandMotorArray{}});
    event_pending_.store(true, std::memory_order_release);
    RunFakeCommCycle();
  }

  void Stop() noexcept {
    running_.store(false, std::memory_order_release);
    // Join() requests stop (cooperative stop_token) and waits for the CommLoop
    // to exit its current tick + clock_nanosleep. Idempotent; safe on a loop
    // that already self-exited via the E-Stop path (AbortForEstop in
    // RunCommCycle) — the zero-write has run by the time Join() returns.
    // Runs in fake mode too — the CommLoop thread is started there as well.
    // On an attached loop this stops every hand on it (StopAll marks each of
    // them not running): the comm below must not close under a tick that is
    // still running, and the loop owner stops all of them together anyway.
    loop_->StopAll();
    if (!use_fake_hand_) {
      comm_->Close();
    }
    const auto cycles = cycle_count_.load(std::memory_order_relaxed);
    const double elapsed_sec = ElapsedSeconds();
    const double avg_rate_hz =
        (elapsed_sec > 0.0) ? static_cast<double>(cycles) / elapsed_sec : 0.0;
    RCLCPP_INFO(::udp_hand_driver::logging::ControllerLogger(),
                "UdpHandController stopped: %zu cycles in %.1fs (avg=%.1f Hz)", cycles, elapsed_sec,
                avg_rate_hz);
  }

  /// Length of the current or last run in seconds — the stats JSON's
  /// `elapsed_sec` (#927 I-2). 0 before the first Start(); wall time since
  /// Start() while the loop runs; once it has stopped — Stop(), or the E-Stop
  /// self-exit, which leaves the node ACTIVE with a dead loop — frozen at the
  /// end of the last completed cycle, so the idle after the stop is not part of
  /// the run. Any thread; not concurrent with Start() / InitFakeForTest().
  [[nodiscard]] double ElapsedSeconds() const noexcept {
    const std::int64_t end_ns = running_.load(std::memory_order_acquire)
                                    ? SteadyNs(std::chrono::steady_clock::now())
                                    : last_tick_end_ns_.load(std::memory_order_relaxed);
    const std::int64_t span_ns = end_ns - SteadyNs(start_time_);
    return span_ns > 0 ? static_cast<double>(span_ns) * 1e-9 : 0.0;
  }

  // ── Sensor protocol injection (non-RT — call before Start()) ───────────

  /// Inject the firmware sensor protocol (1a/1b). Must be called before Start();
  /// if left unset, Start() defaults to 1a for backward compatibility. Start()
  /// hoists its capabilities (JointIoMode, MODE-verify) before launching the
  /// CommLoop, so it must not change while running.
  void SetSensorProtocol(std::unique_ptr<SensorProtocol> proto) noexcept {
    sensor_protocol_ = std::move(proto);
  }

  // ── Hand comm injection (non-RT — call before Start()) ─────────────────

  /// Replace the link implementation (default: UdpHandComm built from the
  /// config). Returns false and keeps the current comm when `comm` is null (a
  /// factory that failed — the caller must not fall through to UDP silently)
  /// or when the controller is running (the CommLoop dereferences comm_ every
  /// tick with no synchronization, so a swap would free it under the RT
  /// thread). Injection point for the CAN FD comm (epic #895 F04-2d) and for
  /// scripted test doubles.
  [[nodiscard]] bool SetHandComm(std::unique_ptr<HandComm> comm) noexcept {
    if (!comm || running_.load(std::memory_order_acquire)) {
      return false;
    }
    comm_ = std::move(comm);
    return true;
  }

  /// The active link implementation, read-only (node diagnostics, tests). The
  /// mutating surface stays with the controller: every non-const HandComm call
  /// is either CommLoop-only or part of Start()/Stop().
  [[nodiscard]] const HandComm& hand_comm() const noexcept { return *comm_; }

  // ── Timing producer (per-tick CSV output, optional) ────────────────────

  /// Inject a producer for the unified per-tick timing CSV (see
  /// rtc/timing/rt_tick_timing_sample.hpp). Owned by the caller; must
  /// outlive this controller. Pass nullptr to disable. Call before Start()
  /// (Start() forwards it to the own loop). Jitter is computed by the loop
  /// against its own loop_rate_hz_ period budget. An attached loop takes its
  /// producer from its owner instead — this one is then unused.
  void SetTimingProducer(rtc::HandTimingBuffer* producer) noexcept { timing_producer_ = producer; }

  [[nodiscard]] rtc::HandTimingBuffer* TimingProducer() const noexcept { return timing_producer_; }

  // ── E-Stop flag ────────────────────────────────────────────────────────

  /// Non-owning pointer to the latch RunCommCycle polls every tick; the owner
  /// (UdpHandNode's `estop_topic` subscription — or a test) sets it, and it
  /// must outlive this controller. Call before Start(). nullptr disables the
  /// check. Clearing the latch is the owner's job (the node does it before
  /// each Start()); this class only reads it.
  void SetEstopFlag(std::atomic<bool>* flag) noexcept {
    estop_flag_ = flag;
    own_loop_.SetEstopFlag(flag);
  }

  // ── Comm loop (non-RT — call before Start()) ──────────────────────────

  /// Run this hand on `loop`, owned by the caller, instead of its own loop.
  /// `loop` must outlive this controller (Stop() and the destructor join it).
  /// The caller starts the loop thread after Start() and sets the loop's
  /// timing producer, thread config and E-Stop latch itself — this
  /// controller's `thread_cfg` and timing producer apply to its own loop only. nullptr returns to
  /// the own loop (it does not take this hand off `loop` — HandCommLoop::Clear() does). Refused
  /// (false) while running, or when `loop` refuses the member (full, running, already a member).
  [[nodiscard]] bool AttachLoop(HandCommLoop* loop) noexcept {
    if (running_.load(std::memory_order_acquire)) {
      return false;
    }
    if (loop == nullptr) {
      loop_ = &own_loop_;
      return true;
    }
    if (!loop->Add(this)) {
      return false;
    }
    loop_ = loop;
    return true;
  }

  // ── State readiness ─────────────────────────────────────────────────────

  /// True after at least one successful state read from the hand hardware.
  /// Write commands are suppressed until this returns true (startup no-jump
  /// contract — see the write gate in RunCommCycle). Reset to false on each
  /// Start() so a restart re-reads before writing.
  [[nodiscard]] bool HasStateBeenRead() const noexcept {
    return state_read_once_.load(std::memory_order_acquire);
  }

  // ── Fake-hand model (use_fake_hand; public+static for unit testing) ──────
  // The per-joint step lives in fake_hand_lpf.hpp so the device-side
  // FakeHandFirmware shares the exact same first-order dynamics. Re-exported
  // here to keep the UdpHandController::FakeLpfStep unit-test entry point.

  using FakeJointSample = ::udp_hand_driver::FakeJointSample;

  [[nodiscard]] static FakeJointSample FakeLpfStep(float target, float pos_old, float alpha,
                                                   float inv_dt, float kp, float kd) noexcept {
    return ::udp_hand_driver::FakeLpfStep(target, pos_old, alpha, inv_dt, kp, kd);
  }

  // ── Command API (ROS command sub / CM ControlLoop → self-clocked loop) ──

  /// Position only; the feedforward is zero (proto1 links ignore it anyway).
  void SendCommandAndRequestStates(const std::array<float, kNumHandMotors>& cmd) noexcept {
    SendCommandAndRequestStates(cmd, HandMotorArray{});
  }

  /// Stage `cmd` (rad) + `ff_nm` (Nm, D39) for the next write. Single writer:
  /// the node's command subscription is the one production caller (the
  /// executor thread), so the SeqLock sees one producer — a second staging
  /// thread would need its own serialization.
  void SendCommandAndRequestStates(const std::array<float, kNumHandMotors>& cmd,
                                   const HandMotorArray& ff_nm) noexcept {
    // RT-safe handoff to the self-clocked CommLoop: lock-free SeqLock store +
    // release-ordered pending flag. No wake primitive — the loop is already
    // ticking at loop_rate_hz_ and latches the flag at the top of its next
    // cycle (last-command-wins; a burst before the next tick collapses to the
    // latest). Per-command, not a permanent latch: the cycle clears it after
    // one write attempt, so an uncommanded interval is read-only. Fake mode uses
    // this same path — RunFakeCommCycle latches the staged command and drives it
    // through the LPF model (no synchronous echo).
    staged_cmd_seqlock_.Store(StagedHandCommand{cmd, ff_nm});
    event_pending_.store(true, std::memory_order_release);
  }

  // ── Sensor calibration trigger (ROS thread -> CommLoop handoff) ────────

  /// Request a sensor calibration action. Safe to call from ROS subscriber
  /// threads. The actual reset/state mutation happens on the CommLoop
  /// thread, so existing sensor data structures stay single-threaded.
  /// Only one request is in-flight at a time; additional requests before the
  /// CommLoop consumes the pending one will overwrite it (last-wins).
  void RequestCalibration(uint8_t sensor_type, uint8_t action, uint16_t sample_count) noexcept {
    pending_calib_.sensor_type = sensor_type;
    pending_calib_.action = action;
    pending_calib_.sample_count = sample_count;
    calib_request_pending_.store(true, std::memory_order_release);
  }

  /// Snapshot of the latest calibration progress for a given sensor.
  /// Safe to call from any thread (reads CommLoop-owned state via snapshot
  /// accessors that are either atomic or only mutated in known contexts).
  [[nodiscard]] CalibrationStatusSnapshot GetCalibrationStatus(uint8_t sensor_type) const noexcept {
    CalibrationStatusSnapshot snap{};
    snap.sensor_type = sensor_type;
    switch (sensor_type) {
      case calibration::kSensorBarometer: {
        if (!ft_enabled_ || !ft_inferencer_) {
          snap.state = calibration::kStateFailed;
          break;
        }
        const int cnt = ft_inferencer_->calibration_count();
        const int target = ft_inferencer_->calibration_target();
        snap.progress_count = static_cast<uint16_t>(cnt < 0 ? 0 : cnt);
        snap.target_count = static_cast<uint16_t>(target < 0 ? 0 : target);
        if (ft_inferencer_->is_calibrated()) {
          snap.state = calibration::kStateComplete;
        } else if (cnt > 0) {
          snap.state = calibration::kStateRunning;
        } else {
          snap.state = calibration::kStateIdle;
        }
        break;
      }
      default:
        snap.state = calibration::kStateFailed;
        break;
    }
    return snap;
  }

  // ── Servo reset (ROS thread -> CommLoop handoff) ───────────────────────

  /// Switch the hand's motor drivers off and on again (hand_servo_reset.hpp).
  /// Returns at once; the comm thread runs it, and ServoResetBusy() turns false
  /// when LastServoReset() holds its report. Position commands keep being
  /// forwarded meanwhile. False — nothing started — while another reset (servo
  /// or fault) runs, when not running, on the fake model and on a link without servo commands,
  /// and while a failed fault reset withholds the commands (FaultResetWithholdsCommands()): the
  /// hand may still be homing. One requesting thread.
  ///
  /// @note A run that ends (E-Stop, Stop()) leaves the reset unfinished: check
  /// IsRunning() while waiting.
  [[nodiscard]] bool RequestServoReset() noexcept {
    if (!IsRunning() || use_fake_hand_ || !comm_->SupportsServoReset() || ServoResetBusy() ||
        FaultResetBusy() || FaultResetWithholdsCommands()) {
      return false;
    }
    servo_busy_.store(true, std::memory_order_relaxed);
    servo_link_hold_.store(true, std::memory_order_relaxed);
    servo_request_.store(true, std::memory_order_release);
    return true;
  }

  [[nodiscard]] bool ServoResetBusy() const noexcept {
    return servo_busy_.load(std::memory_order_acquire);
  }

  /// Report of the last finished reset (valid once ServoResetBusy() is false).
  [[nodiscard]] ServoResetReport LastServoReset() const noexcept {
    return servo_report_seqlock_.Load();
  }

  /// True while missing telemetry is the reset's doing: from the request until
  /// the reads are good again, or kServoLinkHold after the reset ended. The
  /// failure detector skips its link check meanwhile; LinkDown() itself keeps
  /// telling the truth.
  [[nodiscard]] bool ServoResetHoldsLink() const noexcept {
    return servo_link_hold_.load(std::memory_order_relaxed);
  }

  /// Freeze a reset, servo or fault, where it is: the comm loop sends no further
  /// motor driver command in this run. The owner's stop path calls it before it blocks on anything
  /// — its thread also delivers the E-Stop, so from then on the loop's view of the latch is stale.
  /// RestoreServosAfterLoopJoin() then decides about ON.
  void PauseServoReset() noexcept { servo_paused_.store(true, std::memory_order_release); }

  /// Stop path, after the comm loop has been joined and before Stop() closes
  /// the link: when a reset left the servos off (OFF sent, no ON confirmed),
  /// send ON — best effort, no reply can be awaited without the loop. Waits out
  /// the rest of the off time, then sends on_retries + 1 times. `estop_latched`
  /// is asked before every send; once it says true no ON is sent. None is sent
  /// either from a fault reset's first send until the hand is known to be done:
  /// it may be homing, and switches its servos on itself. Blocks up to
  /// about the off time; non-RT. Returns whether an ON went out.
  ///
  /// @note Stop() alone does not do this: the owner knows the E-Stop state.
  bool RestoreServosAfterLoopJoin(const std::function<bool()>& estop_latched) {
    if (!servo_machine_.OnOwed() || fault_machine_.DiscardReads()) {
      return false;
    }
    constexpr std::chrono::milliseconds kSendGap{20};
    std::this_thread::sleep_until(servo_machine_.off_sent_at() +
                                  std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                      std::chrono::duration<double>(servo_reset_cfg_.off_wait_s)));
    bool sent = false;
    for (int i = 0; i <= servo_reset_cfg_.on_retries; ++i) {
      if (i > 0) {
        std::this_thread::sleep_for(kSendGap);
      }
      if (estop_latched()) {
        break;
      }
      sent = comm_->SendServoCommand(ServoCommand::kOn) || sent;
    }
    if (sent) {
      servo_machine_.ClearOnOwed();
    }
    return sent;
  }

  // ── Fault reset (ROS thread -> CommLoop handoff) ───────────────────────

  /// Have the hand clear its motor driver errors and home (hand_fault_reset.hpp;
  /// several seconds). Returns at once; the comm thread runs it, and
  /// FaultResetBusy() turns false when LastFaultReset() holds its report. False —
  /// nothing started — in the cases RequestServoReset() lists. Same requesting
  /// thread as RequestServoReset().
  ///
  /// From the first send on, the states this controller stores have joint_valid
  /// and motor_valid false and no command reaches the hand, until the reset has
  /// made sure of both (FaultResetMachine::DiscardReads / WithholdCommands). A
  /// reset that failed can leave it so: the next one that succeeds, or a new
  /// Start(), ends it.
  ///
  /// @note A run that ends (E-Stop, Stop()) leaves the reset unfinished: check
  /// IsRunning() while waiting. The hand goes on homing by itself.
  [[nodiscard]] bool RequestFaultReset() noexcept {
    if (!IsRunning() || use_fake_hand_ || !comm_->SupportsFaultReset() || ServoResetBusy() ||
        FaultResetBusy()) {
      return false;
    }
    fault_busy_.store(true, std::memory_order_relaxed);
    fault_link_hold_.store(true, std::memory_order_relaxed);
    fault_request_.store(true, std::memory_order_release);
    return true;
  }

  [[nodiscard]] bool FaultResetBusy() const noexcept {
    return fault_busy_.load(std::memory_order_acquire);
  }

  /// Whether the last fault reset failed in a way that keeps the commands from
  /// the hand (valid once FaultResetBusy() is false). The next one that succeeds,
  /// or a new Start(), ends it.
  [[nodiscard]] bool FaultResetWithholdsCommands() const noexcept {
    return fault_withheld_.load(std::memory_order_relaxed);
  }

  /// Report of the last finished reset (valid once FaultResetBusy() is false).
  [[nodiscard]] FaultResetReport LastFaultReset() const noexcept {
    return fault_report_seqlock_.Load();
  }

  /// ServoResetHoldsLink() for a fault reset. What the hand reports meanwhile is
  /// not to be judged either, so the failure detector skips its sensor check too.
  [[nodiscard]] bool FaultResetHoldsLink() const noexcept {
    return fault_link_hold_.load(std::memory_order_relaxed);
  }

  // ── State access ───────────────────────────────────────────────────────

  [[nodiscard]] UdpHandState GetLatestState() const noexcept { return state_seqlock_.Load(); }

  /// Version of the latest published state snapshot. SeqLock increments by 2 per
  /// Store (odd = write in progress), so `(state_sequence() - previous) / 2` is
  /// the number of comm cycles that completed in between — the pull-side
  /// replacement for "one state callback == one comm cycle" (issue #345). Wrap
  /// is handled by unsigned subtraction. An odd value means a write is in flight;
  /// callers that count cycles should mask the low bit to the last completed
  /// write rather than treating the odd value as progress.
  [[nodiscard]] std::uint32_t state_sequence() const noexcept { return state_seqlock_.sequence(); }

  [[nodiscard]] std::array<float, kNumHandMotors> GetLatestPositions() const noexcept {
    return state_seqlock_.Load().motor_positions;
  }

  [[nodiscard]] bool IsRunning() const noexcept { return running_.load(std::memory_order_acquire); }

  // ── F/T inference accessors ──────────────────────────────────────────────

  [[nodiscard]] udp_hand_driver::FingertipFTState GetLatestFTState() const noexcept {
    return ft_seqlock_.Load();
  }

  [[nodiscard]] bool ft_inference_enabled() const noexcept { return ft_enabled_; }

  [[nodiscard]] bool IsSensorInitialized() const noexcept { return sensor_init_ok_; }

  [[nodiscard]] std::size_t cycle_count() const noexcept {
    return cycle_count_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] uint64_t recv_error_count() const noexcept { return comm_->recv_error_count(); }

  [[nodiscard]] int comm_decimation() const noexcept { return comm_decimation_; }

  [[nodiscard]] uint64_t comm_skip_count() const noexcept {
    return comm_skip_count_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] uint64_t consecutive_recv_failures() const noexcept {
    return consecutive_recv_failures_.load(std::memory_order_relaxed);
  }

  // Per-channel consecutive-failure streak (attempts of `kind` that failed in a
  // row). For forensics / detector messages. Reader-thread safe (relaxed load).
  [[nodiscard]] uint32_t channel_consec_fail(RequestKind kind) const noexcept {
    return channel_consec_fail_[static_cast<std::size_t>(kind)].load(std::memory_order_relaxed);
  }

  // Strict per-channel link-down decision (#1): true when ANY periodically-polled
  // channel's consecutive-failure streak has reached its threshold, so a single
  // dead channel latches even while others stay healthy. Single source of the
  // decision so detector / publish / stats cannot drift. Snapshots the atomics
  // and delegates to the pure LinkDownDecision (directly unit-tested).
  [[nodiscard]] bool LinkDown(uint32_t comm_threshold, uint32_t sensor_threshold) const noexcept {
    std::array<uint32_t, kNumRequestKinds> fails{};
    for (int k = 0; k < kNumRequestKinds; ++k) {
      fails[static_cast<std::size_t>(k)] =
          channel_consec_fail_[static_cast<std::size_t>(k)].load(std::memory_order_relaxed);
    }
    return LinkDownDecision(fails, comm_threshold, sensor_threshold);
  }

  // Pure per-channel link-down policy. Motor/joint are polled every comm cycle →
  // compared to comm_threshold; sensor (individual kSensorRead or bulk
  // kBulkSensor) is polled every sensor_decimation-th cycle → compared to the
  // shorter sensor_threshold. write-echo / set-mode are command/config-driven
  // (not periodic health polls) and are EXCLUDED — their cadence is unpredictable,
  // so a cycles-based timeout would false-latch during a legitimately idle
  // interval; a genuinely dead link still latches via the read channels. A
  // threshold of 0 disables that channel class. Static + input-only so it can be
  // unit-tested with crafted streak vectors.
  [[nodiscard]] static bool LinkDownDecision(const std::array<uint32_t, kNumRequestKinds>& fails,
                                             uint32_t comm_threshold,
                                             uint32_t sensor_threshold) noexcept {
    const auto latched = [&fails](RequestKind kind, uint32_t thr) noexcept {
      return thr > 0 && fails[static_cast<std::size_t>(kind)] >= thr;
    };
    return latched(RequestKind::kMotorRead, comm_threshold) ||
           latched(RequestKind::kJointRead, comm_threshold) ||
           latched(RequestKind::kSensorRead, sensor_threshold) ||
           latched(RequestKind::kBulkSensor, sensor_threshold);
  }

  [[nodiscard]] UdpHandCommStats comm_stats() const noexcept {
    UdpHandCommStats stats = comm_->comm_stats();
    stats.comm_decimation_skip_count = comm_skip_count_.load(std::memory_order_relaxed);
    return stats;
  }

  /// Snapshot of the last CycleOutcomeRing::kCapacity CommLoop cycle outcomes
  /// (attempted/ok request-kind masks). Safe from any thread (SeqLock).
  [[nodiscard]] CycleOutcomeRing GetCycleOutcomeRing() const noexcept {
    return outcome_ring_seqlock_.Load();
  }

  [[nodiscard]] UdpHandTimingProfiler::Stats timing_stats() const noexcept {
    return timing_profiler_.GetStats();
  }

  [[nodiscard]] std::string TimingSummary() const noexcept { return timing_profiler_.Summary(); }

  [[nodiscard]] HandCommunicationMode communication_mode() const noexcept {
    return communication_mode_;
  }

  [[nodiscard]] double recv_timeout_ms() const noexcept { return comm_->recv_timeout_ms(); }

  [[nodiscard]] double actual_sensor_rate_hz() const noexcept {
    return sensor_processor_.actual_sensor_rate_hz();
  }

 private:
  // ── The comm cycle ──────────────────────────────────────────────────────
  // One cycle runs as BeginCommCycle → (bulk: BeginBulkCycle → transaction →
  // FinishBulkCycle | individual: RunIndividualCycle) → EndCommCycle. Whole on
  // a per-hand tick (RunCommCycle); split across the loop's three passes on a
  // shared-request tick (#956: the transaction becomes SendCommandOnly in
  // Prepare, the loop's one REQ, and ReceiveSet in Receive; Finish is the
  // rest). The working state
  // between the steps lives in cyc_. CommLoop thread only; noexcept and
  // allocation-free (RT path).

  // One self-clocked comm cycle — the CommLoop tick body. Runs on the CommLoop
  // SCHED_FIFO thread every loop_rate_hz_ period (RT hot path). Order:
  //   decimation decision → E-Stop → (skip? return) → latch command →
  //   command-gated write → reads → sensor post-process → publish → forensics.
  // Allocation-free; logging is THROTTLE-only with RT-safe (primitive-arg) msgs.
  // A HandCommLoopMember override: private here, called through the member
  // interface by the loop.
  void RunCommCycle() noexcept override {
    // RT-tick span: the CommLoop pthread boundary (analog of rt_control_tick /
    // sim_step). Covers the whole tick incl. decimated-skip and E-Stop early
    // returns and the fake-mode dispatch below. No-op unless RTC_TRACING_ENABLED.
    RTC_TRACE_SCOPE("hand_comm_tick");
    if (!BeginCommCycle()) {
      return;
    }
    if (is_bulk_) {
      BeginBulkCycle();
      {
        RTC_TRACE_SCOPE("hand_cycle_txn");
        comm_->RunCycle(read_plan_, cyc_.write_gate_open ? &pending_cmd_ : nullptr,
                        cyc_.write_gate_open ? &pending_ff_ : nullptr, read_bufs_, read_outcome_);
      }
      FinishBulkCycle();
    } else {
      RunIndividualCycle();
    }
    EndCommCycle();
  }

  // HandCommLoopMember, shared-request tick step 1 (#956): the cycle head and
  // this hand's CMD pair. A cycle that ends at the head (E-Stop, decimated
  // skip) or runs whole in it (fake model) does not take part (S6).
  SharedReqPrep PrepareSharedReqCycle() noexcept override {
    RTC_TRACE_SCOPE("hand_bc_prepare");
    if (!BeginCommCycle()) {
      return {};
    }
    cyc_.shared_req = true;
    BeginBulkCycle();  // the node allows broadcast on protocol 2 only: bulk
    read_outcome_ = HandReadOutcome{};
    if (cyc_.write_gate_open) {
      // What went out is in read_outcome_ (write_ok / write_end); the set's
      // bound does not depend on it (D89).
      (void)comm_->SendCommandOnly(pending_cmd_, pending_ff_, read_outcome_);
    }
    return {.takes_part = true};
  }

  // Step 2, on the first hand that takes part (the next one after a failed
  // send): the one REQ every hand answers.
  bool SendSharedReq(HandReadOutcome::Clock::time_point& t_sent) noexcept override {
    RTC_TRACE_SCOPE("hand_bc_req");
    return comm_->SendBroadcastReq(t_sent);
  }

  // Step 3: this hand's answer (ReceiveSet keeps the write result Prepare left
  // in read_outcome_ — S1). Receive only: the loop runs every hand's receive
  // before any tail.
  void ReceiveSharedReq(const SharedRequest& req) noexcept override {
    RTC_TRACE_SCOPE("hand_bc_receive");
    comm_->ReceiveSet(read_plan_, read_bufs_, read_outcome_, req);
  }

  // Step 4: the rest of the cycle as on a per-hand tick.
  void FinishSharedReqCycle() noexcept override {
    RTC_TRACE_SCOPE("hand_bc_finish");
    cyc_.finish_start = std::chrono::steady_clock::now();
    FinishBulkCycle();
    EndCommCycle();
  }

  // Cycle head: decimation, E-Stop, decimated skip, fake mode, drain, command
  // latch, then this cycle's working state. False when the cycle ends here
  // (nothing to transact).
  [[nodiscard]] bool BeginCommCycle() noexcept {
    // Whole-cycle UDP decimation: only every comm_decimation_-th cycle runs the
    // UDP transaction (default 1 = every cycle). Decided first so the E-Stop
    // check below still runs on every tick, decimated or not.
    ++comm_cycle_counter_;
    const bool is_comm_cycle = (comm_cycle_counter_ >= comm_decimation_);
    if (is_comm_cycle) {
      comm_cycle_counter_ = 0;
    }

    // E-Stop (checked every tick, before the decimation skip): zero-write once
    // and self-stop the loop. Terminal — semantically the old EventLoop `break`.
    // On a shared loop the abort stops every hand on it (D70).
    if (estop_flag_ && estop_flag_->load(std::memory_order_acquire)) {
      RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                           ::udp_hand_driver::logging::kThrottleFastMs,
                           "RunCommCycle: E-Stop active, sending zero and stopping loop");
      // #4 Mark not-running so command / calibration subscriber callbacks (which
      // gate on IsRunning()) stop feeding a loop that is about to exit.
      running_.store(false, std::memory_order_release);
      // #5 This terminal cycle does no representative I/O — the abort keeps its
      // degenerate phase timings out of the per-tick timing CSV.
      // #2-A RT-safe self-exit: pure stores (no pause-mutex / condition
      // variable, unlike RequestStop()). Every hand on the loop is marked not
      // running first, the loop drops out after this tick, and its
      // OnLoopAborted() runs OnCommLoopAborted() for each hand — the zero-write
      // stays off this RT hot path.
      loop_->AbortForEstop();
      return false;
    }

    // Decimated skip cycle: no UDP I/O, no publish, no cycle accounting. The
    // staged command (if any) stays latched in event_pending_ for the next real
    // comm cycle.
    if (!is_comm_cycle) {
      comm_skip_count_.fetch_add(1, std::memory_order_relaxed);
      // #5 A decimated skip cycle does no UDP I/O — keep its degenerate phase
      // timings out of the per-tick timing CSV.
      loop_->SuppressTiming();
      return false;
    }

    // Fake mode: synthesize state via the LPF model instead of the UDP
    // transaction. Runs on this same CommLoop thread and reuses the tail +
    // timing path, so fake mode exercises the identical thread/publish structure
    // as real mode (only the hardware I/O is replaced). Single branch here keeps
    // the real hot path below untouched.
    if (use_fake_hand_) {
      RunFakeCommCycle();
      return false;
    }

    // Drain anything left queued from a prior cycle before this cycle's first
    // request. A 1-cycle desync parks the previous request's late response in
    // the receive queue; without draining it, the first read below would consume
    // that stale packet (cmd_mismatch) and burn retries. Bounded non-blocking
    // drain — the count is observed via comm_stats().stale_drained only (no
    // hot-path logging). Runs only on real comm cycles (after the decimation
    // skip return above); a no-op in fake mode (link closed).
    {
      RTC_TRACE_SCOPE("hand_drain_stale");
      comm_->DrainStale();
    }

    // Latch the most recent staged command (last-command-wins). Per-command:
    // cleared after one write attempt below, so an uncommanded interval is
    // read-only and the firmware holds its last position.
    if (event_pending_.exchange(false, std::memory_order_acquire)) {
      const StagedHandCommand staged = staged_cmd_seqlock_.Load();
      pending_cmd_ = staged.pos;
      pending_ff_ = staged.ff;
      has_pending_write_ = true;
    }

    cyc_ = CycleScratch{};
    cyc_.t0 = std::chrono::steady_clock::now();

    // 1. Write command + recv echo (the comm applies joint_io_mode_: 1a=kJoint,
    // 1b=kMotor; pending_ff_ is the per-motor feedforward torque of the same
    // command — the UDP comm ignores it, the CAN FD comm sends it as the feedforward frame).
    // Gated on BOTH the first state read (startup no-jump contract) AND a
    // pending command. has_pending_write_ is cleared only inside the open
    // gate, so a command staged before the first state read is held (not lost)
    // until state_read_once_ flips true. Success/failure both clear — a dropped
    // write is not re-sent stale (control_rate delivers a fresh one). The gate
    // is decided here; bulk mode hands the command to the comm's RunCycle
    // (one transaction call with the reads, D60), individual mode writes
    // before its read cycle below.
    // Per-phase timing validity: a phase's latency is recorded only when its
    // request was attempted AND echoed (or, on a link without CMD echo, sent)
    // / decoded OK. Not-attempted phases (no
    // pending write, 1b motor-space read, sensor on a non-sensor cycle) and
    // failed phases are excluded so recv-timeout ticks never inflate the timing
    // distribution. Failure counting itself lives in comm_stats (transport
    // per_kind), so a dropped read is still tallied there.
    // A fault reset closes it as well: its command is measured against the pose
    // and dropped at the end of the cycle (StepFaultReset).
    cyc_.write_gate_open = state_read_once_.load(std::memory_order_relaxed) && has_pending_write_ &&
                           !fault_machine_.WithholdCommands();

    // Sensor decimation
    ++sensor_cycle_counter_;
    cyc_.is_sensor_cycle = (sensor_cycle_counter_ >= sensor_decimation_);
    if (cyc_.is_sensor_cycle)
      sensor_cycle_counter_ = 0;
    read_plan_.sensors = cyc_.is_sensor_cycle;  // the only per-cycle field of the plan
    return true;
  }

  // Bulk cycle, before the transaction: the attempted mask.
  void BeginBulkCycle() noexcept {
    // ── Bulk mode ─────────────────────────────────────────────────────
    // One HandComm cycle transaction (RunCycle, D60): the gated command
    // write, then motor-space (when the protocol has one) → joint-space →
    // sensors (on a sensor cycle) — sequential on UDP, one receive window on
    // CAN FD. The comm fills read_bufs_ and reports the write result, the
    // per-channel outcomes and the boundaries inside the cycle in
    // read_outcome_; the attempted / ok masks, the state fill and the sensor
    // decode (version seam: SensorProtocol) stay here.
    bool& write_attempted = cyc_.write_attempted;
    uint8_t& attempted_mask = cyc_.attempted_mask;
    UdpHandState& state = cyc_.state;
    const bool write_gate_open = cyc_.write_gate_open;
    const bool is_sensor_cycle = cyc_.is_sensor_cycle;
    if (write_gate_open) {
      write_attempted = true;
      attempted_mask |= RequestKindBit(RequestKind::kWriteEcho);
    }
    cyc_.motor_space_attempted = read_plan_.motor_space_read;
    if (cyc_.motor_space_attempted) {
      attempted_mask |= RequestKindBit(RequestKind::kMotorRead);
    }
    attempted_mask |= RequestKindBit(RequestKind::kJointRead);
    if (is_sensor_cycle) {
      state.num_fingertips = num_fingertips_;  // decode input
      attempted_mask |= RequestKindBit(RequestKind::kBulkSensor);
    }
  }

  // Bulk cycle, after the transaction: outcome → state, decode, tail, timing.
  void FinishBulkCycle() noexcept {
    std::array<int32_t, udp_hand_driver::kMaxHandSensors>& cached_sensor_data_raw =
        cyc_.cached_sensor_data_raw;
    UdpHandState& state = cyc_.state;
    bool& any_recv_ok = cyc_.any_recv_ok;
    uint8_t& ok_mask = cyc_.ok_mask;
    bool& write_ok = cyc_.write_ok;
    const bool write_attempted = cyc_.write_attempted;
    const bool motor_space_attempted = cyc_.motor_space_attempted;
    const bool is_sensor_cycle = cyc_.is_sensor_cycle;
    const auto t0 = cyc_.t0;
    const HandReadOutcome& rc = read_outcome_;

    if (write_attempted) {
      has_pending_write_ = false;  // one attempt per staged command, ok or not
      if (rc.write_ok) {
        // Only a write proven by the hand's echo is a receive: under CAN FD
        // cmd_ack none a write is ok on send alone, and must not make the
        // state valid or reset the receive-failure streak (D68).
        any_recv_ok = any_recv_ok || rc.write_rx;
        ok_mask |= RequestKindBit(RequestKind::kWriteEcho);
        write_ok = true;
      }
    }
    // End of the write stage as the comm stamped it (clamped like the read
    // phases); a tick without a write has a zero-length write span.
    const auto t1 = write_attempted ? std::max(t0, rc.write_end) : t0;

    // 2. Motor-space read (kMotor). Skipped when the protocol has no
    //    motor-space read (1b) — motor_states is then not published.
    bool read_all_motor_ok = false;
    if (rc.motor_ok) {
      CopyTriplet(read_bufs_.motor, state.motor_positions, state.motor_velocities,
                  state.motor_currents);
      state.received_joint_mode = static_cast<uint8_t>(rc.received_motor_mode);
      state.motor_valid = !fault_machine_.DiscardReads();
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kMotorRead);
      read_all_motor_ok = true;
    }

    // Phase boundaries from the comm, clamped monotone so a phase it did not
    // stamp reads as a zero-length span (see HandReadOutcome).
    const auto t2 = std::max(t1, rc.PhaseEnd(ReadPhase::kMotor));

    // 3. Joint-space read (joint_io_mode_) — pos/vel/cur. 1b issues this in
    //    kMotor (its only joint-serving mode) and still publishes the result
    //    as joint_states.
    bool read_all_joint_motor_ok = false;
    if (rc.joint_ok) {
      CopyTriplet(read_bufs_.joint, state.joint_positions, state.joint_velocities,
                  state.joint_currents);
      state.joint_valid = !fault_machine_.DiscardReads();
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kJointRead);
      read_all_joint_motor_ok = true;
    }

    const auto t2j = std::max(t2, rc.PhaseEnd(ReadPhase::kJoint));

    // 4. Sensors — raw bytes from the comm, decoded via the injected protocol
    //    (version seam). The request is identical across versions; only the
    //    response size/layout and decode differ.
    bool read_all_sensor_ok = false;
    if (is_sensor_cycle && rc.sensor_recvd >= 0 &&
        sensor_protocol_->DecodeAllSensors(read_bufs_.sensor_raw.data(),
                                           static_cast<std::size_t>(rc.sensor_recvd), state)) {
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kBulkSensor);
      read_all_sensor_ok = true;
      cached_sensor_data_ = state.sensor_data;        // 1a raw decode (0 for 1b)
      cached_sensor_force_ = state.sensor_force;      // 1b / 2 force (0 for 1a)
      cached_sensor_contact_ = state.sensor_contact;  // 2 contact (0 for 1a / 1b)
      ++sensor_seq_;  // fresh validated sensor read (freshness gate for detector)
    }

    // Read-phase end is stamped HERE, after the decode + cache copies, so
    // read_all_sensor_us keeps its pre-seam meaning (recv + decode) and
    // sensor_proc_us starts where it did. On a shared-request tick the hands
    // receive back to back before any finish, so the phase starts at this
    // hand's finish: decode only, not the wait for the later hands' sets.
    const auto t3 = std::chrono::steady_clock::now();
    const auto sensor_base = cyc_.shared_req ? std::max(t2j, cyc_.finish_start) : t2j;
    loop_->MarkState();  // end of the read phase (base t1)

    // Bulk-only state fields (1b / 2 firmware-computed force, 2 contact; 0 for
    // 1a). Set before the shared tail so the SeqLock store captures them.
    state.sensor_force = cached_sensor_force_;
    state.sensor_contact = cached_sensor_contact_;
    const CommCycleTailResult tail =
        RunCommCycleTail(state, cached_sensor_data_raw, any_recv_ok, is_sensor_cycle);

    UdpHandTimingProfiler::PhaseTiming pt;
    pt.is_bulk_mode = true;
    pt.write_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
    pt.read_all_motor_us = std::chrono::duration<double, std::micro>(t2 - t1).count();
    pt.read_all_joint_motor_us = std::chrono::duration<double, std::micro>(t2j - t2).count();
    pt.read_all_sensor_us = std::chrono::duration<double, std::micro>(t3 - sensor_base).count();
    pt.write_ok = write_ok;
    pt.read_all_motor_ok = read_all_motor_ok;
    pt.read_all_joint_motor_ok = read_all_joint_motor_ok;
    pt.read_all_sensor_ok = read_all_sensor_ok;
    // total_us spans the whole cycle, so it is a valid sample only when every
    // ATTEMPTED channel succeeded. Not-attempted channels (no pending write,
    // 1b motor-space read, non-sensor cycle) do not gate.
    pt.total_ok = (!write_attempted || write_ok) && (!motor_space_attempted || read_all_motor_ok) &&
                  read_all_joint_motor_ok && (!is_sensor_cycle || read_all_sensor_ok);
    FinalizePhaseTiming(pt, tail, t3, t0, is_sensor_cycle);
  }

  // Individual mode: the gated write and the individual read cycle.
  void RunIndividualCycle() noexcept {
    std::array<int32_t, udp_hand_driver::kMaxHandSensors>& cached_sensor_data_raw =
        cyc_.cached_sensor_data_raw;
    UdpHandState& state = cyc_.state;
    bool& any_recv_ok = cyc_.any_recv_ok;
    uint8_t& attempted_mask = cyc_.attempted_mask;
    uint8_t& ok_mask = cyc_.ok_mask;
    bool& write_attempted = cyc_.write_attempted;
    bool& write_ok = cyc_.write_ok;
    const bool write_gate_open = cyc_.write_gate_open;
    const bool is_sensor_cycle = cyc_.is_sensor_cycle;
    const auto t0 = cyc_.t0;
    // ── Individual mode (UDP proto1a only) ─────────────────────────────
    // The gated write, then one HandComm individual read cycle: pos → joint
    // pos → vel → per-finger sensors (on a sensor cycle). Same split as bulk:
    // the comm fills read_bufs_ + read_outcome_, the masks / state fill stay
    // here. Sequential by nature (UDP), so no RunCycle.
    if (write_gate_open) {
      RTC_TRACE_SCOPE("hand_write_echo");
      write_attempted = true;
      attempted_mask |= RequestKindBit(RequestKind::kWriteEcho);
      if (comm_->WriteCommandWithEcho(pending_cmd_, pending_ff_)) {
        any_recv_ok = true;
        ok_mask |= RequestKindBit(RequestKind::kWriteEcho);
        write_ok = true;
      }
      has_pending_write_ = false;
    }
    const auto t1 = std::chrono::steady_clock::now();

    attempted_mask |= RequestKindBit(RequestKind::kMotorRead);  // pos + vel
    attempted_mask |= RequestKindBit(RequestKind::kJointRead);
    const bool sensor_attempted = is_sensor_cycle && num_fingertips_ > 0;
    if (sensor_attempted) {
      attempted_mask |= RequestKindBit(RequestKind::kSensorRead);
    }
    comm_->ReadCycleIndividual(read_plan_, read_bufs_, read_outcome_);
    const HandReadOutcome& rc = read_outcome_;

    // 2. Motor position (kMotor)
    bool read_pos_ok = false;
    if (rc.motor_ok) {
      std::copy_n(read_bufs_.motor.pos.begin(), kNumHandMotors, state.motor_positions.begin());
      state.received_joint_mode = static_cast<uint8_t>(rc.received_motor_mode);
      state.motor_valid = true;
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kMotorRead);
      read_pos_ok = true;
    }

    const auto t2 = std::max(t1, rc.PhaseEnd(ReadPhase::kMotor));

    // 3. Joint position (joint-space: joint_io_mode_). Individual mode is
    //    1a-only (1b requires bulk), so this resolves to kJoint in practice.
    bool read_joint_pos_ok = false;
    if (rc.joint_ok) {
      std::copy_n(read_bufs_.joint.pos.begin(), kNumHandMotors, state.joint_positions.begin());
      state.joint_valid = true;
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kJointRead);
      read_joint_pos_ok = true;
    }

    const auto t2j = std::max(t2, rc.PhaseEnd(ReadPhase::kJoint));

    // 4. Motor velocity (kMotor)
    bool read_vel_ok = false;
    if (rc.vel_ok) {
      std::copy_n(read_bufs_.motor.vel.begin(), kNumHandMotors, state.motor_velocities.begin());
      any_recv_ok = true;
      ok_mask |= RequestKindBit(RequestKind::kMotorRead);
      read_vel_ok = true;
    }

    const auto t3 = std::max(t2j, rc.PhaseEnd(ReadPhase::kVel));

    // 5. Sensors. A finger that validated this cycle refreshes its slot of the
    //    cache; a failed finger keeps its previous values. read_sensor_ok gates
    //    the timing sample on ALL attempted fingers succeeding — a
    //    partial-finger read would bundle a timeout into the phase duration.
    bool read_sensor_ok = false;
    if (is_sensor_cycle) {
      bool sensor_validated = false;
      bool all_fingers_ok = (num_fingertips_ > 0);
      for (int i = 0; i < num_fingertips_; ++i) {
        if (rc.FingerOk(i)) {
          std::copy_n(read_bufs_.sensor_values.begin() + FingerOffset(i),
                      udp_hand_driver::kSensorValuesPerFingertip,
                      cached_sensor_data_.begin() + FingerOffset(i));
          any_recv_ok = true;
          ok_mask |= RequestKindBit(RequestKind::kSensorRead);
          sensor_validated = true;
        } else {
          all_fingers_ok = false;
        }
      }
      read_sensor_ok = all_fingers_ok;
      if (sensor_validated)
        ++sensor_seq_;  // one bump per cycle with ≥1 fresh finger read
    }

    // Read-phase end stamped after the finger cache copies (pre-seam
    // placement) — see the bulk branch.
    const auto t4 = std::chrono::steady_clock::now();
    loop_->MarkState();  // end of the read phase (base t1)

    const CommCycleTailResult tail =
        RunCommCycleTail(state, cached_sensor_data_raw, any_recv_ok, is_sensor_cycle);

    UdpHandTimingProfiler::PhaseTiming pt;
    pt.write_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
    pt.read_pos_us = std::chrono::duration<double, std::micro>(t2 - t1).count();
    pt.read_joint_pos_us = std::chrono::duration<double, std::micro>(t2j - t2).count();
    pt.read_vel_us = std::chrono::duration<double, std::micro>(t3 - t2j).count();
    pt.read_sensor_us = std::chrono::duration<double, std::micro>(t4 - t3).count();
    pt.write_ok = write_ok;
    pt.read_pos_ok = read_pos_ok;
    pt.read_joint_pos_ok = read_joint_pos_ok;
    pt.read_vel_ok = read_vel_ok;
    pt.read_sensor_ok = read_sensor_ok;
    // total_us is valid only when every attempted channel succeeded; write and
    // sensor gate only when they were actually attempted this cycle.
    pt.total_ok = (!write_attempted || write_ok) && read_pos_ok && read_joint_pos_ok &&
                  read_vel_ok && (!sensor_attempted || read_sensor_ok);
    FinalizePhaseTiming(pt, tail, t4, t0, is_sensor_cycle);
  }

  // Cycle bookkeeping: cycle count, outcome ring, failure streaks, onset log,
  // comm-stats publish.
  void EndCommCycle() noexcept {
    const bool any_recv_ok = cyc_.any_recv_ok;
    const uint8_t attempted_mask = cyc_.attempted_mask;
    const uint8_t ok_mask = cyc_.ok_mask;
    // cycle_count_ is the SSoT comm-cycle counter (read by the rate detector).
    // comm_stats.total_cycles mirrors it for the forensic JSON — derive it from
    // the fetch_add result instead of maintaining a second independent counter
    // that could drift. cycle_seq is the pre-increment value; total_cycles wants
    // the post-increment count.
    const auto cycle_seq = cycle_count_.fetch_add(1, std::memory_order_relaxed);
    comm_->comm_stats_mut().total_cycles = cycle_seq + 1;

    // Record this cycle's outcome into the working forensic ring (cheap in-place
    // write, every cycle).
    outcome_ring_working_.entries[outcome_ring_working_.count % CycleOutcomeRing::kCapacity] = {
        static_cast<uint32_t>(cycle_seq), attempted_mask, ok_mask};
    ++outcome_ring_working_.count;

    // Per-channel consecutive-failure tracking (strict link-down, #1). A channel
    // attempted-but-failed this cycle increments; attempted-and-ok resets; a
    // channel NOT attempted this cycle (sensor on a non-sensor cycle, motor-space
    // on 1b, write-echo with no pending command) is left unchanged so its streak
    // counts only real attempts. any_channel_failing feeds the forensic-ring
    // publish gate so a partial (single-channel) loss still captures forensics —
    // strictly a superset of the old aggregate-only gate. RT-safe: bounded loop,
    // relaxed atomics, no alloc.
    bool any_channel_failing = false;
    for (int k = 0; k < kNumRequestKinds; ++k) {
      const auto bit = static_cast<uint8_t>(1u << static_cast<unsigned>(k));
      if (attempted_mask & bit) {
        if (ok_mask & bit) {
          channel_consec_fail_[static_cast<std::size_t>(k)].store(0, std::memory_order_relaxed);
        } else {
          channel_consec_fail_[static_cast<std::size_t>(k)].fetch_add(1, std::memory_order_relaxed);
        }
      }
      if (channel_consec_fail_[static_cast<std::size_t>(k)].load(std::memory_order_relaxed) > 0) {
        any_channel_failing = true;
      }
    }

    // #6 Publish the SeqLock snapshot (~0.5 KB copy) conditionally: the
    // off-loop forensic reader only consults it when the link is unhealthy, so
    // on the steady healthy path the store is redundant work. Store when this
    // cycle failed, when ANY channel is mid-failure-streak, or every kCapacity-th
    // cycle as a heartbeat so a healthy snapshot never goes fully stale. The
    // working ring still accumulates every cycle regardless.
    const bool publish_outcome_ring =
        !any_recv_ok || any_channel_failing || (cycle_seq % CycleOutcomeRing::kCapacity == 0);
    if (publish_outcome_ring) {
      outcome_ring_seqlock_.Store(outcome_ring_working_);
    }

    if (any_recv_ok) {
      consecutive_recv_failures_.store(0, std::memory_order_relaxed);
    } else {
      const auto failures = consecutive_recv_failures_.fetch_add(1, std::memory_order_relaxed) + 1;
      // Decode the last-unexpected forensics via lightweight atomic loads rather
      // than copying the full comm_stats() snapshot on this hot path.
      const auto last_cmd = comm_->last_unexpected_cmd();
      const auto last_len = comm_->last_unexpected_len();
      if (failures == 1) {
        // 0→1 transition: name the FIRST failed request kind of this cycle
        // and the last rejected CMD byte — a stale echo of the *previous*
        // request implies desync rather than timeout. Throttled; static
        // string literal + primitive args only (RT-safe).
        const auto failed_mask = static_cast<uint8_t>(attempted_mask & ~ok_mask);
        const int first_failed = (failed_mask != 0) ? std::countr_zero(failed_mask) : -1;
        RCLCPP_WARN_THROTTLE(
            ::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
            ::udp_hand_driver::logging::kThrottleFastMs,
            "RunCommCycle: recv failure onset: first_failed=%s attempted=0x%02X ok=0x%02X "
            "last_unexpected_cmd=0x%02X last_unexpected_len=%u",
            (first_failed >= 0 && first_failed < kNumRequestKinds)
                ? kRequestKindNames[static_cast<std::size_t>(first_failed)]
                : "none",
            static_cast<unsigned>(attempted_mask), static_cast<unsigned>(ok_mask),
            static_cast<unsigned>(last_cmd), static_cast<unsigned>(last_len));
      } else if (failures >= 5) {
        RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                             ::udp_hand_driver::logging::kThrottleFastMs,
                             "RunCommCycle: consecutive recv failures=%lu (attempted=0x%02X "
                             "ok=0x%02X last_unexpected_cmd=0x%02X)",
                             static_cast<unsigned long>(failures),
                             static_cast<unsigned>(attempted_mask), static_cast<unsigned>(ok_mask),
                             static_cast<unsigned>(last_cmd));
      }
    }

    // #7 Publish the cycle's comm-stats working copy as one consistent SeqLock
    // snapshot. All this cycle's transport mutations (per_kind, aggregates,
    // last_unexpected) and the total_cycles stamp above are now captured, so an
    // off-loop reader never sees a torn per_kind/aggregate pair. RT-safe memcpy.
    comm_->PublishCommStats();

    StepServoReset();
    StepFaultReset();
  }

  // One step of a requested servo reset, after this cycle's reads and streaks
  // are accounted. Its frame goes out behind the cycle's own; the reply comes
  // in with a later cycle's receive.
  void StepServoReset() noexcept {
    if (servo_paused_.load(std::memory_order_acquire)) {
      return;
    }
    if (servo_request_.load(std::memory_order_relaxed) &&
        servo_request_.exchange(false, std::memory_order_acquire)) {
      servo_link_hold_.store(true, std::memory_order_relaxed);  // over a release below
      servo_machine_.Begin(*comm_);
    }
    const bool active = servo_machine_.Active();
    if (!active && !servo_link_hold_.load(std::memory_order_relaxed)) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const bool reads_good = !LinkDown(1, 1);  // no read channel is mid-streak
    if (active) {
      const bool estop = estop_flag_ != nullptr && estop_flag_->load(std::memory_order_acquire);
      servo_machine_.Step(now, reads_good, estop, *comm_);
      if (!servo_machine_.Active()) {
        servo_report_seqlock_.Store(servo_machine_.report());
        servo_hold_until_ = now + kServoLinkHold;
        servo_busy_.store(false, std::memory_order_release);
      }
    } else if (reads_good || now >= servo_hold_until_) {
      servo_link_hold_.store(false, std::memory_order_relaxed);
    }
  }

  // One step of a requested fault reset, as StepServoReset. Outside a reset it
  // still drops this cycle's command while the last one left them withheld.
  void StepFaultReset() noexcept {
    std::optional<float> command_gap;
    if (fault_machine_.WithholdCommands() && has_pending_write_) {
      command_gap = PendingCommandGap();
      has_pending_write_ = false;
    }
    if (servo_paused_.load(std::memory_order_acquire)) {
      return;
    }
    if (fault_request_.load(std::memory_order_relaxed) &&
        fault_request_.exchange(false, std::memory_order_acquire)) {
      fault_link_hold_.store(true, std::memory_order_relaxed);  // over a release below
      fault_machine_.Begin(*comm_);
    }
    const bool active = fault_machine_.Active();
    if (!active && !fault_link_hold_.load(std::memory_order_relaxed)) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const bool reads_good = !LinkDown(1, 1);
    if (active) {
      const bool estop = estop_flag_ != nullptr && estop_flag_->load(std::memory_order_acquire);
      fault_machine_.Step(now, reads_good, estop, command_gap, *comm_);
      // Before the release of fault_busy_ below, which a requester reads first.
      fault_withheld_.store(fault_machine_.WithholdCommands(), std::memory_order_relaxed);
      if (fault_machine_.report().accepted) {
        servo_machine_.ClearOnOwed();  // the hand switches its servos on itself
      }
      if (!fault_machine_.Active()) {
        fault_report_seqlock_.Store(fault_machine_.report());
        fault_hold_until_ = now + kServoLinkHold;
        fault_busy_.store(false, std::memory_order_release);
      }
    } else if (reads_good || now >= fault_hold_until_) {
      fault_link_hold_.store(false, std::memory_order_relaxed);
    }
  }

  // Largest distance [rad] between the latched command and this cycle's
  // position reads; infinity without a read or for a command that is no number.
  [[nodiscard]] float PendingCommandGap() const noexcept {
    if (!read_outcome_.joint_ok) {
      return std::numeric_limits<float>::infinity();
    }
    float gap = 0.0f;
    for (std::size_t i = 0; i < pending_cmd_.size(); ++i) {
      const float d = std::abs(pending_cmd_[i] - cyc_.state.joint_positions[i]);
      if (!std::isfinite(d)) {
        return std::numeric_limits<float>::infinity();
      }
      gap = std::max(gap, d);
    }
    return gap;
  }

  // Fake-hand comm cycle (CommLoop thread only; use_fake_hand). Replaces the UDP
  // write+read transaction with the first-order LPF model (StepFakeModel) and
  // reuses RunCommCycleTail (store + callback + state_read_once latch) and the
  // timing path, so fake mode drives the same thread + publish structure as real
  // mode. Link/forensic telemetry is skipped (no real link). noexcept +
  // allocation-free (rt-path.md compliant).
  void RunFakeCommCycle() noexcept {
    // Fake-mode cycle body, nested under the hand_comm_tick span still open in
    // RunCommCycle (this is reached via its use_fake_hand_ early return).
    RTC_TRACE_SCOPE("hand_fake_cycle");

    // Latch the most recent staged command (last-command-wins), the same RT-safe
    // handoff the real path uses. An uncommanded interval keeps the last target
    // latched so the LPF continues settling toward it.
    if (event_pending_.exchange(false, std::memory_order_acquire)) {
      fake_cmd_target_ = staged_cmd_seqlock_.Load().pos;  // the fake has no feedforward
    }

    // Sensor decimation — mirror the real cycle so the sensor post-process +
    // publish cadence match (is_sensor_cycle gates RunCommCycleTail's work).
    ++sensor_cycle_counter_;
    const bool is_sensor_cycle = (sensor_cycle_counter_ >= sensor_decimation_);
    if (is_sensor_cycle)
      sensor_cycle_counter_ = 0;

    const auto t0 = std::chrono::steady_clock::now();

    UdpHandState state{};
    StepFakeModel(state);  // fills motor/joint pos, vel, effort from the LPF

    // Mirror the commanded pose into the 1b force channel (fx,fy,fz per
    // fingertip) so the force pipeline — sensor publish + FT inference — is
    // exercisable in fake mode. Harmless on 1a (sensor_force unused there).
    for (int f = 0; f < num_fingertips_ && f < udp_hand_driver::kMaxFingertips; ++f) {
      for (int j = 0; j < 3; ++j) {
        const auto src = static_cast<std::size_t>((f * 3 + j) % kNumHandMotors);
        const auto dst = static_cast<std::size_t>(f) *
                             static_cast<std::size_t>(udp_hand_driver::kP1bValuesPerFingertip) +
                         static_cast<std::size_t>(j);
        state.sensor_force[dst] = fake_cmd_target_[src];
      }
    }
    cached_sensor_force_ = state.sensor_force;
    cached_sensor_contact_ = state.sensor_contact;  // stays zero: no contact model

    // Advance the freshness sequence only on a sensor cycle — parity with the
    // real read path (bumps under is_sensor_cycle at lines ~876/985). On a
    // decimated non-sensor cycle the sensor snapshot is NOT refreshed, so
    // leaving sensor_seq unchanged lets the detector's freshness gate treat the
    // republished snapshot as stale, exactly as in real mode. RunCommCycleTail
    // stamps state.sensor_seq from this counter.
    if (is_sensor_cycle)
      ++sensor_seq_;

    loop_->MarkState();  // end of the (fake) read phase (base t1)

    std::array<int32_t, udp_hand_driver::kMaxHandSensors> sensor_data_raw{};
    const CommCycleTailResult tail =
        RunCommCycleTail(state, sensor_data_raw, /*any_recv_ok=*/true, is_sensor_cycle);

    // Minimal timing record: fake mode has no per-channel UDP phases, so only the
    // whole-cycle span is meaningful. Marks the cycle valid so it is retained.
    UdpHandTimingProfiler::PhaseTiming pt;
    pt.is_bulk_mode = is_bulk_;
    pt.total_ok = true;
    FinalizePhaseTiming(pt, tail, t0, t0, is_sensor_cycle);

    cycle_count_.fetch_add(1, std::memory_order_relaxed);
  }

  // First-order LPF hand model (CommLoop thread only). Steps fake_pos_ toward
  // fake_cmd_target_ and fills both motor- and joint-space pos/vel/effort of
  // `state` identically (fake has no gearing distinction). Per-joint math is
  // delegated to the pure static FakeLpfStep for unit testing. noexcept + alloc-
  // free.
  void StepFakeModel(UdpHandState& state) noexcept {
    RTC_TRACE_SCOPE("hand_fake_step");
    const float alpha = static_cast<float>(fake_alpha_);
    const float inv_dt = static_cast<float>(loop_rate_hz_);  // 1/dt = loop_rate_hz
    const float kp = static_cast<float>(fake_effort_stiffness_);
    const float kd = static_cast<float>(fake_effort_damping_);
    for (int i = 0; i < kNumHandMotors; ++i) {
      const auto iu = static_cast<std::size_t>(i);
      const FakeJointSample s =
          FakeLpfStep(fake_cmd_target_[iu], fake_pos_[iu], alpha, inv_dt, kp, kd);
      fake_pos_[iu] = s.pos;
      state.motor_positions[iu] = s.pos;
      state.motor_velocities[iu] = s.vel;
      state.motor_currents[iu] = s.effort;
      state.joint_positions[iu] = s.pos;
      state.joint_velocities[iu] = s.vel;
      state.joint_currents[iu] = s.effort;
    }
    state.num_fingertips = num_fingertips_;
    state.motor_valid = true;
    state.joint_valid = true;
    state.received_joint_mode = static_cast<uint8_t>(joint_io_mode_);
  }

  // HandCommLoopMember: the loop is about to exit on an E-Stop (this hand's
  // own head check or another hand's — D70). Subscriber callbacks gate on
  // IsRunning(), so they stop feeding a loop that is about to exit; ordered
  // before any hand's zero-write by the loop.
  void MarkLoopStopping() noexcept override { running_.store(false, std::memory_order_release); }

  // Terminal E-Stop zero-write, invoked once by HandCommLoop::OnLoopAborted()
  // on the loop thread as the loop unwinds (moved out of RunCommCycle's E-Stop
  // branch per review #2-A so the hot path stays free of the write + its recv).
  // Fire-and-forget through the HandComm seam: zero position AND zero
  // feedforward, no echo wait, allocation-free, noexcept. E-STOP path (E-8):
  // the UDP comm sends the same single datagram as before the seam; the CAN FD
  // comm sends feedforward zeros → position zeros (epic #895 D26 · D33).
  void OnCommLoopAborted() noexcept override {
    // Sibling of hand_comm_tick, NOT a child — HandCommLoop::OnLoopAborted() calls
    // this after the tick loop has unwound, so it lands on the loop thread's
    // lane outside any hand_comm_tick span.
    RTC_TRACE_SCOPE("hand_estop_zero_write");
    const HandMotorArray zeros{};
    comm_->WriteCommandFireAndForget(zeros, zeros);
  }

  // Intermediate timestamps + FT cost from RunCommCycleTail, so each mode's
  // caller can fill its own PhaseTiming (the phase fields differ per mode).
  struct CommCycleTailResult {
    std::chrono::steady_clock::time_point compute_done;  // end of sensor post-process
    std::chrono::steady_clock::time_point tail_done;     // end of the SeqLock store
    double ft_infer_us{0.0};
  };

  // Common bulk/individual cycle tail (CommLoop thread only — no sync). Runs the
  // gated sensor post-process (PreFilter/ApplyFilters/DetectDrift/RunFTInference),
  // MarkCompute, shared state finalize, the first-state latch + log, then the
  // SeqLock store and callback. The caller has already captured the read-end
  // timestamp and called MarkState(); mode-specific state fields (bulk's
  // sensor_force) must be set on `state` before calling. The post-process gate is
  // unified to `is_sensor_cycle && RunsSensorPostProcess()`: individual mode is
  // 1a-only (the node rejects 1b+individual), where RunsSensorPostProcess() is
  // always true, so the added predicate is behavior-neutral there.
  // noexcept + allocation-free (rt-path.md compliant).
  [[nodiscard]] CommCycleTailResult RunCommCycleTail(
      UdpHandState& state, std::array<int32_t, udp_hand_driver::kMaxHandSensors>& sensor_data_raw,
      bool any_recv_ok, bool is_sensor_cycle) noexcept {
    RTC_TRACE_SCOPE("hand_comm_tail");
    CommCycleTailResult result{};
    if (is_sensor_cycle && sensor_protocol_->RunsSensorPostProcess()) {
      sensor_data_raw = cached_sensor_data_;
      {
        RTC_TRACE_SCOPE("hand_sensor_postproc");
        sensor_processor_.PreFilter();
        sensor_processor_.ApplyFilters(cached_sensor_data_);
        sensor_processor_.DetectDrift(sensor_data_raw);
      }
      result.ft_infer_us = RunFTInference(cached_sensor_data_);
    }

    result.compute_done = std::chrono::steady_clock::now();
    loop_->MarkCompute();  // end of compute phase (base t2)

    state.sensor_data_raw = sensor_data_raw;
    state.sensor_data = cached_sensor_data_;
    state.num_fingertips = num_fingertips_;
    state.valid = any_recv_ok;
    state.sensor_seq = sensor_seq_;  // freshness gate for the failure detector

    // Publish the state BEFORE flipping the first-state latch. HasStateBeenRead()
    // gates write-enable and freshness consumers, so the latch must imply the
    // valid state is already visible via GetLatestState(). Setting it before the
    // Store left a window where HasStateBeenRead()==true but GetLatestState().valid
    // was still false — harmless-looking but it widens under non-RT scheduling
    // (flaky test_udp_hand_controller in CI). The release store pairs with the
    // acquire load in HasStateBeenRead() so the seqlock publish is visible first.
    state_seqlock_.Store(state);
    if (any_recv_ok && !state_read_once_.load(std::memory_order_relaxed)) {
      state_read_once_.store(true, std::memory_order_release);
      // Throttled as a defensive RT-safety net; the state_read_once_ gate
      // already guarantees this fires at most once per Start().
      RCLCPP_INFO_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                           ::udp_hand_driver::logging::kThrottleIdleMs,
                           "First hand state received (write commands now enabled)");
    }

    // No consumer call here. Publishing is a pull: the node polls
    // state_sequence() from its executor thread and reads the SeqLock snapshot
    // (issue #345). Before that, RunCommCycleTail invoked a std::function that
    // did now() + ROS message fill + 5 publishes on this SCHED_FIFO 65 thread.
    result.tail_done = std::chrono::steady_clock::now();
    last_tick_end_ns_.store(SteadyNs(result.tail_done), std::memory_order_relaxed);
    return result;
  }

  // Copy the leading kNumHandMotors of a wire-width motor triplet into the
  // published state's three arrays (one helper for both spaces so a pos/vel/cur
  // mix-up cannot pass the compiler). CommLoop thread only; noexcept.
  static void CopyTriplet(const MotorTriplet& src, std::array<float, kNumHandMotors>& pos,
                          std::array<float, kNumHandMotors>& vel,
                          std::array<float, kNumHandMotors>& cur) noexcept {
    std::copy_n(src.pos.begin(), kNumHandMotors, pos.begin());
    std::copy_n(src.vel.begin(), kNumHandMotors, vel.begin());
    std::copy_n(src.cur.begin(), kNumHandMotors, cur.begin());
  }

  // Fill the mode-independent tail of a PhaseTiming record and push it to the
  // profiler. Bulk and individual modes differ only in the read-end timestamp
  // that anchors sensor_proc_us (bulk t3, individual t4) — passed as
  // sensor_proc_base. CommLoop thread only; noexcept + allocation-free.
  void FinalizePhaseTiming(UdpHandTimingProfiler::PhaseTiming& pt, const CommCycleTailResult& tail,
                           std::chrono::steady_clock::time_point sensor_proc_base,
                           std::chrono::steady_clock::time_point t0,
                           bool is_sensor_cycle) noexcept {
    pt.sensor_proc_us =
        std::chrono::duration<double, std::micro>(tail.compute_done - sensor_proc_base).count() -
        tail.ft_infer_us;
    pt.ft_infer_us = tail.ft_infer_us;
    pt.total_us = std::chrono::duration<double, std::micro>(tail.tail_done - t0).count();
    pt.is_sensor_cycle = is_sensor_cycle;
    timing_profiler_.Update(pt);
  }

  // Consume any pending calibration request. Called on CommLoop thread.
  void DispatchCalibrationRequest() noexcept {
    if (!calib_request_pending_.load(std::memory_order_acquire))
      return;
    const PendingCalibration req = pending_calib_;
    calib_request_pending_.store(false, std::memory_order_release);

    // Calibration START/ABORT are externally triggered, but the dispatch runs
    // on the CommLoop hot path. Throttle *every* site as a defensive RT-safety
    // net even though duplicate requests are already de-duped upstream (RT-3).
    // The error paths below throttle too: the two failure WARNs used to be the
    // only unthrottled logs on this path, which is exactly backwards — a
    // repeating request with no inferencer, or an unknown sensor_type, is
    // precisely the case that floods the RT thread (issue #345). They all share
    // throttle_clock_ (see its declaration for why sharing is free).

    switch (req.sensor_type) {
      case calibration::kSensorBarometer: {
        if (!ft_inferencer_) {
          RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                               ::udp_hand_driver::logging::kThrottleSlowMs,
                               "Calibration: barometer request ignored (no inferencer)");
          return;
        }
        if (req.action == calibration::kActionStart) {
          RCLCPP_INFO_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                               ::udp_hand_driver::logging::kThrottleSlowMs,
                               "Calibration: barometer START (sample_count=%u)",
                               static_cast<unsigned>(req.sample_count));
          ft_inferencer_->ResetCalibration(req.sample_count);
        } else if (req.action == calibration::kActionAbort) {
          RCLCPP_INFO_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                               ::udp_hand_driver::logging::kThrottleSlowMs,
                               "Calibration: barometer ABORT (noop)");
          // Currently barometer cal has no externally-visible abort state;
          // leaving the in-progress buffers alone is acceptable.
        }
        break;
      }
      // Future sensors: add cases here.
      default:
        RCLCPP_WARN_THROTTLE(::udp_hand_driver::logging::ControllerLogger(), throttle_clock_,
                             ::udp_hand_driver::logging::kThrottleSlowMs,
                             "Calibration: unknown sensor_type=%u",
                             static_cast<unsigned>(req.sensor_type));
        break;
    }
  }

  // Run FT calibration or inference. Returns inference elapsed time in us.
  double RunFTInference(
      const std::array<int32_t, udp_hand_driver::kMaxHandSensors>& sensor_data) noexcept {
    RTC_TRACE_SCOPE("hand_ft_infer");
    // Consume any pending calibration request before processing this cycle.
    DispatchCalibrationRequest();

    if (!ft_enabled_ || !ft_inferencer_)
      return 0.0;

    if (!ft_inferencer_->is_calibrated()) {
      static_cast<void>(ft_inferencer_->FeedCalibration(sensor_data, num_fingertips_));
      return 0.0;
    }

    const auto ft_t0 = std::chrono::steady_clock::now();
    auto ft_result = ft_inferencer_->Infer(sensor_data, num_fingertips_);
    const auto ft_t1 = std::chrono::steady_clock::now();
    ft_seqlock_.Store(ft_result);
    return std::chrono::duration<double, std::micro>(ft_t1 - ft_t0).count();
  }

  rtc::ThreadConfig thread_cfg_;
  // CommLoop cadence (Hz). Drives the self-clocked read/publish period; write
  // is command-gated (see RunCommCycle). Validated (> 0) in Start().
  double loop_rate_hz_;
  int sensor_decimation_;
  // Whole-cycle UDP decimation (load-reduction test knob). N → 1 real comm
  // cycle per N CommLoop cycles; the other N-1 do no send/recv/publish. 1 =
  // communicate every cycle (default; bit-identical to pre-feature behavior).
  int comm_decimation_;
  int num_fingertips_;
  bool use_fake_hand_;
  // Fake-hand dynamics config (use_fake_hand only; see StepFakeModel).
  double fake_lpf_tau_s_;
  double fake_effort_stiffness_;
  double fake_effort_damping_;
  ServoResetConfig servo_reset_cfg_;
  FaultResetConfig fault_reset_cfg_;
  std::vector<std::string> fingertip_names_;
  HandCommunicationMode communication_mode_;
  bool sensor_init_ok_{false};

  // F/T inferencer config (before comm_ for initializer list order)
  FingertipFTInferencer::Config ft_config_;

  // Firmware sensor protocol (version seam). Defaulted to 1a in Start() if the
  // node did not inject one. Owned here; the CommLoop dispatches sensor decode
  // and queries capabilities (motor-space read, post-process) through it.
  std::unique_ptr<SensorProtocol> sensor_protocol_;

  // Sub-systems. comm_ is the link seam (HandComm): UdpHandComm by default,
  // replaceable through SetHandComm() before Start(). Never null.
  std::unique_ptr<HandComm> comm_;
  UdpHandSensorProcessor sensor_processor_;
  UdpHandTimingProfiler timing_profiler_;
  std::unique_ptr<FingertipFTInferencer> ft_inferencer_;
  rtc::SeqLock<udp_hand_driver::FingertipFTState> ft_seqlock_{};
  bool ft_enabled_{false};

  // E-Stop flag (set by RtControllerNode, null if not used)
  std::atomic<bool>* estop_flag_{nullptr};

  // Command handoff (RT-safe, no wake primitive): the producer
  // (SendCommandAndRequestStates — ROS command sub / CM ControlLoop) stores the
  // latest cmd into the SeqLock and sets event_pending_ (release). The
  // self-clocked CommLoop latches it at the top of its next cycle (acquire).
  rtc::SeqLock<StagedHandCommand> staged_cmd_seqlock_{};
  std::atomic<bool> event_pending_{false};

  // Count of cycles skipped by comm_decimation_ (load-reduction telemetry).
  std::atomic<uint64_t> comm_skip_count_{0};

  // Shared state
  std::atomic<bool> running_{false};
  // Atomic: written on the CommLoop thread (release, AFTER state_seqlock_.Store),
  // read cross-thread via HasStateBeenRead() (acquire). The release/acquire pair
  // guarantees the published state is visible once the latch reads true.
  std::atomic<bool> state_read_once_{false};  // True after first successful state read
  static_assert(std::atomic<bool>::is_always_lock_free,
                "state_read_once_ must be lock-free on the RT CommLoop path");

  // Fake-hand model state (CommLoop thread only; use_fake_hand). Preallocated
  // so StepFakeModel() stays allocation-free on the RT path. fake_alpha_ and
  // fake_dt_ are derived once in Start() from loop_rate_hz_ and fake_lpf_tau_s_.
  std::array<float, kNumHandMotors> fake_cmd_target_{};  // latest commanded pose (LPF input)
  std::array<float, kNumHandMotors> fake_pos_{};         // filtered pose (LPF state)
  double fake_alpha_{0.0};                               // LPF coeff dt/(τ+dt)
  double fake_dt_{0.0};                                  // 1/loop_rate_hz (s)
  rtc::HandTimingBuffer* timing_producer_{nullptr};
  rtc::SeqLock<UdpHandState> state_seqlock_{};
  std::atomic<std::size_t> cycle_count_{0};

  // Non-RT: captured in Start() — the origin of ElapsedSeconds().
  std::chrono::steady_clock::time_point start_time_{};
  // End of the last completed cycle (steady_clock ns), the end of the run once
  // the loop has stopped (ElapsedSeconds, #927 I-2). Stored by RunCommCycleTail
  // on the CommLoop thread from the timestamp it already takes — one relaxed
  // store, no extra clock read. Seeded with start_time_ by Start() /
  // InitFakeForTest(), so a run that stops before its first cycle reads 0
  // rather than the previous run.
  std::atomic<std::int64_t> last_tick_end_ns_{0};
  static_assert(std::atomic<std::int64_t>::is_always_lock_free,
                "last_tick_end_ns_ must be lock-free on the RT CommLoop path");

  [[nodiscard]] static std::int64_t SteadyNs(std::chrono::steady_clock::time_point t) noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
  }

  // Shared by Start() and InitFakeForTest(), after PrepareRun(): the run's
  // origin and its last-tick seed are in place before running_ publishes them
  // (release), so ElapsedSeconds() never pairs a new run with the previous
  // run's last tick.
  void BeginRun() noexcept {
    start_time_ = std::chrono::steady_clock::now();
    last_tick_end_ns_.store(SteadyNs(start_time_), std::memory_order_relaxed);
    running_.store(true, std::memory_order_release);
  }

  // Link health. consecutive_recv_failures_ is the aggregate "no channel
  // answered this cycle" streak — kept for onset/steady logging + the forensic
  // JSON field. channel_consec_fail_ is the PER-CHANNEL streak that drives the
  // strict link-down decision (#1): one healthy channel no longer masks a dead
  // one. Writer = CommLoop; readers = detector / publish / stats threads
  // (relaxed atomics, tear-free scalar reads).
  std::atomic<uint64_t> consecutive_recv_failures_{0};
  std::array<std::atomic<uint32_t>, kNumRequestKinds> channel_consec_fail_{};

  // Cycle outcome ring (writer: CommLoop; readers: failure detector, stats
  // save). outcome_ring_working_ accumulates across cycles (CommLoop-thread
  // only); each cycle ends with one Store() into the SeqLock (~0.5 KB copy —
  // negligible at loop_rate_hz).
  static_assert(std::is_trivially_copyable_v<CycleOutcomeRing>,
                "SeqLock payload must be trivially copyable");
  rtc::SeqLock<CycleOutcomeRing> outcome_ring_seqlock_{};
  CycleOutcomeRing outcome_ring_working_{};

  // ── RunCommCycle hot-path state (CommLoop thread only — no sync) ─────────
  // Per-loop-lifetime constants hoisted in Start() from sensor_protocol_ /
  // communication_mode_.
  bool is_bulk_{false};
  packets::JointMode joint_io_mode_{packets::JointMode::kJoint};

  // Latched write command + its pending flag (per-command gate). pending_cmd_
  // holds the last staged command; has_pending_write_ is set when latched and
  // cleared after one write attempt (see the write gate in RunCommCycle).
  // pending_ff_ is the per-motor feedforward torque (Nm) latched with the same
  // command and handed to the comm with every write (epic #895 D39); the UDP
  // comm ignores it, the CAN FD comm converts it to A (D50).
  std::array<float, kNumHandMotors> pending_cmd_{};
  HandMotorArray pending_ff_{};
  bool has_pending_write_{false};

  // HandComm read-cycle plan (per-run constants hoisted in PrepareRun, `sensors`
  // flipped per cycle), the scratch the comm fills in place, and the outcome it
  // reports. All preallocated — the RT path never zeroes or allocates them.
  HandReadPlan read_plan_{};
  HandReadBuffers read_bufs_{};
  HandReadOutcome read_outcome_{};

  // One comm cycle's working state from BeginCommCycle to EndCommCycle. A
  // member, not locals, because a shared-request tick (#956) spreads the cycle
  // over three loop calls (S2: preallocated, RT-1). Reset at the head of every
  // real comm cycle and in PrepareRun, so a tick aborted between Prepare and
  // Finish leaves nothing for the next run. CommLoop thread only.
  struct CycleScratch {
    UdpHandState state{};
    std::array<int32_t, udp_hand_driver::kMaxHandSensors> cached_sensor_data_raw{};
    std::chrono::steady_clock::time_point t0{};
    bool any_recv_ok{false};
    uint8_t attempted_mask{0};
    uint8_t ok_mask{0};
    bool write_gate_open{false};
    bool write_attempted{false};
    bool write_ok{false};
    bool is_sensor_cycle{false};
    bool motor_space_attempted{false};
    // Shared-request tick only: set by PrepareSharedReqCycle, stamped at the
    // head of FinishSharedReqCycle (read_all_sensor_us base).
    bool shared_req{false};
    std::chrono::steady_clock::time_point finish_start{};
  };

  CycleScratch cyc_{};

  // Sensor caches (persist across decimated sensor cycles). 1a int32 pipeline
  // vs 1b float force; the unused one stays zero.
  std::array<int32_t, udp_hand_driver::kMaxHandSensors> cached_sensor_data_{};
  std::array<float, udp_hand_driver::kMaxSensorForceValues> cached_sensor_force_{};
  std::array<uint8_t, udp_hand_driver::kMaxFingertips> cached_sensor_contact_{};

  // Decimation counters (CommLoop thread only).
  int sensor_cycle_counter_{0};
  int comm_cycle_counter_{0};

  // Monotonic sensor-freshness sequence (CommLoop thread only). Bumped once per
  // cycle that produced a fresh validated sensor read; published into
  // UdpHandState::sensor_seq so the ~50 Hz detector can distinguish a genuine
  // firmware stall from a decimated byte-frozen republish it polled twice.
  uint32_t sensor_seq_{0};

  // Servo reset. The machine belongs to the CommLoop thread while the loop runs
  // and to the stop path once it is joined.
  static constexpr std::chrono::milliseconds kServoLinkHold{100};
  ServoResetMachine servo_machine_{};
  std::chrono::steady_clock::time_point servo_hold_until_{};
  std::atomic<bool> servo_request_{false};    // requester sets, CommLoop takes
  std::atomic<bool> servo_paused_{false};     // stop path sets, PrepareRun clears
  std::atomic<bool> servo_busy_{false};       // requester sets, CommLoop clears
  std::atomic<bool> servo_link_hold_{false};  // read by the failure detector
  rtc::SeqLock<ServoResetReport> servo_report_seqlock_{};

  // Fault reset: same owners and handoff. servo_paused_ freezes it too.
  FaultResetMachine fault_machine_{};
  std::chrono::steady_clock::time_point fault_hold_until_{};
  std::atomic<bool> fault_request_{false};
  std::atomic<bool> fault_busy_{false};
  std::atomic<bool> fault_link_hold_{false};
  std::atomic<bool> fault_withheld_{false};  // WithholdCommands() for the requesting thread
  rtc::SeqLock<FaultResetReport> fault_report_seqlock_{};

  // Pending calibration request (ROS thread -> CommLoop handoff).
  // Written by RequestCalibration() (arbitrary thread), consumed by
  // DispatchCalibrationRequest() (CommLoop thread). Last-wins semantics.
  struct PendingCalibration {
    uint8_t sensor_type{0};
    uint8_t action{0};
    uint16_t sample_count{0};
  };

  PendingCalibration pending_calib_{};
  std::atomic<bool> calib_request_pending_{false};

  // Time source for every RCLCPP_*_THROTTLE on the CommLoop hot path.
  //
  // These used to be function-local `static rclcpp::Clock`s, which are
  // *dynamically* initialized — the constructor runs the first time control
  // reaches that line. rclcpp::Clock holds a std::unique_ptr<Impl>, so that
  // constructor heap-allocates, and the "first time" for all five call sites is
  // a tick on the SCHED_FIFO CommLoop thread (first E-Stop, first recv failure,
  // first state read, first calibration dispatch). That is an RT-1 violation
  // that only fires once, on the least convenient tick. As a member it is
  // constructed here, off the RT path.
  //
  // One clock serves all five sites because it is only the time source: rcutils
  // keeps each site's throttle state in a `static` local at the macro expansion
  // point (RCUTILS_LOG_CONDITION_THROTTLE_BEFORE), not in the clock. Sharing it
  // neither couples the sites nor changes any throttle period. By the same
  // token, moving these off `static` does NOT make throttle state per-instance —
  // that state is shared across UdpHandController instances either way.
  //
  // The enclosing constructor is noexcept: an rcl steady-clock init failure
  // terminates. It did before too (the lazy init sat inside noexcept
  // RunCommCycle) — this only moves the terminate off the RT loop.
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};

  // Self-clocked comm thread of a controller that runs alone. Declared last so
  // ~HandCommLoop joins the loop before any member it touches (comm_,
  // sensor_processor_, …) is destroyed. Stop()/~UdpHandController also Join()
  // it explicitly.
  HandCommLoop own_loop_;

  // The loop this hand runs on: own_loop_, or the one handed to AttachLoop().
  // Every RunCommCycle call into the loop goes through it. Non-RT writes only
  // while not running.
  HandCommLoop* loop_{&own_loop_};
};

}  // namespace udp_hand_driver

#endif  // UDP_HAND_DRIVER_UDP_HAND_CONTROLLER_HPP_
