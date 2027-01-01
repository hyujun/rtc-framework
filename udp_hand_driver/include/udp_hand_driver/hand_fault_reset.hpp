#ifndef UDP_HAND_DRIVER_HAND_FAULT_RESET_HPP_
#define UDP_HAND_DRIVER_HAND_FAULT_RESET_HPP_

// Fault reset: a Fault Clear or driver reset command, then the hand recovers and homes by
// itself (servos off → errors cleared → on → homing, about 20 s on proto2).
//
//   IDLE → SEND → AWAIT_ACCEPT → HOMING → RESUME → REJOIN → IDLE
//           └── no reply: clear is re-sent, driver reset keeps listening · refused: re-sent later
//
// A driver reset is never repeated over a silence: the hand may be on it with only
// its accept lost. The completion, or the end of the wait for it, settles that.
//
// The hand answers twice: at once (accepted or refused) and when homing is over
// (the completion, sent once). In between it may be silent, and a position it
// does report is not the joint angle. So, from the first send:
//   - DiscardReads(): the owner publishes no joint state until the completion
//     has arrived and kResumeCycles good cycles followed it;
//   - WithholdCommands(): the owner sends no position / feedforward command
//     until, after that, the latest one is within kRejoinToleranceRad of the
//     measured pose. A command made from the pose before homing would throw the
//     hand back there. A window without any command ends it too.
//
// A failure keeps what it cannot vouch for: with the hand's state unknown (no
// reply, no completion) both stay on; after a completion that reports a
// failure, or a command that never came close, only the commands stay withheld.
// The next successful reset or a new run (Reset()) lifts them.
//
// Pure and RT-safe like ServoResetMachine (hand_servo_reset.hpp): clock, cycle
// result and link are arguments; noexcept, allocation-free, never waits.

#include "udp_hand_driver/hand_comm.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <type_traits>

namespace udp_hand_driver {

struct FaultResetConfig {
  /// First send → the hand's completion [s]. Re-sends after a refusal or a lost
  /// reply spend the same time, so that the silence stays bounded.
  double complete_timeout_s{30.0};
  /// Driver reset is not repeated after an unanswered send.
  FaultCommand command{FaultCommand::kDriverReset};
};

/// Longest `complete_timeout_s` accepted [s].
inline constexpr double kFaultResetMaxCompleteTimeoutS = 60.0;
/// Wait for steady telemetry after the completion [s].
inline constexpr double kFaultResetResumeTimeoutS = 0.5;
/// Wait for a command close to the measured pose [s].
inline constexpr double kFaultResetRejoinTimeoutS = 1.0;

/// Longest time a reset that succeeds publishes no joint state [s]. The device
/// timeout of the controller manager must be longer.
[[nodiscard]] constexpr double FaultResetMaxSilenceS(const FaultResetConfig& cfg) noexcept {
  return cfg.complete_timeout_s + kFaultResetResumeTimeoutS;
}

/// Longest a reset can take from its first send to its end [s].
[[nodiscard]] constexpr double FaultResetWorstCaseS(const FaultResetConfig& cfg) noexcept {
  return FaultResetMaxSilenceS(cfg) + kFaultResetRejoinTimeoutS;
}

/// At least 1 s (every accept wait fits in it) and within the maximum.
[[nodiscard]] inline bool IsValidFaultResetConfig(const FaultResetConfig& cfg) noexcept {
  return std::isfinite(cfg.complete_timeout_s) && cfg.complete_timeout_s >= 1.0 &&
         cfg.complete_timeout_s <= kFaultResetMaxCompleteTimeoutS &&
         (cfg.command == FaultCommand::kClear || cfg.command == FaultCommand::kDriverReset);
}

enum class FaultResetOutcome : uint8_t {
  kDone,
  kNotSent,       ///< the link refused every send — nothing happened
  kRejected,      ///< the hand does not know the command — nothing happened
  kNoReply,       ///< the last send was never answered — the hand's state is unknown
  kNoCompletion,  ///< no completion in time — the hand's state is unknown
  kFailed,        ///< the hand reported that the recovery or homing failed
  kNoTelemetry,   ///< completed, but the telemetry did not come back
  kCommandFar,    ///< completed, but the commands stayed away from the measured
                  ///< pose
  kEstop,         ///< an E-Stop ended it; the hand goes on by itself
};

/// Stable short name for logs and the service reply.
[[nodiscard]] constexpr const char* FaultResetOutcomeName(FaultResetOutcome o) noexcept {
  switch (o) {
    case FaultResetOutcome::kDone:
      return "done";
    case FaultResetOutcome::kNotSent:
      return "not_sent";
    case FaultResetOutcome::kRejected:
      return "rejected";
    case FaultResetOutcome::kNoReply:
      return "no_reply";
    case FaultResetOutcome::kNoCompletion:
      return "no_completion";
    case FaultResetOutcome::kFailed:
      return "failed";
    case FaultResetOutcome::kNoTelemetry:
      return "no_telemetry";
    case FaultResetOutcome::kCommandFar:
      return "command_far";
    case FaultResetOutcome::kEstop:
      return "estop";
  }
  return "unknown";
}

/// What one reset did. Trivially copyable (SeqLock payload). Times in ms.
struct FaultResetReport {
  FaultResetOutcome outcome{FaultResetOutcome::kDone};
  int sends{0};           ///< Recovery frames sent
  bool accepted{false};   ///< the hand took the command (or was already on it)
  bool completed{false};  ///< the completion arrived
  uint8_t result{0};      ///< of the completion, or of a kRejected answer
  float homing_ms{0.f};   ///< first send → completion
  float total_ms{0.f};    ///< first send → end
};

static_assert(std::is_trivially_copyable_v<FaultResetReport>,
              "SeqLock payload must be trivially copyable");

class FaultResetMachine {
 public:
  using Clock = std::chrono::steady_clock;

  static constexpr int kMaxSends = 3;       ///< sends that may go unanswered
  static constexpr int kMaxSendCycles = 5;  ///< cycles a refused send (full tx queue) is retried
  static constexpr int kResumeCycles = 10;  ///< good cycles that count as steady telemetry
  static constexpr float kRejoinToleranceRad = 0.1f;
  static constexpr std::chrono::milliseconds kAcceptTimeout{200};
  static constexpr std::chrono::milliseconds kRefusedRetry{500};

  /// Not while Active().
  void Configure(const FaultResetConfig& cfg) noexcept {
    complete_timeout_ = ToDuration(cfg.complete_timeout_s);
    command_ = cfg.command;
  }

  /// Back to idle with nothing discarded or withheld (a new run).
  void Reset() noexcept {
    state_ = State::kIdle;
    report_ = {};
    discard_ = withhold_ = false;
  }

  /// Begin a reset; its first Step() sends. Ignored while Active().
  template <typename Link>
  void Begin(Link& link) noexcept {
    if (Active())
      return;
    prior_discard_ = discard_;
    prior_withhold_ = withhold_;
    link.ClearFaultReplies();
    report_ = {};
    failed_sends_ = unanswered_ = good_cycles_ = 0;
    command_seen_ = false;
    state_ = State::kSend;
  }

  [[nodiscard]] bool Active() const noexcept { return state_ != State::kIdle; }

  [[nodiscard]] bool DiscardReads() const noexcept { return discard_; }

  [[nodiscard]] bool WithholdCommands() const noexcept { return withhold_; }

  /// The last reset, once it is no longer Active().
  [[nodiscard]] const FaultResetReport& report() const noexcept { return report_; }

  /// One comm cycle. `telemetry_ok`: this cycle's reads all arrived. `estop`:
  /// read right before the call. `command_gap`: largest distance [rad] between
  /// the command received this cycle and the measured pose; empty without one.
  template <typename Link>
  void Step(Clock::time_point now, bool telemetry_ok, bool estop, std::optional<float> command_gap,
            Link& link) noexcept {
    if (!Active())
      return;
    if (estop) {
      Finish(FaultResetOutcome::kEstop, now);
      return;
    }
    uint8_t result = 0;
    if (report_.sends > 0 && !report_.completed &&
        link.TakeFaultCommandReply(command_, FaultReply::kCompletion, result)) {
      report_.accepted = report_.completed = true;
      report_.result = result;
      report_.homing_ms = Ms(now - t_first_);
      if (result != 0) {
        discard_ = false;
        Finish(FaultResetOutcome::kFailed, now);
        return;
      }
      t_state_ = now;
      state_ = State::kResume;
      return;  // this cycle's reads may predate the completion
    }
    if (report_.sends > 0 && !report_.completed && now - t_first_ >= complete_timeout_) {
      Finish(state_ == State::kAwaitAccept ? FaultResetOutcome::kNoReply
                                           : FaultResetOutcome::kNoCompletion,
             now);
      return;
    }
    switch (state_) {
      case State::kIdle:
      case State::kHoming:
        return;
      case State::kSend:
        Send(now, link);
        return;
      case State::kRefused:
        if (now - t_state_ >= kRefusedRetry)
          Send(now, link);
        return;
      case State::kAwaitAccept:
        AwaitAccept(now, link);
        return;
      case State::kResume:
        good_cycles_ = telemetry_ok ? good_cycles_ + 1 : 0;
        if (good_cycles_ >= kResumeCycles) {
          discard_ = false;
          t_state_ = now;
          state_ = State::kRejoin;
        } else if (now - t_state_ >= ToDuration(kFaultResetResumeTimeoutS)) {
          Finish(FaultResetOutcome::kNoTelemetry, now);
        }
        return;
      case State::kRejoin:
        command_seen_ = command_seen_ || command_gap.has_value();
        if (telemetry_ok && command_gap.has_value() && *command_gap <= kRejoinToleranceRad) {
          withhold_ = false;
          Finish(FaultResetOutcome::kDone, now);
        } else if (now - t_state_ >= ToDuration(kFaultResetRejoinTimeoutS)) {
          withhold_ = command_seen_;
          Finish(command_seen_ ? FaultResetOutcome::kCommandFar : FaultResetOutcome::kDone, now);
        }
        return;
    }
  }

 private:
  enum class State : uint8_t {
    kIdle,
    kSend,
    kRefused,
    kAwaitAccept,
    kHoming,
    kResume,
    kRejoin,
  };

  [[nodiscard]] static Clock::duration ToDuration(double s) noexcept {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
  }

  [[nodiscard]] static float Ms(Clock::duration d) noexcept {
    return std::chrono::duration<float, std::milli>(d).count();
  }

  template <typename Link>
  void Send(Clock::time_point now, Link& link) noexcept {
    if (!link.SendFaultCommand(command_)) {
      if (++failed_sends_ >= kMaxSendCycles)
        Finish(report_.sends == 0 ? FaultResetOutcome::kNotSent : FaultResetOutcome::kNoReply, now);
      return;
    }
    failed_sends_ = 0;
    if (report_.sends++ == 0) {
      t_first_ = now;
      discard_ = withhold_ = true;
    }
    t_state_ = now;
    state_ = State::kAwaitAccept;
  }

  template <typename Link>
  void AwaitAccept(Clock::time_point now, Link& link) noexcept {
    uint8_t result = 0;
    if (link.TakeFaultCommandReply(command_, FaultReply::kAccept, result)) {
      // Refused = the hand is initializing or already recovering. After an
      // unanswered send that is this reset, its accept lost.
      if (result == 0 || (result == kFaultRefused && unanswered_ > 0)) {
        report_.accepted = true;
        state_ = State::kHoming;
      } else if (result == kFaultRefused) {
        t_state_ = now;
        state_ = State::kRefused;
      } else {
        report_.result = result;
        discard_ = prior_discard_;
        withhold_ = prior_withhold_;
        Finish(FaultResetOutcome::kRejected, now);
      }
      return;
    }
    if (command_ == FaultCommand::kDriverReset || now - t_state_ < kAcceptTimeout)
      return;
    if (++unanswered_ >= kMaxSends) {
      Finish(FaultResetOutcome::kNoReply, now);
      return;
    }
    state_ = State::kSend;
    Send(now, link);
  }

  void Finish(FaultResetOutcome outcome, Clock::time_point now) noexcept {
    report_.outcome = outcome;
    if (report_.sends > 0)
      report_.total_ms = Ms(now - t_first_);
    state_ = State::kIdle;
  }

  State state_{State::kIdle};
  FaultResetReport report_{};
  Clock::duration complete_timeout_{ToDuration(FaultResetConfig{}.complete_timeout_s)};
  FaultCommand command_{FaultResetConfig{}.command};
  int failed_sends_{0};
  int unanswered_{0};
  int good_cycles_{0};
  bool command_seen_{false};
  bool discard_{false};
  bool withhold_{false};
  bool prior_discard_{false};
  bool prior_withhold_{false};
  Clock::time_point t_first_{};  ///< first send
  Clock::time_point t_state_{};  ///< the current state's origin
};

}  // namespace udp_hand_driver

#endif  // UDP_HAND_DRIVER_HAND_FAULT_RESET_HPP_
