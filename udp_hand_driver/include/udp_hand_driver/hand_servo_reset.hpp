#ifndef UDP_HAND_DRIVER_HAND_SERVO_RESET_HPP_
#define UDP_HAND_DRIVER_HAND_SERVO_RESET_HPP_

// Servo reset: all motor drivers off → wait → all on, one step per comm cycle.
//
//   IDLE → SEND_OFF → AWAIT_OFF → WAIT → SEND_ON → AWAIT_ON → RESUME → IDLE
//                                           └── no reply: re-sent, on_retries times
//
// The reset succeeds when the hand answered ON with result 0 and its telemetry
// is back (kResumeCycles good cycles in a row). What it does when a step goes
// wrong follows one rule — never leave the servos off if they can be put back:
//   - OFF could not be sent: nothing happened, the servos are still on.
//   - OFF got no reply, or a reply that is not 0: ON is sent all the same. A
//     lost reply alone is not a failure (off_replied false in the report); a
//     refused OFF is.
//   - ON got no reply: re-sent up to on_retries times. A refused ON is not.
//   - E-Stop: nothing more is sent. The hand stays off.
//
// Pure: the clock, the cycle's result and the link are arguments (the link is
// anything with HandComm's three servo calls), so every branch is testable
// without a socket.
//
// RT contract: Step() runs on the SCHED_FIFO CommLoop thread — noexcept,
// allocation-free, never waits.

#include "udp_hand_driver/hand_comm.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace udp_hand_driver {

struct ServoResetConfig {
  double off_wait_s{0.1};        ///< servos stay off this long after the OFF reply
  int on_retries{2};             ///< extra ON sends when ON gets no reply
  double resp_timeout_s{0.1};    ///< wait for the reply of one OFF / ON
  double resume_timeout_s{0.3};  ///< wait for the telemetry after the ON reply
};

/// Longest a servo reset may take [s]. The hand can be silent for all of it,
/// and a silence of 1.0 s is a device timeout to the controller manager.
inline constexpr double kServoResetBudgetS = 0.9;

/// Longest the timed steps of a reset can take with `cfg`.
[[nodiscard]] constexpr double ServoResetWorstCaseS(const ServoResetConfig& cfg) noexcept {
  return cfg.resp_timeout_s + cfg.off_wait_s +
         (static_cast<double>(cfg.on_retries) + 1.0) * cfg.resp_timeout_s + cfg.resume_timeout_s;
}

/// Every time finite and in range (reply and resume timeouts > 0, the wait and
/// the retries ≥ 0) and the worst case inside kServoResetBudgetS.
[[nodiscard]] inline bool IsValidServoResetConfig(const ServoResetConfig& cfg) noexcept {
  constexpr double kSumSlack = 1e-9;  // the exact budget is accepted
  return std::isfinite(cfg.off_wait_s) && cfg.off_wait_s >= 0.0 && cfg.on_retries >= 0 &&
         std::isfinite(cfg.resp_timeout_s) && cfg.resp_timeout_s > 0.0 &&
         std::isfinite(cfg.resume_timeout_s) && cfg.resume_timeout_s > 0.0 &&
         ServoResetWorstCaseS(cfg) <= kServoResetBudgetS + kSumSlack;
}

enum class ServoResetOutcome : uint8_t {
  kDone,
  kOffNotSent,   ///< the link refused every OFF send — the servos are still on
  kOffRejected,  ///< OFF answered with a result other than 0; ON went through
  kOnNotSent,    ///< the link refused every ON send
  kOnNoReply,    ///< no reply to any ON
  kOnRejected,   ///< ON answered with a result other than 0
  kNoTelemetry,  ///< ON went through, the telemetry did not come back
  kEstop,        ///< an E-Stop ended it
};

/// Stable short name for logs and the service reply.
[[nodiscard]] constexpr const char* ServoResetOutcomeName(ServoResetOutcome o) noexcept {
  switch (o) {
    case ServoResetOutcome::kDone:
      return "done";
    case ServoResetOutcome::kOffNotSent:
      return "off_not_sent";
    case ServoResetOutcome::kOffRejected:
      return "off_rejected";
    case ServoResetOutcome::kOnNotSent:
      return "on_not_sent";
    case ServoResetOutcome::kOnNoReply:
      return "on_no_reply";
    case ServoResetOutcome::kOnRejected:
      return "on_rejected";
    case ServoResetOutcome::kNoTelemetry:
      return "no_telemetry";
    case ServoResetOutcome::kEstop:
      return "estop";
  }
  return "unknown";
}

/// What one reset did. Trivially copyable (SeqLock payload). Times in ms.
struct ServoResetReport {
  ServoResetOutcome outcome{ServoResetOutcome::kDone};
  bool off_replied{false};
  uint8_t off_result{0};  ///< meaningful with off_replied
  bool on_replied{false};
  uint8_t on_result{0};     ///< meaningful with on_replied
  int on_sends{0};          ///< ON frames sent (1 = no retry)
  float off_reply_ms{0.f};  ///< OFF sent → its reply
  float on_reply_ms{0.f};   ///< last ON sent → its reply
  float max_gap_ms{0.f};    ///< longest time without telemetry
  float total_ms{0.f};      ///< OFF sent → end
};

static_assert(std::is_trivially_copyable_v<ServoResetReport>,
              "SeqLock payload must be trivially copyable");

class ServoResetMachine {
 public:
  using Clock = std::chrono::steady_clock;

  /// Good cycles in a row that count as "the telemetry is back".
  static constexpr int kResumeCycles = 10;
  /// Cycles a send the link refused (a full tx queue) is tried again.
  static constexpr int kMaxSendCycles = 5;

  /// Not while Active().
  void Configure(const ServoResetConfig& cfg) noexcept {
    on_retries_ = cfg.on_retries;
    off_wait_ = ToDuration(cfg.off_wait_s);
    resp_timeout_ = ToDuration(cfg.resp_timeout_s);
    resume_timeout_ = ToDuration(cfg.resume_timeout_s);
  }

  /// Back to idle with nothing outstanding (a new run).
  void Reset() noexcept {
    state_ = State::kIdle;
    report_ = {};
    on_owed_ = false;
  }

  /// Begin a reset; its first Step() sends OFF. Ignored while Active().
  template <typename Link>
  void Begin(Link& link) noexcept {
    if (Active())
      return;
    link.ClearServoReplies();  // a reply to an earlier reset is not this one's
    report_ = {};
    failed_sends_ = 0;
    good_cycles_ = 0;
    off_sent_ = false;
    state_ = State::kSendOff;
  }

  [[nodiscard]] bool Active() const noexcept { return state_ != State::kIdle; }

  /// The last reset, once it is no longer Active().
  [[nodiscard]] const ServoResetReport& report() const noexcept { return report_; }

  /// OFF went out and no ON has been confirmed since: the servos may be off.
  /// Outlives a failed reset; the owner's stop path sends the ON.
  [[nodiscard]] bool OnOwed() const noexcept { return on_owed_; }

  /// When the last OFF was sent (valid while OnOwed()).
  [[nodiscard]] Clock::time_point off_sent_at() const noexcept { return t_off_; }

  /// The owner sent ON outside a reset.
  void ClearOnOwed() noexcept { on_owed_ = false; }

  /// One comm cycle. `telemetry_ok`: this cycle's reads all arrived.
  /// `estop`: read by the caller right before the call.
  template <typename Link>
  void Step(Clock::time_point now, bool telemetry_ok, bool estop, Link& link) noexcept {
    if (!Active())
      return;
    if (estop) {
      Finish(ServoResetOutcome::kEstop, now);
      return;
    }
    if (off_sent_ && telemetry_ok) {
      NoteGap(now);
      t_last_good_ = now;
    }
    switch (state_) {
      case State::kIdle:
        return;
      case State::kSendOff:
        SendOff(now, link);
        return;
      case State::kAwaitOff:
        TakeOffReply(now, link);
        if (report_.off_replied || now - t_sent_ >= resp_timeout_) {
          t_wait_ = now;
          state_ = State::kWait;
        }
        return;
      case State::kWait:
        TakeOffReply(now, link);  // late, but it still says what OFF did
        if (now - t_wait_ < off_wait_)
          return;
        state_ = State::kSendOn;
        SendOn(now, link);
        return;
      case State::kSendOn:
        SendOn(now, link);
        return;
      case State::kAwaitOn:
        AwaitOn(now, link);
        return;
      case State::kResume:
        good_cycles_ = telemetry_ok ? good_cycles_ + 1 : 0;
        if (good_cycles_ >= kResumeCycles) {
          Finish(report_.off_replied && report_.off_result != 0 ? ServoResetOutcome::kOffRejected
                                                                : ServoResetOutcome::kDone,
                 now);
        } else if (now - t_resume_ >= resume_timeout_) {
          Finish(ServoResetOutcome::kNoTelemetry, now);
        }
        return;
    }
  }

 private:
  enum class State : uint8_t {
    kIdle,
    kSendOff,
    kAwaitOff,
    kWait,
    kSendOn,
    kAwaitOn,
    kResume,
  };

  [[nodiscard]] static Clock::duration ToDuration(double s) noexcept {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
  }

  [[nodiscard]] static float Ms(Clock::duration d) noexcept {
    return std::chrono::duration<float, std::milli>(d).count();
  }

  template <typename Link>
  void SendOff(Clock::time_point now, Link& link) noexcept {
    if (!link.SendServoCommand(ServoCommand::kOff)) {
      if (++failed_sends_ >= kMaxSendCycles)
        Finish(ServoResetOutcome::kOffNotSent, now);
      return;
    }
    failed_sends_ = 0;
    on_owed_ = off_sent_ = true;
    t_off_ = t_sent_ = t_last_good_ = now;
    state_ = State::kAwaitOff;
  }

  template <typename Link>
  void TakeOffReply(Clock::time_point now, Link& link) noexcept {
    uint8_t result = 0;
    if (report_.off_replied || !link.TakeServoReply(ServoCommand::kOff, result))
      return;
    report_.off_replied = true;
    report_.off_result = result;
    report_.off_reply_ms = Ms(now - t_off_);
  }

  template <typename Link>
  void SendOn(Clock::time_point now, Link& link) noexcept {
    if (!link.SendServoCommand(ServoCommand::kOn)) {
      if (++failed_sends_ >= kMaxSendCycles)
        Finish(ServoResetOutcome::kOnNotSent, now);
      return;
    }
    failed_sends_ = 0;
    ++report_.on_sends;
    t_sent_ = now;
    state_ = State::kAwaitOn;
  }

  template <typename Link>
  void AwaitOn(Clock::time_point now, Link& link) noexcept {
    uint8_t result = 0;
    if (link.TakeServoReply(ServoCommand::kOn, result)) {
      report_.on_replied = true;
      report_.on_result = result;
      report_.on_reply_ms = Ms(now - t_sent_);
      if (result != 0) {
        Finish(ServoResetOutcome::kOnRejected, now);
        return;
      }
      on_owed_ = false;
      t_resume_ = now;
      state_ = State::kResume;
      return;
    }
    if (now - t_sent_ < resp_timeout_)
      return;
    if (report_.on_sends > on_retries_) {
      Finish(ServoResetOutcome::kOnNoReply, now);
      return;
    }
    state_ = State::kSendOn;
    SendOn(now, link);
  }

  void NoteGap(Clock::time_point now) noexcept {
    report_.max_gap_ms = std::max(report_.max_gap_ms, Ms(now - t_last_good_));
  }

  void Finish(ServoResetOutcome outcome, Clock::time_point now) noexcept {
    report_.outcome = outcome;
    if (off_sent_) {
      NoteGap(now);
      report_.total_ms = Ms(now - t_off_);
    }
    state_ = State::kIdle;
  }

  State state_{State::kIdle};
  ServoResetReport report_{};
  int on_retries_{0};
  Clock::duration off_wait_{};
  Clock::duration resp_timeout_{};
  Clock::duration resume_timeout_{};
  int failed_sends_{0};
  int good_cycles_{0};
  bool on_owed_{false};
  bool off_sent_{false};  ///< this reset's OFF went out (the origin of its times)
  Clock::time_point t_off_{};
  Clock::time_point t_sent_{};
  Clock::time_point t_wait_{};
  Clock::time_point t_resume_{};
  Clock::time_point t_last_good_{};
};

}  // namespace udp_hand_driver

#endif  // UDP_HAND_DRIVER_HAND_SERVO_RESET_HPP_
