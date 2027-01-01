// Unit tests for hand_fault_reset.hpp: the state machine alone, with an
// injected clock (1 ms per cycle) and a scripted link.

#include "udp_hand_driver/hand_fault_reset.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <vector>

namespace udp_hand_driver::test {
namespace {

using Clock = FaultResetMachine::Clock;

constexpr FaultResetConfig kCfg{.complete_timeout_s = 5.0, .command = FaultCommand::kClear};
constexpr FaultResetConfig kDriverResetCfg{.complete_timeout_s = 5.0,
                                           .command = FaultCommand::kDriverReset};
constexpr int kHomingMs = 3000;

// The hand: answers a fault clear 5 ms later and completes kHomingMs after the
// one it took.
struct FakeHand {
  int refuse_sends{0};   // the next N sends fail
  int lost_accepts{0};   // the next N accepts are applied but not answered
  int refusals{0};       // the next N clears are refused (initializing)
  bool deaf{false};      // nothing is applied or answered
  bool completes{true};  // false: no completion
  uint8_t accept_result{0};
  uint8_t completion_result{0};

  std::vector<int> sent_ms;
  int now_ms{0};
  int accept_due{-1};
  uint8_t accept_value{0};
  int homing_until{-1};
  FaultCommand last_command{FaultCommand::kClear};

  bool SendFaultCommand(FaultCommand command) noexcept {
    last_command = command;
    return SendFaultClear();
  }

  bool TakeFaultCommandReply(FaultCommand command, FaultReply which, uint8_t& result) noexcept {
    return command == last_command && TakeFaultReply(which, result);
  }

  bool SendFaultClear() noexcept {
    if (refuse_sends > 0) {
      --refuse_sends;
      return false;
    }
    sent_ms.push_back(now_ms);
    if (deaf)
      return true;
    accept_due = now_ms + 5;
    accept_value = accept_result;
    if (homing_until > now_ms) {
      accept_value = kFaultRefused;
    } else if (refusals > 0) {
      --refusals;
      accept_value = kFaultRefused;
    } else if (accept_result == 0) {
      homing_until = now_ms + kHomingMs;
      if (lost_accepts > 0) {
        --lost_accepts;
        accept_due = -1;
      }
    }
    return true;
  }

  bool TakeFaultReply(FaultReply which, uint8_t& result) noexcept {
    if (which == FaultReply::kAccept) {
      if (accept_due < 0 || now_ms < accept_due)
        return false;
      accept_due = -1;
      result = accept_value;
      return true;
    }
    if (!completes || homing_until < 0 || now_ms < homing_until)
      return false;
    homing_until = -1;
    result = completion_result;
    return true;
  }

  void ClearFaultReplies() noexcept { accept_due = -1; }
};

class FaultResetMachineTest : public ::testing::Test {
 protected:
  void SetUp() override { machine_.Configure(kCfg); }

  // One 1 ms cycle.
  void Cycle() {
    ++hand_.now_ms;
    machine_.Step(t0_ + std::chrono::milliseconds(hand_.now_ms), telemetry_(hand_.now_ms),
                  estop_(hand_.now_ms), gap_(hand_.now_ms), hand_);
  }

  void Run(int max_ms = 10'000) {
    for (int i = 0; i < max_ms && machine_.Active(); ++i)
      Cycle();
    ASSERT_FALSE(machine_.Active());
  }

  [[nodiscard]] FaultResetOutcome outcome() const { return machine_.report().outcome; }

  Clock::time_point t0_{Clock::now()};
  FakeHand hand_;
  FaultResetMachine machine_;
  std::function<bool(int)> telemetry_{[](int) { return true; }};
  std::function<bool(int)> estop_{[](int) { return false; }};
  std::function<std::optional<float>(int)> gap_{[](int) { return 0.01f; }};
};

// Even with perfect-looking telemetry and commands on the pose all along,
// nothing passes either way before the completion.
TEST_F(FaultResetMachineTest, NothingPassesFromTheFirstSendToTheCompletion) {
  machine_.Begin(hand_);
  EXPECT_FALSE(machine_.DiscardReads()) << "nothing sent yet";
  while (machine_.Active() && hand_.now_ms < 1 + kHomingMs) {
    Cycle();
    ASSERT_TRUE(machine_.DiscardReads()) << hand_.now_ms;
    ASSERT_TRUE(machine_.WithholdCommands()) << hand_.now_ms;
  }
  // The completion is in; the reads count from the next cycle on.
  for (int i = 1; i < FaultResetMachine::kResumeCycles; ++i) {
    Cycle();
    ASSERT_TRUE(machine_.DiscardReads()) << "after " << i << " good cycles";
  }
  Cycle();
  EXPECT_FALSE(machine_.DiscardReads());
  EXPECT_TRUE(machine_.WithholdCommands()) << "commands follow the published pose, not precede it";
  Run();
  EXPECT_FALSE(machine_.WithholdCommands());
  const auto& r = machine_.report();
  EXPECT_EQ(r.outcome, FaultResetOutcome::kDone);
  EXPECT_TRUE(r.accepted && r.completed);
  EXPECT_EQ(r.sends, 1);
  EXPECT_NEAR(r.homing_ms, kHomingMs, 1.f);
}

TEST_F(FaultResetMachineTest, SilenceDuringHomingIsNoFailureAndGoodCyclesMustBeConsecutive) {
  // Silent until 50 ms after the completion, then every fourth cycle drops for 100 ms.
  telemetry_ = [](int ms) {
    return ms >= kHomingMs + 150 || (ms >= kHomingMs + 50 && ms % 4 != 0);
  };
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_GE(hand_.now_ms, kHomingMs + 150);
}

TEST_F(FaultResetMachineTest, ACommandFarFromThePoseIsWithheldUntilItComesClose) {
  gap_ = [](int ms) { return ms < kHomingMs + 300 ? 0.8f : 0.05f; };
  machine_.Begin(hand_);
  while (hand_.now_ms < kHomingMs + 299) {
    Cycle();
    ASSERT_TRUE(machine_.WithholdCommands()) << hand_.now_ms;
  }
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
}

TEST_F(FaultResetMachineTest, ACommandThatNeverComesCloseFailsAndStaysWithheld) {
  for (const float gap :
       {0.8f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    gap_ = [gap](int) { return gap; };
    machine_.Begin(hand_);
    Run();
    EXPECT_EQ(outcome(), FaultResetOutcome::kCommandFar) << gap;
    EXPECT_TRUE(machine_.WithholdCommands()) << gap;
    EXPECT_FALSE(machine_.DiscardReads()) << gap;
  }
  // The next one that succeeds lifts it.
  gap_ = [](int) { return 0.0f; };
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_FALSE(machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, NoCommanderAtAllIsDone) {
  gap_ = [](int) { return std::optional<float>{}; };
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_FALSE(machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, ALostAcceptIsRecognizedByTheRefusalOfTheResend) {
  hand_.lost_accepts = 1;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_EQ(machine_.report().sends, 2);
}

TEST_F(FaultResetMachineTest, DriverResetCompletesWithTheNormalSafetyGates) {
  machine_.Configure(kDriverResetCfg);
  machine_.Begin(hand_);
  Cycle();
  EXPECT_EQ(hand_.last_command, FaultCommand::kDriverReset);
  EXPECT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_EQ(machine_.report().sends, 1);
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());
}

// Only the accept is lost: the hand is on it, and its completion says so.
TEST_F(FaultResetMachineTest, DriverResetWithALostAcceptIsSettledByTheCompletion) {
  machine_.Configure(kDriverResetCfg);
  hand_.lost_accepts = 1;
  machine_.Begin(hand_);
  while (hand_.now_ms < kHomingMs) {
    Cycle();
    ASSERT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands()) << hand_.now_ms;
  }
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_EQ(hand_.sent_ms.size(), 1u) << "a second reset into the homing";
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, DriverResetWithoutAnyAnswerIsSentOnceAndStaysShut) {
  machine_.Configure(kDriverResetCfg);
  hand_.deaf = true;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNoReply);
  EXPECT_FALSE(machine_.report().accepted);
  EXPECT_EQ(hand_.sent_ms.size(), 1u);
  EXPECT_NEAR(hand_.now_ms, 5000, 2);
  EXPECT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, ARejectedRetryDoesNotReleaseAnEarlierUnknownReset) {
  machine_.Configure(kDriverResetCfg);
  hand_.deaf = true;
  machine_.Begin(hand_);
  Run();
  ASSERT_EQ(outcome(), FaultResetOutcome::kNoReply);
  ASSERT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());

  hand_.deaf = false;
  hand_.accept_result = 1;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kRejected);
  EXPECT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());

  hand_.accept_result = 0;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, DriverResetRetriesAnExplicitRefusal) {
  machine_.Configure(kDriverResetCfg);
  hand_.refusals = 1;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_EQ(machine_.report().sends, 2);
}

TEST_F(FaultResetMachineTest, ARefusalIsTriedAgainWithoutCountingAsUnanswered) {
  machine_.Configure({.complete_timeout_s = 8.0,
                      .command = FaultCommand::kClear});  // room for the retries and the homing
  hand_.refusals = FaultResetMachine::kMaxSends + 1;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
  EXPECT_EQ(machine_.report().sends, FaultResetMachine::kMaxSends + 2);
}

// The wait is from the first send: the silence the watchdog sees stays bounded.
TEST_F(FaultResetMachineTest, RefusedRetriesSpendTheCompletionWait) {
  hand_.refusals = 1000;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNoCompletion);
  EXPECT_FALSE(machine_.report().accepted);
  EXPECT_NEAR(hand_.now_ms, 5000, 2);
}

// The hand's state is unknown: nothing may pass until a reset succeeds or a new
// run begins.
TEST_F(FaultResetMachineTest, WithoutAnAnswerOrACompletionBothStayShut) {
  hand_.deaf = true;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNoReply);
  EXPECT_EQ(machine_.report().sends, FaultResetMachine::kMaxSends);
  EXPECT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());

  machine_.Reset();
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());

  hand_.deaf = false;
  hand_.completes = false;
  const int start = hand_.now_ms;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNoCompletion);
  EXPECT_TRUE(machine_.report().accepted);
  EXPECT_NEAR(hand_.now_ms - start, 5000, 2);
  EXPECT_TRUE(machine_.DiscardReads() && machine_.WithholdCommands());
}

TEST_F(FaultResetMachineTest, AReportedFailureKeepsTheCommandsOut) {
  hand_.completion_result = 2;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kFailed);
  EXPECT_EQ(machine_.report().result, 2);
  EXPECT_TRUE(machine_.WithholdCommands());
  EXPECT_FALSE(machine_.DiscardReads());
}

TEST_F(FaultResetMachineTest, NoTelemetryAfterTheCompletionFails) {
  telemetry_ = [](int) { return false; };
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNoTelemetry);
  EXPECT_TRUE(machine_.report().completed);
  EXPECT_TRUE(machine_.WithholdCommands());
}

// Nothing happened to the hand, so nothing stays shut.
TEST_F(FaultResetMachineTest, AnUnknownCommandOrAFullQueueLeavesEverythingAsItWas) {
  hand_.accept_result = 1;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kRejected);
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());

  hand_.refuse_sends = 1000;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kNotSent);
  EXPECT_EQ(machine_.report().sends, 0);
  EXPECT_FALSE(machine_.DiscardReads() || machine_.WithholdCommands());

  hand_.refuse_sends = FaultResetMachine::kMaxSendCycles - 1;
  hand_.accept_result = 0;
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kDone);
}

TEST_F(FaultResetMachineTest, AnEstopEndsItAndNothingMoreIsSent) {
  hand_.deaf = true;
  estop_ = [](int ms) { return ms >= 50; };
  machine_.Begin(hand_);
  Run();
  EXPECT_EQ(outcome(), FaultResetOutcome::kEstop);
  EXPECT_EQ(hand_.sent_ms.size(), 1u);
  EXPECT_TRUE(machine_.WithholdCommands());
}

TEST(FaultResetConfigTest, LimitsAndDerivedTimes) {
  EXPECT_TRUE(IsValidFaultResetConfig({}));
  EXPECT_TRUE(IsValidFaultResetConfig({.complete_timeout_s = 1.0}));
  EXPECT_TRUE(IsValidFaultResetConfig({.complete_timeout_s = kFaultResetMaxCompleteTimeoutS}));
  for (const double bad :
       {0.0, 0.99, -1.0, kFaultResetMaxCompleteTimeoutS + 0.1,
        std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    EXPECT_FALSE(IsValidFaultResetConfig({.complete_timeout_s = bad})) << bad;
  // Every unanswered send times out inside the shortest completion wait.
  EXPECT_LT(FaultResetMachine::kAcceptTimeout * FaultResetMachine::kMaxSends,
            std::chrono::seconds(1));
  EXPECT_LT(FaultResetMaxSilenceS(kCfg), FaultResetWorstCaseS(kCfg));
}

}  // namespace
}  // namespace udp_hand_driver::test
