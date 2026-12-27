// Unit tests for hand_servo_reset.hpp: the state machine alone, with an
// injected clock (1 ms per cycle) and a scripted link.

#include "udp_hand_driver/hand_servo_reset.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <vector>

namespace udp_hand_driver::test {
namespace {

using namespace std::chrono_literals;
using Clock = ServoResetMachine::Clock;

constexpr ServoResetConfig kCfg{
    .off_wait_s = 0.1, .on_retries = 2, .resp_timeout_s = 0.05, .resume_timeout_s = 0.2};

// HandComm's three servo calls. `*_reply_ms`: a reply comes that long after
// the send, negative = never.
struct FakeLink {
  int off_reply_ms{5};
  int on_reply_ms{5};
  uint8_t off_result{0};
  uint8_t on_result{0};
  int refuse_sends{0};  // the next N sends fail
  int lost_on_replies{0};

  struct Sent {
    ServoCommand cmd;
    int at_ms;
  };

  std::vector<Sent> sent;
  int now_ms{0};
  int off_due{-1};
  int on_due{-1};

  bool SendServoCommand(ServoCommand cmd) noexcept {
    if (refuse_sends > 0) {
      --refuse_sends;
      return false;
    }
    sent.push_back({cmd, now_ms});
    if (cmd == ServoCommand::kOff) {
      off_due = off_reply_ms < 0 ? -1 : now_ms + off_reply_ms;
    } else if (lost_on_replies > 0) {
      --lost_on_replies;
    } else {
      on_due = on_reply_ms < 0 ? -1 : now_ms + on_reply_ms;
    }
    return true;
  }

  bool TakeServoReply(ServoCommand cmd, uint8_t& result) noexcept {
    int& due = cmd == ServoCommand::kOff ? off_due : on_due;
    if (due < 0 || now_ms < due)
      return false;
    due = -1;
    result = cmd == ServoCommand::kOff ? off_result : on_result;
    return true;
  }

  void ClearServoReplies() noexcept { off_due = on_due = -1; }

  [[nodiscard]] int Count(ServoCommand cmd) const {
    int n = 0;
    for (const auto& s : sent)
      n += s.cmd == cmd ? 1 : 0;
    return n;
  }
};

class ServoResetMachineTest : public ::testing::Test {
 protected:
  void SetUp() override { machine_.Configure(kCfg); }

  // Steps 1 ms cycles until the reset ends (or `max_ms`).
  // telemetry(ms) / estop(ms) are asked every cycle.
  template <typename Telemetry, typename Estop>
  void Run(Telemetry&& telemetry, Estop&& estop, int max_ms = 2000) {
    for (int i = 0; i < max_ms && machine_.Active(); ++i) {
      ++link_.now_ms;
      machine_.Step(t0_ + std::chrono::milliseconds(link_.now_ms), telemetry(link_.now_ms),
                    estop(link_.now_ms), link_);
    }
    ASSERT_FALSE(machine_.Active());
  }

  void Run() {
    Run([](int) { return true; }, [](int) { return false; });
  }

  Clock::time_point t0_{Clock::now()};
  FakeLink link_;
  ServoResetMachine machine_;
};

TEST_F(ServoResetMachineTest, OffWaitOnThenTelemetryIsDone) {
  machine_.Begin(link_);
  Run();
  const auto& r = machine_.report();
  EXPECT_EQ(r.outcome, ServoResetOutcome::kDone);
  ASSERT_EQ(link_.sent.size(), 2u);
  EXPECT_EQ(link_.sent[0].cmd, ServoCommand::kOff);
  EXPECT_EQ(link_.sent[1].cmd, ServoCommand::kOn);
  // The wait starts at the OFF reply (5 ms), not at the send.
  EXPECT_EQ(link_.sent[1].at_ms - link_.sent[0].at_ms, 105);
  EXPECT_TRUE(r.off_replied);
  EXPECT_TRUE(r.on_replied);
  EXPECT_EQ(r.on_sends, 1);
  EXPECT_NEAR(r.off_reply_ms, 5.f, 0.1f);
  EXPECT_NEAR(r.on_reply_ms, 5.f, 0.1f);
  EXPECT_FALSE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, SilentHandReportsTheGapAndMustComeBackForConsecutiveCycles) {
  machine_.Begin(link_);
  // Silent until 200 ms, then every fourth cycle drops until 250 ms.
  Run([](int ms) { return ms <= 1 || ms >= 250 || (ms >= 200 && ms % 4 != 0); },
      [](int) { return false; });
  const auto& r = machine_.report();
  EXPECT_EQ(r.outcome, ServoResetOutcome::kDone);
  EXPECT_NEAR(r.max_gap_ms, 200.f, 2.f);
  EXPECT_GE(link_.now_ms, 249 + ServoResetMachine::kResumeCycles - 3);
}

TEST_F(ServoResetMachineTest, LostOffReplyStillSendsOnAndSaysSo) {
  link_.off_reply_ms = -1;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kDone);
  EXPECT_FALSE(machine_.report().off_replied);
  EXPECT_EQ(link_.Count(ServoCommand::kOn), 1);
}

TEST_F(ServoResetMachineTest, LateOffReplyIsRecordedAndNeverTakenForAnOnReply) {
  link_.off_reply_ms = 90;  // after its 50 ms timeout, inside the wait
  link_.on_reply_ms = -1;
  machine_.Begin(link_);
  Run();
  EXPECT_TRUE(machine_.report().off_replied);
  EXPECT_FALSE(machine_.report().on_replied);
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOnNoReply);
}

TEST_F(ServoResetMachineTest, RefusedOffStillPutsTheServosBackOnAndFails) {
  link_.off_result = 2;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOffRejected);
  EXPECT_EQ(machine_.report().off_result, 2);
  EXPECT_EQ(link_.Count(ServoCommand::kOn), 1);
  EXPECT_FALSE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, LostOnReplyIsRetried) {
  link_.lost_on_replies = 2;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kDone);
  EXPECT_EQ(machine_.report().on_sends, 3);
}

TEST_F(ServoResetMachineTest, OnRetriesExhaustedFailsAndLeavesOnOwed) {
  link_.on_reply_ms = -1;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOnNoReply);
  EXPECT_EQ(link_.Count(ServoCommand::kOn), 1 + kCfg.on_retries);
  EXPECT_TRUE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, RefusedOnIsNotRetried) {
  link_.on_result = 1;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOnRejected);
  EXPECT_EQ(link_.Count(ServoCommand::kOn), 1);
  EXPECT_TRUE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, NoTelemetryAfterOnFailsWithTheServosOn) {
  machine_.Begin(link_);
  Run([](int) { return false; }, [](int) { return false; });
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kNoTelemetry);
  EXPECT_FALSE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, ARefusedSendIsTriedAgainWithoutCostingAnAttempt) {
  link_.refuse_sends = ServoResetMachine::kMaxSendCycles - 1;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kDone);
  EXPECT_EQ(machine_.report().on_sends, 1);
}

TEST_F(ServoResetMachineTest, OffThatNeverLeftOwesNoOn) {
  link_.refuse_sends = 1000;
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOffNotSent);
  EXPECT_TRUE(link_.sent.empty());
  EXPECT_FALSE(machine_.OnOwed());
}

TEST_F(ServoResetMachineTest, EstopAtAnyMomentBeforeOnSendsNoOn) {
  // 1: before OFF · 3: OFF unanswered · 50: the wait · 106: the ON cycle.
  for (const int at_ms : {1, 3, 50, 106}) {
    link_ = {};
    machine_.Reset();
    machine_.Begin(link_);
    Run([](int) { return true; }, [at_ms](int ms) { return ms >= at_ms; });
    EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kEstop) << at_ms;
    EXPECT_EQ(link_.Count(ServoCommand::kOn), 0) << at_ms;
    EXPECT_EQ(machine_.OnOwed(), at_ms > 1) << at_ms;
  }
}

TEST_F(ServoResetMachineTest, EstopWhileWaitingForTheOnReplySendsNoRetry) {
  link_.on_reply_ms = -1;
  machine_.Begin(link_);
  Run([](int) { return true; }, [](int ms) { return ms >= 120; });
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kEstop);
  EXPECT_EQ(link_.Count(ServoCommand::kOn), 1);
}

TEST_F(ServoResetMachineTest, BeginDropsAnEarlierReplyAndResetDropsTheOwedOn) {
  link_.on_reply_ms = -1;
  machine_.Begin(link_);
  Run();
  ASSERT_TRUE(machine_.OnOwed());
  link_.on_due = 0;  // the ON reply of the failed reset turns up now
  machine_.Begin(link_);
  Run();
  EXPECT_EQ(machine_.report().outcome, ServoResetOutcome::kOnNoReply);
  machine_.Reset();
  EXPECT_FALSE(machine_.OnOwed());
}

TEST(ServoResetConfigTest, BudgetAndRanges) {
  EXPECT_TRUE(IsValidServoResetConfig(ServoResetConfig{}));
  const auto with = [](double wait, int retries, double resp, double resume) {
    return IsValidServoResetConfig({.off_wait_s = wait,
                                    .on_retries = retries,
                                    .resp_timeout_s = resp,
                                    .resume_timeout_s = resume});
  };
  EXPECT_TRUE(with(0.2, 2, 0.1, 0.3));    // exactly the budget
  EXPECT_FALSE(with(0.21, 2, 0.1, 0.3));  // over it
  EXPECT_FALSE(with(0.1, 9, 0.1, 0.3));
  EXPECT_TRUE(with(0.0, 0, 0.1, 0.3));
  EXPECT_FALSE(with(-0.1, 2, 0.1, 0.3));
  EXPECT_FALSE(with(0.1, -1, 0.1, 0.3));
  EXPECT_FALSE(with(0.1, 2, 0.0, 0.3));
  EXPECT_FALSE(with(0.1, 2, 0.1, 0.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(with(nan, 2, 0.1, 0.3));
  EXPECT_FALSE(with(0.1, 2, nan, 0.3));
  EXPECT_FALSE(with(0.1, 2, 0.1, inf));
}

}  // namespace
}  // namespace udp_hand_driver::test
