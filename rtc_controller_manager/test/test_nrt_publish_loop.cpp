// Tier 1 — start / stop of the controller-owned non-RT publish lane
// (StartNrtPublishLoop / StopNrtPublishLoop) on an unconfigured node.
//
// The running flag used to be raised inside the new thread. A Stop() that ran
// before the thread's first instruction stored false, the thread then stored
// true over it, and the join waited until rclcpp::ok() turned false. The flag
// now goes up before the thread is created and comes back down if creation
// throws. On an unconfigured node the loop has no eventfd and only polls, so
// it needs nothing else from configure.

#include "rclcpp_suite_fixture.hpp"
#include "rt_cm_test_access.hpp"
#include "rtc_base/testing/rlimit_nproc_guard.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <system_error>

namespace rtc {
namespace {

using namespace std::chrono_literals;

const ThreadConfig kTestNrtPublishCfg{.cpu_core = -1,
                                      .sched_policy = SCHED_OTHER,
                                      .sched_priority = 0,
                                      .nice_value = 0,
                                      .name = "nrt_pub_test"};

class NrtPublishLoopTest : public RclcppSuiteTest {
 protected:
  void SetUp() override { node_ = std::make_shared<RtControllerNode>("test_nrt_publish_loop"); }

  void TearDown() override { node_.reset(); }

  // Runs StopNrtPublishLoop() off the test thread and waits a bounded time.
  // A join that hangs is released by rclcpp::shutdown() (the loop's other exit)
  // so the binary still finishes, and the hang is reported as false.
  bool StopsWithin(std::chrono::milliseconds budget) {
    auto stopped = std::async(std::launch::async, [this] { node_->StopNrtPublishLoop(); });
    if (stopped.wait_for(budget) == std::future_status::ready) {
      return true;
    }
    rclcpp::shutdown();
    stopped.wait();
    return false;
  }

  std::shared_ptr<RtControllerNode> node_;
};

// Stop right after Start, repeatedly: each Stop must join at once. With the
// flag raised inside the thread, the first Stop that beat the new thread's
// store hung until rclcpp shutdown.
TEST_F(NrtPublishLoopTest, StopRightAfterStartJoinsPromptly) {
  constexpr int kRounds = 20;
  for (int i = 0; i < kRounds; ++i) {
    node_->StartNrtPublishLoop(kTestNrtPublishCfg);
    ASSERT_TRUE(StopsWithin(2s)) << "round " << i;
    EXPECT_FALSE(ControllerLifecycleTestAccess::IsNrtPublishRunning(*node_));
  }
}

// pthread_create is refused (RLIMIT_NPROC lowered). The error reaches the
// caller with the flag down, and a later Start runs and stops normally.
TEST_F(NrtPublishLoopTest, SpawnFailureLeavesTheLaneStopped) {
  if (!testing::NprocLimitBites()) {
    RecordProperty("thread_create_failure_path",
                   "NOT_EVALUATED (privileged: RLIMIT_NPROC does not bind)");
    GTEST_SKIP() << "RLIMIT_NPROC does not refuse thread creation in this process";
  }
  bool threw = false;
  {
    testing::ScopedNprocLimit limit;
    ASSERT_TRUE(limit.Lowered());
    try {
      node_->StartNrtPublishLoop(kTestNrtPublishCfg);
    } catch (const std::system_error&) {
      threw = true;
    }
  }
  ASSERT_TRUE(threw);
  EXPECT_FALSE(ControllerLifecycleTestAccess::IsNrtPublishRunning(*node_));

  node_->StartNrtPublishLoop(kTestNrtPublishCfg);
  EXPECT_TRUE(ControllerLifecycleTestAccess::IsNrtPublishRunning(*node_));
  EXPECT_TRUE(StopsWithin(2s));
}

}  // namespace
}  // namespace rtc
