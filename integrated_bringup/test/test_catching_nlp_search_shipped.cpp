// NLP catch search on the SHIPPED catch sub-models (`ur5e_catch`, `iiwa7_catch`, shipped catch
// frame and joint ratings, real clock; #740). rtc_controllers' suite pins WHAT the search decides
// on a synthetic 6R; this runs it on the shipped arms.
//
// The capture-set parameters are synthetic. ASSERTED only: the search configures, the wakes ran
// solves of the named kind, a wake returns.
#include "rtc_controllers/catching/nlp_catch_search.hpp"
#include "rtc_controllers/testing/grid_catch_search_fixture.hpp"
#include "rtc_controllers/testing/mpc_docking_fixture.hpp"
#include "rtc_urdf_bridge/rt_model_handle.hpp"
#include "shipped_catch_arm_fixture.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace dk = rtc::testing::mpc_docking;
using integrated_bringup::testfx::ShippedArm;
using integrated_bringup::testfx::ShippedArms;
using rtc::catching::CatchPoseIkOptions;
using rtc::catching::CovarianceSnapshot;
using rtc::catching::NlpCatchSearch;
using rtc::catching::NlpCatchSearchConstants;
using rtc::catching::NlpCatchSearchModel;
using rtc::catching::NlpCatchSearchParams;
using rtc::catching::NowReal;
using rtc::catching::PlannerRtState;
using rtc::catching::PlanSnapshot;
using rtc::catching::ReportedSegments;
using rtc::catching::SearchStats;
using rtc::catching::TrajectorySnapshot;
using Candidate = NlpCatchSearch::CandidateRecord;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kNow = 10'000 * kMs;
constexpr double kBudgetS = 2.0;
// The ball is on the home pose's entrance plane this long after a wake's t_0:
// mid-window, so candidates on both sides of it are solved.
constexpr double kStarAfterT0S = 0.55;

std::int64_t SteadyNs() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

struct Rig {
  ShippedArm arm;
  std::unique_ptr<rtc_urdf_bridge::RtModelHandle> handle;
  NlpCatchSearchModel model{};
  NlpCatchSearchConstants constants{};
  NlpCatchSearchParams params{};
  CatchPoseIkOptions ik{};
  std::unique_ptr<NlpCatchSearch> search = std::make_unique<NlpCatchSearch>();
  std::array<double, 8> home_device{};

  explicit Rig(ShippedArm shipped) : arm(std::move(shipped)) {
    const int nv = static_cast<int>(arm.rig.model.nv);
    handle = std::make_unique<rtc_urdf_bridge::RtModelHandle>(arm.rig.arm.model);
    model.arm = arm.rig.arm.model;
    model.handle = handle.get();
    model.catch_frame = arm.rig.arm.frame;
    model.nv = nv;
    for (int m = 0; m < nv; ++m) {
      const auto u = static_cast<std::size_t>(m);
      model.device_of_model[u] = arm.device_of_model[u];
      home_device[static_cast<std::size_t>(arm.device_of_model[u])] = arm.rig.arm.q_nominal[m];
    }
    constants.t_arm_s = 0.0;
    constants.control_dt = 0.002;

    // One candidate per vision period. The segment grid these timings were recorded on
    // (shipped until #745): 0.1 s pre-catch intervals, a 7 × 0.05 s stop in blocks 1, 1, 2, 3,
    // and pre-catch intervals up to the grid search's shipped horizon (0.95 s).
    params.cand_dt = 1.0 / 30.0;
    params.dt_pre = 0.1;
    params.n_pre_min = 2;
    params.n_pre_max = 10;
    params.t_lead_min = 0.2;
    params.t_max = 0.95;
    params.cand_capacity = 32;
    params.n_stop = 7;
    params.dt_stop = 0.05;
    params.n_stop_blocks = 4;
    params.stop_block_sizes = {1, 1, 2, 3};
    params.wait_pose_n = nv;
    std::copy(home_device.begin(), home_device.begin() + nv, params.wait_pose.begin());
    // A budget that cuts nothing (nine shares of 0.2 s), so the timings are of the work.
    // t_0 = now + budget is then 2 s ahead, which the prediction reaches.
    params.budget_s = kBudgetS;
    params.solve_budget_s = 0.2;
    params.start_lead_s = 0.004;
    params.max_solves = 8;
    params.core = arm.rig.params;
    params.limits = arm.rig.limits;
    ik.max_iter = 60;
    ik.manipulability_min = 0.0;
  }

  [[nodiscard]] bool Configure(std::string* error) {
    search = std::make_unique<NlpCatchSearch>();
    return search->Configure(model, constants, params, ik, &SteadyNs, error);
  }

  [[nodiscard]] PlannerRtState RestingRt(std::int64_t now) const {
    PlannerRtState rt = rtc::testing::TrackingRtState(
        3, std::span<const double>(home_device.data(), static_cast<std::size_t>(model.nv)));
    rt.rt_iteration = 500;
    rt.rt_state_ns = now - kMs;
    return rt;
  }
};

struct Throw {
  TrajectorySnapshot traj;
  CovarianceSnapshot cov;
};

// A ball down the home pose's capture axis at 0.8 m/s, on its entrance plane
// `t_star_s` after kNow. 20 samples 200 ms apart: 3.8 s of prediction.
Throw AxisThrow(const Rig& rig, double t_star_s) {
  const int nv = rig.model.nv;
  const dk::HandState h =
      dk::HandAt(rig.arm.rig, rig.arm.rig.arm.q_nominal, Eigen::VectorXd::Zero(nv));
  const Eigen::Vector3d v_b = -0.8 * h.R.col(2);
  const Eigen::Vector3d p_e = h.p + h.R * Eigen::Vector3d(0.0, 0.0, rig.params.core.s_ent);
  Throw t;
  t.traj = rtc::testing::LineTrajectory(p_e - v_b * t_star_s, v_b, kNow, 200 * kMs, 20, 0, 1, 7, 3,
                                        kNow - 5 * kMs);
  t.cov = rtc::testing::IsotropicCovariance(t.traj, 0.002);
  return t;
}

const ReportedSegments& NoSegments() {
  static const ReportedSegments none{};
  return none;
}

TEST(NlpSearchShipped, RecordsConfigureAndSolveTimesByNodeCount) {
  for (ShippedArm& shipped : ShippedArms()) {
    ASSERT_TRUE(shipped.rig.arm.model);
    const std::string tag = shipped.rig.arm.name;
    SCOPED_TRACE(tag);
    Rig rig(std::move(shipped));
    std::string err;
    ASSERT_TRUE(rig.Configure(&err)) << err;

    // ── Cold and warm solves, by the number of pre-catch intervals ─────────
    // Wake 1 of a trial has no memory: every solve is cold. The wakes after it
    // start each candidate from its own previous solution.
    std::map<int, std::vector<std::int64_t>> cold;
    std::map<int, std::vector<std::int64_t>> warm;
    constexpr int kTrials = 6;
    constexpr int kWakes = 6;
    // Three throws (on the axis early, middle and late in the window) so the solves the rank
    // picks fall on short, medium and long grids.
    const std::array<Throw, 3> balls{AxisThrow(rig, kBudgetS + 0.30),
                                     AxisThrow(rig, kBudgetS + kStarAfterT0S),
                                     AxisThrow(rig, kBudgetS + 0.85)};
    for (int trial = 0; trial < kTrials; ++trial) {
      const Throw& ball = balls[static_cast<std::size_t>(trial) % balls.size()];
      rig.search->ResetTrial();
      for (int wake = 0; wake < kWakes; ++wake) {
        // Shift the grid phase per trial so every core is used.
        const std::int64_t now = kNow + (trial * 7 + wake * 33) * kMs;
        SearchStats stats;
        const PlanSnapshot plan = rig.search->Plan(ball.traj, ball.cov, true, rig.RestingRt(now),
                                                   NoSegments(), NowReal{now}, 0, stats);
        static_cast<void>(plan);
        for (const Candidate& c : rig.search->Candidates()) {
          if (c.rank < 0 || c.solve_ns == 0) {
            continue;
          }
          if (c.start == NlpCatchSearch::Start::kIkTarget) {
            cold[c.n_pre].push_back(c.solve_ns);
          } else if (c.start == NlpCatchSearch::Start::kSameCandidate) {
            warm[c.n_pre].push_back(c.solve_ns);
          }
        }
        if (wake == 0) {
          // The first wake solved, and from nothing.
          EXPECT_GT(stats.nlp.n_solved, 0) << tag;
        }
      }
    }
    EXPECT_FALSE(cold.empty()) << tag << ": no cold solve was timed";
    EXPECT_FALSE(warm.empty()) << tag << ": no warm solve was timed";
  }
}

TEST(NlpSearchShipped, RecordsAWholeWakeByTheNumberOfSolves) {
  for (ShippedArm& shipped : ShippedArms()) {
    ASSERT_TRUE(shipped.rig.arm.model);
    const std::string tag = shipped.rig.arm.name;
    SCOPED_TRACE(tag);
    Rig rig(std::move(shipped));
    const Throw ball = AxisThrow(rig, kBudgetS + kStarAfterT0S);
    for (const int solves : {1, 2, 4, 8}) {
      rig.params.max_solves = solves;
      std::string err;
      ASSERT_TRUE(rig.Configure(&err)) << err;
      int solved_min = solves;
      constexpr int kTrials = 5;
      for (int trial = 0; trial < kTrials; ++trial) {
        rig.search->ResetTrial();
        for (int wake = 0; wake < 4; ++wake) {
          const std::int64_t now = kNow + (trial * 7 + wake * 33) * kMs;
          SearchStats stats;
          const PlanSnapshot plan = rig.search->Plan(ball.traj, ball.cov, true, rig.RestingRt(now),
                                                     NoSegments(), NowReal{now}, 0, stats);
          static_cast<void>(plan);
          solved_min = std::min<int>(solved_min, stats.nlp.n_solved);
        }
      }
      // The cap was what limited the wake: it ran that many solves.
      EXPECT_EQ(solved_min, solves) << tag;
    }
  }
}

TEST(NlpSearchShipped, RecordsHowFarASolveRunsPastAShortShare) {
  // A share far below a cold solve: the solve ends at most one QP after its share ran out.
  constexpr std::int64_t kShareNs = 2 * kMs;
  for (ShippedArm& shipped : ShippedArms()) {
    ASSERT_TRUE(shipped.rig.arm.model);
    const std::string tag = shipped.rig.arm.name;
    SCOPED_TRACE(tag);
    Rig rig(std::move(shipped));
    rig.params.solve_budget_s = static_cast<double>(kShareNs) / 1e9;
    std::string err;
    ASSERT_TRUE(rig.Configure(&err)) << err;
    const Throw ball = AxisThrow(rig, kBudgetS + kStarAfterT0S);
    int solved = 0;
    for (int trial = 0; trial < 5; ++trial) {
      rig.search->ResetTrial();
      const std::int64_t now = kNow + trial * 7 * kMs;
      SearchStats stats;
      static_cast<void>(rig.search->Plan(ball.traj, ball.cov, true, rig.RestingRt(now),
                                         NoSegments(), NowReal{now}, 0, stats));
      solved += stats.nlp.n_solved;
    }
    EXPECT_GT(solved, 0) << tag;
  }
}

// The catch instant free inside a candidate's cell (`continuous_tc`): the second solve runs, and
// a whole wake solves as many candidates as it is capped at.
TEST(NlpSearchShipped, RecordsTheContinuousSolveBesideTheFixedOne) {
  for (ShippedArm& shipped : ShippedArms()) {
    ASSERT_TRUE(shipped.rig.arm.model);
    const std::string tag = shipped.rig.arm.name + "_continuous";
    SCOPED_TRACE(tag);
    Rig rig(std::move(shipped));
    rig.params.continuous_tc = true;
    // A candidate takes two shares: four fit inside the budget.
    rig.params.max_solves = 4;
    std::string err;
    ASSERT_TRUE(rig.Configure(&err)) << err;
    const Throw ball = AxisThrow(rig, kBudgetS + kStarAfterT0S);

    int ran = 0;
    constexpr int kTrials = 6;
    for (int trial = 0; trial < kTrials; ++trial) {
      rig.search->ResetTrial();
      for (int wake = 0; wake < 3; ++wake) {
        const std::int64_t now = kNow + (trial * 7 + wake * 33) * kMs;
        SearchStats stats;
        static_cast<void>(rig.search->Plan(ball.traj, ball.cov, true, rig.RestingRt(now),
                                           NoSegments(), NowReal{now}, 0, stats));
        for (const Candidate& c : rig.search->Candidates()) {
          ran += c.continuous_run ? 1 : 0;
        }
      }
    }
    EXPECT_GT(ran, 0) << tag << ": no continuous solve ran";
    // A whole wake, by the number of candidates solved.
    for (const int solves : {1, 2, 4}) {
      rig.params.max_solves = solves;
      ASSERT_TRUE(rig.Configure(&err)) << err;
      int solved_min = solves;
      for (int trial = 0; trial < 5; ++trial) {
        rig.search->ResetTrial();
        for (int wake = 0; wake < 4; ++wake) {
          const std::int64_t now = kNow + (trial * 7 + wake * 33) * kMs;
          SearchStats stats;
          static_cast<void>(rig.search->Plan(ball.traj, ball.cov, true, rig.RestingRt(now),
                                             NoSegments(), NowReal{now}, 0, stats));
          solved_min = std::min<int>(solved_min, stats.nlp.n_solved);
        }
      }
      EXPECT_EQ(solved_min, solves) << tag;
    }
  }
}

}  // namespace
