/// @file test_qp_solver_wrapper_malloc.cpp
/// RT-1 for QPSolverWrapper::Solve with clear_slack_duals (#1271): the added
/// C·x product and the multiplier sweep allocate nothing. The C-level malloc
/// gate is used (it sees allocations inside ProxQP and Eigen); ProxQP's own
/// allocations are recorded, not asserted, so the assertion is that turning the
/// setting on adds none over the default.
#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_tsid/solver/qp_solver_wrapper.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <limits>

namespace rtc::tsid {
namespace {

std::size_t MallocsOverSequence(bool clear) {
  const double inf = std::numeric_limits<double>::infinity();
  QPSolverConfig c;
  c.clear_slack_duals = clear;
  QPSolverWrapper w;
  w.Init(3, 0, 4, c);
  QPData qp;
  qp.Init(3, 0, 4);
  qp.n_vars = 3;
  qp.n_eq = 0;
  qp.n_ineq = 4;
  qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity() * 0.01;
  qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  qp.C.row(3) << 1.0, 1.0, 1.0;
  qp.l.head(4).setConstant(-inf);
  qp.u.head(4) << 1.0, 1.0, 1.0, 2.0;
  auto step = [&](int k) {
    qp.g.head(3) << -1.0 + 1e-3 * k, -0.5, -2.0 + 1e-2 * k;
    return w.Solve(qp).converged;
  };
  for (int k = 0; k < 4; ++k) {
    EXPECT_TRUE(step(k));  // warm-up: first solve, active-set changes
  }
  std::size_t count = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    for (int k = 4; k < 24; ++k) {
      EXPECT_TRUE(step(k));
    }
    count = gate.count();
  }
  return count;
}

TEST(QPSolverWrapperMallocTest, ClearSlackDualsAddsNoAllocation) {
  const std::size_t off = MallocsOverSequence(false);
  const std::size_t on = MallocsOverSequence(true);
  RecordProperty("c_malloc_default", static_cast<int>(off));
  RecordProperty("c_malloc_clear_slack_duals", static_cast<int>(on));
  EXPECT_LE(on, off);
}

}  // namespace
}  // namespace rtc::tsid
