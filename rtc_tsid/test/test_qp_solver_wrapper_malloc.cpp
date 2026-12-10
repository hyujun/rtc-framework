/// @file test_qp_solver_wrapper_malloc.cpp
/// RT-1 for QPSolverWrapper::Solve with clear_slack_duals (#1271): the added
/// C·x product, the multiplier sweep, the saved start and its restore allocate
/// nothing. The C-level malloc gate is used (it sees allocations inside ProxQP
/// and Eigen); ProxQP's own allocations are recorded, not asserted, so the
/// assertion is that turning the setting on adds none per ProxQP solve.
#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_tsid/solver/qp_solver_wrapper.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <limits>
#include <utility>

namespace rtc::tsid {
namespace {

struct SequenceCount {
  std::size_t mallocs{0};
  int cleared_ticks{0};
  int retried_ticks{0};
};

// A pair of QPs on which a clear misses early and the retry runs (found by a
// seeded search): A has row 0 active; in B row 0 is released and ProxQP's
// infeasibility test ends the solve from the cleared start after 3 outer steps.
// B's verdict is the same from either start.
void SetRetryPair(QPData& qp, bool b) {
  const double inf = std::numeric_limits<double>::infinity();
  qp.n_vars = 2;
  qp.n_eq = 0;
  qp.n_ineq = 3;
  qp.H(0, 0) = 1.0;
  qp.H(1, 1) = 1.0;
  qp.C.topLeftCorner(3, 2) << 0.013786254938052078, -0.85833243316702512, 0.41469366729172452,
      0.098131351584928694, 0.91839119485958065, -0.74106790006351986;
  if (!b) {
    qp.g.head(2) << -0.65958554079719889, -0.38263938975638179;
    qp.l.head(3).setConstant(-inf);
    qp.u.head(3) << -0.21176240699724469, -0.86867092940050306, 0.42714237030403779;
  } else {
    qp.g.head(2) << 0.6615275622213177, 0.74740102486937099;
    qp.l.head(3) << -inf, -inf, 1.5526366247277561;
    qp.u.head(3) << -0.82347888403773351, -0.49429550250348764, 1.665611441921832;
  }
}

// A then B, repeated: B clears, misses and retries; A after the miss starts
// from zero and solves, so the next B clears again. Every path
// clear_slack_duals adds runs inside the gate.
SequenceCount MallocsOverSequence(bool clear) {
  QPSolverConfig c;
  c.clear_slack_duals = clear;
  QPSolverWrapper w;
  w.Init(2, 0, 3, c);
  QPData qp;
  qp.Init(2, 0, 3);
  SequenceCount out;
  auto step = [&](int k) {
    SetRetryPair(qp, k % 2 == 1);
    const SolveResult& r = w.Solve(qp);
    return std::pair<int, bool>{r.duals_cleared, r.retried};
  };
  for (int k = 0; k < 4; ++k) {
    (void)step(k);  // warm-up outside the gate
  }
  int cleared = 0;
  int retried = 0;
  {
    rtc::testing::ScopedMallocGate gate;
    for (int k = 4; k < 24; ++k) {
      const auto [n, again] = step(k);
      cleared += n > 0 ? 1 : 0;
      retried += again ? 1 : 0;
    }
    out.mallocs = gate.count();
  }
  out.cleared_ticks = cleared;
  out.retried_ticks = retried;
  return out;
}

TEST(QPSolverWrapperMallocTest, ClearSlackDualsAddsNoAllocation) {
  const SequenceCount off = MallocsOverSequence(false);
  const SequenceCount on = MallocsOverSequence(true);
  RecordProperty("c_malloc_default", static_cast<int>(off.mallocs));
  RecordProperty("c_malloc_clear_slack_duals", static_cast<int>(on.mallocs));
  // The gate saw the clear and the retry, not only the C·x product.
  EXPECT_EQ(off.cleared_ticks, 0);
  EXPECT_EQ(off.retried_ticks, 0);
  EXPECT_EQ(on.cleared_ticks, 10);
  EXPECT_EQ(on.retried_ticks, 10);
  // Per ProxQP solve, turning the setting on allocates no more than the
  // default: the sweep, the saved start and the restore allocate nothing. A
  // retried tick runs a second ProxQP solve and with it ProxQP's own C-level
  // allocations of a solve (known, README) — counted as one more solve.
  constexpr std::size_t kTicks = 20;
  RecordProperty("retried_ticks", on.retried_ticks);
  EXPECT_LE(on.mallocs * kTicks,
            off.mallocs * (kTicks + static_cast<std::size_t>(on.retried_ticks)));
}

}  // namespace
}  // namespace rtc::tsid
