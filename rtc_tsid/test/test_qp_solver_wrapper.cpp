#include "rtc_tsid/solver/qp_solver_wrapper.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rtc::tsid {
namespace {

class QPSolverWrapperTest : public ::testing::Test {
 protected:
  QPSolverWrapper solver;
};

// 가장 단순한 QP: min 0.5 * x^T H x + g^T x, unconstrained
// H = I_2, g = [-1, -2] → x* = [1, 2]
TEST_F(QPSolverWrapperTest, UnconstrainedQP) {
  solver.Init(2, 0, 0);

  QPData qp;
  qp.Init(2, 0, 0);
  qp.n_vars = 2;
  qp.n_eq = 0;
  qp.n_ineq = 0;

  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.g.head(2) << -1.0, -2.0;

  const auto& result = solver.Solve(qp);

  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.x_opt(0), 1.0, 1e-6);
  EXPECT_NEAR(result.x_opt(1), 2.0, 1e-6);
  EXPECT_GT(result.solve_time_us, 0.0);
}

// Equality constrained QP:
// min 0.5 * ||x||^2  s.t. x0 + x1 = 1
// → x* = [0.5, 0.5]
TEST_F(QPSolverWrapperTest, EqualityConstrainedQP) {
  solver.Init(2, 1, 0);

  QPData qp;
  qp.Init(2, 1, 0);
  qp.n_vars = 2;
  qp.n_eq = 1;
  qp.n_ineq = 0;

  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.g.head(2).setZero();

  // x0 + x1 = 1
  qp.A(0, 0) = 1.0;
  qp.A(0, 1) = 1.0;
  qp.b(0) = 1.0;

  const auto& result = solver.Solve(qp);

  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.x_opt(0), 0.5, 1e-6);
  EXPECT_NEAR(result.x_opt(1), 0.5, 1e-6);
}

// Inequality constrained QP:
// min 0.5 * ||x||^2  s.t.  x0 >= 2, x1 >= 3
// → x* = [2, 3]
TEST_F(QPSolverWrapperTest, InequalityConstrainedQP) {
  solver.Init(2, 0, 2);

  QPData qp;
  qp.Init(2, 0, 2);
  qp.n_vars = 2;
  qp.n_eq = 0;
  qp.n_ineq = 2;

  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.g.head(2).setZero();

  // C * x >= l  →  l <= C * x <= u
  // x0 >= 2:  C[0,:] = [1, 0],  l[0] = 2,   u[0] = +inf
  // x1 >= 3:  C[1,:] = [0, 1],  l[1] = 3,   u[1] = +inf
  qp.C(0, 0) = 1.0;
  qp.C(1, 1) = 1.0;
  qp.l(0) = 2.0;
  qp.l(1) = 3.0;
  qp.u(0) = 1e10;
  qp.u(1) = 1e10;

  const auto& result = solver.Solve(qp);

  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.x_opt(0), 2.0, 1e-5);
  EXPECT_NEAR(result.x_opt(1), 3.0, 1e-5);
}

// Mixed equality + inequality:
// min 0.5 * ||x||^2  s.t.  x0 + x1 = 3,  x0 >= 2
// → x0 = 2, x1 = 1
TEST_F(QPSolverWrapperTest, MixedConstrainedQP) {
  solver.Init(2, 1, 1);

  QPData qp;
  qp.Init(2, 1, 1);
  qp.n_vars = 2;
  qp.n_eq = 1;
  qp.n_ineq = 1;

  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.g.head(2).setZero();

  // x0 + x1 = 3
  qp.A(0, 0) = 1.0;
  qp.A(0, 1) = 1.0;
  qp.b(0) = 3.0;

  // x0 >= 2
  qp.C(0, 0) = 1.0;
  qp.l(0) = 2.0;
  qp.u(0) = 1e10;

  const auto& result = solver.Solve(qp);

  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.x_opt(0), 2.0, 1e-5);
  EXPECT_NEAR(result.x_opt(1), 1.0, 1e-5);
}

// Warm-start 테스트: 동일 dimension에서 연속 solve
TEST_F(QPSolverWrapperTest, WarmStartConsecutiveSolves) {
  solver.Init(3, 0, 0);

  QPData qp;
  qp.Init(3, 0, 0);
  qp.n_vars = 3;

  // 첫 번째 solve: min 0.5*||x||^2 + [-1,-2,-3]^T x → x* = [1,2,3]
  qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  qp.g.head(3) << -1.0, -2.0, -3.0;

  const auto& r1 = solver.Solve(qp);
  ASSERT_TRUE(r1.converged);
  EXPECT_NEAR(r1.x_opt(0), 1.0, 1e-6);
  EXPECT_NEAR(r1.x_opt(1), 2.0, 1e-6);
  EXPECT_NEAR(r1.x_opt(2), 3.0, 1e-6);

  // 두 번째 solve: g 약간 변경 → warm-start로 빠르게 수렴
  qp.g.head(3) << -1.1, -2.1, -3.1;

  const auto& r2 = solver.Solve(qp);
  ASSERT_TRUE(r2.converged);
  EXPECT_NEAR(r2.x_opt(0), 1.1, 1e-6);
  EXPECT_NEAR(r2.x_opt(1), 2.1, 1e-6);
  EXPECT_NEAR(r2.x_opt(2), 3.1, 1e-6);

  // warm-start 효과: 두 번째가 첫 번째보다 iteration 적거나 같아야
  // (단, 보장은 아니므로 이것은 soft check)
}

// Dimension 변경 테스트: n_vars가 바뀔 때 re-init
TEST_F(QPSolverWrapperTest, DimensionChange) {
  solver.Init(4, 2, 2);

  // 먼저 2D QP
  {
    QPData qp;
    qp.Init(4, 2, 2);
    qp.n_vars = 2;
    qp.n_eq = 0;
    qp.n_ineq = 0;
    qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
    qp.g.head(2) << -1.0, -2.0;

    const auto& r = solver.Solve(qp);
    ASSERT_TRUE(r.converged);
    EXPECT_NEAR(r.x_opt(0), 1.0, 1e-6);
  }

  // 3D QP로 변경
  {
    QPData qp;
    qp.Init(4, 2, 2);
    qp.n_vars = 3;
    qp.n_eq = 0;
    qp.n_ineq = 0;
    qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
    qp.g.head(3) << -4.0, -5.0, -6.0;

    const auto& r = solver.Solve(qp);
    ASSERT_TRUE(r.converged);
    EXPECT_NEAR(r.x_opt(0), 4.0, 1e-6);
    EXPECT_NEAR(r.x_opt(1), 5.0, 1e-6);
    EXPECT_NEAR(r.x_opt(2), 6.0, 1e-6);
  }
}

// 초기화 없이 solve 호출 시 실패
TEST_F(QPSolverWrapperTest, SolveWithoutInit) {
  QPData qp;
  qp.Init(2, 0, 0);
  qp.n_vars = 2;

  const auto& result = solver.Solve(qp);
  EXPECT_FALSE(result.converged);
  EXPECT_EQ(result.iterations, 0);
  EXPECT_EQ(result.outer_iterations, 0);
}

// TSID와 유사한 차원의 QP (7 DoF + 3 contact forces = 10 vars)
TEST_F(QPSolverWrapperTest, TsidLikeDimension) {
  const int nv = 7;
  const int n_lambda = 3;
  const int n_vars = nv + n_lambda;
  const int n_eq = 3;     // contact accel = 0
  const int n_ineq = nv;  // torque limits

  solver.Init(n_vars, n_eq, n_ineq);

  QPData qp;
  qp.Init(n_vars, n_eq, n_ineq);
  qp.n_vars = n_vars;
  qp.n_eq = n_eq;
  qp.n_ineq = n_ineq;

  // Posture task: min ||a - a_des||^2 → H = [I 0; 0 0], g = [-a_des; 0]
  qp.H.topLeftCorner(nv, nv) = Eigen::MatrixXd::Identity(nv, nv);
  qp.g.head(nv) = -Eigen::VectorXd::Ones(nv) * 0.1;  // a_des = 0.1

  // Small regularization on lambda to make H PD
  for (int i = nv; i < n_vars; ++i) {
    qp.H(i, i) = 1e-4;
  }

  // Equality: random-ish contact Jacobian * a = -bias
  qp.A.topLeftCorner(n_eq, nv) =
      Eigen::MatrixXd::Random(n_eq, nv) * 0.1 + Eigen::MatrixXd::Identity(n_eq, nv);
  qp.b.head(n_eq) = -Eigen::VectorXd::Ones(n_eq) * 0.05;

  // Inequality: torque limits  -100 <= a_i <= 100
  for (int i = 0; i < n_ineq; ++i) {
    qp.C(i, i) = 1.0;
    qp.l(i) = -100.0;
    qp.u(i) = 100.0;
  }

  const auto& result = solver.Solve(qp);
  ASSERT_TRUE(result.converged);
  EXPECT_GT(result.iterations, 0);
  EXPECT_LT(result.solve_time_us, 10000.0);  // < 10ms
}

// A non-finite solve must report failure and must not latch the solver off.
// ProxQP returns PROXQP_SOLVED with NaN iterates for a NaN g (NaN residuals pass
// its convergence test), and every Solve() warm-starts from the previous
// iterates — before the fix the NaN solve came back converged with a NaN x_opt
// and every later finite solve failed from the NaN warm start.
TEST_F(QPSolverWrapperTest, RecoversAfterNonFiniteSolve) {
  solver.Init(3, 0, 3);

  QPData qp;
  qp.Init(3, 0, 3);
  qp.n_vars = 3;
  qp.n_ineq = 3;
  qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  qp.l.head(3).setConstant(-0.5);
  qp.u.head(3).setConstant(0.5);

  // min ½‖x‖² + gᵀx over the box [-0.5, 0.5]³ → x* = clamp(−g, ±0.5).
  qp.g.head(3) << -0.2, -1.0, 0.3;
  ASSERT_TRUE(solver.Solve(qp).converged);

  // A NaN task reference spreads through Jᵀr into every entry of g (the CLIK
  // case); a single NaN entry can stay confined to a box-clamped component.
  qp.g.head(3).setConstant(std::numeric_limits<double>::quiet_NaN());
  const auto& bad = solver.Solve(qp);
  EXPECT_FALSE(bad.converged);
  EXPECT_TRUE(bad.x_opt.allFinite()) << "x_opt keeps the last good solution";

  qp.g.head(3) << -0.1, 0.2, 2.0;
  for (int k = 0; k < 5; ++k) {
    const auto& r = solver.Solve(qp);
    ASSERT_TRUE(r.converged) << "solve " << k << " after the non-finite tick";
    EXPECT_NEAR(r.x_opt(0), 0.1, 1e-6);
    EXPECT_NEAR(r.x_opt(1), -0.2, 1e-6);
    EXPECT_NEAR(r.x_opt(2), -0.5, 1e-6);
  }
}

// ResetWarmStart() must make the answer depend only on the QUESTION, not on
// what the solver was asked before it.
//
// Warm starting is right for a controller and wrong for a sweep: dynamic
// catching's offline catchability map and its runtime planner must return the
// same catch pose for the same candidate, and with a retained warm start the
// answer would depend on which candidate was tried first.
//
// The tolerance is loosened on purpose. ProxQP stops as soon as its residual
// test passes, so at a tight tolerance every start converges to the same point
// and the leak this test exists to detect would be invisible — a test that
// passes because the effect is too small to see is not a test. The positive
// control below MEASURES that the fixture can see it.
TEST_F(QPSolverWrapperTest, ResetWarmStartMakesTheAnswerOrderIndependent) {
  QPSolverConfig loose;
  loose.eps_abs = 1e-3;

  // Two different box QPs over the same shape.
  const auto fill = [](QPData& qp, double g0, double g1, double g2) {
    qp.Init(3, 0, 3);
    qp.n_vars = 3;
    qp.n_ineq = 3;
    qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
    qp.H(1, 1) = 1e-3;  // ill-conditioned, so the iterate path matters
    qp.H(2, 2) = 1e3;
    qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
    qp.l.head(3).setConstant(-2.0);
    qp.u.head(3).setConstant(2.0);
    qp.g.head(3) << g0, g1, g2;
  };
  QPData p;
  QPData other;
  fill(p, -0.7, -1.3, 0.9);
  fill(other, 1.9, 0.4, -1.7);

  // Reference: a solver that has seen nothing but P.
  QPSolverWrapper fresh;
  fresh.Init(3, 0, 3, loose);
  const Eigen::VectorXd reference = fresh.Solve(p).x_opt.head(3);
  ASSERT_TRUE(reference.allFinite());

  // Same question, asked after a different one, with the warm start discarded.
  QPSolverWrapper reset;
  reset.Init(3, 0, 3, loose);
  ASSERT_TRUE(reset.Solve(p).converged);
  ASSERT_TRUE(reset.Solve(other).converged);
  reset.ResetWarmStart();
  const Eigen::VectorXd after_reset = reset.Solve(p).x_opt.head(3);
  for (int i = 0; i < 3; ++i)
    EXPECT_EQ(after_reset(i), reference(i)) << "component " << i;

  // Positive control: the SAME sequence without the reset. If this ever stops
  // differing, the assertion above has become vacuous and the fixture — not the
  // API — is what needs fixing.
  QPSolverWrapper warm;
  warm.Init(3, 0, 3, loose);
  ASSERT_TRUE(warm.Solve(p).converged);
  ASSERT_TRUE(warm.Solve(other).converged);
  const Eigen::VectorXd without_reset = warm.Solve(p).x_opt.head(3);
  EXPECT_FALSE(without_reset(0) == reference(0) && without_reset(1) == reference(1) &&
               without_reset(2) == reference(2))
      << "warm start no longer leaks here — this fixture can no longer measure the reset";
}

// The dual accessors and their sign convention. A caller that builds a KKT
// residual or an exact-penalty weight from the multipliers (the catching SQP
// core) depends on BOTH the stationarity sign and "upper active ⇒ z > 0";
// neither is stated in ProxQP's public headers, so they are pinned here.
//
//   min ½‖x‖² + gᵀx   s.t.  x0 + x1 + x2 = 1,   x0 ≤ 0.1,   x1 ≥ 0.6,   |x2| ≤ 5
//
// The unconstrained optimum of the equality-only problem puts x0 above 0.1
// and x1 below 0.6, so the first row binds at its upper bound, the second at
// its lower bound and the third stays inactive. The fixture breaks the
// symmetry on purpose: one row per sign, different magnitudes.
TEST_F(QPSolverWrapperTest, DualsFollowTheStationaritySignConvention) {
  QPSolverConfig config;
  config.eps_abs = 1e-9;
  config.max_iter = 200;
  config.update_preconditioner = true;
  solver.Init(3, 1, 3, config);
  EXPECT_EQ(solver.EqualityDual().size(), 1);
  EXPECT_EQ(solver.InequalityDual().size(), 3);

  QPData qp;
  qp.Init(3, 1, 3);
  qp.n_vars = 3;
  qp.n_eq = 1;
  qp.n_ineq = 3;
  qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  qp.g.head(3) << -2.0, 1.0, 0.0;
  qp.A.row(0) << 1.0, 1.0, 1.0;
  qp.b(0) = 1.0;
  qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  const double inf = std::numeric_limits<double>::infinity();
  qp.l.head(3) << -inf, 0.6, -5.0;
  qp.u.head(3) << 0.1, inf, 5.0;

  const auto& result = solver.Solve(qp);
  ASSERT_TRUE(result.converged);
  const Eigen::Vector3d x = result.x_opt.head(3);
  const Eigen::VectorXd& y = solver.EqualityDual();
  const Eigen::VectorXd& z = solver.InequalityDual();
  ASSERT_EQ(y.size(), 1);
  ASSERT_EQ(z.size(), 3);

  // The rows the fixture means to bind do bind.
  EXPECT_NEAR(x(0), 0.1, 1e-7);
  EXPECT_NEAR(x(1), 0.6, 1e-7);
  EXPECT_NEAR(x(2), 0.3, 1e-7);

  // Stationarity with the documented signs.
  const Eigen::Vector3d grad = qp.H.topLeftCorner(3, 3) * x + qp.g.head(3) +
                               qp.A.topLeftCorner(1, 3).transpose() * y +
                               qp.C.topLeftCorner(3, 3).transpose() * z;
  EXPECT_LT(grad.cwiseAbs().maxCoeff(), 1e-7);
  // The opposite sign on z must NOT satisfy it — otherwise the residual above
  // would be blind to the convention it exists to pin.
  const Eigen::Vector3d grad_flipped = qp.H.topLeftCorner(3, 3) * x + qp.g.head(3) +
                                       qp.A.topLeftCorner(1, 3).transpose() * y -
                                       qp.C.topLeftCorner(3, 3).transpose() * z;
  EXPECT_GT(grad_flipped.cwiseAbs().maxCoeff(), 1.0);

  // Closed form: x2 free ⇒ y = −x2 = −0.3; z0 = 2 − 0.1 − y, z1 = −1 − 0.6 − y.
  EXPECT_NEAR(y(0), -0.3, 1e-6);
  EXPECT_NEAR(z(0), 2.2, 1e-6);
  EXPECT_NEAR(z(1), -1.3, 1e-6);
  EXPECT_NEAR(z(2), 0.0, 1e-6);
  EXPECT_GT(z(0), 0.0) << "upper bound active";
  EXPECT_LT(z(1), 0.0) << "lower bound active";
}

// eps_primal_inf is ProxQP's threshold for accepting an APPROXIMATE
// infeasibility certificate. 0 keeps only an exact one — and a QP with two
// contradictory rows has one (δz = (1, −1) gives Cᵀδz = 0 exactly), so it is
// still reported, never mistaken for solved. (Why a caller sets 0 — false
// reports on feasible QPs with large penalties — is pinned where it occurs:
// the docking core's suite has the control that fails without it.)
TEST_F(QPSolverWrapperTest, ZeroPrimalInfeasibilityThresholdStillRejectsAContradiction) {
  QPData qp;
  qp.Init(2, 0, 2);
  qp.n_vars = 2;
  qp.n_ineq = 2;
  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  // x0 ≤ −1 and x0 ≥ 1: no point satisfies both.
  qp.C(0, 0) = 1.0;
  qp.C(1, 0) = 1.0;
  const double inf = std::numeric_limits<double>::infinity();
  qp.l.head(2) << -inf, 1.0;
  qp.u.head(2) << -1.0, inf;
  constexpr int kPrimalInfeasible = 2;  // proxsuite::proxqp::QPSolverOutput

  QPSolverConfig exact_only;
  exact_only.max_iter = 50;
  exact_only.eps_primal_inf = 0.0;
  QPSolverWrapper wrapper;
  wrapper.Init(2, 0, 2, exact_only);
  const auto& result = wrapper.Solve(qp);
  EXPECT_FALSE(result.converged);
  EXPECT_EQ(result.status, kPrimalInfeasible);
  EXPECT_TRUE(std::isnan(result.pri_res)) << "x is the certificate, not an iterate";
  EXPECT_TRUE(std::isnan(result.dua_res));

  // The default threshold does not call it solved either.
  QPSolverConfig standard;
  standard.max_iter = 50;
  QPSolverWrapper reference;
  reference.Init(2, 0, 2, standard);
  EXPECT_FALSE(reference.Solve(qp).converged);

  // And a feasible QP solves the same under both.
  qp.l(1) = -3.0;  // x0 ≥ −3 with x0 ≤ −1
  qp.g.head(2) << 0.0, -2.0;
  QPSolverWrapper feasible_exact;
  feasible_exact.Init(2, 0, 2, exact_only);
  const auto& solved = feasible_exact.Solve(qp);
  ASSERT_TRUE(solved.converged);
  EXPECT_NEAR(solved.x_opt(0), -1.0, 1e-5);
  EXPECT_NEAR(solved.x_opt(1), 2.0, 1e-5);
}

// SolveResult carries both of ProxQP's counts: iterations is the INNER
// (Newton) total, outer_iterations the outer proximal steps — the count that
// max_iter bounds. ProxQP counts an outer step only when its convergence check
// fails, so a cold solve of a QP whose answer is not 0 takes at least one, and
// a cap of 1 stops after exactly one.
TEST_F(QPSolverWrapperTest, MaxIterBoundsTheOuterCount) {
  QPData qp;
  qp.Init(2, 0, 2);
  qp.n_vars = 2;
  qp.n_ineq = 2;
  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.C(0, 0) = 1.0;
  qp.C(1, 1) = 1.0;
  qp.l.head(2) << 2.0, 3.0;
  qp.u.head(2) << 1e10, 1e10;

  QPSolverConfig config;
  config.max_iter = 50;
  QPSolverWrapper solved;
  solved.Init(2, 0, 2, config);
  const auto& full = solved.Solve(qp);
  ASSERT_TRUE(full.converged);
  EXPECT_GE(full.outer_iterations, 1);
  EXPECT_LE(full.outer_iterations, config.max_iter);
  EXPECT_GE(full.iterations, full.outer_iterations);

  config.max_iter = 1;
  config.eps_abs = 1e-14;  // out of reach in one outer step
  QPSolverWrapper capped;
  capped.Init(2, 0, 2, config);
  const auto& one = capped.Solve(qp);
  EXPECT_FALSE(one.converged);
  EXPECT_EQ(one.outer_iterations, 1);
  EXPECT_GE(one.iterations, 1);
}

TEST_F(QPSolverWrapperTest, DualsAreEmptyBeforeInit) {
  EXPECT_EQ(solver.EqualityDual().size(), 0);
  EXPECT_EQ(solver.InequalityDual().size(), 0);
  EXPECT_EQ(solver.Primal().size(), 0);
}

// ── warm_start modes and the residual report ─────────────────────────────────

double RowSumNorm(const Eigen::MatrixXd& m) {
  return m.size() > 0 ? m.cwiseAbs().rowwise().sum().maxCoeff() : 0.0;
}

double FiniteMax(const Eigen::VectorXd& v) {
  double out = 0.0;
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    if (std::isfinite(v(i))) {
      out = std::max(out, std::abs(v(i)));
    }
  }
  return out;
}

// The two residuals recomputed from the QP data and an iterate, with the
// rounding bound 64·n·ε·(the magnitudes summed in a row) each is compared within.
struct Recomputed {
  double pri{0.0};
  double pri_tol{0.0};
  double dua{0.0};
  double dua_tol{0.0};
};

Recomputed Recompute(const QPData& qp, const Eigen::VectorXd& x, const Eigen::VectorXd& y,
                     const Eigen::VectorXd& z) {
  const auto n = qp.H.rows();
  const auto n_eq = qp.A.rows();
  const auto n_in = qp.C.rows();
  const double eps = std::numeric_limits<double>::epsilon();
  const double terms = 64.0 * static_cast<double>(n + n_eq + n_in) * eps;
  Recomputed r;
  const double xn = x.lpNorm<Eigen::Infinity>();
  if (n_eq > 0) {
    const Eigen::VectorXd e = qp.A * x - qp.b;
    r.pri = e.lpNorm<Eigen::Infinity>();
  }
  if (n_in > 0) {
    const Eigen::VectorXd cx = qp.C * x;
    for (Eigen::Index i = 0; i < n_in; ++i) {
      r.pri = std::max({r.pri, cx(i) - qp.u(i), qp.l(i) - cx(i)});
    }
  }
  r.pri_tol = terms * (std::max(RowSumNorm(qp.A), RowSumNorm(qp.C)) * xn +
                       std::max({FiniteMax(qp.b), FiniteMax(qp.l), FiniteMax(qp.u)}));
  Eigen::VectorXd d = qp.H * x + qp.g;
  if (n_eq > 0) {
    d += qp.A.transpose() * y;
  }
  if (n_in > 0) {
    d += qp.C.transpose() * z;
  }
  r.dua = d.lpNorm<Eigen::Infinity>();
  r.dua_tol =
      terms * (RowSumNorm(qp.H) * xn + qp.g.lpNorm<Eigen::Infinity>() +
               RowSumNorm(qp.A.transpose()) * (n_eq > 0 ? y.lpNorm<Eigen::Infinity>() : 0.0) +
               RowSumNorm(qp.C.transpose()) * (n_in > 0 ? z.lpNorm<Eigen::Infinity>() : 0.0));
  return r;
}

// min ½ xᵀHx + gᵀx, Σx = 1, two binding bounds and a free one (the dual test's
// problem with a non-diagonal H), sized to the solver's dimensions.
QPData MixedQp() {
  QPData qp;
  qp.Init(3, 1, 3);
  qp.n_vars = 3;
  qp.n_eq = 1;
  qp.n_ineq = 3;
  qp.H.topLeftCorner(3, 3) << 2.0, 0.3, 0.0, 0.3, 1.0, 0.1, 0.0, 0.1, 4.0;
  qp.g.head(3) << -2.0, 1.0, 0.5;
  qp.A.row(0) << 1.0, 1.0, 1.0;
  qp.b(0) = 1.0;
  qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
  const double inf = std::numeric_limits<double>::infinity();
  qp.l.head(3) << -inf, 0.6, -5.0;
  qp.u.head(3) << 0.1, inf, 5.0;
  return qp;
}

QPSolverConfig WithMode(WarmStartMode mode) {
  QPSolverConfig c;
  c.max_iter = 100;
  c.warm_start = mode;
  return c;
}

// pri_res / dua_res are ProxQP's residuals of the iterate it stopped at, in the
// caller's units (it scales the problem internally): a recomputation from the
// unscaled data agrees to rounding. On a failed solve ProxQP may have reset
// its multipliers after its last check, so only the primal residual is the
// returned iterate's there.
TEST_F(QPSolverWrapperTest, ResidualsAreThoseOfTheReturnedIterate) {
  for (const WarmStartMode mode :
       {WarmStartMode::kPreviousResult, WarmStartMode::kPreviousResultResetMu}) {
    SCOPED_TRACE(static_cast<int>(mode));
    QPData qp = MixedQp();
    QPSolverWrapper w;
    QPSolverConfig c = WithMode(mode);
    c.update_preconditioner = true;  // a non-trivial scaling between the two units
    w.Init(3, 1, 3, c);
    for (int k = 0; k < 3; ++k) {
      qp.g(2) = 0.5 + 0.2 * k;
      const auto& r = w.Solve(qp);
      ASSERT_TRUE(r.converged);
      const Recomputed e = Recompute(qp, w.Primal(), w.EqualityDual(), w.InequalityDual());
      EXPECT_LE(std::abs(r.pri_res - e.pri), e.pri_tol) << "solve " << k;
      EXPECT_LE(std::abs(r.dua_res - e.dua), e.dua_tol) << "solve " << k;
      EXPECT_LE(r.pri_res, c.eps_abs);
      EXPECT_LE(r.dua_res, c.eps_abs);
      for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(w.Primal()(i), r.x_opt(i)) << "Primal() is x_opt on a converged solve";
      }
    }

    QPSolverConfig capped = WithMode(mode);
    capped.max_iter = 1;
    capped.eps_abs = 1e-14;
    QPSolverWrapper once;
    once.Init(3, 1, 3, capped);
    const auto& r = once.Solve(qp);
    ASSERT_FALSE(r.converged);
    EXPECT_TRUE(std::isfinite(r.pri_res));
    EXPECT_TRUE(std::isfinite(r.dua_res));
    const Recomputed e = Recompute(qp, once.Primal(), once.EqualityDual(), once.InequalityDual());
    EXPECT_LE(std::abs(r.pri_res - e.pri), e.pri_tol);
  }
}

TEST_F(QPSolverWrapperTest, ResidualsAreNanWhenNothingWasSolved) {
  const auto& r = solver.Solve(MixedQp());
  EXPECT_FALSE(r.converged);
  EXPECT_FALSE(r.warm_started);
  EXPECT_TRUE(std::isnan(r.pri_res));
  EXPECT_TRUE(std::isnan(r.dua_res));
}

// Where each solve starts, per mode. The shipped mode starts every solve but
// the first (which has nothing to start from) from the previous iterates, and
// only non-finite iterates or ResetWarmStart() make one start from zero; a
// solve that ran out of iterations still seeds the next. The reset-μ mode
// starts the first solve, the one after any miss and the one after
// ResetWarmStart() from the equality-constrained solution.
TEST_F(QPSolverWrapperTest, WarmStartedSaysWhereEachSolveStarted) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const WarmStartMode mode :
       {WarmStartMode::kPreviousResult, WarmStartMode::kPreviousResultResetMu}) {
    SCOPED_TRACE(static_cast<int>(mode));
    const bool reset_mu = mode == WarmStartMode::kPreviousResultResetMu;
    QPData qp = MixedQp();
    QPSolverConfig c = WithMode(mode);
    QPSolverWrapper w;
    w.Init(3, 1, 3, c);
    EXPECT_FALSE(w.Solve(qp).warm_started) << "first solve: nothing to start from";
    EXPECT_TRUE(w.Solve(qp).warm_started);
    w.ResetWarmStart();
    EXPECT_FALSE(w.Solve(qp).warm_started) << "after ResetWarmStart";
    EXPECT_TRUE(w.Solve(qp).warm_started);

    // Non-finite iterates: both modes start the next solve afresh.
    qp.g(0) = nan;
    const auto& bad = w.Solve(qp);
    EXPECT_FALSE(bad.converged);
    EXPECT_TRUE(bad.non_finite);
    qp = MixedQp();
    const auto& after_nan = w.Solve(qp);
    EXPECT_FALSE(after_nan.warm_started) << "after a non-finite solve";
    EXPECT_TRUE(after_nan.converged);

    // Out of iterations (finite iterates): only the reset-μ mode drops them.
    w.SetMaxIter(1);
    w.SetEpsAbs(1e-14);
    ASSERT_TRUE(w.Solve(qp).warm_started);
    const auto& capped = w.Solve(qp);
    EXPECT_FALSE(capped.converged);
    EXPECT_FALSE(capped.non_finite);
    w.SetMaxIter(100);
    w.SetEpsAbs(1e-6);
    const auto& after_miss = w.Solve(qp);
    EXPECT_EQ(after_miss.warm_started, !reset_mu) << "after a solve that ran out of iterations";
    EXPECT_TRUE(after_miss.converged);
  }
}

// A reported infeasibility is a miss like any other: the reset-μ mode answers
// the next (feasible) QP from the equality-constrained start, exactly.
TEST_F(QPSolverWrapperTest, ResetMuModeRestartsAfterAnInfeasibleSolve) {
  QPData qp;
  qp.Init(2, 0, 2);
  qp.n_vars = 2;
  qp.n_ineq = 2;
  qp.H.topLeftCorner(2, 2) = Eigen::Matrix2d::Identity();
  qp.C(0, 0) = 1.0;
  qp.C(1, 0) = 1.0;
  const double inf = std::numeric_limits<double>::infinity();
  qp.l.head(2) << -inf, 1.0;
  qp.u.head(2) << -1.0, inf;  // x0 ≤ −1 and x0 ≥ 1
  QPSolverConfig c = WithMode(WarmStartMode::kPreviousResultResetMu);
  c.max_iter = 50;
  c.eps_primal_inf = 0.0;  // the exact certificate this QP has (see the test above)
  QPSolverWrapper w;
  w.Init(2, 0, 2, c);
  const auto& verdict = w.Solve(qp);
  ASSERT_FALSE(verdict.converged);
  ASSERT_EQ(verdict.status, 2) << "premise: an infeasibility certificate";
  EXPECT_TRUE(std::isnan(verdict.pri_res)) << "x is the certificate, not an iterate";
  EXPECT_TRUE(std::isnan(verdict.dua_res));

  qp.l(1) = -3.0;
  qp.g.head(2) << 0.0, -2.0;
  QPSolverWrapper fresh;
  fresh.Init(2, 0, 2, c);
  const Eigen::Vector2d reference = fresh.Solve(qp).x_opt.head(2);
  const auto& r = w.Solve(qp);
  ASSERT_TRUE(r.converged);
  EXPECT_FALSE(r.warm_started);
  EXPECT_EQ(r.x_opt(0), reference(0));
  EXPECT_EQ(r.x_opt(1), reference(1));
  EXPECT_NEAR(r.x_opt(0), -1.0, 1e-5);
  EXPECT_NEAR(r.x_opt(1), 2.0, 1e-5);
}

// The order-independence ResetWarmStart() gives the shipped mode (above) holds
// in the reset-μ mode too: after the reset the answer is a fresh solver's, bit
// for bit, and without it the earlier question leaks in.
TEST_F(QPSolverWrapperTest, ResetMuModeResetWarmStartMakesTheAnswerOrderIndependent) {
  QPSolverConfig loose = WithMode(WarmStartMode::kPreviousResultResetMu);
  loose.eps_abs = 1e-3;
  const auto fill = [](QPData& qp, double g0, double g1, double g2) {
    qp.Init(3, 0, 3);
    qp.n_vars = 3;
    qp.n_ineq = 3;
    qp.H.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
    qp.H(1, 1) = 1e-3;
    qp.H(2, 2) = 1e3;
    qp.C.topLeftCorner(3, 3) = Eigen::Matrix3d::Identity();
    qp.l.head(3).setConstant(-2.0);
    qp.u.head(3).setConstant(2.0);
    qp.g.head(3) << g0, g1, g2;
  };
  QPData p;
  QPData other;
  fill(p, -0.7, -1.3, 0.9);
  fill(other, 1.9, 0.4, -1.7);

  QPSolverWrapper fresh;
  fresh.Init(3, 0, 3, loose);
  const Eigen::VectorXd reference = fresh.Solve(p).x_opt.head(3);

  QPSolverWrapper reset;
  reset.Init(3, 0, 3, loose);
  ASSERT_TRUE(reset.Solve(p).converged);
  ASSERT_TRUE(reset.Solve(other).converged);
  reset.ResetWarmStart();
  const Eigen::VectorXd after_reset = reset.Solve(p).x_opt.head(3);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(after_reset(i), reference(i)) << "component " << i;
  }

  QPSolverWrapper warm;
  warm.Init(3, 0, 3, loose);
  ASSERT_TRUE(warm.Solve(p).converged);
  ASSERT_TRUE(warm.Solve(other).converged);
  const Eigen::VectorXd without_reset = warm.Solve(p).x_opt.head(3);
  EXPECT_FALSE(without_reset(0) == reference(0) && without_reset(1) == reference(1) &&
               without_reset(2) == reference(2))
      << "the previous result no longer leaks here — this fixture can no longer measure the reset";
}

}  // namespace

// ── clear_slack_duals (#1271) ────────────────────────────────────────────────

// min 0.5 x² - 1.5 x with x ≤ u_k (C = 1): the bound is active (z = 0.5) while
// u_k = 1, then relaxes by 0.05 per tick. The previous (x, z) = (1, 0.5) still
// satisfies stationarity of the new QP, so ProxQP's residual test accepts it at
// iteration 0 although the row now has slack and the optimum is min(u_k, 1.5).
struct BoxSequence {
  static constexpr int kTicks = 20;

  static double U(int k) { return k < 4 ? 1.0 : 1.0 + 0.05 * (k - 3); }

  static double Optimum(int k) { return std::min(U(k), 1.5); }
};

QPData BoxQp(double g, double l, double u) {
  QPData qp;
  qp.Init(1, 0, 1);
  qp.n_vars = 1;
  qp.n_eq = 0;
  qp.n_ineq = 1;
  qp.H(0, 0) = 1.0;
  qp.g(0) = g;
  qp.C(0, 0) = 1.0;
  qp.l(0) = l;
  qp.u(0) = u;
  return qp;
}

TEST_F(QPSolverWrapperTest, ClearSlackDualsRemovesTheStaleMultiplierOptimum) {
  const double inf = std::numeric_limits<double>::infinity();
  for (const WarmStartMode mode :
       {WarmStartMode::kPreviousResult, WarmStartMode::kPreviousResultResetMu}) {
    double worst_off = 0.0;
    double worst_on = 0.0;
    bool zero_iter_off_by_defect = false;
    for (const bool clear : {false, true}) {
      QPSolverConfig c;
      c.warm_start = mode;
      c.clear_slack_duals = clear;
      QPSolverWrapper w;
      w.Init(1, 0, 1, c);
      for (int k = 0; k < BoxSequence::kTicks; ++k) {
        const QPData qp = BoxQp(-1.5, -inf, BoxSequence::U(k));
        const SolveResult& r = w.Solve(qp);
        ASSERT_TRUE(r.converged) << k;
        const double err = std::abs(r.x_opt(0) - BoxSequence::Optimum(k));
        if (!clear) {
          worst_off = std::max(worst_off, err);
          if (err > 1e-2 && r.warm_started && r.outer_iterations == 0) {
            zero_iter_off_by_defect = true;
          }
        } else {
          worst_on = std::max(worst_on, err);
        }
      }
    }
    // Deliberate canary, not a pin on the remedy: without the defect in the
    // default path, worst_on below would pass without exercising anything. If
    // a ProxSuite upgrade makes these fail, re-measure whether clear_slack_duals
    // is still needed (#1271) before changing them.
    EXPECT_GT(worst_off, 1e-2) << "the default no longer shows the defect (mode "
                               << static_cast<int>(mode) << ")";
    EXPECT_TRUE(zero_iter_off_by_defect) << "the defect is a 0-iteration accept";
    EXPECT_LT(worst_on, 1e-6) << "mode " << static_cast<int>(mode);
  }
}

TEST_F(QPSolverWrapperTest, ClearSlackDualsDoesNothingOnColdSolvesAndEqualityRows) {
  const double inf = std::numeric_limits<double>::infinity();
  QPSolverConfig on;
  on.clear_slack_duals = true;
  QPSolverConfig off;
  // A cold solve (first, and after ResetWarmStart) is bit-for-bit the default.
  QPSolverWrapper a;
  QPSolverWrapper b;
  a.Init(1, 0, 1, on);
  b.Init(1, 0, 1, off);
  const QPData qp = BoxQp(-1.0, -inf, 1.0);
  const SolveResult ra = a.Solve(qp);
  const SolveResult rb = b.Solve(qp);
  ASSERT_FALSE(ra.warm_started);
  EXPECT_EQ(ra.x_opt(0), rb.x_opt(0));
  EXPECT_EQ(ra.iterations, rb.iterations);
  a.ResetWarmStart();
  b.ResetWarmStart();
  const QPData moved = BoxQp(-0.5, -inf, 1.0);
  const SolveResult ra2 = a.Solve(moved);
  const SolveResult rb2 = b.Solve(moved);
  ASSERT_FALSE(ra2.warm_started);
  EXPECT_EQ(ra2.x_opt(0), rb2.x_opt(0));
  EXPECT_EQ(ra2.iterations, rb2.iterations);

  // An equality row (l == u) keeps its multiplier whatever its slack.
  QPSolverWrapper c;
  QPSolverWrapper d;
  c.Init(1, 0, 1, on);
  d.Init(1, 0, 1, off);
  for (int k = 0; k < 5; ++k) {
    const QPData eq = BoxQp(-1.0 + 0.1 * k, 0.5, 0.5);
    const SolveResult rc = c.Solve(eq);
    const SolveResult rd = d.Solve(eq);
    ASSERT_TRUE(rc.converged);
    EXPECT_EQ(rc.x_opt(0), rd.x_opt(0)) << k;
    EXPECT_EQ(rc.iterations, rd.iterations) << k;
    EXPECT_EQ(c.InequalityDual()(0), d.InequalityDual()(0)) << k;
  }
}

TEST_F(QPSolverWrapperTest, ClearSlackDualsRetriesAMissFromTheUnclearedStart) {
  // Two rows on one variable: x <= u0 and x >= l1. Tick 0 leaves row 0 active
  // (z_0 > 0); tick 1 moves u0 away (row 0 has slack at the previous x, so its
  // multiplier is cleared) and makes the pair contradictory. The miss after the
  // clear is retried from the start as it was: the verdict, and the solve after
  // it, are those of clear_slack_duals = false.
  const double inf = std::numeric_limits<double>::infinity();
  const auto two_rows = [&](double u0, double l1) {
    QPData qp;
    qp.Init(1, 0, 2);
    qp.n_vars = 1;
    qp.n_eq = 0;
    qp.n_ineq = 2;
    qp.H(0, 0) = 1.0;
    qp.g(0) = -1.0;
    qp.C(0, 0) = 1.0;
    qp.C(1, 0) = 1.0;
    qp.l(0) = -inf;
    qp.u(0) = u0;
    qp.l(1) = l1;
    qp.u(1) = inf;
    return qp;
  };
  QPSolverConfig on;
  on.clear_slack_duals = true;
  const QPSolverConfig off;
  QPSolverWrapper a;
  QPSolverWrapper b;
  a.Init(1, 0, 2, on);
  b.Init(1, 0, 2, off);
  const QPData active = two_rows(0.2, -10.0);
  ASSERT_TRUE(a.Solve(active).converged);
  ASSERT_TRUE(b.Solve(active).converged);
  ASSERT_GT(a.InequalityDual()(0), 0.1);
  const QPData contradictory = two_rows(5.0, 6.0);
  const SolveResult ra = a.Solve(contradictory);
  const SolveResult rb = b.Solve(contradictory);
  EXPECT_FALSE(ra.converged);
  EXPECT_FALSE(rb.converged);
  EXPECT_EQ(ra.status, rb.status);
  EXPECT_EQ(ra.iterations, rb.iterations);
  const QPData free_again = two_rows(5.0, -10.0);
  const SolveResult ra2 = a.Solve(free_again);
  const SolveResult rb2 = b.Solve(free_again);
  ASSERT_TRUE(ra2.converged);
  ASSERT_TRUE(rb2.converged);
  EXPECT_NEAR(ra2.x_opt(0), 1.0, 1e-5);
  EXPECT_NEAR(rb2.x_opt(0), 1.0, 1e-5);
}

// x <= u0 (row 0) and x >= l1 (row 1) on one variable, g = -1.
QPData TwoRowQp(double u0, double l1, int n_ineq = 2) {
  const double inf = std::numeric_limits<double>::infinity();
  QPData qp;
  qp.Init(1, 0, 2);
  qp.n_vars = 1;
  qp.n_eq = 0;
  qp.n_ineq = n_ineq;
  qp.H(0, 0) = 1.0;
  qp.g(0) = -1.0;
  qp.C(0, 0) = 1.0;
  qp.C(1, 0) = 1.0;
  qp.l(0) = -inf;
  qp.u(0) = u0;
  qp.l(1) = n_ineq > 1 ? l1 : -inf;
  qp.u(1) = inf;
  return qp;
}

// A pair of QPs on which a clear misses early and the retry runs (found by a
// seeded search): A has row 0 active; in B row 0 is released and ProxQP's
// infeasibility test ends the solve from the cleared start after 3 outer steps.
// B's verdict is the same from either start.
QPData RetryPairQp(bool b) {
  const double inf = std::numeric_limits<double>::infinity();
  QPData qp;
  qp.Init(2, 0, 3);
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
  return qp;
}

TEST_F(QPSolverWrapperTest, ClearSlackDualsReportsAndBoundsItsRetry) {
  QPSolverConfig on;
  on.clear_slack_duals = true;
  // A clear that solves: no retry.
  {
    QPSolverWrapper a;
    a.Init(1, 0, 2, on);
    ASSERT_TRUE(a.Solve(TwoRowQp(0.2, -10.0)).converged);
    const SolveResult& relaxed = a.Solve(TwoRowQp(5.0, -10.0));
    ASSERT_TRUE(relaxed.converged);
    EXPECT_EQ(relaxed.duals_cleared, 1);
    EXPECT_FALSE(relaxed.retried);
    EXPECT_NEAR(relaxed.x_opt(0), 1.0, 1e-6);
  }
  // A clear that misses early: retried from the start as it was, which gives
  // the default's verdict and iterate exactly; the reported counts cover both
  // solves and stay within max_iter outer steps.
  const QPSolverConfig off;
  QPSolverWrapper a;
  QPSolverWrapper d;
  a.Init(2, 0, 3, on);
  d.Init(2, 0, 3, off);
  ASSERT_TRUE(a.Solve(RetryPairQp(false)).converged);
  ASSERT_TRUE(d.Solve(RetryPairQp(false)).converged);
  const SolveResult ra = a.Solve(RetryPairQp(true));
  const SolveResult rd = d.Solve(RetryPairQp(true));
  ASSERT_FALSE(rd.converged);
  EXPECT_FALSE(ra.converged);
  EXPECT_GE(ra.duals_cleared, 1);
  EXPECT_TRUE(ra.retried);
  EXPECT_EQ(ra.status, rd.status);
  EXPECT_GT(ra.outer_iterations, rd.outer_iterations);
  EXPECT_LE(ra.outer_iterations, on.max_iter);
  EXPECT_GT(ra.iterations, rd.iterations);
  EXPECT_EQ(a.Primal().head(2), d.Primal().head(2));
  EXPECT_EQ(a.InequalityDual().head(3), d.InequalityDual().head(3));
  // After a miss the next solve starts from zero (nothing to clear), and solves.
  const SolveResult& after = a.Solve(RetryPairQp(false));
  EXPECT_FALSE(after.warm_started);
  EXPECT_EQ(after.duals_cleared, 0);
  EXPECT_TRUE(after.converged);

  // A first solve that used every outer step leaves nothing for a retry.
  QPSolverConfig tight = on;
  tight.max_iter = 1;
  QPSolverWrapper t;
  t.Init(2, 0, 3, tight);
  for (int k = 0; k < 8; ++k) {
    const SolveResult& r = t.Solve(RetryPairQp(k % 2 == 1));
    EXPECT_LE(r.outer_iterations, tight.max_iter) << k;
    EXPECT_FALSE(r.retried) << k;
  }
}

TEST_F(QPSolverWrapperTest, ClearSlackDualsDropsMultipliersOfRowsPastNIneq) {
  QPSolverConfig on;
  on.clear_slack_duals = true;
  QPSolverWrapper a;
  a.Init(1, 0, 2, on);
  // Row 1 (x >= 2) active: z_1 < 0.
  ASSERT_TRUE(a.Solve(TwoRowQp(10.0, 2.0)).converged);
  ASSERT_LT(a.InequalityDual()(1), -0.1);
  // The caller now uses row 0 only: row 1 is padding, its multiplier stale.
  const SolveResult& r = a.Solve(TwoRowQp(10.0, 2.0, 1));
  ASSERT_TRUE(r.converged);
  EXPECT_EQ(r.duals_cleared, 1);
  EXPECT_NEAR(r.x_opt(0), 1.0, 1e-6);
}

TEST(QPSolverConfigParseTest, SlackDualKeysAreReadAndRefused) {
  const QPSolverConfig d;
  EXPECT_FALSE(d.clear_slack_duals);
  EXPECT_EQ(d.slack_dual_tol, 1e-4);
  const QPSolverConfig c =
      ParseQPSolverConfig(YAML::Load("{clear_slack_duals: true, slack_dual_tol: 1.0e-3}"), d);
  EXPECT_TRUE(c.clear_slack_duals);
  EXPECT_EQ(c.slack_dual_tol, 1e-3);
  EXPECT_FALSE(ParseQPSolverConfig(YAML::Load("{}"), d).clear_slack_duals);
  for (const char* bad :
       {"{slack_dual_tol: 0}", "{slack_dual_tol: -1.0e-4}", "{slack_dual_tol: .nan}"}) {
    EXPECT_THROW((void)ParseQPSolverConfig(YAML::Load(bad), d), std::invalid_argument) << bad;
  }
  // A value that does not convert is a yaml-cpp error, as for every other key.
  EXPECT_ANY_THROW((void)ParseQPSolverConfig(YAML::Load("{clear_slack_duals: maybe}"), d));
}

}  // namespace rtc::tsid
