#pragma once

#include "rtc_tsid/types/qp_types.hpp"

#include <array>
#include <cstdint>
#include <memory>

// ProxSuite 헤더 — 컴파일러 경고 억제
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include <proxsuite/proxqp/dense/dense.hpp>
#pragma GCC diagnostic pop

namespace rtc::tsid {

// Where each Solve() starts from (QPSolverConfig::warm_start).
//
//   kPreviousResult        — the previous solve's iterates AND its proximal
//                            penalties μ_eq, μ_in (ProxQP
//                            WARM_START_WITH_PREVIOUS_RESULT), whatever that
//                            solve's outcome; after non-finite iterates or
//                            ResetWarmStart() one start from zero.
//   kPreviousResultResetMu — the previous solve's iterates with μ_eq, μ_in
//                            reset to their initial values (ProxQP
//                            COLD_START_WITH_PREVIOUS_RESULT; ρ is reset on
//                            every update in both modes). The first solve,
//                            the one after a solve that did not converge and
//                            the one after ResetWarmStart() start from the
//                            equality-constrained solution instead.
//
// On a sequence of QPs whose active set changes (a support change of a
// contact-switching controller), kPreviousResult can stop at a point that
// passes ProxQP's residual test with multipliers of the wrong sign on inactive
// rows — a solution that is not the optimum — and a failed solve's iterates
// seed the next one. Resetting the proximal penalties and restarting from the
// equality-constrained solution after a failure removes both on such
// sequences; it costs nothing per solve (a settings enum, no buffer).
//
// Neither mode — nor a cold start — is the better one for every QP sequence:
// each consumer picks its mode by comparing against an independently computed
// reference solution on its own sequence, not by carrying over another
// consumer's choice.
enum class WarmStartMode : std::uint8_t { kPreviousResult, kPreviousResultResetMu };

// ────────────────────────────────────────────────
// QP solver 설정 (QPSolverWrapper 바깥에 정의하여 default arg 문제 회피)
// ────────────────────────────────────────────────
struct QPSolverConfig {
  double eps_abs{1e-6};
  double eps_rel{0.0};
  int max_iter{20};
  // Inner (Newton) iteration cap per outer proximal step. ProxQP's default
  // (1500) lets a degenerate / infeasible QP grind for 0.5–1.4 s (max_iter ×
  // max_iter_in inner iters) — catastrophic at a 500 Hz RT tick. Bound it so an
  // infeasible solve fails FAST and the caller's qp_fail fallback engages
  // instead of overrunning the loop. Feasible, well-conditioned TSID QPs
  // converge in well under this many inner iters, so it does not regress the
  // happy path.
  int max_iter_in{100};
  bool verbose{false};
  // Re-run ProxQP's Ruiz equilibration on every Solve(). Init() equilibrates a
  // TRIVIAL placeholder problem (H = 1e-8·I, A = 0, seeded C), and ProxQP's
  // update() keeps that preconditioner unless told otherwise — so with the
  // default (false) every real problem is solved under the placeholder's
  // scaling. Default false keeps existing callers bit-for-bit; a caller whose
  // matrices change scale between solves (or that relies on ProxQP's
  // infeasibility verdict) should set it.
  bool update_preconditioner{false};
  // ProxQP's KKT backend. Automatic picks PrimalLDLT when constraints outnumber
  // variables, and that backend allocates inside solve() on every active-set
  // change (hundreds of C-level mallocs per solve at 126 vars / 434 rows,
  // #627) and ran ~3× slower there than PrimalDualLDLT. Automatic keeps
  // existing callers unchanged.
  proxsuite::proxqp::DenseBackend dense_backend{proxsuite::proxqp::DenseBackend::Automatic};
  // Threshold of ProxQP's primal-infeasibility test (its own default). The
  // test accepts an APPROXIMATE Farkas certificate — ‖Aᵀδy + Cᵀδz‖ within this
  // fraction of ‖(δy, δz)‖ — so it also fires on feasible problems whose
  // multipliers grow fast (a QP with large linear penalties on elastic
  // variables, #739: PRIMAL_INFEASIBLE on a QP that is feasible by
  // construction; #880: a degenerate stop from
  // rest, and thousands of first solves of a segment MPC). 0 leaves only an
  // EXACT certificate (‖Aᵀδy + Cᵀδz‖ = 0): a QP that is infeasible without one
  // runs to max_iter instead of being reported early — so a caller that sets
  // 0 bounds that time with max_iter (and max_iter_in), chosen against the
  // iterations its converging solves need.
  double eps_primal_inf{1e-4};
  // Callers initialise this struct by designated initialisers, which must
  // follow declaration order: add new fields at the end, never reorder.
  WarmStartMode warm_start{WarmStartMode::kPreviousResult};
  // Before a warm-started solve, zero the previous multiplier z_i of every
  // inequality row that has slack under the NEW QP at the previous x
  // (C_new x_prev strictly inside the bound z_i pointed to, by more than
  // slack_dual_tol). ProxQP's stop test checks only the primal and dual
  // residuals and runs once before the first Newton step, so a stale z_i on a
  // row that has left its bound can pass it at once (0 iterations) and return
  // a point that is not the optimum (#1271). Equality rows (l == u) keep z_i;
  // a row whose bound z_i pointed to is now infinite (or |bound| > 1e9, the
  // caller's inactive padding) has no bound left and always loses z_i, as does
  // a row past this solve's n_ineq. Only after a solve that converged: an
  // infeasibility verdict leaves a certificate direction, not an iterate.
  // Cost: one C·x product per warm-started solve into a buffer preallocated in
  // Init() — no allocation. Does nothing on a cold / first / reset solve (no
  // previous multipliers are used there). A solve that misses (any status but
  // SOLVED) after a clear is run once more from the start as it was, with the
  // outer steps max_iter has left — ProxQP's approximate infeasibility test can
  // fire on the path from the cleared start on a QP that has a solution. Both
  // solves together stay within max_iter outer steps (the worst tick costs one
  // more update()); a first solve that used them all leaves its miss standing.
  // Any miss then starts the next solve from zero (kPreviousResult; the
  // reset-μ mode does so already) — warm-starting from it was measured to
  // fail every later feasible QP.
  // SolveResult::duals_cleared / retried report it. Default false:
  // bit-for-bit as before.
  bool clear_slack_duals{false};
  // Slack threshold of clear_slack_duals, in the caller's row units; > 0.
  double slack_dual_tol{1e-4};
};

// The solver keys of a YAML map over `defaults` — a missing key keeps the
// default: max_iter, max_iter_in, eps_abs, eps_rel, verbose,
// update_preconditioner, dense_backend ("Automatic" | "PrimalDualLDLT" |
// "PrimalLDLT"), eps_primal_inf (≥ 0) and warm_start ("previous_result" |
// "previous_result_reset_mu"), clear_slack_duals (bool) and slack_dual_tol
// (finite, > 0). A node that is not a map, a value that does not
// convert, max_iter / max_iter_in ≤ 0, eps_abs ≤ 0, eps_rel < 0, a non-finite
// tolerance, an unknown backend or warm_start name or a negative eps_primal_inf
// or a non-positive slack_dual_tol throw std::invalid_argument (init time). Used by the WQP
// (`wqp.solver`) and the HQP
// (`hqp.solver_per_level`).
[[nodiscard]] QPSolverConfig ParseQPSolverConfig(const YAML::Node& node,
                                                 const QPSolverConfig& defaults);

// ────────────────────────────────────────────────
// ProxSuite dense QP solver 래핑
//
// - Init() 시 max dimension으로 QP 객체 생성 (1회 할당)
// - Solve() 시 Update() + Solve()로 warm-start 유지
// - compute 경로에서 동적 할당 없음 (ProxSuite 내부 workspace 재사용)
// ────────────────────────────────────────────────
class QPSolverWrapper {
 public:
  QPSolverWrapper() = default;

  // max dimension으로 ProxSuite QP 객체 생성
  void Init(int max_n_vars, int max_n_eq, int max_n_ineq,
            const QPSolverConfig& config = QPSolverConfig{});

  // QP solve (RT-safe: 사전 할당된 workspace만 사용)
  // qp.n_vars, n_eq, n_ineq가 이전 호출과 다르면 내부 re-init
  // 결과는 내부 result_에 저장, reference 반환
  // converged == true 이면 x_opt 는 유한하다. 해가 비유한이면 (예: NaN 이 섞인
  // g) ProxQP 가 SOLVED 를 내도 converged = false 이고 x_opt 는 직전 해를 유지하며,
  // 다음 solve 는 warm start 없이 시작한다 (비유한 해가 이후 solve 를 전부 막지 않게).
  [[nodiscard]] const SolveResult& Solve(const QPData& qp) noexcept;

  // Discard the warm start: the NEXT Solve() begins from x = y = z = 0
  // (kPreviousResult) or from the equality-constrained solution
  // (kPreviousResultResetMu) instead of from the previous solve's iterates,
  // after which warm-starting resumes.
  //
  // Warm starting is the right default for a controller, where consecutive
  // ticks solve almost the same QP. It is WRONG whenever consecutive solves are
  // DIFFERENT problems — an offline sweep, a candidate loop, a map — because
  // then each answer depends on which problem happened to be solved before it,
  // and a solver that is asked the same question twice can give two answers.
  // A catch-pose IK whose offline map and runtime planner must agree is
  // exactly that case, so every candidate starts cold.
  //
  // Only a settings enum changes — no allocation, safe on the RT path. This is
  // the same mechanism the non-finite-iterate guard already uses (#546); this
  // makes it reachable deliberately rather than only as a fault response.
  void ResetWarmStart() noexcept;

  // Multipliers of the LAST Solve(), in the caller's units (ProxQP unscales its
  // results): y for the equality rows A x = b, z for the two-sided rows
  // l ≤ C x ≤ u. Sign convention — ProxQP's stationarity condition
  //
  //   H x + g + Aᵀ y + Cᵀ z = 0,
  //
  // so z_i > 0 on a row active at its UPPER bound, z_i < 0 at its LOWER bound
  // and z_i = 0 on an inactive one (pinned by test_qp_solver_wrapper).
  //
  // Sized to the solver's MAX dimensions (padded rows read 0), references into
  // the solver — no copy, no allocation — and valid until the next Solve().
  // Meaningful only when that Solve() reported converged: a failed solve
  // leaves whatever iterates it stopped at, and a non-finite one leaves NaN.
  // Empty before Init().
  [[nodiscard]] const Eigen::VectorXd& EqualityDual() const noexcept;
  [[nodiscard]] const Eigen::VectorXd& InequalityDual() const noexcept;

  // The primal iterate the LAST Solve() stopped at, in the caller's units —
  // SolveResult::x_opt only on a converged solve, the failed iterate (or NaN)
  // otherwise; after an infeasibility verdict (status 2 or 4) ProxQP leaves its
  // certificate direction here, not an iterate. Same sizing and lifetime as
  // the duals.
  [[nodiscard]] const Eigen::VectorXd& Primal() const noexcept;

  // 설정 변경 (non-RT)
  void SetMaxIter(int iter) noexcept;
  void SetEpsAbs(double eps) noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }

 private:
  std::unique_ptr<proxsuite::proxqp::dense::QP<double>> qp_;
  SolveResult result_;
  QPSolverConfig config_;
  bool initialized_{false};
  int max_n_vars_{0};
  int max_n_eq_{0};
  int max_n_ineq_{0};
  // kPreviousResultResetMu: the next Solve() starts from the equality-
  // constrained solution (no previous solve, a miss, or ResetWarmStart()).
  bool cold_next_{true};
  // A Solve() has run since Init(): there are iterates to start from.
  bool solved_once_{false};

  // Persistent inequality placeholder, allocated once in Init() and reused for
  // (a) the init model and (b) any Solve() tick with zero active inequality rows.
  // c_seed_ is non-zero but inactive (l_inf_ = -inf, u_inf_ = +inf), so
  // ProxSuite's Debug-only assert(model.is_valid) never sees an all-zero C with
  // n_in > 0 at either init or update. Inert in NDEBUG/production builds.
  Eigen::MatrixXd c_seed_;
  Eigen::VectorXd l_inf_;
  Eigen::VectorXd u_inf_;
  // Row-major copies of this Solve()'s H / A / C (max dims, allocated in
  // Init()). ProxQP takes its matrices as row-major Refs, so a column-major
  // argument makes Eigen build a heap temporary per matrix at the call (RT-1).
  using RowMatrixXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  RowMatrixXd h_rm_;
  RowMatrixXd a_rm_;
  RowMatrixXd c_rm_;
  // C·x_prev scratch of clear_slack_duals (max_n_ineq, allocated in Init()).
  Eigen::VectorXd cx_buf_;
  // The start (iterates, ρ, μ_eq, 1/μ_eq, μ_in, 1/μ_in, ν) a clear replaced —
  // restored for the one retry after a miss (allocated in Init()).
  Eigen::VectorXd start_x_;
  Eigen::VectorXd start_y_;
  Eigen::VectorXd start_z_;
  std::array<double, 6> start_info_{};
  // What the dual accessors return before Init() (never resized).
  Eigen::VectorXd no_dual_;
};

}  // namespace rtc::tsid
