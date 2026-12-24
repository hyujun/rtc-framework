#include "rtc_tsid/solver/qp_solver_wrapper.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace rtc::tsid {

QPSolverConfig ParseQPSolverConfig(const YAML::Node& node, const QPSolverConfig& defaults) {
  QPSolverConfig c = defaults;
  if (!node.IsDefined() || node.IsNull()) {
    return c;
  }
  if (!node.IsMap()) {
    throw std::invalid_argument("solver: must be a map of keys");
  }
  // Read every key first (a present key must convert — a typo is an error,
  // not the default), then validate the whole config once.
  auto read = [&node](const char* key, auto& out) {
    if (node[key]) {
      out = node[key].as<std::remove_reference_t<decltype(out)>>();
    }
  };
  read("max_iter", c.max_iter);
  read("max_iter_in", c.max_iter_in);
  read("eps_abs", c.eps_abs);
  read("eps_rel", c.eps_rel);
  read("verbose", c.verbose);
  read("update_preconditioner", c.update_preconditioner);
  read("eps_primal_inf", c.eps_primal_inf);
  read("clear_slack_duals", c.clear_slack_duals);
  read("slack_dual_tol", c.slack_dual_tol);
  std::string backend;
  read("dense_backend", backend);
  std::string warm_start;
  read("warm_start", warm_start);

  if (c.max_iter <= 0 || c.max_iter_in <= 0) {
    throw std::invalid_argument("solver.max_iter / max_iter_in must be > 0");
  }
  if (!(std::isfinite(c.eps_abs) && c.eps_abs > 0.0) ||
      !(std::isfinite(c.eps_rel) && c.eps_rel >= 0.0)) {
    throw std::invalid_argument("solver.eps_abs must be > 0 and eps_rel >= 0 (finite)");
  }
  if (!(std::isfinite(c.eps_primal_inf) && c.eps_primal_inf >= 0.0)) {
    throw std::invalid_argument("solver.eps_primal_inf must be finite and >= 0");
  }
  if (!(std::isfinite(c.slack_dual_tol) && c.slack_dual_tol > 0.0)) {
    throw std::invalid_argument("solver.slack_dual_tol must be finite and > 0");
  }
  if (!backend.empty()) {
    if (backend == "Automatic") {
      c.dense_backend = proxsuite::proxqp::DenseBackend::Automatic;
    } else if (backend == "PrimalDualLDLT") {
      c.dense_backend = proxsuite::proxqp::DenseBackend::PrimalDualLDLT;
    } else if (backend == "PrimalLDLT") {
      c.dense_backend = proxsuite::proxqp::DenseBackend::PrimalLDLT;
    } else {
      throw std::invalid_argument("solver.dense_backend: unknown backend '" + backend +
                                  "' (Automatic | PrimalDualLDLT | PrimalLDLT)");
    }
  }
  if (node["warm_start"]) {
    if (warm_start == "previous_result") {
      c.warm_start = WarmStartMode::kPreviousResult;
    } else if (warm_start == "previous_result_reset_mu") {
      c.warm_start = WarmStartMode::kPreviousResultResetMu;
    } else {
      throw std::invalid_argument("solver.warm_start: unknown mode '" + warm_start +
                                  "' (previous_result | previous_result_reset_mu)");
    }
  }
  return c;
}

void QPSolverWrapper::Init(int max_n_vars, int max_n_eq, int max_n_ineq,
                           const QPSolverConfig& config) {
  config_ = config;
  max_n_vars_ = max_n_vars;
  max_n_eq_ = max_n_eq;
  max_n_ineq_ = max_n_ineq;

  // ProxSuite dense QP 객체 — max dimension으로 1회만 할당.
  // 이후 Solve() 는 update() 만 호출하므로 wrapper 자신은 RT path 에서 할당하지 않는다.
  // ProxQP 는 update()/solve() 안에서 C 수준 할당을 한다 — 기록된 RT-1 위반이다
  // (agent_docs/invariants.md §RT Path, #654).
  qp_ = std::make_unique<proxsuite::proxqp::dense::QP<double>>(
      max_n_vars, max_n_eq, max_n_ineq, false, proxsuite::proxqp::HessianType::Dense,
      config_.dense_backend);

  // Solver 설정
  qp_->settings.eps_abs = config_.eps_abs;
  qp_->settings.eps_rel = config_.eps_rel;
  qp_->settings.max_iter = config_.max_iter;
  // Bound inner Newton iterations so an infeasible/degenerate QP fails fast
  // instead of grinding for 0.5–1.4 s at the RT tick (ProxQP default = 1500).
  qp_->settings.max_iter_in = config_.max_iter_in;
  qp_->settings.eps_primal_inf = config_.eps_primal_inf;
  qp_->settings.verbose = config_.verbose;
  qp_->settings.compute_timings = false;

  // 첫 호출은 equality-constrained initial guess (warm-start 데이터 없음)
  qp_->settings.initial_guess =
      proxsuite::proxqp::InitialGuessStatus::EQUALITY_CONSTRAINED_INITIAL_GUESS;

  // 결과 버퍼 pre-allocate
  result_.Init(max_n_vars);

  // Persistent inactive inequality placeholder. ProxSuite's Debug-only
  // assert(model.is_valid(...)) rejects an all-zero C when n_in > 0 (helpers.hpp →
  // model.hpp "C is zero, while n_in != 0"), at BOTH init and update. Seed each
  // placeholder row with one entry so c_seed_ is non-zero, while l_inf_/u_inf_ keep
  // every row inactive (±inf) — so the constraints never bind. Reused by Solve()
  // for any tick with zero active inequality rows. Inert under NDEBUG/production,
  // where is_valid is never called; the first real Solve() supplies the actual C.
  c_seed_ = Eigen::MatrixXd::Zero(max_n_ineq, max_n_vars);
  if (max_n_vars > 0) {
    for (int i = 0; i < max_n_ineq; ++i) {
      c_seed_(i, i % max_n_vars) = 1.0;
    }
  }
  l_inf_ = Eigen::VectorXd::Constant(max_n_ineq, -std::numeric_limits<double>::infinity());
  u_inf_ = Eigen::VectorXd::Constant(max_n_ineq, std::numeric_limits<double>::infinity());
  h_rm_ = RowMatrixXd::Zero(max_n_vars, max_n_vars);
  a_rm_ = RowMatrixXd::Zero(max_n_eq, max_n_vars);
  c_rm_ = RowMatrixXd::Zero(max_n_ineq, max_n_vars);
  cx_buf_ = Eigen::VectorXd::Zero(max_n_ineq);
  start_x_ = Eigen::VectorXd::Zero(max_n_vars);
  start_y_ = Eigen::VectorXd::Zero(max_n_eq);
  start_z_ = Eigen::VectorXd::Zero(max_n_ineq);

  // Max-dim 자명 QP 로 초기화: H=I·1e-8 (PD), g=0, A=0, b=0, C=c_seed_ (inactive).
  // 이후 Solve() 는 같은 dim 으로 update() 만 호출.
  Eigen::MatrixXd H0 = Eigen::MatrixXd::Identity(max_n_vars, max_n_vars) * 1e-8;
  Eigen::VectorXd g0 = Eigen::VectorXd::Zero(max_n_vars);
  Eigen::MatrixXd A0 = Eigen::MatrixXd::Zero(max_n_eq, max_n_vars);
  Eigen::VectorXd b0 = Eigen::VectorXd::Zero(max_n_eq);

  if (max_n_eq > 0 && max_n_ineq > 0) {
    qp_->init(H0, g0, A0, b0, c_seed_, l_inf_, u_inf_);
  } else if (max_n_eq > 0) {
    qp_->init(H0, g0, A0, b0, std::nullopt, std::nullopt, std::nullopt);
  } else if (max_n_ineq > 0) {
    qp_->init(H0, g0, std::nullopt, std::nullopt, c_seed_, l_inf_, u_inf_);
  } else {
    qp_->init(H0, g0, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt);
  }

  // 이후 모든 Solve() 호출은 warm-start (kPreviousResultResetMu: Solve() 가 매번
  // 정한다, 첫 solve 는 equality-constrained).
  qp_->settings.initial_guess =
      proxsuite::proxqp::InitialGuessStatus::WARM_START_WITH_PREVIOUS_RESULT;
  cold_next_ = true;
  solved_once_ = false;

  initialized_ = true;
}

const SolveResult& QPSolverWrapper::Solve(const QPData& qp) noexcept {
  if (!initialized_) {
    result_.MarkNotSolved(-1);
    return result_;
  }
  using proxsuite::proxqp::InitialGuessStatus;
  const bool reset_mu = config_.warm_start == WarmStartMode::kPreviousResultResetMu;
  // ProxQP reads the start mode in update() (its setup keeps or clears the
  // previous iterates there), so it is chosen before update().
  if (reset_mu) {
    qp_->settings.initial_guess = cold_next_
                                      ? InitialGuessStatus::EQUALITY_CONSTRAINED_INITIAL_GUESS
                                      : InitialGuessStatus::COLD_START_WITH_PREVIOUS_RESULT;
  }
  // The previous solve's outcome, read before this one overwrites it.
  const bool previous_converged = result_.converged;
  result_.warm_started =
      solved_once_ &&
      (qp_->settings.initial_guess == InitialGuessStatus::WARM_START_WITH_PREVIOUS_RESULT ||
       qp_->settings.initial_guess == InitialGuessStatus::COLD_START_WITH_PREVIOUS_RESULT);
  solved_once_ = true;

  const auto t_start = std::chrono::steady_clock::now();

  // RT-safe: max-dim QP 를 1회만 alloc 했으므로 항상 update() 만 호출.
  // Caller (WQPFormulation) 는 qp.H/A/C 를 max_n_vars × max_n_vars 등으로 pre-size 하고,
  // active 영역만 채우고 inactive 는 zero / l=-inf / u=+inf 로 패딩한다.
  // n_vars / n_eq / n_ineq 필드는 결과 추출 시에만 사용 (solver dim 은 항상 max).
  const int n = max_n_vars_;
  const int n_eq = max_n_eq_;
  const int n_ineq = max_n_ineq_;

  auto g_view = qp.g.head(n);

  // When the caller has no active inequality rows (qp.n_ineq == 0) the padded C
  // block is all-zero, which ProxSuite's Debug-only assert(model.is_valid) rejects
  // ("C is zero, while n_in != 0"). Substitute the persistent inactive placeholder
  // (c_seed_ non-zero, l_inf_/u_inf_ = ±inf) so the constraint stays inactive and
  // the assert is satisfied. Real ticks (qp.n_ineq > 0) keep the caller's C/l/u
  // unchanged; NDEBUG/production never trips the assert. Refs only — no allocation.
  const bool ineq_degenerate = (n_ineq > 0) && (qp.n_ineq <= 0);
  const Eigen::MatrixXd& C_src = ineq_degenerate ? c_seed_ : qp.C;
  const Eigen::VectorXd& l_src = ineq_degenerate ? l_inf_ : qp.l;
  const Eigen::VectorXd& u_src = ineq_degenerate ? u_inf_ : qp.u;

  // Into the preallocated row-major buffers: same coefficients, no temporary
  // (reason on the members). The destinations already have these sizes.
  h_rm_ = qp.H.topLeftCorner(n, n);
  if (n_eq > 0) {
    a_rm_ = qp.A.topLeftCorner(n_eq, n);
  }
  if (n_ineq > 0) {
    c_rm_ = C_src.topLeftCorner(n_ineq, n);
  }

  const auto update_and_solve = [&]() {
    if (n_eq > 0 && n_ineq > 0) {
      qp_->update(h_rm_, g_view, a_rm_, qp.b.head(n_eq), c_rm_, l_src.head(n_ineq),
                  u_src.head(n_ineq), config_.update_preconditioner);
    } else if (n_eq > 0) {
      qp_->update(h_rm_, g_view, a_rm_, qp.b.head(n_eq), std::nullopt, std::nullopt, std::nullopt,
                  config_.update_preconditioner);
    } else if (n_ineq > 0) {
      qp_->update(h_rm_, g_view, std::nullopt, std::nullopt, c_rm_, l_src.head(n_ineq),
                  u_src.head(n_ineq), config_.update_preconditioner);
    } else {
      qp_->update(h_rm_, g_view, std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                  std::nullopt, config_.update_preconditioner);
    }
    qp_->solve();
  };

  // clear_slack_duals (#1271): drop the previous multipliers the NEW bounds
  // leave with slack, before update() — ProxQP's residual test would otherwise
  // accept them at iteration 0. Allocation-free: GEMV into cx_buf_, the start
  // saved into preallocated buffers. Only after a solve that converged: a miss
  // leaves an iterate the slack test cannot read (an infeasibility verdict
  // leaves the certificate direction in x, z), and the start is then the
  // default one.
  int duals_cleared = 0;
  if (config_.clear_slack_duals && result_.warm_started && previous_converged) {
    const auto clear = [&](int i) {
      if (duals_cleared == 0) {
        // The start as it was, for the retry below.
        start_x_ = qp_->results.x;
        start_y_ = qp_->results.y;
        start_z_ = qp_->results.z;
        start_info_ = {qp_->results.info.rho,       qp_->results.info.mu_eq,
                       qp_->results.info.mu_eq_inv, qp_->results.info.mu_in,
                       qp_->results.info.mu_in_inv, qp_->results.info.nu};
      }
      ++duals_cleared;
      qp_->results.z(i) = 0.0;
    };
    const int real_rows = ineq_degenerate ? 0 : std::min(qp.n_ineq, n_ineq);
    if (real_rows > 0) {
      cx_buf_.head(real_rows).noalias() =
          C_src.topLeftCorner(real_rows, n) * qp_->results.x.head(n);
    }
    for (int i = 0; i < real_rows; ++i) {
      const double zi = qp_->results.z(i);
      if (zi == 0.0 || l_src(i) == u_src(i)) {
        continue;
      }
      const double bound = zi > 0.0 ? u_src(i) : l_src(i);
      const double slack = (!std::isfinite(bound) || std::abs(bound) > 1e9)
                               ? std::numeric_limits<double>::infinity()
                               : (zi > 0.0 ? u_src(i) - cx_buf_(i) : cx_buf_(i) - l_src(i));
      if (slack > config_.slack_dual_tol) {
        clear(i);
      }
    }
    // Rows past the caller's n_ineq this tick are inactive padding (±inf
    // bounds): a multiplier left there from a tick that used them is stale.
    for (int i = real_rows; i < n_ineq; ++i) {
      if (qp_->results.z(i) != 0.0) {
        clear(i);
      }
    }
  }

  update_and_solve();

  // A start with cleared multipliers must not cost a tick the unchanged start
  // solves: ProxQP's approximate infeasibility test (eps_primal_inf) can fire
  // on the path from the cleared start on a QP that has a solution. On a miss
  // after a clear, solve once more from the start as it was, within what is
  // left of max_iter (the outer steps of both solves stay within the cap, so
  // the worst tick is one more update() — not a second full budget); with
  // none left the miss stands.
  const int first_iter = static_cast<int>(qp_->results.info.iter);
  const int first_outer = static_cast<int>(qp_->results.info.iter_ext);
  const int outer_left = config_.max_iter - first_outer;
  result_.duals_cleared = duals_cleared;
  result_.retried = false;
  if (duals_cleared > 0 && outer_left > 0 &&
      qp_->results.info.status != proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED) {
    qp_->results.x = start_x_;
    qp_->results.y = start_y_;
    qp_->results.z = start_z_;
    qp_->results.info.rho = start_info_[0];
    qp_->results.info.mu_eq = start_info_[1];
    qp_->results.info.mu_eq_inv = start_info_[2];
    qp_->results.info.mu_in = start_info_[3];
    qp_->results.info.mu_in_inv = start_info_[4];
    qp_->results.info.nu = start_info_[5];
    qp_->settings.max_iter = outer_left;
    update_and_solve();
    qp_->settings.max_iter = config_.max_iter;
    result_.retried = true;
  }

  // Non-finite iterates (e.g. a NaN task reference reaching g). ProxQP still
  // reports PROXQP_SOLVED in that case — every residual comparison against NaN
  // is false, so its convergence test passes — and the caller received
  // converged = true with a NaN x_opt. Worse, every Solve() warm-starts from the
  // previous iterates, so every later (finite) solve started from NaN and
  // failed too: one bad tick latched the caller's QP off for good. Treat
  // non-finite iterates as a failed solve and start the next solve without an
  // initial guess; the first finite result restores warm-starting. A failed
  // solve with finite iterates (max_iter hit) keeps warm-starting, as before.
  // Only a settings enum changes — no allocation.
  const bool iterates_finite =
      qp_->results.x.allFinite() && qp_->results.y.allFinite() && qp_->results.z.allFinite();
  // 결과 추출 — caller 가 알려준 active dim (qp.n_vars) 만큼만 읽음
  result_.converged = iterates_finite && (qp_->results.info.status ==
                                          proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED);
  if (!reset_mu) {
    // With clear_slack_duals a miss also starts the next solve from zero: the
    // iterate a miss from a cleared start leaves (or an infeasibility
    // certificate) is no start, and warm-starting from it was measured to make
    // every later feasible QP fail (#1271 review).
    const bool warm_next = iterates_finite && (result_.converged || !config_.clear_slack_duals);
    qp_->settings.initial_guess = warm_next ? InitialGuessStatus::WARM_START_WITH_PREVIOUS_RESULT
                                            : InitialGuessStatus::NO_INITIAL_GUESS;
  }

  // kPreviousResultResetMu: a miss (non-finite, MAX_ITER, an infeasibility
  // verdict) leaves no iterate worth starting from.
  cold_next_ = !result_.converged;
  result_.status = static_cast<int>(qp_->results.info.status);
  result_.non_finite = !iterates_finite;
  result_.iterations =
      static_cast<int>(qp_->results.info.iter) + (result_.retried ? first_iter : 0);
  result_.outer_iterations =
      static_cast<int>(qp_->results.info.iter_ext) + (result_.retried ? first_outer : 0);
  // An infeasibility verdict replaces x, y, z with the certificate direction
  // after the residuals were taken: they describe no returned iterate.
  const bool certificate =
      qp_->results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE ||
      qp_->results.info.status == proxsuite::proxqp::QPSolverOutput::PROXQP_DUAL_INFEASIBLE;
  result_.pri_res =
      certificate ? std::numeric_limits<double>::quiet_NaN() : qp_->results.info.pri_res;
  result_.dua_res =
      certificate ? std::numeric_limits<double>::quiet_NaN() : qp_->results.info.dua_res;

  const int active_n = (qp.n_vars > 0 && qp.n_vars <= n) ? qp.n_vars : n;
  if (result_.converged) {
    result_.x_opt.head(active_n) = qp_->results.x.head(active_n);
  }

  const auto t_end = std::chrono::steady_clock::now();
  result_.solve_time_us = std::chrono::duration<double, std::micro>(t_end - t_start).count();

  return result_;
}

const Eigen::VectorXd& QPSolverWrapper::EqualityDual() const noexcept {
  return qp_ ? qp_->results.y : no_dual_;
}

const Eigen::VectorXd& QPSolverWrapper::InequalityDual() const noexcept {
  return qp_ ? qp_->results.z : no_dual_;
}

const Eigen::VectorXd& QPSolverWrapper::Primal() const noexcept {
  return qp_ ? qp_->results.x : no_dual_;
}

void QPSolverWrapper::ResetWarmStart() noexcept {
  cold_next_ = true;
  if (qp_ && config_.warm_start == WarmStartMode::kPreviousResult) {
    qp_->settings.initial_guess = proxsuite::proxqp::InitialGuessStatus::NO_INITIAL_GUESS;
  }
}

void QPSolverWrapper::SetMaxIter(int iter) noexcept {
  config_.max_iter = iter;
  if (qp_) {
    qp_->settings.max_iter = iter;
  }
}

void QPSolverWrapper::SetEpsAbs(double eps) noexcept {
  config_.eps_abs = eps;
  if (qp_) {
    qp_->settings.eps_abs = eps;
  }
}

}  // namespace rtc::tsid
