#include "rtc_tsid/formulation/wqp_formulation.hpp"

#include "row_residual.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rtc::tsid {

void WQPFormulation::Init(const pinocchio::Model& /*model*/, const RobotModelInfo& robot_info,
                          const ContactManagerConfig& contact_cfg, const YAML::Node& config) {
  nv_ = robot_info.nv;
  max_n_vars_ = nv_ + contact_cfg.max_contact_vars;
  contact_cfg_ = contact_cfg;

  // QP rows = Σ MaxEqDim / MaxIneqDim of the constraints added after Init;
  // AddConstraint grows them and re-sizes the QP (init only).
  max_n_eq_ = 0;
  max_n_ineq_ = 0;

  // Solver config — kept for the re-size in AddConstraint.
  solver_cfg_ = QPSolverConfig{};  // max_iter 20 · max_iter_in 100, as before
  if (config && config["wqp"] && config["wqp"]["solver"]) {
    solver_cfg_ = ParseQPSolverConfig(config["wqp"]["solver"], solver_cfg_);
  }
  ResizeQp();

  // Result buffer
  result_.Init(max_n_vars_);

  // Workspace — will be sized on first add_task, or use max_n_vars as default
  max_residual_dim_ = max_n_vars_;
  J_workspace_.setZero(max_residual_dim_, max_n_vars_);
  r_workspace_.setZero(max_residual_dim_);
}

void WQPFormulation::AddTask(std::unique_ptr<TaskBase> task) {
  const int rdim = task->ResidualDim();
  if (rdim > max_residual_dim_) {
    max_residual_dim_ = rdim;
    J_workspace_.setZero(max_residual_dim_, max_n_vars_);
    r_workspace_.setZero(max_residual_dim_);
  }
  tasks_.push_back(std::move(task));
}

void WQPFormulation::AddConstraint(std::unique_ptr<ConstraintBase> constraint) {
  max_n_eq_ += std::max(0, constraint->MaxEqDim(contact_cfg_));
  max_n_ineq_ += std::max(0, constraint->MaxIneqDim(contact_cfg_));
  if (constraint->Name() == "eom") {
    eom_ = constraint.get();
  }
  constraints_.push_back(std::move(constraint));
  ineq_rows_.emplace_back(0, 0);
  ResizeQp();
}

void WQPFormulation::ResizeQp() {
  // A new solver object: also drops the warm start, which is init-time only.
  qp_data_.Init(max_n_vars_, max_n_eq_, max_n_ineq_);
  qp_solver_.Init(max_n_vars_, max_n_eq_, max_n_ineq_, solver_cfg_);
}

TaskBase* WQPFormulation::GetTask(std::string_view name) {
  for (auto& t : tasks_) {
    if (t->Name() == name)
      return t.get();
  }
  return nullptr;
}

ConstraintBase* WQPFormulation::GetConstraint(std::string_view name) {
  for (auto& c : constraints_) {
    if (c->Name() == name)
      return c.get();
  }
  return nullptr;
}

std::pair<int, int> WQPFormulation::IneqRowsForTesting(std::string_view name) const noexcept {
  for (std::size_t k = 0; k < constraints_.size() && k < ineq_rows_.size(); ++k) {
    if (constraints_[k]->Name() == name) {
      return ineq_rows_[k];
    }
  }
  return {0, 0};
}

void WQPFormulation::ApplyPreset(const PhasePreset& preset) noexcept {
  for (const auto& tp : preset.task_presets) {
    if (auto* t = GetTask(tp.task_name)) {
      t->SetActive(tp.active);
      t->SetWeight(tp.weight);
      t->SetPriority(tp.priority);
    }
  }
  for (const auto& cp : preset.constraint_presets) {
    if (auto* c = GetConstraint(cp.constraint_name)) {
      c->SetActive(cp.active);
    }
  }
}

const SolveResult& WQPFormulation::Solve(const PinocchioCache& cache, const ControlReference& ref,
                                         const ContactState& contacts,
                                         const RobotModelInfo& robot_info) noexcept {
  // Stage A-5a + RT-safety: fully fixed-dim QP. n_vars = max_n_vars_,
  // n_eq = max_n_eq_, n_ineq = max_n_ineq_ — solver dim 은 변하지 않는다.
  // Inactive task/constraint 는 zero row + (-inf, +inf) bound 로 패딩되어
  // trivially feasible 하게 처리된다. 이로써 QPSolverWrapper 는 매 tick
  // update() 만 호출하면 되고 RT path 에서 heap (re)alloc 이 발생하지 않는다.
  const int n_vars = max_n_vars_;

  // ── Cost: H, g ──
  auto H = qp_data_.H.topLeftCorner(n_vars, n_vars);
  auto g_vec = qp_data_.g.head(n_vars);
  H.setZero();
  g_vec.setZero();

  bool cost_non_finite = false;
  for (const auto& task : tasks_) {
    if (!task->IsActive())
      continue;
    // Size the task for this tick's contacts before anything reads its
    // dimension (TaskBase::UpdateResidualDim, #1040).
    task->UpdateResidualDim(contacts);

    // A task that can add its cost without the dense J does (bit-identical,
    // TaskBase::AccumulateCost); the others take the products below.
    const double w = task->Weight();
    if (task->AccumulateCost(cache, ref, contacts, n_vars, w, H, g_vec)) {
      // A shortcut that wrote no row (no active contact) leaves no trace of a
      // non-finite weight; the products would have (w × 0) wherever the task
      // had a row.
      cost_non_finite = cost_non_finite || !std::isfinite(w);
      continue;
    }

    const int rdim = task->ResidualDim();
    auto J_view = J_workspace_.topLeftCorner(rdim, n_vars);
    auto r_view = r_workspace_.head(rdim);
    J_view.setZero();
    r_view.setZero();

    task->ComputeResidual(cache, ref, contacts, n_vars, J_view, r_view);

    H.noalias() += w * J_view.transpose() * J_view;
    g_vec.noalias() -= w * J_view.transpose() * r_view;
  }

  // A non-finite reference, weight or activation made every entry of g NaN
  // when all tasks went through the products (0 × NaN), and the solver's
  // iterates then went non-finite: the tick was refused. A shortcut leaves it
  // in its own columns (a weight on a task without rows leaves nothing at
  // all), where ProxQP can return its previous iterate as solved — so it is
  // spread here, and the check before the solve refuses the tick.
  if (cost_non_finite || !g_vec.allFinite()) {
    g_vec.setConstant(std::numeric_limits<double>::quiet_NaN());
  }

  // Small regularization for numerical stability
  for (int i = 0; i < n_vars; ++i) {
    H(i, i) += 1e-8;
  }

  // ── Equality constraints: A, b (zero-padded to max_n_eq_) ──
  // Inactive 또는 active 영역 밖은 0 = 0 자명식.
  qp_data_.A.topLeftCorner(max_n_eq_, n_vars).setZero();
  qp_data_.b.head(max_n_eq_).setZero();

  // A constraint whose rows do not fit (its EqDim / IneqDim above the
  // MaxEqDim / MaxIneqDim it reported) is skipped and counted; the QP is then
  // not solved — one without those rows is not the problem the caller posed.
  int rows_dropped = 0;
  int n_eq_used = 0;
  eom_dim_ = 0;
  for (const auto& con : constraints_) {
    if (!con->IsActive())
      continue;
    const int ed = con->EqDim(contacts);
    if (ed <= 0)
      continue;
    if (n_eq_used + ed > max_n_eq_) {
      rows_dropped += ed;
      continue;
    }

    auto A_view = qp_data_.A.block(n_eq_used, 0, ed, n_vars);
    auto b_view = qp_data_.b.segment(n_eq_used, ed);
    con->ComputeEquality(cache, contacts, robot_info, n_vars, A_view, b_view);
    if (con.get() == eom_) {
      eom_row_ = n_eq_used;
      eom_dim_ = ed;
    }
    n_eq_used += ed;
  }

  // ── Inequality constraints: C, l, u (padded to max_n_ineq_) ──
  // Active 영역 밖은 C=0, l=-inf, u=+inf (trivially feasible).
  qp_data_.C.topLeftCorner(max_n_ineq_, n_vars).setZero();
  qp_data_.l.head(max_n_ineq_).setConstant(-std::numeric_limits<double>::infinity());
  qp_data_.u.head(max_n_ineq_).setConstant(std::numeric_limits<double>::infinity());

  int n_ineq_used = 0;
  for (std::size_t k = 0; k < constraints_.size(); ++k) {
    const auto& con = constraints_[k];
    ineq_rows_[k] = {0, 0};
    if (!con->IsActive())
      continue;
    const int id = con->IneqDim(contacts);
    if (id <= 0)
      continue;
    if (n_ineq_used + id > max_n_ineq_) {
      rows_dropped += id;
      continue;
    }

    auto C_view = qp_data_.C.block(n_ineq_used, 0, id, n_vars);
    auto l_view = qp_data_.l.segment(n_ineq_used, id);
    auto u_view = qp_data_.u.segment(n_ineq_used, id);
    // ComputeInequality 가 l/u 를 덮어쓰므로 padding 의미는 active 영역 밖에서만 유효.
    con->ComputeInequality(cache, contacts, robot_info, n_vars, C_view, l_view, u_view);
    ineq_rows_[k] = {n_ineq_used, id};
    n_ineq_used += id;
  }

  // n_vars / n_eq / n_ineq 는 caller (테스트·로깅) 가 active dim 을 알 수 있도록 기록만.
  // QPSolverWrapper 는 max_n_* 로 고정해 호출한다.
  qp_data_.n_vars = n_vars;
  qp_data_.n_eq = n_eq_used;
  qp_data_.n_ineq = n_ineq_used;
  result_.n_eq_used = n_eq_used;
  result_.n_ineq_used = n_ineq_used;
  result_.rows_dropped = rows_dropped;

  if (rows_dropped > 0) {
    result_.MarkNotSolved(kRowBudgetExceeded);
    return result_;
  }

  // A QP whose vectors are not finite is refused here. Handed to ProxQP it
  // runs to the iteration caps (every residual test against NaN fails) before
  // its iterates come back non-finite — max_iter × max_iter_in inner
  // iterations on the tick that is already lost. The next solve starts without
  // the previous iterates, as it did after that miss.
  //
  // Only g, b, l and u are read (a few hundred values; H, A and C are ten
  // times that, measured at 3 % of a tick). A non-finite reference, weight or
  // activation reaches g (above), a non-finite state reaches g through the
  // task residuals, b through the bias force and l / u through the limit rows.
  // One that reaches a matrix alone is still the solver's to report. A bound
  // may be its own side's "no bound" (l = −inf, u = +inf) and nothing else
  // that is not finite: the comparisons below are false for a NaN too.
  constexpr double kInf = std::numeric_limits<double>::infinity();
  if (!g_vec.allFinite() || !qp_data_.b.head(max_n_eq_).allFinite() ||
      !(qp_data_.l.head(max_n_ineq_).array() < kInf).all() ||
      !(qp_data_.u.head(max_n_ineq_).array() > -kInf).all()) {
    qp_solver_.ResetWarmStart();
    result_.MarkNotSolved(kNonFiniteProblem);
    result_.non_finite = true;
    return result_;
  }

  // ── Solve ──
  const auto& solver_result = qp_solver_.Solve(qp_data_);

  result_.x_opt.head(n_vars) = solver_result.x_opt.head(n_vars);
  result_.converged = solver_result.converged;
  result_.status = solver_result.status;
  result_.non_finite = solver_result.non_finite;
  result_.solve_time_us = solver_result.solve_time_us;
  result_.iterations = solver_result.iterations;
  result_.outer_iterations = solver_result.outer_iterations;
  result_.warm_started = solver_result.warm_started;
  result_.pri_res = solver_result.pri_res;
  result_.dua_res = solver_result.dua_res;
  result_.eom_residual_inf =
      std::isnan(solver_result.pri_res)
          ? std::numeric_limits<double>::quiet_NaN()
          : EqualityRowResidualInf(qp_data_, eom_row_, eom_dim_, qp_solver_.Primal());
  result_.levels_solved = 1;

  return result_;
}

void WQPFormulation::Reset() noexcept {
  for (const auto& con : constraints_) {
    con->Reset();
  }
  qp_solver_.ResetWarmStart();
}

void WQPFormulation::OnTorqueApplied(const Eigen::VectorXd& tau) noexcept {
  for (const auto& con : constraints_) {
    con->OnTorqueApplied(tau);
  }
}

void WQPFormulation::AccumulateSlack(const ContactState& contacts,
                                     WbcMargins& margins) const noexcept {
  const QPData& qp = qp_data_;
  for (std::size_t k = 0; k < constraints_.size() && k < ineq_rows_.size(); ++k) {
    const auto [row, dim] = ineq_rows_[k];
    if (dim <= 0) {
      continue;
    }
    constraints_[k]->MinSlack(contacts, qp.C.middleRows(row, dim), qp.l.segment(row, dim),
                              qp.u.segment(row, dim), result_.x_opt, margins);
  }
  margins.eom_residual_inf = EqualityRowResidualInf(qp, eom_row_, eom_dim_, result_.x_opt);
}

}  // namespace rtc::tsid
