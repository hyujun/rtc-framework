#include "rtc_tsid/tasks/force_task.hpp"

#include <cmath>

namespace rtc::tsid {

void ForceTask::Init(const pinocchio::Model& /*model*/, const RobotModelInfo& robot_info,
                     PinocchioCache& /*cache*/, const YAML::Node& task_config) {
  nv_ = robot_info.nv;

  // Weight / priority
  if (task_config && task_config["weight"]) {
    weight_ = task_config["weight"].as<double>();
  }
  if (task_config && task_config["priority"]) {
    priority_ = task_config["priority"].as<int>();
  }

  // max_contact_vars는 set_contact_manager 후에 결정
  // 여기서는 0으로 초기화, set_contact_manager 호출 시 재할당
  max_contact_vars_ = 0;
  current_residual_dim_ = 0;
  lambda_des_.resize(0);
  has_local_ref_ = false;
}

void ForceTask::UpdateResidualDim(const ContactState& contacts) noexcept {
  // Unwired, the task writes no row (ComputeResidual returns first): 0 rows.
  current_residual_dim_ = manager_ ? contacts.active_contact_vars : 0;
}

void ForceTask::ComputeResidual(const PinocchioCache& /*cache*/, const ControlReference& ref,
                                const ContactState& contacts, int /*n_vars*/,
                                Eigen::Ref<Eigen::MatrixXd> J_block,
                                Eigen::Ref<Eigen::VectorXd> r_block) noexcept {
  if (!manager_)
    return;

  // active contact에 따라 residual dim 갱신 (formulation 이 먼저 부른
  // UpdateResidualDim 과 같은 값 — task 를 직접 부르는 caller 용)
  UpdateResidualDim(contacts);
  if (current_residual_dim_ == 0)
    return;

  // reference 선택: local이 설정됐으면 local, 아니면 ControlReference
  const auto& lambda_ref = has_local_ref_ ? lambda_des_ : ref.lambda_des;

  // Stage A-5a: fixed-dim QP — λ column position is the contact's index slot
  // (offset_in_z), not the i-th active contact. Inactive contacts are
  // skipped over (no row contribution) but the column offset still advances
  // so active contacts land on stable QP variable indices.
  int row = 0;
  int lambda_offset_in_z = nv_;
  int lambda_offset_in_ref = 0;

  for (size_t i = 0; i < contacts.contacts.size(); ++i) {
    const int cdim = manager_->contacts[i].contact_dim;

    if (!contacts.contacts[i].active) {
      lambda_offset_in_z += cdim;
      lambda_offset_in_ref += cdim;
      continue;
    }

    // Stage A-5b: sqrt(s_i) cost scaling. Cost = w·‖J_i·z - r_i‖² becomes
    // w·s_i·‖J_i·z - r_i‖² by multiplying both J and r blocks by √s_i.
    // s_i=1 (default) is byte-identical to pre-A-5b behaviour.
    const double sqrt_s = std::sqrt(contacts.contacts[i].activation);

    // J_block: λ_i 열에 Identity (×√s)
    for (int d = 0; d < cdim; ++d) {
      J_block(row + d, lambda_offset_in_z + d) = sqrt_s;
    }

    // r_block: λ_des_i (×√s)
    if (lambda_offset_in_ref + cdim <= lambda_ref.size()) {
      r_block.segment(row, cdim) = sqrt_s * lambda_ref.segment(lambda_offset_in_ref, cdim);
    }

    row += cdim;
    lambda_offset_in_z += cdim;
    lambda_offset_in_ref += cdim;
  }
}

bool ForceTask::AccumulateCost(const PinocchioCache& /*cache*/, const ControlReference& ref,
                               const ContactState& contacts, int /*n_vars*/, double w,
                               Eigen::Ref<Eigen::MatrixXd> H,
                               Eigen::Ref<Eigen::VectorXd> g) noexcept {
  // The same walk as ComputeResidual, with its early returns and its update of
  // the residual dimension. The dense caller sizes J by the dimension it read
  // before that update — the current one when the formulation called
  // UpdateResidualDim first, as WQPFormulation does; a direct caller that did
  // not gets only the rows that dimension held, and `rows_in` keeps that.
  if (!manager_)
    return true;
  const int rows_in = current_residual_dim_;
  current_residual_dim_ = contacts.active_contact_vars;
  if (current_residual_dim_ == 0)
    return true;

  const auto& lambda_ref = has_local_ref_ ? lambda_des_ : ref.lambda_des;

  int row = 0;
  int lambda_offset_in_z = nv_;
  int lambda_offset_in_ref = 0;
  for (size_t i = 0; i < contacts.contacts.size(); ++i) {
    const int cdim = manager_->contacts[i].contact_dim;
    if (!contacts.contacts[i].active) {
      lambda_offset_in_z += cdim;
      lambda_offset_in_ref += cdim;
      continue;
    }
    const double sqrt_s = std::sqrt(contacts.contacts[i].activation);
    const bool has_ref = lambda_offset_in_ref + cdim <= lambda_ref.size();
    for (int d = 0; d < cdim && row + d < rows_in; ++d) {
      const int c = lambda_offset_in_z + d;
      // r as ComputeResidual leaves it: √s·λ_ref, or the caller's 0.
      const double r = has_ref ? sqrt_s * lambda_ref(lambda_offset_in_ref + d) : 0.0;
      H(c, c) += w * (sqrt_s * sqrt_s);
      g(c) -= w * (sqrt_s * r);
    }
    row += cdim;
    lambda_offset_in_z += cdim;
    lambda_offset_in_ref += cdim;
  }
  return true;
}

void ForceTask::SetForceReference(int contact_index, const Eigen::VectorXd& lambda_des) noexcept {
  if (!manager_)
    return;

  // contact_index에 해당하는 offset 계산
  int offset = 0;
  for (int i = 0; i < contact_index && i < static_cast<int>(manager_->contacts.size()); ++i) {
    offset += manager_->contacts[static_cast<size_t>(i)].contact_dim;
  }

  if (!has_local_ref_) {
    lambda_des_.setZero(max_contact_vars_);
    has_local_ref_ = true;
  }

  const int cdim = manager_->contacts[static_cast<size_t>(contact_index)].contact_dim;
  if (offset + cdim <= lambda_des_.size()) {
    lambda_des_.segment(offset, cdim) = lambda_des.head(cdim);
  }
}

void ForceTask::SetForceReferences(const Eigen::VectorXd& lambda_des_all) noexcept {
  if (lambda_des_.size() < lambda_des_all.size()) {
    return;  // 크기 불일치 → 무시 (RT-safe: 할당 금지)
  }
  lambda_des_.head(lambda_des_all.size()) = lambda_des_all;
  has_local_ref_ = true;
}

void ForceTask::SetContactManager(const ContactManagerConfig* manager) noexcept {
  manager_ = manager;
  if (manager_) {
    max_contact_vars_ = manager_->max_contact_vars;
    lambda_des_.setZero(max_contact_vars_);
  }
}

}  // namespace rtc::tsid
