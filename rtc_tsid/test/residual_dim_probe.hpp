#pragma once

// A task whose row count follows the contact set — the shape of ForceTask and
// the object tasks — reduced to what a formulation can get wrong: when it reads
// ResidualDim() relative to UpdateResidualDim (#1040). Its rows select the first
// accelerations (J = [I 0], r = 0), so each row adds `weight` to one diagonal
// entry of H, and it records the row count of the view it was handed.

#include "rtc_tsid/core/task_base.hpp"

#include <algorithm>

namespace rtc::tsid::test {

class ResidualDimProbe final : public TaskBase {
 public:
  explicit ResidualDimProbe(int nv) : nv_(nv) {}

  [[nodiscard]] std::string_view Name() const noexcept override { return "residual_dim_probe"; }

  void Init(const pinocchio::Model& /*model*/, const RobotModelInfo& /*robot_info*/,
            PinocchioCache& /*cache*/, const YAML::Node& /*task_config*/) override {}

  [[nodiscard]] int ResidualDim() const noexcept override { return dim_; }

  void UpdateResidualDim(const ContactState& contacts) noexcept override {
    dim_ = std::min(contacts.active_contact_vars, nv_);
  }

  void ComputeResidual(const PinocchioCache& /*cache*/, const ControlReference& /*ref*/,
                       const ContactState& /*contacts*/, int /*n_vars*/,
                       Eigen::Ref<Eigen::MatrixXd> J_block,
                       Eigen::Ref<Eigen::VectorXd> /*r_block*/) noexcept override {
    rows_seen_ = static_cast<int>(J_block.rows());
    for (int i = 0; i < rows_seen_; ++i) {
      J_block(i, i) = 1.0;
    }
  }

  // Rows of the view the last ComputeResidual call was handed (-1: never called).
  [[nodiscard]] int RowsSeen() const noexcept { return rows_seen_; }

 private:
  int nv_;
  int dim_{0};
  int rows_seen_{-1};
};

}  // namespace rtc::tsid::test
