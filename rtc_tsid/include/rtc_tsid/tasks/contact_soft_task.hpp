#pragma once

#include "rtc_tsid/constraints/contact_constraint.hpp"
#include "rtc_tsid/core/task_base.hpp"

namespace rtc::tsid {

// ────────────────────────────────────────────────
// Soft axes of the contact acceleration target (cost)
//
// For every active contact i and every axis k that ContactConstraint marks
// soft (`soft_axes`, among the contact's first contact_dim axes):
//    cost = w · Σ ‖J_c,i,k · a + J̇_c,i,k · v − a_c*,i,k‖²
// a_c* is the constraint's own target (−Kp ⊙ s ⊙ e − Kd ⊙ v_c with the
// latched anchor, or 0 without the Baumgarte term) — the same target the hard
// rows take, so an axis is one target posed as a row or as this cost. The
// constraint writes 0 = 0 on those rows; w → ∞ approaches the hard row.
//
// In QP form J_block · z = r_block (active contacts in order, soft axes in
// axis order; λ columns zero — the cost acts on a only):
//    J_block row = J_c,i,k (columns 0 … nv − 1)
//    r_block     = −J̇_c,i,k · v + a_c*,i,k
//
// The formulation assembles the tasks before the constraints, so
// ComputeResidual calls ContactConstraint::UpdateTargets itself (the anchor of
// a contact that closes this tick is latched here, and ComputeEquality then
// finds the same state). Without a constraint, while the constraint is off,
// or without soft axes the task has no rows.
//
// YAML keys: weight (double, > 0 and finite), priority (int, default 0),
// axis_weights (optional, six doubles in the contact's axis order [lin; ang],
// each > 0 and finite): the weight of that axis's rows in place of `weight`
// (cost = Σ w_k · ‖row‖²); the entries of hard axes are read and not used.
// Absent = `weight` on every soft row, the same doubles as before the key.
//
// With axis_weights the rows this task hands out are scaled by
// √(w_k / Weight()), so that Weight() stays the one factor the formulation
// applies. The scale follows the CURRENT Weight(): after SetWeight (a phase
// preset) the cost of an axis is still w_k, not a multiple of it. A set of
// values whose scale is not finite and > 0 is refused at Init (the ratio
// under- or overflows); a Weight() set later that makes it so — 0 switches the
// cost off — leaves the rows unscaled, and the task then weighs as one
// without the key. ResidualNorm is the unweighted residual either way.
// Wired by its owner (SetContactConstraint after both are built); it is not
// a task_factory type, since a task without its constraint means nothing.
// ────────────────────────────────────────────────
class ContactSoftTask final : public TaskBase {
 public:
  [[nodiscard]] std::string_view Name() const noexcept override { return "contact_soft"; }

  void Init(const pinocchio::Model& model, const RobotModelInfo& robot_info, PinocchioCache& cache,
            const YAML::Node& task_config) override;

  [[nodiscard]] int ResidualDim() const noexcept override { return current_residual_dim_; }

  // Σ over active contacts of the soft rows (0 without a constraint, while it
  // is off, or without soft axes).
  void UpdateResidualDim(const ContactState& contacts) noexcept override;

  void ComputeResidual(const PinocchioCache& cache, const ControlReference& ref,
                       const ContactState& contacts, int n_vars,
                       Eigen::Ref<Eigen::MatrixXd> J_block,
                       Eigen::Ref<Eigen::VectorXd> r_block) noexcept override;

  // The constraint whose soft axes and target this task poses (init time).
  void SetContactConstraint(ContactConstraint* constraint) noexcept { constraint_ = constraint; }

  [[nodiscard]] const ContactConstraint* Constraint() const noexcept { return constraint_; }

  // ‖J_c,i,k · a + J̇_c,i,k · v − a_c*,i,k‖ over contact i's soft axes at the
  // acceleration `a` (the solution's first nv entries), with this tick's
  // targets (call after the solve). NaN when contact i is inactive, has no
  // frame or no soft row, or there is no constraint. RT-safe.
  [[nodiscard]] double ResidualNorm(const PinocchioCache& cache, const ContactState& contacts,
                                    const Eigen::Ref<const Eigen::VectorXd>& a,
                                    std::size_t i) const noexcept;

 private:
  int nv_{0};
  int current_residual_dim_{0};
  ContactConstraint* constraint_{nullptr};
  // √(axis_weights_(k) / weight_) into row_scale_, for the weight_ of now;
  // false (and ones) when a scale is not finite and > 0. RT-safe.
  [[nodiscard]] bool RefreshRowScale() noexcept;

  bool scaled_{false};  // axis_weights given
  Eigen::Matrix<double, 6, 1> axis_weights_{Eigen::Matrix<double, 6, 1>::Ones()};
  Eigen::Matrix<double, 6, 1> row_scale_{Eigen::Matrix<double, 6, 1>::Ones()};
  double scale_weight_{0.0};  // the weight_ row_scale_ was taken with
};

}  // namespace rtc::tsid
