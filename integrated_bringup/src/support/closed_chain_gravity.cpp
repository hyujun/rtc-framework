// ClosedChainGravity — see the header for the contract.
#include "integrated_bringup/support/closed_chain_gravity.hpp"

#include "rtc_urdf_bridge/free_flyer_dims.hpp"
#include "rtc_urdf_bridge/free_flyer_root.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace integrated_bringup {

namespace {

constexpr std::size_t kMaxGroups = 32;  // the refresh mask's width

[[noreturn]] void Refuse(const std::string& what) {
  throw std::invalid_argument("ClosedChainGravity: " + what);
}

// The one-DoF joint `name` of `model`, or a refusal.
pinocchio::JointIndex OneDofJoint(const pinocchio::Model& model, const std::string& name) {
  if (!model.existJointName(name)) {
    Refuse("joint '" + name + "' is not in the model");
  }
  const pinocchio::JointIndex j = model.getJointId(name);
  if (model.nqs[j] != 1 || model.nvs[j] != 1) {
    Refuse("joint '" + name + "' is not a one-DoF joint");
  }
  return j;
}

}  // namespace

void ClosedChainGravity::Configure(std::shared_ptr<const pinocchio::Model> model,
                                   const std::vector<pinocchio::RigidConstraintModel>& constraints,
                                   const std::vector<pinocchio::JointIndex>& actuated_ids,
                                   const Eigen::VectorXd& q_seed,
                                   const std::vector<std::string>& input_joints,
                                   const std::vector<std::vector<std::string>>& groups) {
  // Built aside and moved in last: a refusal leaves the object unconfigured.
  ClosedChainGravity next;
  if (!model) {
    Refuse("no model");
  }
  if (groups.size() > kMaxGroups) {
    Refuse("more than " + std::to_string(kMaxGroups) + " groups");
  }
  next.root_nq_ = rtc_urdf_bridge::IsFreeFlyerRoot(*model) ? rtc_urdf_bridge::kFreeFlyerNq : 0;
  next.num_inputs_ = static_cast<int>(input_joints.size());
  next.input_q_idx_.reserve(input_joints.size());
  for (const auto& name : input_joints) {
    const auto j = OneDofJoint(*model, name);
    next.input_q_idx_.push_back(model->idx_qs[j]);
  }
  next.input_reported_.assign(input_joints.size(), false);

  std::vector<std::string> independent;
  if (!constraints.empty()) {
    next.handle_ = std::make_unique<rtc_urdf_bridge::RtClosedChainHandle>(model, constraints,
                                                                          actuated_ids, q_seed);
    independent = next.handle_->GetIndependentJointNames();
    // The handle starts at its seed: every independent coordinate keeps that
    // value until a group refreshes it (the joints outside the groups for good).
    const Eigen::VectorXd& q0 = next.handle_->GetFullConfiguration();
    next.q_a_.resize(static_cast<Eigen::Index>(independent.size()));
    for (std::size_t k = 0; k < independent.size(); ++k) {
      const auto j = OneDofJoint(*model, independent[k]);
      next.q_a_[static_cast<Eigen::Index>(k)] = q0[model->idx_qs[j]];
    }
  }

  for (std::size_t g = 0; g < groups.size(); ++g) {
    next.group_offset_.push_back(next.out_input_.size());
    next.group_size_.push_back(groups[g].size());
    for (const auto& name : groups[g]) {
      const auto in = std::find(input_joints.begin(), input_joints.end(), name);
      if (in == input_joints.end()) {
        Refuse("reported joint '" + name + "' is not an input joint");
      }
      const auto i = static_cast<std::size_t>(in - input_joints.begin());
      if (next.input_reported_[i]) {
        Refuse("joint '" + name + "' is reported twice");
      }
      next.input_reported_[i] = true;
      int col = 0;
      if (next.handle_) {
        const auto k = std::find(independent.begin(), independent.end(), name);
        if (k == independent.end()) {
          Refuse("reported joint '" + name + "' is not an independent joint of the closure");
        }
        col = static_cast<int>(k - independent.begin());
      } else {
        col = model->idx_vs[OneDofJoint(*model, name)];
      }
      next.out_input_.push_back(static_cast<int>(i));
      next.out_group_.push_back(static_cast<std::uint32_t>(g));
      next.out_col_.push_back(col);
    }
  }

  next.q_eval_ = q_seed.size() == model->nq ? q_seed : pinocchio::neutral(*model);
  if (next.handle_) {
    next.q_eval_ = next.handle_->GetFullConfiguration();
  }
  next.data_ = std::make_unique<pinocchio::Data>(*model);
  next.tmp_.assign(next.out_input_.size(), 0.0);
  next.gravity_.assign(next.out_input_.size(), 0.0);
  next.model_ = std::move(model);
  *this = std::move(next);
}

ClosedChainGravity::Status ClosedChainGravity::Evaluate(std::span<const double> q_in,
                                                        std::uint32_t refresh_groups) noexcept {
  Status st;
  if (!model_ ||
      q_in.size() < static_cast<std::size_t>(root_nq_) + static_cast<std::size_t>(num_inputs_)) {
    st.held = true;
    return st;
  }
  if (handle_) {
    for (std::size_t n = 0; n < out_input_.size(); ++n) {
      if ((refresh_groups & (1U << out_group_[n])) != 0U) {
        q_a_[out_col_[n]] =
            q_in[static_cast<std::size_t>(root_nq_) + static_cast<std::size_t>(out_input_[n])];
      }
    }
    const auto ps = handle_->Update(
        std::span<const double>(q_a_.data(), static_cast<std::size_t>(q_a_.size())));
    st.held = ps.held;
    st.singular = ps.singular;
    st.held_ticks = ps.held_ticks;
    if (ps.held || ps.singular) {
      return st;  // nothing committed: the last gravity stands
    }
    q_eval_ = handle_->GetFullConfiguration();  // same size: no allocation
  }
  for (int i = 0; i < root_nq_; ++i) {
    q_eval_[i] = q_in[static_cast<std::size_t>(i)];
  }
  for (int i = 0; i < num_inputs_; ++i) {
    // A reported joint comes through the projection (with loops), so a group
    // that was not refreshed stays where the projection holds it.
    if (!handle_ || !input_reported_[static_cast<std::size_t>(i)]) {
      q_eval_[input_q_idx_[static_cast<std::size_t>(i)]] =
          q_in[static_cast<std::size_t>(root_nq_) + static_cast<std::size_t>(i)];
    }
  }
  if (!q_eval_.allFinite()) {
    return st;
  }
  const Eigen::VectorXd& g = pinocchio::computeGeneralizedGravity(*model_, *data_, q_eval_);
  bool finite = true;
  if (handle_) {
    const Eigen::Ref<const Eigen::MatrixXd> reduction = handle_->GetReductionMap();
    for (std::size_t n = 0; n < out_col_.size(); ++n) {
      tmp_[n] = reduction.col(out_col_[n]).dot(g);
      finite = finite && std::isfinite(tmp_[n]);
    }
  } else {
    for (std::size_t n = 0; n < out_col_.size(); ++n) {
      tmp_[n] = g[out_col_[n]];
      finite = finite && std::isfinite(tmp_[n]);
    }
  }
  if (!finite) {
    return st;
  }
  std::copy(tmp_.begin(), tmp_.end(), gravity_.begin());
  st.fresh = true;
  return st;
}

std::span<const double> ClosedChainGravity::Gravity(std::size_t group) const noexcept {
  if (group >= group_offset_.size()) {
    return {};
  }
  return {gravity_.data() + group_offset_[group], group_size_[group]};
}

}  // namespace integrated_bringup
