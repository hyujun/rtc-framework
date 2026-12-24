#include "rtc_tsid/tasks/contact_soft_task.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace rtc::tsid {

void ContactSoftTask::Init(const pinocchio::Model& /*model*/, const RobotModelInfo& robot_info,
                           PinocchioCache& /*cache*/, const YAML::Node& task_config) {
  nv_ = robot_info.nv;
  if (!task_config || !task_config["weight"]) {
    throw std::invalid_argument("contact_soft: weight is required");
  }
  weight_ = task_config["weight"].as<double>();
  if (!(std::isfinite(weight_) && weight_ > 0.0)) {
    throw std::invalid_argument("contact_soft: weight must be finite and > 0");
  }
  if (task_config["priority"]) {
    priority_ = task_config["priority"].as<int>();
  }
  scaled_ = false;
  axis_weights_.setOnes();
  row_scale_.setOnes();
  scale_weight_ = weight_;
  if (const YAML::Node axis = task_config["axis_weights"]) {
    if (!axis.IsSequence() || axis.size() != 6) {
      throw std::invalid_argument("contact_soft: axis_weights must be six values [lin; ang]");
    }
    for (std::size_t k = 0; k < 6; ++k) {
      const double w_k = axis[k].as<double>();
      if (!(std::isfinite(w_k) && w_k > 0.0)) {
        throw std::invalid_argument("contact_soft: axis_weights must be finite and > 0");
      }
      axis_weights_(static_cast<Eigen::Index>(k)) = w_k;
    }
    // Each value passed, the row scale need not: the ratio to `weight` can
    // under- or overflow, and a 0 or inf scale drops the row or poisons H.
    if (!RefreshRowScale()) {
      throw std::invalid_argument(
          "contact_soft: axis_weights / weight is out of range (the row scale is not finite and "
          "> 0)");
    }
    scaled_ = true;
  }
  current_residual_dim_ = 0;
}

bool ContactSoftTask::RefreshRowScale() noexcept {
  scale_weight_ = weight_;
  // The domain of the division and the root (SetWeight is not checked).
  bool ok = std::isfinite(weight_) && weight_ > 0.0;
  if (!ok) {
    row_scale_.setOnes();
    return false;
  }
  for (Eigen::Index k = 0; k < 6; ++k) {
    const double scale = std::sqrt(axis_weights_(k) / weight_);
    ok = ok && std::isfinite(scale) && scale > 0.0;
    row_scale_(k) = scale;
  }
  if (!ok) {
    row_scale_.setOnes();
  }
  return ok;
}

void ContactSoftTask::UpdateResidualDim(const ContactState& contacts) noexcept {
  current_residual_dim_ = 0;
  if (constraint_ == nullptr || !constraint_->IsActive() || !constraint_->HasSoftAxes()) {
    return;
  }
  const ContactManagerConfig* manager = constraint_->Manager();
  if (manager == nullptr) {
    return;
  }
  for (std::size_t i = 0; i < contacts.contacts.size() && i < manager->contacts.size(); ++i) {
    if (contacts.contacts[i].active) {
      current_residual_dim_ += constraint_->SoftRowCount(manager->contacts[i].contact_dim);
    }
  }
}

void ContactSoftTask::ComputeResidual(const PinocchioCache& cache, const ControlReference& /*ref*/,
                                      const ContactState& contacts, int /*n_vars*/,
                                      Eigen::Ref<Eigen::MatrixXd> J_block,
                                      Eigen::Ref<Eigen::VectorXd> r_block) noexcept {
  // The formulation sized the blocks after UpdateResidualDim; the same value,
  // kept for a caller that drives the task directly.
  UpdateResidualDim(contacts);
  if (current_residual_dim_ == 0) {
    return;
  }
  constraint_->UpdateTargets(cache, contacts);
  // SetWeight since the last tick (a phase preset): the scale is taken again,
  // so the axis cost stays axis_weights. A NaN weight takes this every tick.
  if (scaled_ && weight_ != scale_weight_) {
    static_cast<void>(RefreshRowScale());
  }
  const ContactManagerConfig& manager = *constraint_->Manager();
  const Eigen::Matrix<int, 6, 1>& soft = constraint_->SoftAxes();

  // J_block / r_block arrive zero-initialised; a contact marked active
  // without a cache frame keeps its rows at zero (as the hard rows do).
  int row = 0;
  for (std::size_t i = 0; i < contacts.contacts.size() && i < manager.contacts.size(); ++i) {
    if (!contacts.contacts[i].active) {
      continue;
    }
    const int cdim = manager.contacts[i].contact_dim;
    const bool framed = i < cache.contact_frames.size();
    for (int k = 0; k < cdim && k < 6; ++k) {
      if (soft(k) == 0) {
        continue;
      }
      if (framed && row < J_block.rows()) {
        const auto& fc = cache.contact_frames[i];
        J_block.row(row).head(nv_) = fc.J.row(k);
        r_block(row) = -fc.dJv(k);
        if (constraint_->HasTarget(i)) {
          r_block(row) += constraint_->TargetAcceleration(i)(k);
        }
        if (scaled_) {
          J_block.row(row).head(nv_) *= row_scale_(k);
          r_block(row) *= row_scale_(k);
        }
      }
      ++row;
    }
  }
}

double ContactSoftTask::ResidualNorm(const PinocchioCache& cache, const ContactState& contacts,
                                     const Eigen::Ref<const Eigen::VectorXd>& a,
                                     std::size_t i) const noexcept {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  if (constraint_ == nullptr || !constraint_->HasSoftAxes() || constraint_->Manager() == nullptr ||
      i >= contacts.contacts.size() || i >= constraint_->Manager()->contacts.size() ||
      i >= cache.contact_frames.size() || !contacts.contacts[i].active || a.size() < nv_) {
    return kNaN;
  }
  const int cdim = constraint_->Manager()->contacts[i].contact_dim;
  const Eigen::Matrix<int, 6, 1>& soft = constraint_->SoftAxes();
  const auto& fc = cache.contact_frames[i];
  const bool target = constraint_->HasTarget(i);
  double sum = 0.0;
  int rows = 0;
  for (int k = 0; k < cdim && k < 6; ++k) {
    if (soft(k) == 0) {
      continue;
    }
    double r = fc.J.row(k).dot(a.head(nv_)) + fc.dJv(k);
    if (target) {
      r -= constraint_->TargetAcceleration(i)(k);
    }
    sum += r * r;
    ++rows;
  }
  return rows > 0 ? std::sqrt(sum) : kNaN;
}

}  // namespace rtc::tsid
