/// @file capsule_barrier_cost.cpp
/// @brief The capsule-pair self-collision barrier (see the header).

#include "rtc_mpc/ocp/capsule_barrier_cost.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace rtc::mpc {

namespace {

using Status = CapsuleBarrierData::Status;

[[nodiscard]] bool FinitePositive(double v) noexcept {
  return std::isfinite(v) && v > 0.0;
}

}  // namespace

CapsuleBarrierData::CapsuleBarrierData(int ndx, int nu, const pinocchio::Model& model)
    : Base(ndx, nu), pin_data(model) {}

CapsuleBarrierCost::CapsuleBarrierCost(const Space& space, const Ode& ode,
                                       std::shared_ptr<const CapsuleModel> spec,
                                       std::vector<CapsuleBarrierGroup> groups,
                                       CapsuleBarrierActivation activation)
    : Base(space, ode.nu()),
      spec_(std::move(spec)),
      groups_(std::move(groups)),
      activation_(activation),
      contact_ids_(ode.contact_ids_),
      nq_(ode.pin_model_.nq),
      njoints_(ode.pin_model_.njoints),
      nframes_(ode.pin_model_.nframes) {
  if (spec_ == nullptr) {
    throw std::invalid_argument("CapsuleBarrierCost: no capsule spec");
  }
  if (groups_.empty()) {
    throw std::invalid_argument("CapsuleBarrierCost: no pair group");
  }
  group_of_spec_group_.assign(spec_->NumPairGroups(), -1);
  for (std::size_t k = 0; k < groups_.size(); ++k) {
    const CapsuleBarrierGroup& g = groups_[k];
    const auto spec_group = spec_->FindPairGroup(g.name);
    if (!spec_group.has_value()) {
      throw std::invalid_argument("CapsuleBarrierCost: pair group '" + g.name +
                                  "' is not in the capsule spec");
    }
    if (group_of_spec_group_[*spec_group] >= 0) {
      throw std::invalid_argument("CapsuleBarrierCost: pair group '" + g.name + "' given twice");
    }
    if (!FinitePositive(g.barrier.mu) || !FinitePositive(g.barrier.delta)) {
      throw std::invalid_argument("CapsuleBarrierCost: pair group '" + g.name +
                                  "': barrier mu and delta must be finite and > 0");
    }
    if (!(std::isfinite(g.margin) && g.margin >= 0.0)) {
      throw std::invalid_argument("CapsuleBarrierCost: pair group '" + g.name +
                                  "': margin must be finite and >= 0");
    }
    group_of_spec_group_[*spec_group] = static_cast<int>(k);
    cutoff_ = std::max(cutoff_, g.margin + g.barrier.delta);
  }
  rtc_urdf_bridge::CapsuleWorkspace trial;
  const std::string error = BindGroups(trial, spec_, ode.pin_model_, GroupNames());
  if (!error.empty()) {
    throw std::invalid_argument("CapsuleBarrierCost: " + error);
  }
  n_pairs_ = static_cast<int>(trial.NumPairs());
}

std::vector<std::string> CapsuleBarrierCost::GroupNames() const {
  std::vector<std::string> names;
  names.reserve(groups_.size());
  for (const CapsuleBarrierGroup& g : groups_) {
    names.push_back(g.name);
  }
  return names;
}

std::string CapsuleBarrierCost::BindGroups(rtc_urdf_bridge::CapsuleWorkspace& ws,
                                           const std::shared_ptr<const CapsuleModel>& spec,
                                           const pinocchio::Model& model,
                                           const std::vector<std::string>& group_names) {
  if (spec == nullptr) {
    return "no capsule spec";
  }
  rtc_urdf_bridge::CapsuleWorkspace::BindOptions o;
  o.with_ball = false;
  o.base_pairs = false;
  o.pair_groups = group_names;
  if (ws.Bind(spec, model, o) != rtc_urdf_bridge::CapsuleBindStatus::kOk) {
    return "the capsule pair groups do not bind on the model: " + ws.BindError();
  }
  // A pair the bind dropped would be a silently smaller sum: every chosen
  // group binds exactly the pairs the spec lists for it, and nothing else.
  std::size_t expected = 0;
  for (const std::string& name : group_names) {
    const std::size_t sg = *spec->FindPairGroup(name);  // Bind checked the name
    const rtc_urdf_bridge::CapsuleWorkspace::PairRange range = ws.GroupRange(sg);
    if (range.end - range.begin != spec->NumGroupPairs(sg)) {
      return "pair group '" + name + "' binds " + std::to_string(range.end - range.begin) +
             " pairs, the spec lists " + std::to_string(spec->NumGroupPairs(sg));
    }
    expected += spec->NumGroupPairs(sg);
  }
  if (ws.NumPairs() != expected || ws.NumSelfPairs() != expected || ws.NumBasePairs() != 0) {
    return "the workspace binds " + std::to_string(ws.NumPairs()) + " pairs, the groups list " +
           std::to_string(expected);
  }
  return {};
}

bool CapsuleBarrierCost::Bind(const Ode* ode) noexcept {
  if (ode != nullptr &&
      (ode->ndx() != ndx() || ode->nu() != nu || ode->contact_ids_ != contact_ids_ ||
       ode->pin_model_.nq != nq_ || ode->pin_model_.njoints != njoints_ ||
       ode->pin_model_.nframes != nframes_)) {
    return false;
  }
  ode_ = ode;
  return true;
}

void CapsuleBarrierCost::evaluate(const ConstVectorRef& x, const ConstVectorRef& /*u*/,
                                  CostData& data) const {
  auto& d = static_cast<CapsuleBarrierData&>(data);
  d.gradients_fresh = false;
  data.value_ = 0.0;
  if (ode_ == nullptr) {
    d.status = Status::kFailed;
    data.value_ = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  bool active = activation_ == CapsuleBarrierActivation::kAlways;
  for (const bool s : ode_->contact_states_) {
    active = active || !s;
  }
  if (!active) {
    d.status = Status::kInactive;
    return;
  }
  const pinocchio::Model& model = ode_->pin_model_;
  pinocchio::forwardKinematics(model, d.pin_data, x.head(model.nq));
  rtc_urdf_bridge::CapsuleWorkspace& ws = d.workspace;
  if (!ws.UpdatePlacements(model, d.pin_data)) {
    d.status = Status::kFailed;
    data.value_ = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  (void)ws.EvaluateDistances();  // the invalid pairs are read per pair below
  double v = 0.0;
  for (std::size_t p = 0; p < d.h.size(); ++p) {
    const CapsuleBarrierGroup& g = groups_[static_cast<std::size_t>(d.pair_group[p])];
    const double dist = ws.PairValid(p) ? ws.Distance(p) : d.invalid_distance[p];
    d.h[p] = dist - g.margin;
    v += g.barrier.Value(d.h[p]);
  }
  d.status = Status::kActive;
  data.value_ = v;
}

void CapsuleBarrierCost::computeGradients(const ConstVectorRef& x, const ConstVectorRef& /*u*/,
                                          CostData& data) const {
  auto& d = static_cast<CapsuleBarrierData&>(data);
  const int nv = d.workspace.Nv();
  Eigen::Ref<Eigen::VectorXd> lx = data.Lx_.head(nv);
  lx.setZero();
  d.gradients_fresh = false;
  if (ode_ == nullptr || d.status == Status::kFailed) {
    lx.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  if (d.status != Status::kActive) {
    return;
  }
  const pinocchio::Model& model = ode_->pin_model_;
  pinocchio::computeJointJacobians(model, d.pin_data, x.head(model.nq));
  rtc_urdf_bridge::CapsuleWorkspace& ws = d.workspace;
  if (!ws.EvaluateGradients(model, d.pin_data, cutoff_)) {
    d.status = Status::kFailed;
    lx.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  for (std::size_t p = 0; p < d.h.size(); ++p) {
    if (!ws.PairValid(p)) {
      continue;  // no direction: zero gradient
    }
    const CapsuleBarrierGroup& g = groups_[static_cast<std::size_t>(d.pair_group[p])];
    const double db = g.barrier.Derivative(d.h[p]);
    if (db == 0.0) {
      continue;  // outside the band (the workspace left no gradient beyond the cutoff)
    }
    lx.noalias() += db * ws.Gradient(p);
  }
  d.gradients_fresh = true;
}

void CapsuleBarrierCost::computeHessians(const ConstVectorRef& /*x*/, const ConstVectorRef& /*u*/,
                                         CostData& data) const {
  auto& d = static_cast<CapsuleBarrierData&>(data);
  const int nv = d.workspace.Nv();
  Eigen::Ref<Eigen::MatrixXd> lxx = data.Lxx_.topLeftCorner(nv, nv);
  lxx.setZero();
  if (ode_ == nullptr || d.status == Status::kFailed) {
    lxx.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  if (d.status != Status::kActive) {
    return;
  }
  if (!d.gradients_fresh) {
    // The distance gradients in the workspace belong to another point.
    lxx.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  const rtc_urdf_bridge::CapsuleWorkspace& ws = d.workspace;
  for (std::size_t p = 0; p < d.h.size(); ++p) {
    if (!ws.PairValid(p)) {
      continue;
    }
    const CapsuleBarrierGroup& g = groups_[static_cast<std::size_t>(d.pair_group[p])];
    const double ddb = g.barrier.SecondDerivative(d.h[p]);
    if (ddb == 0.0) {
      continue;
    }
    const Eigen::Ref<const Eigen::VectorXd> grad = ws.Gradient(p);
    lxx.noalias() += ddb * grad * grad.transpose();
  }
}

std::shared_ptr<CapsuleBarrierCost::CostData> CapsuleBarrierCost::createData() const {
  if (ode_ == nullptr) {
    throw std::logic_error("CapsuleBarrierCost::createData: Bind the stage's ODE first");
  }
  const pinocchio::Model& model = ode_->pin_model_;
  auto d = std::make_shared<CapsuleBarrierData>(ndx(), nu, model);
  const std::string error = BindGroups(d->workspace, spec_, model, GroupNames());
  if (!error.empty() || static_cast<int>(d->workspace.NumPairs()) != n_pairs_) {
    throw std::runtime_error("CapsuleBarrierCost::createData: " +
                             (error.empty() ? std::string("pair count changed") : error));
  }
  const auto n = static_cast<std::size_t>(n_pairs_);
  d->pair_group.assign(n, 0);
  d->invalid_distance.assign(n, 0.0);
  d->h.assign(n, 0.0);
  const auto& capsules = spec_->Spec().capsules;
  for (std::size_t p = 0; p < n; ++p) {
    const rtc_urdf_bridge::CapsulePairInfo& info = d->workspace.Pair(p);
    d->pair_group[p] = group_of_spec_group_[static_cast<std::size_t>(info.group)];
    d->invalid_distance[p] = -(capsules[info.capsule_a].radius + capsules[info.capsule_b].radius);
  }
  return d;
}

}  // namespace rtc::mpc
