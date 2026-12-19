#include "rtc_tsid/constraints/joint_limit_constraint.hpp"

#include "rtc_tsid/core/yaml_vector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace rtc::tsid {
namespace {

// The upper acceleration bound of the viability condition (header) for a
// joint at distance d below its limit, moving toward it at v: the largest a
// after which braking at D still stops in time. `non_viable` is set when the
// state is past viability — braking at D itself (a = −D) no longer keeps the
// next state viable (r_c < −D, or no root) — and the bound is then
// max(−v/dt, −brake), continuous with r_c at r_c = −D. Finite inputs only.
double ViabilityUpper(double d, double v, double brake, double dt, bool& non_viable) noexcept {
  const double dt2 = dt * dt;
  const auto root = [&](double c, double& r) {
    const double disc = 8.0 * brake * dt2 * d + 8.0 * (c - 1.0) * brake * dt2 * dt * v +
                        4.0 * c * c * brake * brake * dt2 * dt2;
    if (disc < 0.0) {
      return false;
    }
    r = -v / dt - c * brake + std::sqrt(disc) / (2.0 * dt2);
    return true;
  };
  const double stop = -v / dt;  // v⁺ = 0: any a at or below it is allowed
  double r = 0.0;
  non_viable = false;
  if (root(1.0, r) && r >= 0.0) {  // c = 1 is the worst case for a ≥ 0
    return std::max(stop, r);
  }
  if (root(0.5, r) && r >= -brake) {  // c = ½ is the worst case for a < 0
    return std::max(stop, r);
  }
  non_viable = true;
  return std::max(stop, -brake);
}

}  // namespace

void JointLimitConstraint::Init(const pinocchio::Model& model, const RobotModelInfo& robot_info,
                                PinocchioCache& /*cache*/, const YAML::Node& constraint_config) {
  nv_ = robot_info.nv;
  n_base_ = robot_info.n_base_v;
  n_rows_ = nv_ - n_base_;

  // YAML config
  if (constraint_config) {
    dt_ = constraint_config["dt"].as<double>(0.002);
    margin_pos_ = constraint_config["position_margin"].as<double>(0.05);
    margin_vel_ = constraint_config["velocity_margin"].as<double>(0.1);
  }
  // Init is non-RT: reject what would make every box below meaningless.
  if (!(std::isfinite(dt_) && dt_ > 0.0)) {
    throw std::invalid_argument("joint_limit: dt must be finite and > 0");
  }
  if (!(std::isfinite(margin_pos_) && margin_pos_ >= 0.0) ||
      !(std::isfinite(margin_vel_) && margin_vel_ >= 0.0)) {
    throw std::invalid_argument(
        "joint_limit: position_margin / velocity_margin must be finite and >= 0");
  }

  // One row per joint after the root (the free-flyer has none): each must be
  // 1-DoF so its q entry and v entry pair up.
  if (robot_info.nv != model.nv || robot_info.nq != model.nq) {
    throw std::invalid_argument("joint_limit: RobotModelInfo does not match the model");
  }
  q_index_.assign(static_cast<size_t>(n_rows_), -1);
  // A root to skip ⇔ base rows (n_base_ > 0): one field decides both.
  const std::size_t first = n_base_ > 0 ? 2 : 1;
  for (std::size_t k = first; k < model.joints.size(); ++k) {
    const auto& j = model.joints[k];
    if (j.nq() != 1 || j.nv() != 1) {
      throw std::invalid_argument("joint_limit: joint '" + model.names[k] + "' (" + j.shortname() +
                                  ") is not 1-DoF");
    }
    const int row = j.idx_v() - n_base_;
    if (row < 0 || row >= n_rows_) {
      throw std::invalid_argument("joint_limit: joint velocity index outside the rows");
    }
    q_index_[static_cast<size_t>(row)] = j.idx_q();
  }
  for (const int qi : q_index_) {
    if (qi < 0) {
      throw std::invalid_argument("joint_limit: a velocity row has no 1-DoF joint");
    }
  }

  // Position limits + margin (per-joint margin clamping): a margin wider than
  // half the range is clamped to 0.
  q_min_.resize(n_rows_);
  q_max_.resize(n_rows_);
  for (int i = 0; i < n_rows_; ++i) {
    const int qi = q_index_[static_cast<size_t>(i)];
    const double ql = robot_info.q_lower(qi);
    const double qu = robot_info.q_upper(qi);
    // q_min_ <= q_max_ below relies on this (the collapse assumes at most
    // one side of a row can cross).
    if (!(std::isfinite(ql) && std::isfinite(qu) && ql <= qu)) {
      throw std::invalid_argument(
          "joint_limit: position limits must be finite with lower <= upper");
    }
    const double range = qu - ql;
    const double eff_margin = (range > 2.0 * margin_pos_) ? margin_pos_ : 0.0;
    q_min_(i) = ql + eff_margin;
    q_max_(i) = qu - eff_margin;
  }

  // Velocity limits + margin (per-joint margin clamping)
  v_min_.resize(n_rows_);
  v_max_limit_.resize(n_rows_);
  for (int i = 0; i < n_rows_; ++i) {
    const double vl = robot_info.v_max(n_base_ + i);
    // v_max == 0 is a locked joint and legitimate; negative or non-finite
    // would put vel_lb above vel_ub on every tick.
    if (!(std::isfinite(vl) && vl >= 0.0)) {
      throw std::invalid_argument("joint_limit: velocity limit must be finite and >= 0");
    }
    const double eff_margin = (vl > 2.0 * margin_vel_) ? margin_vel_ : 0.0;
    v_min_(i) = -vl + eff_margin;
    v_max_limit_(i) = vl - eff_margin;
  }

  // acceleration_max: a scalar for every row or one value per row, > 0.
  has_a_max_ = false;
  a_max_.setZero(n_rows_);
  if (constraint_config && constraint_config["acceleration_max"]) {
    a_max_ = ReadScalarOrVector(constraint_config, "acceleration_max", n_rows_, 0.0,
                                /*strict=*/true, "joint_limit");
    has_a_max_ = true;
  }

  // viability_acceleration: a scalar for every row or one value per row, > 0,
  // and no larger than acceleration_max (braking at D must stay allowed).
  has_viability_ = false;
  a_viab_.setZero(n_rows_);
  if (constraint_config && constraint_config["viability_acceleration"]) {
    a_viab_ = ReadScalarOrVector(constraint_config, "viability_acceleration", n_rows_, 0.0,
                                 /*strict=*/true, "joint_limit");
    if (has_a_max_ && (a_viab_.array() > a_max_.array()).any()) {
      throw std::invalid_argument(
          "joint_limit: viability_acceleration must not exceed acceleration_max");
    }
    has_viability_ = true;
  }

  // Workspace pre-allocate
  a_pos_lb_.setZero(n_rows_);
  a_pos_ub_.setZero(n_rows_);
  a_vel_lb_.setZero(n_rows_);
  a_vel_ub_.setZero(n_rows_);
  viab_ub_side_.setConstant(n_rows_, std::numeric_limits<double>::infinity());
  viab_lb_side_.setConstant(n_rows_, -std::numeric_limits<double>::infinity());
}

int JointLimitConstraint::ViabilityActiveCount(const Eigen::Ref<const Eigen::VectorXd>& a,
                                               double tol) const noexcept {
  if (!has_viability_ || a.size() < n_base_ + n_rows_) {
    return 0;
  }
  int active = 0;
  for (int i = 0; i < n_rows_; ++i) {
    const double ai = a(n_base_ + i);
    const double ub = viab_ub_side_(i);
    const double lb = viab_lb_side_(i);
    if (std::isfinite(ai) && std::isfinite(ub) && ai >= ub - tol * std::max(1.0, std::abs(ub))) {
      ++active;
    }
    if (std::isfinite(ai) && std::isfinite(lb) && ai <= lb + tol * std::max(1.0, std::abs(lb))) {
      ++active;
    }
  }
  return active;
}

int JointLimitConstraint::EqDim(const ContactState& /*contacts*/) const noexcept {
  return 0;
}

int JointLimitConstraint::IneqDim(const ContactState& /*contacts*/) const noexcept {
  return n_rows_;
}

int JointLimitConstraint::MaxEqDim(const ContactManagerConfig& /*contacts*/) const noexcept {
  return 0;
}

int JointLimitConstraint::MaxIneqDim(const ContactManagerConfig& /*contacts*/) const noexcept {
  return n_rows_;
}

void JointLimitConstraint::ComputeEquality(const PinocchioCache& /*cache*/,
                                           const ContactState& /*contacts*/,
                                           const RobotModelInfo& /*robot_info*/, int /*n_vars*/,
                                           Eigen::Ref<Eigen::MatrixXd> /*A_block*/,
                                           Eigen::Ref<Eigen::VectorXd> /*b_block*/) noexcept {
  // No equality constraints
}

void JointLimitConstraint::ComputeInequality(const PinocchioCache& cache,
                                             const ContactState& /*contacts*/,
                                             const RobotModelInfo& /*robot_info*/, int /*n_vars*/,
                                             Eigen::Ref<Eigen::MatrixXd> C_block,
                                             Eigen::Ref<Eigen::VectorXd> l_block,
                                             Eigen::Ref<Eigen::VectorXd> u_block) noexcept {
  const double dt2 = dt_ * dt_;

  // C row i = e_(n_base + i)
  for (int i = 0; i < n_rows_; ++i) {
    C_block(i, n_base_ + i) = 1.0;
  }

  int inverted = 0;
  int cut = 0;
  int viab_bound = 0;
  int non_viable = 0;
  double min_width = std::numeric_limits<double>::infinity();
  int min_width_row = -1;

  for (int i = 0; i < n_rows_; ++i) {
    const double vi = cache.v(n_base_ + i);
    const double qi = cache.q(q_index_[static_cast<size_t>(i)]);

    // Position-based bounds (header): Δ / dt², doubled once q would cross the
    // limit at a = 0 — conservative for every semi-implicit substep count.
    const double d_lb = q_min_(i) - qi - vi * dt_;
    const double d_ub = q_max_(i) - qi - vi * dt_;
    a_pos_lb_(i) = (d_lb > 0.0 ? 2.0 : 1.0) * d_lb / dt2;
    a_pos_ub_(i) = (d_ub < 0.0 ? 2.0 : 1.0) * d_ub / dt2;

    // Velocity-based bounds: a ≥ (v_min - v) / dt
    a_vel_lb_(i) = (v_min_(i) - vi) / dt_;
    a_vel_ub_(i) = (v_max_limit_(i) - vi) / dt_;

    // Viability (header): replaces the one-tick position bound. A non-finite
    // q or v keeps the NaN of the one-tick bound above (NUM-7).
    bool ub_by_viab = false;
    bool lb_by_viab = false;
    if (has_viability_ && std::isfinite(qi) && std::isfinite(vi)) {
      const double brake = a_viab_(i);
      bool past_ub = false;
      bool past_lb = false;
      const double viab_ub = ViabilityUpper(q_max_(i) - qi, vi, brake, dt_, past_ub);
      const double viab_lb = -ViabilityUpper(qi - q_min_(i), -vi, brake, dt_, past_lb);
      // A viable state keeps the one-tick bound as well (the viability
      // condition says nothing once v⁺ < 0, where a one-tick stop may still
      // carry q past the limit); past viability the brake at D alone.
      const double tick_ub = a_pos_ub_(i);
      const double tick_lb = a_pos_lb_(i);
      a_pos_ub_(i) = past_ub ? viab_ub : std::min(viab_ub, tick_ub);
      a_pos_lb_(i) = past_lb ? viab_lb : std::max(viab_lb, tick_lb);
      // Past the (margined) limit itself braking alone would let a joint at
      // rest stay there, or one already moving back stop in the band: it is
      // taken back at the one-tick bound, never harder than D (header).
      if (q_max_(i) - qi < 0.0) {
        a_pos_ub_(i) = std::min(a_pos_ub_(i), std::max(tick_ub, -brake));
      }
      if (qi - q_min_(i) < 0.0) {
        a_pos_lb_(i) = std::max(a_pos_lb_(i), std::min(tick_lb, brake));
      }
      non_viable += (past_ub ? 1 : 0) + (past_lb ? 1 : 0);
      ub_by_viab = (past_ub || viab_ub <= tick_ub) && a_pos_ub_(i) < a_vel_ub_(i);
      lb_by_viab = (past_lb || viab_lb >= tick_lb) && a_pos_lb_(i) > a_vel_lb_(i);
    }

    // 최종: tightening
    l_block(i) = std::max(a_pos_lb_(i), a_vel_lb_(i));
    u_block(i) = std::min(a_pos_ub_(i), a_vel_ub_(i));

    // Inside the position-margin band the position bound crosses the opposite
    // velocity bound (l > u): one empty row makes the whole QP primal
    // infeasible (#551). Collapse the row onto the velocity bound it crossed —
    // the repair ClikReferenceGenerator::AssembleBox applies at velocity
    // level — so the box stays non-empty and the QP is asked to reverse the
    // joint toward the range at its velocity limit in one tick. Continuous at
    // the crossing (there u = pos_ub = vel_lb); rows that did not cross are
    // untouched. Both sides cannot cross at once since Init enforces
    // q_min_ <= q_max_. Non-finite q / v take the unrepaired path on purpose:
    // the row stays non-finite for the tick to fail on (the WQP refuses such a
    // bound before solving, an HQP level fails in the solver), instead of being
    // laundered into a finite box by std::max/min (NUM-7).
    if (std::isfinite(qi) && std::isfinite(vi) && l_block(i) > u_block(i)) {
      ++inverted;
      // Upper band: pos_ub < vel_lb. Lower band: pos_lb > vel_ub.
      const double pinned = (a_pos_ub_(i) < a_vel_lb_(i)) ? a_vel_lb_(i) : a_vel_ub_(i);
      l_block(i) = pinned;
      u_block(i) = pinned;
    }

    // acceleration_max (header): intersect after the collapse. std::max(l, −m)
    // returns l when l is NaN (the comparison is false), so a NaN row stays
    // NaN (NUM-7); an infinite one is kept out of the cut by finite_box. A
    // finite box beyond ±a_max is cut to the edge.
    if (has_a_max_) {
      const double m = a_max_(i);
      const bool finite_box = std::isfinite(l_block(i)) && std::isfinite(u_block(i));
      l_block(i) = std::max(l_block(i), -m);
      u_block(i) = std::min(u_block(i), m);
      if (finite_box && l_block(i) > u_block(i)) {
        ++cut;
        const double edge = l_block(i) > m ? m : -m;
        l_block(i) = edge;
        u_block(i) = edge;
      }
    }

    // The sides the viability bound set in the final box: a collapsed or cut
    // row, or one acceleration_max tightened, was set by something else.
    const bool ub_viab = ub_by_viab && u_block(i) == a_pos_ub_(i);
    const bool lb_viab = lb_by_viab && l_block(i) == a_pos_lb_(i);
    viab_ub_side_(i) = ub_viab ? u_block(i) : std::numeric_limits<double>::infinity();
    viab_lb_side_(i) = lb_viab ? l_block(i) : -std::numeric_limits<double>::infinity();
    viab_bound += (ub_viab ? 1 : 0) + (lb_viab ? 1 : 0);

    const double width = u_block(i) - l_block(i);
    if (std::isfinite(width) && width < min_width) {
      min_width = width;
      min_width_row = i;
    }
  }
  inverted_count_ = inverted;
  cut_count_ = cut;
  viability_bound_count_ = viab_bound;
  non_viable_count_ = non_viable;
  min_width_ = min_width;
  min_width_row_ = min_width_row;
  ++assembly_count_;
}

void JointLimitConstraint::MinSlack(const ContactState& /*contacts*/,
                                    const Eigen::Ref<const Eigen::MatrixXd>& C_block,
                                    const Eigen::Ref<const Eigen::VectorXd>& l_block,
                                    const Eigen::Ref<const Eigen::VectorXd>& u_block,
                                    const Eigen::VectorXd& x, WbcMargins& margins) const noexcept {
  for (Eigen::Index i = 0; i < C_block.rows(); ++i) {
    LowerTo(margins.joint_accel_box, RowSlack(C_block, l_block, u_block, x, i));
  }
}

}  // namespace rtc::tsid
