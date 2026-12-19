#pragma once

#include "rtc_tsid/core/constraint_base.hpp"

#include <cstdint>
#include <limits>
#include <vector>

namespace rtc::tsid {

// ────────────────────────────────────────────────
// Acceleration-level joint limit constraint — ONE-TICK reachability of the
// position and velocity limits by default; with `viability_acceleration` the
// position side is the multi-step viability bound of Del Prete 2018 instead
// (below). The one-tick box only asks that the next sample respect q / v
// limits, which is why a joint can still be parked inside the margin band.
//
// Position limit → acceleration bound. With Δ_u = q_max_i − q_i − v_i·dt and
// Δ_l = q_min_i − q_i − v_i·dt (where q lands at a = 0):
//   a_i ≤ Δ_u / dt²   if Δ_u ≥ 0,   a_i ≤ 2·Δ_u / dt²   if Δ_u < 0
//   a_i ≥ Δ_l / dt²   if Δ_l ≤ 0,   a_i ≥ 2·Δ_l / dt²   if Δ_l > 0
// Why (#1019): nothing in the stack integrates a_opt — the plant does. A
// plant that holds a over the control period in N semi-implicit substeps of
// dt/N moves q by v·dt + c·a·dt², c = (1 + 1/N)/2 ∈ (½, 1] (N = 1: MuJoCo's
// Euler at one step per period; N → ∞: a continuous plant). The bound that
// keeps q⁺ inside the limit for every such c is Δ/(c·dt²) at its tightest:
// c = 1 while the joint would stay inside at a = 0, c = ½ once it would not.
// Continuous at Δ = 0. Not covered: a plant whose step is longer than the
// control period, and the step after next (one-tick reachability only).
// Velocity limit → acceleration bound  (v⁺ = v + a·dt):
//   a_i ≥ (v_min_i - v_i) / dt
//   a_i ≤ (v_max_i - v_i) / dt
// One row per actuated joint: l_i = max(pos_lb, vel_lb), u_i = min(pos_ub,
// vel_ub), C row i = e_(n_base + i) (C = [I_nv | 0] on a fixed base).
//
// Inside the position-margin band the two cross (l_i > u_i). The row is then
// collapsed onto the velocity bound it crossed (l = u = vel_lb at the upper
// limit, vel_ub at the lower): the box stays non-empty and the QP is asked to
// reverse the joint toward the range at its velocity limit within one tick
// (#551). That acceleration, |v_lim − v| / dt, is a violent command: the QP
// stays solvable with hard torque limits (the other joints redistribute the
// coupled torque — test_tsid_wqp pins this), but the collapse is a safety net,
// not a substitute for keeping joints out of the band. InvertedCount() says
// how many rows needed it this tick. Config: dt (the control period: a
// consumer that knows its rate passes 1/control_rate and refuses a YAML dt
// that disagrees — DemoWbcController does), position_margin, velocity_margin.
// Keep position_margin SMALLER than the margin of whatever generates the
// position reference — a joint parked at that margin otherwise sits in this
// band on every tick.
//
// `viability_acceleration` D (optional, scalar or one value per row, > 0,
// each ≤ acceleration_max when that is set): the position bound becomes
// "after this tick the joint can still stop before the (margined) limit
// braking at D" — Del Prete, RA-L 3(1) 2018. At the upper side, with
// q⁺ = q + v·dt + c·a·dt², v⁺ = v + a·dt and d = q_max − q:
//   (v⁺)² ≤ 2·D·(q_max − q⁺) whenever v⁺ ≥ 0, i.e. a ≤ max(−v/dt, r_c),
//   r_c = −v/dt − c·D + √Δ_c / (2·dt²),
//   Δ_c = 8·D·dt²·d + 8·(c − 1)·D·dt³·v + 4·c²·D²·dt⁴.
// The substep factor c ∈ [½, 1] (above) is taken at its worst: c = 1 when
// r_1 ≥ 0, c = ½ otherwise. A state from which braking at D no longer stops
// in time (r_c < −D, or Δ < 0: a = −D itself breaks the condition) is past
// viability; its bound is max(−v/dt, −D) — brake at D and let the joint run
// about v²/2D into the margin band rather than ask for braking harder than D
// (the bound is continuous there, at r_c = −D). Past the limit itself (d < 0) the bound is
// also at most max(one-tick bound, −D): the joint is taken back into range at up to D rather
// than left at rest in the band (continuous at d = 0). The lower side mirrors (d = q − q_min,
// velocity −v). A viable state also keeps the one-tick position bound (the condition says nothing
// once v⁺ < 0, where a stop within the tick can still carry q past the limit under c = ½); a state
// past viability takes the brake alone. The velocity bounds, the band collapse and acceleration_max
// follow as above. ViabilityBoundCount() counts the box sides this bound set (tighter than the
// one-tick and velocity bounds, and left so by the collapse and acceleration_max);
// ViabilityActiveCount() those a solution sits on. Without the key nothing changes.
//
// `acceleration_max` (optional, scalar or one value per row, > 0): a plain
// |a_i| ≤ a_max_i cut into the same row — the box is intersected AFTER the
// collapse above, the lower side first (std::max keeps a non-finite l, NUM-7).
// A collapsed row pinned beyond ±a_max is cut to ±a_max (CutCount()), as is
// a box that lies entirely beyond it; a non-finite box (NaN or ±inf from the
// state) is left as it is (NUM-7). Without the key nothing changes.
//
// Floating-base: the free-flyer's DoF get no row (IneqDim = nv − n_base_v). Init
// requires every non-root joint (every joint on a fixed base) to be 1-DoF, so
// joint i's q and v entries pair up; anything else throws.
// ────────────────────────────────────────────────
class JointLimitConstraint final : public ConstraintBase {
 public:
  [[nodiscard]] std::string_view Name() const noexcept override { return "joint_limit"; }

  void Init(const pinocchio::Model& model, const RobotModelInfo& robot_info, PinocchioCache& cache,
            const YAML::Node& constraint_config) override;

  [[nodiscard]] int EqDim(const ContactState& contacts) const noexcept override;
  [[nodiscard]] int IneqDim(const ContactState& contacts) const noexcept override;
  [[nodiscard]] int MaxEqDim(const ContactManagerConfig& contacts) const noexcept override;
  [[nodiscard]] int MaxIneqDim(const ContactManagerConfig& contacts) const noexcept override;

  void ComputeEquality(const PinocchioCache& cache, const ContactState& contacts,
                       const RobotModelInfo& robot_info, int n_vars,
                       Eigen::Ref<Eigen::MatrixXd> A_block,
                       Eigen::Ref<Eigen::VectorXd> b_block) noexcept override;

  void ComputeInequality(const PinocchioCache& cache, const ContactState& contacts,
                         const RobotModelInfo& robot_info, int n_vars,
                         Eigen::Ref<Eigen::MatrixXd> C_block, Eigen::Ref<Eigen::VectorXd> l_block,
                         Eigen::Ref<Eigen::VectorXd> u_block) noexcept override;

  // Every row lowers joint_accel_box.
  void MinSlack(const ContactState& contacts, const Eigen::Ref<const Eigen::MatrixXd>& C_block,
                const Eigen::Ref<const Eigen::VectorXd>& l_block,
                const Eigen::Ref<const Eigen::VectorXd>& u_block, const Eigen::VectorXd& x,
                WbcMargins& margins) const noexcept override;

  // Rows of the last ComputeInequality whose assembled box was empty
  // (l_i > u_i) before any repair. Rows with non-finite q_i / v_i are not
  // counted. Diagnostic only — read by the controller's wbc_diag log (#551).
  [[nodiscard]] int InvertedCount() const noexcept { return inverted_count_; }

  // The period the box integrates over (YAML `dt`, default 0.002 s).
  [[nodiscard]] double Dt() const noexcept { return dt_; }

  // Rows of the last ComputeInequality whose box was cut to ±acceleration_max
  // because it lay beyond it (a collapsed row included). 0 without the key.
  [[nodiscard]] int CutCount() const noexcept { return cut_count_; }

  [[nodiscard]] bool AccelerationMaxEnabled() const noexcept { return has_a_max_; }

  [[nodiscard]] bool ViabilityEnabled() const noexcept { return has_viability_; }

  // Box sides of the last ComputeInequality the viability bound set (header);
  // 0 without `viability_acceleration`. Far from the limits with a small D
  // most rows count: the bound is set but not reached.
  [[nodiscard]] int ViabilityBoundCount() const noexcept { return viability_bound_count_; }

  // Of those sides, the ones the acceleration `a` [nv] sits on: within
  // tol · max(1, |side|) of it or beyond. Read after the solve with its
  // a_opt; 0 without the key, before any assembly, or when a is shorter than nv.
  [[nodiscard]] int ViabilityActiveCount(const Eigen::Ref<const Eigen::VectorXd>& a,
                                         double tol) const noexcept;

  // Rows of the last ComputeInequality past viability (braking at D cannot
  // stop before the limit); 0 without the key.
  [[nodiscard]] int NonViableCount() const noexcept { return non_viable_count_; }

  // The narrowest box of the last ComputeInequality, u_i − l_i after every
  // repair [rad/s²], and its row (row i is actuated joint i; the first of
  // equal rows). 0 is a collapsed or cut row: that joint's acceleration is
  // dictated. Rows that are not finite are skipped; +inf and −1 when no row
  // was finite or none was assembled yet. They are the rows the solve was
  // given, so they exist on a tick whose solve failed. They stay as they are
  // while the rows are not assembled (a skipped tick, the constraint off):
  // AssemblyCount() tells the two apart.
  [[nodiscard]] double MinBoxWidth() const noexcept { return min_width_; }

  [[nodiscard]] int MinBoxWidthRow() const noexcept { return min_width_row_; }

  // How many times ComputeInequality wrote the rows.
  [[nodiscard]] std::uint64_t AssemblyCount() const noexcept { return assembly_count_; }

 private:
  int nv_{0};
  int n_base_{0};  // velocity rows without a limit: RobotModelInfo::n_base_v
  int n_rows_{0};  // nv − n_base
  int inverted_count_{0};
  int cut_count_{0};
  double min_width_{std::numeric_limits<double>::infinity()};
  int min_width_row_{-1};
  std::uint64_t assembly_count_{0};
  bool has_a_max_{false};
  Eigen::VectorXd a_max_;  // [n_rows] when has_a_max_
  bool has_viability_{false};
  Eigen::VectorXd a_viab_;  // [n_rows] D when has_viability_
  int viability_bound_count_{0};
  Eigen::VectorXd viab_ub_side_;  // [n_rows] upper side the viability bound set; +inf = none
  Eigen::VectorXd viab_lb_side_;  // [n_rows] lower side; −inf = none
  int non_viable_count_{0};
  std::vector<int> q_index_;  // [n_rows] q entry of row i

  double dt_{0.002};         // 제어 주기 (s)
  double margin_pos_{0.05};  // position limit margin (rad)
  double margin_vel_{0.1};   // velocity limit margin (rad/s)

  Eigen::VectorXd q_min_;        // [n_rows] (margin 적용 후)
  Eigen::VectorXd q_max_;        // [n_rows] (margin 적용 후)
  Eigen::VectorXd v_min_;        // [n_rows] (margin 적용 후, = -v_max + margin)
  Eigen::VectorXd v_max_limit_;  // [n_rows] (margin 적용 후, = v_max - margin)

  // Pre-allocated workspace
  Eigen::VectorXd a_pos_lb_;  // [n_rows]
  Eigen::VectorXd a_pos_ub_;  // [n_rows]
  Eigen::VectorXd a_vel_lb_;  // [n_rows]
  Eigen::VectorXd a_vel_ub_;  // [n_rows]
};

}  // namespace rtc::tsid
