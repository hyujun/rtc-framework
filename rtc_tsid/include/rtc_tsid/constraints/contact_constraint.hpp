#pragma once

#include "rtc_tsid/core/constraint_base.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/spatial/se3.hpp>
#pragma GCC diagnostic pop

#include <cstdint>
#include <vector>

namespace rtc::tsid {

// ────────────────────────────────────────────────
// Contact acceleration constraint
//
// 각 active contact i: Jc_i · a + dJc_i · v = a_c*_i
//   point: Jc_i = J[:3, :] → 3행
//   surface: Jc_i = J[:6, :] → 6행
//
// eq_dim = Σ active_contact_dim_i
// ineq_dim = 0
//
// a_c* is zero unless the Baumgarte stabilisation is configured (YAML below):
// then a_c* = −Kp ⊙ e − Kd ⊙ v_c with e = [p − p*, log3(R R*ᵀ)] (world axes,
// the separated SplitWorld error), v_c the contact frame's LOCAL_WORLD_ALIGNED
// twist (J·v), and the anchor (p*, R*) the frame's pose latched on the tick the
// contact became active (`active` false → true; a contact active from Init
// latches on the first Compute). The anchor stays until the contact goes
// inactive and comes back, Reset(), or the constraint itself is turned back
// on by a phase preset (while it was off nothing watched the contacts, so the
// feet may have moved: every anchor is dropped and latched anew). A pose that
// is not finite on the edge tick is not latched (the term is skipped that
// tick; the latch waits for a finite pose). Relatch(i) drops one contact's
// anchor while it stays active (the next ComputeEquality latches the pose it
// has then) and SetAnchorStiffness(i, s) scales that contact's Kp per axis
// (a_c* = −(Kp ⊙ s) ⊙ e − Kd ⊙ v_c; s = 1, the default, is the plain term bit
// for bit) — for an owner that knows better than the activation edge when the
// contact really closed. Reset() puts every scale back to 1. `terrain_height` (optional)
// replaces the latched z so the foot is held at the ground, not where it
// touched. A point contact uses the first three rows (and gains). With every
// gain zero (or no `baumgarte:` key) the term is skipped entirely — same
// bytes as before, no latch. Near a rotation error of π log3 flips its axis
// (the SplitWorld cut): a stance foot does not get there.
//
// The rows of a contact that is not active (`active` false — a ramping
// contact with activation > 0 is active) are `inactive_lambda`'s:
//   regularize (default) — 0 = 0. No row touches that contact's λ; only the
//                          formulation's 1e-8 Hessian regularisation does, so
//                          the solver leaves it wherever its start put it.
//   zero                 — I · λ_i = 0 on the same rows (the row count does not
//                          change): the contact carries no force in the QP
//                          itself, not only in the τ recovered from it. Needs a
//                          solver whose warm start resets its proximal step
//                          (solver.warm_start: previous_result_reset_mu —
//                          BuildConstraints refuses the pair otherwise): with
//                          the previous-result warm start these rows switching
//                          on and off make ProxQP return non-optimal solutions.
//
// soft_axes (optional, six 0 / 1, [lin; ang] world axes, default all 0): an
// axis set to 1 leaves its row of every contact out of the equality — the row
// is written 0 = 0, so the row count, the λ pairing (λ_i at column nv + row)
// and inactive_lambda's rows are what they were. The same target a_c* on that
// axis is then a cost, `ContactSoftTask` (w · ‖J_c,k · a + J̇_c,k · v − a_c*,k‖²),
// which reads the anchor, the gains and the stiffness scale from here: one
// target, posed hard or soft per axis. With every axis 0 the rows are the
// ones above, bit for bit. A point contact (3 rows) reads the first three.
//
// UpdateTargets() latches the anchors and computes a_c* for the tick; both
// ComputeEquality and the soft task call it (the formulation assembles the
// tasks before the constraints). Called again with the same cache and
// contacts it leaves the same state, so the two calls agree.
//
// YAML (`contact_accel`, every key optional):
//   baumgarte: {kp: <scalar | 6>, kd: <scalar | 6>}   # ≥ 0, finite
//   terrain_height: 0.0                                # [m]
//   inactive_lambda: regularize                        # regularize | zero
//   soft_axes: [0, 0, 0, 0, 0, 0]                      # 0 = hard row, 1 = soft
// ────────────────────────────────────────────────
class ContactConstraint final : public ConstraintBase {
 public:
  enum class InactiveLambda : std::uint8_t { kRegularize, kZero };

  [[nodiscard]] std::string_view Name() const noexcept override { return "contact_accel"; }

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

  // Drop every latched anchor (the next Compute latches each active contact
  // anew) and put every anchor stiffness scale back to 1.
  void Reset() noexcept override;

  // Drop contact `i`'s anchor: the next ComputeEquality that finds it active
  // latches the pose it has then. Nothing without the Baumgarte term or for
  // an `i` past the slots. RT-safe.
  void Relatch(std::size_t i) noexcept {
    if (i < slots_.size()) {
      slots_[i].latched = false;
    }
  }

  // The per-axis scale of contact `i`'s Kp ([lin; ang], world axes; header).
  // Finite and ≥ 0 is the caller's to keep; kept across activations until
  // changed or Reset(). Nothing for an `i` past the slots. RT-safe.
  void SetAnchorStiffness(std::size_t i, const Eigen::Matrix<double, 6, 1>& scale) noexcept {
    if (i < slots_.size()) {
      slots_[i].kp_scale = scale;
    }
  }

  [[nodiscard]] const Eigen::Matrix<double, 6, 1>& AnchorStiffness(std::size_t i) const noexcept {
    return slots_[i].kp_scale;
  }

  void OnEnabled() noexcept override { Reset(); }

  // ContactManagerConfig 참조 설정 (init 후 호출) — allocates the per-contact
  // anchor slots (not RT).
  void SetContactManager(const ContactManagerConfig* manager);

  [[nodiscard]] bool BaumgarteEnabled() const noexcept { return baumgarte_; }

  // Latch the anchors and compute a_c* of every contact for this tick (header).
  // Idempotent for one cache and contact state. RT-safe.
  void UpdateTargets(const PinocchioCache& cache, const ContactState& contacts) noexcept;

  // The soft_axes mask ([lin; ang]; 1 = the axis is a cost, not a row).
  [[nodiscard]] const Eigen::Matrix<int, 6, 1>& SoftAxes() const noexcept { return soft_axes_; }

  [[nodiscard]] bool HasSoftAxes() const noexcept { return has_soft_axes_; }

  // Soft rows of a contact with `cdim` rows (the soft axes among its first cdim).
  [[nodiscard]] int SoftRowCount(int cdim) const noexcept {
    int n = 0;
    for (int k = 0; k < cdim && k < 6; ++k) {
      n += soft_axes_(k);
    }
    return n;
  }

  // Whether a_c* of contact `i` holds a Baumgarte term this tick (the term is
  // on and the anchor is latched); false past the slots.
  [[nodiscard]] bool HasTarget(std::size_t i) const noexcept {
    return i < slots_.size() && slots_[i].has_target;
  }

  [[nodiscard]] const ContactManagerConfig* Manager() const noexcept { return manager_; }

  [[nodiscard]] InactiveLambda InactiveLambdaMode() const noexcept { return inactive_lambda_; }

  // The anchor of contact `i` and whether one is latched (diagnostics / tests).
  [[nodiscard]] bool AnchorLatched(std::size_t i) const noexcept {
    return i < slots_.size() && slots_[i].latched;
  }

  [[nodiscard]] const pinocchio::SE3& Anchor(std::size_t i) const noexcept {
    return slots_[i].anchor;
  }

  // e = [p − p*, log3(R R*ᵀ)] of contact `i` on the last ComputeEquality that
  // had an anchor for it (world axes; exactly zero on the tick the anchor was
  // latched). Meaningful only while AnchorLatched(i) — a contact that is
  // inactive, or whose anchor is still waiting, keeps the last value.
  [[nodiscard]] const Eigen::Matrix<double, 6, 1>& AnchorError(std::size_t i) const noexcept {
    return slots_[i].error;
  }

  // How many times ComputeEquality wrote this constraint's rows. A reader of
  // the accessors here tells "assembled on this solve" from "left from an
  // earlier one" (a skipped tick, the constraint off) by whether it moved.
  [[nodiscard]] std::uint64_t AssemblyCount() const noexcept { return assembly_count_; }

  // a_c* of contact `i` on the last ComputeEquality (zero when inactive or off).
  [[nodiscard]] const Eigen::Matrix<double, 6, 1>& TargetAcceleration(
      std::size_t i) const noexcept {
    return slots_[i].a_star;
  }

 private:
  int nv_{0};
  const ContactManagerConfig* manager_{nullptr};
  bool baumgarte_{false};
  bool use_terrain_{false};
  InactiveLambda inactive_lambda_{InactiveLambda::kRegularize};
  double terrain_height_{0.0};
  Eigen::Matrix<double, 6, 1> kp_{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<double, 6, 1> kd_{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<int, 6, 1> soft_axes_{Eigen::Matrix<int, 6, 1>::Zero()};
  bool has_soft_axes_{false};

  // Per contact slot [max_contacts]: the anchor latched while active, the
  // last a_c* (zero when inactive, off, or waiting for a finite pose) and the
  // pose error it was computed from.
  struct Slot {
    pinocchio::SE3 anchor{pinocchio::SE3::Identity()};
    Eigen::Matrix<double, 6, 1> a_star{Eigen::Matrix<double, 6, 1>::Zero()};
    Eigen::Matrix<double, 6, 1> error{Eigen::Matrix<double, 6, 1>::Zero()};
    Eigen::Matrix<double, 6, 1> kp_scale{Eigen::Matrix<double, 6, 1>::Ones()};
    bool latched{false};
    bool has_target{false};  // a_star holds the Baumgarte term this tick
  };

  std::vector<Slot> slots_;
  std::uint64_t assembly_count_{0};
};

}  // namespace rtc::tsid
