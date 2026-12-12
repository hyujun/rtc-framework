// ── ClosedChainGravity: loop-consistent joint gravity at a measured root pose ──
//
// The gravity torque a position-servoed group needs as feedforward when its
// joints sit in loop closures (an extended URDF's hand) and the model's root
// may be a free flyer whose pose is measured: for each requested independent
// joint k
//
//     g_a[k] = G(:, k)ᵀ · g_full(q_eval)
//
// with G the velocity reduction map of the loops (v_full = G v_a) and g_full
// the spanning-tree gravity at q_eval = the loop-consistent projection with
// the MEASURED root pose and the measured joints outside the loops written in.
//
// Why not RtClosedChainHandle::UpdateDynamics: its reduced gravity holds a
// free-flyer root at the seed pose (WD-38 in that header), i.e. an upright
// base, and pays a CRBA nobody here reads. Only Update() is used: it commits
// the projection and G (rt_closed_chain_handle.hpp).
//
// Why the substitution is exact: a closure's constraint rows are built from
// joint Jacobians in the frame of one of its links, so every joint upstream of
// both constraint frames (the root, the legs, the arm carrying the hand) has a
// zero column — neither G nor the projected loop-passive joints depend on them.
// The same fact lets the projection run with every joint OUTSIDE the requested
// groups frozen at the seed: their measured values go into q_eval only. A
// moving leg then cannot trip the handle's seed-increment clamp (a `held` tick)
// for a hand that did not move.
//
// The groups (device rosters) are refreshed independently: a group whose bit
// is clear in Evaluate's `refresh_groups` keeps its previous joint values in
// the projection, so a hand without a sample of its own neither moves the
// shared projection nor blocks another hand's gravity.
//
// Hold policy: a tick whose projection is held or singular (the handle's
// Status), or whose result is not finite, commits nothing — Gravity() keeps
// the last committed vector and Evaluate() says so. Before the first committed
// tick Gravity() is zero and must not be used (the handle's G has no
// loop-passive rows until its first committed Update, and its default Status
// reads as fresh — so the caller gates on Evaluate's return, never on the
// handle). A model without loop closures needs no handle: g_full is read at
// the joint's velocity index.
//
// RT contract: Configure allocates (non-RT); Evaluate and the accessors are
// noexcept and heap-free, single-threaded (the caller's RT thread).
#pragma once

#include "rtc_urdf_bridge/rt_closed_chain_handle.hpp"

// Pinocchio 헤더 (경고 억제)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/constraints.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace integrated_bringup {

class ClosedChainGravity {
 public:
  /// What one Evaluate did.
  struct Status {
    bool fresh{false};     ///< this tick's gravity was committed
    bool held{false};      ///< the projection did not commit (the handle's `held`)
    bool singular{false};  ///< the projection is near a singular assembly
    int held_ticks{0};     ///< the handle's consecutive held ticks (0 without loops)
  };

  ClosedChainGravity() = default;
  ClosedChainGravity(ClosedChainGravity&&) noexcept = default;
  ClosedChainGravity& operator=(ClosedChainGravity&&) noexcept = default;
  ClosedChainGravity(const ClosedChainGravity&) = delete;
  ClosedChainGravity& operator=(const ClosedChainGravity&) = delete;
  ~ClosedChainGravity() = default;

  /// @brief Build the projection and the index maps (non-RT).
  /// @param model        the spanning-tree model, loop-passive joints included
  ///                     (PinocchioModelBuilder::GetFullModel)
  /// @param constraints  its loop closures (GetConstraintModels); empty = no loop
  /// @param actuated_ids the closure's independent joints (GetClosureActuatedJointIds)
  /// @param q_seed       the closure's loop-consistent seed (GetClosureReferenceConfig;
  ///                     empty = neutral)
  /// @param input_joints the caller's configuration layout after the root: Evaluate's
  ///                     q_in is [root (7 entries when the root is a free flyer, none
  ///                     otherwise); q of input_joints[i], one per joint]. Every joint
  ///                     must be a one-DoF joint of `model`
  /// @param groups       the joints to report, per group (a device roster, its order);
  ///                     each one an input joint, an independent joint of the closure
  ///                     when there are loops, and in no other group. At most 32 groups
  /// @throws std::invalid_argument naming the joint on any of the above, or the
  ///         handle's own refusal (an ill-posed closure)
  void Configure(std::shared_ptr<const pinocchio::Model> model,
                 const std::vector<pinocchio::RigidConstraintModel>& constraints,
                 const std::vector<pinocchio::JointIndex>& actuated_ids,
                 const Eigen::VectorXd& q_seed, const std::vector<std::string>& input_joints,
                 const std::vector<std::vector<std::string>>& groups);

  /// @brief One tick: refresh the groups named in `refresh_groups` (bit g = group g)
  ///        from q_in, project, and evaluate the gravity at q_in's root and joints.
  /// @param q_in the configuration in the Configure layout; shorter than that →
  ///        nothing is committed (held)
  [[nodiscard]] Status Evaluate(std::span<const double> q_in,
                                std::uint32_t refresh_groups) noexcept;

  /// @return the last committed gravity of group g [N·m], its roster order; zeros
  ///         before the first committed tick; empty for an unknown group
  [[nodiscard]] std::span<const double> Gravity(std::size_t group) const noexcept;

  [[nodiscard]] bool configured() const noexcept { return model_ != nullptr; }

  [[nodiscard]] std::size_t num_groups() const noexcept { return group_offset_.size(); }

  /// @return whether the model has loop closures (a projection runs each tick)
  [[nodiscard]] bool has_loops() const noexcept { return handle_ != nullptr; }

 private:
  std::shared_ptr<const pinocchio::Model> model_;
  std::unique_ptr<rtc_urdf_bridge::RtClosedChainHandle> handle_;
  std::unique_ptr<pinocchio::Data> data_;
  int root_nq_{0};
  int num_inputs_{0};

  // Input joint i: its q index in the model, and whether it is reported (then
  // its value reaches q_eval through the projection, not directly).
  std::vector<int> input_q_idx_;
  std::vector<bool> input_reported_;

  // Reported joint n (groups concatenated): its input index, its group, its
  // independent coordinate k (loops) or its velocity index (no loops).
  std::vector<int> out_input_;
  std::vector<std::uint32_t> out_group_;
  std::vector<int> out_col_;
  std::vector<std::size_t> group_offset_;
  std::vector<std::size_t> group_size_;

  Eigen::VectorXd q_a_;      ///< the projection's input, independent order (seed outside groups)
  Eigen::VectorXd q_eval_;   ///< where gravity is evaluated (nq)
  std::vector<double> tmp_;  ///< this tick's result before the finiteness check
  std::vector<double> gravity_;
};

}  // namespace integrated_bringup
