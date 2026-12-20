#ifndef RTC_MPC_OCP_CAPSULE_BARRIER_COST_HPP_
#define RTC_MPC_OCP_CAPSULE_BARRIER_COST_HPP_

/// @file capsule_barrier_cost.hpp
/// @brief The capsule-pair self-collision barrier of the kinodynamic OCP: the
///        piecewise-polynomial barrier (`PolynomialBarrier`, barrier_costs.hpp)
///        on the signed distances of the named pair groups of a capsule spec
///        (`rtc_urdf_bridge::CapsuleModel`), evaluated by a
///        `rtc_urdf_bridge::CapsuleWorkspace`.
///
/// ## Cost
///
/// Group g carries its own barrier `B_g` (μ_g, δ_g) and margin `s_g ≥ 0`
/// [m]; pair p of group g has the margin `h_p = d_p − s_g`, with `d_p` the
/// signed capsule distance (negative inside). The cost is
///
///   `Σ_g Σ_{p∈g} B_g(h_p)`,
///
/// zero, with its derivatives, while every pair keeps `d_p ≥ s_g + δ_g`.
/// Gradient `Σ B'_g(h_p)·∇d_p` on the configuration tangent (`Lx.head(nv)`;
/// `∇d_p` is the workspace's, which is the q part of the state tangent of
/// `MultibodyPhaseSpace`). Hessian Gauss–Newton, `Σ B''_g(h_p)·∇d_p ∇d_pᵀ`
/// on the `nv × nv` block (PSD; the dropped curvature of `d_p` is of the order
/// `(δ − h)/(d + r)` of the kept term in the band). Everything else of the
/// gradient and Hessian is zero. The two axes of a pair nearly parallel make
/// the nearest points jump: `d_p` stays continuous, `∇d_p` does not.
///
/// A pair the workspace cannot measure (`PairValid` false — coal failed, or
/// the nearest points coincide and the normal is zero) counts as the deepest
/// penetration of its two capsules, `d_p = −(r_a + r_b)`, with zero gradient:
/// the limit of the value where two axes cross.
///
/// ## Activation
///
/// `kAlways`: every node. `kContactReleased`: only while the bound ODE has a
/// contact out of stance (read at `evaluate`, as `CollisionBarrierCost`);
/// in full stance value, gradient and Hessian are zero.
///
/// ## Order of the calls
///
/// `evaluate` runs forward kinematics, places the capsules and measures every
/// pair. `computeGradients` runs `computeJointJacobians` at its `x` and
/// assembles the gradient from the distances, nearest points and normals of
/// the last `evaluate` on the same data — it assumes that `evaluate` was at
/// the same `x` (as the other barrier costs). `x`'s configuration is used as
/// given: a floating base's quaternion is not normalised, so it must be unit
/// (the solver's own iterates are, through the phase space's integrate); a
/// scaled one scales the placements and so `d_p`. `computeHessians` reuses the
/// distance gradients `computeGradients` left; without one since the last
/// `evaluate` of an active node it writes NaN.
///
/// ## Failure
///
/// Unbound, or the workspace refusing the ODE's model (its fingerprint):
/// value, gradient block and Hessian block NaN, so the solver rejects the
/// point instead of reading a zero.
///
/// ## Real time
///
/// Construction and `createData` allocate and may throw (configure time: one
/// workspace per stage data). `evaluate`, `computeGradients` and
/// `computeHessians` are noexcept in effect — no allocation, no throw, no
/// logging — and run on the MPC thread and its solver workers, one data per
/// stage.

#include "rtc_mpc/dynamics/kinodynamic_dynamics.hpp"
#include "rtc_mpc/ocp/barrier_costs.hpp"
#include "rtc_urdf_bridge/collision/capsule_model.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <aligator/core/cost-abstract.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rtc::mpc {

/// @brief When @ref CapsuleBarrierCost acts (file comment).
enum class CapsuleBarrierActivation : std::uint8_t {
  kAlways,           ///< every node, every mode
  kContactReleased,  ///< only while a contact of the bound ODE is out of stance
};

/// @brief One pair group of @ref CapsuleBarrierCost and its barrier.
struct CapsuleBarrierGroup {
  std::string name;             ///< a `pair_groups` name of the spec
  PolynomialBarrier barrier{};  ///< μ > 0, δ > 0 [m]
  double margin{0.0};           ///< s ≥ 0 [m]: the barrier acts on `d − s`
};

/// @brief Evaluation buffers of one @ref CapsuleBarrierCost (one per stage).
struct CapsuleBarrierData : aligator::CostDataAbstractTpl<double> {
  using Base = aligator::CostDataAbstractTpl<double>;

  /// @brief What the last `evaluate` found.
  enum class Status : std::uint8_t {
    kUnevaluated,  ///< no `evaluate` yet
    kInactive,     ///< full stance under `kContactReleased`: everything zero
    kActive,       ///< measured
    kFailed,       ///< unbound, or the workspace refused the model: NaN
  };

  CapsuleBarrierData(int ndx, int nu, const pinocchio::Model& model);

  pinocchio::Data pin_data;
  rtc_urdf_bridge::CapsuleWorkspace workspace;  ///< bound by `createData`
  std::vector<int> pair_group;                  ///< each bound pair's group (cost order)
  std::vector<double> invalid_distance;         ///< each pair's `−(r_a + r_b)` [m]
  std::vector<double> h;                        ///< each pair's `d − s` at `evaluate` [m]
  Status status{Status::kUnevaluated};
  bool gradients_fresh{false};  ///< `computeGradients` ran after the last `evaluate`
};

/// @brief The capsule-pair self-collision barrier (file comment).
class CapsuleBarrierCost final : public aligator::CostAbstractTpl<double> {
 public:
  using Base = aligator::CostAbstractTpl<double>;
  using Space = KinodynamicDynamics::Space;
  using Ode = KinodynamicDynamics::Ode;
  using CostData = aligator::CostDataAbstractTpl<double>;
  using CapsuleModel = rtc_urdf_bridge::CapsuleModel;

  /// @brief Over @p ode's model, the @p groups of @p spec. Unbound — `Bind`
  ///        before `createData` (also under `kAlways`: the bound ODE gives
  ///        the model). Binds a trial workspace on the ODE's model. Allocates.
  /// @throws std::invalid_argument for a null spec, no group, a group twice
  ///         or not in the spec, a barrier `μ` or `δ` not finite and > 0, a
  ///         margin not finite and ≥ 0, or a group that does not bind on the
  ///         model (a missing link, two capsules on one joint) or binds
  ///         another number of pairs than the spec lists for it.
  CapsuleBarrierCost(const Space& space, const Ode& ode, std::shared_ptr<const CapsuleModel> spec,
                     std::vector<CapsuleBarrierGroup> groups, CapsuleBarrierActivation activation);

  /// @return false, leaving the binding unchanged, for an ODE of another
  ///         contact list or model structure. Null unbinds.
  [[nodiscard]] bool Bind(const Ode* ode) noexcept;

  [[nodiscard]] const Ode* bound_ode() const noexcept { return ode_; }

  /// @return the pairs of every group together (each stage data binds these).
  [[nodiscard]] int n_pairs() const noexcept { return n_pairs_; }

  [[nodiscard]] const std::vector<CapsuleBarrierGroup>& groups() const noexcept { return groups_; }

  [[nodiscard]] CapsuleBarrierActivation activation() const noexcept { return activation_; }

  /// @return the distance from which no group acts, `max_g (s_g + δ_g)` [m]
  ///         (the workspace's gradient cutoff).
  [[nodiscard]] double cutoff() const noexcept { return cutoff_; }

  [[nodiscard]] const std::shared_ptr<const CapsuleModel>& spec() const noexcept { return spec_; }

  void evaluate(const ConstVectorRef& x, const ConstVectorRef& u, CostData& data) const override;
  /// @brief After the `evaluate` of the same `(x, u)` on the same data.
  void computeGradients(const ConstVectorRef& x, const ConstVectorRef& u,
                        CostData& data) const override;
  /// @brief After `computeGradients` (it reuses the distance gradients that left).
  void computeHessians(const ConstVectorRef& x, const ConstVectorRef& u,
                       CostData& data) const override;

  /// @throws std::logic_error while unbound; std::runtime_error if the
  ///         workspace does not bind as the trial did. Allocates.
  [[nodiscard]] std::shared_ptr<CostData> createData() const override;

  /// @brief Bind @p ws (unbound) to the pair groups @p group_names of @p spec
  ///        on @p model only — no base pair, no ball — and check that every
  ///        group binds exactly the pairs the spec lists for it.
  /// @return empty on success, else why (names included). Allocates.
  [[nodiscard]] static std::string BindGroups(rtc_urdf_bridge::CapsuleWorkspace& ws,
                                              const std::shared_ptr<const CapsuleModel>& spec,
                                              const pinocchio::Model& model,
                                              const std::vector<std::string>& group_names);

 private:
  [[nodiscard]] std::vector<std::string> GroupNames() const;

  std::shared_ptr<const CapsuleModel> spec_;
  std::vector<CapsuleBarrierGroup> groups_;
  CapsuleBarrierActivation activation_{CapsuleBarrierActivation::kAlways};
  std::vector<int> group_of_spec_group_;  ///< spec group → cost group, −1 when not chosen
  double cutoff_{0.0};
  int n_pairs_{0};
  std::vector<pinocchio::FrameIndex> contact_ids_;
  int nq_{0};
  int njoints_{0};
  int nframes_{0};
  const Ode* ode_{nullptr};  // non-owning; the stage's ODE
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_OCP_CAPSULE_BARRIER_COST_HPP_
