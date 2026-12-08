#ifndef RTC_MPC_OCP_CONTACT_CONSTRAINTS_HPP_
#define RTC_MPC_OCP_CONTACT_CONSTRAINTS_HPP_

/// @file contact_constraints.hpp
/// @brief The contact wrench cone of the kinodynamic OCP (friction and centre
///        of pressure, `c ≤ 0` inside), at a row count that never depends on
///        the contact mode. The OCP penalises its margins with
///        `ContactConeBarrierCost`; it is not a hard constraint. What holds
///        a stance contact still and a swing contact on its plan is a cost
///        too (`ContactTrackingResidual`).
///
/// ## Fixed rows, active by mode
///
/// Every stage carries every contact's rows. A contact's mode is read from
/// the stage's own ODE (`Bind`) at `evaluate` and kept on the data, so the
/// value, the Jacobian and the dynamics always see the same mode. Rows of a
/// swing contact are inactive: value `−1` (`c ≤ 0` holds strictly) and
/// Jacobian `0`.
///
/// ## Wrench cone (`ContactWrenchConeResidual`, `c ≤ 0` inside)
///
/// Contact k owns `InequalityRows(force_size)` rows, active in stance. With
/// the wrench `W_k = [f; τ]` (world axes, moment about the frame origin — the
/// ODE's convention):
///
///   friction   c = √(f_x² + f_y² + ε) − μ·(f_z + f_grip)        (world axes)
///   CoP        c = −[ τ_x − y_min·F_z;  −τ_x + y_max·F_z;
///                     −τ_y − x_min·F_z;   τ_y + x_max·F_z ]     (6-D only)
///
/// with `[F; τ]_L = Rᵀ·[f; τ]` on the contact frame's own axes (`R` its
/// world rotation, `F_z = (Rᵀf)_z`): the centre of pressure inside the
/// rectangle `[x_min, x_max] × [y_min, y_max]`. `ε > 0` keeps the cone
/// differentiable at its apex (a normal force of at least `√ε/μ − f_grip`).
/// No `τ_z` bound.
///
/// The friction cone is on world axes (normal `+z`), as the reference
/// formulation has it: flat ground. A cone about a sloped terrain normal is
/// not modelled.
///
/// ## Lifetime, binding and real time
///
/// As `ContactTrackingResidual`: bind each stage's copy to that stage's ODE
/// after the problem is built and before its data is created (`createData`
/// throws `std::logic_error` while unbound); the bound ODE must outlive the
/// use. `Bind` and the accessors are noexcept and do not allocate; neither
/// do `evaluate` and `computeJacobians`. Unbound, every value and Jacobian
/// entry is NaN.

#include "rtc_mpc/dynamics/kinodynamic_dynamics.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <aligator/core/function-abstract.hpp>
#include <pinocchio/multibody/data.hpp>
#pragma GCC diagnostic pop

#include <memory>
#include <vector>

namespace rtc::mpc {

/// @brief The friction cone `√(f_x² + f_y² + ε) ≤ μ·(f_z + f_grip)`.
struct FrictionCone {
  double mu{0.0};              ///< friction coefficient, > 0
  double grip_force{0.0};      ///< [N] ≥ 0
  double regularization{0.0};  ///< ε [N²] > 0
};

/// @brief The centre-of-pressure rectangle on the contact frame's x-y plane
///        [m]; it contains the frame origin (`x_min < 0 < x_max`, same in y).
struct ContactRectangle {
  double x_min{0.0};
  double x_max{0.0};
  double y_min{0.0};
  double y_max{0.0};
};

/// @brief Evaluation buffers of one @ref ContactWrenchConeResidual.
struct ContactWrenchConeData : aligator::StageFunctionDataTpl<double> {
  using Base = aligator::StageFunctionDataTpl<double>;

  ContactWrenchConeData(int ndx, int nu, int nr, const KinodynamicDynamics::Ode& ode);

  pinocchio::Data pin_data;
  std::vector<char> stance;  ///< each contact's mode at the last `evaluate`
  bool evaluated{false};     ///< `evaluate` ran on this data while bound
  Eigen::Matrix<double, 6, Eigen::Dynamic> frame_jac;  ///< LOCAL frame Jacobian
  Eigen::Matrix<double, 3, Eigen::Dynamic> jw;         ///< world angular Jacobian
};

/// @brief The per-contact friction and centre-of-pressure inequality over
///        the kinodynamic input (and, through the contact frame's rotation,
///        the configuration).
class ContactWrenchConeResidual final : public aligator::StageFunctionTpl<double> {
 public:
  using Base = aligator::StageFunctionTpl<double>;
  using Ode = KinodynamicDynamics::Ode;
  using BaseData = aligator::StageFunctionDataTpl<double>;

  /// @return rows of one contact: friction 1 + CoP 4 (a 3-D contact: 1).
  [[nodiscard]] static constexpr int InequalityRows(int force_size) noexcept {
    return force_size == 6 ? 5 : 1;
  }

  /// @brief The value an inactive row holds.
  static constexpr double kInactiveValue = -1.0;

  /// @brief Unbound. @p friction and @p rectangle are taken as given (the
  ///        config loader checks them). Allocates (configure time).
  ContactWrenchConeResidual(const Ode& ode, const FrictionCone& friction,
                            const ContactRectangle& rectangle);

  /// @return false, leaving the binding unchanged, for an ODE of another
  ///         state, input, contact list or model structure. Null unbinds.
  [[nodiscard]] bool Bind(const Ode* ode) noexcept;

  [[nodiscard]] const Ode* bound_ode() const noexcept { return ode_; }

  [[nodiscard]] int n_contacts() const noexcept { return static_cast<int>(contact_ids_.size()); }

  [[nodiscard]] int force_size() const noexcept { return force_size_; }

  [[nodiscard]] int rows_per_contact() const noexcept { return InequalityRows(force_size_); }

  [[nodiscard]] const FrictionCone& friction() const noexcept { return friction_; }

  [[nodiscard]] const ContactRectangle& rectangle() const noexcept { return rectangle_; }

  void evaluate(const ConstVectorRef& x, const ConstVectorRef& u, BaseData& data) const override;

  /// @brief Needs the `evaluate` of the same `(x, u)` on the same data first.
  void computeJacobians(const ConstVectorRef& x, const ConstVectorRef& u,
                        BaseData& data) const override;

  /// @throws std::logic_error while unbound. Allocates.
  [[nodiscard]] std::shared_ptr<BaseData> createData() const override;

 private:
  std::vector<pinocchio::FrameIndex> contact_ids_;
  int force_size_{0};
  int nq_{0};
  int njoints_{0};
  int nframes_{0};
  FrictionCone friction_;
  ContactRectangle rectangle_;
  const Ode* ode_{nullptr};  // non-owning; the stage's ODE
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_OCP_CONTACT_CONSTRAINTS_HPP_
