#ifndef RTC_MPC_FEEDBACK_BASE_FEEDBACK_GAIN_HPP_
#define RTC_MPC_FEEDBACK_BASE_FEEDBACK_GAIN_HPP_

/// @file base_feedback_gain.hpp
/// @brief The base-acceleration rows that go with a kinodynamic Riccati gain.
///
/// A kinodynamic input is `u = [contact wrenches; joint accelerations]`; the
/// base acceleration is not in it but follows from it through the plan's
/// centroidal momentum equation. So does its feedback: a change `δu` of the
/// input at a node changes the base acceleration by the `δa_b` of
/// @f[ A_b\,\delta a_b + A_j\,\delta a_j
///     = \sum_c (\delta f_c,\ (p_c - c) \times \delta f_c + \delta\tau_c) @f]
/// with `[A_b A_j]` the centroidal momentum matrix (base LOCAL tangent), `c`
/// the centre of mass and `p_c` the contact frame origins at the node's `q`,
/// summed over the contacts of the node's mode. With `δu = K Δx` this gives the
/// gain computed here,
/// @f[ K_b = A_b^{-1}\,(S\,K_\lambda - A_j\,K_a), @f]
/// `K_λ` / `K_a` the wrench / joint-acceleration rows of `K` and `S` the sum
/// above as a matrix. The same equation at unchanged wrenches gives the base
/// acceleration of a joint's own, `δa_b = −A_b⁻¹ A_j δa_j`: what a consumer that
/// drops one joint's acceleration has to take off the base.
///
/// Why it is needed: a whole-body controller that is given the joint rows
/// alone reads them as "the joints accelerate under a base that does not",
/// which asks for a contact force of the opposite sign to the plan's.

#include "rtc_mpc/model/wb_layout.hpp"

#include <Eigen/Core>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <array>
#include <cstdint>
#include <memory>

namespace rtc::mpc {

class RobotModelHandler;

class BaseFeedbackGain {
 public:
  /// @brief Take the model, layout and contact frames of @p handler (kept by
  ///        reference to its model: it must outlive this object). Allocates.
  /// @return false — and @ref Ready stays false — for an uninitialised handler
  ///         or a fixed base (no base rows).
  [[nodiscard]] bool Init(const RobotModelHandler& handler);

  [[nodiscard]] bool Ready() const noexcept { return data_ != nullptr; }

  /// @brief `K_b` of one node.
  /// @param q       the node's configuration (size `nq`)
  /// @param mode    the node's contact mode (bit c = contact c of the handler's
  ///                order); the wrench rows of the others are left out
  /// @param K       the node's gain, row-major `nu × ndx` with stride `ndx`
  ///                (@ref PackRiccatiGainRowMajor)
  /// @param K_base  out: row-major `6 × ndx`, stride `ndx`
  /// @param base_of_joint_acc  out: `−A_b⁻¹ A_j`, one entry per actuated joint
  ///                (the entries past the model's are 0)
  /// @return false with both outputs zeroed when not @ref Ready, @p q has the
  ///         wrong size, or a result is not finite. Allocation-free.
  [[nodiscard]] bool Compute(const Eigen::Ref<const Eigen::VectorXd>& q, std::uint32_t mode,
                             const double* K, double* K_base,
                             BaseOfJointAcc& base_of_joint_acc) noexcept;

 private:
  const pinocchio::Model* model_{nullptr};
  std::unique_ptr<pinocchio::Data> data_{};
  WbLayout layout_{};
  std::array<int, static_cast<std::size_t>(kMaxContacts)> frame_id_{};
  Eigen::Matrix<double, kFreeFlyerNv, Eigen::Dynamic, Eigen::RowMajor> rhs_{};  // 6 × ndx
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_FEEDBACK_BASE_FEEDBACK_GAIN_HPP_
