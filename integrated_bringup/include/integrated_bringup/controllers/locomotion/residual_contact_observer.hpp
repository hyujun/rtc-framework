#ifndef INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_RESIDUAL_CONTACT_OBSERVER_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_RESIDUAL_CONTACT_OBSERVER_HPP_

// The contact observer without a force sensor (`contact_observation.source:
// residual`): the load a foot carries, read off the joint torques, and whether
// the foot moves like one that just touched down.
//
// Load. The floating-base generalized-momentum observer (rtc::estimation::
// MomentumObserver, the dynamics model's every velocity row; the base rows
// carry no actuator torque) gives the residual r ≈ Σ_c J_cᵀ w_c, the generalized
// force of the contact wrenches w_c (floor-on-foot, world axes at the contact
// frame's origin). The wrenches are its damped weighted least-squares solution
// over the base rows and the rows of the joints that carry a contact (the
// joints on its frame's support path):
//   w = (AᵀW²A + λ²I)⁻¹ AᵀW² r,  A = [J_cᵀ]_rows,  W = diag(base_row_weight on
//   the six base rows, 1 on the rest).
// A joint's friction acts inside it and never sums to an external force: the
// base rows, which hold no actuator torque, carry the total external wrench
// clean of it, and weighting them up leaves the leg rows to split it between
// the feet. A contact's normal force is its sole-normal component (the frame's
// z axis, as the force lane's): w's force along the frame's z. Loaded once it
// has been above load_threshold_n for confirm_ticks ticks in a row, unloaded
// once it has been at or below it as long.
//
// Touch. The contact frame's linear velocity u = J_c,lin v at the measured
// state: slower than kin_speed_mps, or decelerating along gravity — the lowest
// upward speed of the last kin_window ticks (this one included) below
// −kin_descent_mps and the speed now more than kin_rise_mps above it — which
// holds for kin_hold ticks (the tick that saw it included). A foot the plan
// swings may close only on a load and a touch (contact_gate.hpp
// ContactObservation): a joint's friction turning sign as the leg straightens
// reads as a load, and does not slow the foot.
//
// No verdict (valid clear) on a tick without a state, with an effort lane that
// cannot be read, with an estimating source not started, or with non-finite
// inputs; the momentum estimate starts anew on the next tick, as
// it does after the state source's epoch changes or the body sample sequence
// goes back or skips more than kMaxSequenceGap samples (a skip within it is
// integrated over its length). A repeated sample is not stepped: the last
// verdict holds; sequence 0 is a source without one, every tick a new sample.
// Every start anew clears the touch history and the debounce with the
// estimate. A solve that fails (non-finite) gives no verdict on its tick and
// keeps the estimate.
// For ceil(3 / (observer_gain · dt)) ticks after the estimate
// starts anew it is still rising from zero: no verdict then either, the
// contacts flagged `warming`. So are they on the first ticks without a verdict
// in a row, as many as the warm-up: a hole of a few ticks (an effort sample
// lost) is waited out as the warm-up after it is, not taken as the observer
// gone; a longer one is (contact_gate.hpp ContactObservation). Reset() (a
// restarted stream, a lost plan) clears the debounce and the touch history and
// keeps the estimate, which runs on the state stream, not on the plan.
//
// Assumptions. The body sample sequence advances once per control tick: the
// momentum is integrated over dt per sample step, and the debounce and the
// warm-up count samples — a state stream slower than the tick would misstate
// both. λ only keeps the factorization's pivots off zero (the weighted base
// rows dominate H); it regularizes nothing at the shipped weights, and W mixes
// N and N·m rows on an implied 1 m scale. The residual is K/(1 + K·dt) times
// the momentum's error: velocity noise of the state (an estimated base) reaches
// the forces at that gain, which the threshold and the debounce must absorb —
// set them from the source's noise, not from a truth run. A swing leg near
// straight cannot read a force along its line from its own rows: what the
// stance rows leave unexplained can land there (the touch gates it).
//
// The model is the controller's dynamics model (its PinocchioCache, refreshed
// this tick): M, g and the contact Jacobians are read from it, Cᵀv is computed
// on the observer's own pinocchio::Data. Every contact is a 6D (surface)
// contact. RT: Update() allocates nothing (fixed-capacity buffers sized at
// construction), throws nothing.

#include "integrated_bringup/controllers/locomotion/contact_gate.hpp"
#include "rtc_controllers/estimation/momentum_observer.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace integrated_bringup::locomotion {

class ResidualContactObserver final : public ContactObserver {
 public:
  /// Largest skip of the body sample sequence integrated over its length.
  static constexpr std::uint64_t kMaxSequenceGap = 4;
  /// Longest touch window / hold [ticks].
  static constexpr int kMaxKinTicks = 64;
  /// Rows of the solve (base + joints on a contact's path) and its unknowns.
  static constexpr int kMaxRows = rtc::estimation::kMaxObserverDof;
  static constexpr int kMaxUnknowns = 6 * static_cast<int>(kMaxGateContacts);  // a wrench each

  struct Config {
    double dt{0.0};               ///< the control tick [s], > 0
    double observer_gain{0.0};    ///< K_I of every row [1/s], > 0
    double base_row_weight{0.0};  ///< > 0
    double damping{0.0};          ///< λ, > 0
    double threshold_n{0.0};      ///< > 0
    int confirm_ticks{1};         ///< ≥ 1
    double kin_speed_mps{0.0};    ///< > 0
    double kin_descent_mps{0.0};  ///< > 0
    double kin_rise_mps{0.0};     ///< > 0
    int kin_window_ticks{1};      ///< [1, kMaxKinTicks]
    int kin_hold_ticks{1};        ///< [1, kMaxKinTicks]
    /// Per dynamics body joint j (velocity row 6 + j): its channel on the body device.
    std::vector<int> joint_channel;
    int body_channels{0};  ///< the body device's roster length (the effort lane's width)
  };

  /// `model`: the dynamics model whose PinocchioCache the controller hands in
  /// (`contact_frames`: its contact frames, in the gate's contact order).
  /// Throws std::invalid_argument naming what is wrong: a config value out of
  /// range, a model that is not a free-flyer root with one velocity row per
  /// body joint, more contacts than the gate holds, a solve larger than its
  /// capacity, a body joint without a channel.
  ResidualContactObserver(std::shared_ptr<const pinocchio::Model> model,
                          const std::vector<pinocchio::FrameIndex>& contact_frames,
                          const Config& config);

  void Reset() noexcept override;
  [[nodiscard]] ContactObservation Update(const ContactObserverInput& in) noexcept override;
  [[nodiscard]] double NormalForce(std::size_t c) const noexcept override;
  [[nodiscard]] std::int32_t SeedTicks() const noexcept override;

  /// Ticks a fresh estimate stays without a verdict: ceil(3 / (gain · dt)).
  [[nodiscard]] int WarmupTicks() const noexcept { return warmup_ticks_; }

  /// Contact c's linear speed and its upward (against gravity) component on
  /// the last tick that read a state [m/s]; NaN when it had none.
  [[nodiscard]] double Speed(std::size_t c) const noexcept;
  [[nodiscard]] double UpwardSpeed(std::size_t c) const noexcept;

  /// Rows of the solve (6 base + the joints on the contacts' paths).
  [[nodiscard]] int SolveRows() const noexcept { return static_cast<int>(rows_.size()); }

 private:
  using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor, kMaxRows,
                                  kMaxUnknowns>;
  using SquareMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor,
                                     kMaxUnknowns, kMaxUnknowns>;
  using UnknownVector = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, kMaxUnknowns, 1>;

  /// No verdict on this tick: the estimate starts anew next time, the
  /// histories are gone.
  ContactObservation Drop() noexcept;
  /// One more tick without a verdict: `warming` for every contact while the
  /// run of them is no longer than the warm-up (header), else none.
  std::uint32_t Blind() noexcept;
  void ClearHistory() noexcept;
  /// The touch verdict of every contact from the model's state.
  std::uint32_t Touch(const rtc_urdf_bridge::PinocchioCache& m) noexcept;
  /// The contact normal forces from the residual; false when the solve failed.
  bool Solve(const rtc_urdf_bridge::PinocchioCache& m) noexcept;

  std::shared_ptr<const pinocchio::Model> model_;
  pinocchio::Data data_;
  Config cfg_;
  std::size_t contacts_{0};
  int nv_{0};
  int warmup_ticks_{1};
  Eigen::Vector3d up_{Eigen::Vector3d::UnitZ()};  ///< against gravity, unit
  std::vector<int> rows_;                         ///< velocity rows of the solve
  std::vector<double> row_weight_;                ///< W's diagonal, per row

  rtc::estimation::MomentumObserver momentum_;
  Eigen::VectorXd p_;    ///< M v
  Eigen::VectorXd ctv_;  ///< Cᵀ v
  Eigen::VectorXd tau_;  ///< the measured torque, base rows 0
  RowMatrix a_;          ///< W A
  SquareMatrix h_;       ///< AᵀW²A + λ²I
  UnknownVector rhs_;    ///< AᵀW² r
  UnknownVector x_;      ///< the wrenches
  Eigen::LLT<SquareMatrix> llt_;

  // The touch history, per contact: the last kin_window upward speeds (ring)
  // and the ticks the deceleration still holds.
  std::array<std::array<double, kMaxKinTicks>, kMaxGateContacts> uz_{};
  std::array<int, kMaxGateContacts> uz_count_{};
  int uz_head_{0};
  std::array<int, kMaxGateContacts> decel_left_{};

  // The load debounce, as the force lane's.
  std::array<int, kMaxGateContacts> run_{};
  std::uint32_t loaded_{0};

  std::array<double, kMaxGateContacts> fz_{};
  std::array<double, kMaxGateContacts> speed_{};
  std::array<double, kMaxGateContacts> uz_now_{};
  ContactObservation last_{};
  std::uint32_t blind_ticks_{0};  ///< ticks in a row without a verdict, warm-up aside
  bool have_sequence_{false};
  std::uint64_t sequence_{0};
  bool have_epoch_{false};
  std::uint32_t epoch_{0};
  bool estimating_{false};  ///< the momentum estimate has a seed
};

}  // namespace integrated_bringup::locomotion

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_RESIDUAL_CONTACT_OBSERVER_HPP_
