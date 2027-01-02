#ifndef RTC_MPC_TYPES_WBC_REFERENCE_HPP_
#define RTC_MPC_TYPES_WBC_REFERENCE_HPP_

/// @file wbc_reference.hpp
/// @brief Trivially copyable reference handed from the MPC side to a
///        whole-body controller for one RT tick.
///
/// This is the **output contract** of `rtc_mpc` towards a downstream
/// whole-body QP: everything the controller needs for one tick, with the
/// provenance of the plan it came from, in a POD it can copy or SeqLock.
/// `rtc_mpc` does not know the consumer's own reference type — mapping into
/// it is the consumer's job.
///
/// Conventions (shared with @ref MPCSolution and the model handler):
/// - `q_ref`: pinocchio configuration. On a floating-base model the first
///   seven entries are the free-flyer `[p_xyz, quaternion_xyzw]`, then the
///   joint positions; on a fixed-base model the joint positions only.
/// - `v_ref` / `a_ref` / `u_fb_acc`: pinocchio tangent. On a floating-base
///   model the first six entries are the base twist / acceleration in the
///   base **LOCAL** frame (linear, then angular), then the joints.
/// - `a_ref` is the feedforward acceleration **without** Riccati feedback;
///   `u_fb_acc` is the Riccati acceleration feedback (gain scale applied) so
///   the consumer can fade or clamp it independently of the plan.
/// - `wrench_fb` is the same feedback's contact-wrench part, laid out like
///   `wrench_ref` (which is without it); 0 on a fixed base. **On a floating
///   base `u_fb_acc` (base and joint rows) and `wrench_fb` are one feedback**:
///   together they keep the plan's centroidal momentum equation
///   (`BaseFeedbackGain`), and any part alone breaks it — a consumer applies,
///   scales or drops all of it. Either all of it is set or all of it is 0.
/// - `base_of_joint_acc[j]`: the base acceleration that goes with one unit of
///   joint j's acceleration in that equation, at unchanged contact wrenches.
///   A consumer that changes joint j's acceleration target by `δ` keeps the
///   equation by adding `base_of_joint_acc[j] · δ` to the base's. All 0 on a
///   fixed base and for a plan that ships no base rows.
/// - `wrench_ref`: one block per contact frame, in the model handler's
///   contact-frame order, each of that frame's dimension (force, then torque
///   for a six-dimensional contact). Expressed on **world axes**, acting at
///   the contact frame origin — the kinodynamic input convention.
/// - `contact_mask`: one bit per contact frame, same order — the plan's mode
///   of the node interval this tick falls in (its wrench is held over the
///   interval, the slots of inactive contacts 0). No left/right semantics
///   (ARCH-1).
/// - `touch_down_in_s[c]`: the time from this tick to the first later node
///   whose mode (`MPCSolution::node_mode`) holds contact c, for a contact
///   `contact_mask` leaves open: when the plan itself closes it, so a schedule
///   the MPC moved is already in it. Always positive then; 0 = the contact is
///   held now, or the horizon ends before it comes down.
/// - `schedule_id` changes every tick; a consumer that reacts to a gait
///   change compares `schedule_epoch` or the mode.
/// - Both stamps are in the consumer's clock (the one it hands to the
///   manager): `observation_stamp_ns` is when the state the plan started
///   from was observed, `receive_stamp_ns` is when the consumer acquired the
///   plan. Policy age is their difference; it is not a field so it cannot
///   go stale.
/// - `converged`: a plan can be published unconverged (the producer's
///   publish rule bounds its residual instead).
/// - The solve's provenance (`iterations`, the residuals, `prim_inf_head`
///   over the first @ref kWbcReferenceHeadNodes nodes — the ones a consumer
///   samples first; the producer's publish window at a one-node period — and
///   `prim_inf_node`, the node of the largest `node_prim_inf`; a NaN residual
///   makes the head NaN and is the node named) is diagnostic: a consumer logs
///   it, it does not gate on it.
/// - No feedforward torque: a kinodynamic plan has none; the consumer's QP
///   produces torques.

#include "rtc_mpc/model/wb_layout.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <array>
#include <cstdint>
#include <type_traits>

namespace rtc::mpc {

/// The leading nodes `WbcReference::prim_inf_head` covers.
inline constexpr int kWbcReferenceHeadNodes = 3;

struct WbcReference {
  // ── References for this tick ────────────────────────────────────────
  std::array<double, kMaxNq> q_ref{};
  std::array<double, kMaxNv> v_ref{};
  std::array<double, kMaxNv> a_ref{};
  std::array<double, kMaxNv> u_fb_acc{};
  std::array<double, kMaxContactVars> wrench_ref{};
  std::array<double, kMaxContactVars> wrench_fb{};
  BaseOfJointAcc base_of_joint_acc{};
  uint32_t contact_mask{0};
  std::array<double, kMaxContacts> touch_down_in_s{};  ///< [s] 0 = none (above)

  // ── Actual dimensions ───────────────────────────────────────────────
  int nq{0};
  int nv{0};
  int n_contact_vars{0};

  // ── Provenance (copied from the plan this tick was sampled from) ────
  uint64_t observation_stamp_ns{0};
  uint64_t observation_sequence{0};
  uint64_t receive_stamp_ns{0};
  uint64_t plan_id{0};
  uint32_t model_epoch{0};
  uint32_t state_epoch{0};
  uint64_t observation_source_sequence{0};  ///< the caller's own sequence of that state
  uint64_t schedule_id{0};                  ///< contact schedule the plan's horizon sampled
  uint64_t schedule_epoch{0};               ///< its gait commit count
  uint64_t schedule_revision{0};            ///< its count of edits (`MPCSolution`)
  double landing_support_s{0.0};            ///< [s] its planned support (`MPCSolution`)
  uint64_t solve_duration_ns{0};            ///< how long the plan's solve took
  bool converged{false};                    ///< the solve converged (`MPCSolution::converged`)
  int iterations{0};                        ///< the solve's iterations (`MPCSolution::iterations`)
  double prim_inf{0.0};                     ///< its primal residual (`MPCSolution::residuals`)
  double dual_inf{0.0};                     ///< its dual residual
  double prim_inf_head{0.0};                ///< max `node_prim_inf` over the leading nodes
  int prim_inf_node{-1};  ///< the node of the largest `node_prim_inf`; −1 = none

  // ── Sampling status ─────────────────────────────────────────────────
  double progress{0.0};        ///< normalized position in the horizon, `[0, 1]`
  bool beyond_horizon{false};  ///< sampled past the last node (held)
  bool valid{false};           ///< false ⇒ the consumer must fall back
};

static_assert(std::is_trivially_copyable_v<WbcReference>,
              "WbcReference must be trivially copyable (SeqLock byte-copy contract)");

}  // namespace rtc::mpc

#endif  // RTC_MPC_TYPES_WBC_REFERENCE_HPP_
