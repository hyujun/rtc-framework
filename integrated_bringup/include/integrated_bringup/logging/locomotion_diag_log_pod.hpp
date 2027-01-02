// LocomotionDiagLog — one row per locomotion_controller tick: the mode and its
// causes, the state source's verdict, the whole-body QP's outcome and margins,
// the measured base, the contact forces, the servo / feedforward split per body
// joint, and what walking is judged against (the command, the gait, the plan's
// base velocity, the measured contact normal forces), the plan sampled this
// tick before the plausibility check (a refused one too), and the state
// estimator's record (estimator_telemetry.hpp: its inputs under every source —
// what an offline replay steps on — and its own state, at the defaults under the
// truth source). The joint lanes
// the generic joint log already carries (measured q, the position target, gravity, feedforward) are
// in JointFeedforwardLog, written by the same tick with the same `tick` column for the join.
#ifndef INTEGRATED_BRINGUP_LOGGING_LOCOMOTION_DIAG_LOG_POD_HPP_
#define INTEGRATED_BRINGUP_LOGGING_LOCOMOTION_DIAG_LOG_POD_HPP_

#include "integrated_bringup/controllers/locomotion/estimator_telemetry.hpp"
#include "rtc_mpc/thread/solve_record.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace integrated_bringup {

inline constexpr std::string_view kLocomotionDiagLogMsgType =
    "integrated_bringup/LocomotionDiagLog";
inline constexpr std::string_view kLocomotionDiagLogInstance = "locomotion_diag";

/// What the plausibility check (LocomotionController::Plausible) measured of
/// one plan, as far as it got: a quantity of a check not reached stays at its
/// "none" value. The check's verdict does not read these.
struct LocomotionPlanCheckDiag {
  /// The plan's base orientation from the measured one [rad] (not judged); NaN = not reached
  double quat_dist{std::numeric_limits<double>::quiet_NaN()};
  /// Check 5 refused: of the joints it refuses, the one past its bound by the most
  /// (each joint's excess over its three bounds, in units of sanity.joint_delta_rad) —
  /// not the first in body order, where the check stops. Body order; −1 = check 5 passed
  /// or not reached.
  std::int32_t reject_joint{-1};
  double reject_q{std::numeric_limits<double>::quiet_NaN()};  ///< its planned angle [rad]
  /// Its bound passed by the most: 1 below the widened range, 2 above it, 3 farther than
  /// joint_delta_rad from the measured angle; 0 = none.
  std::uint8_t reject_kind{0};
  std::int32_t reject_n{0};  ///< the joints check 5 refuses
  /// The plan's base height over its stance contacts' support [m] (not judged);
  /// NaN = not reached
  double height{std::numeric_limits<double>::quiet_NaN()};
};

/// The plan the tick sampled, as it was before the plausibility check — a
/// refused plan is here although `plan_id` (the followed one) is not.
struct LocomotionPlanSampleDiag {
  std::uint64_t plan_id{0};  ///< 0 = nothing sampled
  bool converged{false};
  std::int32_t iterations{0};
  double prim_inf{0.0};        ///< the solve's primal residual
  double prim_head{0.0};       ///< its largest node residual over the leading nodes
  std::int32_t prim_node{-1};  ///< the node of its largest residual; −1 = none
  double dual_inf{0.0};
  std::uint32_t mask{0};         ///< the sample's contact mask
  double progress{0.0};          ///< where in the horizon it sampled, [0, 1]
  double a_joint_max{0.0};       ///< max |a_ref| over the body joints [rad/s²]
  std::int32_t a_joint_idx{-1};  ///< its body joint (body order); −1 = none
  std::uint8_t check{
      0};  ///< the check it failed; 0 = passed or not checked (not the earlier plan's)
  // ── Appended (the columns sample_dq_max … sample_hold_dq_max, at the row's end)
  /// max |q_plan − q_measured| over the body joints [rad], every sample; NaN = none
  /// (nothing sampled, or a plan of another layout)
  double dq_max{std::numeric_limits<double>::quiet_NaN()};
  std::int32_t dq_joint{-1};  ///< its body joint; −1 = none
  /// What the check measured of this plan (not checked: a plan refused before, every
  /// quantity at its "none" value).
  LocomotionPlanCheckDiag checked{};
  /// The plan followed before it, checked again on the refusal's tick (HoldEarlierPlan):
  /// the check it failed, 0 = it passed and is held; −1 = not checked again (no refusal,
  /// or no such plan to hold).
  std::int8_t hold_check{-1};
  std::int32_t hold_joint{-1};  ///< its check-5 joint, as reject_joint; −1 = none
  /// Its max |q_plan − q_measured| over the body joints [rad]; NaN = not checked again
  double hold_dq_max{std::numeric_limits<double>::quiet_NaN()};
  /// `sanity.joint_gap: saturate`, of the plan followed this tick (the earlier one when
  /// it is held): the joints pulled to joint_delta_rad from the measured angle; −1 = off,
  /// or no plan followed.
  std::int32_t sat_joints{-1};
  /// Their largest |q_plan − q_measured| before that [rad]; NaN = none
  double sat_dq_max{std::numeric_limits<double>::quiet_NaN()};
  /// The factor the Riccati feedback's Δx caps applied to this tick's feedback (the gain
  /// scale not included): 1 = under every cap, below 1 = the whole feedback scaled down,
  /// 0 = Δx refused; NaN = no feedback computed (no plan followed, feedback off or skipped).
  double fb_cap_scale{std::numeric_limits<double>::quiet_NaN()};
  /// The Δx block whose cap set it (rtc_mpc RiccatiBlock: 0 base position, 1 base
  /// orientation, 2 joint position, 3 base linear velocity, 4 base angular velocity,
  /// 5 joint velocity); −1 = none.
  std::int32_t fb_cap_block{-1};
  /// The further factor on the whole feedback that keeps every contact's normal force
  /// from pulling: 1 = none needed; NaN where fb_cap_scale is.
  double fb_push_scale{std::numeric_limits<double>::quiet_NaN()};
};

struct LocomotionDiagLogPod {
  static constexpr std::size_t kMaxJoints = 32;
  static constexpr std::size_t kMaxContacts = 4;

  /// What the controller commanded this tick.
  enum class Mode : std::uint8_t {
    kWaiting = 0,   ///< no latched reference (no valid state yet, the E-STOP, the pose guard):
                    ///< damping, or the start hold while an estimating source has not started
    kNominal = 1,   ///< the QP's torque
    kDegraded = 2,  ///< the QP missed: the last valid torque, held
    kFault = 3,     ///< latched: damping only (feedforward −Kd·v, target = measured q)
  };
  /// Why the fault latched (the first cause; kNone while not latched).
  enum class FaultCause : std::uint8_t {
    kNone = 0,
    kSolveHealth = 1,  ///< the QP's health reached Fault
    kSource = 2,       ///< the state source was not ok for too many ticks in a row
    kNonFinite = 3,    ///< the output was not finite
    kModelEpoch = 4,   ///< the state is in another model layout than the controller's
    kPlanLoss = 5,     ///< the MPC plan was lost with the robot off a still double support
    kPoseGuard = 6,    ///< the pose guard refused the measured pose for the whole settle time
    kMpcWait = 7,      ///< lock-step: the tick's wait for the MPC solve passed its timeout
  };
  /// Where this tick's reference came from.
  enum class ReferenceSource : std::uint8_t {
    kIdle = 0,   ///< the latched measured pose (no MPC, or no usable plan)
    kStand = 1,  ///< the MPC plan, every contact in support
    kWalk = 2,   ///< the MPC plan, a contact in swing
    kFault = 3,  ///< the fault latch: no reference is followed
  };

  double t_relative_s{0.0};
  std::uint64_t tick{0};        ///< ControllerState::iteration
  std::uint64_t tick_count{0};  ///< ticks since this activation (1 = the first)
  std::uint8_t mode{0};
  bool estop{false};  ///< E-STOP active: the body got damping whatever `mode` says
  std::uint8_t fault_cause{0};
  bool fault_latched{false};
  std::uint32_t fault_count{0};  ///< latches since configure
  /// The pose guard's last verdict of this reference episode (locomotion/pose_guard.hpp
  /// bits; 0 = passed or not asked yet). Kept while the guard's fault is latched.
  std::uint32_t pose_guard_mask{0};

  std::uint8_t source_status{0};  ///< StateSourceStatus
  std::uint32_t source_fresh_mask{0};
  std::uint32_t source_valid_mask{0};
  std::uint32_t source_bad_ticks{0};  ///< consecutive ticks with the source not ok
  std::uint64_t source_sequence{0};   ///< the body joint message the state was read from
  double source_age_us{0.0};          ///< now − the state's stamp [µs]

  std::uint8_t health{0};  ///< rtc::tsid::SolveHealthState
  std::uint32_t health_bad_run{0};
  bool tau_valid{false};
  bool qp_converged{false};
  std::int32_t qp_status{-1};
  std::int32_t qp_iterations{0};
  std::int32_t rows_dropped{0};
  double solve_time_us{0.0};
  double wbc_tick_us{0.0};  ///< this Compute() from entry to return
  double qp_pri_res{0.0};
  double qp_dua_res{0.0};
  double eom_residual_inf{0.0};  ///< [N, N·m]; NaN when the tick did not solve
  double margin_friction_n{0.0};
  double margin_cop_nm{0.0};
  double margin_yaw_nm{0.0};
  double margin_torque_nm{0.0};
  double margin_joint_accel{0.0};
  bool margins_stale{true};

  std::array<double, 3> base_p{};       ///< measured base position, world [m]
  std::array<double, 4> base_q_xyzw{};  ///< measured base orientation
  std::array<double, 6> base_v{};       ///< measured base twist, base frame [v; ω]
  std::array<double, 3> ref_base_p{};   ///< the reference's base position [m]
  std::array<double, 3> com{};          ///< full-model CoM at the measured state, world [m]

  // The MPC plan (all 0 / false when the controller runs without one).
  std::uint8_t ref_source{0};       ///< ReferenceSource
  std::uint64_t plan_id{0};         ///< the sampled plan; 0 = none this tick
  double policy_age_us{-1.0};       ///< this tick − the plan's observation [µs]; −1 = none
  bool mpc_converged{false};        ///< the sampled plan's solve converged
  double mpc_solve_us{0.0};         ///< its solve time [µs]
  std::uint64_t schedule_epoch{0};  ///< its gait commit count
  std::uint32_t contact_mask{0};    ///< the contacts the QP held in support this tick
  std::uint64_t plausibility_rejects{0};  ///< plans refused by the plausibility check, total
  double u_fb_norm{0.0};  ///< ‖the Riccati feedback added to a_des‖, base rows included
  std::uint32_t mpc_state_epoch{0};               ///< the state stream's epoch
  std::array<double, kMaxContacts * 3> foot_p{};  ///< contact frames, full-model FK, world [m]
  std::array<double, 6> a_opt_base{};             ///< the QP's base acceleration [m/s², rad/s²]

  double servo_norm{0.0};  ///< ‖kp⊙(q_cmd − q) − kd⊙v‖ over the body joints [N·m]
  double ff_norm{0.0};     ///< ‖τ_ff‖ over the body joints [N·m]

  std::uint8_t num_contacts{0};
  std::array<double, kMaxContacts * 6> lambda{};  ///< per contact [f; τ] (dim 3: f, then 0)

  std::uint8_t num_joints{0};
  std::array<double, kMaxJoints> v{};          ///< measured joint velocity [rad/s]
  std::array<double, kMaxJoints> tau_servo{};  ///< kp(q_cmd − q) + kd(v_cmd − v) [N·m]

  // What walking is judged against. The command is the filter's output as the
  // command timer last handed it over — what the planner was given, not what
  // the sampled plan was solved for (that one is up to a filter period plus
  // the MPC's latency older).
  double cmd_vx{0.0};  ///< [m/s], heading frame
  double cmd_vy{0.0};  ///< [m/s]
  double cmd_wz{0.0};  ///< [rad/s]
  double cmd_h{0.0};   ///< base height [m]
  /// The filter had a fresh input at that step (false: no command path, or the
  /// input was stale and the output is decaying to rest).
  bool cmd_valid{false};
  /// The phase manager's gait (an index into its gait table) when the timer
  /// read it; −1 = no MPC. It is the latest gait the contact timing advanced to, so
  /// it leads the sampled plan's contact_mask.
  std::int32_t gait_latest{-1};
  std::array<double, 3> ref_base_v{};  ///< the plan's base linear velocity, base frame; NaN = none
  /// Bit c: contact c's lane group is fresh by its backend's own flag
  /// (inference_enable). The force itself is not in this record: on the shipped
  /// profiles that lane is a simulator's sole sensor, so its values are in the
  /// truth log (truth_grf_<c>_*), not in a file a robot also writes.
  std::uint32_t meas_contact_valid{0};
  /// Refused plans in stand / walk that gave way to the plan followed
  /// before them, total.
  std::uint64_t plan_holds{0};
  LocomotionPlanSampleDiag sample{};
  locomotion::EstimatorTelemetry estimator{};  ///< the source's record of this tick

  // ── Appended (R tier, locomotion-controller.md "Log tiers") ───────────────
  /// Where measured_ came from: 0 the truth lane copied, 1 an estimate.
  std::uint8_t state_source{0};
  /// The contact wrench target the whole-body QP was handed this tick
  /// (ref_.lambda_des: the plan's MPC wrench plus fb_wrench under stand / walk, the
  /// lever-rule static share when idle), per contact [f; τ] — world axes, about the contact
  /// frame origin, floor-on-foot. NaN on a tick the QP did not run (waiting,
  /// E-STOP, a latched fault, a degraded hold — not a tick whose solve ran and
  /// failed, which logs the target it had); τ NaN for a point (dim 3) contact.
  std::array<double, kMaxContacts * 6> wrench_des{};
  /// tau_servo's two terms, the same tick reconstruction: kp (q_cmd − q) and
  /// kd (v_cmd − q̇) [N·m] (their sum is tau_servo up to rounding).
  std::array<double, kMaxJoints> servo_kp{};
  std::array<double, kMaxJoints> servo_kd{};
  /// The MPC thread's last finished solve attempt (rtc_mpc
  /// thread/solve_record.hpp) — seq 0 / outcome −1 without one or without an
  /// MPC. Not the plan the WBC follows (plan_id / sample_*), which can be older.
  rtc::mpc::SolveRecord mpc_last{};
  // ── Appended: the velocity command's input (locomotion_status.hpp
  // LocomotionCommandSource) — tells "the operator let go" (deadman 0, fresh)
  // from "the input went silent" (stale) in a joy run.
  std::uint8_t cmd_input{0};    ///< 0 twist, 1 joy
  std::int8_t cmd_deadman{-1};  ///< joy: 1 held / 0 released / −1 unreadable; twist: −1
  // ── Appended: the rest of the estimator's inputs, from `estimator` above
  // (est_imu_valid, est_imu_age_us — no field of their own).
  // ── Appended: the MPC lock-step (locomotion_controller.hpp `mpc.sync`) ──
  bool mpc_sync_lockstep{false};            ///< the solve is triggered by the tick
  std::uint64_t mpc_trigger_tick{0};        ///< the tick of the last solve request
  double mpc_wait_us{0.0};                  ///< this tick's wait for a solve [µs] (not in tick_us)
  std::uint64_t mpc_wait_count{0};          ///< ticks that waited, this activation
  std::uint64_t mpc_pending_superseded{0};  ///< plans published behind a pending one
  // ── Appended: the hand hold's feedforward (locomotion_controller.hpp, #1289) ──
  std::uint32_t hand_ff_mask{0};       ///< bit h = hand h in pd_feedforward on its gravity
  std::uint32_t hand_gravity_age{0};   ///< ticks since the hands' gravity was evaluated
  std::uint32_t hand_gravity_held{0};  ///< the loop projection's consecutive held ticks
  double hand_ff_max_abs{0.0};         ///< the largest hand feedforward this tick [N·m]
  // ── Appended: what the QP's rows asked for, as assembled this tick — they
  // exist on a tick whose solve failed, which the margin_* columns (a slack at
  // the solution) do not. NaN / −1 on a tick that did not assemble them (no
  // QP, a refused reference's skipped solve, the constraint off). ──
  /// The contact acceleration rows' anchor error per contact, [p − p*; log3(R R*ᵀ)]
  /// in world axes [m, rad]; 0 on the tick the anchor was latched, NaN while the
  /// contact has no anchor (released, or the rows carry no Baumgarte term).
  std::array<double, kMaxContacts * 6> anchor_err{};
  /// The acceleration those rows asked of the contact frame on top of the bias,
  /// −Kp ⊙ e − Kd ⊙ v_c [m/s², rad/s²]; NaN as anchor_err.
  std::array<double, kMaxContacts * 6> anchor_acc{};
  /// The joint box (position / velocity / acceleration limits as one row a joint).
  double jbox_width_min{0.0};         ///< the narrowest box, upper − lower [rad/s²]; NaN = none
  std::int32_t jbox_width_joint{-1};  ///< its actuated joint (0-based); −1 = none
  std::int32_t jbox_inverted{-1};     ///< rows whose box was empty and was collapsed
  std::int32_t jbox_cut{-1};          ///< rows cut to the acceleration limit
  /// Box sides the viability bound (joint_limit.viability_acceleration) set
  /// that the solution sits on; −1 = no box this tick, viability off, or the
  /// tick did not solve.
  std::int32_t jbox_viab{-1};
  /// Rows already past their viability (their bound is braking at D); −1 = no
  /// box this tick or viability off.
  std::int32_t jbox_nonviable{-1};
  /// The soft contact axes' residual at the solution per contact,
  /// ‖J_c a + J̇_c v − a_c*‖ over its soft axes [m/s², rad/s²]; NaN when the
  /// contact is inactive, no axis is soft, or the tick did not solve.
  std::array<double, kMaxContacts> soft_res{};
  /// The observed contact (contact_gate.hpp); −1 everywhere = the observation is off.
  std::int32_t obs_contact_loaded{-1};  ///< bit c: contact c carries load (observer's verdict)
  std::int32_t obs_contact_valid{-1};   ///< bit c: that verdict is this tick's
  std::int32_t contact_phases{-1};      ///< 4 bits a contact: its ContactGatePhase
  std::int32_t contact_early{-1};       ///< early contacts taken since configure
  std::int32_t contact_late{-1};        ///< planned contacts anchored anew after the grace time
  std::int32_t contact_timeouts{-1};    ///< planned contacts whose load never came in time
  /// The observer's own reading of a contact's normal force, sole axes,
  /// floor-on-foot [N]; NaN when the observer has none (off, the force lane,
  /// a tick without a verdict).
  std::array<double, kMaxContacts> obs_fz{};
  /// bit c: contact c may close before the plan does (the observer's touch
  /// verdict; every contact bit for an observer without one); −1 = off.
  std::int32_t obs_contact_touch{-1};
  /// Ticks since the observer last started its estimate anew; −1 = off or none.
  std::int32_t obs_seed_ticks{-1};
  /// `contact_observation.support_hold` (contact_gate.hpp), since configure:
  /// the contacts held after the plan opened them, and the waits past
  /// `hold_max_s`; −1 = support_hold off.
  std::int32_t support_holds{-1};
  std::int32_t hold_caps{-1};
  /// `support_hold`: how much longer the MPC makes the support for the waits it
  /// is told, before it rounds up to its nodes [ticks]; −1 = off.
  std::int32_t support_extend_ticks{-1};
  /// The Riccati feedback's base and contact parts (rtc_mpc wbc_reference.hpp:
  /// u_fb_acc's base rows, LOCAL [m/s², rad/s²], added to a_des; wrench_fb per contact
  /// [N, N·m], world axes, added to lambda_des), fb_push_scale applied. NaN where fb_cap_scale is,
  /// and for a point contact's moment.
  std::array<double, 6> fb_base{};
  std::array<double, kMaxContacts * 6> fb_wrench{};
};

static_assert(locomotion::kMaxEstimatorSlots == LocomotionDiagLogPod::kMaxContacts,
              "the estimator columns are one per contact");
static_assert(std::is_trivially_copyable_v<LocomotionDiagLogPod>,
              "LocomotionDiagLogPod must be trivially copyable for SPSC ring");

/// Column geometry, derived once from the configured names and captured by both
/// writers (the header is written before any pod exists).
struct LocomotionDiagLogColumns {
  std::size_t contacts{0};
  std::size_t joints{0};
};

[[nodiscard]] inline LocomotionDiagLogColumns LocomotionDiagLogColumnsFor(
    const std::vector<std::string>& contact_names, const std::vector<std::string>& joint_names) {
  return {std::min(contact_names.size(), LocomotionDiagLogPod::kMaxContacts),
          std::min(joint_names.size(), LocomotionDiagLogPod::kMaxJoints)};
}

/// Emit the CSV header. The logger appends '\n'.
inline void WriteLocomotionDiagLogHeader(std::ostream& os,
                                         const std::vector<std::string>& contact_names,
                                         const std::vector<std::string>& joint_names,
                                         const LocomotionDiagLogColumns& cols) {
  os << "t_relative_s,tick,tick_count,mode,estop,fault_cause,fault_latched,fault_count,"
        "pose_guard_mask,source_status,source_fresh_mask,source_valid_mask,source_bad_ticks,source_"
        "sequence,"
        "source_age_us,"
        "health,health_bad_run,tau_valid,qp_converged,qp_status,qp_iterations,rows_dropped,"
        "solve_time_us,wbc_tick_us,qp_pri_res,qp_dua_res,eom_residual_inf,"
        "margin_friction_n,margin_cop_nm,margin_yaw_nm,margin_torque_nm,margin_joint_accel,"
        "margins_stale,base_px,base_py,base_pz,base_qx,base_qy,base_qz,base_qw,"
        "base_vx,base_vy,base_vz,base_wx,base_wy,base_wz,ref_base_px,ref_base_py,ref_base_pz,"
        "com_x,com_y,com_z,ref_source,plan_id,policy_age_us,mpc_converged,"
        "mpc_solve_us,schedule_epoch,contact_mask,plausibility_rejects,u_fb_norm,mpc_state_epoch";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    for (const char* axis : {"x", "y", "z"}) {
      os << ",foot_" << contact_names[c] << '_' << axis;
    }
  }
  os << ",a_base_vx,a_base_vy,a_base_vz,a_base_wx,a_base_wy,a_base_wz,servo_norm,ff_norm";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    for (const char* axis : {"fx", "fy", "fz", "tx", "ty", "tz"}) {
      os << ",lambda_" << contact_names[c] << '_' << axis;
    }
  }
  for (const char* prefix : {"v_", "tau_servo_"}) {
    for (std::size_t i = 0; i < cols.joints; ++i) {
      os << ',' << prefix << joint_names[i];
    }
  }
  os << ",cmd_vx,cmd_vy,cmd_wz,cmd_h,cmd_valid,gait_latest,ref_base_vx,ref_base_vy,ref_base_vz,"
        "meas_contact_valid";
  os << ",plan_holds,sample_plan_id,sample_converged,sample_iterations,sample_prim_inf,"
        "sample_prim_head,sample_prim_node,sample_dual_inf,sample_mask,sample_progress,"
        "sample_a_joint_max,sample_a_joint_idx,sample_check";
  os << ",est_initialized,est_reset_reason,est_reset_count,est_imu_sequence,est_periods,"
        "est_skew_us,est_hold_ticks,est_step_status,est_core_status,est_report_valid,"
        "est_planned_mask,est_mask,est_no_anchor_ticks,est_gated_ticks,est_refused_ticks,"
        "est_unobservable,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az";
  for (const char* field : {"mode", "reason", "update", "evidence", "speed", "m2"}) {
    for (std::size_t c = 0; c < cols.contacts; ++c) {
      os << ",est_" << field << '_' << contact_names[c];
    }
  }
  for (std::size_t i = 0; i < locomotion::kEstimatorCovDiagBase + 3 * cols.contacts; ++i) {
    os << ",est_p_" << i;
  }
  os << ",state_source";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    for (const char* axis : {"fx", "fy", "fz", "tx", "ty", "tz"}) {
      os << ",wrench_des_" << contact_names[c] << '_' << axis;
    }
  }
  for (const char* prefix : {"servo_kp_", "servo_kd_"}) {
    for (std::size_t i = 0; i < cols.joints; ++i) {
      os << ',' << prefix << joint_names[i];
    }
  }
  os << ",mpc_last_seq,mpc_last_outcome,mpc_last_err,mpc_last_iterations,mpc_last_converged,"
        "mpc_last_cold,mpc_last_prim_inf,mpc_last_consumed_prim,"
        "mpc_last_compute_us,mpc_last_state_seq,mpc_last_state_epoch,mpc_last_plan_id";
  os << ",cmd_input,cmd_deadman";
  os << ",est_imu_valid,est_imu_age_us";
  os << ",mpc_sync_lockstep,mpc_trigger_tick,mpc_wait_us,mpc_wait_count,mpc_pending_superseded";
  os << ",est_level,est_level_used,est_level_gated";
  os << ",hand_ff_mask,hand_gravity_age,hand_gravity_held,hand_ff_max_abs";
  for (const char* field : {"anchor_err", "anchor_acc"}) {
    for (std::size_t c = 0; c < cols.contacts; ++c) {
      for (const char* axis : {"x", "y", "z", "rx", "ry", "rz"}) {
        os << ',' << field << '_' << contact_names[c] << '_' << axis;
      }
    }
  }
  os << ",jbox_width_min,jbox_width_joint,jbox_inverted,jbox_cut";
  os << ",jbox_viab,jbox_nonviable";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    os << ",soft_res_" << contact_names[c];
  }
  os << ",obs_contact_loaded,obs_contact_valid";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    os << ",contact_phase_" << contact_names[c];
  }
  os << ",contact_early,contact_late,contact_timeouts";
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    os << ",obs_fz_" << contact_names[c];
  }
  os << ",obs_contact_touch,obs_seed_ticks";
  os << ",sample_dq_max,sample_dq_joint,sample_quat_dist,sample_reject_joint,sample_reject_q,"
        "sample_reject_kind,sample_reject_n,sample_height,sample_hold_check,sample_hold_joint,"
        "sample_hold_dq_max";
  os << ",mpc_ref_psi0,mpc_ref_psi1,mpc_ref_psi1_wm,mpc_ref_anchor,mpc_ref_anchor_dx,"
        "mpc_ref_anchor_dy,mpc_ref_support_z,mpc_ref_base_z";
  os << ",support_holds,hold_caps";
  os << ",ref_sat_joints,ref_sat_dq_max";
  os << ",support_extend_ticks";
  os << ",mpc_ref_heading_err";
  os << ",dcm_why,dcm_cut,dcm_cut_least,dcm_candidates,dcm_remaining,dcm_cost_now,dcm_cost_best,"
        "dcm_dx,dcm_dy,dcm_dx_free,dcm_dy_free,dcm_schedule_id,dcm_shift,dcm_awaiting,"
        "dcm_revision,dcm_refused_time,dcm_refused_swing,dcm_refused_speed,dcm_reach_x,"
        "dcm_reach_y";
  os << ",fb_cap_scale,fb_cap_block";
  for (const char* axis : {"vx", "vy", "vz", "wx", "wy", "wz"}) {
    os << ",fb_base_" << axis;
  }
  for (std::size_t c = 0; c < cols.contacts; ++c) {
    for (const char* axis : {"fx", "fy", "fz", "tx", "ty", "tz"}) {
      os << ",fb_wrench_" << contact_names[c] << '_' << axis;
    }
  }
  os << ",fb_push_scale";
}

inline void WriteLocomotionDiagLogRow(std::ostream& os, const LocomotionDiagLogPod& p,
                                      const LocomotionDiagLogColumns& cols) {
  os << p.t_relative_s << ',' << p.tick << ',' << p.tick_count << ','
     << static_cast<unsigned>(p.mode) << ',' << (p.estop ? 1 : 0) << ','
     << static_cast<unsigned>(p.fault_cause) << ',' << (p.fault_latched ? 1 : 0) << ','
     << p.fault_count << ',' << p.pose_guard_mask << ',' << static_cast<unsigned>(p.source_status)
     << ',' << p.source_fresh_mask << ',' << p.source_valid_mask << ',' << p.source_bad_ticks << ','
     << p.source_sequence << ',' << p.source_age_us << ',' << static_cast<unsigned>(p.health) << ','
     << p.health_bad_run << ',' << (p.tau_valid ? 1 : 0) << ',' << (p.qp_converged ? 1 : 0) << ','
     << p.qp_status << ',' << p.qp_iterations << ',' << p.rows_dropped << ',' << p.solve_time_us
     << ',' << p.wbc_tick_us << ',' << p.qp_pri_res << ',' << p.qp_dua_res << ','
     << p.eom_residual_inf << ',' << p.margin_friction_n << ',' << p.margin_cop_nm << ','
     << p.margin_yaw_nm << ',' << p.margin_torque_nm << ',' << p.margin_joint_accel << ','
     << (p.margins_stale ? 1 : 0);
  for (double x : p.base_p) {
    os << ',' << x;
  }
  for (double x : p.base_q_xyzw) {
    os << ',' << x;
  }
  for (double x : p.base_v) {
    os << ',' << x;
  }
  for (double x : p.ref_base_p) {
    os << ',' << x;
  }
  for (double x : p.com) {
    os << ',' << x;
  }
  os << ',' << static_cast<unsigned>(p.ref_source) << ',' << p.plan_id << ',' << p.policy_age_us
     << ',' << (p.mpc_converged ? 1 : 0) << ',' << p.mpc_solve_us << ',' << p.schedule_epoch << ','
     << p.contact_mask << ',' << p.plausibility_rejects << ',' << p.u_fb_norm << ','
     << p.mpc_state_epoch;
  for (std::size_t i = 0; i < cols.contacts * 3; ++i) {
    os << ',' << p.foot_p[i];
  }
  for (double x : p.a_opt_base) {
    os << ',' << x;
  }
  os << ',' << p.servo_norm << ',' << p.ff_norm;
  for (std::size_t i = 0; i < cols.contacts * 6; ++i) {
    os << ',' << p.lambda[i];
  }
  for (std::size_t i = 0; i < cols.joints; ++i) {
    os << ',' << p.v[i];
  }
  for (std::size_t i = 0; i < cols.joints; ++i) {
    os << ',' << p.tau_servo[i];
  }
  os << ',' << p.cmd_vx << ',' << p.cmd_vy << ',' << p.cmd_wz << ',' << p.cmd_h << ','
     << (p.cmd_valid ? 1 : 0) << ',' << p.gait_latest;
  for (double x : p.ref_base_v) {
    os << ',' << x;
  }
  os << ',' << p.meas_contact_valid;
  const auto& s = p.sample;
  os << ',' << p.plan_holds << ',' << s.plan_id << ',' << (s.converged ? 1 : 0) << ','
     << s.iterations << ',' << s.prim_inf << ',' << s.prim_head << ',' << s.prim_node << ','
     << s.dual_inf << ',' << s.mask << ',' << s.progress << ',' << s.a_joint_max << ','
     << s.a_joint_idx << ',' << static_cast<unsigned>(s.check);
  const auto& e = p.estimator;
  os << ',' << (e.initialized ? 1 : 0) << ',' << static_cast<unsigned>(e.reset_reason) << ','
     << e.reset_count << ',' << e.imu_sequence << ',' << e.periods << ','
     << static_cast<double>(e.skew_ns) * 1e-3 << ',' << e.hold_ticks << ','
     << static_cast<unsigned>(e.step_status) << ',' << static_cast<unsigned>(e.core_status) << ','
     << (e.report_valid ? 1 : 0) << ',' << e.planned_mask << ',' << e.estimated_mask << ','
     << e.no_anchor_ticks << ',' << e.gated_ticks << ',' << e.refused_ticks << ','
     << static_cast<unsigned>(e.unobservable);
  for (double x : e.imu) {
    os << ',' << x;
  }
  const std::size_t nc = cols.contacts;
  for (const auto* field : {&e.mode, &e.reason, &e.update}) {
    for (std::size_t c = 0; c < nc; ++c) {
      os << ',' << static_cast<unsigned>((*field)[c]);
    }
  }
  for (const auto* field : {&e.evidence, &e.speed, &e.m2}) {
    for (std::size_t c = 0; c < nc; ++c) {
      os << ',' << (*field)[c];
    }
  }
  for (std::size_t i = 0; i < locomotion::kEstimatorCovDiagBase + 3 * nc; ++i) {
    os << ',' << e.p_diag[i];
  }
  os << ',' << static_cast<unsigned>(p.state_source);
  for (std::size_t i = 0; i < nc * 6; ++i) {
    os << ',' << p.wrench_des[i];
  }
  for (std::size_t i = 0; i < cols.joints; ++i) {
    os << ',' << p.servo_kp[i];
  }
  for (std::size_t i = 0; i < cols.joints; ++i) {
    os << ',' << p.servo_kd[i];
  }
  const auto& m = p.mpc_last;
  os << ',' << m.seq << ',' << static_cast<int>(m.outcome) << ',' << m.err << ',' << m.iterations
     << ',' << (m.converged ? 1 : 0) << ',' << (m.cold_start ? 1 : 0) << ',' << m.prim_inf << ','
     << m.consumed_prim << ',' << m.compute_us << ',' << m.state_sequence << ',' << m.state_epoch
     << ',' << m.plan_id;
  os << ',' << static_cast<unsigned>(p.cmd_input) << ',' << static_cast<int>(p.cmd_deadman);
  // Age in µs; −1 (never received / no site) stays −1, not −0.001.
  os << ',' << (e.imu_valid ? 1 : 0) << ','
     << (e.imu_age_ns < 0 ? -1.0 : static_cast<double>(e.imu_age_ns) * 1e-3);
  os << ',' << (p.mpc_sync_lockstep ? 1 : 0) << ',' << p.mpc_trigger_tick << ',' << p.mpc_wait_us
     << ',' << p.mpc_wait_count << ',' << p.mpc_pending_superseded;
  os << ',' << static_cast<int>(e.level_state) << ',' << e.level_used << ',' << e.level_gated;
  os << ',' << p.hand_ff_mask << ',' << p.hand_gravity_age << ',' << p.hand_gravity_held << ','
     << p.hand_ff_max_abs;
  for (const auto* field : {&p.anchor_err, &p.anchor_acc}) {
    for (std::size_t i = 0; i < nc * 6; ++i) {
      os << ',' << (*field)[i];
    }
  }
  os << ',' << p.jbox_width_min << ',' << p.jbox_width_joint << ',' << p.jbox_inverted << ','
     << p.jbox_cut;
  os << ',' << p.jbox_viab << ',' << p.jbox_nonviable;
  for (std::size_t c = 0; c < nc; ++c) {
    os << ',' << p.soft_res[c];
  }
  os << ',' << p.obs_contact_loaded << ',' << p.obs_contact_valid;
  for (std::size_t c = 0; c < nc; ++c) {
    os << ',' << (p.contact_phases < 0 ? -1 : (p.contact_phases >> static_cast<int>(4 * c)) & 0xF);
  }
  os << ',' << p.contact_early << ',' << p.contact_late << ',' << p.contact_timeouts;
  for (std::size_t c = 0; c < nc; ++c) {
    os << ',' << p.obs_fz[c];
  }
  os << ',' << p.obs_contact_touch << ',' << p.obs_seed_ticks;
  const auto& k = s.checked;
  os << ',' << s.dq_max << ',' << s.dq_joint << ',' << k.quat_dist << ',' << k.reject_joint << ','
     << k.reject_q << ',' << static_cast<unsigned>(k.reject_kind) << ',' << k.reject_n << ','
     << k.height << ',' << static_cast<int>(s.hold_check) << ',' << s.hold_joint << ','
     << s.hold_dq_max;
  // The newest MPC attempt's reference trace: NaN / −1 = no value (no MPC, or
  // that attempt built no reference); anchor_dx/dy are 0 when no anchor engaged.
  const auto& rt = m.ref_trace;
  os << ',' << rt.psi0 << ',' << rt.psi1 << ',' << rt.psi1_rate_extension << ','
     << rt.anchor_engaged << ',' << rt.anchor_dx << ',' << rt.anchor_dy << ',' << rt.support_level0
     << ',' << rt.base_height_ref0;
  os << ',' << p.support_holds << ',' << p.hold_caps;
  os << ',' << s.sat_joints << ',' << s.sat_dq_max;
  os << ',' << p.support_extend_ticks;
  os << ',' << rt.heading_error;
  const auto& sd = rt.step;
  os << ',' << static_cast<int>(sd.why) << ',' << sd.cut_nodes << ',' << sd.least_cost_cut << ','
     << sd.candidates << ',' << sd.remaining_s << ',' << sd.cost_now << ',' << sd.cost_best << ','
     << sd.dx << ',' << sd.dy << ',' << sd.dx_free << ',' << sd.dy_free << ',' << sd.schedule_id
     << ',' << sd.shift_nodes << ',' << sd.awaiting << ',' << sd.schedule_revision << ','
     << sd.refused_time << ',' << sd.refused_swing << ',' << sd.refused_speed << ',' << sd.reach_x
     << ',' << sd.reach_y;
  os << ',' << s.fb_cap_scale << ',' << s.fb_cap_block;
  for (const double a : p.fb_base) {
    os << ',' << a;
  }
  for (std::size_t i = 0; i < nc * 6; ++i) {
    os << ',' << p.fb_wrench[i];
  }
  os << ',' << s.fb_push_scale;
}

}  // namespace integrated_bringup

#endif  // INTEGRATED_BRINGUP_LOGGING_LOCOMOTION_DIAG_LOG_POD_HPP_
