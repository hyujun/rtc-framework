// ── locomotion_controller — the humanoid whole-body controller ────────────────
//
// One tick: the measured state (MeasuredStateSource) → the full model's
// kinematics (every end-effector and contact frame, hands at their measured
// pose) → the reduced model's dynamics (hands locked at neutral: the hands are
// held still and their mass is folded into the arm ends) → the whole-body QP
// (rtc_tsid LocomotionFormulationBuilder) → pd_feedforward on the body group:
// a position target (pd_feedforward.target, below) plus the QP's torque as
// feedforward, with the controller's own PD gains on the wire. Hand groups
// are held at the pose they had on their first readable tick after the last
// restart (an activation, a reset, either E-STOP edge) — before the body's
// reference is latched, so a hand never follows a push while the body waits.
// Under the MPC, whose model locks the hands at reference.q_default, that hold
// is q_default from the same first tick (the hands go there while the body may
// still be waiting: the dynamics model has them nowhere else).
//
// The hand hold is pd_feedforward on the device's own servo (no gains on the
// wire) with the hand's gravity as feedforward, hand_feedforward.gravity_gain ×
// g_a clamped to the hand roster's max_torque — #1289: a simulator cancels a
// position-mode group's weight with an external lift, which on a floating base
// takes the hand's weight off the robot. g_a is the loop-consistent gravity of
// the hand's actuated joints at the measured base pose and joints
// (support/closed_chain_gravity.hpp), evaluated on a tick with a valid state
// for each hand with a sample (MeasuredRobotState::valid_mask); a tick that
// cannot evaluate it keeps the last one. Until a hand's first evaluation after
// an activation the hand is a kPosition hold, as before; from then on it stays
// pd_feedforward through resets and E-STOP edges (each switch moves the
// simulator's lift on and off). gravity_gain 0 builds no model: every hand is
// pd_feedforward with no feedforward from its first readable tick.
//
// The reference (LocomotionDiagLogPod::ReferenceSource):
//   idle   the latched pose: the measured pose at the first valid tick the
//          pose guard passes (below), zero velocity and acceleration, and the
//          static contact wrench of that pose (two contacts: the weight split
//          by the lever rule along the line between them — half each when
//          they are closer than 5 cm — and the centres of pressure placed,
//          within ±0.1 m of each contact's origin, so that they balance
//          gravity at the CoM; otherwise an equal share of the weight).
//          Without an MPC (`mpc:` absent or mpc.enabled false) this is the
//          only reference.
//   stand  the MPC plan, sampled each tick: q / v / a and the contact wrench
//          copied block for block into the QP's reference (base twist and
//          acceleration in the base LOCAL frame, wrenches on world axes, the
//          model's contact order), every contact in support.
//   walk   the same with a contact in swing (the plan's contact mask).
//   fault  the latch below.
// idle → stand needs a usable plan (finite, of the current model and state
// epochs, younger than mpc.max_policy_age_s, past the plausibility check) that
// is not an unconverged standing solve, and every contact in support. A plan
// published unconverged by the online budget keeps stand: the producer's
// publish rule bounds its residual. stand / walk → idle only when the plan is
// lost (evicted, refused, implausible); the pose re-latches from the
// measurement if the pose guard passes it WITH the stance checks
// (fault.pose_guard.relatch_*, pose_guard.hpp) — every contact frame within
// relatch_spread_m of the lowest along the mean sole normal, every two sole
// normals within relatch_normal_angle_rad, every contact the contact
// observation has a verdict for loaded, the base slower than
// relatch_base_speed_mps, the tilt below the limit — otherwise the fault
// latches at once (kPlanLoss): re-latching a swing foot would load it, and
// there is no time to wait.
// A plan the plausibility check refuses stays refused for every later sample.
// In stand / walk, a refused plan gives way to the plan followed before it,
// if that one is still held (its epochs, younger than mpc.max_policy_age_s)
// and passes the check on this tick; it is then followed as before, until a
// plausible plan replaces it or it is lost — the rule for a plan that
// arrives late. Idle → stand does not take it (idle follows nothing), and a
// held plan is not held again past a second refusal. Each hold is counted
// (plan_holds).
//
// The pose guard (locomotion/pose_guard.hpp): every latch of the reference —
// at an activation, after a fault reset, after an E-STOP clear, on a lost plan
// — first asks whether the measured pose is one to stand on: the base lane
// holds a real sample, the base quaternion, velocity and contact heights are
// finite, the quaternion is unit, and the body's tilt from vertical is at most
// fault.pose_guard.base_tilt_rad (R(2,2) ≥ cos of it). Pass → the reference
// latches on that tick. Fail → the controller stays in `waiting` (damping),
// asks again on every valid tick, and after 0.5 s of refusals (a code
// constant, in ticks of the control rate; the count restarts at every entry,
// so time spent under the E-STOP is not counted) latches the fault
// (kPoseGuard) — a robot that is down is held, not stood up. The verdict is
// logged as `pose_guard_mask` (0 = pass). A tick without a valid state is not
// a verdict: `waiting` stays, without the clock (ActivationWithTheCauseStill-
// ThereWaitsOnDamping). The guard does not know the CM's post-clear policy:
// after a clear it runs whether or not the CM then switches away.
//
// The servo target (nominal / degraded), pd_feedforward.target:
//   plan  the reference's joint pose (ref.q_des: the latched pose, or the
//         MPC plan's sample) — the servo also pulls the body toward the plan's
//         posture, which the QP itself weighs only through its posture task
//   wbc   the joint state the QP intends — its joint acceleration integrated
//         a tick at a time — so the servo resists only what the plant did not
//         do of what the QP asked, never the QP's own choice of posture.
// With wbc, each tick, per body joint:
//   q_now = q + k (q_t − q),  v_now = v + k (v_t − v),   k = exp(−dt / τ)
//   q_t ← clamp(q_now + v_now dt + ½ a dt², joint range),  v_t ← v_now + a dt
// (q, v the measurement, a the QP's acceleration, 0 on a missed solve; v_t = 0
// where the clamp acts), and q_t is the wire's target. τ =
// pd_feedforward.target_time_constant_s: 0 makes the target the one-tick
// prediction from the measurement; a longer τ lets an acceleration the plant
// falls short of build into a position error the servo corrects. The target
// starts from the measurement at every latch of the reference and after any
// tick that did not command; a tick without a valid state holds it.
//
// The servo's velocity target, pd_feedforward.velocity_target — the servo runs
// kp (q_cmd − q) + kd (v_cmd − v) + feedforward:
//   zero  v_cmd = 0: kd resists every joint motion, the QP's own included, and
//         a joint the QP moves at v trails its target by about (kd / kp) v
//   wbc   v_cmd = v_t of the wbc target above (target: wbc only), so kd resists
//         only the motion the QP did not ask for
// Only a commanding tick sends one; damping and a non-finite tick send 0.
//
// Modes (LocomotionDiagLogPod::Mode):
//   waiting   no latched reference — before the first valid state, under the
//             E-STOP, or while the pose guard refuses the pose: damping on the
//             raw body lane, nothing solved, no state to the MPC
//   nominal   the QP's torque
//   degraded  the QP missed this tick — the last valid torque is held (zero
//             until the first solve); the solve health classifies the run
//   fault     latched — damping only: feedforward −Kd_fault·v (clamped to the
//             joint torque limit), position target = the measured q, the PD
//             gains on the wire unchanged. The robot settles slowly under
//             gravity; that is the intent (no large torque from a bad state).
// Standby (ObserveStandby, RTControllerInterface): with an estimating source
// the controller asks the manager to be observed while another controller is
// the active one. Each such tick steps the source on the controller's own
// state, with every contact planned (the robot stands on what the other
// controller holds it on) — nothing else runs, nothing is commanded, nothing
// is logged. The first observed tick after a tick that commanded resets the
// source (the robot may have been moved, or have fallen, since), so each
// standby episode starts the estimator from a still sample again.
// ReadyForTakeover() is true once the source is started and its state valid
// on the last observed tick; the manager's switch waits for it and is refused
// without it, so this controller takes a robot over only with a running
// estimator and an activation that follows an observed tick does NOT reset
// the source: the first tick commands from the state the standby estimated.
// A measurement source (truth) asks for no observation and is always ready.
// That is why the gains on the wire are one set (pd_feedforward.kp / kd): the
// controller never has to stand the robot up on its servo alone while an
// estimator starts — the previous controller does that, with its own gains.
// A source that is not started on a tick that would command (it restarted
// under the E-STOP, or the controller was driven without a manager) waits in
// damping like any invalid state, and the init timeout below ends the wait.
// Fault causes: the QP's health reached Fault; the source was not ok for more
// than fault.max_source_bad_ticks ticks in a row while a reference was
// latched (an unlatched controller only waits); the source restarted its
// state (a new state epoch) while a reference was latched; an estimating
// source had not started (any status) for estimator.inekf.init.timeout_s of
// unlatched ticks outside the E-STOP, counted since the last restart of the
// reference (not necessarily in a row); the output was not finite;
// the state's model epoch is not the controller's; the plan was lost off a
// still double support; the pose guard refused the pose for the settle time.
//
// The E-STOP (TriggerEstop / ClearEstop, the CM's hooks on another thread):
// while it holds, the tick still reads the state, updates the models and
// writes its logs and status row, but latches no reference, solves nothing,
// samples no plan and writes no state to the MPC — the mode is `waiting` and
// the output damping (the CM substitutes its own hold anyway). Either edge
// restarts the reference (the robot was not following this controller in
// between), so the first valid tick after a clear goes through the pose guard
// like an activation. A fault latched before the E-STOP stays latched through
// it; a reset under the E-STOP releases it and the guard runs after the clear.
// The flag and the edge counter travel in ONE atomic word (bit 0 = active,
// the rest an edge count), so a tick reads both from the same load.
//
// Clearing the fault: ResetFault() (the CM's reset service) — the next tick
// resets the QP, re-latches the reference from the measurement (through the
// pose guard) and returns to nominal; if the cause is still there it latches
// again, which HasLatchedFault() reports. A reset, an activation and either
// E-STOP edge also restart the MPC's state stream (a new state epoch: no plan
// of the old one is sampled again) and its gait schedule. Unlike the
// controllers whose fault outlives a deactivate / activate cycle, ACTIVATING
// this controller also clears it: it is activated by an operator's switch from
// another controller that has been holding the robot, and a latch from an
// earlier session describes a robot state that switch has already replaced.
// The first tick re-latches as above and logs once that a latched fault was
// dropped.
//
// The state source (estimator.source, fixed at configure): truth copies the
// simulator's lanes, inekf estimates the base (inekf_state_source.hpp) on the
// body group's model.imu.primary_site with estimator.inekf.imu_frame as its
// frame. Each tick the source is given the contact mask of the previous tick
// (all contacts after an activation or a restart of the MPC stream) as its
// prior. A change of the source's state epoch from one tick to the next — the
// estimate restarted — restarts the MPC's state stream (no plan made on the
// old state is sampled again) and, if a reference was latched, latches the
// fault (kSource) on that tick: the base it was following jumped. Before the
// latch the restart only waits for the source to start again. The activation's
// own Reset() of the source is not such a change.
//
// YAML (`locomotion_controller:`): model.* (humanoid_model_config.hpp),
// whole_body_qp.* (rtc_tsid; `health:` sets the degraded / fault rule),
// estimator.* (measured_state_source.hpp), and
//   command_type: pd_feedforward      # the only accepted value
//   pd_feedforward: {kp: [...], kd: [...],   # body roster order, ≥ 0 [N·m/rad, N·m·s/rad]
//                    target: plan | wbc,          # the servo target (above)
//                    target_time_constant_s: τ}   # ≥ 0 [s], read by wbc only
//   fault:
//     max_source_bad_ticks: N (≥ 1)
//     damping_kd: [...]                # body roster order, ≥ 0
//     pose_guard: {base_tilt_rad: θ}   # (0, π/2]; every key required, no other key
//   hand_feedforward: {gravity_gain: k}   # [0, 2], required (the hand hold, above); > 0
//                                         # needs every hand roster's max_torque, > 0
//   topics: {<body group>: {...}, <hand group>: {...}}   # body first, then model.hand_groups
//   logs: [...]   # DeviceStateLog per group, JointFeedforwardLog (body), LocomotionDiagLog,
//                 # LocomotionTruthLog (the T tier — locomotion-controller.md "Log tiers")
//   mpc:          # optional; absent = no MPC (the idle reference only)
//     enabled: bool             # false = as if absent
//     period_nodes: N (≥ 1)     # the MPC period, in OCP node intervals; period_nodes·dt
//                               # must be a whole number of control ticks (either mode)
//     max_policy_age_s: s (≥ 0) # a plan older than this is dropped (0 = the horizon only)
//     riccati: {enabled: bool, ...}   # rtc_mpc MPCSolutionManager
//     sanity: {joint_delta_rad, base_speed, wrench_scale,   # all > 0, below
//              joint_gap: refuse | saturate}                # below
//     activation_height: config | measured   # optional; absent = config (below)
//     ocp_type / solver / kinodynamic / max_stale_solutions   # rtc_mpc MPCFactory · manager
//     sync:         # optional; absent = free_run
//       mode: free_run | lockstep   # either mode: the RT tick writes the MPC state on
//                                   # its grid only (every N ticks from the stream's
//                                   # first latched tick), so every solve's observation
//                                   # is on a node. free_run: the MPC thread is a timer
//                                   # thread of its own — it wakes every poll_period_s
//                                   # and solves a state it has not solved; the tick
//                                   # requests nothing, does not wait and follows
//                                   # whatever plan has arrived.
//                                   # lockstep: the RT tick triggers the solve every
//                                   # N = period_nodes·dt/tick ticks (N integer) and waits
//                                   # for it L ticks later; the plan is taken at exactly
//                                   # L ticks of age. Sim only: configure is refused
//                                   # unless the CM declared cm_sim_time_sync true.
//       delivery_ticks: L           # 1..N; 0 = N (one period)
//       wait_timeout_s: s           # > 0; the tick's wait for a solve past this latches
//                                   # the fault mpc_wait
//       poll_period_s: s            # free_run only (lockstep does not read it, as
//                                   # free_run does not read the two above); > 0 and at
//                                   # most the MPC period, absent = the control tick.
//                                   # How late the MPC thread may notice a new state.
//                                   # Under lockstep the command filter steps on the RT
//                                   # tick every tick_rate / command.sample_rate_hz ticks
//                                   # (an integer, else refused) on the tick clock, and
//                                   # the planner reads it on the trigger tick.
// With mpc.enabled the planner's sections are read too: command.* (the
// command filter: its base_height is the stance height), gait.*, swing.*,
// and reference.* (its q_default names the body joints and the
// hand joints; the hands are held at their q_default values, and the body
// joints go to the MPC's stage reference).
// The plausibility check of a sampled plan: a contact mask of at least one of
// the model's contacts; a unit base quaternion within sanity.joint_delta_rad
// of the measured orientation; every joint inside its model range widened by
// joint_delta_rad and within joint_delta_rad of its measured value (see
// sanity.joint_gap below); the base
// height above the lowest contact frame inside [command.h_min, command.h_max];
// the base speed at most sanity.base_speed [m/s]; no contact pulling by more
// than 2 % of the weight, and the total normal force between
// 1 / sanity.wrench_scale and sanity.wrench_scale × the robot's weight. The
// plan's accelerations are not judged; the logged check numbers 6 and 11 are
// retired (Plausible).
// sanity.joint_gap: what a joint farther than joint_delta_rad from its measured
// value does. refuse: the plan is refused. saturate: the plan is followed, that
// joint's reference pulled to joint_delta_rad from the measured angle with no
// velocity and no acceleration (the Riccati feedback's included) — before the
// QP's foot, torso and CoM references are computed from it. The range, the base
// orientation and every other check refuse as under refuse.
// The MPC thread runs on the `mpc` layout role: activation is refused under a
// launch profile that dropped it (enable_mpc:=false) while mpc.enabled is true.
//
// The velocity command (mpc.enabled, and `velocity_command: {topic}` present):
//   velocity_command: {topic: <name>}   # geometry_msgs/Twist; absent = no command path
// The external wrench lane (truth log only — nothing in the control law reads it):
//   external_wrench: {topic: <name>, max_age_ms: <ms>}   # absent or topic "" = no lane
// geometry_msgs/WrenchStamped, the wrench a simulator applies to the robot
// (rtc_mujoco_sim `external_wrench_report`). The subscription (depth 1, the
// node's default callback group) stores the message with the steady time it
// arrived; the tick copies the latest into the truth log's truth_ext_* block,
// fresh while younger than max_age_ms. Subscribed with or without the MPC.
//
// The observed contact (opt-in, an evaluation input — contact_gate.hpp):
//   contact_observation: {source: none | force_lane | residual, load_threshold_n,
//                         confirm_ticks, early, late, early_window_s, late_grace_s,
//                         late_timeout_s, settle_s, residual: {observer_gain,
//                         base_row_weight, damping, load_threshold_n, confirm_ticks,
//                         kin_speed_mps, kin_descent_mps, kin_rise_mps, kin_window_s,
//                         kin_hold_s}}
// Absent or `source: none`: the QP's contacts are the plan's mask, nothing
// else runs. `force_lane`: the body group's contact force lane says which foot
// carries load; `residual`: the joint torques do, with no force sensor
// (residual_contact_observer.hpp, its own threshold and debounce in
// `residual:`, required with that source). The gate closes a contact the plan
// still swings (`early`) and keeps a planned contact's anchor from pulling
// until its load is seen (`late`; seen within late_grace_s the touch-down was
// on time and nothing else changes). Configure is refused when mpc.enabled is
// false, `late` / `settle_s` is asked for without the contact rows' Baumgarte
// term, `force_lane` finds no force lane on the body group (inference stride
// < 4), or `residual` finds a contact that is not 6D, a reduced dynamics
// provider, a body joint without a body channel, or a touch window / hold that
// is not a whole number of ticks — a profile that asks for the observation
// never runs silently without it. With it on, the mask the MPC snapshot gets
// is the one the QP holds, not the plan's, and so is the state source's —
// except under `residual`, whose estimator gets the plan's mask of the last
// tick (EstimatorPrior). A restarted MPC stream and a lost plan put every
// contact back to "held as planned" with its full gains.
//
// linear.x / linear.y / angular.z = v_x / v_y / yaw rate, linear.z = the base
// height RATE (rtc_mpc command_filter.hpp). The subscription (depth 1, the
// node's default callback group) only stores the message with the steady time
// it arrived; a wall timer at command.sample_rate_hz (a mutually exclusive
// group, on the CM's nrt_callback executor) steps the command filter with it
// (stale after command.t_stale, a non-finite axis keeps its last accepted
// value) and hands the output to the phase manager — the filter's one writer.
// Nothing stepped yet, or stale: the command decays to rest at
// command.base_height. The timer runs from activation to deactivation; an
// activation resets the filter (the height back to command.base_height). The
// key is accepted without mpc.enabled and does nothing (the plan is the
// command's only consumer), so a profile may keep it while the MPC is off.
//
// mpc.activation_height: measured — the activation's first reference latch
// (not a later one: a fault reset, an E-STOP edge and a lost plan keep the
// commanded height) resets the filter once more, to the measured base height
// (the state's world z, the frame the planner's height is in) clamped into
// [command.h_min, command.h_max]: the robot keeps the height the controller
// before this one left it at instead of moving to command.base_height. The
// filter keeps its one writer — under lock-step the RT tick resets it; under
// free_run the tick hands the height to the wall timer, which resets the
// filter before its next step (so the timer then runs without a command topic
// too, and a solve started in the first timer period still plans at
// command.base_height).
// Each step also hands the output and the phase manager's gait to the RT tick
// through a wait-free triple buffer, for the diagnostic log only (the RT tick
// never reads the phase manager or a SeqLock the timer writes).
//
// The diagnostic log's measured contact force: contact c reads group c of the
// body group's inference lane (fx, fy, fz in values 1..3 of a group
// `sensor_layout.inference_values_per_group` wide), so the profile lists that
// lane's sources in the model's contact order. A lane narrower than 4 values,
// or with another group count than the model's contacts, logs NaN.
//
// The status topic `<body group>/locomotion_status` (diagnostic_msgs/
// DiagnosticStatus, published with the CM's non-RT snapshot, ≈ 50 Hz): level
// and values from locomotion/locomotion_status.hpp — the reference source, the
// mode, the fault cause, the plan (id, age, convergence, contact mask, epochs),
// the MPC thread's counters (as of the last 1 Hz read), the QP tick, and the
// command the filter last put out. Published with or without an MPC.
#ifndef INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTROLLER_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTROLLER_HPP_

#include "integrated_bringup/controllers/locomotion/contact_gate.hpp"
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "integrated_bringup/controllers/locomotion/inekf_state_source.hpp"
#include "integrated_bringup/controllers/locomotion/joy_command.hpp"
#include "integrated_bringup/controllers/locomotion/locomotion_status.hpp"
#include "integrated_bringup/controllers/locomotion/measured_state_source.hpp"
#include "integrated_bringup/controllers/locomotion/residual_contact_observer.hpp"
#include "integrated_bringup/controllers/locomotion/truth_log.hpp"
#include "integrated_bringup/logging/device_state_log_pod.hpp"
#include "integrated_bringup/logging/joint_feedforward_log_pod.hpp"
#include "integrated_bringup/logging/locomotion_diag_log_pod.hpp"
#include "integrated_bringup/logging/locomotion_truth_log_pod.hpp"
#include "integrated_bringup/support/closed_chain_gravity.hpp"
#include "integrated_bringup/support/owned_topics.hpp"
#include "rtc_base/threading/seqlock.hpp"
#include "rtc_controller_interface/controller_log_set.hpp"
#include "rtc_controller_interface/rt_controller_interface.hpp"
#include "rtc_mpc/comm/triple_buffer.hpp"
#include "rtc_mpc/handler/mpc_handler_base.hpp"
#include "rtc_mpc/logging/mpc_timing_logger.hpp"
#include "rtc_mpc/manager/mpc_solution_manager.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/phase/locomotion_phase_manager.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/thread/handler_mpc_thread.hpp"
#include "rtc_mpc/thread/solve_trigger_channel.hpp"
#include "rtc_mpc/types/wbc_reference.hpp"
#include "rtc_tsid/locomotion/locomotion_formulation.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#pragma GCC diagnostic pop

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace integrated_bringup {

/// Body joints the controller drives (the joint log's capacity).
inline constexpr std::size_t kLocomotionMaxBodyJoints = LocomotionDiagLogPod::kMaxJoints;

/// @brief `mpc:` (header comment). `present` false = the section is absent.
struct LocomotionMpcConfig {
  bool present{false};
  bool enabled{false};
  int period_nodes{1};
  double max_policy_age_s{0.0};  ///< checked here; the plan sampler reads it from `node`
  bool riccati_enabled{false};
  bool activation_height_measured{false};  ///< `activation_height: measured` (header comment)
  double sanity_joint_delta_rad{0.0};      ///< [rad]
  bool sanity_joint_gap_saturate{false};   ///< `sanity.joint_gap: saturate` (header comment)
  double sanity_base_speed{0.0};           ///< [m/s]
  double sanity_wrench_scale{0.0};         ///< × the robot's weight
  bool lockstep{false};                    ///< `sync.mode: lockstep` (header comment)
  int delivery_ticks{0};                   ///< `sync.delivery_ticks`; 0 = one period
  double wait_timeout_s{2.0};              ///< `sync.wait_timeout_s`
  double poll_period_s{0.0};               ///< `sync.poll_period_s`; 0 = the control tick
  YAML::Node node;                         ///< the whole section (factory and manager keys)
};

/// `contact_observation.source` (header).
enum class ContactObservationSource : std::uint8_t { kNone, kForceLane, kResidual };

/// `contact_observation.residual:` (header, residual_contact_observer.hpp).
/// Every key is required once the section is there.
struct LocomotionContactResidualConfig {
  double observer_gain{0.0};     ///< > 0 [1/s]
  double base_row_weight{0.0};   ///< > 0
  double damping{0.0};           ///< > 0
  double load_threshold_n{0.0};  ///< > 0 [N]
  int confirm_ticks{1};          ///< >= 1
  double kin_speed_mps{0.0};     ///< > 0 [m/s]
  double kin_descent_mps{0.0};   ///< > 0 [m/s]
  double kin_rise_mps{0.0};      ///< > 0 [m/s]
  double kin_window_s{0.0};      ///< > 0 [s], a whole number of ticks (checked at configure)
  double kin_hold_s{0.0};        ///< > 0 [s], a whole number of ticks (checked at configure)
};

/// `contact_observation:` (header). Every key is required once the section is
/// there; `source: none` reads the rest and uses none of it.
/// @brief `contact_observation.support_hold` — a touch-down that came late does
/// not shorten the support after it (#1300 S3-4b, contact_gate.hpp). While a
/// contact waits for its load (`late`), the gait clock is held: the MPC runs
/// the gait that much later (in whole nodes, MPCStateSnapshot::schedule_delay_s),
/// and a contact the plan opens meanwhile, or before the planned support has
/// run from the touch-down, stays closed. A wait longer than `hold_max_s`
/// stops the hold (counted). Off (the default, or no section): the plan's clock.
/// `stretch_plan` (#1300 S3-5): the clock is not held — the MPC lengthens the
/// support after the late touch-down, or the next expected one, and leaves the
/// touch-down where it is (MPCStateSnapshot::support_extension_s).
struct LocomotionSupportHoldConfig {
  bool enabled{false};
  double hold_max_s{0.0};  ///< > 0 [s], the longest wait the clock is held for
  bool stretch_plan{false};
};

struct LocomotionContactObservationConfig {
  ContactObservationSource source{ContactObservationSource::kNone};
  bool enabled{false};           ///< source != none
  double load_threshold_n{0.0};  ///< > 0 [N] (force_lane)
  int confirm_ticks{1};          ///< >= 1 (force_lane)
  bool early{false};
  bool late{false};
  double early_window_s{0.0};  ///< >= 0
  double late_grace_s{0.0};    ///< >= 0
  double late_timeout_s{0.0};  ///< > 0
  double settle_s{0.0};        ///< >= 0 (0 = none)
  bool has_residual{false};    ///< the `residual:` section is there
  LocomotionContactResidualConfig residual;
  LocomotionSupportHoldConfig support_hold;  ///< `support_hold:` (optional; off without it)
};

/// @brief The controller's own sections of its YAML (Pass 1, schema only).
struct LocomotionControllerConfig {
  locomotion::HumanoidModelConfig model;
  locomotion::EstimatorConfig estimator;
  std::vector<double> pd_kp;  ///< body roster order; length checked against the roster
  std::vector<double> pd_kd;
  /// `pd_feedforward.target_time_constant_s` [s], ≥ 0: the servo target's pull
  /// toward the measured state (header, "The servo target"); 0 = the one-tick prediction.
  double pd_target_time_constant_s{0.0};
  /// `pd_feedforward.target`: true = wbc (the QP's integrated state), false = plan.
  bool pd_target_wbc{false};
  /// `pd_feedforward.velocity_target`: true = wbc (the wbc target's velocity),
  /// false = zero (header, "The servo target"). wbc needs `target: wbc`.
  bool pd_velocity_target_wbc{false};
  int max_source_bad_ticks{1};
  std::vector<double> damping_kd;
  double pose_guard_base_tilt_rad{0.0};  ///< `fault.pose_guard.base_tilt_rad`, (0, π/2]
  /// The stance checks of a lost plan (header): `fault.pose_guard.relatch_spread_m`
  /// (> 0) along the mean sole normal, `relatch_base_speed_mps` (> 0) and
  /// `relatch_normal_angle_rad` (0, π/2] between two sole normals.
  double pose_guard_relatch_spread_m{0.0};
  double pose_guard_relatch_base_speed_mps{0.0};
  double pose_guard_relatch_normal_angle_rad{0.0};
  /// `hand_feedforward.gravity_gain`, [0, kDynamicsFeedforwardGainMax]: the hand
  /// hold's gravity feedforward (header); 0 = pd_feedforward with none.
  double hand_gravity_gain{1.0};
  YAML::Node whole_body_qp;
  LocomotionMpcConfig mpc;
  std::string velocity_command_topic;  ///< `velocity_command.topic`; empty = no command path
  /// `velocity_command.type`: false = geometry_msgs/Twist (the default), true = sensor_msgs/Joy.
  bool velocity_command_joy{false};
  locomotion::JoyCommandMapping velocity_command_joy_map{};  ///< `velocity_command.joy` (type joy)
  std::string external_wrench_topic;       ///< `external_wrench.topic`; empty = no such lane
  double external_wrench_max_age_ms{0.0};  ///< `external_wrench.max_age_ms`, > 0 with a topic
  LocomotionContactObservationConfig contact_observation;
};

/// The command timer's output with its source (one SeqLock: never torn apart).
struct LocomotionCommandOut {
  rtc::mpc::FilteredCommand cmd{};
  LocomotionCommandSource source{};
};

static_assert(std::is_trivially_copyable_v<LocomotionCommandOut>,
              "LocomotionCommandOut travels through a SeqLock");

/// @brief One Twist as the subscription stores it for the command timer.
struct RawVelocityCommandSample {
  rtc::mpc::RawVelocityCommand twist{};
  /// Which callback wrote it and what it saw (a Twist: input 0, deadman −1).
  LocomotionCommandSource source{};
  /// Steady clock at the callback. Before the first message: a stamp no clock
  /// is within t_stale of, so the filter reads it as stale (its age test is
  /// overflow-safe).
  std::int64_t recv_steady_ns{std::numeric_limits<std::int64_t>::min()};
  std::uint64_t sequence{0};  ///< +1 per message
};

static_assert(std::is_trivially_copyable_v<RawVelocityCommandSample>,
              "RawVelocityCommandSample travels through a SeqLock");

/// @brief What one command timer step hands the RT tick for the diagnostic log.
struct LocomotionCommandLogSample {
  double v_x{0.0};
  double v_y{0.0};
  double omega_z{0.0};
  double base_height{0.0};
  bool fresh{false};        ///< the filter's input was fresh at this step
  std::int32_t gait{-1};    ///< the phase manager's gait index; −1 = none
  std::uint8_t input{0};    ///< LocomotionCommandSource::input of the step's sample
  std::int8_t deadman{-1};  ///< LocomotionCommandSource::deadman of the step's sample
};

static_assert(std::is_trivially_copyable_v<LocomotionCommandLogSample>,
              "LocomotionCommandLogSample travels through a triple buffer");

/// @throws std::invalid_argument naming the key on a missing / unknown key of
///         `pd_feedforward`, `fault`, `fault.pose_guard`, `hand_feedforward`, `mpc`,
///         `velocity_command` or `external_wrench`, a gain that is negative or not
///         finite, a `hand_feedforward.gravity_gain` above 2, a `base_tilt_rad`
///         outside (0, π/2] or not finite, a `command_type` other than pd_feedforward, an
///         empty command topic, an external wrench age that is not finite and > 0, or a
///         model / estimator section its own parser refuses.
[[nodiscard]] LocomotionControllerConfig ParseLocomotionControllerConfig(const YAML::Node& cfg);

/// @brief The residual observer's settings from `contact_observation.residual`
///        at the control tick `dt` [s] — everything but the channel map
///        (joint_channel, body_channels), which is the caller's device layout.
///        Shared by the controller and the offline replay (estimator_replay).
/// @return "" or why not: kin_window_s / kin_hold_s not a whole number of ticks.
[[nodiscard]] std::string ResidualObserverSettings(
    const LocomotionContactResidualConfig& r, double dt,
    locomotion::ResidualContactObserver::Config& out);

/// ### Contract (구속 규범 — 깨면 조용히 틀린다)
///   - kinematics 는 full 모델 (손 포함), dynamics 는 손을 neutral 에 잠근 reduced 모델이다. 측정
///   상태는 `MeasuredStateSource` 로만 받는다 — device lane 을 직접 읽지 않는다.
///   - 자기 PD 게인을 매 tick wire 에 선언한다 (`has_pd_gains`). sim 의 게인은 sticky 라, 게인을
///   선언하지 않는 컨트롤러는 직전 컨트롤러의 게인을 물려받는다.
///   - fault latch 출력은 감쇠뿐이다 (hold 를 합성하지 않는다). latch 는 reset 서비스와 재활성화 가
///   푼다 — 활성화가 latch 를 유지하는 다른 컨트롤러와 다른 이유는 헤더가 갖는다.
///   - MPC plan 은 잃었을 때만 latch 자세로 돌아간다 (미수렴 online 해는 유지) — 접촉이 정지 양발
///   지지가 아니면 재latch 대신 fault. 타당성에 걸린 plan 은 fault 가 아니다. `mpc:` 없음과
///   `mpc.enabled: false` 는 bit 동일해야 한다.
///   - E-STOP 중에는 reference 를 latch 하지 않는다 (`waiting`: QP · plan · MPC 상태 쓰기 없음,
///   측정 · 모델 · 로그 · 상태 Store 는 유지 — PROC-7). reference 를 latch 하는 모든 입구 (활성화 ·
///   reset · 해제 · plan 상실) 는 자세 가드를 지난다 — 통과 즉시 latch, 거부는 `waiting` 뒤
///   `pose_guard` fault (plan 상실은 즉시). 가드는 순수 함수이고 판정량 추가는 YAML 키가 아니라 그
///   함수에 한다. 손 hold 는 몸의 latch 와 무관하게 첫 readable tick 이다.
///   - Twist 명령은 구독 콜백이 저장만 하고 (`SeqLock`), 필터 `Step` 과 phase manager `SetCommand`
///   는 timer 하나가 한다 (유일 writer — 콜백에서 Step 하면 주기가 메시지에 끌려간다). 상태 토픽은
///   RT tick 의 POD Store → publish thread 의 문자열 조립이다 (RT 쪽 포매팅 금지).
class LocomotionController final : public rtc::RTControllerInterface {
 public:
  using Mode = LocomotionDiagLogPod::Mode;
  using FaultCause = LocomotionDiagLogPod::FaultCause;
  using ReferenceSource = LocomotionDiagLogPod::ReferenceSource;

  explicit LocomotionController(std::string_view urdf_path);
  ~LocomotionController() override;

  [[nodiscard]] rtc::ControllerOutput Compute(const rtc::ControllerState& state) noexcept override;

  /// @return true with an estimating state source (header, Standby)
  [[nodiscard]] bool WantsStandbyObservation() const noexcept override { return wants_standby_; }

  /// @brief One standby tick: steps the state source, commands nothing (header, Standby).
  /// @param state the tick's device state in this controller's group order
  void ObserveStandby(const rtc::ControllerState& state) noexcept override;

  /// @return whether the source was started and valid on the last observed
  ///         tick; always true for a measurement source (header, Standby)
  [[nodiscard]] bool ReadyForTakeover() const noexcept override {
    return !wants_standby_ || takeover_ready_.load(std::memory_order_acquire);
  }

  void SetDeviceTarget(int /*device_idx*/, std::span<const double> /*target*/) noexcept override {}

  [[nodiscard]] GoalKinds AcceptedGoalKinds(int /*device_idx*/) const noexcept override {
    return {.joint = false, .task = false};
  }

  [[nodiscard]] std::string_view Name() const noexcept override { return "LocomotionController"; }

  [[nodiscard]] rtc::CommandType GetCommandType() const noexcept override {
    return rtc::CommandType::kPdFeedforward;
  }

  void TriggerEstop() noexcept override;
  void ClearEstop() noexcept override;
  [[nodiscard]] bool IsEstopped() const noexcept override;
  void ResetFault() noexcept override;
  [[nodiscard]] bool HasLatchedFault() const noexcept override;

  void LoadConfig(const YAML::Node& cfg) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state,
                              rclcpp_lifecycle::LifecycleNode::SharedPtr node,
                              const YAML::Node& yaml_cfg) noexcept override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) noexcept override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) noexcept override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) noexcept override;
  void PublishNonRtSnapshot(const rtc::PublishSnapshot& snap) noexcept override;

  // ── Read-only views (tests, diagnostics; the RT thread's last tick) ────────
  [[nodiscard]] const std::string& ConfigError() const noexcept { return config_error_; }

  [[nodiscard]] const LocomotionDiagLogPod& LastDiag() const noexcept { return diag_; }

  /// The last tick's T-tier record, filled every tick (pushed only when a
  /// truth lane was fresh and the log is configured).
  [[nodiscard]] const LocomotionTruthLogPod& LastTruthLog() const noexcept { return truth_log_; }

  [[nodiscard]] const JointFeedforwardLogPod& LastJointLog() const noexcept { return joint_log_; }

  [[nodiscard]] const locomotion::MeasuredRobotState& LastMeasuredState() const noexcept {
    return measured_;
  }

  [[nodiscard]] const rtc::tsid::ControlReference& Reference() const noexcept { return ref_; }

  [[nodiscard]] const rtc::tsid::CommandOutput* LastSolve() const noexcept { return last_solve_; }

  /// The servo target after the last tick (header, "The servo target"), body
  /// order: the position on the wire and the velocity it is propagated with.
  [[nodiscard]] const std::array<double, kLocomotionMaxBodyJoints>& ServoTargetPosition()
      const noexcept {
    return target_q_;
  }

  [[nodiscard]] const std::array<double, kLocomotionMaxBodyJoints>& ServoTargetVelocity()
      const noexcept {
    return target_v_;
  }

  [[nodiscard]] const pinocchio::Model& FullModel() const noexcept { return *full_model_; }

  [[nodiscard]] const pinocchio::Model& ReducedModel() const noexcept { return *reduced_model_; }

  /// A frame of the full model, from the last tick's forward kinematics.
  [[nodiscard]] std::optional<pinocchio::SE3> FullFramePlacement(std::string_view frame) const;

  [[nodiscard]] const locomotion::DeviceIndices& Indices() const noexcept { return indices_; }

  /// The measured-state source (null until the device configs wire it).
  [[nodiscard]] const locomotion::MeasuredStateSource* StateSource() const noexcept {
    return source_.get();
  }

  /// True when this configuration runs the MPC (mpc.enabled).
  [[nodiscard]] bool MpcEnabled() const noexcept { return mpc_enabled_; }

  /// True when the MPC runs in lock-step with the RT tick (`mpc.sync.mode: lockstep`).
  [[nodiscard]] bool MpcLockstep() const noexcept { return mpc_lockstep_; }

  /// Free run: the MPC thread's poll period [s] (`sync.poll_period_s`, the
  /// control tick when absent); 0 under lock-step.
  [[nodiscard]] double MpcPollPeriodS() const noexcept { return mpc_poll_period_s_; }

  /// The grid period (either mode) and the lock-step's delivery delay, in ticks.
  [[nodiscard]] std::int64_t MpcGridTicks() const noexcept { return mpc_grid_ticks_; }

  [[nodiscard]] std::int64_t MpcDeliveryTicks() const noexcept { return mpc_delivery_ticks_; }

  /// The trigger channel, either mode (tests read it; the tick requests on it).
  [[nodiscard]] const rtc::mpc::SolveTriggerChannel& MpcChannel() const noexcept {
    return mpc_channel_;
  }

  /// The MPC thread, or null before the first activation that spawned it.
  [[nodiscard]] const rtc::mpc::MPCThread* MpcThread() const noexcept { return mpc_thread_.get(); }

  [[nodiscard]] const rtc::mpc::MPCSolutionManager& MpcManager() const noexcept {
    return mpc_manager_;
  }

  /// The last tick's sample of the plan (`valid` false when none was usable).
  [[nodiscard]] const rtc::mpc::WbcReference& LastPlanSample() const noexcept { return wbc_ref_; }

  [[nodiscard]] ReferenceSource Source() const noexcept {
    return fault_latched_tick_ ? ReferenceSource::kFault : ref_source_;
  }

  /// True when a command subscription exists (mpc.enabled and a topic configured):
  /// the Twist one or, under `velocity_command.type: joy`, the Joy one.
  [[nodiscard]] bool VelocityCommandSubscribed() const noexcept {
    return velocity_sub_ != nullptr || joy_sub_ != nullptr;
  }

  /// True when the external wrench lane has a subscription (`external_wrench.topic`).
  [[nodiscard]] bool ExternalWrenchSubscribed() const noexcept {
    return external_wrench_sub_ != nullptr;
  }

  /// The command filter's last output (what the phase manager was last given).
  [[nodiscard]] rtc::mpc::FilteredCommand LastCommand() const noexcept {
    return command_out_.Load().cmd;
  }

  /// The input behind LastCommand: type, deadman, Joy rejects.
  [[nodiscard]] LocomotionCommandSource LastCommandSource() const noexcept {
    return command_out_.Load().source;
  }

  /// Messages (Twist or Joy) the subscription stored since the last activation.
  [[nodiscard]] std::uint64_t VelocityCommandsReceived() const noexcept {
    return raw_command_.Load().sequence;
  }

 protected:
  void OnDeviceConfigsSet() override;

 private:
  friend struct LocomotionControllerTestAccess;

  struct ParsedLogEntry {
    std::string msg_type;
    std::string instance;
  };

  void InitModels();
  [[nodiscard]] std::vector<std::string> ContactFrameNames() const;
  [[nodiscard]] std::string WireDevices();
  /// `contact_observation.source: residual`, once the device indices are built
  /// (configure); "" or why not.
  [[nodiscard]] std::string MakeResidualObserver(
      const locomotion::ResidualContactObserver::Config& settings);
  void ResetLogState() noexcept;

  // The MPC (mpc_reference.cpp). Off the RT thread: BuildMpc (Pass 1),
  // SpawnMpcThread (first activation; a null handler = the factory's),
  // PauseMpc, StopMpcThread, LogMpcTick (the 1 Hz aux timer).
  void BuildMpc(const YAML::Node& cfg);
  [[nodiscard]] bool SpawnMpcThread(std::unique_ptr<rtc::mpc::MPCHandlerBase> handler) noexcept;
  void StopMpcThread() noexcept;
  void PauseMpc() noexcept;  ///< the command timer off, sampling off, the thread paused
  /// Disarm the channel and wait (bounded, tens of ms) for the tick to leave
  /// Compute (a lock-step tick released from its wait, a free run's request)
  /// — before the thread is paused or stopped (the channel's contract).
  void ReleaseTriggerTick() noexcept;
  void LogMpcTick() noexcept;
  // The velocity command (command.cpp). Off the RT thread: the subscription
  // callback (Store only), the timer (the filter's one writer).
  void OnVelocityCommand(const geometry_msgs::msg::Twist& msg) noexcept;
  void OnJoyCommand(const sensor_msgs::msg::Joy& msg) noexcept;
  /// The external wrench subscription callback (off the RT thread; the lane's
  /// one writer): the message with the steady time it arrived.
  void OnExternalWrench(const geometry_msgs::msg::WrenchStamped& msg) noexcept;
  /// The sample before any message (and after an activation): stale, at rest,
  /// tagged with the configured input.
  [[nodiscard]] RawVelocityCommandSample RestCommandSample() const noexcept;
  void StepCommand() noexcept;  ///< the wall timer's step (free_run)
  /// Lock-step: one filter step on the RT tick, every `cmd_step_ticks_` ticks,
  /// on the tick clock (the input's age too); the planner gets the latest
  /// output on the trigger tick only.
  void StepCommandOnTick() noexcept;
  /// RT tick, the activation's first latch under `mpc.activation_height:
  /// measured` (header): the measured base height to the command filter.
  void LatchActivationHeight() noexcept;
  void PushCommand(const rtc::mpc::FilteredCommand& cmd, const LocomotionCommandSource& source,
                   bool to_planner) noexcept;
  void StartCommandTimer() noexcept;  ///< activation: the filter reset, the timer up
  void StopCommandTimer() noexcept;   ///< from PauseMpc and StopMpcThread
  void StoreMpcCounters() noexcept;   ///< the 1 Hz timer (and the thread's stop: zeros)
  /// This thread's overruns since it was spawned. Lock-step: the waits that
  /// held the RT tick longer than one tick period (the controller manager's
  /// "slow step" in sim sync, for the MPC). Free run: the grid states
  /// overwritten before the polling thread solved them.
  [[nodiscard]] std::uint64_t MpcOverruns() const noexcept;
  // On the RT thread, in tick order.
  void WriteMpcState() noexcept;
  /// After FollowPlan: how long the robot has stood on a full-support plan
  /// with every contact closed, no level start running and the commanded
  /// height at rest, within @ref kStandHeightStillM (`stand_settled_ticks_`).
  /// A walk, a lost plan and every restart of the stream (activation, fault
  /// reset, either E-STOP edge) start it over. The last two also drop a step
  /// the MPC has already put into the stand, and the plans solved from before
  /// it (MPCSolutionManager::RestartStand; a lost plan under `stand_step`
  /// only); a moving height does not.
  void TrackStandSettled() noexcept;
  /// The MPC may not put a step into standing (`stand_step`): the stand is
  /// younger than @ref kStandStepSettleS. Sent with every state
  /// (MPCStateSnapshot::step_inhibit).
  [[nodiscard]] bool StandStepInhibited() const noexcept;
  void FollowPlan(const rtc::ControllerState& state) noexcept;
  /// Lock-step (header): wait for a due solve, follow, trigger on the grid.
  void LockstepTick(const rtc::ControllerState& state) noexcept;
  /// Free run (header): follow, write the state and trigger on the grid
  /// without waiting.
  void FreeRunTick(const rtc::ControllerState& state) noexcept;
  /// Lock-step: block until the outstanding solve is answered (or the timeout
  /// latches the fault, or the channel is disarmed).
  void WaitForSolve() noexcept;
  /// The plausibility check (header): 0 or the failed check's number. `detail`,
  /// when given, gets the quantities of the checks it reached (the diag log);
  /// the verdict does not depend on it.
  [[nodiscard]] std::uint8_t Plausible(const rtc::mpc::WbcReference& r,
                                       LocomotionPlanCheckDiag* detail = nullptr) const noexcept;
  /// Check 5 refused `r`: the refused joints' count and the one past its bound
  /// by the most, into `d` (diag only).
  void DescribeJointRefusal(const rtc::mpc::WbcReference& r,
                            LocomotionPlanCheckDiag& d) const noexcept;
  /// max |q_plan − q_measured| over the body joints and its joint; NaN / −1
  /// when `r` is of another layout (diag only).
  void MaxJointDelta(const rtc::mpc::WbcReference& r, double& dq,
                     std::int32_t& joint) const noexcept;
  /// Record the sampled plan for the diag log, before the check.
  void RecordSample(bool sampled) noexcept;
  /// Count the plausibility refusal of wbc_ref_'s plan (refused for good).
  void NoteRefusal(std::uint8_t check) noexcept;
  /// The sampled plan was refused: follow the one followed before it
  /// (header). True when it is held and plausible, in wbc_ref_.
  [[nodiscard]] bool HoldEarlierPlan() noexcept;
  /// Idle follows nothing: no plan to go back to.
  void ForgetFollowedPlans() noexcept;
  void CopyPlan() noexcept;
  /// `sanity.joint_gap: saturate` (header): bound the copied plan's joints about the measured ones.
  void SaturateJointGap() noexcept;
  /// Hold exactly `mask`, with every contact's gate state and anchor gain
  /// back to "as planned" (a restarted stream, a lost plan).
  void ApplyContactMask(std::uint32_t mask) noexcept;
  /// The followed plan's mask through the contact gate (the mask itself when
  /// the observation is off).
  void ApplyPlannedContacts(std::uint32_t planned) noexcept;
  void WriteContactSet(std::uint32_t mask) noexcept;
  void LosePlan(const rtc::ControllerState& state) noexcept;
  /// The contact frames' world z from the tick's kinematics, in contact order;
  /// returns how many were written (the pose guard and the plausibility check).
  [[nodiscard]] std::size_t ContactHeights(
      std::array<double, LocomotionDiagLogPod::kMaxContacts>& z) const noexcept;
  void RestartMpcStream() noexcept;

  // Compute() pieces, in tick order.
  void ServiceRequests() noexcept;
  void ReadState(const rtc::ControllerState& state, int64_t now_ns) noexcept;
  /// The contact observer's verdict of this tick (after ReadState: it reads the
  /// dynamics model ReadState refreshed).
  void ObserveContacts(const rtc::ControllerState& state, int64_t now_ns) noexcept;
  /// The contact mask the state source's estimator is given (header): the last
  /// tick's applied mask, or under `source: residual` the plan's.
  [[nodiscard]] std::uint32_t EstimatorPrior() const noexcept;
  /// The pose guard on this tick's measured state (header); `stance` adds the
  /// contact-spread and base-speed checks of a lost plan. Logs the verdict.
  [[nodiscard]] std::uint32_t GuardPose(bool stance) noexcept;
  /// The stance entries: guard → latch, or wait and after the settle time latch kPoseGuard.
  void TryLatchReference(const rtc::ControllerState& state) noexcept;
  void LatchReference(const rtc::ControllerState& state) noexcept;
  void UpdateModels() noexcept;
  void Solve() noexcept;
  void Latch(FaultCause cause) noexcept;
  void FillOutput(const rtc::ControllerState& state, rtc::ControllerOutput& out) noexcept;
  /// The servo target of this tick into target_q_ (header, "The servo target").
  void UpdateServoTarget() noexcept;
  void FillDamping(const rtc::ControllerState& state, rtc::DeviceOutput& body) noexcept;
  void FillHands(const rtc::ControllerState& state, rtc::ControllerOutput& out) noexcept;
  /// The hands' gravity at this tick's valid state (header, the hand hold).
  void UpdateHandGravity() noexcept;
  void FillLogs(const rtc::ControllerState& state, const rtc::ControllerOutput& out, int64_t now_ns,
                double tick_us) noexcept;
  void RestartReference() noexcept;  ///< re-latch on the next valid tick, QP reset
  void ClearLatch() noexcept;

  rclcpp::Logger logger_;

  // ── Configuration (Pass 1 / Pass 3; read-only once configured) ────────────
  LocomotionControllerConfig cfg_;
  bool cfg_loaded_{false};
  std::string config_error_{"the controller configuration has not been loaded"};
  std::vector<ParsedLogEntry> parsed_log_entries_;
  std::string urdf_path_;
  std::shared_ptr<rtc_urdf_bridge::PinocchioModelBuilder> builder_;
  std::shared_ptr<const pinocchio::Model> full_model_;     ///< body + hands (kinematics)
  std::shared_ptr<const pinocchio::Model> reduced_model_;  ///< hands locked (dynamics)
  std::vector<std::string> full_joint_order_;
  std::vector<std::string> body_joint_names_;
  std::vector<std::vector<std::string>> hand_joint_names_;
  locomotion::DeviceIndices indices_{};
  /// Reduced joint j's slot in the full model's joint order.
  std::vector<int> reduced_to_full_;
  std::vector<pinocchio::FrameIndex> contact_frames_full_;
  std::vector<std::string> contact_names_;
  std::size_t nb_{0};  ///< body joints
  std::array<double, kLocomotionMaxBodyJoints> kp_{};
  std::array<double, kLocomotionMaxBodyJoints> kd_{};
  std::array<double, kLocomotionMaxBodyJoints> damping_kd_{};
  // The servo target (header, "The servo target"): the QP's intended joint
  // state, propagated a tick at a time and pulled toward the measurement.
  std::array<double, kLocomotionMaxBodyJoints> target_q_{};
  std::array<double, kLocomotionMaxBodyJoints> target_v_{};
  bool target_wbc_{false};           ///< pd_feedforward.target == wbc
  bool velocity_target_wbc_{false};  ///< pd_feedforward.velocity_target == wbc
  bool target_seeded_{false};
  double target_keep_{0.0};  ///< exp(−dt / τ), 0 for τ = 0 — once at LoadConfig
  double target_dt_{0.0};    ///< the control period [s]
  std::array<double, kLocomotionMaxBodyJoints> tau_max_{};  ///< +inf when the roster has none
  double cos_tilt_{1.0};          ///< cos(fault.pose_guard.base_tilt_rad), once at LoadConfig
  double cos_normal_angle_{1.0};  ///< cos(fault.pose_guard.relatch_normal_angle_rad), ditto
  std::uint32_t guard_settle_ticks_{1};  ///< refusals before kPoseGuard: round(0.5 s · rate)
  double total_mass_{0.0};
  double weight_{0.0};  ///< total_mass_ · |g| [N]
  uint32_t model_epoch_{1};
  std::unique_ptr<locomotion::MeasuredStateSource> source_;
  /// Unlatched kNotInitialized ticks before kSource (estimator.inekf.init.timeout_s).
  std::uint32_t init_timeout_ticks_{std::numeric_limits<std::uint32_t>::max()};

  // ── QP (built at Pass 1, ticked on the RT thread) ──────────────────────────
  rtc::tsid::RobotModelInfo info_;
  rtc::tsid::PinocchioCache cache_;
  rtc::tsid::LocomotionFormulationBuilder qp_;
  rtc::tsid::ControlState qp_state_;
  rtc::tsid::ControlReference ref_;
  rtc::tsid::ContactState contacts_;
  std::unique_ptr<pinocchio::Data> full_data_;
  Eigen::VectorXd q_full_;

  // ── RT tick state ──────────────────────────────────────────────────────────
  locomotion::MeasuredRobotState measured_{};
  const rtc::tsid::CommandOutput* last_solve_{nullptr};
  bool source_ok_{false};
  bool reference_latched_{false};
  bool fault_latched_tick_{false};
  std::atomic<FaultCause> fault_cause_{FaultCause::kNone};  ///< read by on_activate
  Mode mode_{Mode::kWaiting};
  uint32_t source_bad_ticks_{0};
  uint32_t source_epoch_seen_{0};   ///< the source's state epoch of the last tick
  bool source_epoch_known_{false};  ///< false until the first tick after an activation
  uint32_t init_wait_ticks_{0};     ///< kNotInitialized ticks since the last restart
  uint32_t fault_count_{0};
  uint64_t tick_count_{0};
  bool estop_active_{false};
  uint32_t serviced_generation_{0};
  bool activation_seen_{false};
  uint32_t serviced_reset_epoch_{0};
  uint32_t serviced_estop_state_{0};  ///< the estop_state_ word the last tick saw
  uint32_t guard_fail_ticks_{0};      ///< guard refusals since the last restart
  uint32_t pose_guard_mask_{0};       ///< the guard's last verdict of this episode
  std::array<double, kLocomotionMaxBodyJoints> tau_{};       ///< this tick's feedforward
  std::array<double, kLocomotionMaxBodyJoints> tau_prev_{};  ///< the last valid QP torque
  /// The hand joints' hold targets, by full-model joint index; bit h = hand h is held.
  std::array<double, locomotion::kMaxStateJoints> hand_hold_{};
  uint32_t hand_hold_mask_{0};
  // The hand hold's feedforward (header). Built at Pass 3 when gravity_gain > 0.
  ClosedChainGravity hand_gravity_;
  /// Per hand, roster order: max_torque [N·m], the feedforward's clamp.
  std::array<std::array<double, rtc::kMaxDeviceChannels>, locomotion::kMaxStateHands>
      hand_ff_bound_{};
  /// Bit h = hand h has had its gravity evaluated since the activation: it is
  /// held in pd_feedforward from then on.
  uint32_t hand_ff_mask_{0};
  bool hand_gravity_fresh_{false};  ///< evaluated on this tick
  uint32_t hand_gravity_age_{0};    ///< ticks since the last evaluation (saturates)
  uint32_t hand_gravity_held_{0};   ///< the projection's consecutive held ticks
  double hand_ff_max_abs_{0.0};     ///< this tick's largest hand feedforward [N·m]
  /// The contact and joint-box rows' assembly counts at the last log row: a
  /// count that did not move means the rows are an earlier tick's (FillLogs).
  std::uint64_t diag_anchor_assembly_{0};
  std::uint64_t diag_box_assembly_{0};
  /// Standby (header): whether the source asks to be observed (an estimating
  /// source), whether the last RT tick was an observed one (RT thread only),
  /// and the last observed tick's verdict for the manager's switch.
  bool wants_standby_{false};
  bool standby_observing_{false};
  std::atomic<bool> takeover_ready_{false};
  LocomotionDiagLogPod diag_{};
  LocomotionTruthLogPod truth_log_{};
  JointFeedforwardLogPod joint_log_{};

  // ── Cross-thread ───────────────────────────────────────────────────────────
  /// Bit 0 = E-STOP active; the rest counts the edges, so one load gives the
  /// tick both and a trigger-and-clear between two ticks is still seen (header).
  std::atomic<uint32_t> estop_state_{0};
  static_assert(std::atomic<uint32_t>::is_always_lock_free, "the E-STOP word must be lock-free");
  std::atomic<uint32_t> fault_reset_epoch_{0};
  std::atomic<bool> fault_latched_{false};

  // ── Topics, logs ───────────────────────────────────────────────────────────
  ControllerTopicHandles owned_topics_;
  rtc::SeqLock<LocomotionDiagLogPod> status_lock_;  ///< the tick's row, RT tick → publish thread
  rtc::ControllerLogSet log_set_{"locomotion_controller"};
  std::vector<rtc::LogHandle<DeviceStateLogPod>> state_log_handles_;
  rtc::LogHandle<JointFeedforwardLogPod> joint_log_handle_;
  rtc::LogHandle<LocomotionDiagLogPod> diag_log_handle_;
  rtc::LogHandle<LocomotionTruthLogPod> truth_log_handle_;
  rclcpp::CallbackGroup::SharedPtr log_drain_cb_group_;
  rclcpp::TimerBase::SharedPtr log_drain_timer_;
  std::uint64_t log_drops_reported_{0};

  // ── MPC (built at Pass 1 when mpc.enabled; the thread at the first activation) ──
  bool mpc_enabled_{false};
  bool layout_profile_drops_mpc_{false};
  bool mpc_spawn_refused_{false};
  rtc::MpcWorkerSlots mpc_worker_slots_{};
  int mpc_horizon_nodes_{0};
  double mpc_dt_{0.0};
  std::unique_ptr<rtc::mpc::RobotModelHandler> mpc_model_;
  /// Held until the thread takes it; `phase_` stays a borrowed pointer to it.
  std::unique_ptr<rtc::mpc::LocomotionPhaseManager> phase_owned_;
  rtc::mpc::LocomotionPhaseManager* phase_{nullptr};
  rtc::mpc::CommandFilter command_filter_;
  rtc::mpc::MPCSolutionManager mpc_manager_;
  /// The hand joints' hold targets under the MPC (q_default), by full-model joint index.
  std::array<double, locomotion::kMaxStateJoints> q_default_full_{};
  /// Reduced model, body order: the plan's sanity check and the servo target's clamp.
  std::array<double, kLocomotionMaxBodyJoints> joint_lo_{};
  std::array<double, kLocomotionMaxBodyJoints> joint_hi_{};
  std::uint32_t all_contacts_mask_{0};
  std::int64_t tick_dt_ns_{0};
  // ── The solve trigger (mpc.sync; header) ──
  bool mpc_lockstep_{false};
  std::int64_t mpc_grid_ticks_{0};             ///< N: the trigger period in ticks (either mode)
  double mpc_poll_period_s_{0.0};              ///< free_run: the MPC thread's poll period
  std::int64_t mpc_delivery_ticks_{0};         ///< L: the delivery delay in ticks
  std::int64_t mpc_wait_timeout_ns_{0};        ///< the tick's wait for a solve
  rtc::mpc::SolveTriggerChannel mpc_channel_;  ///< owned here; the thread holds a pointer
  std::uint64_t mpc_coalesced_base_{0};  ///< the channel's coalesced count at the thread's spawn

  // The lock-step wait's counts, read off the RT thread (the 1 Hz timer): the
  // RT tick writes them, zeroed at the thread's spawn (before any tick of it).
  // A timeout's values go out with its count in one SeqLock record, so the
  // reader never mixes two timeouts.
  struct MpcWaitTimeout {
    std::uint64_t count{0};         ///< waits past wait_timeout_s
    std::uint64_t wait_ns{0};       ///< the last one's wait
    std::uint64_t trigger_tick{0};  ///< the tick that requested its solve
    bool latched{false};            ///< false: a fault was latched already
  };

  std::atomic<std::uint64_t> mpc_held_waits_{0};  ///< waits longer than one tick period
  rtc::SeqLock<MpcWaitTimeout> mpc_wait_timeout_{};
  std::uint64_t mpc_wait_timeout_count_{0};  ///< the RT tick's own copy of the count
  // RT tick state of the trigger (the outstanding flag and the wait: the
  // lock-step's only).
  bool mpc_trigger_outstanding_{false};
  std::uint64_t mpc_trigger_iter_{0};
  bool mpc_grid_known_{false};
  std::uint64_t mpc_grid_origin_{0};  ///< the first latched tick of the stream
  double mpc_wait_us_{0.0};           ///< this tick's wait
  std::uint64_t mpc_wait_count_{0};
  // The command filter on the tick (lock-step; header): its period in ticks,
  // the raw sample's sequence the tick saw last and the tick-clock stamp it
  // first saw it at, the latest output for the trigger tick.
  std::int64_t cmd_step_ticks_{0};  ///< 0 = the wall timer steps the filter (free_run)
  std::uint64_t cmd_seen_sequence_{0};
  std::int64_t cmd_seen_tick_ns_{std::numeric_limits<std::int64_t>::min()};
  rtc::mpc::FilteredCommand cmd_latest_{};
  // mpc.activation_height: measured (header). The RT tick's flag, and the
  // height it hands the wall timer under free_run (NaN = nothing to apply).
  bool height_latch_pending_{false};
  std::atomic<double> pending_height_{std::numeric_limits<double>::quiet_NaN()};
  std::atomic<std::uint64_t> cmd_nonfinite_outputs_{0};  ///< RT tick writes, the 1 Hz log reads
  std::uint64_t cmd_nonfinite_reported_{0};              ///< the 1 Hz log's last count
  std::atomic<bool> in_compute_{false};  ///< the RT tick is inside Compute (deactivate waits on it)
  // RT tick state.
  rtc::mpc::WbcReference wbc_ref_{};
  ReferenceSource ref_source_{
      ReferenceSource::kIdle};  ///< idle / stand / walk; the latch reads as fault
  std::uint64_t mpc_t_ns_{0};   ///< this tick on the MPC's clock (iteration · dt)
  std::uint32_t mpc_state_epoch_{0};
  static constexpr double kStandStepSettleS = 0.5;    ///< [s] (StandStepInhibited)
  std::int32_t stand_settled_ticks_{0};               ///< TrackStandSettled
  static constexpr double kStandHeightStillM = 1e-4;  ///< [m] (TrackStandSettled)
  double stand_height_{0.0};                          ///< [m] the commanded height is measured from
  std::uint32_t contact_mask_{0};
  /// The plan's mask of the last tick (all = no plan): the estimator's prior
  /// under `source: residual` (header).
  std::uint32_t planned_mask_{0};
  /// The observed contact (header): null observer = off.
  std::unique_ptr<locomotion::ContactObserver> contact_observer_;
  locomotion::ContactGate contact_gate_;
  /// support_hold.stretch_plan: per gait, its support after a touch-down [ticks].
  std::array<int, rtc::mpc::kMaxGaits> gait_support_ticks_{};
  locomotion::ContactObservation contact_obs_{};  ///< this tick's
  std::uint64_t rejected_plan_id_{0};
  std::uint64_t followed_id_{0};         ///< the plan followed last (0 = none since idle)
  std::uint64_t followed_before_id_{0};  ///< the one followed before it
  std::atomic<std::uint64_t> plausibility_rejects_{0};  ///< written by the RT tick only
  std::atomic<std::uint64_t> plan_holds_{0};            ///< written by the RT tick only
  std::atomic<std::uint8_t> last_reject_check_{0};      ///< the check the last refusal failed
  double u_fb_norm_{0.0};
  LocomotionPlanSampleDiag sample_diag_{};  ///< this tick's sample, for the diag log
  // The velocity command: the subscription stores, the timer steps the filter.
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;  ///< type joy, instead
  locomotion::JoyCommandScale joy_scale_{};  ///< command.v_max / hdot_max, set at configure
  rtc::SeqLock<RawVelocityCommandSample> raw_command_;  ///< callback → timer
  rclcpp::CallbackGroup::SharedPtr command_cb_group_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rtc::SeqLock<LocomotionCommandOut> command_out_;  ///< timer → publish thread, tests
  /// timer → RT tick (the diagnostic log): one producer (PushCommand), one consumer (FillLogs).
  rtc::mpc::TripleBuffer<LocomotionCommandLogSample> command_log_;
  /// The wrench a simulator reports it applies to the robot (the truth log's
  /// truth_ext_* block): subscription callback → RT tick. A triple buffer, not
  /// a SeqLock — the tick must not wait on a writer of lower priority.
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr external_wrench_sub_;
  rtc::mpc::TripleBuffer<locomotion::ExternalWrenchSample> external_wrench_;
  std::uint64_t external_wrench_count_{0};  ///< the callback's own message count
  /// MPC thread → RT tick (the diagnostic log): the thread's last solve attempt
  /// (SetSolveRecordSink; reset to SolveRecord{} before each thread starts).
  rtc::mpc::TripleBuffer<rtc::mpc::SolveRecord> mpc_solve_record_;
  /// The body group's inference values per group (0 = no lane), from the device configs.
  int contact_force_stride_{0};
  /// The body group's sensor_layout.has_native_moment (the T tier's moment columns).
  bool contact_moment_lane_{false};
  /// The MPC thread's counters as the 1 Hz timer last read them (the publish
  /// thread reads this, never the thread).
  rtc::SeqLock<LocomotionMpcCounters> mpc_counters_;
  // The 1 Hz aux timer: the MPC tick-timing CSV and the counters.
  rtc::mpc::MpcTimingLogger mpc_timing_logger_;
  rclcpp::CallbackGroup::SharedPtr mpc_timing_cb_group_;
  rclcpp::TimerBase::SharedPtr mpc_timing_timer_;
  std::uint64_t mpc_timing_ticks_{0};
  std::uint64_t mpc_failed_reported_{0};
  std::uint64_t mpc_timeouts_reported_{0};
  /// Declared last: destroyed first, before everything it borrows (the
  /// destructor stops it before any member goes).
  std::unique_ptr<rtc::mpc::HandlerMPCThread> mpc_thread_;
};

}  // namespace integrated_bringup

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTROLLER_HPP_
