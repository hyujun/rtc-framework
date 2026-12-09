#ifndef RTC_MUJOCO_SIM_MUJOCO_SIMULATOR_HPP_
#define RTC_MUJOCO_SIM_MUJOCO_SIMULATOR_HPP_

// ── Includes: project, then MuJoCo, then C++ stdlib ───────────────────────────
#include "rtc_mujoco_sim/imu_noise_model.hpp"
#include "rtc_mujoco_sim/imu_rate_export.hpp"
#include "rtc_mujoco_sim/object_pool.hpp"
#include "rtc_mujoco_sim/projectile_ball.hpp"
#include <rtc_base/concurrency/spsc_queue.hpp>
#include <rtc_base/threading/seqlock.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace rtc {

// ── JointControlMode ─────────────────────────────────────────────────────────
// Per-group actuator dispatch mode (robot groups only).
//   kPosition       — affine PD servo, body_gravcomp ON  (MuJoCo cancels gravity).
//   kTorque         — force pass-through, body_gravcomp OFF (controller does gravity).
//   kPdFeedforward  — PD servo (same actuator params as kPosition) + per-dof
//                     feedforward torque via qfrc_applied; body_gravcomp OFF
//                     (feedforward must include gravity). See README.
enum class JointControlMode { kPosition, kTorque, kPdFeedforward };

// ── SolverConfig ─────────────────────────────────────────────────────────────
// MuJoCo constraint solver parameters loaded from YAML (solver_param.yaml).
// XML <option> 속성이 명시적으로 설정된 경우 XML 값이 우선됩니다.

struct SolverConfig {
  // Algorithm selection
  std::string solver{"Newton"};     // "PGS", "CG", "Newton"
  std::string cone{"pyramidal"};    // "pyramidal", "elliptic"
  std::string jacobian{"auto"};     // "dense", "sparse", "auto"
  std::string integrator{"Euler"};  // "Euler", "RK4", "implicit", "implicitfast"

  // Iteration parameters
  int iterations{100};
  double tolerance{1e-8};
  int ls_iterations{50};
  double ls_tolerance{0.01};
  int noslip_iterations{0};
  double noslip_tolerance{1e-6};
  int ccd_iterations{50};
  double ccd_tolerance{1e-6};
  int sdf_iterations{10};
  int sdf_initpoints{40};

  // Physics
  double impratio{1.0};

  // Flags
  bool warmstart{true};
  bool refsafe{true};
  bool island{false};
  bool eulerdamp{true};
  bool filterparent{true};
  // Defaults below mirror MuJoCo's own defaults so behavior is unchanged
  // unless the user opts in:
  //   multiccd  — OFF (single contact point per convex pair)
  //   autoreset — ON  (silently mj_resetData on NaN; turn OFF to debug blow-up)
  //   nativeccd — ON  (3.3+ native CCD; OFF reverts to legacy MPR fallback)
  bool multiccd{false};
  bool autoreset{true};
  bool nativeccd{true};

  // Contact override
  struct ContactOverride {
    bool enable{false};
    double o_margin{0.0};
    std::array<double, 2> o_solref{0.02, 1.0};
    std::array<double, 5> o_solimp{0.9, 0.95, 0.001, 0.5, 2.0};
    std::array<double, 5> o_friction{1.0, 1.0, 0.005, 0.0001, 0.0001};
  };

  ContactOverride contact_override;
};

// ── ObjectStateConfig ────────────────────────────────────────────────────────
// Pose publishing for the manipulable objects in the scene (object_state YAML
// block). Simulator-level rather than per-group: an object belongs to the
// SCENE, not to any joint group, and giving it a group would force an
// arbitrary owner onto a scene whose objects outlive every robot in it.
//
// WHICH BODIES COUNT. Every body carrying a freejoint, minus the ObjectPool
// slots that are currently parked and the projectile ball while it is parked
// (it counts once launched: it is then a free body under physics). That rule is the whole selection
// policy and it is deliberately not a name list: "can move freely under physics" is what makes
// something a manipulable object, and it stays true when the scene gains or loses objects without
// anyone editing YAML. Static props (a work table) and robot links have no freejoint and so never
// appear; parked pool candidates are compiled into the model but sit at the park position out of
// collision, so publishing them would put a stack of objects 50 m under the
// floor into the consumer's frame set.
//
// The park test is re-evaluated EVERY tick rather than resolved at Initialize:
// the viewer's 'o' key swaps which candidate is active and launch/reset moves
// the ball in and out, and a set frozen at startup would keep publishing the
// object that was parked away.
struct ObjectStateConfig {
  bool enabled{false};

  /// Topic for the tf2_msgs/TransformStamped array. Relative names resolve
  /// under the node's namespace.
  std::string topic{"object_transforms"};

  /// MJCF body whose frame the poses are expressed in. Empty = the MuJoCo
  /// world frame. This is not a formality: a scene may mount its robot base
  /// with a non-identity quat (a 180° yaw is common), and then world
  /// coordinates differ from the robot's ROS root frame by that rotation —
  /// the object lands mirrored through the base rather than obviously wrong.
  std::string reference_body;

  /// header.frame_id to publish. Empty = the reference body's MJCF name, or
  /// "world" when reference_body is empty. Overriding matters when the MJCF
  /// body name and the URDF link name for the same frame differ.
  std::string frame_id;

  /// Publish on every Nth simulator step only (step % N == 0), N >= 1. The
  /// physics still runs every step; only the refresh is decimated, which is
  /// how a sensor slower than the control rate looks to its consumer. The
  /// rate is therefore control_rate / N — a rate that does not divide the
  /// control rate (60 Hz against 500 Hz) is not expressible (issue #566).
  int publish_divisor{1};
};

// ── ObjectStateInfo / ObjectStateSample ──────────────────────────────────────
// One discovered free body, and its per-tick pose in the reference frame.

struct ObjectStateInfo {
  std::string name;  // MJCF body name, verbatim — becomes child_frame_id
  int body_id{-1};
};

// Heap-free POD, one per info entry.
struct ObjectStateSample {
  /// False = the body is parked this tick (pool candidate or projectile ball);
  /// consumers skip it.
  /// The entry stays in the array (parallel to the infos) rather than being
  /// compacted, so an index means the same object on every tick.
  bool active{false};
  std::array<double, 3> position{0.0, 0.0, 0.0};   // metres, reference frame
  std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};  // MuJoCo/Hamilton (w, x, y, z)
};

using ObjectStateCallback = std::function<void(const std::vector<ObjectStateInfo>& infos,
                                               const std::vector<ObjectStateSample>& samples)>;

// ── Clock phase lane ────────────────────────────────────────────────────────
// One entry per completed sim step, pairing the simulator's own clock with the
// steady clock the rest of the machine runs on.
//
// WHY A LANE AND NOT A TOPIC. /sim/status carries sim_time already, but on a
// 1 Hz WALL timer — five hundred times too slow to see the sim-vs-wall phase
// error, and sampled on the wrong clock to boot. Nothing else in this package
// writes per-step state: there is no file writer anywhere in it. So the
// measurement substrate for that phase error did not exist.
//
// WHY NOT JUST STAMP THE BALL TRUTH WITH SIM TIME. Putting mjData::time into
// header.stamp would change the stamp's EPOCH, and ball_perception's
// recorder_node and evaluator_node pair /sim/ball/ground_truth with the camera
// topic BY TIMESTAMP (tolerance: the profile's
// evaluation.time_alignment_tolerance_s), so moving one topic's clock axis and
// not the other silently breaks both; moving the stack onto a sim epoch needs
// rtc to publish /clock and everything to run use_sim_time — a separate
// decision. What the ball publisher does instead keeps the wall
// epoch and only removes the stepper's wake jitter: both ball topics are
// stamped with the sim-time axis laid onto the wall from the launch instant
// (ProjectileBallSample::stamp_steady_ns), so
// consumers still see ROS system time, paired as before. This lane remains the
// sim↔steady correspondence table that the phase error is measured from.
struct SimClockSample {
  std::uint64_t step{0};
  double sim_time_sec{0.0};
  std::int64_t steady_ns{0};  ///< steady_clock, same epoch the RT path uses
  /// Launches issued so far, counting both the sampled and the stated path.
  /// Rows sharing a value belong to the same trial.
  std::uint64_t launch_seq{0};
  /// Whether the ball was in flight. Together with launch_seq this cuts the
  /// FLIGHT window out of the run, which is the only window the phase error δ means
  /// anything over: delta is measured from the launch instant and accumulates,
  /// so letting a trial run to the next launch would report the idle time
  /// between throws as clock error.
  bool ball_active{false};
};

// ── Ball contact truth ──────────────────────────────────────────────────────
// One row per contact EPISODE — a contiguous run of substeps in which the ball
// touches anything. The catching work needs "when did it hit, how hard, and
// what did it hit"; a per-substep dump answers that too, but buries it.
//
// The existing contact lane cannot be reused. It is sensor-based
// (mjSENS_CONTACT) and scoped to the robot groups, so it never sees the ball:
// DiscoverContactWrenches matches targets inside a group, and the ball belongs
// to none.
//
// IMPULSE IS INTEGRATED INSIDE THE SUBSTEP LOOP. mjData::contact is rebuilt by
// every mj_step, so a read placed after the loop sees only the last substep and
// silently under-reports the impulse by a factor of n_substeps — and a bounce
// often IS a few substeps long.
struct BallContactEvent {
  std::uint64_t step{0};  ///< sim step the episode ended on
  double begin_sim_time_sec{0.0};
  double end_sim_time_sec{0.0};
  int substeps{0};  ///< substeps the ball was in contact
  /// Impulse delivered TO THE BALL, world frame [N.s]. Integral of the contact
  /// force over the episode.
  std::array<double, 3> impulse_world{0.0, 0.0, 0.0};
  double peak_force_n{0.0};  ///< largest |sum of simultaneous contact forces|
  std::array<double, 3> position_at_begin{0.0, 0.0, 0.0};
  std::array<double, 3> velocity_at_begin{0.0, 0.0, 0.0};
  int first_body_id{-1};   ///< body the ball touched first (name resolved off-thread)
  int distinct_bodies{0};  ///< how many different bodies the episode involved
};

struct ProjectileBallSample {
  bool active{false};
  std::array<double, 3> position{0.0, 0.0, 0.0};
  std::array<double, 4> orientation{1.0, 0.0, 0.0, 0.0};
  std::array<double, 3> linear_velocity{0.0, 0.0, 0.0};   ///< world frame
  std::array<double, 3> angular_velocity{0.0, 0.0, 0.0};  ///< world frame (qvel is body frame)
  double sim_time_sec{0.0};
  /// Steady instant to stamp this sample with (ProjectileBallStampSteadyNs):
  /// the sim-time axis laid onto the wall from the launch instant (its offset
  /// from the wall is the flight's phase error, either sign). The publisher
  /// derives header.stamp from it instead of
  /// the wall clock at publish time: the sample is taken when the physics
  /// reaches sim_time_sec, not when the stepper happened to wake, and a
  /// consumer that trusts the stamp as capture time (ball_perception's
  /// `stamp_is_capture_time`) sees the sim-time spacing rather than the
  /// stepper's burst-and-sleep rhythm. Zero while the ball is parked (nothing
  /// is published then); the actual instant when the loop is unthrottled.
  std::int64_t stamp_steady_ns{0};
};

using ProjectileBallCallback = std::function<void(const ProjectileBallSample& sample)>;

// ── ContactWrenchVizSample ───────────────────────────────────────────────────
// One fingertip force arrow, in WORLD coordinates, handed from the sim thread
// to the viewer thread under viz_mutex_ alongside viz_qpos_.
//
// WHY THE VIEWER CANNOT COMPUTE THIS ITSELF. The viewer renders its own mjData
// (vis_data) into which only qpos is copied; qvel and ctrl stay zero. Its
// mj_forward therefore produces a DIFFERENT constraint solution from the
// physics thread's, so mjVIS_CONTACTFORCE there draws forces that are neither
// the simulator's nor the sensor's netforce reduction. Snapshotting the
// physics thread's own numbers is the only way for the picture and the
// published topic to be the same quantity.
//
// WORLD, not the published frame: the arrow has to be placed in the scene, and
// re-deriving the world vector in the viewer would mean re-applying a rotation
// that the sim already has on hand. The SIGN is the published one (see
// ContactWrenchSample), so the arrow points the way the topic says.
struct ContactWrenchVizSample {
  /// False = no contact on this sensor in the snapshot; the arrow is skipped.
  /// The entry stays in the array so an index means the same fingertip on
  /// every frame.
  bool active{false};
  std::array<double, 3> origin{0.0, 0.0, 0.0};  // ft_site origin, world [m]
  std::array<double, 3> force{0.0, 0.0, 0.0};   // world [N], published sign
  /// Metres of arrow per newton, from the owning group's
  /// ContactWrenchConfig::visualize_scale. Carried per entry rather than
  /// resolved globally so two groups with different scales cannot silently
  /// pick one of them.
  float scale{0.0F};
};

// ── JointGroupConfig ─────────────────────────────────────────────────────────
// Per-group configuration loaded from YAML (robot_response / fake_response).

struct JointGroupConfig {
  std::string name;                      // 임의 그룹 식별자 (YAML 에서 자유 지정)
  std::vector<std::string> joint_names;  // 하위호환: command/state 미지정 시 사용
  std::vector<std::string> command_joint_names;  // command용 joint names (빈 경우 joint_names 사용)
  std::vector<std::string> state_joint_names;  // state용 joint names (빈 경우 XML 전체)
  std::string command_topic;
  std::string state_topic;
  bool is_robot{true};           // true=robot_response, false=fake_response
  double filter_alpha{0.1};      // fake_response용 LPF 계수
  std::vector<double> servo_kp;  // 비어있으면 글로벌 값 상속
  std::vector<double> servo_kd;

  // ── Initial joint positions (robot groups only) ───────────────────────────
  // Startup and reset pose for this group's command joints, in
  // command_joint_names order, radians. Empty = fall back to the MJCF's first
  // keyframe, and to zeros when the scene has none.
  //
  // The keyframe was the only source until this key existed, which left a
  // scene without one starting at qpos0 — for an arm that is the fully
  // extended pose, not a usable home. A keyframe is also unavailable to a
  // bringup that must not edit the MJCF it loads, which is why this lives in
  // YAML rather than being solved by "add a keyframe".
  //
  // Size must equal the group's command joint count; a mismatch is an
  // Initialize failure rather than a partial apply, because a silently
  // truncated home pose is a robot that starts somewhere nobody chose.
  std::vector<double> initial_qpos;

  // ── Publish decimation (robot groups only) ──────────────────────────────
  // Publish this group's joint state, sensors and contact wrenches on every
  // Nth simulator step only (step % N == 0, so step 0 always publishes);
  // N >= 1. Physics and command intake still run every step — this models a
  // device whose state refreshes slower than the control rate (a hand at
  // 100 Hz under a 500 Hz arm: N = 5). The rate is control_rate / N. A group
  // with N > 1 must be left out of the controller manager's
  // `sim_sync_tick_devices`, or every tick waits for it (issue #566). A
  // fake_response group must keep 1 (Initialize rejects anything else).
  int state_publish_divisor{1};

  // Whether the lock-step waits for this group's command before stepping
  // (robot groups only; default true). Every robot group is waited on so a
  // hand's command is not applied a step late (issue #566); a group the
  // controller does not command — a scene modelling a device the controller
  // manager does not own, or a controller that drives only some groups —
  // must opt out, or every step waits the whole sync_timeout_ms for it. An
  // opted-out group still takes a command whenever one arrives.
  bool wait_for_command{true};

  // ── Sensor publishing (optional) ──────────────────────────────
  std::string sensor_topic;               // 빈 문자열이면 센서 publish 안 함
  std::vector<std::string> sensor_names;  // XML sensor names (빈 경우 = 그룹에 센서 없음)

  // ── IMU export noise (robot groups only, optional) ───────────────────────
  // White noise + bias + bias walk on every mjSENS_GYRO and
  // mjSENS_ACCELEROMETER this group exports (ImuNoiseModel). Only the exported
  // copy (sensor_buffer → sensor topic) is changed: mjData::sensordata, the
  // other sensors in the export and the contact wrench lane are untouched.
  // Advanced once per simulator step whether or not the step publishes
  // (state_publish_divisor), so the realisation does not depend on the
  // publish rate. Reset (the R key) re-seeds it: the same realisation again.
  // Each group seeds its own stream from its own `seed`: two groups given the
  // same seed and the same IMU layout draw identical noise.
  ImuNoiseConfig imu_noise;

  // ── IMU rate export (robot groups only) ─────────────────────────────────
  // What the group's gyros and accelerometers export for one step
  // (imu_rate_export.hpp). kSample = mjData::sensordata, the value of one
  // instant; kTickMean = the mean of the IMU site's motion between snapshots
  // taken right after consecutive steps' last mj_step. A snapshot is the
  // instant mjData::sensordata describes (the start of the last substep, one
  // substep before the published joint state), so the mean ends where the
  // export's other sensors are. The export stays sensordata without a pair:
  // the first two after Initialize or a reset, under RK4 (its stages leave
  // the kinematics off the step's start), and across a world-gravity change.
  // The mean covers one physics step whatever state_publish_divisor is.
  // The MJCF cutoff is applied, then imu_noise.
  ImuRateExport imu_rate_export{ImuRateExport::kSample};

  // ── Contact wrench publishing (optional, mjSENS_CONTACT auto-discovery) ──
  // Scans this group's sensor_infos for mjSENS_CONTACT entries (dim==17,
  // data="found force torque dist pos normal tangent" reduce="netforce"), then
  // resolves each to a (target, ft_site, body, frame_id) tuple. World-frame
  // wrench is transformed into the ft_site's body frame at every sim tick.
  // The simulator does not filter contacts: the wrench is whatever the
  // sensor's geom1/body1 and geom2/body2 filter admits. A sensor with geom1
  // alone sums every contact of that geom, self-contact included, so one
  // meant to read the ground reaction alone carries the filter in the MJCF
  // (e.g. body2="world").
  // Per-target topics: <topic_prefix>/<target>/contact_wrench (WrenchStamped).
  struct ContactWrenchConfig {
    bool enabled{false};
    std::string topic_prefix;  // 빈 문자열 = 비활성 (enabled=false 와 동등)
    // Suffix list ordered longest-first so "_tip_contact" matches before "_contact".
    std::vector<std::string> sensor_name_suffixes{"_tip_contact", "_contact"};
    std::vector<std::string> reference_site_suffixes{"_tip_ft_site", "_ft_site"};
    bool publish_state{false};  // <target>/contact_state (std_msgs/Bool)
    // <target>/contact_point (geometry_msgs/PointStamped, WORLD frame) and
    // <target>/contact_depth (std_msgs/Float64, MuJoCo's signed contact
    // distance — negative is penetration). Off by default because they are a
    // diagnostic: the wrench lane says how hard a fingertip presses, these say
    // WHERE, which on a closed-chain hand cannot be recovered from joint states
    // (the passive linkage joints make an FK reconstruction a phantom).
    bool publish_debug{false};
    bool allow_partial_discovery{false};  // false=fail if any sensor unresolved

    // ── Which frame the published wrench is expressed in ────────────────────
    // "body" (default) — the ft_site's OWNING BODY frame; frame_id is that
    //                    body's MJCF name.
    // "site"           — the ft_site's OWN frame; frame_id is the site's name.
    //
    // The two differ exactly when the site carries a non-identity quat relative
    // to its body, and then they differ by that rotation — silently, because a
    // rotated wrench is still a perfectly plausible wrench. The distinction is
    // load-bearing whenever the URDF frame a consumer applies R_link(q) for is
    // NOT the MJCF body the site hangs under: a hand whose URDF fingertip
    // frames are brackets rotated off the tip links reads every fingertip force
    // off by that rotation if the body frame is used.
    //
    // "body" stays the default so existing scenes are bit-for-bit unchanged
    // (their ft_sites carry no quat, which makes the two frames identical
    // numerically — but not in frame_id, which is why this is opt-in rather
    // than a blanket switch).
    std::string reference_frame{"body"};

    // ── Viewer force arrows ────────────────────────────────────────────────
    // Draw each fingertip's published force as an arrow from its ft_site, so
    // the lane is visible without a second terminal. ON by default: if the
    // sensor is configured, seeing what it reports is the expected behaviour,
    // and a lane that is silently publishing zeros looks identical to one that
    // is not publishing at all until you can see it. Costs nothing when
    // enable_viewer is false (the snapshot is only taken for the viewer) and
    // nothing in a headless build (no GLFW → no render path at all).
    //
    // Shift+F toggles it at runtime; plain F stays MuJoCo's own
    // mjVIS_CONTACTFORCE, which draws every contact from the viewer's mjData
    // and is a different quantity — see ContactWrenchVizSample.
    bool visualize{true};

    // Arrow length per newton [m/N]. 0.005 puts a 20 N fingertip force at
    // 10 cm, which is roughly the hand's own scale — big enough to read
    // against the mesh, small enough that a two-hand grasp does not fill the
    // viewport. Length is clamped and a deadband applied in the renderer; both
    // bounds live there as named constants.
    double visualize_scale{0.005};
  };

  ContactWrenchConfig contact_wrench;
};

// ── JointGroup ───────────────────────────────────────────────────────────────
// Runtime state for a single joint group (robot or fake).

struct JointGroup {
  std::string name;

  // ── Command joints (actuator 매칭용) ──────────────────────────────
  std::vector<std::string> command_joint_names;
  int num_command_joints{0};

  // ── State joints (state publish용) ────────────────────────────────
  std::vector<std::string> state_joint_names;
  int num_state_joints{0};

  bool is_robot{true};           // robot_response 여부
  int state_publish_divisor{1};  // JointGroupConfig::state_publish_divisor
  bool wait_for_command{true};   // JointGroupConfig::wait_for_command
  bool is_primary{false};  // 첫 robot group — 기동 로그 라벨뿐. step 은 모든 robot group 의 명령을
                           // 기다린다 (#566)

  // ── MuJoCo 인덱스: command용 (is_robot==true, 이름 기반 비연속 가능)
  std::vector<int> qpos_indices;
  std::vector<int> qvel_indices;
  std::vector<int> actuator_indices;

  // ── MuJoCo 인덱스: per-group gravity compensation 대상 body
  // (joint 의 child body, position-servo 모드에서 body_gravcomp=1.0 으로 설정)
  std::vector<int> body_indices;

  // ── MuJoCo 인덱스: state용 ────────────────────────────────────────
  std::vector<int> state_qpos_indices;
  std::vector<int> state_qvel_indices;

  // ── Command 버퍼 (모두 cmd_mutex 보호) ───────────────────────────
  std::vector<double> pending_cmd;
  // Startup + reset pose. Filled at Initialize from, in precedence order:
  // JointGroupConfig::initial_qpos (YAML), the MJCF's first keyframe, zeros.
  std::vector<double> initial_qpos;
  // True when the YAML supplied initial_qpos, which is what stops the keyframe
  // block from overwriting it. A plain "is it all zeros?" test cannot stand in:
  // an all-zero home is a legitimate YAML value (every hand group here uses
  // one), and it is exactly the case where the keyframe would silently win.
  bool has_yaml_initial_qpos{false};
  // pd_feedforward staging — single cmd_mutex region so the SimLoop sees a
  // consistent (mode, cmd, feedforward, gains) tuple per cmd_pending publish.
  std::vector<double> pending_feedforward;  // tau_ff (Nm), sized num_command_joints
  std::vector<double> staged_kp;            // runtime PD gain, empty = keep current
  std::vector<double> staged_kd;
  bool staged_has_gains{false};
  // The servo's velocity target [rad/s], sized num_command_joints; zeros unless
  // the command carried one (not sticky).
  std::vector<double> pending_velocities;
  JointControlMode staged_mode{JointControlMode::kPosition};

  // ── State 버퍼 (state_joint_names 기준) ───────────────────────────
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> efforts;
  std::atomic<bool> cmd_pending{false};
  mutable std::mutex cmd_mutex;
  mutable std::mutex state_mutex;

  // ── Per-group control mode ──────────────────────────────────────
  std::atomic<JointControlMode> control_mode{JointControlMode::kPosition};
  // Initial value true so the first PreparePhysicsStep applies the configured
  // mode (position-servo by default) to every actuator — necessary on
  // bare-actuator MJCFs where MuJoCo's parser leaves gainprm/biasprm at the
  // pass-through default (force = ctrl).
  std::atomic<bool> control_mode_pending{true};

  // ── Per-group servo gains (SimLoop-only after Initialize) ───────
  // gainprm_yaml[i]=kp, biasprm2_yaml[i]=-kd. Written at Initialize and by the
  // SimLoop thread (ApplyCommand) on runtime gain updates — never by the ROS
  // callback thread (avoids a data race with PreparePhysicsStep reads).
  std::vector<double> gainprm_yaml;
  std::vector<double> biasprm2_yaml;
  // The applied command's velocity target (ApplyCommand) and the mode the
  // actuators were last switched to (PreparePhysicsStep). SimLoop-only.
  std::vector<double> servo_velocities;
  JointControlMode applied_mode{JointControlMode::kPosition};
  // Once a runtime SetGains/StageCommand override lands, the PD dispatch uses
  // gainprm_yaml regardless of cfg_.use_yaml_servo_gains. SimLoop-only.
  bool gains_overridden{false};

  // One-shot latch for the "position mode on torque-motor actuators" warning
  // (PreparePhysicsStep). SimLoop-only.
  bool motor_passthrough_warned{false};
  // One-shot latch for the "servo gains on a geared / ctrl-limited torque
  // motor" warning (PreparePhysicsStep). SimLoop-only.
  bool motor_servo_mismatch_warned{false};

  // ── State callback ──────────────────────────────────────────────
  using StateCallback = std::function<void(const std::vector<double>& positions,
                                           const std::vector<double>& velocities,
                                           const std::vector<double>& efforts)>;
  StateCallback state_cb{nullptr};

  // ── Fake response (is_robot==false일 때) ────────────────────────
  double filter_alpha{0.1};
  std::vector<double> fake_state;
  std::vector<double> fake_target;
  mutable std::mutex fake_mutex;

  // ── Sensor info (populated during Initialize from XML) ─────────
  struct SensorInfo {
    std::string name;
    int type{0};  // mjtSensor enum
    int adr{0};   // index into data_->sensordata
    int dim{0};   // number of scalar outputs
  };

  std::vector<SensorInfo> sensor_infos;
  std::vector<double> sensor_buffer;  // flat readback buffer [sum(dims)]

  // ── IMU export noise (SimLoop-only after Initialize) ───────────────────
  // One channel per gyro / accelerometer in sensor_infos; channel c covers
  // sensor_buffer[imu_noise_offsets[c] .. +3]. Empty / disabled = the export
  // is sensordata bit for bit.
  bool imu_noise_enabled{false};
  ImuNoiseModel imu_noise;
  std::vector<std::size_t> imu_noise_offsets;

  // ── IMU rate export (SimLoop-only after Initialize) ────────────────────
  // One channel per 3-axis gyro / accelerometer in sensor_infos when
  // imu_rate_export is kTickMean (empty otherwise). imu_rate_prev / _cur hold
  // each channel's site snapshot of the two latest steps (swapped, never
  // reallocated, on the sim step); imu_rate_snapshots counts the usable
  // snapshots in a row (0, 1, 2+); imu_rate_gravity is the world gravity at
  // the last one; imu_rate_fresh says one was taken since the last
  // ReadSensors, so no pair is exported twice.
  struct ImuRateChannel {
    std::size_t offset{0};  // into sensor_buffer
    bool gyro{false};       // else accelerometer
    int site{-1};           // mjModel site id
    double cutoff{0.0};     // MJCF cutoff (0 = none)
  };

  std::vector<ImuRateChannel> imu_rate_channels;
  std::vector<ImuSiteSnapshot> imu_rate_prev;
  std::vector<ImuSiteSnapshot> imu_rate_cur;
  int imu_rate_snapshots{0};
  std::array<double, 3> imu_rate_gravity{};
  bool imu_rate_fresh{false};

  using SensorCallback =
      std::function<void(const std::vector<SensorInfo>& infos, const std::vector<double>& values)>;
  SensorCallback sensor_cb{nullptr};

  // ── Contact wrench info (populated by DiscoverContactWrenches) ──────────
  // Each entry pairs a mjSENS_CONTACT sensor (dim==17, reduce=netforce) with a
  // reference site and body. The body frame is used as ROS frame_id and as the
  // target of the world→link wrench transform.
  struct ContactWrenchInfo {
    std::string target_name;  // e.g. "index_tip" (sensor name minus suffix)
    // Name of the frame the sample is expressed in, per ContactWrenchConfig::
    // reference_frame: the owning body's name ("body") or the site's own name
    // ("site"). Published verbatim as WrenchStamped.header.frame_id.
    std::string frame_id;
    int sensor_id{-1};   // mjModel sensor id
    int sensor_adr{0};   // mjModel.sensor_adr[sensor_id]
    int ft_site_id{-1};  // mjModel site id (torque reference origin)
    int body_id{-1};     // mjModel.site_bodyid[ft_site_id]
    // False = rotate with mjData::xmat[body_id]; true = with
    // site_xmat[ft_site_id]. Resolved once at discovery so the per-tick read
    // stays a branch on a bool rather than a string compare.
    bool use_site_frame{false};
  };

  // Transformed wrench sample, expressed in the frame ContactWrenchInfo::
  // frame_id names. Heap-free POD.
  //
  // SIGN: link-on-environment ("what the fingertip does to what it touches"),
  // matching rtc_msgs/FingertipSensor.f and the +1 default of
  // rtc::grasp::PullContactConfig::force_sign. See ReadContactWrenches for why
  // this is a pass-through of MuJoCo's netforce sensor rather than the ROS
  // environment-on-link reading, and why no sign knob belongs on this side.
  struct ContactWrenchSample {
    bool found{false};
    std::array<double, 3> force{0.0, 0.0, 0.0};        // fingertip-on-object
    std::array<double, 3> torque{0.0, 0.0, 0.0};       // about ft_site origin, same sign
    std::array<double, 3> point_world{0.0, 0.0, 0.0};  // contact point in world (debug)
    double dist{0.0};
  };

  std::vector<ContactWrenchInfo> contact_wrench_infos;
  std::vector<ContactWrenchSample> contact_wrench_buffer;  // size == infos.size()

  using ContactWrenchCallback =
      std::function<void(const std::vector<ContactWrenchInfo>& infos,
                         const std::vector<ContactWrenchSample>& samples)>;
  ContactWrenchCallback contact_wrench_cb{nullptr};

  // ── ROS2 토픽 ──────────────────────────────────────────────────
  std::string command_topic;
  std::string state_topic;
  std::string sensor_topic;

  // Non-copyable, non-movable (due to mutex members)
  JointGroup() = default;
  JointGroup(const JointGroup&) = delete;
  JointGroup& operator=(const JointGroup&) = delete;
  JointGroup(JointGroup&&) = delete;
  JointGroup& operator=(JointGroup&&) = delete;
};

// ── MuJoCoSimulator ────────────────────────────────────────────────────────────
//
// Thread-safe wrapper around a MuJoCo physics model with multi-group support.
//
// Simulation loop:
//   Publishes state, waits for one command, steps once, throttles by max_rtf.
//   Step latency ≈ controller Compute() time + DDS round-trip.
//
// Joint groups (robot_response / fake_response):
//   Each group has independent command/state buffers, control mode, and topics.
//   robot groups use MuJoCo physics; fake groups use LPF echo-back.
//
// Threading model:
//   SimLoop thread  — physics; sole writer of model_/data_
//   ViewerLoop thread — renders at ~60 Hz via GLFW (optional)
//   Caller thread   — SetCommand(), GetPositions(), SetExternalForce(), etc.
//
class MuJoCoSimulator {
 public:
  using StateCallback = JointGroup::StateCallback;

  struct Config {
    std::string model_path;
    std::string window_title;  // viewer window title (empty = "MuJoCo Simulator")
    bool enable_viewer{true};
    double sync_timeout_ms{50.0};  // command wait timeout
    /// The command wait once every awaited group's command has arrived in a
    /// step (armed) — the controller is known to be there, so a step may wait
    /// longer for a tick that is itself waiting (an MPC solve in lock-step).
    /// 0 = sync_timeout_ms. Any expiry disarms it (back to sync_timeout_ms
    /// until the next complete step) — a controller that went away, or a
    /// group nobody commands, does not slow the simulator to a crawl; a
    /// reset disarms it too. A request that lands during the wait (pause,
    /// reset, a ball, a new max_rtf) is served after it, so with a long value
    /// the control plane answers up to that much later.
    double sync_timeout_armed_ms{0.0};
    double max_rtf{0.0};  // 0.0 = unlimited
    double physics_timestep{0.0};
    int n_substeps{1};                 // substeps per control cycle (1 = legacy)
    double viewer_refresh_rate{60.0};  // viewer target refresh rate (Hz)
    /// false: the viewer ignores every input that changes the world (pause,
    /// step, speed, reset, spawn, physics / solver keys and the Ctrl+drag
    /// perturbation) so an evaluation run with the viewer open cannot be
    /// perturbed by a stray key press. Camera / display / overlay keys still
    /// work. Read once when the viewer thread starts.
    bool viewer_input_enabled{true};

    /// The free camera the viewer opens on and ESC returns to. A scene whose
    /// robot does not stand at the world origin frames it here: the viewer
    /// reads no `<statistic>` / `<visual><global>` of the MJCF. The defaults
    /// are the view the viewer has always opened on.
    struct ViewerCamera {
      std::array<double, 3> lookat{0.0, 0.0, 0.0};  ///< [m], world
      double distance{2.5};                         ///< [m] from `lookat`
      double azimuth_deg{90.0};
      double elevation_deg{-20.0};  ///< negative looks down
    };

    ViewerCamera viewer_camera{};

    // 글로벌 servo gain (그룹별 미지정 시 상속).
    // true 면 position / pd_feedforward 모드에서 actuator 를 affine PD 서보로
    // 만든다 (gainprm · biasprm 과 함께 biastype 도 affine — XML 이 `<motor>` 여도
    // 서보가 된다). false 면 XML 이 컴파일한 actuator 를 그대로 쓴다: XML 이
    // `<motor>` 이면 그 모드의 명령은 토크로 들어간다 (기동 때 경고 1 회).
    bool use_yaml_servo_gains{false};
    std::vector<double> servo_kp{500.0, 500.0, 500.0, 150.0, 150.0, 150.0};
    std::vector<double> servo_kd{400.0, 400.0, 400.0, 100.0, 100.0, 100.0};

    // Solver 설정 (solver_param.yaml, XML 우선)
    SolverConfig solver_config;

    // Randomised object spawning (object_pool.yaml block). Disabled by
    // default, in which case nothing about the compiled model changes.
    ObjectPoolConfig object_pool;

    // Object pose publishing (object_state YAML block). Disabled by default.
    ObjectStateConfig object_state;

    ProjectileBallConfig projectile_ball;

    /// MJCF keyframe the scene starts from and the reset (viewer `R`,
    /// RequestReset) returns to — the keyframe's whole state (qpos with free
    /// joints, qvel, act, ctrl, mocap; its `time` is not taken, the sim clock
    /// restarts at 0). Empty (the default) keeps the historical path: mj_resetData to qpos0,
    /// then each robot group's initial_qpos on its command joints — which
    /// puts a free-floating base back at the XML body pose, never at a
    /// keyframe (W0-F02, #976). A name the model does not define fails
    /// Initialize. `initial_qpos` still overrides the command joints on top
    /// of the keyframe, in the same precedence as before.
    std::string reset_keyframe;

    /// MuJoCo steps (each one substep, physics_timestep / n_substeps) run
    /// after every start and reset, before the first state is published —
    /// that publish waits for them — with each robot group's actuators held at its
    /// initial_qpos (#991). A closed-loop scene (MJCF equality/connect) whose
    /// initial_qpos is not the qpos0 assembly starts with the loop open: the
    /// start and reset place the command joints only, and the passive joints
    /// stay at qpos0 / the keyframe. The equality then snaps the loop shut in
    /// the first few steps, and that velocity spike lands in the first
    /// published samples. Settling closes the loop first. Then every qvel is
    /// zeroed and the sim clock goes back to 0 — the settle is not part of
    /// the episode (no clock-lane rows, no step count, no sim time). Only qvel
    /// and time are reset: the solver warm start and actuator activations
    /// keep their settle-end values (deterministically). Commands that arrive
    /// during the settle are dropped, like the ones a reset drops.
    /// 0 (the default) is the historical start, bit for bit. Runs only while
    /// every robot group is in position mode (a torque-mode ctrl is not a
    /// hold); otherwise it is skipped, or cut short, with a warning. A negative value
    /// fails Initialize.
    int settle_steps{0};

    // Per-step clock phase lane. Off by default: it costs a ring
    // write per step and a file on disk, and nothing outside a measurement run
    // wants either.
    bool clock_lane_enabled{false};

    // Ball contact truth lane. Same deal — measurement runs only.
    bool ball_contact_lane_enabled{false};

    // 멀티 그룹 설정 (robot_response + fake_response)
    std::vector<JointGroupConfig> groups;
  };

  explicit MuJoCoSimulator(Config cfg) noexcept;
  ~MuJoCoSimulator();

  MuJoCoSimulator(const MuJoCoSimulator&) = delete;
  MuJoCoSimulator& operator=(const MuJoCoSimulator&) = delete;
  MuJoCoSimulator(MuJoCoSimulator&&) = delete;
  MuJoCoSimulator& operator=(MuJoCoSimulator&&) = delete;

  // ── Pure parse helpers (testable without MuJoCo init) ────────────────────
  // String → MuJoCo enum conversion. Unknown input returns the documented
  // default (mjSOL_NEWTON / mjCONE_PYRAMIDAL / mjJAC_AUTO / mjINT_EULER).
  [[nodiscard]] static int SolverNameToEnum(std::string_view name) noexcept;
  [[nodiscard]] static int ConeNameToEnum(std::string_view name) noexcept;
  [[nodiscard]] static int JacobianNameToEnum(std::string_view name) noexcept;
  [[nodiscard]] static int IntegratorNameToEnum(std::string_view name) noexcept;

  // In-place LPF step: state[i] += alpha * (target[i] - state[i]).
  // Processes min(state.size(), target.size()) elements; no-op if either empty.
  // NaN target values are skipped (state unchanged for that index).
  static void ApplyFakeLpfStep(std::vector<double>& state, const std::vector<double>& target,
                               double alpha) noexcept;

  // Load MJCF model and resolve joint indices.  Must be called before Start().
  [[nodiscard]] bool Initialize() noexcept;

  // Start simulation and viewer threads. If the sim thread cannot be created,
  // logs to stderr and leaves IsRunning() false — the caller checks it. If only
  // the viewer thread cannot be created, the simulation runs headless.
  void Start() noexcept;

  // Signal stop and join all threads.
  void Stop() noexcept;

  // ── Group-indexed API ─────────────────────────────────────────────────────

  // Write a command into the pending buffer for a specific group.
  void SetCommand(std::size_t group_idx, const std::vector<double>& cmd) noexcept;

  // Register the state callback for a specific group.
  void SetStateCallback(std::size_t group_idx, StateCallback cb) noexcept;

  // Register the sensor callback for a specific group.
  void SetSensorCallback(std::size_t group_idx, JointGroup::SensorCallback cb) noexcept;

  // Sensor accessors.
  [[nodiscard]] const std::vector<JointGroup::SensorInfo>& GetSensorInfos(
      std::size_t group_idx) const noexcept;
  [[nodiscard]] bool HasSensors(std::size_t group_idx) const noexcept;

  /// How many imu_noise warnings Initialize issued: one per robot group that
  /// exports a sensor whose MJCF declares noise= > 0 and that the group does
  /// not noise itself — any such sensor while imu_noise is disabled, a non-IMU
  /// one while it is enabled (MuJoCo does not apply noise=, so that export is
  /// exact). A count rather than only a log line so the warning is observable.
  [[nodiscard]] int ImuNoiseWarningCount() const noexcept { return imu_noise_warnings_; }

  /// The group's sensor export (what the sensor callback receives) and the
  /// raw mjData::sensordata in the same flat layout, as of the last
  /// StepForTest. Their difference is the injected IMU noise. Test-only:
  /// SimLoop owns both buffers while it runs.
  [[nodiscard]] std::vector<double> GetSensorExportForTest(std::size_t group_idx) const noexcept;
  [[nodiscard]] std::vector<double> GetSensorDataForTest(std::size_t group_idx) const noexcept;

  // Register the contact wrench callback for a specific group.
  void SetContactWrenchCallback(std::size_t group_idx,
                                JointGroup::ContactWrenchCallback callback) noexcept;

  // Contact wrench accessors (populated only when ContactWrenchConfig.enabled).
  [[nodiscard]] const std::vector<JointGroup::ContactWrenchInfo>& GetContactWrenchInfos(
      std::size_t group_idx) const noexcept;
  [[nodiscard]] bool HasContactWrenches(std::size_t group_idx) const noexcept;

  /// Refresh the viewer's force-arrow snapshot and return a copy of it.
  ///
  /// Test-only entry point onto the sim thread's half of the exchange: in
  /// production UpdateVizBuffer runs from SimLoop, only when enable_viewer is
  /// set and only every viz_update_interval_ steps, none of which a headless
  /// test can arrange. Copies out rather than handing back a reference because
  /// the buffer lives under viz_mutex_.
  ///
  /// Call it after StepForTest so the snapshot reflects that step.
  [[nodiscard]] std::vector<ContactWrenchVizSample> RefreshContactWrenchVizForTest() noexcept;

  // ── Object state (scene-level, not per group) ─────────────────────────────

  /// Register the per-tick object pose callback. Invoked from the SimLoop
  /// thread alongside the state / sensor / contact-wrench callbacks.
  void SetObjectStateCallback(ObjectStateCallback callback) noexcept;

  void SetProjectileBallCallback(ProjectileBallCallback callback) noexcept;

  /// Launch with a state SAMPLED from the configured distribution. This is the
  /// `/sim/launch_ball` Trigger and the viewer's `K` key, and it consumes the
  /// seeded RNG stream. It cannot fail: with no ball in the model the flag is
  /// raised and the handler ignores it, which is why the node checks
  /// HasProjectileBall() before calling and refuses on its own behalf.
  void RequestProjectileBallLaunch() noexcept {
    projectile_ball_launch_requested_.store(true, std::memory_order_release);
    sync_cv_.notify_all();
  }

  /// Launch with the state the CALLER names (`/sim/launch_ball_at`).
  /// Returns false — and stages nothing — when the model carries no projectile
  /// ball or any component is non-finite; `error` then says which.
  ///
  /// This path does NOT touch the launch RNG, so interleaving it with the
  /// sampled path leaves that stream exactly where it was. That is what lets a
  /// seeded sweep and a stated throw share one session without either
  /// perturbing the other's reproducibility.
  ///
  /// Two stated launches racing the physics thread coalesce to the later one.
  /// That is not a dropped request: there is one ball, so had both been applied
  /// the second would have overwritten the first within the same tick and the
  /// end state would be identical.
  [[nodiscard]] bool RequestProjectileBallLaunchAt(const ProjectileBallLaunchCommand& command,
                                                   std::string& error) noexcept;

  void RequestProjectileBallReset() noexcept {
    projectile_ball_reset_requested_.store(true, std::memory_order_release);
    sync_cv_.notify_all();
  }

  /// Ring capacity: ~8 s of 500 Hz stepping, so a drain timer that stalls
  /// briefly loses nothing. Public because a consumer sizing its drain — or a
  /// test provoking overflow deliberately — needs the same number the ring was
  /// built with rather than a copy that can drift from it.
  static constexpr std::size_t kClockLaneCapacity = 4096;

  static constexpr std::size_t kBallContactLaneCapacity = 256;

  /// Drain up to `max` completed contact episodes. Non-RT side.
  [[nodiscard]] std::size_t DrainBallContactLane(BallContactEvent* out, std::size_t max) noexcept {
    std::size_t n = 0;
    while (n < max && ball_contact_lane_.Pop(out[n])) {
      ++n;
    }
    return n;
  }

  /// Episodes the sim thread could not hand over. Same contract as
  /// ClockLaneDropped: counted, never silent.
  [[nodiscard]] std::uint64_t BallContactDropped() const noexcept {
    return ball_contact_dropped_.load(std::memory_order_relaxed);
  }

  /// Drain up to `max` clock-phase samples. Non-RT side; the sim thread only
  /// ever pushes. Returns how many were written into `out`.
  [[nodiscard]] std::size_t DrainClockLane(SimClockSample* out, std::size_t max) noexcept {
    std::size_t n = 0;
    while (n < max && clock_lane_.Pop(out[n])) {
      ++n;
    }
    return n;
  }

  /// Samples the sim thread could not hand over because the ring was full.
  /// Monotonic for the run. A non-zero value invalidates any claim about the
  /// distribution's tail, so a consumer must report it rather than divide it
  /// away.
  [[nodiscard]] std::uint64_t ClockLaneDropped() const noexcept {
    return clock_lane_dropped_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] bool HasProjectileBall() const noexcept { return projectile_ball_body_id_ >= 0; }

  /// Latest ball sample. Same ownership rule as GetObjectStateSamplesForTest:
  /// StepForTest refreshes it, SimLoop owns it.
  [[nodiscard]] const ProjectileBallSample& GetProjectileBallSampleForTest() const noexcept {
    return projectile_ball_sample_;
  }

  /// Discovered free bodies, in mjModel body-id order. Immutable after
  /// Initialize, so a caller may hold the reference for the object's lifetime.
  [[nodiscard]] const std::vector<ObjectStateInfo>& GetObjectStateInfos() const noexcept {
    return object_state_infos_;
  }

  [[nodiscard]] bool HasObjectStates() const noexcept { return !object_state_infos_.empty(); }

  /// Resolved header.frame_id (see ObjectStateConfig::frame_id). Empty until
  /// Initialize has run.
  [[nodiscard]] const std::string& GetObjectStateFrameId() const noexcept {
    return object_state_frame_id_;
  }

  /// Latest pose samples, parallel to GetObjectStateInfos(). The SimLoop owns
  /// this buffer, so read it only from StepForTest / RefreshObjectForTest
  /// contexts (both refresh it before returning) — never while SimLoop runs.
  /// Production consumers use SetObjectStateCallback instead.
  [[nodiscard]] const std::vector<ObjectStateSample>& GetObjectStateSamplesForTest()
      const noexcept {
    return object_state_buffer_;
  }

  /// Latest contact wrench samples for a group, parallel to
  /// GetContactWrenchInfos(group_idx). Same ownership rule as
  /// GetObjectStateSamplesForTest: StepForTest refreshes it, SimLoop owns it.
  /// Exists so a test can drive contact through the deterministic inline tick
  /// instead of racing the threaded loop for a converged sample.
  [[nodiscard]] const std::vector<JointGroup::ContactWrenchSample>& GetContactWrenchSamplesForTest(
      std::size_t group_idx) const noexcept;

  [[nodiscard]] std::vector<double> GetPositions(std::size_t group_idx) const noexcept;
  [[nodiscard]] std::vector<double> GetVelocities(std::size_t group_idx) const noexcept;
  [[nodiscard]] std::vector<double> GetEfforts(std::size_t group_idx) const noexcept;

  [[nodiscard]] const std::vector<std::string>& GetJointNames(std::size_t group_idx) const noexcept;
  [[nodiscard]] const std::vector<std::string>& GetStateJointNames(
      std::size_t group_idx) const noexcept;
  [[nodiscard]] int NumGroupJoints(std::size_t group_idx) const noexcept;
  [[nodiscard]] int NumStateJoints(std::size_t group_idx) const noexcept;
  [[nodiscard]] bool IsGroupRobot(std::size_t group_idx) const noexcept;

  [[nodiscard]] std::size_t NumGroups() const noexcept { return groups_.size(); }

  // Per-group control mode (robot groups only).
  void SetControlMode(std::size_t group_idx, JointControlMode mode) noexcept;
  [[nodiscard]] JointControlMode GetControlMode(std::size_t group_idx) const noexcept;

  // Bool compat shims (true=torque, false=position) — used by existing tests.
  void SetControlMode(std::size_t group_idx, bool torque_mode) noexcept {
    SetControlMode(group_idx,
                   torque_mode ? JointControlMode::kTorque : JointControlMode::kPosition);
  }

  [[nodiscard]] bool IsInTorqueMode(std::size_t group_idx) const noexcept {
    return GetControlMode(group_idx) == JointControlMode::kTorque;
  }

  // Single-shot staging for the ROS callback thread: bundles mode + command +
  // feedforward + (optional) PD gains into one cmd_mutex region so the SimLoop
  // never observes a half-updated tuple. feedforward/kp/kd may be empty.
  //   - feedforward: per-command-joint tau_ff (Nm); empty → all zeros.
  //   - kp/kd: runtime PD gains (>=0), sticky; both empty → keep current gains.
  //   - velocities: the servo's velocity target [rad/s] — the kPdFeedforward
  //     servo becomes kp (cmd - q) + kd (velocities - dq). Taken only with
  //     gains in the same call and one value per command joint; otherwise, and
  //     on every command without one, 0 (not sticky).
  void StageCommand(std::size_t group_idx, JointControlMode mode, const std::vector<double>& cmd,
                    const std::vector<double>& feedforward, const std::vector<double>& kp,
                    const std::vector<double>& kd,
                    const std::vector<double>& velocities = {}) noexcept;

  // ── Test-only synchronous step + observers ────────────────────────────────
  // The SimLoop thread normally owns all mjData mutation; these run one full
  // tick (ApplyCommand → PreparePhysicsStep → mj_step → ReadState →
  // ReadSensors) inline so a test can stage a command and observe the
  // resulting joint forces. Do NOT call while SimLoop is running.
  void StepForTest() noexcept;
  // Run the object refresh the 'o' key triggers, synchronously and WITHOUT
  // stepping physics, so a test can assert the exact spawn pose rather than
  // one integration step past it. Calls the same HandleObjectRefresh the
  // SimLoop calls, so the two paths cannot drift.
  void RefreshObjectForTest() noexcept;
  // Run HandleReset synchronously (the R key). Same rationale as StepForTest:
  // the SimLoop owns this mutation, so a test that is not running the SimLoop
  // needs an inline entry point.
  void ResetForTest() noexcept;
  // Read the sensors again with no physics step in between (the SimLoop
  // always steps between two exports; this checks the guard that no pair is
  // exported twice).
  void RepublishSensorsForTest() noexcept;
  // Write the world pose of mocap body `mocap_index` (0 … nmocap − 1; quat
  // w, x, y, z, normalised here) and the sliding friction (> 0) of geom
  // `geom_id`, for a test driving StepForTest: a crane welded to a mocap body
  // and a low-friction floor. Same ownership rule — do NOT call while SimLoop
  // runs. false (nothing written) on a bad index or a non-finite / zero-norm
  // quaternion / non-positive friction.
  [[nodiscard]] bool SetMocapPoseForTest(int mocap_index, const std::array<double, 3>& pos,
                                         const std::array<double, 4>& quat) noexcept;
  [[nodiscard]] bool SetGeomFrictionForTest(int geom_id, double sliding) noexcept;
  // The whole qpos (free joints included), the compiled qpos0, and a named
  // keyframe's qpos — what `reset_keyframe` promises to restore bit-exactly
  // (empty when the name is not a keyframe). Not RT: they allocate.
  [[nodiscard]] std::vector<double> GetQposForTest() const noexcept;
  [[nodiscard]] std::vector<double> GetQpos0ForTest() const noexcept;
  // The whole qvel and mjData::time — what Config::settle_steps leaves behind
  // (every dof at rest, the clock at 0). Not RT: GetQvelForTest allocates.
  [[nodiscard]] std::vector<double> GetQvelForTest() const noexcept;
  [[nodiscard]] double GetDataTimeForTest() const noexcept;
  [[nodiscard]] std::vector<double> GetKeyQposForTest(const std::string& key_name) const noexcept;
  [[nodiscard]] double GetActuatorForceForTest(std::size_t group_idx,
                                               std::size_t joint_idx) const noexcept;
  [[nodiscard]] double GetAppliedForceForTest(std::size_t group_idx,
                                              std::size_t joint_idx) const noexcept;
  [[nodiscard]] double GetActuatorGainForTest(std::size_t group_idx,
                                              std::size_t joint_idx) const noexcept;

  // Per-group gravity-compensation status (set by SetControlMode).
  // Position servo → per-body gravcomp ON for the group's body chain.
  // Torque mode    → per-body gravcomp OFF (controller computes its own gravity comp).
  // World gravity (`opt.gravity`) is unaffected — free objects still fall.
  [[nodiscard]] bool IsGroupGravcompEnabled(std::size_t group_idx) const noexcept;

  // ── Backward-compatible API (delegates to group 0) ────────────────────────

  void SetCommand(const std::vector<double>& cmd) noexcept { SetCommand(0, cmd); }

  void SetStateCallback(StateCallback cb) noexcept { SetStateCallback(0, std::move(cb)); }

  [[nodiscard]] std::vector<double> GetPositions() const noexcept { return GetPositions(0); }

  [[nodiscard]] std::vector<double> GetVelocities() const noexcept { return GetVelocities(0); }

  [[nodiscard]] std::vector<double> GetEfforts() const noexcept { return GetEfforts(0); }

  [[nodiscard]] const std::vector<std::string>& GetJointNames() const noexcept {
    return GetJointNames(0);
  }

  [[nodiscard]] int NumRobotJoints() const noexcept { return NumGroupJoints(0); }

  void SetControlMode(bool torque_mode) noexcept { SetControlMode(0, torque_mode); }

  [[nodiscard]] bool IsInTorqueMode() const noexcept { return IsInTorqueMode(0); }

  // ── Fake response API (Node 타이머에서 호출) ──────────────────────────────

  void SetFakeTarget(std::size_t group_idx, const std::vector<double>& target) noexcept;
  void AdvanceFakeLPF(std::size_t group_idx) noexcept;
  [[nodiscard]] std::vector<double> GetFakeState(std::size_t group_idx) const noexcept;

  // ── Solver statistics ─────────────────────────────────────────────────────

  struct SolverStats {
    double improvement{0.0};
    double gradient{0.0};
    int iter{0};
    int ncon{0};
  };

  [[nodiscard]] SolverStats GetSolverStats() const noexcept;

  // ── Physics solver controls (thread-safe) ─────────────────────────────────

  void SetIntegrator(int type) noexcept {
    solver_integrator_.store(type, std::memory_order_relaxed);
  }

  [[nodiscard]] int GetIntegrator() const noexcept {
    return solver_integrator_.load(std::memory_order_relaxed);
  }

  void SetSolverType(int type) noexcept { solver_type_.store(type, std::memory_order_relaxed); }

  [[nodiscard]] int GetSolverType() const noexcept {
    return solver_type_.load(std::memory_order_relaxed);
  }

  void SetSolverIterations(int iters) noexcept {
    solver_iterations_.store(std::max(1, std::min(iters, 1000)), std::memory_order_relaxed);
  }

  [[nodiscard]] int GetSolverIterations() const noexcept {
    return solver_iterations_.load(std::memory_order_relaxed);
  }

  void SetSolverTolerance(double tol) noexcept {
    solver_tolerance_.store(tol < 0.0 ? 0.0 : tol, std::memory_order_relaxed);
  }

  [[nodiscard]] double GetSolverTolerance() const noexcept {
    return solver_tolerance_.load(std::memory_order_relaxed);
  }

  void SetContactEnabled(bool enabled) noexcept {
    contacts_enabled_.store(enabled, std::memory_order_relaxed);
  }

  [[nodiscard]] bool IsContactEnabled() const noexcept {
    return contacts_enabled_.load(std::memory_order_relaxed);
  }

  void SetCone(int cone) noexcept { solver_cone_.store(cone, std::memory_order_relaxed); }

  [[nodiscard]] int GetCone() const noexcept {
    return solver_cone_.load(std::memory_order_relaxed);
  }

  void SetImpratio(double ratio) noexcept {
    solver_impratio_.store(ratio < 0.0 ? 1.0 : ratio, std::memory_order_relaxed);
  }

  [[nodiscard]] double GetImpratio() const noexcept {
    return solver_impratio_.load(std::memory_order_relaxed);
  }

  void SetNoslipIterations(int iters) noexcept {
    solver_noslip_iterations_.store(std::max(0, std::min(iters, 1000)), std::memory_order_relaxed);
  }

  [[nodiscard]] int GetNoslipIterations() const noexcept {
    return solver_noslip_iterations_.load(std::memory_order_relaxed);
  }

  // ── Physics controls (thread-safe) ────────────────────────────────────────

  void Pause() noexcept { paused_.store(true, std::memory_order_relaxed); }

  void Resume() noexcept {
    paused_.store(false, std::memory_order_relaxed);
    sync_cv_.notify_all();
  }

  [[nodiscard]] bool IsPaused() const noexcept { return paused_.load(std::memory_order_relaxed); }

  void RequestReset() noexcept {
    reset_requested_.store(true, std::memory_order_relaxed);
    sync_cv_.notify_all();
  }

  // ── Object pool (randomised object spawning) ──────────────────────────────

  /// Park the active object and spawn another one per the object_pool config
  /// (the viewer's 'o' key). Safe from any thread: this only raises a flag the
  /// SimLoop drains, exactly like RequestReset — mjModel/mjData stay
  /// SimLoop-owned. No-op when the pool is disabled.
  void RequestObjectRefresh() noexcept {
    object_refresh_requested_.store(true, std::memory_order_relaxed);
    sync_cv_.notify_all();
  }

  /// Name of the object currently in the scene, or "none".
  [[nodiscard]] const std::string& GetActiveObjectName() const noexcept {
    return object_pool_.ActiveName();
  }

  /// Read-only pool handle for the viewer overlay and for tests.
  ///
  /// Unlike GetModel(), this one IS safe to read while the SimLoop runs: the
  /// pool's observers only touch state that is immutable after Initialize plus
  /// one atomic index (see the observer note in object_pool.hpp), which is what
  /// lets the viewer draw the "Object" status row every frame. A concurrent
  /// reader can see the previous object for a frame; it cannot see a torn or
  /// out-of-range one. Still do not mutate through it.
  [[nodiscard]] const ObjectPool& GetObjectPool() const noexcept { return object_pool_; }

  void SetMaxRtf(double rtf) noexcept {
    current_max_rtf_.store(rtf < 0.0 ? 0.0 : rtf, std::memory_order_relaxed);
  }

  [[nodiscard]] double GetMaxRtf() const noexcept {
    return current_max_rtf_.load(std::memory_order_relaxed);
  }

  void StepOnce() noexcept {
    step_once_.store(true, std::memory_order_release);
    sync_cv_.notify_all();
  }

  // World-gravity toggle (debugging only — affects every body in the scene).
  // Per-robot gravity compensation goes through SetControlMode, not this.
  void EnableWorldGravity(bool enable) noexcept {
    world_gravity_enabled_.store(enable, std::memory_order_relaxed);
  }

  [[nodiscard]] bool IsWorldGravityEnabled() const noexcept {
    return world_gravity_enabled_.load(std::memory_order_relaxed);
  }

  // ── External forces / perturbation ────────────────────────────────────────

  /// MJCF body name -> body id, for callers that must not hard-code ids
  /// (ARCH-1). Returns -1 for an unknown name AND for the world body, which is
  /// the same set SetExternalWrench refuses: a wrench on the world body is
  /// absorbed by the fixed base and would look identical to a dropped request.
  /// Safe to call from any thread — reads the immutable compiled model only.
  [[nodiscard]] int FindBodyId(const char* body_name) const noexcept;

  /// Body id -> MJCF name, or nullptr. The inverse of FindBodyId, for lanes
  /// that record ids on the physics thread and resolve names off it. Reads the
  /// immutable compiled model, so it is safe from any thread.
  [[nodiscard]] const char* BodyName(int body_id) const noexcept;

  /// Latch a world-frame wrench acting at `point_body` (in `body_id`'s LOCAL
  /// frame, metres) until it is cleared, overwritten, or the sim is reset.
  /// Returns false — and stages nothing — if `body_id` names no movable body.
  ///
  /// THE POINT IS HONOURED, WHICH IS NOT WHAT MuJoCo DOES ON ITS OWN.
  /// mjData::xfrc_applied acts at the body CENTRE OF MASS (`xipos`), so a pure
  /// force staged verbatim would pick up a moment equal to the CoM offset
  /// crossed into it. That offset is not a corner case: it is non-zero on every
  /// body of iiwa7_leap, 35 mm on `ee_link`, and non-zero even on the massless
  /// bodies whose centre of mass is a compiler artefact rather than a physical
  /// quantity. At 10 N that is 0.25 N.m of torque nobody asked for — five times
  /// the payload estimator's measured noise floor, and indistinguishable from a
  /// real payload hanging off-centre. SimLoop therefore re-derives the
  /// CoM-referenced equivalent from `xpos`/`xipos`/`xmat` EVERY tick, which also
  /// keeps the contract true as the body rotates; a correction computed once at
  /// request time would go stale the moment the arm moved.
  ///
  /// Verified against pinocchio at the home pose: MuJoCo's `ee_link` body frame
  /// origin and the pinocchio `ee_link` frame origin agree to 1e-9 m, so a
  /// wrench requested here at point zero is the wrench a frame Jacobian of that
  /// name projects — which is what makes this usable as an estimator positive
  /// control (#135).
  [[nodiscard]] bool SetExternalWrenchAtPoint(int body_id, const std::array<double, 3>& point_body,
                                              const std::array<double, 6>& wrench_world) noexcept;

  /// SetExternalWrenchAtPoint at the body frame ORIGIN — the common case, and
  /// the one that lines up with a model frame of the same name.
  [[nodiscard]] bool SetExternalForce(int body_id,
                                      const std::array<double, 6>& wrench_world) noexcept;

  /// Drop every staged wrench in the scene. A single body's load is removed by
  /// staging a zero wrench on it instead.
  void ClearExternalForce() noexcept;

  /// The wrench staged on `body_id` right now, as it was requested: world
  /// axes, about `point_body` (body-local). All zero when nothing is staged —
  /// after a clear or a scene reset as well. False (outputs untouched) for a
  /// body SetExternalWrenchAtPoint refuses. Any thread.
  [[nodiscard]] bool GetExternalWrench(int body_id, std::array<double, 6>& wrench_world,
                                       std::array<double, 3>& point_body) const noexcept;
  void UpdatePerturb(const mjvPerturb& pert) noexcept;
  void ClearPerturb() noexcept;

  // ── Status accessors ──────────────────────────────────────────────────────

  [[nodiscard]] bool IsRunning() const noexcept { return running_.load(); }

  [[nodiscard]] uint64_t StepCount() const noexcept { return step_count_.load(); }

  /// Steps that ran on sync_timeout_ms with SOME awaited group's command in
  /// and another's missing — a group the controller does not command, or a
  /// command lost in transit (issue #566). Also reported on stderr, named.
  [[nodiscard]] uint64_t PartialCommandSteps() const noexcept {
    return partial_command_steps_.load(std::memory_order_relaxed);
  }

  /// Steps that ran on the command wait's timeout with NO awaited group's
  /// command in — the normal case before a controller connects, a stall or
  /// a lost tick once one has (the status topic's last field).
  [[nodiscard]] uint64_t NoCommandTimeoutSteps() const noexcept {
    return no_command_timeout_steps_.load(std::memory_order_relaxed);
  }

  /// Whether the next command wait is the armed one. Acquire: a reader that
  /// sees it set sees the step count and the timeout count of the step that
  /// set it.
  [[nodiscard]] bool SyncArmed() const noexcept {
    return sync_armed_.load(std::memory_order_acquire);
  }

  [[nodiscard]] double SimTimeSec() const noexcept { return sim_time_sec_.load(); }

  // model_->nq became mjtSize (int64_t) in MuJoCo 3.7 — explicit narrowing.
  [[nodiscard]] int NumJoints() const noexcept { return model_ ? static_cast<int>(model_->nq) : 0; }

  // Read-only handles for tests / viewer. Caller must respect the SimLoop
  // ownership: do NOT mutate, and only read while the SimLoop is paused or
  // stopped (no internal locking is provided).
  [[nodiscard]] const mjModel* GetModel() const noexcept { return model_; }

  [[nodiscard]] const mjData* GetData() const noexcept { return data_; }

  [[nodiscard]] double GetRtf() const noexcept { return rtf_.load(std::memory_order_relaxed); }

  [[nodiscard]] double GetPhysicsTimestep() const noexcept { return xml_timestep_; }

  [[nodiscard]] int GetNumSubsteps() const noexcept { return cfg_.n_substeps; }

  [[nodiscard]] double GetPhysicsLoad() const noexcept {
    return physics_load_.load(std::memory_order_relaxed);
  }

 private:
  Config cfg_;
  mjModel* model_{nullptr};
  mjData* data_{nullptr};
  // mjOBJ_KEY id of Config::reset_keyframe, -1 when unset. Resolved once at
  // Initialize; read by ResetDataToStart on the SimLoop thread.
  int reset_key_id_{-1};

  // mj_resetDataKeyframe(reset_key_id_) when a keyframe is configured, else
  // mj_resetData — the ONE place both Initialize and HandleReset take the
  // scene back to its start, so the two cannot drift (the pre-#976 Initialize
  // never reset at all and relied on mj_makeData being qpos0).
  void ResetDataToStart() noexcept;
  // The settle step (Config::settle_steps) shared by Initialize and
  // HandleReset. Called with the scene already at its start pose. Returns
  // whether it stepped. false leaves mjData untouched: settle_steps 0, or a
  // robot group not in position mode.
  [[nodiscard]] bool SettleAfterReset() noexcept;

  std::atomic<bool> running_{false};
  std::atomic<uint64_t> step_count_{0};
  std::atomic<uint64_t> partial_command_steps_{0};
  std::atomic<uint64_t> no_command_timeout_steps_{0};
  std::atomic<bool> sync_armed_{false};  // sim thread writes; Config::sync_timeout_armed_ms
  // ImuNoiseWarningCount(). Written by Initialize only.
  int imu_noise_warnings_{0};
  std::atomic<double> sim_time_sec_{0.0};

  // ── Multi-group storage ─────────────────────────────────────────────────
  std::vector<std::unique_ptr<JointGroup>> groups_;

  // XML에서 발견된 전체 hinge+actuator 조인트 (Initialize()에서 설정)
  std::vector<std::string> all_xml_joint_names_;

  // ── Object pool ───────────────────────────────────────────────────────────
  // Attached into the spec before mj_compile, then driven entirely from the
  // SimLoop thread (see object_pool.hpp for why it is a pool rather than a
  // runtime mj_recompile).
  ObjectPool object_pool_;

  // ── Object state publishing ───────────────────────────────────────────────
  // infos_ is fixed at Initialize (every free body in the scene); buffer_ is
  // parallel to it and refilled every tick by the SimLoop, so neither ever
  // allocates after startup.
  std::vector<ObjectStateInfo> object_state_infos_;
  std::vector<ObjectStateSample> object_state_buffer_;
  ObjectStateCallback object_state_cb_{nullptr};
  // mjModel body id of the reference frame. 0 is the world body, which is
  // also the identity transform — so "no reference_body configured" needs no
  // separate sentinel and no branch in the per-tick read.
  int object_state_ref_body_{0};
  std::string object_state_frame_id_;

  SpscQueue<SimClockSample, kClockLaneCapacity> clock_lane_{};
  SpscQueue<BallContactEvent, kBallContactLaneCapacity> ball_contact_lane_{};
  std::atomic<std::uint64_t> ball_contact_dropped_{0};
  // Episode under construction. Only the sim thread touches these.
  BallContactEvent ball_contact_accum_{};
  bool ball_contact_in_episode_{false};
  static constexpr std::size_t kBallContactBodyTrack = 8;
  std::array<int, kBallContactBodyTrack> ball_contact_bodies_{};
  // StepForTest has no SimLoop step counter to borrow; it keeps its own so a
  // test sees the same monotonic numbering a real run produces.
  std::uint64_t step_for_test_count_{0};
  std::uint64_t launch_seq_{0};
  std::atomic<std::uint64_t> clock_lane_dropped_{0};

  ProjectileBallCallback projectile_ball_cb_{nullptr};
  int projectile_ball_body_id_{-1};
  int projectile_ball_joint_id_{-1};
  int projectile_ball_qpos_adr_{-1};
  int projectile_ball_qvel_adr_{-1};
  int projectile_ball_geom_id_{-1};
  ProjectileBallSample projectile_ball_sample_{};
  std::mt19937_64 projectile_ball_rng_{};
  bool projectile_ball_active_{false};
  // Stamp-axis anchor for the flight in progress (ProjectileBallStampSteadyNs):
  // set by WriteProjectileBallState on launch, restarted when max_rtf changes.
  // Physics-thread owned, like the throttle members.
  std::int64_t projectile_ball_stamp_anchor_wall_ns_{0};
  double projectile_ball_stamp_anchor_sim_sec_{0.0};
  double projectile_ball_stamp_anchor_rtf_{0.0};

  // Stated launch state, handed to the physics thread.
  //
  // SeqLock rather than a mutex because the physics thread is the reader and
  // must not block on a caller; the wrench lane next door solves the same
  // problem with try_lock, which cannot be reused here. A failed try_lock
  // there means "keep last tick's staging", which is harmless. Here it would
  // mean "could not tell whether this launch was stated or sampled", and
  // guessing wrong launches a ball from the WRONG state while reporting
  // success — the one outcome LaunchBall.srv exists to rule out.
  //
  // The SeqLock's single-writer invariant is held by the mutex below, which the
  // physics thread never touches. Service callbacks are serialised by their
  // callback group today; the mutex keeps that from being load-bearing.
  std::mutex projectile_ball_launch_writer_mutex_;
  SeqLock<ProjectileBallLaunchCommand> projectile_ball_launch_command_{};
  std::atomic<bool> projectile_ball_explicit_launch_requested_{false};

  // ── Runtime control flags ─────────────────────────────────────────────────
  std::atomic<bool> paused_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<bool> object_refresh_requested_{false};
  std::atomic<bool> projectile_ball_launch_requested_{false};
  std::atomic<bool> projectile_ball_reset_requested_{false};
  std::atomic<bool> step_once_{false};
  std::atomic<double> current_max_rtf_{0.0};
  // World gravity is on by default — free bodies (objects to lift) always fall.
  std::atomic<bool> world_gravity_enabled_{true};
  double original_gravity_z_{-9.81};

  // ── Physics solver atomics (runtime-changeable via viewer/API) ─────────────
  std::atomic<int> solver_integrator_{mjINT_EULER};
  std::atomic<int> solver_type_{mjSOL_NEWTON};
  std::atomic<int> solver_iterations_{100};
  std::atomic<double> solver_tolerance_{1e-8};
  std::atomic<bool> contacts_enabled_{true};

  // ── Physics solver atomics (additional, from solver_param.yaml) ───────────
  std::atomic<int> solver_cone_{mjCONE_PYRAMIDAL};
  std::atomic<int> solver_jacobian_{mjJAC_AUTO};
  std::atomic<int> solver_ls_iterations_{50};
  std::atomic<double> solver_ls_tolerance_{0.01};
  std::atomic<int> solver_noslip_iterations_{0};
  std::atomic<double> solver_noslip_tolerance_{1e-6};
  std::atomic<double> solver_impratio_{1.0};

  // ── Solver statistics ─────────────────────────────────────────────────────
  mutable std::mutex solver_stats_mutex_;
  SolverStats latest_solver_stats_{};

  // ── Sync step ─────────────────────────────────────────────────────────────
  std::mutex sync_mutex_;
  std::condition_variable sync_cv_;

  /// Wakes the step's command wait. Takes sync_mutex_ before notifying: the
  /// waiter checks cmd_pending under that lock and then blocks, and a
  /// notify that lands between the two is lost — the step then idles out the
  /// whole sync_timeout_ms. With every robot group waited on (issue #566)
  /// there are as many notifies per step as groups, so the gap is closed
  /// rather than left to the timeout.
  void NotifyCommandArrived() noexcept {
    { std::lock_guard lock(sync_mutex_); }
    sync_cv_.notify_one();
  }

  // ── Viewer double-buffer ──────────────────────────────────────────────────
  mutable std::mutex viz_mutex_;
  std::vector<double> viz_qpos_{};
  int viz_ncon_{0};
  bool viz_dirty_{false};
  // Fingertip force arrows, refreshed in the same critical section as
  // viz_qpos_ so the arrow and the pose it hangs off are the same instant.
  // Sized once at Initialize (one entry per discovered sensor, across every
  // group that opted in) and never resized afterwards, so the sim-thread half
  // of the exchange stays heap-free.
  std::vector<ContactWrenchVizSample> viz_contact_wrench_{};

  /// Where each viz_contact_wrench_ entry reads from. Resolved at Initialize
  /// because the alternative is re-deriving it from the group configs on every
  /// snapshot, inside the lock the viewer is waiting on.
  struct ContactWrenchVizSource {
    int sensor_adr{0};
    int ft_site_id{-1};
    float scale{0.0F};
  };

  std::vector<ContactWrenchVizSource> viz_contact_wrench_src_{};

  std::jthread sim_thread_;
  std::jthread viewer_thread_;

  // ── RTF measurement ───────────────────────────────────────────────────────
  std::chrono::steady_clock::time_point rtf_wall_start_{};
  double rtf_sim_start_{0.0};
  std::atomic<double> rtf_{0.0};
  std::atomic<double> physics_load_{0.0};
  uint64_t viz_update_interval_{8};
  int viewer_sleep_ms_{16};

  // ── Max-RTF throttle (sim thread only) ───────────────────────────────────
  std::chrono::steady_clock::time_point throttle_wall_start_{};
  double throttle_sim_start_{0.0};
  double throttle_rtf_{0.0};

  // ── Original actuator params (전체 actuator, Initialize()에서 저장) ──────
  double xml_timestep_{0.002};

  // biastype is saved with the parameters because the position-servo lane has
  // to CHANGE it: a `<motor>` compiles to biastype none, which makes MuJoCo
  // ignore biasprm altogether, so writing kp / -kp / -kd into gainprm / biasprm
  // alone leaves force = kp * ctrl — a constant torque, not a servo. The lane
  // that installs gains sets mjBIAS_AFFINE; the torque lane and the
  // back-to-XML lane put this value back.
  //
  // ctrllimited is saved for the opposite switch: on an actuator the XML wrote
  // as a servo, ctrlrange bounds the servo's TARGET, and the torque lane has to
  // lift that clamp — there ctrl is the torque. Every other lane puts it back.
  struct ActuatorParams {
    double gainprm0{0.0};
    double biasprm0{0.0};
    double biasprm1{0.0};
    double biasprm2{0.0};
    int biastype{0};
    bool ctrllimited{false};
  };

  std::vector<ActuatorParams> orig_actuator_params_;

  // ── External forces / perturbation (under pert_mutex_) ───────────────────
  mutable std::mutex pert_mutex_;
  mjvPerturb shared_pert_{};
  bool pert_active_{false};
  // Wrench AS REQUESTED (about ext_point_, world axes), nbody*6. Converted to
  // the CoM-referenced xfrc_applied by PreparePhysicsStep, never stored
  // converted: the conversion depends on the body's current pose.
  std::vector<double> ext_xfrc_{};
  // Application point per body, in that body's LOCAL frame, nbody*3.
  std::vector<double> ext_point_{};
  bool ext_xfrc_dirty_{false};

  // ── Internal helpers ───────────────────────────────────────────────────────
  // XML에서 모든 hinge+actuator 조인트를 발견하여 all_xml_joint_names_에 저장
  bool DiscoverAllXmlJoints() noexcept;
  // robot 그룹의 command_joint_names를 XML과 양방향 검증 후 인덱스 매핑
  bool ValidateAndMapRobotGroups() noexcept;
  // state_joint_names 검증 (XML에 존재 여부) 및 인덱스 매핑
  bool ValidateAndMapStateJoints() noexcept;
  // 단일 robot 그룹의 command용 인덱스 매핑
  bool MapGroupIndices(JointGroup& group) noexcept;
  // 단일 그룹의 state용 인덱스 매핑
  bool MapStateIndices(JointGroup& group) noexcept;
  // XML에 정의된 모든 센서를 로그로 출력 (YAML 설정과 무관하게 항상 호출)
  void LogAllXmlSensors() const noexcept;
  // "auto" 키워드 시 XML 전체 센서 이름 목록 반환
  std::vector<std::string> CollectAllXmlSensorNames() const noexcept;
  // 그룹의 sensor_names를 XML 센서와 매핑
  void MapSensorInfos(JointGroup& group, const std::vector<std::string>& sensor_names) noexcept;
  // Validate imu_noise and build the group's ImuNoiseModel over its gyro /
  // accelerometer exports; counts the noise= warning. False = invalid config.
  [[nodiscard]] bool ConfigureImuNoise(JointGroup& group, const ImuNoiseConfig& cfg) noexcept;
  // Build the group's tick-mean channels (imu_rate_export kTickMean). False =
  // a gyro / accelerometer that is not on a site.
  [[nodiscard]] bool ConfigureImuRateExport(JointGroup& group, ImuRateExport mode) noexcept;
  // Snapshot every tick-mean IMU site. Call right after a step's last mj_step.
  void SnapshotImuSites() noexcept;
  // 그룹의 sensor_infos 에서 mjSENS_CONTACT 만 추려 contact_wrench_infos 생성.
  // sensor name suffix 와 site name suffix 로 target/site/body 를 자동 resolve.
  // allow_partial_discovery=false 면 unresolved 1건이라도 있으면 false 반환.
  [[nodiscard]] bool DiscoverContactWrenches(JointGroup& group) noexcept;

  // Scan the compiled model for freejoint bodies and resolve the reference
  // body + frame_id. Returns false when object_state is enabled but
  // reference_body names no body — a silently-world-referenced publish would
  // put every object in the wrong place with no error to notice.
  [[nodiscard]] bool DiscoverObjectStates() noexcept;

  // MJCF XML의 <option> 요소를 파싱하여 명시적으로 설정된 속성 이름 집합을 반환.
  // XML에 없는 속성에 대해서만 SolverConfig(YAML) 값을 적용하기 위한 헬퍼.
  void ApplySolverConfig() noexcept;

  // body_gravcomp[] 변경 후 호출. mj_passive() 의 ngravcomp==0 early-out 게이트를
  // 우회하기 위해 nonzero entry 수를 다시 카운트. 단독으로 mjModel 을 mutate 하는
  // SimLoop / Init 컨텍스트에서만 호출.
  void RefreshNgravcomp() noexcept;

  void ApplyCommand() noexcept;
  void ReadState() noexcept;
  void ReadSensors() noexcept;
  void ReadContactWrenches() noexcept;
  void ReadObjectStates() noexcept;
  void ReadProjectileBallState() noexcept;
  void ReadSolverStats() noexcept;
  // The step the Invoke*Callback publish gates judge (the state published at
  // the top of an iteration belongs to this many completed steps). SimLoop
  // thread only.
  std::uint64_t publish_step_{0};

  [[nodiscard]] static bool PublishesOnStep(int divisor, std::uint64_t step) noexcept {
    return divisor <= 1 || step % static_cast<std::uint64_t>(divisor) == 0;
  }

  void InvokeStateCallback() noexcept;
  void InvokeSensorCallback() noexcept;
  void InvokeContactWrenchCallback() noexcept;
  void InvokeObjectStateCallback() noexcept;
  void InvokeProjectileBallCallback() noexcept;
  void UpdateVizBuffer() noexcept;
  /// Fill viz_contact_wrench_ from the current mjData. THE CALLER MUST HOLD
  /// viz_mutex_ — split out of UpdateVizBuffer only so the test entry point
  /// can reuse it, not because it is independently safe to call.
  void SnapshotContactWrenchViz() noexcept;
  void UpdateRtf(uint64_t step) noexcept;
  void ThrottleIfNeeded() noexcept;
  void HandleReset() noexcept;
  [[nodiscard]] bool AttachProjectileBall(mjSpec* spec, std::string& error) noexcept;
  [[nodiscard]] bool ResolveProjectileBall() noexcept;
  // Writes the substep-dependent solref/solimp/friction onto the ball geom.
  void ApplyProjectileBallContact() noexcept;
  /// Push one clock-phase sample. Shared by SimLoop and StepForTest so the
  /// two cannot drift: a lane fed only by the production loop is a lane no test
  /// can hold to its contract, and one fed only by the test entry point is a
  /// lane that measures nothing real.
  void RecordClockSample(std::uint64_t step) noexcept;

  /// Integrate one substep of ball contact. MUST be called inside the substep
  /// loop: mjData::contact is rebuilt by each mj_step.
  void AccumulateBallContacts(std::uint64_t step, double substep_sec) noexcept;
  /// Close the episode under construction and hand it to the lane.
  void FlushBallContactEpisode(std::uint64_t step) noexcept;

  void HandleProjectileBallLaunch() noexcept;
  /// Launch from the state staged in projectile_ball_launch_command_. Separate
  /// from HandleProjectileBallLaunch so the two paths cannot be confused for
  /// one another at the call site.
  void HandleProjectileBallExplicitLaunch() noexcept;
  // Park (active=false) or launch (active=true) the ball: pose, velocity,
  // contact filters and gravcomp together. SimLoop context only.
  void WriteProjectileBallState(bool active, const std::array<double, 3>& position,
                                const std::array<double, 3>& velocity,
                                const std::array<double, 3>& angular_velocity) noexcept;
  // Drag + Magnus into the ball's qfrc_applied slots (assigned, not added, so a
  // skipped clear can never double it). SimLoop context only.
  void ApplyProjectileBallAerodynamics() noexcept;
  void HandleProjectileBallReset() noexcept;
  // Park the active object and spawn the next one. SimLoop context only.
  void HandleObjectRefresh() noexcept;
  // Consume a pending RequestObjectRefresh, if any; returns true when one was
  // handled. Called from BOTH SimLoop and StepForTest so the test path
  // exercises the same flag->handler edge the 'o' key does, rather than a
  // parallel entry point that could drift away from it.
  [[nodiscard]] bool DrainPendingObjectRefresh() noexcept;
  void PreparePhysicsStep() noexcept;
  // Requested wrenches -> data_->xfrc_applied, re-referenced to each body's
  // centre of mass. Caller holds pert_mutex_.
  void StageExternalWrenches() noexcept;
  void ClearContactForces() noexcept;

  void SimLoop(std::stop_token stop) noexcept;
  void ViewerLoop(std::stop_token stop) noexcept;
};

}  // namespace rtc

#endif  // RTC_MUJOCO_SIM_MUJOCO_SIMULATOR_HPP_
