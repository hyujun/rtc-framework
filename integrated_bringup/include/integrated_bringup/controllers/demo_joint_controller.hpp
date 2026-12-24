#ifndef UR5E_BRINGUP_CONTROLLERS_DEMO_JOINT_CONTROLLER_H_
#define UR5E_BRINGUP_CONTROLLERS_DEMO_JOINT_CONTROLLER_H_

#include "integrated_bringup/controllers/fingertip_force_guard.hpp"
#include "integrated_bringup/controllers/hand_sensor_layout.hpp"
#include "integrated_bringup/controllers/tof_snapshot.hpp"
#include "integrated_bringup/logging/device_sensor_log_pod.hpp"
#include "integrated_bringup/logging/device_state_log_pod.hpp"
#include "integrated_bringup/logging/grasp_diag_log_pod.hpp"
#include "integrated_bringup/logging/pull_estimator_log_pod.hpp"
#include "integrated_bringup/support/arm_tip_resolution.hpp"
#include "integrated_bringup/support/bringup_logging.hpp"
#include "integrated_bringup/support/closed_chain_hand_fk.hpp"
#include "integrated_bringup/support/combined_model_cache.hpp"
#include "integrated_bringup/support/demo_shared_config.hpp"
#include "integrated_bringup/support/hand_fk_wiring.hpp"
#include "integrated_bringup/support/momentum_observer_wiring.hpp"
#include "integrated_bringup/support/owned_topics.hpp"
#include "integrated_bringup/support/pull_estimator_wiring.hpp"
#include "integrated_bringup/support/virtual_tcp.hpp"
#include "rtc_base/filters/bessel_filter.hpp"
#include "rtc_base/threading/seqlock.hpp"
#include "rtc_controller_interface/controller_log_set.hpp"
#include "rtc_controller_interface/rt_controller_interface.hpp"
#include "rtc_controllers/grasp/grasp_controller.hpp"
#include "rtc_controllers/trajectory/joint_space_trajectory.hpp"
#include "rtc_urdf_bridge/pinocchio_cache.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "rtc_urdf_bridge/rt_model_handle.hpp"
#include <rtc_msgs/srv/grasp_command.hpp>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/parameter.hpp>

#include <Eigen/Core>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace integrated_bringup {

using rtc::CommandType;
using rtc::ControllerOutput;
using rtc::ControllerState;
using rtc::GoalType;
using rtc::kMaxDeviceChannels;
using rtc::RTControllerInterface;
namespace trajectory = rtc::trajectory;

// Fixed-size POD capacity (conservative for humanoid-class robots).
// Actual DoF held in arm_dof_ / hand_dof_ runtime members, resolved in
// LoadConfig (arm) and OnDeviceConfigsSet (hand).
inline constexpr int kDemoJointMaxArmDof = 32;
inline constexpr int kDemoJointMaxHandDof = 32;
// Combined arm+hand actuated model capacity — sizes the ext↔Pinocchio reorder
// maps (unified kin&dyn Phase 5). Actual full_dof_ resolved at runtime.
inline constexpr int kDemoJointMaxFullDof = kDemoJointMaxArmDof + kDemoJointMaxHandDof;
// Hand device groups this controller drives — `topics:` groups 1..N, device
// index h + 1 for lane h (#715). Every lane has its own hold seed, target
// row, trajectory, F5 readability gate, E-STOP hold and DeviceStateLog, on the
// shared hand gains. What reads a hand's SENSORS or its KINEMATICS stays on
// lane 0 alone (GetSecondaryDeviceName): fingertip FK + TF slots, GraspState,
// contact-stop, Force-PI, the combined arm+hand model. A second hand is
// position-commanded only.
inline constexpr int kDemoJointMaxHands = 2;
static_assert(kDemoJointMaxHands + 1 <= ControllerState::kMaxDevices,
              "every hand lane must map onto a ControllerState device slot");

// Unified trajectory-based position controller for UR5e arm + hand.
//
// Generates quintic rest-to-rest trajectories to smoothly move from the
// current position to each new target. No proportional gain is applied;
// the trajectory output is sent directly as the position command.
//
// Target message layout for /target_joint_positions (Float64MultiArray):
//   data[0..5]  : robot arm joint targets (rad)
//   data[6..15] : hand motor targets (rad), optional — ignored if size < 16
//
// Runtime tunable parameters (per-controller LifecycleNode):
//   ROS 2 parameters declared on /demo_joint_controller/<name>: see
//   DeclareGainParameters() in demo_joint_controller.cpp. Read-only caps
//   robot_max_traj_velocity, hand_max_traj_velocity. Force-PI grasp
//   transitions: ~/grasp_command srv (rtc_msgs/GraspCommand).
//
// Contract (구속 규범 — 깨면 조용히 틀린다):
//   - seed 는 그 lane 의 readable 로만 연다. 다른 lane 의 플래그나 `valid` 로 열면 아직 안 올라온
//   손이 0 으로 seed 되어 래치된다.
//   - 비대칭: 손끝 FK · TF slot · GraspState · contact-stop · Force-PI · 결합 arm+hand 모델은 첫 손
//   (lane 0) 뿐이다. 두 번째 손은 위치 지령 lane 만 있다. 단 closed-chain 손 FK 의 q_a 브릿지는
//   모든 lane 을 본다 — sidecar 하나가 모델 전체를 닫으므로 두 번째 손의 actuated 관절도 독립
//   관절이고, 그 lane 을 빼면 브릿지 미완성으로 serial FK 에 떨어진다.
//   - E-STOP 손 블록은 readable 을 보지 않고 측정값을 hold 한다 — 모든 손 lane 이 같다 (바꾸려면
//   E-8).
class DemoJointController final : public RTControllerInterface {
 public:
  struct Gains {
    double robot_trajectory_speed{1.0};    ///< Desired joint speed for trajectory duration [rad/s]
    double hand_trajectory_speed{1.0};     ///< Desired hand speed for trajectory duration [rad/s]
    double robot_max_traj_velocity{3.14};  ///< Max joint velocity during trajectory [rad/s]
    double hand_max_traj_velocity{2.0};    ///< Max hand motor velocity during trajectory [rad/s]

    // Virtual TCP (fingertip-based control point)
    VirtualTcpConfig vtcp;

    // Grasp detection parameters. Capability-aware (see
    // demo_shared.yaml / sensor_layout.has_native_contact):
    //   sensor A: contact_thresh AND force_thresh (both required)
    //   sensor B: force_thresh only (contact_thresh unconsumed)
    float grasp_contact_threshold{0.5f};  ///< Native prob threshold [0,1] — sensor A only
    float grasp_force_threshold{1.0f};    ///< |F| threshold [N] — common
    int grasp_min_fingertips{2};          ///< grasp_detected = active_count ≥ N

    /// Which hand grasp-intervention law runs: contact_stop (binary freeze),
    /// force_pi (adaptive PI) or none (trajectory passthrough). Resolved from
    /// the whitelisted `grasp_controller_type` string once in LoadConfig so the
    /// RT hot path branches on an enum instead of comparing a std::string.
    ///
    /// It rides the Gains snapshot rather than a plain member because the mode
    /// and the thresholds it is interpreted with have to reach the RT tick in
    /// ONE SeqLock body — the tick loads Gains once and branches on this field,
    /// so a write can never be observed half-applied against a stale threshold.
    GraspHandMode grasp_hand_mode{GraspHandMode::kContactStop};

    // Trajectory / grasp FSM tuning
    double contact_stop_release_eps{0.005};   ///< Hand contact-stop release hysteresis [rad]
    double contact_stop_lpf_cutoff_hz{20.0};  ///< Bessel LPF cutoff for latched hold [Hz]
    /// Bessel LPF cutoff for the per-axis fingertip force that contact_stop
    /// thresholds [Hz]. Higher than the hold-position cutoff on purpose: a 4th
    /// order Bessel's DC group delay is ~2.11/(2*pi*fc), so the 20 Hz used for
    /// position would delay the freeze by ~17 ms — a third of the 50 ms BT tick
    /// this latch exists to cover. 50 Hz costs ~6.7 ms instead.
    double contact_stop_force_lpf_cutoff_hz{50.0};
    /// Delta-spike guard on the raw force entering that LPF (see
    /// fingertip_force_guard.hpp). Per-axis |Δ| rejection threshold [N] and the
    /// consecutive-hold cap [ticks] that keeps a genuine sustained step from
    /// being rejected forever.
    double contact_stop_force_guard_delta_n{4.0};
    int contact_stop_force_guard_max_hold_ticks{2};
  };

  explicit DemoJointController(std::string_view urdf_path);
  DemoJointController(std::string_view urdf_path, Gains gains);

  [[nodiscard]] ControllerOutput Compute(const ControllerState& state) noexcept override;

  void SetDeviceTarget(int device_idx, std::span<const double> target) noexcept override;

  // V5 (#779): joint goals only. A task goal's x, y, z, r, p, y would be
  // commanded as joint radians; DeliverTargetMessage refuses and counts it.
  // Only the body and the kDemoJointMaxHands hand lanes accept one at all
  // (#715): a goal for a device past the last lane would be written into a
  // target row no trajectory reads, so it is refused and counted instead of
  // being swallowed.
  [[nodiscard]] GoalKinds AcceptedGoalKinds(int device_idx) const noexcept override {
    return {.joint = device_idx >= 0 && device_idx <= kDemoJointMaxHands, .task = false};
  }

  [[nodiscard]] std::string_view Name() const noexcept override { return "DemoJointController"; }

  void TriggerEstop() noexcept override;
  void ClearEstop() noexcept override;
  [[nodiscard]] bool IsEstopped() const noexcept override;
  void SetHandEstop(bool active) noexcept override;

  // ── Phase 4: controller-owned sub/pub lifecycle ─────────────────────────
  CallbackReturn on_configure(const rclcpp_lifecycle::State& prev,
                              rclcpp_lifecycle::LifecycleNode::SharedPtr node,
                              const YAML::Node& yaml) noexcept override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& prev) noexcept override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& prev) noexcept override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& prev) noexcept override;
  void PublishNonRtSnapshot(const rtc::PublishSnapshot& snap) noexcept override;

  // ── Controller registry hooks ────────────────────────────────────────────
  // gains layout: [robot_trajectory_speed, hand_trajectory_speed,
  //                robot_max_traj_velocity, hand_max_traj_velocity,
  //                grasp_contact_threshold, grasp_force_threshold,
  //                grasp_min_fingertips,
  //                grasp_command, grasp_target_force] = 9 values
  void LoadConfig(const YAML::Node& cfg) override;
  void OnDeviceConfigsSet() override;

  [[nodiscard]] CommandType GetCommandType() const noexcept override { return command_type_; }

  /// The optional PD gains of the primary group's servo (`pd_feedforward.kp` /
  /// `.kd`, YAML or runtime parameter, primary-group roster order). Claimed on
  /// the wire only with command_type pd_feedforward and when both lists cover
  /// the group; empty (the default) claims nothing, so the output is unchanged.
  struct PdGains {
    std::array<double, rtc::kMaxDeviceChannels> kp{};
    std::array<double, rtc::kMaxDeviceChannels> kd{};
    int kp_size{0};
    int kd_size{0};
  };

  [[nodiscard]] PdGains GetPdGains() const noexcept { return pd_gains_lock_.Load(); }

  void set_gains(Gains gains) noexcept { gains_lock_.Store(gains); }

  [[nodiscard]] Gains get_gains() const noexcept { return gains_lock_.Load(); }

  // Phase 4c: ControllerOutput::grasp_state / tof_snapshot fields were
  // removed — tests read the post-Compute() staging buffers directly via
  // these accessors (RT-7 safe; no behavior change).
  [[nodiscard]] const ::rtc::grasp::GraspStateData& GetGraspStateForTesting() const noexcept {
    return grasp_state_;
  }

  /// Test-only: the FILTERED contact_stop aggregates. Distinct from
  /// GetGraspStateForTesting(), whose max_force / num_active_contacts stay raw
  /// — only these two drive the freeze decision, so a test that reads the
  /// GraspState cannot tell whether the LPF is wired in at all.
  struct ContactStopAggregates {
    float max_force{0.0F};
    int active_count{0};
  };

  [[nodiscard]] ContactStopAggregates GetContactStopAggregatesForTesting() const noexcept {
    return {contact_stop_max_force_, contact_stop_active_count_};
  }

  /// Test-only: the phase value the non-RT quiet gate would read right now.
  /// Distinct from GetGraspStateForTesting().grasp_phase, which the output fill
  /// writes: a tick that steps the FSM but never mirrors leaves the gate
  /// believing the hand is idle and admits a mode change mid-grasp.
  [[nodiscard]] uint8_t GetGraspPhaseMirrorForTesting() const noexcept {
    return grasp_phase_pub_.load(std::memory_order_acquire);
  }

  /// Test-only: drive the Force-PI FSM the way the grasp_command service would,
  /// without standing up a LifecycleNode. Returns false when no force_pi_grasp
  /// block built a controller. Same shape as SetGraspControllerTypeForTesting —
  /// a test-only door onto existing behaviour, no new production surface.
  bool CommandGraspForTesting(double target_force) {
    if (!grasp_controller_) {
      return false;
    }
    grasp_controller_->CommandGrasp(target_force);
    return true;
  }

  /// Test-only: the activity flag the grasp_command service gates on. The service
  /// itself needs a node and is verified at runtime; this pins the lifecycle
  /// writes that feed it.
  [[nodiscard]] bool IsActiveForTesting() const noexcept {
    return active_.load(std::memory_order_acquire);
  }

  /// Test-only: the set-parameters callback, called directly (#847). Production
  /// reaches it through the on-set hook on_configure registers; the URDF fixtures
  /// have no node, so this is how they assert the inactive gate and the gains a
  /// virtual_tcp_* set stores.
  rcl_interfaces::msg::SetParametersResult OnGainParametersSetForTesting(
      const std::vector<rclcpp::Parameter>& params) noexcept {
    return OnGainParametersSet(params);
  }

  /// Test-only: the latch value the non-RT quiet gate would read right now.
  /// Distinct from observing the freeze in the command: a tick that freezes the
  /// hand but never mirrors the latch leaves the gate believing the hand is
  /// quiet, and the freeze assertions cannot tell those two apart.
  [[nodiscard]] bool GetContactLatchedMirrorForTesting() const noexcept {
    return contact_latched_pub_.load(std::memory_order_acquire);
  }

  /// Test-only: the delta-spike guard's per-tick output — what the force LPF was
  /// fed ([fingertip * 3 + axis]) and whether the raw triplet was held out.
  /// Distinct from both the raw force and the filter output: on a held tick all
  /// three differ, and only this pair says the guard is what changed the input.
  [[nodiscard]] std::span<const float> GetGuardedFingertipForceForTesting() const noexcept {
    return fingertip_force_guarded_;
  }

  [[nodiscard]] bool WasForceGuardRejectedForTesting(std::size_t f) const noexcept {
    return f < force_guard_rejected_.size() && force_guard_rejected_[f] != 0;
  }

  /// Test-only: the per-fingertip force magnitude the Force-PI law is fed. Its
  /// own bank, so it is not the contact_stop aggregate and not the raw
  /// GraspState magnitude — the two independence assertions need a handle that
  /// is neither.
  [[nodiscard]] std::span<const float> GetForcePiFeedForTesting() const noexcept {
    return fingertip_force_mag_filt_grasp_;
  }

  /// Test-only: the body the publish thread would Load right now (#234 P-1).
  /// Distinct from GetGraspStateForTesting(), which returns the RT staging
  /// buffer: a tick that fills the staging buffer but never stores it gets
  /// republished as the *previous* body under the current stamp, and only this
  /// accessor can tell those two apart.
  [[nodiscard]] ::rtc::grasp::GraspStateData GetPublishedGraspStateForTesting() const noexcept {
    return grasp_state_lock_.Load();
  }

  [[nodiscard]] const ::integrated_bringup::ToFSnapshotData& GetToFSnapshotForTesting()
      const noexcept {
    return tof_snapshot_;
  }

  /// Test-only: override the grasp mode that LoadConfig would set from
  /// demo_shared.yaml, so the "none" no-op / contact_stop branches can be
  /// exercised without a full YAML load. Accepts the same whitelisted strings.
  /// Same contract as before the mode moved into Gains — only the storage
  /// changed, so it now read-modify-stores the gains snapshot.
  void SetGraspControllerTypeForTesting(std::string_view type) {
    auto g = gains_lock_.Load();
    g.grasp_hand_mode = ParseGraspHandMode(std::string(type));
    gains_lock_.Store(g);
  }

  /// Test-only: per-finger states as the grasp controller itself holds them.
  /// The point of comparing this against
  /// GetPublishedGraspStateForTesting().finger_stiffness_est is that neither
  /// side alone pins the wiring — under the shipped tuning the estimate sits
  /// at its 1.0 seed, so a hardcoded constant satisfies any assertion made
  /// about the published value on its own (#424).
  [[nodiscard]] std::span<const ::rtc::grasp::FingerState> GetGraspFingerStatesForTesting()
      const noexcept {
    if (!grasp_controller_) {
      return {};
    }
    return grasp_controller_->finger_states();
  }

  /// Test-only: lift the shipped K_est_max pin so the stiffness estimate can
  /// leave its seed. The deployed value equals the seed (#425), which makes
  /// the published mirror a constant and hides a fill that ignores its source.
  /// Read-modify-write so the rest of the configured block survives.
  bool SetGraspKEstMaxForTesting(double k_est_max) {
    if (!grasp_controller_) {
      return false;
    }
    auto p = grasp_controller_->params();
    p.K_est_max = k_est_max;
    grasp_controller_->set_params(p);
    return true;
  }

  /// Test-only: bind the grasp_diag CSV channel from a test-owned
  /// ControllerLogSet. Production binds it in on_configure; the unit fixtures
  /// build the controller through LoadConfig alone, so every log handle stays
  /// unbound and PushGraspDiagLog early-returns. A row-count assertion written
  /// against that state would pass with the push deleted outright — the exact
  /// shape of the #424 fill() mutation that survived its own test.
  void SetGraspDiagLogHandleForTesting(rtc::LogHandle<integrated_bringup::GraspDiagLogPod> h) {
    grasp_diag_log_handle_ = std::move(h);
  }

  /// Test-only: bind the momentum_observer CSV channel from a test-owned
  /// ControllerLogSet. The URDF fixtures stop at SetDeviceNameConfigs, so every
  /// production-bound log handle is unbound and UpdateMomentumObserverChannels
  /// skips the CSV lane; a row assertion written against that state would pass
  /// with the push deleted outright. (The topic lane is guarded separately and
  /// is unaffected by this handle.)
  void SetMomentumObserverLogHandleForTesting(
      rtc::LogHandle<integrated_bringup::MomentumObserverLogPod> h) {
    momentum_observer_log_handle_ = std::move(h);
  }

  /// Test-only: whether on_configure actually built the PayloadEstimate
  /// publisher. That call sits behind `if (momentum_wiring_.enabled())`, and the
  /// disabled side of that branch had no observable at all — the CSV lane is
  /// bound through a different path, so a gate that leaked (publisher created
  /// with the observer off) or over-gated (no publisher with it on) looked
  /// identical from every other fixture. Distinct from
  /// MomentumObserverConfigErrorForTesting(), which reports whether the WIRING
  /// resolved, not whether the lifecycle acted on it (#454, from #135).
  [[nodiscard]] bool HasPayloadEstimatePublisherForTesting() const noexcept {
    return static_cast<bool>(owned_topics_.payload_pub);
  }

  /// Test-only: the configure-time error BuildMomentumObserverWiring raised, or
  /// empty when the wiring resolved (enabled, or deliberately disabled).
  /// on_configure consumes the same string — see OnDeviceConfigsSet.
  [[nodiscard]] const std::string& MomentumObserverConfigErrorForTesting() const {
    return momentum_config_error_;
  }

  /// Test-only: why the hand fingertip FK could not be wired to its device
  /// group or to the arm tip, or empty when it was (or there is no hand model).
  /// on_configure refuses on the same string — see OnDeviceConfigsSet.
  [[nodiscard]] const std::string& HandFkWiringErrorForTesting() const noexcept {
    return hand_fk_wiring_.Error();
  }

  /// Why the arm tip frame is not usable — an arm model whose tip link did not
  /// resolve — or empty when it is (or there is no arm model). on_configure
  /// refuses on it; tests read the reason.
  [[nodiscard]] std::string ArmTipConfigError() const {
    const auto primary = GetPrimaryDeviceName();
    return ArmTipUnresolvedReason(arm_handle_ != nullptr, tip_frame_id_ != 0, primary,
                                  GetDeviceNameConfig(primary));
  }

  /// Why the hand device's sensor_layout cannot be read by this controller's
  /// fixed-stride fingertip parser, or empty when it can (or there is no hand
  /// device or layout). on_configure refuses on it; tests read the reason.
  [[nodiscard]] std::string HandSensorLayoutConfigError() const {
    const auto secondary = GetSecondaryDeviceName();
    return secondary.empty() ? std::string{}
                             : HandSensorLayoutError(GetSensorLayout(secondary), secondary);
  }

  /// Test-only: fingertips carrying a raw sensor lane (gates the ToF snapshot),
  /// separate from the inference-group count reported in GraspState.
  [[nodiscard]] int GetNumSensorFingertipsForTesting() const noexcept {
    return num_sensor_fingertips_;
  }

  /// Test-only: the TF slots on_configure registered, as (parent, child) frame
  /// names in slot order. The slot table is the only place the arm root and the
  /// arm tip are spelled as NAMES — the poses that fill it are resolved by frame
  /// id elsewhere — so a slot labelled after the wrong link publishes a correct
  /// pose under the wrong frame and nothing downstream can tell.
  [[nodiscard]] std::vector<std::pair<std::string, std::string>> TfSlotFramesForTesting() const {
    std::vector<std::pair<std::string, std::string>> out;
    for (std::size_t i = 0; i < static_cast<std::size_t>(owned_topics_.num_tf_slots); ++i) {
      const auto& slot = owned_topics_.tf_slots[i];
      out.emplace_back(slot.parent_frame_id, slot.child_frame_id);
    }
    return out;
  }

  /// Test-only: the reference frame on_configure stamped on the vector payloads
  /// (grasp / payload estimate headers) — the arm root.
  [[nodiscard]] const std::string& OwnedStateFrameIdForTesting() const noexcept {
    return owned_topics_.grasp_msg.header.frame_id;
  }

  /// Test-only: the per-device rosters the closed-chain q_a bridge is wired
  /// from — index = device index (primary, then one per hand lane). A sidecar
  /// closes the whole model, so a two-hand robot's second hand must be here or
  /// its actuated joints are "not in any device" and the loop-consistent
  /// fingertip FK silently falls back to the serial one (#715).
  [[nodiscard]] std::vector<std::vector<std::string>> BridgeDeviceRostersForTesting() const {
    return BridgeDeviceRosters();
  }

  /// Test-only: how many device groups on_configure subscribed a target for.
  /// The `topics:` list is owned in full or the configure is refused (#715) —
  /// a group that is owned but never subscribed is a simulator that never
  /// leaves its first step, with nothing in the log.
  [[nodiscard]] std::size_t OwnedTargetSubscriptionCountForTesting() const noexcept {
    std::size_t n = 0;
    for (const auto& sub : owned_topics_.target_subs) {
      n += sub ? 1U : 0U;
    }
    return n;
  }

 private:
  // ── Phase 1→2 intermediate: parsed sensor data ──────────────────────────
  // Backend = hardware raw, controller = behavior: force/in_contact for
  // grasp detection; tof retained for the ToF publish snapshot. Slot 0
  // (contact_flag) and slots 4..6 (displacement) are no longer consumed
  // by this controller — see Layer D for full backend/controller split.
  struct FingertipSensorData {
    std::array<int32_t, 3> tof{};  ///< ToF distances (publish-only)
    std::array<float, 3> force{};  ///< fx, fy, fz (link frame, N)
    float force_mag{0.0f};         ///< ‖force‖ cached in ReadState (reused by grasp + vtcp)
    float contact_flag{0.0f};      ///< native sigmoid prob (sensor A only)
    bool valid{false};             ///< inference_enable[f] (backend fresh)
    bool in_contact{false};        ///< capability-aware: |F|>force_thresh AND
                                   ///< (sensor A path also requires native
                                   ///< prob > contact_thresh)
  };

  std::array<FingertipSensorData, rtc::kMaxSensorGroups> fingertip_data_{};
  int num_active_fingertips_{0};
  /// Fingertips carrying a raw sensor lane (baro/ToF), derived from
  /// num_sensor_channels / stride.  Separate from num_active_fingertips_
  /// (inference-group count) so a force-only stream (0 sensor channels) does
  /// not publish an all-zero junk ToF snapshot.  Gates the ToF snapshot only.
  int num_sensor_fingertips_{0};
  ::rtc::grasp::GraspStateData grasp_state_{};
  ::integrated_bringup::ToFSnapshotData tof_snapshot_{};

  // ── Phase 2→3 intermediate: computed trajectory results ─────────────────
  struct ComputedTrajectory {
    std::array<double, kMaxDeviceChannels> positions{};
    std::array<double, kMaxDeviceChannels> velocities{};
  };

  ComputedTrajectory robot_computed_{};
  // Per hand lane: [h] belongs to device h + 1 (kDemoJointMaxHands).
  std::array<ComputedTrajectory, kDemoJointMaxHands> hand_computed_{};

  // ── Hand fingertip FK dispatch (serial hand_handle_ ↔ closed_hand_fk_) ────
  // #121: single branch point for closed-chain vs serial hand FK so every call
  // site stays byte-for-byte when closure is absent/inactive. HandFingertipPose
  // returns the pose in the ARM TIP link. (See demo_task_controller.hpp for the
  // contract.)
  [[nodiscard]] bool ComputeHandForwardKinematics(const ControllerState& state) noexcept;
  [[nodiscard]] bool HandFingertipPose(std::size_t f, pinocchio::SE3& out) const noexcept;
  void ConfigureClosedChainHandFk();

  // ── 3-phase pipeline ────────────────────────────────────────────────────
  void ReadState(const ControllerState& state) noexcept;
  /// Advance fingertip `f`'s per-axis force LPF from the raw force ReadState
  /// just parsed, writing fingertip_force_filt_ / fingertip_force_mag_filt_.
  /// The raw triplet passes through the delta-spike guard first, so
  /// fingertip_force_guarded_ / force_guard_rejected_ are refreshed here too.
  void UpdateFingertipForceFilter(std::size_t f,
                                  const FingertipForceGuardConfig& guard_cfg) noexcept;
  /// Config-time (throws): Init every per-fingertip force filter and clear the
  /// derived state. Called from the constructor and from LoadConfig.
  void InitFingertipForceFilters(double cutoff_hz, double grasp_cutoff_hz);
  void ComputeControl(const ControllerState& state, double dt) noexcept;
  /// @brief Make the hold position the hand goal, trajectory and this tick's
  ///        command. Called when the contact latch is dropped without a fresh
  ///        goal (mode-switch closure, hand E-STOP).
  /// @note RT-safe: no allocation; the RT tick is the sole writer of the target.
  void ReseedHandGoalToHold() noexcept;
  // WriteOutput was split into 3 explicit-intent methods. The Compute()
  // dispatcher calls them in this order:
  //   1) WriteJointCommand — wire-bound fields only (devices[i].commands,
  //      num_channels, goal_type, num_devices, command_type, valid). The
  //      DeviceBackend reads ONLY these via WriteCommand().
  //   2) FillLogOutput    — fields the DeviceStateLogPod reads
  //      (goal_positions, trajectory_positions, trajectory_velocities,
  //      actual_task_positions, task_goal_positions) + SeqLock store of
  //      grasp/tof staging buffers.
  //   3) FillPublishOutput — fields the publish snapshot / owned_topics
  //      consumes (target_positions, target_velocities, trajectory_task_*,
  //      arm_tip_pose*, virtual_tcp_pose*, task_link_poses*). Fields shared
  //      with log are filled here too: each consumer's method is self-
  //      contained so the intent of each block is obvious.
  [[nodiscard]] ControllerOutput WriteJointCommand(const ControllerState& state,
                                                   double dt) noexcept;
  void FillLogOutput(const ControllerState& state, ControllerOutput& output, double dt) noexcept;
  void FillPublishOutput(const ControllerState& state, ControllerOutput& output,
                         double dt) noexcept;

  // Sensor-derived grasp aggregates (per-fingertip |F| / contact flags /
  // grasp detection). Sourced from fingertip_data_, which ReadState refreshes
  // every tick including E-STOP — hence shared by ComputeControl and
  // FillEstopPublishState. Contains no control-law output.
  void FillGraspSensorAggregates(const Gains& gains) noexcept;

  // E-STOP counterpart of FillLogOutput's SeqLock store (#234 P-1). The CM
  // stamps every publish snapshot with the current wall clock and the publish
  // thread re-loads whatever the owned SeqLock holds, so an E-STOP tick that
  // stores nothing is republished as fresh-stamp/stale-body — a `valid=1` pull
  // estimate that outlives the loop that produced it. Sensor-derived fields
  // (ReadState refreshed them this tick) stay; every field the control law
  // would have produced is neutralized: the pull estimate runs its E-STOP tick
  // (valid=false + decay) and the Force-PI per-finger diagnostics are cleared.
  // grasp_phase / grasp_target_force are FSM latches, not per-tick derivations,
  // so they are left alone. RT tick path — noexcept, heap-free.
  void FillEstopPublishState(double dt) noexcept;

  // ── Internal state ──────────────────────────────────────────────────────
  rtc::SeqLock<Gains> gains_lock_;
  // Validates one gain list (empty, or one gain >= 0 per primary joint with
  // pd_feedforward) and copies it; returns why it was refused, or nullptr.
  [[nodiscard]] const char* SetPdGainList(const std::vector<double>& v,
                                          std::array<double, rtc::kMaxDeviceChannels>& out,
                                          int& size) const noexcept;
  rtc::SeqLock<PdGains> pd_gains_lock_;

  // SeqLock for the per-device joint target slots. RT thread (Compute) is the
  // SOLE writer of target_seqlock_; off-RT writers hand their goal to the base
  // mailbox via SetDeviceTarget → PushPendingTarget, and the RT drain calls
  // ApplyPendingTarget below. The slot layout and its meaning stay here — the
  // marshal itself is base-owned (#206).
  struct TargetSlot {
    std::array<std::array<double, rtc::kMaxDeviceChannels>, ControllerState::kMaxDevices> targets{};
  };

  static_assert(std::is_trivially_copyable_v<TargetSlot>,
                "TargetSlot must be trivially copyable for SeqLock<TargetSlot>");

  // One drained target → this controller's slot. Called on the RT tick from
  // DrainTargetSlot(), with device_idx and values already bounded by the base.
  // `is_task` is unused: this controller keeps one joint slot per device, and
  // its task ingress is the base default (which forwards to SetDeviceTarget).
  void ApplyPendingTarget(int device_idx, std::span<const double> values,
                          bool is_task) noexcept override;

  rtc::SeqLock<TargetSlot> target_seqlock_;
  // Per-device self-init flags. The arm (device 0) is seeded immediately on the
  // first tick; each hand lane's hold-seed is DEFERRED until ITS device first
  // reports a readable measured state. A single shared flag used to flip true
  // after the arm seed even when the hand was still coming up, leaving
  // targets[1] at its zero init and driving every finger to 0 (ur5e fine / p1b
  // collapse). Split so each hand seed retries each tick until its device is
  // readable — one latch per lane (#715), because a shared hand latch would
  // seed a second hand from zeros the tick the first became readable.
  std::atomic<bool> arm_target_initialized_{false};
  std::array<std::atomic<bool>, kDemoJointMaxHands> hand_target_initialized_{};

  // Base hook — every activation re-arms every self-init path so a re-activated
  // controller holds where the robot actually is, not where it was commanded
  // before the switch. Previously duplicated inside on_activate; centralising it
  // here keeps every controller's reset on one contract (#196 §3).
  void ResetTargetInitialization() noexcept override {
    arm_target_initialized_.store(false, std::memory_order_release);
    for (auto& flag : hand_target_initialized_) {
      flag.store(false, std::memory_order_release);
    }
  }

  // RT-thread-only working copy of the current TargetSlot; ComputeControl /
  // WriteOutput read from this instead of touching target_seqlock_ multiple
  // times per tick. Refreshed by DrainTargetSlot() at the top of Compute().
  TargetSlot current_target_slot_{};

  // RT-thread-only: refresh current_target_slot_ from the SeqLock, drain any
  // off-RT SetDeviceTarget marshal entries, run first-tick self-init.
  void DrainTargetSlot(const ControllerState& state) noexcept;

  // ── rtc_urdf_bridge ────────────────────────────────────────────
  std::string urdf_path_;  // stored from constructor, used in LoadConfig
  std::shared_ptr<rtc_urdf_bridge::PinocchioModelBuilder> builder_;
  std::unique_ptr<rtc_urdf_bridge::RtModelHandle> arm_handle_;
  // The same arm sub-model, kept as a shared_ptr so the momentum observer can
  // build its OWN handle over it (RtModelHandle::GetModel() hands back a
  // reference, not ownership).
  std::shared_ptr<const pinocchio::Model> arm_model_;
  pinocchio::FrameIndex tip_frame_id_{0};
  pinocchio::FrameIndex root_frame_id_{0};
  bool use_root_frame_{false};
  // Whether the primary group's model is a kinematic TREE (`urdf.tree_models`
  // entry named after the device) rather than one serial chain
  // (`urdf.sub_models`). A humanoid upper body driven as one device group is
  // the case: waist + both arms have no single tip. Set in InitArmModel.
  bool arm_model_is_tree_{false};
  // The primary group's root and tip LINK NAMES — the same two links
  // root_frame_id_ / tip_frame_id_ resolve, kept as names for on_configure
  // (TF slot labels, vector-payload frame id). Resolved in OnDeviceConfigsSet.
  // For a tree group the tip is where the hand attaches: the secondary tree's
  // root link.
  std::string arm_root_link_name_;
  std::string arm_tip_link_name_;
  // A tree group whose device joint names do not all resolve on its model.
  // OnDeviceConfigsSet cannot fail a configure by itself, so the error is
  // latched and on_configure refuses (same shape as momentum_config_error_).
  std::string arm_model_config_error_;

  // ── Unified kin&dyn combined-model cache (#174) ──────────────────────────
  // Arm TCP FK comes from the shared combined (arm+hand) model cache, updated
  // once per non-E-STOP tick (replacing the arm-only arm_handle_ FK; arm_handle_
  // retained only for the E-STOP TF path). Joint is FK-only (no Jacobian
  // consumer). The cache wiring — model select, ext→Pinocchio reorder map, per-
  // tick state scatter, arm-TCP FK — is shared with task/wbc via CombinedModelCache.
  CombinedModelCache combined_cache_;
  int full_dof_{0};
  // registered_frames indices for the arm TCP tip / base (< 0 = universe/world).
  // Registered on the combined cache with the ARM sub-model frame ids (frame-id
  // consistency proven by test_wbc_arm_tcp_cache_equivalence).
  int arm_tcp_frame_idx_{-1};
  int arm_base_frame_idx_{-1};

  // Arm base→tip FK computed once per tick in ComputeControl; FillLogOutput /
  // FillPublishOutput reuse this instead of recomputing the full FK pass.
  // Valid only on non-E-STOP ticks — ComputeEstop bypasses ComputeControl and
  // recomputes its own FK, so estop readers must not touch this member.
  pinocchio::SE3 arm_tcp_pose_{pinocchio::SE3::Identity()};
  // ── Hand tree-model for fingertip FK ──────────────────────────────────
  std::unique_ptr<rtc_urdf_bridge::RtModelHandle> hand_handle_;
  static constexpr std::size_t kNumFingertips = 4;
  std::array<pinocchio::FrameIndex, kNumFingertips> fingertip_frame_ids_{};
  pinocchio::FrameIndex hand_root_frame_id_{0};
  bool use_hand_root_frame_{false};
  std::array<Eigen::Vector3d, kNumFingertips> fingertip_positions_{};
  std::array<Eigen::Matrix3d, kNumFingertips> fingertip_rotations_{};
  // Per-tick: did HandFingertipPose produce a real pose for fingertip f this
  // tick? False for a downstream (closed-chain loop) tip until the loop first
  // converges, so FillPublishOutput must not publish the zero-init cache as a
  // valid TF (#125 F1).
  std::array<bool, kNumFingertips> fingertip_pose_valid_{};
  Eigen::VectorXd hand_q_;  // pre-allocated for hand FK
  // #121: closed-chain-consistent hand fingertip FK. Active only for extended-URDF
  // (loop-closure) hands whose fingertips are downstream of a loop-passive joint;
  // otherwise inactive and the serial hand_handle_ path runs byte-for-byte.
  ClosedChainHandFk closed_hand_fk_;
  // Device joint order on hand_handle_, and the constant arm tip → hand root
  // transform the fingertip poses are composed through (support/hand_fk_wiring.hpp).
  // Its Error() is what on_configure refuses on.
  HandFkWiring hand_fk_wiring_;

  // ── Virtual TCP (fingertip-based control point) ───────────────────────
  pinocchio::SE3 vtcp_pose_{pinocchio::SE3::Identity()};  ///< World-frame virtual TCP pose (cached)
  bool vtcp_valid_{false};                                ///< Virtual TCP computed successfully
  std::array<FingertipVtcpInput, kNumFingertips> vtcp_inputs_{};  ///< Pre-allocated

  void UpdateVirtualTcp(const pinocchio::SE3& T_base_tcp, const Gains& gains) noexcept;

  /// Config-time: joint_state_names of every device lane, primary first, one
  /// entry per hand lane (empty when the lane has no group). The q_a bridge
  /// source list of ConfigureClosedChainHandFk.
  [[nodiscard]] std::vector<std::vector<std::string>> BridgeDeviceRosters() const;

  void InitArmModel(const rtc_urdf_bridge::ModelConfig& config);
  void InitHandModel(const rtc_urdf_bridge::ModelConfig& config);

  /// Device group of hand lane `h` (device index h + 1, `topics:` order), or ""
  /// when the config declares no such group. Lane 0 is GetSecondaryDeviceName().
  /// Config-time only — returns a string.
  [[nodiscard]] std::string HandDeviceName(int h) const {
    const auto gi = static_cast<std::size_t>(h) + 1;
    return gi < topic_config_.groups.size() ? topic_config_.groups[gi].first : std::string{};
  }

  /// RT tick: the device of hand lane `h` when this tick carries one and it is
  /// valid, else nullptr. The one definition of "this lane has a device to
  /// drive this tick", shared by the trajectory block, the three output fills
  /// and the E-STOP hold. The lane's F5 gate (hand_readable_[h]) is a separate,
  /// narrower question each site asks itself.
  [[nodiscard]] static const rtc::DeviceState* HandLaneDevice(const ControllerState& state,
                                                              int h) noexcept {
    const auto d = static_cast<std::size_t>(h) + 1;
    if (static_cast<int>(d) >= state.num_devices || !state.devices[d].valid) {
      return nullptr;
    }
    return &state.devices[d];
  }

  /// RT tick: the F5 gate-closed diagnostics (width, holes — #307, #284) for
  /// hand lane H. A template on the lane so each lane owns its RCLCPP_*_THROTTLE
  /// windows — the macro keeps its state at the expansion point, and one shared
  /// expansion would let a hand that is closed every tick consume the window
  /// the other hand's first report needs.
  template <std::size_t H>
  void WarnHandGateClosed(const ControllerState& state) noexcept;

  CommandType command_type_{CommandType::kPosition};

  // ── Trajectory ───────────────────────────────────────────────────────────
  // RT-thread-only flags; SetDeviceTarget marshals through the base mailbox and
  // ApplyPendingTarget flips these when a device-0 / device-(h+1) entry is
  // drained. Hand members are per lane: [h] belongs to device h + 1.
  bool robot_new_target_pending_{false};
  std::array<bool, kDemoJointMaxHands> hand_new_target_pending_{};
  // Templates fixed at compile-time capacity; only the first arm_dof_ /
  // hand_dof_[h] slots are initialised + read at runtime (caller-trim pattern).
  trajectory::JointSpaceTrajectory<kDemoJointMaxArmDof> robot_trajectory_;
  std::array<trajectory::JointSpaceTrajectory<kDemoJointMaxHandDof>, kDemoJointMaxHands>
      hand_trajectory_;
  double robot_trajectory_time_{0.0};
  std::array<double, kDemoJointMaxHands> hand_trajectory_time_{};

  std::array<std::vector<double>, ControllerState::kMaxDevices> device_max_velocity_;
  std::array<std::vector<double>, ControllerState::kMaxDevices> device_position_lower_;
  std::array<std::vector<double>, ControllerState::kMaxDevices> device_position_upper_;

  // ── Grasp controller (force_pi mode) ──────────────────────────────────────
  // The mode itself lives in Gains (see Gains::grasp_hand_mode) — this is the
  // RT-thread-only cache of the value ComputeControl actually branched on this
  // tick, so FillLogOutput can gate the Force-PI diagnostics on it without a
  // second Gains SeqLock copy. Same idiom as arm_readable_ / estop_active_, and
  // the reason is stronger than saving a copy: re-Loading in the output fill
  // would let a mode write that landed mid-tick make the log describe a control
  // law this tick did not run. Written right after ComputeControl's gains load,
  // which Compute() reaches only on non-E-STOP ticks — the same ticks that call
  // the Fill* methods.
  GraspHandMode grasp_hand_mode_cached_{GraspHandMode::kContactStop};
  std::unique_ptr<rtc::grasp::GraspController> grasp_controller_;
  /// Finger index → hand joint indices mapping (ragged; fingers may have
  /// different DoF). finger_joint_map_[f][0 .. finger_dof_[f]) valid for
  /// f < num_grasp_fingers_. Cached from `DemoSharedConfig` in LoadConfig.
  int num_grasp_fingers_{3};
  std::array<int, rtc::grasp::kMaxGraspFingers> finger_dof_{{3, 3, 3}};
  std::array<std::array<int, rtc::grasp::kMaxDoFPerFinger>, rtc::grasp::kMaxGraspFingers>
      finger_joint_map_{{{{0, 1, 2}}, {{3, 4, 5}}, {{6, 7, 8}}}};

  /// contact_stop release-phase gate, per finger: hand-joint index + loosening
  /// sign (+1: angle-increase loosens; -1: angle-decrease loosens).
  /// Cached from `DemoSharedConfig::hand_release_gate` in LoadConfig.
  int num_release_gates_{3};
  std::array<std::size_t, rtc::grasp::kMaxGraspFingers> release_gate_idx_{{1, 4, 7}};
  std::array<int, rtc::grasp::kMaxGraspFingers> release_gate_sign_{{+1, -1, -1}};

  /// contact_stop hold latch (RT-thread-only). Set when contact first engages,
  /// cleared only by the release-phase gate, a hand E-STOP, or the mode-switch
  /// race closure — so the hand keeps its position after contact drops, rather
  /// than snapping back to the trajectory.
  /// @note Contract: a hand E-STOP clears it and re-seeds the hand goal to
  ///       the hold position, so after the clear the hand stays where it was
  ///       held until a fresh goal arrives — never the pre-contact goal. A
  ///       goal that arrives while the hand E-STOP is up and the latch is set
  ///       is replaced by the hold; send it again after the clear.
  /// @note Contract: an arm E-STOP does NOT clear it. The latch outlives the
  ///       stop, so the first tick after the clear still holds, and a mode
  ///       switch that landed during the stop is still closed by the race
  ///       closure (which re-seeds the hand goal off a set latch).
  bool contact_latched_{false};
  /// Non-RT-readable mirror of contact_latched_, stored once per tick by the
  /// grasp block. The parameter callback's quiet gate has to know whether the
  /// hold is engaged before it lets the grasp mode move, and contact_latched_ is
  /// RT-thread-only: a callback that read it directly would be a data race, and
  /// one that assumed instead would open the switch on a held object. Reading a
  /// tick-old value is fine and unavoidable — the callback cannot stop the RT
  /// thread, which is exactly why ComputeControl carries the race closure.
  std::atomic<bool> contact_latched_pub_{false};
  /// Non-RT-readable mirror of grasp_controller_->phase(), stored on EVERY tick.
  /// Same reason as the latch mirror, one step stronger: the quiet gate must not
  /// admit a mode change mid-grasp, and the FSM is mutated by
  /// GraspController::Update() on the RT tick — so reading phase() from the
  /// callback would be a genuine data race on a safety decision. kIdle is 0, so
  /// the zero init is the right answer before the first force_pi tick.
  ///
  /// It used to be stored only inside the force_pi branch, justified by "the value
  /// cannot go stale under another mode: nothing steps the FSM there". The premise
  /// held; the conclusion did not. Nothing steps the FSM under another mode — and
  /// that is exactly the problem, because the switch INTO another mode can land
  /// after a tick has stepped the FSM off Idle: the mirror then froze non-Idle
  /// with nothing left to move it, the gate refused every subsequent switch, and
  /// grasp_command refused RELEASE because the mode was no longer force_pi. The
  /// fix is on both ends — the non-force_pi ticks now Reset() the FSM, and this
  /// mirror is stored unconditionally so it reports that.
  std::atomic<uint8_t> grasp_phase_pub_{0};
  /// Did the Force-PI law actually drive the hand on this tick? RT-thread-only
  /// (written in ComputeControl, read by the grasp_diag push at the tail of
  /// Compute) — no atomic, both ends are the same tick on the same thread.
  /// Cleared at the top of ComputeControl so a tick that early-returns before
  /// the grasp block reports false rather than the previous tick's answer.
  bool grasp_force_pi_ran_{false};
  /// Is this controller Active? Written by on_activate / on_deactivate, read by
  /// the grasp_command service — which outlives deactivation, so without this it
  /// answered "grasp started" for a controller whose ticks had stopped, arming a
  /// request that fired on the next activation.
  std::atomic<bool> active_{false};
  /// Hold target while latched. Refreshed from the LPF output on every tick
  /// that contact is present; frozen once contact drops (no random-walk drift).
  std::array<double, kDemoJointMaxHandDof> hand_hold_position_{};
  /// Bessel LPF over measured hand position; warmed every valid tick, its
  /// output is used as the desired hold position while latched. Init in
  /// LoadConfig (throws); Apply/Reset are noexcept + heap-free (RT-safe).
  rtc::BesselFilterN<kDemoJointMaxHandDof> hand_pos_filter_;

  // ── Fingertip force LPF (contact_stop + force_pi decision variables) ─────
  //
  // One filter PER FINGERTIP rather than a single BesselFilterN<3*N>: an
  // invalid fingertip must not advance its own filter, and Apply() is
  // all-channels-or-nothing. Runs on every tick regardless of
  // grasp_controller_type so the logged column means the same thing in every
  // run.
  //
  // Per-axis, not on |F|: filtering the magnitude lets zero-mean axis noise
  // rectify into a positive bias that walks the aggregate toward the contact
  // threshold with no contact present.
  //
  // TWO BANKS, ONE GUARD. The guard removes wire artefacts (delta spikes,
  // NaN/Inf) — that is a property of the signal source, so both consumers want
  // exactly the same answer and share one instance. The cutoff is a per-consumer
  // tuning axis and is NOT shared: contact_stop is a latch that trades noise for
  // low latency (its freeze delay is hand travel), while force_pi closes a servo
  // loop around a derivative-based slip detector (`df/dt < -df_slip_threshold`
  // is 0.01 N per tick at 500 Hz) and trades latency for noise. Merging the two
  // would force one of them onto the other's operating point.
  std::array<rtc::BesselFilterN<3>, rtc::kMaxSensorGroups> force_lpf_{};
  /// Second bank at the Force-PI cutoff, fed the same guarded triplet, primed
  /// and invalidated on exactly the same ticks as force_lpf_ (one shared
  /// force_lpf_primed_ flag — they only ever differ in cutoff).
  std::array<rtc::BesselFilterN<3>, rtc::kMaxSensorGroups> force_lpf_grasp_{};
  /// False until the next valid sample seeds the corresponding filter. Cleared
  /// whenever a fingertip goes invalid so re-entry seeds to the live force
  /// instead of ramping up from a delay line the world has left behind.
  std::array<bool, rtc::kMaxSensorGroups> force_lpf_primed_{};
  /// Delta-spike guard in front of each filter — the LPF is fed this guard's
  /// output, never the raw triplet. Invalidated together with
  /// force_lpf_primed_ so a dropout does not leave a stale comparison base
  /// that would reject the live force forever.
  std::array<FingertipForceGuard, rtc::kMaxSensorGroups> force_guard_{};
  /// LPF output packed [fingertip * 3 + axis] — contiguous because the CSV POD
  /// fill takes a span. Zero on invalid fingertips, matching raw `ft.force`.
  std::array<float, 3U * static_cast<std::size_t>(rtc::kMaxSensorGroups)> fingertip_force_filt_{};
  /// What the LPF was actually fed, same packing. Equal to the raw triplet on
  /// accepted ticks; the held triplet on rejected ones. CSV-only — no consumer
  /// of this controller's outputs reads it.
  std::array<float, 3U * static_cast<std::size_t>(rtc::kMaxSensorGroups)>
      fingertip_force_guarded_{};
  /// Per-fingertip guard verdict for the current tick (1 = raw was held out).
  std::array<std::uint8_t, rtc::kMaxSensorGroups> force_guard_rejected_{};
  /// ‖filtered force‖ per fingertip [N], contact_stop bank.
  std::array<float, rtc::kMaxSensorGroups> fingertip_force_mag_filt_{};
  /// ‖filtered force‖ per fingertip [N], Force-PI bank. This is what the PI law
  /// servos on — the norm is taken AFTER the per-axis filter, so unlike a filter
  /// applied to |F| it carries no rectification bias.
  std::array<float, rtc::kMaxSensorGroups> fingertip_force_mag_filt_grasp_{};
  /// contact_stop aggregates derived from the FILTERED magnitudes. Kept apart
  /// from grasp_state_.max_force / num_active_contacts, which stay raw so the
  /// published GraspState and its BT consumers see an unchanged contract.
  float contact_stop_max_force_{0.0F};
  int contact_stop_active_count_{0};

  /// Previous grasp phase (for state-transition logging; non-RT critical).
  uint8_t prev_grasp_phase_{0};

  // ── In-plane pull-force estimator (#167) ──────────────────────────────────
  // Configured in LoadConfig from the demo_shared `pull_estimator` block; tip
  // links resolve against the tree-model tip_links order (== fingertip_data_ /
  // fingertip_rotations_ slot order). Disabled (null estimator) without a hand
  // tree-model or when the block is absent. Output rides grasp_state_.pull.
  PullEstimatorWiring pull_wiring_;

  // ── Generalized-momentum observer (#135 Layer 1b) ─────────────────────────
  // Parsed in LoadConfig (the YAML is there) and BUILT in OnDeviceConfigsSet,
  // which is the first point the arm device's joint_state_names exist — the
  // wiring pins that order on its own model handle, so it cannot be built any
  // earlier. Disabled without a `momentum_observer` block. Output is the
  // joint-space residual r; it goes to momentum_observer.csv and, through
  // payload_estimate_lock_ below, to the PayloadEstimate topic (#135 D12).
  MomentumObserverParams momentum_params_;
  MomentumObserverWiring momentum_wiring_;
  /// RT → publish-thread egress for the PayloadEstimate topic (#135 D12).
  /// Written on every enabled tick by UpdateMomentumObserverChannels, read by
  /// PublishNonRtSnapshot. The SAME row the CSV lane pushes, so the file and
  /// the topic cannot report different numbers for one tick.
  rtc::SeqLock<integrated_bringup::MomentumObserverLogPod> payload_estimate_lock_;
  /// Non-empty when BuildMomentumObserverWiring threw in OnDeviceConfigsSet.
  /// That hook cannot propagate — CM calls SetDeviceNameConfigs outside any
  /// try/catch — so the failure is latched here and on_configure turns it into
  /// CallbackReturn::FAILURE. A config error must not degrade to "the observer
  /// quietly did not run".
  std::string momentum_config_error_;

  // ── Logging (throttled — RT-safe by throttle interval) ───────────────────
  // Sub-logger handle cached at construction; bringup_logging.hpp owns the
  // canonical name ("integrated_bringup.demo_joint_controller"). All hot-path log
  // calls must use *_THROTTLE variants with constants from
  // integrated_bringup::logging.
  rclcpp::Logger logger_{integrated_bringup::logging::DemoJointLogger()};
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};

  // ── E-STOP ────────────────────────────────────────────────────────────────
  std::atomic<bool> estopped_{false};
  std::atomic<bool> hand_estopped_{false};
  bool estop_active_{false};

  /// F5 device-readability gate for the arm (device 0), evaluated once at the
  /// top of Compute() so every phase of this tick — ReadState, DrainTargetSlot,
  /// ComputeControl, the three output fills, ComputeEstop — sees one consistent
  /// answer. Same idiom and same reason as estop_active_ above.
  ///
  /// False means device 0 did not report the arm_dof_ channels this controller
  /// reads, so its unreported joints would come back as a finite 0.0 and the
  /// trajectory, the FK and the emitted command would all run at a partially
  /// ZERO configuration. The answer is silence on device 0 (zero-length), NOT
  /// nc0 zeros — see rtc_controller_interface/device_readability.hpp and §3.7 of
  /// rtc_controllers/docs/compliance-conventions.md. The hand (device 1) is
  /// untouched by this flag: it keeps its own state, target and trajectory.
  /// The hand's own width is gated by hand_readable_ below, not by this flag.
  ///
  /// RT-thread-only, like estop_active_ — no synchronisation needed.
  bool arm_readable_{false};

  /// The same F5 gate on each HAND axis (issue #291), one flag per lane
  /// (#715). arm_readable_ is device 0's policy and deliberately does not
  /// silence the hands (§3.7, "secondary passthrough 유지"); hand_readable_[h]
  /// is hand h's answer about ITSELF, and no other lane's. False means device
  /// h + 1 did not report the hand_dof_[h] channels its loops read —
  /// hand_dof_[h] comes from YAML joint_state_names.size() while num_channels
  /// is the wire length, so a start-up mismatch would read the unreported
  /// finger joints as a finite 0 and ramp them origin-ward. The answer is the
  /// same as the arm's: silence that device (zero-length) with the reference
  /// lanes held at the measurement. RT-thread-only.
  std::array<bool, kDemoJointMaxHands> hand_readable_{};

  /// Arm joint position the E-STOP path drives to. Authoritative source is
  /// LoadConfig(cfg["estop"]["arm_safe_position"]); only the first
  /// arm_dof_ slots are read by ComputeEstop. Zero-initialised by default
  /// so unit/integration paths that skip LoadConfig still see a
  /// deterministic value.
  std::array<double, kDemoJointMaxArmDof> safe_position_{};

  // Runtime DoF (resolved by LoadConfig/OnDeviceConfigsSet from YAML +
  // device configs). arm_dof_ has ONE source — the YAML `arm_dof` key, which
  // #340 made required with no fallback. hand_dof_[h] has TWO: that hand
  // group's joint_state_names size when the group declares them (CM's parser
  // treats the key as optional), otherwise the device's own first reported
  // num_channels, filled on the RT path. RT-path loops iterate over these.
  int arm_dof_{0};
  /// arm_dof_ as LoadConfig left it — the gain-list length the parameter callback checks.
  int pd_dof_{0};
  std::array<int, kDemoJointMaxHands> hand_dof_{};
  // Which of hand_dof_[h]'s two sources won (#307). The diagnostic needs it: a
  // shortfall against a DECLARED width is a config mismatch the operator fixes
  // in joint_state_names, while a shortfall against the device's own first
  // report means the backend narrowed mid-session and there is no key to edit.
  // Written off-RT in OnDeviceConfigsSet, read on the RT path — same lifetime
  // and same thread story as hand_dof_ itself.
  std::array<bool, kDemoJointMaxHands> hand_dof_from_config_{};

  // Sensor capability cache — populated in OnDeviceConfigsSet from
  // GetSensorLayout(secondary). RT path (ReadState) reads only these bools,
  // not the optional layout object. Default false ⇒ controllers fall back to
  // |F| > grasp_force_threshold derive when secondary device omits
  // sensor_layout or declares both capabilities false.
  bool has_native_contact_{false};
  bool has_native_displacement_{false};

  [[nodiscard]] ControllerOutput ComputeEstop(const ControllerState& state) noexcept;

  // ── Phase 4: controller-owned topic sub/pub handles ───────────────────
  ControllerTopicHandles owned_topics_;

  // RT compute → publish-thread handoff for controller-owned grasp/tof
  // topics. WriteOutput stores the freshly-computed values here; the publish
  // thread Loads them inside PublishNonRtSnapshot. Replaces the
  // PublishSnapshot::group_commands[gi].{grasp_state,tof_snapshot} slots.
  rtc::SeqLock<::rtc::grasp::GraspStateData> grasp_state_lock_;
  rtc::SeqLock<::integrated_bringup::ToFSnapshotData> tof_snapshot_lock_;

  // ── Phase D (gain→parameter migration): per-controller ROS 2 parameters ──
  //
  // Tunable gains (robot_trajectory_speed, hand_trajectory_speed, grasp_*) are
  // declared as parameters on the controller's own LifecycleNode in
  // on_configure. The set-parameters callback rebuilds a Gains snapshot and
  // stores it via gains_lock_; SeqLock provides RT-safe handoff to the 500 Hz
  // Compute() reader.
  //
  // robot_max_traj_velocity / hand_max_traj_velocity are declared with
  // read_only=true (D-2): startup overrides honoured, runtime `param set`
  // rejected.
  //
  // Force-PI grasp_command rides on a dedicated srv (grasp_command_srv_)
  // because it is a one-shot event, not state.
  void DeclareGainParameters() noexcept;

  // Close open log channels and unbind every typed LogHandle (#238). Called
  // from on_cleanup and from on_configure's failure-rollback paths so a leaked
  // channel never makes the next RegisterLog() return an unbound handle.
  void ResetLogState() noexcept;
  rcl_interfaces::msg::SetParametersResult OnGainParametersSet(
      const std::vector<rclcpp::Parameter>& params) noexcept;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Service<rtc_msgs::srv::GraspCommand>::SharedPtr grasp_command_srv_;

  // ── Phase C (controller-owned CSV logging) ──────────────────────────────
  //
  // Declared via `logs:` section in YAML; each entry maps an rtc_msgs/<*Log>
  // type to a CSV under
  // `<session>/controllers/demo_joint_controller/<instance>.csv`. Push site is
  // *only* inside Compute() (Q-ACTIVITY-GATING) — drain timer runs on a non-RT
  // callback group at 100 ms and writes pending rows.
  //
  // Coexists with the legacy CM-side DataLogger path during Phase C transition
  // (parallel write for byte-comparison); Track R removes the legacy side.
  struct ParsedLogEntry {
    std::string msg_type;
    std::string instance;
  };

  std::vector<ParsedLogEntry> parsed_log_entries_;

  rtc::ControllerLogSet log_set_{"demo_joint_controller"};

  // Lifetime CSV drop count already reported by the drain timer (#234 P-20) —
  // DrainControllerLogs warns once per new burst rather than once per drain.
  std::uint64_t log_drops_reported_{0};
  rtc::LogHandle<integrated_bringup::DeviceStateLogPod> primary_state_log_handle_;
  // One DeviceStateLog per hand lane (`<group>_state`); sensors log lane 0 only.
  std::array<rtc::LogHandle<integrated_bringup::DeviceStateLogPod>, kDemoJointMaxHands>
      hand_state_log_handles_;
  rtc::LogHandle<integrated_bringup::DeviceSensorLogPod> secondary_sensor_log_handle_;
  rtc::LogHandle<integrated_bringup::PullEstimatorLogPod> pull_estimator_log_handle_;
  rtc::LogHandle<integrated_bringup::MomentumObserverLogPod> momentum_observer_log_handle_;
  /// Per-tick Force-PI servo + stiffness-estimator diagnostics (#428).
  /// Bound only when a `force_pi_grasp` block is configured; see
  /// LogRegistrationContext::grasp_diag_enabled for why the gate is the
  /// block and not the current grasp_hand_mode.
  rtc::LogHandle<integrated_bringup::GraspDiagLogPod> grasp_diag_log_handle_;

  // Captured at on_configure for header expansion (not RT).
  std::vector<std::string> primary_joint_names_;
  std::array<std::vector<std::string>, kDemoJointMaxHands> hand_joint_names_;
  std::array<std::vector<std::string>, kDemoJointMaxHands> hand_motor_names_;
  std::vector<std::string> secondary_sensor_names_;
  /// Hand DeviceSensorLayout stride, cached for the CSV header/row writers. 0
  /// on a force-only hand → no barometer/ToF columns at all.
  std::size_t secondary_sensor_values_per_group_{
      integrated_bringup::DeviceSensorLogPod::kSensorValuesPerFingertip};

  rclcpp::CallbackGroup::SharedPtr log_drain_cb_group_;
  rclcpp::TimerBase::SharedPtr log_drain_timer_;

  // Pod fill helpers live in integrated_bringup/logging/pod_fill.hpp (shared by
  // the demo controllers — Phase C).
};

}  // namespace integrated_bringup

#endif  // UR5E_BRINGUP_CONTROLLERS_DEMO_JOINT_CONTROLLER_H_
