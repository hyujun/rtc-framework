#include "integrated_bringup/controllers/demo_wbc_controller.hpp"
#include "integrated_bringup/support/controller_log_registration.hpp"
#include "integrated_bringup/support/model_config_lookup.hpp"
#include "integrated_bringup/support/owned_topics.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace integrated_bringup {

// ── Launch layout profile (issue #350) ────────────────────────────────────
bool DemoWbcController::LayoutProfileDropsMpc(std::string_view profile) noexcept {
  return ::integrated_bringup::LayoutProfileDropsMpc(profile);
}

void DemoWbcController::SetLayoutProfile(std::string_view profile) noexcept {
  layout_profile_drops_mpc_ = LayoutProfileDropsMpc(profile);
  mpc_worker_slots_ = rtc::SelectMpcWorkerSlots(profile);
}

// ── Phase 4: controller-owned topic lifecycle ─────────────────────────────
RTControllerInterface::CallbackReturn DemoWbcController::on_configure(
    const rclcpp_lifecycle::State& prev, rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    const YAML::Node& yaml) noexcept {
  const auto ret = RTControllerInterface::on_configure(prev, node, yaml);
  if (ret != CallbackReturn::SUCCESS) {
    return ret;
  }
  // F-2: surface base_frame ↔ urdf.root_link mismatch detected in
  // OnDeviceConfigsSet. RCLCPP_ERROR was already emitted there; this
  // gate fails the lifecycle transition so the controller never becomes
  // active with a quietly broken SE3 reference frame.
  if (base_frame_mismatch_) {
    RCLCPP_ERROR(logger_, "DemoWbcController on_configure: %s",
                 base_frame_mismatch_detail_.c_str());
    return CallbackReturn::FAILURE;
  }
  // Launch layout profile (issue #350). Node-level, not per-controller: it
  // describes the cset shield this whole process is running under, so it is
  // declared with has_parameter() guarded re-entry like the gains are.
  // Unknown or absent means the historical layout, with the MPC cores
  // reserved — the same thing every launch got before the profile existed.
  SetLayoutProfile(ReadLayoutProfile(*node));
  try {
    CreateOwnedTopics(*this, owned_topics_, kArmAndHandGroups);

    // ── Controller-owned non-RT publisher (no YAML role mapping) ─────────
    // WbcState rides under the secondary device's namespace (e.g.
    // "p1a/wbc_state" for ur5e_p1a, "leap/wbc_state" for iiwa7_leap).
    // Robot-agnostic — derives the prefix from GetSecondaryDeviceName().
    {
      const auto secondary = GetSecondaryDeviceName();
      if (!secondary.empty()) {
        SetupWbcStatePublisher(*this, owned_topics_, secondary + "/wbc_state", secondary);
      }
    }

    mpc_timing_cb_group_ =
        node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Reference frame for the vector payloads (pull estimate force / plane
    // normal / basis). Same arm root the TSID contact geometry is expressed
    // in, read from the system URDF YAML so no robot name appears here
    // (#234 P-5).
    {
      const auto* sys_cfg = GetSystemModelConfig();
      if (sys_cfg != nullptr && !sys_cfg->sub_models.empty()) {
        SetOwnedStateFrameId(owned_topics_, PoseParentFrame(sys_cfg->sub_models.front().root_link));
      }
    }

    // ── kRobotTransforms: register frame slots ─────────────────────────────
    // DemoWbc broadcasts arm tip + 4 fingertip frames + an alpha placeholder.
    // (#123 Phase 2) The fingertip poses are produced by ComputeHandFingertipFk
    // on the publish side — loop-consistent (extended hands, DIP-responsive) or
    // serial tree-model FK — and fed via task_link_poses (kHandTip). This is the
    // observation surface only; the TSID/MPC control model is untouched. The
    // placeholder slot reserves a future alpha frame (D-5) — slot_valid=false,
    // publish path skips it.
    if (owned_topics_.tf_pub) {
      const auto* sys_cfg = GetSystemModelConfig();
      if (sys_cfg && !sys_cfg->sub_models.empty()) {
        const auto& submodel = sys_cfg->sub_models.front();
        AppendArmTipSlot(owned_topics_, PoseParentFrame(submodel.root_link), submodel.tip_link,
                         /*group_idx=*/0);
      }
      // Parent = ARM root (sub_models[0].root_link, e.g. base), NOT the hand tree
      // root: ComputeHandFingertipFk composes each fingertip pose to the arm base
      // frame via the TCP placement and the hand mount, so the published
      // translation is base-relative. Labelling the parent as the hand root
      // (base_adapter / hand_base_link) double-counts the arm reach in RViz.
      if (sys_cfg && !sys_cfg->sub_models.empty()) {
        if (const auto* tm = FindTreeModel(*sys_cfg, GetSecondaryDeviceName())) {
          // Register only as many hand-tip slots as ComputeHandFingertipFk
          // fills (kNumFingertips): extra tip_links would register slots
          // that never receive a pose and silently never broadcast (#125 F4).
          AppendHandTipSlots(owned_topics_, PoseParentFrame(sys_cfg->sub_models.front().root_link),
                             tm->tip_links,
                             /*group_idx=*/0,
                             /*max_tips=*/kNumFingertips);
        }
      }
      AppendCustomPlaceholderSlot(owned_topics_, "base", "wbc_alpha_actual");
    }

    // ── PR2 (U3) Lift: Phase C controller-owned CSV log registration ──────
    // Log instance keys derived from device names so YAML `instance:` values
    // track the active config_variant (robot-agnostic, ARCH-1).
    const auto primary = GetPrimaryDeviceName();
    const auto secondary = GetSecondaryDeviceName();
    const auto primary_state_key = primary + "_state";
    const auto secondary_state_key = secondary.empty() ? std::string{} : secondary + "_state";
    const auto secondary_sensor_key = secondary.empty() ? std::string{} : secondary + "_sensor";
    const std::string wbc_diag_key = "wbc_diag";

    // WBC arm/hand state channels use DeviceWbcLog (superset POD) — role 0 =
    // arm (SE3 task block), role 1 = hand (motor + fingertip-force block).
    // wbc_diag carries the per-tick TSID/QP solution; λ column count = the
    // fixed QP contact dim (clamped to the POD capacity).
    const auto num_contact_vars =
        std::min(static_cast<std::size_t>(std::max(contact_mgr_config_.max_contact_vars, 0)),
                 integrated_bringup::WbcDiagLogPod::kMaxContactVars);

    // An arm model whose tip frame did not resolve. This controller publishes
    // no arm tip pose in that state, but its Cartesian hold seed would be read
    // through pinocchio's universe frame; refused like the other three
    // (support/arm_tip_resolution.hpp).
    if (const std::string arm_tip_error = ArmTipConfigError(); !arm_tip_error.empty()) {
      RCLCPP_ERROR(logger_, "arm tip unresolved: %s", arm_tip_error.c_str());
      return CallbackReturn::FAILURE;
    }

    // A hand sensor_layout whose strides the fixed fingertip parser does not
    // match: every fingertip after the first would be read from its
    // neighbour's slots, finite and labelled correctly (#885).
    if (const std::string layout_error = HandSensorLayoutConfigError(); !layout_error.empty()) {
      RCLCPP_ERROR(logger_, "hand sensor_layout unsupported: %s", layout_error.c_str());
      return CallbackReturn::FAILURE;
    }

    // #779: a root link that is named but not a frame used to fall back to the
    // world in silence; a malformed scene_world would read world goals wrong.
    if (const std::string arm_root_error = ArmRootConfigError(); !arm_root_error.empty()) {
      RCLCPP_ERROR(logger_, "arm root unresolved: %s", arm_root_error.c_str());
      return CallbackReturn::FAILURE;
    }
    if (const std::string frames_error =
            task_target_frames_.Report(arm_handle_ != nullptr, logger_);
        !frames_error.empty()) {
      RCLCPP_ERROR(logger_, "task goal frames: %s", frames_error.c_str());
      return CallbackReturn::FAILURE;
    }

    // The hand fingertip FK could not be tied to its device group or to the arm
    // tip (OnDeviceConfigsSet resolved it): every fingertip pose — and whatever
    // reads one — would be finite and wrong.
    if (!hand_fk_wiring_.Error().empty()) {
      RCLCPP_ERROR(logger_, "hand FK wiring failed: %s", hand_fk_wiring_.Error().c_str());
      return CallbackReturn::FAILURE;
    }

    // ── #135 Layer 1b: consume the observer's configure verdict ──────────
    // The wiring itself is built in OnDeviceConfigsSet (that is where the arm
    // device's joint order first exists, and it has to precede the log
    // registration below, which gates on whether the observer is enabled). That
    // hook cannot fail a configure on its own, so a config error arrives here.
    if (!momentum_config_error_.empty()) {
      RCLCPP_ERROR(logger_, "momentum_observer configuration failed: %s",
                   momentum_config_error_.c_str());
      return CallbackReturn::FAILURE;
    }

    // ── #135 D12: PayloadEstimate topic ──────────────────────────────────
    // Gated on the OBSERVER, not on the payload estimator. The residual half
    // of the message stands on its own, and the shipped config has
    // payload_estimator.enabled: false — a payload-gated publisher would take
    // the residual off the wire along with it. `payload_frame` is left empty
    // unless the estimator actually configured, so a consumer can tell "no
    // estimator" from "estimator held this tick" without reading the reason.
    if (momentum_wiring_.enabled()) {
      SetupPayloadEstimatePublisher(
          *this, owned_topics_, "payload_estimate", primary_joint_names_,
          momentum_wiring_.payload_enabled() ? momentum_params_.payload.frame : std::string{});
    }

    LogRegistrationContext ctx{.logger = logger_, .log_set = log_set_};
    ctx.sensor_logs = {
        {secondary_sensor_key, {secondary_sensor_names_, secondary_sensor_values_per_group_}}};
    ctx.wbc_state_logs = {
        {primary_state_key, {/*role=*/0, primary_joint_names_, {}, {}}},
        {secondary_state_key,
         {/*role=*/1, secondary_joint_names_, secondary_motor_names_, secondary_sensor_names_}},
    };
    ctx.wbc_diag_logs = {{wbc_diag_key, num_contact_vars}};
    ctx.pull_estimator_enabled = pull_wiring_.enabled();
    ctx.pull_estimator_roles = pull_wiring_.roles;
    ctx.momentum_observer_enabled = momentum_wiring_.enabled();
    ctx.momentum_observer_joint_names = primary_joint_names_;

    ctx.session_logging_enabled = SessionLoggingEnabled();
    auto reg = RegisterControllerLogs(parsed_log_entries_, ctx);
    if (reg.status == LogRegistrationStatus::kMissingInstance) {
      ResetLogState();  // roll back channels registered before the missing one (#238)
      return CallbackReturn::FAILURE;
    }
    // LogHandle is a trivially-copyable pointer wrapper — plain assignment.
    if (auto it = reg.handles.wbc_state.find(primary_state_key);
        it != reg.handles.wbc_state.end()) {
      primary_wbc_log_handle_ = it->second;
    }
    if (!secondary_state_key.empty()) {
      if (auto it = reg.handles.wbc_state.find(secondary_state_key);
          it != reg.handles.wbc_state.end()) {
        secondary_wbc_log_handle_ = it->second;
      }
    }
    if (!secondary_sensor_key.empty()) {
      if (auto it = reg.handles.sensor.find(secondary_sensor_key); it != reg.handles.sensor.end()) {
        secondary_sensor_log_handle_ = it->second;
      }
    }
    if (auto it = reg.handles.wbc_diag.find(wbc_diag_key); it != reg.handles.wbc_diag.end()) {
      wbc_diag_log_handle_ = it->second;
    }
    pull_estimator_log_handle_ = reg.handles.pull_estimator;
    momentum_observer_log_handle_ = reg.handles.momentum_observer;
    if (!log_set_.empty() && node) {
      log_drain_cb_group_ =
          node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      log_drain_timer_ = node->create_wall_timer(
          std::chrono::milliseconds(100),
          [this]() { DrainControllerLogs(log_set_, logger_, log_drops_reported_); },
          log_drain_cb_group_);
    }

    // Phase D: declare tunable gains as ROS 2 parameters seeded from
    // gains_lock_ (populated by LoadConfig from YAML), register the
    // set-parameters callback, and create the WBC FSM grasp_command srv.
    DeclareGainParameters();
    param_callback_handle_ =
        node_->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
          return OnGainParametersSet(params);
        });

    // Force-PI grasp_command srv: WBC has no grasp_controller_ — the srv
    // handler updates grasp_cmd_ atomic + gains.grasp_target_force, which
    // the WBC FSM (UpdatePhase) reads to drive kApproach/kRelease.
    grasp_command_srv_ = node_->create_service<rtc_msgs::srv::GraspCommand>(
        "grasp_command", [this](const std::shared_ptr<rtc_msgs::srv::GraspCommand::Request> req,
                                std::shared_ptr<rtc_msgs::srv::GraspCommand::Response> resp) {
          if (estopped_.load(std::memory_order_acquire)) {
            resp->ok = false;
            resp->message = "E-STOP active";
            return;
          }
          using Req = rtc_msgs::srv::GraspCommand::Request;
          if (req->command == Req::GRASP) {
            if (!(req->target_force > 0.0)) {
              resp->ok = false;
              resp->message = "GRASP requires target_force > 0";
              return;
            }
            auto g = gains_lock_.Load();
            g.grasp_target_force = req->target_force;
            gains_lock_.Store(g);
            grasp_cmd_.store(static_cast<int>(Req::GRASP), std::memory_order_release);
            RCLCPP_INFO(logger_, "[grasp_command] GRASP target=%.2fN (WBC FSM kApproach)",
                        req->target_force);
            resp->ok = true;
            resp->message = "grasp started @ " + std::to_string(req->target_force) + " N";
          } else if (req->command == Req::RELEASE) {
            grasp_cmd_.store(static_cast<int>(Req::RELEASE), std::memory_order_release);
            RCLCPP_INFO(logger_, "[grasp_command] RELEASE (WBC FSM kRelease)");
            resp->ok = true;
            resp->message = "release accepted";
          } else {
            resp->ok = false;
            resp->message = "command must be GRASP or RELEASE";
          }
        });

    // Apply the posture arm/hand gain split now that LoadConfig built the
    // PostureTask and OnDeviceConfigsSet built the joint reorder map. No-op
    // when the YAML omits the split (PostureTask::Init's kp/kd then stands).
    ApplyPostureGains();

    // Stage C-2: initialise the CLIK reference generator (registers the
    // se3_tcp tip/base frames on the shared cache + Init's clik_ with the
    // arm/hand v-index sets). Must run here — after LoadConfig (TSID built,
    // frames registered by SE3Task) and OnDeviceConfigsSet (reorder map +
    // frame ids) — and before on_activate spins up the RT loop whose first
    // cache.Update() locks frame registration.
    InitClik();

    // DEC-1 ⓐ: CLIK-QP is the SOLE position backbone (the integrator was
    // removed). A TSID-initialised controller that could not enable CLIK (the
    // dominant cause being a non-reduced nq != nv model; InitClik logs the
    // specific reason) has no position backbone — fail the transition rather
    // than activate a controller that would hold-last forever.
    if (tsid_initialized_ && !clik_enabled_) {
      ResetLogState();  // roll back channels registered above before failing (#238)
      RCLCPP_ERROR(logger_,
                   "DemoWbcController on_configure: CLIK could not be enabled but is the "
                   "required position backbone (see prior error) — refusing to configure.");
      return CallbackReturn::FAILURE;
    }
  } catch (const std::exception& e) {
    ResetLogState();  // don't leave channels registered on a failed configure (#238)
    RCLCPP_ERROR(logger_, "DemoWbcController on_configure failed: %s", e.what());
    return CallbackReturn::FAILURE;
  } catch (...) {
    ResetLogState();
    RCLCPP_ERROR(logger_, "DemoWbcController on_configure failed: unknown");
    return CallbackReturn::FAILURE;
  }
  return CallbackReturn::SUCCESS;
}

void DemoWbcController::ResetLogState() noexcept {
  // Close open channels and return every typed handle to unbound. Without
  // this, a cleanup→configure cycle re-enters RegisterLog() with the old
  // channels still present, so the Q-MSG-3 duplicate guard hands back unbound
  // handles and CSV logging silently dies (#238).
  log_set_.Reset();
  // Reset() destroys every channel's drop counter, so TotalDropCount() restarts
  // at 0; drop the stale high-water mark in lockstep or DrainControllerLogs
  // silently swallows the fresh session's first drop burst (#238).
  log_drops_reported_ = 0;
  primary_wbc_log_handle_ = {};
  secondary_wbc_log_handle_ = {};
  secondary_sensor_log_handle_ = {};
  wbc_diag_log_handle_ = {};
  pull_estimator_log_handle_ = {};
  momentum_observer_log_handle_ = {};
}

RTControllerInterface::CallbackReturn DemoWbcController::on_activate(
    const rclcpp_lifecycle::State& prev) noexcept {
  // Launch-profile gate (issue #350). MUST stay the first statement: on a
  // failed on_activate the controller manager leaves the previous controller
  // active and never calls on_deactivate for this one, so anything that runs
  // before a FAILURE leaks half-activated — publishers enabled on a controller
  // that is not, in fact, active. (The later refusals come from
  // SpawnMpcThreadIfNeeded — a multi-threaded solver the profile cannot host,
  // a spawn that threw, or an earlier refusal still latched; they need the
  // factory and the MPC thread to decide, so that path undoes the owned-topic
  // activation itself. The rest of what runs before it is idempotent or
  // latched once per lifetime.)
  //
  // Refusing is the safe direction. Under a profile that dropped the MPC cores
  // the cset shield has already handed them back to the system cpuset;
  // spawning the MPC thread anyway puts SCHED_FIFO 60 on a core shared with
  // arbitrary user work, which is worse than not running MPC at all. The
  // remedy is in the message because the two ways out are opposite (relaunch
  // without the opt-out, or use a TSID-only config).
  if (mpc_enabled_ && layout_profile_drops_mpc_) {
    RCLCPP_ERROR(logger_,
                 "DemoWbcController on_activate refused: this launch ran with layout profile "
                 "'%s' (enable_mpc:=false), which returned the MPC cores to the system cpuset, "
                 "but this controller's config has mpc.enabled: true. Activating would spawn "
                 "mpc_main (SCHED_FIFO) onto a core the CPU shield no longer protects. "
                 "Relaunch without enable_mpc:=false, or activate a controller whose config "
                 "sets mpc.enabled: false.",
                 std::string(kMpcOffLayoutProfile).c_str());
    return CallbackReturn::FAILURE;
  }

  ActivateOwnedTopics(prev, owned_topics_);

  // Pull-estimator latches (grasp edge, contact/touch hysteresis, filter tail,
  // baseline) are otherwise only cleared at configure, so a deactivate/activate
  // cycle — or the E-STOP path, which early-returns before the estimator tick —
  // would resume mid-grasp state against a possibly different object.
  ResetPullEstimatorRtState(pull_wiring_);
  // Same argument for the momentum observer: its integrator, momentum reference
  // and residual are per-tick latches. Resuming across a gap without dropping
  // them bills the momentum change accumulated while nothing was ticking as an
  // external torque — the residual would report a load that never existed and
  // then decay over ~1/K_I, which reads exactly like a real transient.
  ResetMomentumObserverRtState(momentum_wiring_);

  // MPC tick-timing CSV + 1 Hz aux timer: one-shot setup per controller
  // lifetime (gated on mpc_timing_initialized_). Re-activation after a
  // deactivate must NOT re-Open the CSV (refused while it is still open, #932)
  // or re-register the timer (executor churn).
  if (mpc_enabled_ && !mpc_timing_initialized_) {
    // Not with session logging off (the manager's enable_logging); Log() on a
    // closed logger is a no-op.
    if (SessionLoggingEnabled()) {
      if (!mpc_timing_logger_.Open()) {
        RCLCPP_WARN(logger_, "MpcTimingLogger::Open() failed — MPC timing CSV disabled");
      } else {
        RCLCPP_INFO(logger_, "MPC tick-timing CSV: %s", mpc_timing_logger_.Path().c_str());
      }
    }
    auto node = get_lifecycle_node();
    if (node && mpc_timing_cb_group_) {
      mpc_timing_timer_ = node->create_wall_timer(
          std::chrono::seconds(1), [this]() { LogMpcSolveTimingTick(); }, mpc_timing_cb_group_);
    }
    mpc_timing_initialized_ = true;
  }

  // Spawn the MPC thread on the aux thread (heap-allocating; must not run on
  // the RT path). Idempotent — re-activation reuses the existing thread.
  // Trajectory / FSM / target-slot init happens lazily in Compute() via
  // DrainTargetSlot's first-tick path (needs the current device state).
  if (!SpawnMpcThreadIfNeeded()) {
    // A refused parallel solver configuration or a spawn that threw (logged at
    // the refusal). Undo the one step above that outlives a FAILURE, the
    // owned-topic activation.
    DeactivateOwnedTopics(prev, owned_topics_);
    return CallbackReturn::FAILURE;
  }

  // Base bumps the activation generation + calls ResetTargetInitialization().
  const auto rc = RTControllerInterface::on_activate(prev);

  // Resume the MPC solve loop if the thread has already been spawned.
  if (mpc_thread_) {
    mpc_thread_->Resume();
  }

  return rc;
}

RTControllerInterface::CallbackReturn DemoWbcController::on_deactivate(
    const rclcpp_lifecycle::State& prev) noexcept {
  // Pause the MPC solve loop so it stops burning CPU while this controller
  // is inactive. The timing logger / timer keep running — the MPCThread
  // TimingProducer drain naturally yields zero rows while paused, and the
  // aggregate stats are skipped via the mpc_manager_.Enabled() guard at
  // the top of LogMpcSolveTimingTick.
  if (mpc_thread_) {
    mpc_thread_->Pause();
  }
  DeactivateOwnedTopics(prev, owned_topics_);
  log_set_.DrainAll();  // flush in-flight log SPSC residue
  return CallbackReturn::SUCCESS;
}

RTControllerInterface::CallbackReturn DemoWbcController::on_cleanup(
    const rclcpp_lifecycle::State& prev) noexcept {
  mpc_timing_timer_.reset();
  mpc_timing_cb_group_.reset();
  mpc_timing_initialized_ = false;
  mpc_timing_tick_ = 0;
  log_drain_timer_.reset();
  log_drain_cb_group_.reset();
  // Close log channels + unbind handles so a re-configure re-registers cleanly
  // instead of hitting the Q-MSG-3 duplicate guard (#238). Order: after the
  // drain timer is torn down, so no drain runs concurrently with Reset().
  ResetLogState();
  joint_limit_constraint_ = nullptr;
  tsid_joint_limit_margin_ = -1.0;
  ResetOwnedTopics(owned_topics_);
  grasp_command_srv_.reset();
  param_callback_handle_.reset();
  return RTControllerInterface::on_cleanup(prev);
}

// ── Phase D: gain → ROS 2 parameter declaration & callback ────────────────
//
// Mirrors DemoTask/DemoJoint Phase D pattern but with WBC-specific keys:
// arm_*/hand_* trajectory, TSID weights, MPC runtime gates. mpc_enable and
// riccati_gain_scale are forwarded into mpc_manager_ at set time so they
// take effect immediately (no controller restart required).

}  // namespace integrated_bringup
