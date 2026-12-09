// ── mujoco_sim_loop.cpp ────────────────────────────────────────────────────────
// Physics helpers (ReadState, PreparePhysicsStep, RTF, etc.) and the
// synchronous simulation loop (SimLoop).
// Multi-group: iterates over robot groups for command/state/actuator ops.
// ──────────────────────────────────────────────────────────────────────────────
#include "rtc_mujoco_sim/mujoco_simulator.hpp"
#include <rtc_base/threading/thread_utils.hpp>
#include <rtc_base/tracing/trace_scope.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include <utility>

namespace rtc {

// ── Private helpers ────────────────────────────────────────────────────────────

void MuJoCoSimulator::ApplyCommand() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ApplyCommand");
  if (!model_) {
    return;
  }
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (!g->cmd_pending.load(std::memory_order_acquire))
      continue;

    std::lock_guard lock(g->cmd_mutex);
    const JointControlMode mode = g->control_mode.load(std::memory_order_relaxed);
    const auto ncj = static_cast<std::size_t>(g->num_command_joints);

    for (std::size_t i = 0; i < ncj; ++i) {
      if (i < g->pending_cmd.size() && i < g->actuator_indices.size()) {
        data_->ctrl[g->actuator_indices[i]] = g->pending_cmd[i];
      }
    }

    // Feedforward torque: inject in kPdFeedforward, otherwise zero the group's
    // dofs every tick. mj_step never auto-clears qfrc_applied, so a stale tau_ff
    // would keep being integrated after a mode switch (impulse with n_substeps>1).
    for (std::size_t i = 0; i < ncj; ++i) {
      if (i >= g->qvel_indices.size())
        break;
      const int dof = g->qvel_indices[i];
      data_->qfrc_applied[dof] =
          (mode == JointControlMode::kPdFeedforward && i < g->pending_feedforward.size())
              ? g->pending_feedforward[i]
              : 0.0;
    }

    // The servo's velocity target, for PreparePhysicsStep to install. A command
    // without one (or in another mode) leaves 0.
    for (std::size_t i = 0; i < ncj && i < g->servo_velocities.size(); ++i) {
      g->servo_velocities[i] =
          (mode == JointControlMode::kPdFeedforward && i < g->pending_velocities.size())
              ? g->pending_velocities[i]
              : 0.0;
    }

    // Runtime PD gains: stage→gainprm_yaml here (SimLoop-only) and flag a
    // re-apply so this same tick's PreparePhysicsStep pushes them into mjModel.
    if (g->staged_has_gains) {
      for (std::size_t i = 0; i < ncj; ++i) {
        if (i < g->staged_kp.size() && i < g->gainprm_yaml.size())
          g->gainprm_yaml[i] = g->staged_kp[i];
        if (i < g->staged_kd.size() && i < g->biasprm2_yaml.size())
          g->biasprm2_yaml[i] = -g->staged_kd[i];
      }
      g->gains_overridden = true;
      g->staged_has_gains = false;
      g->control_mode_pending.store(true, std::memory_order_release);
    }

    g->cmd_pending.store(false, std::memory_order_release);
  }
}

void MuJoCoSimulator::ReadState() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ReadState");
  if (!model_ || !data_) {
    return;
  }
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    std::lock_guard lock(g->state_mutex);
    for (std::size_t i = 0; i < static_cast<std::size_t>(g->num_state_joints); ++i) {
      g->positions[i] = data_->qpos[g->state_qpos_indices[i]];
      g->velocities[i] = data_->qvel[g->state_qvel_indices[i]];
      // Total joint generalized force = actuator (PD) + applied (feedforward)
      // + gravity compensation. qfrc_applied is solely our pd_feedforward
      // injection (external Cartesian perturbation uses xfrc_applied), so it is
      // 0 in position/torque modes.
      //
      // The gravcomp term is load-bearing in kPosition: body_gravcomp=1 routes
      // the gravity-holding force out of qfrc_actuator into MuJoCo's passive
      // breakdown, so summing only actuator+applied reported "what the PD added
      // on top of an already-cancelled gravity" — not what hardware reports.
      // DeviceState::efforts is joint torque and must carry every generalized
      // force acting on the joint (rtc_base types.hpp: "torques for robot arm").
      //
      // Summed unconditionally, no mode branch: with gravcomp OFF (kTorque /
      // kPdFeedforward) MuJoCo *writes* qfrc_gravcomp as zero rather than
      // leaving it stale — verified on 3.7.0 by poisoning the array and watching
      // mj_forward/mj_step wipe it even with ngravcomp==0. A branch would also
      // be wrong for mixed scenes, where only the position-mode group's dofs are
      // filled. Only the gravcomp field is added, never qfrc_passive as a whole:
      // that also carries spring/damper/fluid (1.5 N.m of joint damping on iiwa7
      // at qvel=0.5), which is this model's friction and belongs in the
      // observer's residual, not in the torque lane (#447).
      const int dof = g->state_qvel_indices[i];
      g->efforts[i] =
          data_->qfrc_actuator[dof] + data_->qfrc_applied[dof] + data_->qfrc_gravcomp[dof];
    }
  }
}

void MuJoCoSimulator::ReadSensors() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ReadSensors");
  if (!model_ || !data_ || model_->nsensor <= 0) {
    return;
  }
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (g->sensor_infos.empty())
      continue;
    std::size_t offset = 0;
    for (const auto& si : g->sensor_infos) {
      for (int d = 0; d < si.dim; ++d) {
        g->sensor_buffer[offset++] = data_->sensordata[si.adr + d];
      }
    }
    // tick_mean: the IMU entries become the mean between the last two
    // snapshots, when a fresh pair exists; otherwise they stay sensordata. A
    // ball reset or an object refresh at the loop top runs mj_forward between
    // the snapshot and here: the mean still describes the step (the snapshot
    // was taken before it), and only sensordata moved to the step's end.
    if (g->imu_rate_fresh && g->imu_rate_snapshots >= 2) {
      for (std::size_t c = 0; c < g->imu_rate_channels.size(); ++c) {
        const auto& ch = g->imu_rate_channels[c];
        double v[3];
        const bool ok = ch.gyro ? TickMeanGyro(g->imu_rate_prev[c], g->imu_rate_cur[c], v)
                                : TickMeanAccel(g->imu_rate_prev[c], g->imu_rate_cur[c],
                                                model_->opt.gravity, v);
        if (!ok)
          continue;
        for (int a = 0; a < 3; ++a) {
          // MuJoCo's cutoff for a real-valued sensor: |x| <= cutoff.
          if (ch.cutoff > 0.0)
            v[a] = std::clamp(v[a], -ch.cutoff, ch.cutoff);
          g->sensor_buffer[ch.offset + static_cast<std::size_t>(a)] = v[a];
        }
      }
    }
    g->imu_rate_fresh = false;
    // On the exported copy only, every step (the publish decimation is
    // applied later, at the callback), so one step is one noise sample.
    if (g->imu_noise_enabled) {
      for (std::size_t c = 0; c < g->imu_noise_offsets.size(); ++c) {
        g->imu_noise.Apply(c, g->sensor_buffer.data() + g->imu_noise_offsets[c]);
      }
    }
  }
}

void MuJoCoSimulator::SnapshotImuSites() noexcept {
  if (!model_ || !data_)
    return;
  // RK4 reruns the forward pass for its stages, so after mj_step the
  // kinematics are a stage's, not the instant sensordata describes.
  const bool stage_kinematics = model_->opt.integrator == mjINT_RK4;
  const mjtNum* gravity = model_->opt.gravity;
  for (auto& g : groups_) {
    if (g->imu_rate_channels.empty())
      continue;
    if (stage_kinematics) {
      g->imu_rate_snapshots = 0;
      g->imu_rate_fresh = false;
      continue;
    }
    // A velocity change across a gravity switch is not one specific force:
    // start the pair again.
    if (!std::equal(g->imu_rate_gravity.begin(), g->imu_rate_gravity.end(), gravity)) {
      std::copy_n(gravity, 3, g->imu_rate_gravity.begin());
      g->imu_rate_snapshots = 0;
    }
    // Swap, not copy: the buffers keep their storage on the sim step.
    std::swap(g->imu_rate_prev, g->imu_rate_cur);
    for (std::size_t c = 0; c < g->imu_rate_channels.size(); ++c) {
      const int site = g->imu_rate_channels[c].site;
      ImuSiteSnapshot& s = g->imu_rate_cur[c];
      std::copy_n(data_->site_xmat + 9 * site, 9, s.rot.begin());
      // [angular; linear] at the site origin, world-oriented (flg_local 0):
      // from the forward pass of the last mj_step, as sensordata is.
      mjtNum vel6[6];
      mj_objectVelocity(model_, data_, mjOBJ_SITE, site, vel6, 0);
      std::copy_n(vel6 + 3, 3, s.vel.begin());
      s.time = data_->time;
    }
    if (g->imu_rate_snapshots < 2)
      ++g->imu_rate_snapshots;
    g->imu_rate_fresh = true;
  }
}

void MuJoCoSimulator::InvokeSensorCallback() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::InvokeSensorCallback");
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (g->sensor_infos.empty() || !g->sensor_cb)
      continue;
    if (!PublishesOnStep(g->state_publish_divisor, publish_step_))
      continue;
    g->sensor_cb(g->sensor_infos, g->sensor_buffer);
  }
}

namespace {

// MJCF <contact> sensor data layout (data="found force torque dist pos normal
// tangent", num=1, reduce="netforce" → mjModel.sensor_dim==17). Offsets index
// into mjData.sensordata starting at mjModel.sensor_adr[sensor_id].
constexpr int kContactSensorFoundOffset = 0;
constexpr int kContactSensorForceOffset = 1;   // force[3]
constexpr int kContactSensorTorqueOffset = 4;  // torque[3] (about contact point)
constexpr int kContactSensorDistOffset = 7;
constexpr int kContactSensorPosOffset = 8;  // pos[3] (contact point in world)
constexpr int kRotationMatrixStride = 9;    // mjData.xmat / site_xmat (row-major 3x3)
constexpr int kSitePosStride = 3;           // mjData.site_xpos per site
constexpr int kBodyPosStride = 3;           // mjData.xpos per body

// Apply transpose of body rotation matrix R_WB (row-major 9 elements) to a
// world vector — produces the vector expressed in the body frame.
// v_B = R_WB^T * v_W. noexcept, heap-free.
inline void WorldVecToBody(const mjtNum* rwb_rowmajor, const std::array<double, 3>& v_world,
                           std::array<double, 3>& v_body) noexcept {
  v_body[0] =
      rwb_rowmajor[0] * v_world[0] + rwb_rowmajor[3] * v_world[1] + rwb_rowmajor[6] * v_world[2];
  v_body[1] =
      rwb_rowmajor[1] * v_world[0] + rwb_rowmajor[4] * v_world[1] + rwb_rowmajor[7] * v_world[2];
  v_body[2] =
      rwb_rowmajor[2] * v_world[0] + rwb_rowmajor[5] * v_world[1] + rwb_rowmajor[8] * v_world[2];
}

inline std::array<double, 3> Cross3(const std::array<double, 3>& lhs,
                                    const std::array<double, 3>& rhs) noexcept {
  return {lhs[1] * rhs[2] - lhs[2] * rhs[1], lhs[2] * rhs[0] - lhs[0] * rhs[2],
          lhs[0] * rhs[1] - lhs[1] * rhs[0]};
}

}  // namespace

// Read mjData.sensordata for each registered contact sensor, shift the torque
// from the reported contact point to the ft_site origin, then express both
// vectors in the ft_site's body frame. Heap-free, noexcept.
void MuJoCoSimulator::ReadContactWrenches() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ReadContactWrenches");
  if (!model_ || !data_)
    return;
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (g->contact_wrench_infos.empty())
      continue;
    for (std::size_t i = 0; i < g->contact_wrench_infos.size(); ++i) {
      const auto& info = g->contact_wrench_infos[i];
      auto& sample = g->contact_wrench_buffer[i];

      const mjtNum* sensor_data = data_->sensordata + info.sensor_adr;
      const bool found = sensor_data[kContactSensorFoundOffset] > 0.0;
      sample.found = found;
      if (!found) {
        sample.force.fill(0.0);
        sample.torque.fill(0.0);
        sample.point_world.fill(0.0);
        sample.dist = 0.0;
        continue;
      }

      // SIGN — link-on-environment, passed through unchanged.
      //
      // MuJoCo's netforce contact sensor reports the world-frame wrench in the
      // "geom1-on-environment" convention: the force/torque that geom1 applies
      // to whatever it touches. The MJCF selects geom1 by body (`body1="..."`
      // on the <contact> sensor), and that body is the fingertip, so the raw
      // sensordata is ALREADY fingertip-on-environment — which is the
      // convention this lane publishes. Hence no negation here.
      //
      // That is deliberate and it is the repo-wide convention, not a local
      // choice: rtc_msgs/FingertipSensor.f is finger-on-object, and
      // rtc::grasp::PullContactConfig::force_sign defaults to +1 because of it.
      // This lane used to negate into the ROS "environment-on-link" reading,
      // which made the simulator the one publisher in the repo disagreeing with
      // its own consumers — every sim profile then had to undo it downstream,
      // and ur5e_p1b (whose demo_shared.yaml keeps the +1 default because the
      // real 1b firmware is finger-on-object) silently did not, gating every
      // contact out of the pull estimate.
      //
      // Do NOT reintroduce a sign knob here. force_sign is the designated
      // conversion point; a second one on the publisher side makes "both
      // flipped" indistinguishable from "neither flipped".
      const std::array<double, 3> f_w = {
          static_cast<double>(sensor_data[kContactSensorForceOffset + 0]),
          static_cast<double>(sensor_data[kContactSensorForceOffset + 1]),
          static_cast<double>(sensor_data[kContactSensorForceOffset + 2])};
      const std::array<double, 3> tau_pc_w = {
          static_cast<double>(sensor_data[kContactSensorTorqueOffset + 0]),
          static_cast<double>(sensor_data[kContactSensorTorqueOffset + 1]),
          static_cast<double>(sensor_data[kContactSensorTorqueOffset + 2])};
      sample.dist = static_cast<double>(sensor_data[kContactSensorDistOffset]);
      sample.point_world[0] = static_cast<double>(sensor_data[kContactSensorPosOffset + 0]);
      sample.point_world[1] = static_cast<double>(sensor_data[kContactSensorPosOffset + 1]);
      sample.point_world[2] = static_cast<double>(sensor_data[kContactSensorPosOffset + 2]);

      // Torque shift to ft_site origin: τ_link_world = τ_pc + (p_c − p_L) × f_W.
      const mjtNum* p_link_w =
          data_->site_xpos + (static_cast<std::ptrdiff_t>(kSitePosStride) * info.ft_site_id);
      const std::array<double, 3> r_w = {sample.point_world[0] - static_cast<double>(p_link_w[0]),
                                         sample.point_world[1] - static_cast<double>(p_link_w[1]),
                                         sample.point_world[2] - static_cast<double>(p_link_w[2])};
      const auto r_cross_f = Cross3(r_w, f_w);
      const std::array<double, 3> tau_link_w = {
          tau_pc_w[0] + r_cross_f[0], tau_pc_w[1] + r_cross_f[1], tau_pc_w[2] + r_cross_f[2]};

      // Transform world-frame vectors into the configured reference frame:
      // the ft_site's owning body, or the site itself. Both arrays are
      // row-major 3x3 with the same stride, so only the base pointer and the
      // index differ — see ContactWrenchConfig::reference_frame for why the
      // choice matters even though the two coincide when the site carries no
      // quat.
      const mjtNum* rwb =
          info.use_site_frame
              ? data_->site_xmat +
                    (static_cast<std::ptrdiff_t>(kRotationMatrixStride) * info.ft_site_id)
              : data_->xmat + (static_cast<std::ptrdiff_t>(kRotationMatrixStride) * info.body_id);
      WorldVecToBody(rwb, f_w, sample.force);
      WorldVecToBody(rwb, tau_link_w, sample.torque);
    }
  }
}

void MuJoCoSimulator::ReadObjectStates() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ReadObjectStates");
  if (!model_ || !data_ || object_state_infos_.empty()) {
    return;
  }

  // Reference frame pose. Read once per tick rather than per object: it is the
  // same body for every entry, and on the common world-referenced path it is
  // the identity that mju_* still has to be fed.
  const mjtNum* p_ref_w =
      data_->xpos + (static_cast<std::ptrdiff_t>(kBodyPosStride) * object_state_ref_body_);
  const mjtNum* rot_ref_w =
      data_->xmat + (static_cast<std::ptrdiff_t>(kRotationMatrixStride) * object_state_ref_body_);

  for (std::size_t i = 0; i < object_state_infos_.size(); ++i) {
    const auto& info = object_state_infos_[i];
    auto& sample = object_state_buffer_[i];

    // Parked pool candidates and a parked projectile ball are compiled into
    // the model but sit at their park position out of collision. Re-checked
    // every tick because the 'o' key moves which candidate is active and
    // launch/reset toggle the ball — see ObjectStateConfig.
    const bool parked_ball = info.body_id == projectile_ball_body_id_ && !projectile_ball_active_;
    if (parked_ball || object_pool_.IsParkedBody(info.body_id)) {
      sample.active = false;
      continue;
    }
    sample.active = true;

    const mjtNum* p_obj_w =
        data_->xpos + (static_cast<std::ptrdiff_t>(kBodyPosStride) * info.body_id);
    const mjtNum* rot_obj_w =
        data_->xmat + (static_cast<std::ptrdiff_t>(kRotationMatrixStride) * info.body_id);

    // p_rel = R_ref^T (p_obj - p_ref)
    const std::array<double, 3> delta_w = {static_cast<double>(p_obj_w[0] - p_ref_w[0]),
                                           static_cast<double>(p_obj_w[1] - p_ref_w[1]),
                                           static_cast<double>(p_obj_w[2] - p_ref_w[2])};
    WorldVecToBody(rot_ref_w, delta_w, sample.position);

    // R_rel = R_ref^T R_obj, then to a quaternion. mju_mulMatTMat is the
    // transpose-on-the-left product, which is exactly R_ref^T R_obj — writing
    // it as an explicit transpose plus mju_mulMatMat would allocate a scratch
    // for the transpose and give the same numbers.
    std::array<mjtNum, kRotationMatrixStride> rot_rel{};
    mju_mulMatTMat(rot_rel.data(), rot_ref_w, rot_obj_w, 3, 3, 3);

    std::array<mjtNum, 4> quat{};
    mju_mat2Quat(quat.data(), rot_rel.data());
    // MuJoCo quaternions are (w, x, y, z) and stay in that order here; the
    // (x, y, z, w) swap ROS needs happens at the publish boundary, so the
    // simulator side never carries two conventions at once.
    sample.quat = {static_cast<double>(quat[0]), static_cast<double>(quat[1]),
                   static_cast<double>(quat[2]), static_cast<double>(quat[3])};
  }
}

void MuJoCoSimulator::InvokeObjectStateCallback() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::InvokeObjectStateCallback");
  if (object_state_infos_.empty() || !object_state_cb_) {
    return;
  }
  if (!PublishesOnStep(cfg_.object_state.publish_divisor, publish_step_)) {
    return;
  }
  object_state_cb_(object_state_infos_, object_state_buffer_);
}

void MuJoCoSimulator::ReadProjectileBallState() noexcept {
  if (projectile_ball_body_id_ < 0 || projectile_ball_qpos_adr_ < 0 ||
      projectile_ball_qvel_adr_ < 0) {
    projectile_ball_sample_.active = false;
    return;
  }
  projectile_ball_sample_.active = projectile_ball_active_;
  // Freejoint qvel: linear part is world frame, angular part is body frame.
  // Publish both in world frame so the twist matches header.frame_id.
  mjtNum angular_world[3];
  mju_rotVecQuat(angular_world, data_->qvel + projectile_ball_qvel_adr_ + 3,
                 data_->qpos + projectile_ball_qpos_adr_ + 3);
  for (int i = 0; i < 3; ++i) {
    projectile_ball_sample_.position[static_cast<std::size_t>(i)] =
        static_cast<double>(data_->qpos[projectile_ball_qpos_adr_ + i]);
    projectile_ball_sample_.linear_velocity[static_cast<std::size_t>(i)] =
        static_cast<double>(data_->qvel[projectile_ball_qvel_adr_ + i]);
    projectile_ball_sample_.angular_velocity[static_cast<std::size_t>(i)] =
        static_cast<double>(angular_world[i]);
  }
  for (int i = 0; i < 4; ++i) {
    projectile_ball_sample_.orientation[static_cast<std::size_t>(i)] =
        static_cast<double>(data_->qpos[projectile_ball_qpos_adr_ + 3 + i]);
  }
  projectile_ball_sample_.sim_time_sec = data_->time;
  projectile_ball_sample_.stamp_steady_ns = 0;
  if (projectile_ball_active_) {
    // Throttle and anchor members are owned by this (physics) thread; the
    // callback that consumes the sample runs on it too.
    const std::int64_t now_ns = SteadyNowNs();
    if (throttle_rtf_ != projectile_ball_stamp_anchor_rtf_) {
      // max_rtf changed mid-flight: the axis rate changes, so restart it here.
      projectile_ball_stamp_anchor_wall_ns_ = now_ns;
      projectile_ball_stamp_anchor_sim_sec_ = data_->time;
      projectile_ball_stamp_anchor_rtf_ = throttle_rtf_;
    }
    projectile_ball_sample_.stamp_steady_ns =
        ProjectileBallStampSteadyNs(data_->time, projectile_ball_stamp_anchor_sim_sec_,
                                    projectile_ball_stamp_anchor_wall_ns_, throttle_rtf_, now_ns);
  }
}

void MuJoCoSimulator::InvokeProjectileBallCallback() noexcept {
  if (projectile_ball_cb_ && projectile_ball_body_id_ >= 0) {
    projectile_ball_cb_(projectile_ball_sample_);
  }
}

void MuJoCoSimulator::InvokeContactWrenchCallback() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::InvokeContactWrenchCallback");
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (g->contact_wrench_infos.empty() || !g->contact_wrench_cb)
      continue;
    if (!PublishesOnStep(g->state_publish_divisor, publish_step_))
      continue;
    g->contact_wrench_cb(g->contact_wrench_infos, g->contact_wrench_buffer);
  }
}

void MuJoCoSimulator::ReadSolverStats() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ReadSolverStats");
  if (!data_) {
    return;
  }
  SolverStats s{};
  s.ncon = data_->ncon;
  const int nisland = data_->nisland;
  for (int k = 0; k < nisland; ++k) {
    s.iter += data_->solver_niter[k];
  }
  if (nisland > 0 && s.iter > 0) {
    s.improvement = static_cast<double>(data_->solver[0].improvement);
    s.gradient = static_cast<double>(data_->solver[0].gradient);
  }
  std::lock_guard lock(solver_stats_mutex_);
  latest_solver_stats_ = s;
}

void MuJoCoSimulator::InvokeStateCallback() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::InvokeStateCallback");
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (!g->state_cb)
      continue;
    if (!PublishesOnStep(g->state_publish_divisor, publish_step_))
      continue;
    std::vector<double> pos, vel, eff;
    {
      std::lock_guard lock(g->state_mutex);
      pos = g->positions;
      vel = g->velocities;
      eff = g->efforts;
    }
    g->state_cb(pos, vel, eff);
  }
}

void MuJoCoSimulator::UpdateVizBuffer() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::UpdateVizBuffer");
  if (viz_mutex_.try_lock()) {
    std::memcpy(viz_qpos_.data(), data_->qpos,
                static_cast<std::size_t>(model_->nq) * sizeof(double));
    viz_ncon_ = data_->ncon;
    SnapshotContactWrenchViz();
    viz_dirty_ = true;
    viz_mutex_.unlock();
  }
}

// Caller holds viz_mutex_ (see the header). Heap-free, noexcept.
//
// This runs after mj_step, so sensordata and site_xpos describe the same
// instant as the qpos copied alongside it — which is the whole reason the
// snapshot is taken here rather than reading g->contact_wrench_buffer, whose
// contents are one iteration old by this point (ReadContactWrenches runs at
// the TOP of the next loop pass).
void MuJoCoSimulator::SnapshotContactWrenchViz() noexcept {
  if (!model_ || !data_) {
    return;
  }
  for (std::size_t i = 0; i < viz_contact_wrench_src_.size(); ++i) {
    const auto& src = viz_contact_wrench_src_[i];
    auto& out = viz_contact_wrench_[i];
    out.scale = src.scale;

    const mjtNum* sensor_data = data_->sensordata + src.sensor_adr;
    out.active = sensor_data[kContactSensorFoundOffset] > 0.0;
    if (!out.active) {
      out.origin.fill(0.0);
      out.force.fill(0.0);
      continue;
    }

    // World frame and the published sign: these are the same three scalars
    // ReadContactWrenches consumes, taken before it rotates them into the
    // reference frame. Nothing here re-derives the convention, so the arrow
    // cannot drift away from the topic.
    out.force = {static_cast<double>(sensor_data[kContactSensorForceOffset + 0]),
                 static_cast<double>(sensor_data[kContactSensorForceOffset + 1]),
                 static_cast<double>(sensor_data[kContactSensorForceOffset + 2])};

    const mjtNum* p_site_w =
        data_->site_xpos + (static_cast<std::ptrdiff_t>(kSitePosStride) * src.ft_site_id);
    out.origin = {static_cast<double>(p_site_w[0]), static_cast<double>(p_site_w[1]),
                  static_cast<double>(p_site_w[2])};
  }
}

std::vector<ContactWrenchVizSample> MuJoCoSimulator::RefreshContactWrenchVizForTest() noexcept {
  if (!model_ || !data_) {
    return {};
  }
  std::lock_guard lock(viz_mutex_);
  SnapshotContactWrenchViz();
  return viz_contact_wrench_;
}

void MuJoCoSimulator::UpdateRtf(uint64_t step) noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::UpdateRtf");
  constexpr uint64_t kRtfUpdateInterval = 200;
  if (step % kRtfUpdateInterval != 0) {
    return;
  }
  const auto wall_now = std::chrono::steady_clock::now();
  const double wall_dt = std::chrono::duration<double>(wall_now - rtf_wall_start_).count();
  const double sim_dt = data_->time - rtf_sim_start_;
  if (wall_dt > 0.01) {
    rtf_.store(sim_dt / wall_dt, std::memory_order_relaxed);
    rtf_wall_start_ = wall_now;
    rtf_sim_start_ = data_->time;
  }
}

void MuJoCoSimulator::ThrottleIfNeeded() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ThrottleIfNeeded");
  const double max_rtf = current_max_rtf_.load(std::memory_order_relaxed);
  if (max_rtf != throttle_rtf_) {
    throttle_wall_start_ = std::chrono::steady_clock::now();
    throttle_sim_start_ = data_->time;
    throttle_rtf_ = max_rtf;
  }
  if (max_rtf <= 0.0) {
    return;
  }
  const double sim_elapsed = data_->time - throttle_sim_start_;
  const double target_wall = sim_elapsed / max_rtf;
  const double actual_wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - throttle_wall_start_)
          .count();
  if (actual_wall < target_wall) {
    std::this_thread::sleep_for(std::chrono::duration<double>(target_wall - actual_wall));
  }
}

// ── PreparePhysicsStep ─────────────────────────────────────────────────────────

void MuJoCoSimulator::PreparePhysicsStep() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::PreparePhysicsStep");
  // 0. Per-group actuator mode switch (torque / position-servo / pd_feedforward)
  bool gravcomp_dirty = false;
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (!g->control_mode_pending.exchange(false, std::memory_order_acq_rel))
      continue;

    const JointControlMode mode = g->control_mode.load(std::memory_order_relaxed);
    const bool torque = (mode == JointControlMode::kTorque);
    g->applied_mode = mode;

    // Per-body gravity compensation toggle (same gate as actuator mode flip,
    // so all mjModel mutations stay on the SimLoop thread). Only kPosition lets
    // MuJoCo cancel gravity; kTorque and kPdFeedforward leave it to the
    // controller's torque (feedforward must include gravity).
    const mjtNum gravcomp =
        (mode == JointControlMode::kPosition) ? static_cast<mjtNum>(1.0) : static_cast<mjtNum>(0.0);
    for (int body_id : g->body_indices) {
      if (body_id > 0 && body_id < model_->nbody)
        model_->body_gravcomp[body_id] = gravcomp;
    }
    gravcomp_dirty = true;

    // kPosition and kPdFeedforward share the same affine PD actuator params;
    // kPdFeedforward only differs by gravcomp (above) + qfrc_applied (ApplyCommand).
    //
    // biastype moves with the parameters. Only the gain lane needs the affine
    // bias (force = kp * ctrl - kp * q - kd * qdot); on a `<motor>` — biastype
    // none — MuJoCo skips biasprm, so the same three writes would leave
    // force = kp * ctrl. The other two lanes restore what the XML compiled to.
    //
    // The ctrl clamp moves with the mode as well. On an actuator the XML wrote
    // as a servo, ctrlrange bounds the servo's target — a position, a velocity.
    // In torque mode ctrl is the torque, and the same numbers would cap it at
    // the size of the joint's range, silently. The torque lane lifts that
    // clamp; forcerange and the joint's actuatorfrcrange still bound the
    // torque. A motor's ctrlrange was a torque limit to begin with and stays.
    int motor_passthrough = 0;
    int motor_servo_mismatch = 0;
    for (std::size_t i = 0; i < static_cast<std::size_t>(g->num_command_joints); ++i) {
      const int act = g->actuator_indices[i];
      const auto& p = orig_actuator_params_[static_cast<std::size_t>(act)];
      const bool lift_ctrl_clamp = torque && p.biastype != mjBIAS_NONE;
      model_->actuator_ctrllimited[act] = static_cast<mjtByte>(p.ctrllimited && !lift_ctrl_clamp);
      if (torque) {
        model_->actuator_gainprm[act * mjNGAIN + 0] = static_cast<mjtNum>(1.0);
        model_->actuator_biasprm[act * mjNBIAS + 0] = static_cast<mjtNum>(0.0);
        model_->actuator_biasprm[act * mjNBIAS + 1] = static_cast<mjtNum>(0.0);
        model_->actuator_biasprm[act * mjNBIAS + 2] = static_cast<mjtNum>(0.0);
        model_->actuator_biastype[act] = p.biastype;
      } else if (g->gains_overridden || cfg_.use_yaml_servo_gains) {
        const double kp = g->gainprm_yaml[i];
        model_->actuator_gainprm[act * mjNGAIN + 0] = static_cast<mjtNum>(kp);
        model_->actuator_biasprm[act * mjNBIAS + 0] = static_cast<mjtNum>(0.0);
        model_->actuator_biasprm[act * mjNBIAS + 1] = static_cast<mjtNum>(-kp);
        model_->actuator_biasprm[act * mjNBIAS + 2] = static_cast<mjtNum>(g->biasprm2_yaml[i]);
        model_->actuator_biastype[act] = mjBIAS_AFFINE;
        // The servo this installs is in the ACTUATOR's units: its length is
        // gear * q, and ctrl is clamped to the XML's ctrlrange. On an actuator
        // the XML wrote as a servo both already mean position. On a motor they
        // were written for torque — a gear other than 1 scales the target
        // (the joint settles at ctrl / gear) and a ctrlrange clamps it.
        // (actuator_gear is nu x 6; entry 0 is a joint transmission's gear.)
        if (p.biastype == mjBIAS_NONE &&
            (model_->actuator_gear[act * 6] != static_cast<mjtNum>(1.0) || p.ctrllimited)) {
          ++motor_servo_mismatch;
        }
      } else {
        model_->actuator_gainprm[act * mjNGAIN + 0] = static_cast<mjtNum>(p.gainprm0);
        model_->actuator_biasprm[act * mjNBIAS + 0] = static_cast<mjtNum>(p.biasprm0);
        model_->actuator_biasprm[act * mjNBIAS + 1] = static_cast<mjtNum>(p.biasprm1);
        model_->actuator_biasprm[act * mjNBIAS + 2] = static_cast<mjtNum>(p.biasprm2);
        model_->actuator_biastype[act] = p.biastype;
        if (p.biastype == mjBIAS_NONE) {
          ++motor_passthrough;
        }
      }
    }
    // A position-mode group left on the XML's own actuators, where those are
    // torque motors: the position command reaches the joint as a torque. That
    // is a configuration some scenes rely on, so it is not refused — but it is
    // never what a robot profile means, and the symptom (a joint that drifts or
    // slams a limit) does not name its cause. Said once per group.
    if (motor_passthrough > 0 && !g->motor_passthrough_warned) {
      g->motor_passthrough_warned = true;
      fprintf(stderr,
              "[MuJoCoSimulator] WARN: group '%s' is in a position mode but %d of its %d "
              "actuator(s) carry no position bias (e.g. <motor>) and no servo gains are "
              "installed — the command is applied as a torque. Set use_yaml_servo_gains "
              "with servo_kp / servo_kd, or send runtime gains.\n",
              g->name.c_str(), motor_passthrough, g->num_command_joints);
    }
    // Servo gains on motors the XML scaled or limited as torque motors. Not
    // refused (nothing here knows the scene's intent), but the symptom — a
    // joint that stops short of its target — does not name its cause either.
    if (motor_servo_mismatch > 0 && !g->motor_servo_mismatch_warned) {
      g->motor_servo_mismatch_warned = true;
      fprintf(stderr,
              "[MuJoCoSimulator] WARN: group '%s': servo gains are installed on %d of its %d "
              "actuator(s) that the model declares as torque motors with a gear other than 1 "
              "or a ctrlrange. The position target is scaled by 1/gear and clamped to that "
              "ctrlrange. Use gear=\"1\" and forcerange (not ctrlrange) on such a motor.\n",
              g->name.c_str(), motor_servo_mismatch, g->num_command_joints);
    }
  }
  if (gravcomp_dirty) {
    // Re-count nonzero entries so mj_passive() doesn't early-out on ngravcomp==0.
    RefreshNgravcomp();
  }

  // 0b. The servo's velocity target. The affine servo's constant term
  // biasprm[0] = kd * v_t turns kp (ctrl - q) - kd dq into
  // kp (ctrl - q) + kd (v_t - dq), inside the actuator — so the actuator's
  // force limits bound the whole servo, the target's share included. In the
  // actuator's units, as the gains are: its velocity is gear * dq, and so is
  // its target. Only the gain lane of kPdFeedforward takes it; on every other
  // lane the mode switch above left biasprm[0] as that lane needs it.
  for (auto& g : groups_) {
    if (!g->is_robot || g->applied_mode != JointControlMode::kPdFeedforward ||
        !(g->gains_overridden || cfg_.use_yaml_servo_gains)) {
      continue;
    }
    const auto ncj = static_cast<std::size_t>(g->num_command_joints);
    for (std::size_t i = 0; i < ncj && i < g->servo_velocities.size(); ++i) {
      const int act = g->actuator_indices[i];
      const double kd = -g->biasprm2_yaml[i];
      const double gear = model_->actuator_gear[act * 6];
      model_->actuator_biasprm[act * mjNBIAS + 0] =
          static_cast<mjtNum>(kd * gear * g->servo_velocities[i]);
    }
  }

  // 1. Physics solver parameters
  model_->opt.integrator =
      static_cast<mjtIntegrator>(solver_integrator_.load(std::memory_order_relaxed));
  model_->opt.solver = static_cast<mjtSolver>(solver_type_.load(std::memory_order_relaxed));
  model_->opt.iterations = solver_iterations_.load(std::memory_order_relaxed);
  model_->opt.tolerance = static_cast<mjtNum>(solver_tolerance_.load(std::memory_order_relaxed));
  model_->opt.cone = static_cast<mjtCone>(solver_cone_.load(std::memory_order_relaxed));
  model_->opt.jacobian = static_cast<mjtJacobian>(solver_jacobian_.load(std::memory_order_relaxed));
  model_->opt.ls_iterations = solver_ls_iterations_.load(std::memory_order_relaxed);
  model_->opt.ls_tolerance =
      static_cast<mjtNum>(solver_ls_tolerance_.load(std::memory_order_relaxed));
  model_->opt.noslip_iterations = solver_noslip_iterations_.load(std::memory_order_relaxed);
  model_->opt.noslip_tolerance =
      static_cast<mjtNum>(solver_noslip_tolerance_.load(std::memory_order_relaxed));
  model_->opt.impratio = static_cast<mjtNum>(solver_impratio_.load(std::memory_order_relaxed));

  // 2. Contact enable / disable
  if (contacts_enabled_.load(std::memory_order_relaxed)) {
    model_->opt.disableflags &= ~mjDSBL_CONTACT;
  } else {
    model_->opt.disableflags |= mjDSBL_CONTACT;
  }

  // 3. World gravity toggle (debugging only — robot groups handle their own
  //    gravity compensation via per-body body_gravcomp set in SetControlMode).
  model_->opt.gravity[2] = world_gravity_enabled_.load(std::memory_order_relaxed)
                               ? static_cast<mjtNum>(original_gravity_z_)
                               : static_cast<mjtNum>(0.0);

  // 4. Projectile ball aerodynamics (velocity-dependent: recomputed every substep)
  ApplyProjectileBallAerodynamics();

  // 5. External forces and perturbation
  if (pert_mutex_.try_lock()) {
    if (ext_xfrc_dirty_) {
      StageExternalWrenches();
    } else {
      mju_zero(data_->xfrc_applied, static_cast<int>(model_->nbody) * 6);
    }
    if (pert_active_ && shared_pert_.select > 0) {
      mjv_applyPerturbForce(model_, data_, &shared_pert_);
    }
    pert_mutex_.unlock();
  }
}

// Convert every staged request into the CoM-referenced wrench MuJoCo actually
// applies. Caller holds pert_mutex_.
//
// mjData::xfrc_applied acts at the body CENTRE OF MASS (`xipos`) — measured, not
// assumed: staging a pure force and differencing qfrc_smooth matches
// J(xipos)^T w to 1e-14 and J(xpos)^T w only to 1.7e-1. Requests, however, name
// a point on the body, because the frames a caller reasons about (and that a
// pinocchio Jacobian projects) sit at body frame origins, not at centres of
// mass. On iiwa7_leap those differ by up to 13 cm, 35 mm at `ee_link`, and by a
// non-zero amount on EVERY body including the massless ones — so forwarding a
// request verbatim would add a moment of the CoM offset crossed into the force
// and read back as a payload hanging off-centre.
//
// The equivalent wrench about the CoM of a wrench (f, t) acting at p is
// (f, t + (p - c) x f) with c the CoM, which is the identity below. It is
// re-derived here EVERY tick rather than once at request time because p and c
// both move with the body: a correction frozen at request time stays right only
// until the arm does anything.
void MuJoCoSimulator::StageExternalWrenches() noexcept {
  const int nbody = static_cast<int>(model_->nbody);
  mju_zero(data_->xfrc_applied, nbody * 6);

  for (int b = 1; b < nbody; ++b) {
    const std::size_t w_off = static_cast<std::size_t>(b) * 6;
    const std::size_t p_off = static_cast<std::size_t>(b) * 3;
    const double* force = &ext_xfrc_[w_off];
    const double* torque = &ext_xfrc_[w_off + 3];
    if (mju_isZero(&ext_xfrc_[w_off], 6)) {
      continue;
    }

    // Requested application point, body-local -> world.
    mjtNum point_world[3];
    mju_mulMatVec3(point_world, &data_->xmat[9 * b], &ext_point_[p_off]);
    mju_addTo3(point_world, &data_->xpos[3 * b]);

    // Moment arm from where MuJoCo will apply the force to where it was asked
    // to act, and the moment that transfer costs.
    mjtNum arm[3];
    mju_sub3(arm, point_world, &data_->xipos[3 * b]);
    mjtNum moment[3];
    mju_cross(moment, arm, force);

    double* dst = &data_->xfrc_applied[w_off];
    mju_copy3(dst, force);
    mju_add3(dst + 3, torque, moment);
  }
}

void MuJoCoSimulator::ClearContactForces() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::ClearContactForces");
  if (!pert_active_ && !ext_xfrc_dirty_) {
    mju_zero(data_->xfrc_applied, static_cast<int>(model_->nbody) * 6);
  }
}

// ── HandleReset ───────────────────────────────────────────────────────────────

void MuJoCoSimulator::ResetDataToStart() noexcept {
  if (reset_key_id_ >= 0) {
    // The keyframe's whole state — qpos (free joints included), qvel, act,
    // ctrl, mocap — not qpos alone. mj_resetData below would put a floating
    // base at the XML body pose (qpos0) and leave the keyframe's stance to the
    // command-joint loop only, which is the W0-F02 defect this key closes;
    // the keyframe's ctrl is what keeps actuators the loop does not own on
    // the stance from the first step.
    mj_resetDataKeyframe(model_, data_, reset_key_id_);
    // A keyframe may carry `time`; the sim clock starts every episode at 0
    // (sim_time_sec_, the RTF anchor and the stamps all assume it), so the
    // key's time is not taken.
    data_->time = 0.0;
  } else {
    mj_resetData(model_, data_);
  }
}

bool MuJoCoSimulator::SettleAfterReset() noexcept {
  if (cfg_.settle_steps <= 0) {
    return false;
  }
  // The hold is the position servo on ctrl = initial_qpos. The mode survives
  // a reset, and in torque or pd_feedforward mode the same ctrl is a torque
  // (or a servo with gravity left on the arm), so stepping would move the
  // robot instead of settling it. The mode is set from the command callback,
  // so it can also change mid-settle: checked before every step.
  const auto not_holding = [this]() -> const std::string* {
    for (const auto& g : groups_) {
      if (g->is_robot &&
          g->control_mode.load(std::memory_order_relaxed) != JointControlMode::kPosition) {
        return &g->name;
      }
    }
    return nullptr;
  };
  if (const std::string* name = not_holding()) {
    fprintf(stderr,
            "[MuJoCoSimulator] WARN: settle_steps=%d skipped: group '%s' is not in position "
            "mode, so its actuators cannot hold initial_qpos\n",
            cfg_.settle_steps, name->c_str());
    return false;
  }
  // PreparePhysicsStep each step, as the loop does: the servo gains a group
  // starts with are applied lazily by the first one (control_mode_pending),
  // and without it the hold would run on the XML gains.
  for (int i = 0; i < cfg_.settle_steps; ++i) {
    if (const std::string* name = not_holding()) {
      fprintf(stderr,
              "[MuJoCoSimulator] WARN: settle cut short after %d of %d steps: group '%s' left "
              "position mode\n",
              i, cfg_.settle_steps, name->c_str());
      break;
    }
    PreparePhysicsStep();
    mj_step(model_, data_);
  }
  // At rest, and at the start of the episode: the settle is not part of it.
  mju_zero(data_->qvel, static_cast<int>(model_->nv));
  data_->time = 0.0;
  mj_forward(model_, data_);
  return true;
}

void MuJoCoSimulator::HandleReset() noexcept {
  // One-shot span fired only on a reset request. Depending on the call site it
  // is either a sibling before sim_step (pre-publish reset) or a child of
  // sim_step (post-wait reset) — both short-circuit the iteration with continue.
  RTC_TRACE_SCOPE("MuJoCoSimulator::HandleReset");
  ResetDataToStart();

  // Command joints: initial_qpos on top of the keyframe (or of qpos0), the
  // same precedence Initialize applies — YAML > keyframe > zeros.
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    for (std::size_t i = 0; i < static_cast<std::size_t>(g->num_command_joints); ++i) {
      data_->qpos[g->qpos_indices[i]] = g->initial_qpos[i];
      data_->ctrl[g->actuator_indices[i]] = g->initial_qpos[i];
    }
    // A command staged before the reset was computed against the pre-reset
    // state; applied now it would drive the first post-reset step. Only
    // ApplyCommand() clears the flag and the reset skips it, so a group whose
    // command beat the reset used to leave it armed — and with the step
    // waiting on every robot group (issue #566), the first post-reset step
    // then needed only the OTHER groups to arrive before applying it.
    g->cmd_pending.store(false, std::memory_order_release);
    // ...and the velocity target that came with it would push the reset pose.
    std::fill(g->servo_velocities.begin(), g->servo_velocities.end(), 0.0);
  }

  model_->opt.gravity[2] = world_gravity_enabled_.load(std::memory_order_relaxed)
                               ? static_cast<mjtNum>(original_gravity_z_)
                               : static_cast<mjtNum>(0.0);
  // body_gravcomp persists across mj_resetData; no need to re-write here.

  // Object pool: mj_resetData has just restored qpos0, which is the PARK pose
  // for every slot (the park position is baked into each attached body's spec
  // pos). So the reset already re-parks the pool for free and only the active
  // object needs putting back — without this, pressing R would silently empty
  // the scene. The same object at the same pose, deliberately: a reset that
  // re-rolled the dice would make "reset and try again" a different
  // experiment rather than a repeat of the same one.
  if (object_pool_.Enabled()) {
    object_pool_.Reapply(model_, data_);
    RefreshNgravcomp();
  }
  mj_forward(model_, data_);
  HandleProjectileBallReset();
  mj_forward(model_, data_);
  {
    std::lock_guard lock(pert_mutex_);
    mjv_defaultPerturb(&shared_pert_);
    pert_active_ = false;
    std::fill(ext_xfrc_.begin(), ext_xfrc_.end(), 0.0);
    std::fill(ext_point_.begin(), ext_point_.end(), 0.0);
    ext_xfrc_dirty_ = false;
  }
  // After the objects, the ball and the perturbation are back at the start,
  // as in Initialize; before the clock anchors below, which read time 0.
  if (SettleAfterReset()) {
    // A command that landed during the settle was computed on the pre-reset
    // state as well: dropped for the reason the loop above drops one.
    for (auto& g : groups_) {
      if (g->is_robot)
        g->cmd_pending.store(false, std::memory_order_release);
    }
  }
  step_count_.store(0, std::memory_order_relaxed);
  sim_time_sec_.store(0.0, std::memory_order_relaxed);
  rtf_.store(0.0, std::memory_order_relaxed);
  sync_armed_.store(false, std::memory_order_release);  // the command stream restarts
  const auto now = std::chrono::steady_clock::now();
  rtf_wall_start_ = now;
  rtf_sim_start_ = data_->time;
  throttle_wall_start_ = now;
  throttle_sim_start_ = data_->time;
  throttle_rtf_ = current_max_rtf_.load(std::memory_order_relaxed);
  // The same noise realisation as from Initialize: re-seeded, biases redrawn.
  for (auto& g : groups_) {
    if (g->imu_noise_enabled)
      g->imu_noise.Reset();
    // The pre-reset snapshots are of another motion: start the pair again.
    g->imu_rate_snapshots = 0;
    g->imu_rate_fresh = false;
  }
  ReadState();
  fprintf(stdout, "[SimLoop] Reset to initial pose\n");
}

// Park and launch share one writer so the two states differ only in the
// arguments, the same split ObjectPool::Park / Activate uses. Parking has to
// do three things, not one: contacts off (a MuJoCo plane is a halfspace, so a
// ball parked under the floor with contacts on is ejected at hundreds of m/s),
// gravcomp on (with contacts off nothing else stops it free-falling forever),
// and velocity + warm start cleared (gravcomp alone keeps a moving body
// drifting). body_gravcomp is only honoured while ngravcomp > 0, hence the
// recount.
void MuJoCoSimulator::WriteProjectileBallState(
    bool active, const std::array<double, 3>& position, const std::array<double, 3>& velocity,
    const std::array<double, 3>& angular_velocity) noexcept {
  // The quaternion is reset to identity below, so the freejoint's body-frame
  // angular velocity equals the world-frame value written here.
  for (int i = 0; i < 3; ++i) {
    const auto k = static_cast<std::size_t>(i);
    data_->qpos[projectile_ball_qpos_adr_ + i] = position[k];
    data_->qvel[projectile_ball_qvel_adr_ + i] = velocity[k];
    data_->qvel[projectile_ball_qvel_adr_ + 3 + i] = angular_velocity[k];
  }
  data_->qpos[projectile_ball_qpos_adr_ + 3] = 1.0;
  for (int i = 1; i < 4; ++i) {
    data_->qpos[projectile_ball_qpos_adr_ + 3 + i] = 0.0;
  }
  for (int i = 0; i < 6; ++i) {
    data_->qacc_warmstart[projectile_ball_qvel_adr_ + i] = 0.0;
    data_->qfrc_applied[projectile_ball_qvel_adr_ + i] = 0.0;
  }
  mju_zero(data_->xfrc_applied + 6 * projectile_ball_body_id_, 6);
  model_->body_gravcomp[projectile_ball_body_id_] = active ? 0.0 : 1.0;
  model_->geom_contype[projectile_ball_geom_id_] =
      active ? cfg_.projectile_ball.collision_contype : 0;
  model_->geom_conaffinity[projectile_ball_geom_id_] =
      active ? cfg_.projectile_ball.collision_conaffinity : 0;
  RefreshNgravcomp();
  projectile_ball_active_ = active;
  projectile_ball_sample_.active = active;
  if (active) {
    // Stamp-axis anchor (ProjectileBallStampSteadyNs): the flight's stamps are
    // measured from this instant, so a sim-vs-wall deficit built up while the
    // ball was parked does not shift them.
    projectile_ball_stamp_anchor_wall_ns_ = SteadyNowNs();
    projectile_ball_stamp_anchor_sim_sec_ = data_->time;
    projectile_ball_stamp_anchor_rtf_ = throttle_rtf_;
  }
}

void MuJoCoSimulator::ApplyProjectileBallAerodynamics() noexcept {
  if (projectile_ball_body_id_ < 0 || !projectile_ball_active_ ||
      !cfg_.projectile_ball.aerodynamics_enabled) {
    return;
  }
  const int qpos = projectile_ball_qpos_adr_;
  const int dof = projectile_ball_qvel_adr_;
  // Freejoint qvel: linear part is the world-frame velocity of the body origin
  // (= centre of mass, ipos is zero); angular part is in the body frame.
  const std::array<double, 3> velocity = {static_cast<double>(data_->qvel[dof]),
                                          static_cast<double>(data_->qvel[dof + 1]),
                                          static_cast<double>(data_->qvel[dof + 2])};
  mjtNum angular_world[3];
  mju_rotVecQuat(angular_world, data_->qvel + dof + 3, data_->qpos + qpos + 3);
  const std::array<double, 3> angular_velocity = {static_cast<double>(angular_world[0]),
                                                  static_cast<double>(angular_world[1]),
                                                  static_cast<double>(angular_world[2])};
  const std::array<double, 3> force = ComputeProjectileBallAeroForce(
      GetProjectileBallPhysics(cfg_.projectile_ball.type), cfg_.projectile_ball.radius_m,
      kProjectileBallAirDensity, velocity, angular_velocity);
  for (int i = 0; i < 3; ++i) {
    data_->qfrc_applied[dof + i] = static_cast<mjtNum>(force[static_cast<std::size_t>(i)]);
    data_->qfrc_applied[dof + 3 + i] = 0.0;
  }
}

void MuJoCoSimulator::HandleProjectileBallReset() noexcept {
  if (projectile_ball_body_id_ < 0 || !data_) {
    return;
  }
  WriteProjectileBallState(false, cfg_.projectile_ball.park_position_m, {0.0, 0.0, 0.0},
                           {0.0, 0.0, 0.0});
}

// Taken at the one instant where the step is over and both clocks mean the same
// thing. Wait-free on the physics thread: a ring push and, on overflow, a
// relaxed counter bump — no allocation, no file, no logging.
// One substep of ball contact, integrated in place.
//
// SIGN. mj_contactForce returns the force in the contact frame acting on
// geom[1] of the pair (equivalently: what geom[0] pushes onto geom[1]). The
// ball is on either side depending on geom id order, so the sign is flipped
// when the ball is geom[0]. The resulting vector is the force ON THE BALL,
// which is the one a reader means by "how hard was it hit"; a sign convention
// left to the reader is a sign convention that gets guessed wrong.
void MuJoCoSimulator::AccumulateBallContacts(std::uint64_t step, double substep_sec) noexcept {
  if (!cfg_.ball_contact_lane_enabled || projectile_ball_geom_id_ < 0 || !data_) {
    return;
  }
  mjtNum sum_world[3] = {0.0, 0.0, 0.0};
  int touched = 0;
  int first_body = -1;

  for (int i = 0; i < data_->ncon; ++i) {
    const mjContact& con = data_->contact[i];
    const bool ball_is_first = con.geom[0] == projectile_ball_geom_id_;
    const bool ball_is_second = con.geom[1] == projectile_ball_geom_id_;
    if (!ball_is_first && !ball_is_second) {
      continue;
    }
    mjtNum wrench[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    mj_contactForce(model_, data_, i, wrench);
    // Contact frame rows are its axes in world, so world = frame^T * local.
    mjtNum force_world[3];
    mju_mulMatTVec3(force_world, con.frame, wrench);
    if (ball_is_first) {
      mju_scl3(force_world, force_world, -1.0);
    }
    mju_addTo3(sum_world, force_world);

    const int other_geom = ball_is_first ? con.geom[1] : con.geom[0];
    const int other_body = model_->geom_bodyid[other_geom];
    if (first_body < 0) {
      first_body = other_body;
    }
    if (touched < static_cast<int>(kBallContactBodyTrack)) {
      bool seen = false;
      for (int k = 0; k < touched; ++k) {
        seen = seen || ball_contact_bodies_[static_cast<std::size_t>(k)] == other_body;
      }
      if (!seen) {
        ball_contact_bodies_[static_cast<std::size_t>(touched)] = other_body;
        ++touched;
      }
    }
  }

  if (touched == 0) {
    // Episode ends on the first contact-free substep, not at the end of the
    // step: a bounce can start and finish inside one step.
    FlushBallContactEpisode(step);
    return;
  }

  if (!ball_contact_in_episode_) {
    ball_contact_accum_ = BallContactEvent{};
    ball_contact_accum_.begin_sim_time_sec = data_->time;
    ball_contact_accum_.first_body_id = first_body;
    for (int i = 0; i < 3; ++i) {
      const auto k = static_cast<std::size_t>(i);
      ball_contact_accum_.position_at_begin[k] = data_->qpos[projectile_ball_qpos_adr_ + i];
      ball_contact_accum_.velocity_at_begin[k] = data_->qvel[projectile_ball_qvel_adr_ + i];
    }
    ball_contact_in_episode_ = true;
  }
  ball_contact_accum_.end_sim_time_sec = data_->time;
  ++ball_contact_accum_.substeps;
  ball_contact_accum_.distinct_bodies = std::max(ball_contact_accum_.distinct_bodies, touched);
  for (int i = 0; i < 3; ++i) {
    ball_contact_accum_.impulse_world[static_cast<std::size_t>(i)] += sum_world[i] * substep_sec;
  }
  ball_contact_accum_.peak_force_n =
      std::max(ball_contact_accum_.peak_force_n, mju_norm3(sum_world));
}

void MuJoCoSimulator::FlushBallContactEpisode(std::uint64_t step) noexcept {
  if (!ball_contact_in_episode_) {
    return;
  }
  ball_contact_in_episode_ = false;
  ball_contact_accum_.step = step;
  if (!ball_contact_lane_.Push(ball_contact_accum_)) {
    ball_contact_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void MuJoCoSimulator::RecordClockSample(std::uint64_t step) noexcept {
  if (!cfg_.clock_lane_enabled || !data_) {
    return;
  }
  const SimClockSample sample{step, data_->time,
                              std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count(),
                              launch_seq_, projectile_ball_active_};
  if (!clock_lane_.Push(sample)) {
    clock_lane_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void MuJoCoSimulator::HandleProjectileBallLaunch() noexcept {
  if (projectile_ball_body_id_ < 0 || !data_) {
    return;
  }
  ++launch_seq_;
  const auto launch = SampleProjectileBallLaunch(cfg_.projectile_ball, projectile_ball_rng_);
  WriteProjectileBallState(true, cfg_.projectile_ball.spawn_position_m, launch.linear_velocity_m_s,
                           launch.angular_velocity_rad_s);
  mj_forward(model_, data_);
}

// Same writer, same body, same publishers as the sampled path — only the source
// of the numbers differs. The RNG is deliberately NOT advanced: a session may
// interleave stated throws with a seeded sweep and the sweep must replay
// identically either way.
void MuJoCoSimulator::HandleProjectileBallExplicitLaunch() noexcept {
  if (projectile_ball_body_id_ < 0 || !data_) {
    return;
  }
  ++launch_seq_;
  const ProjectileBallLaunchCommand command = projectile_ball_launch_command_.Load();
  WriteProjectileBallState(true, command.position_m, command.linear_velocity_m_s,
                           command.angular_velocity_rad_s);
  mj_forward(model_, data_);
}

// ── HandleObjectRefresh ───────────────────────────────────────────────────────
// SimLoop context only: the pool writes mjModel (geom contact filters,
// body_gravcomp) and mjData (freejoint qpos/qvel), both of which this thread
// owns. The viewer's 'o' key only raises the flag drained below.

void MuJoCoSimulator::HandleObjectRefresh() noexcept {
  RTC_TRACE_SCOPE("MuJoCoSimulator::HandleObjectRefresh");
  object_pool_.Refresh(model_, data_);
  // Parking flips body_gravcomp to 1 and activating flips it back to 0, so the
  // nonzero count changes on every refresh. Skipping this recount would let
  // mj_passive early-out and quietly stop compensating gravity for the parked
  // objects (they would fall away from the park position forever).
  RefreshNgravcomp();
  mj_forward(model_, data_);
}

bool MuJoCoSimulator::DrainPendingObjectRefresh() noexcept {
  if (!object_refresh_requested_.exchange(false, std::memory_order_acq_rel)) {
    return false;
  }
  // Report "nothing happened" when there is no pool, so 'o' in a scene without
  // one is a true no-op. Returning true would make the SimLoop skip a state
  // publish and a step on every press of a key that does nothing visible.
  if (!model_ || !data_ || !object_pool_.Enabled()) {
    return false;
  }
  HandleObjectRefresh();
  return true;
}

// ── SimLoop ─────────────────────────────────────────────────────────────────────
// Synchronous simulation: publish state → wait for command → step → throttle.

void MuJoCoSimulator::SimLoop(std::stop_token stop) noexcept {
  if (!model_ || !data_) {
    return;
  }

  // Apply SystemThreadConfigs.sim_thread (taskset pin + SCHED_OTHER nice 0 +
  // thread name). The ThreadConfig may carry cpu_core == -1 on small tiers
  // (≤ 6-core), in which case ApplyThreadConfig skips the affinity call and
  // leaves MuJoCo to roam under CFS — the cpu_shield --sim path is what
  // releases those cores in the first place.
  (void)rtc::ApplyThreadConfigVerbose(rtc::SelectThreadConfigs().sim_thread);

  // Whole milliseconds, rounded up: a wait in (0, 1) ms is a 1 ms wait, not none.
  const auto wait_ms = [](double ms) {
    return std::chrono::ceil<std::chrono::milliseconds>(
        std::chrono::duration<double, std::milli>(ms));
  };
  const auto timeout = wait_ms(cfg_.sync_timeout_ms > 0.0 ? cfg_.sync_timeout_ms : 50.0);
  // The wait once every awaited command has arrived (Config::sync_timeout_armed_ms).
  const auto armed_timeout =
      cfg_.sync_timeout_armed_ms > 0.0 ? wait_ms(cfg_.sync_timeout_armed_ms) : timeout;
  sync_armed_.store(false, std::memory_order_release);
  uint64_t step = 0;

  // The step waits for a command from EVERY robot group (issue #566). The
  // controller sends one command per device per tick, and waiting on the
  // first group alone let the step run on as soon as the arm's command
  // landed — the hand's, still in flight, was then applied a step late.
  // Fake-response groups take no command and are not waited on, nor is a
  // robot group that opted out (wait_for_command: false).
  std::vector<std::size_t> robot_idx;
  for (std::size_t i = 0; i < groups_.size(); ++i) {
    if (groups_[i]->is_robot && groups_[i]->wait_for_command) {
      robot_idx.push_back(i);
    }
  }
  // Partial-command timeouts, reported at most once a second (sim thread,
  // not RT). A step with NO command in is the normal startup / no-controller
  // case and is not reported.
  auto last_partial_report = std::chrono::steady_clock::time_point{};
  std::uint64_t partial_reported = 0;
  const auto report_partial_timeout = [this, &robot_idx, &last_partial_report,
                                       &partial_reported]() {
    std::string missing;
    bool any_in = false;
    for (const std::size_t i : robot_idx) {
      if (groups_[i]->cmd_pending.load(std::memory_order_relaxed)) {
        any_in = true;
      } else {
        missing += (missing.empty() ? "'" : ", '") + groups_[i]->name + "'";
      }
    }
    if (!any_in || missing.empty()) {
      return;
    }
    const auto n = partial_command_steps_.fetch_add(1, std::memory_order_relaxed) + 1;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_partial_report >= std::chrono::seconds(1)) {
      fprintf(stderr,
              "[MuJoCoSimulator] WARN: %lu step(s) ran on the command wait's timeout without a "
              "command from %s — set wait_for_command: false on a group the controller does "
              "not command\n",
              static_cast<unsigned long>(n - partial_reported), missing.c_str());
      last_partial_report = now;
      partial_reported = n;
    }
  };
  const auto all_commands_in = [this, &robot_idx]() noexcept {
    if (robot_idx.empty()) {
      return false;  // nothing to wait for: step on the timeout, as before
    }
    for (const std::size_t i : robot_idx) {
      if (!groups_[i]->cmd_pending.load(std::memory_order_relaxed)) {
        return false;
      }
    }
    return true;
  };
  const auto any_command_in = [this, &robot_idx]() noexcept {
    for (const std::size_t i : robot_idx) {
      if (groups_[i]->cmd_pending.load(std::memory_order_relaxed)) {
        return true;
      }
    }
    return false;
  };

  const auto loop_start = std::chrono::steady_clock::now();
  rtf_wall_start_ = loop_start;
  rtf_sim_start_ = data_->time;
  throttle_wall_start_ = loop_start;
  throttle_sim_start_ = data_->time;
  throttle_rtf_ = current_max_rtf_.load(std::memory_order_relaxed);

  while (!stop.stop_requested() && running_.load()) {
    // ── Pause (with step_once support) ────────────────────────────────────
    if (paused_.load(std::memory_order_relaxed)) {
      {
        std::unique_lock lock(sync_mutex_);
        sync_cv_.wait_for(lock, std::chrono::milliseconds(10), [this, &stop] {
          return !paused_.load(std::memory_order_relaxed) ||
                 step_once_.load(std::memory_order_relaxed) || stop.stop_requested() ||
                 !running_.load();
        });
      }
      if (!step_once_.exchange(false, std::memory_order_acq_rel)) {
        continue;
      }
    }
    // ── Reset ─────────────────────────────────────────────────────────────
    if (reset_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleReset();
      step = 0;
      continue;
    }
    if (projectile_ball_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleProjectileBallReset();
      mj_forward(model_, data_);
      continue;
    }
    if (projectile_ball_explicit_launch_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleProjectileBallExplicitLaunch();
      continue;
    }
    if (projectile_ball_launch_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleProjectileBallLaunch();
      continue;
    }
    // ── Object refresh ('o' key) ──────────────────────────────────────────
    // Placed with reset and short-circuiting the same way: the spawn writes
    // qpos directly, so the iteration restarts rather than stepping physics
    // from a state that was mutated after the state publish.
    if (DrainPendingObjectRefresh()) {
      continue;
    }
    // 1. Publish this step's sensors, contact wrenches and state for ALL robot
    //    groups (sensors first — see the order below)
    // Per-iteration span (one sim step of the raw sim_thread). All the
    // MuJoCoSimulator member-function spans below nest under this; the
    // sync_cv_ wait for the controller's command (sim lock-step) shows up as
    // the explicit sim_wait_command span between the state-publish spans and
    // the ApplyCommand/substep spans.
    RTC_TRACE_SCOPE("sim_step");
    publish_step_ = step;
    ReadState();
    ReadSensors();
    ReadContactWrenches();
    ReadObjectStates();
    ReadProjectileBallState();
    // Sensors and contact wrenches go out BEFORE the joint state: the joint
    // state is what wakes a sim-synced controller tick, and a sensor message
    // queued behind it may not yet be taken when that tick reads its inputs.
    // Publishing it first makes "the tick sees this step's sensors" the
    // usual case. It is not a guarantee (no FIFO holds across topics); a
    // consumer that needs one compares the lanes' stamps and sequences.
    InvokeSensorCallback();
    InvokeContactWrenchCallback();
    InvokeStateCallback();
    InvokeObjectStateCallback();
    InvokeProjectileBallCallback();

    // 2. Wait for this step's command from every robot group
    {
      RTC_TRACE_SCOPE("sim_wait_command");
      std::unique_lock lock(sync_mutex_);
      // A reset request does NOT cut this wait short (issue #566): the
      // controller is already computing its reply to the state just
      // published, and a reply that lands after the reset would drive the
      // first post-reset step. Waiting for it (at most sync_timeout_ms)
      // leaves no command in flight when the reset clears them below.
      sync_cv_.wait_for(lock, sync_armed_.load(std::memory_order_relaxed) ? armed_timeout : timeout,
                        [this, &stop, &all_commands_in] {
                          return all_commands_in() || stop.stop_requested() || !running_.load();
                        });
    }
    if (stop.stop_requested() || !running_.load()) {
      break;
    }
    // The armed wait's verdict for the NEXT step, taken before ApplyCommand
    // clears the flags and stored after the step (below): armed while every
    // awaited command keeps arriving, off after any expiry — none at all (the
    // controller is gone or stalled: the short wait is the old free-run) or
    // some (a group nobody commands would otherwise make every step the long
    // wait) — until the next complete step arms it again.
    const bool all_in = all_commands_in();
    const bool none_in = !robot_idx.empty() && !any_command_in();
    if (!all_in) {
      report_partial_timeout();
    }
    if (reset_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleReset();  // drops this step's commands — computed on the pre-reset state
      step = 0;
      continue;
    }
    // A ball reset or an object refresh that landed during the wait is
    // applied and the step goes ON with the commands just received. It used
    // to `continue`, which republished this step's state with the commands
    // still pending: the controller ticked twice on one physics step and the
    // command stream stayed a step behind from then on (issue #566).
    if (projectile_ball_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
      HandleProjectileBallReset();
      mj_forward(model_, data_);
    }
    static_cast<void>(DrainPendingObjectRefresh());
    // 3. Apply commands from ALL robot groups and substep
    ApplyCommand();
    const auto step_start = std::chrono::steady_clock::now();
    for (int sub = 0; sub < cfg_.n_substeps; ++sub) {
      RTC_TRACE_SCOPE("sim_substep");
      PreparePhysicsStep();
      {
        RTC_TRACE_SCOPE("mj_step");
        mj_step(model_, data_);
      }
      // Inside the loop: a ball reset or an object refresh at the top of the
      // next iteration runs mj_forward, which would move the kinematics to
      // the end of the step.
      if (sub == cfg_.n_substeps - 1)
        SnapshotImuSites();
      // Before ClearContactForces, and inside this loop — mjData::contact does
      // not survive the next mj_step.
      AccumulateBallContacts(step + 1, model_->opt.timestep);
      ClearContactForces();
    }
    const double step_wall_sec =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - step_start).count();
    physics_load_.store(step_wall_sec / xml_timestep_, std::memory_order_relaxed);
    ReadSolverStats();

    ++step;
    step_count_.store(step, std::memory_order_relaxed);
    sim_time_sec_.store(data_->time, std::memory_order_relaxed);
    if (none_in) {
      no_command_timeout_steps_.fetch_add(1, std::memory_order_relaxed);
    }
    // Release: a reader that sees the armed flag sees this step's count and
    // the timeout count with it.
    sync_armed_.store(all_in, std::memory_order_release);

    RecordClockSample(step);

    UpdateRtf(step);
    ThrottleIfNeeded();
    if ((step % viz_update_interval_ == 0) && cfg_.enable_viewer) {
      UpdateVizBuffer();
    }
  }

  fprintf(stdout, "[SimLoop] Exited — steps=%lu  sim_time=%.3f s\n",
          static_cast<unsigned long>(step_count_.load()), sim_time_sec_.load());
}

}  // namespace rtc
