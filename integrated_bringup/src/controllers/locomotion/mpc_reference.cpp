// locomotion_controller: the MPC — its build (Pass 1), its thread (activation
// to cleanup), and the tick's use of its plan (the reference sources, the
// plausibility check, the contact mask). See locomotion_controller.hpp.
#include "integrated_bringup/controllers/locomotion/pose_guard.hpp"
#include "integrated_bringup/controllers/locomotion_controller.hpp"
#include "integrated_bringup/support/mpc_pool_wait.hpp"
#include "integrated_bringup/support/mpc_self_collision.hpp"
#include "rtc_base/threading/thread_utils.hpp"
#include "rtc_mpc/handler/mpc_factory.hpp"
#include "rtc_mpc/model/wb_layout.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "rtc_mpc/phase/phase_context.hpp"
#include "rtc_mpc/reference/support_level.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace integrated_bringup {

namespace mpc = rtc::mpc;
using rtc::ControllerState;

namespace {

constexpr const char* kContext = "locomotion_controller";

// A unit quaternion to this tolerance on its squared norm.
constexpr double kQuaternionTolerance = 1e-6;
// The command filter's timer period stays at least a millisecond.
constexpr double kMaxCommandRateHz = 1000.0;

[[noreturn]] void Fail(const std::string& what) {
  throw std::invalid_argument(std::string(kContext) + ".mpc: " + what);
}

YAML::Node Section(const YAML::Node& cfg, const char* key) {
  const YAML::Node n = cfg[key];
  if (!n.IsDefined() || !n.IsMap()) {
    Fail(std::string("mpc.enabled needs the `") + key + ":` section (a map)");
  }
  return n;
}

}  // namespace

// ── Pass 1 ───────────────────────────────────────────────────────────────────

void LocomotionController::BuildMpc(const YAML::Node& cfg) {
  mpc_enabled_ = false;
  mpc_spawn_refused_ = false;
  rejected_plan_id_ = 0;  // the sampler's plan ids restart with its Init below
  phase_ = nullptr;
  phase_owned_.reset();
  mpc_model_.reset();
  if (!cfg_.mpc.enabled) {
    return;
  }
  tick_dt_ns_ = std::llround(GetDefaultDt() * 1e9);
  if (tick_dt_ns_ <= 0) {
    Fail("the control rate gives no tick period");
  }
  // rtc_mpc takes the capsule spec path absolute; the profile writes it under
  // the share config dir. Resolved once here, so the factory at activation
  // reads the same node.
  cfg_.mpc.node = WithResolvedSelfCollisionPath(cfg_.mpc.node);
  const YAML::Node& m = cfg_.mpc.node;
  const YAML::Node kino = Section(m, "kinodynamic");
  try {
    mpc_horizon_nodes_ = kino["horizon_nodes"].as<int>();
    mpc_dt_ = kino["dt"].as<double>();
  } catch (const YAML::Exception&) {
    Fail("kinodynamic.horizon_nodes / dt are not readable");
  }
  if (mpc_horizon_nodes_ < 1 || mpc_horizon_nodes_ > mpc::kMaxHorizon ||
      !(std::isfinite(mpc_dt_) && mpc_dt_ > 0.0)) {
    Fail("kinodynamic.horizon_nodes must be in [1, " + std::to_string(mpc::kMaxHorizon) +
         "] and dt > 0");
  }
  // The tick counts: the RT tick writes solve k's state on the first tick at
  // or after k periods (MpcGridTick, either mode), so the period need not be
  // whole ticks but spans at least one; the lock-step's delivery lies within
  // the shortest trigger interval (header). Whether this CM is a simulation's
  // is the node's to say (on_configure).
  mpc_lockstep_ = cfg_.mpc.lockstep;
  mpc_delivery_ticks_ = 0;
  mpc_wait_timeout_ns_ = 0;
  const double period_ns = static_cast<double>(cfg_.mpc.period_nodes) * mpc_dt_ * 1e9;
  if (!(std::isfinite(period_ns) && period_ns < 9.0e18) || std::llround(period_ns) < tick_dt_ns_) {
    Fail("mpc.period_nodes * dt must be at least one control tick (" +
         std::to_string(period_ns / static_cast<double>(tick_dt_ns_)) + " ticks)");
  }
  mpc_period_ns_ = std::llround(period_ns);
  mpc_grid_ticks_ = mpc_period_ns_ / tick_dt_ns_;
  if (mpc_lockstep_) {
    mpc_delivery_ticks_ = cfg_.mpc.delivery_ticks == 0 ? mpc_grid_ticks_ : cfg_.mpc.delivery_ticks;
    if (mpc_delivery_ticks_ < 1 || mpc_delivery_ticks_ > mpc_grid_ticks_) {
      Fail("sync.delivery_ticks must be in [1, " + std::to_string(mpc_grid_ticks_) +
           "] (the period in whole ticks), got " + std::to_string(mpc_delivery_ticks_));
    }
    mpc_wait_timeout_ns_ = std::llround(cfg_.mpc.wait_timeout_s * 1e9);
  }
  // Free run: the MPC thread polls for the grid tick's state. A poll longer
  // than the MPC period would find states already overwritten.
  mpc_poll_period_s_ = 0.0;
  if (!mpc_lockstep_) {
    const double mpc_period_s = static_cast<double>(cfg_.mpc.period_nodes) * mpc_dt_;
    mpc_poll_period_s_ = cfg_.mpc.poll_period_s > 0.0 ? cfg_.mpc.poll_period_s
                                                      : static_cast<double>(tick_dt_ns_) * 1e-9;
    if (mpc_poll_period_s_ > mpc_period_s * (1.0 + 1e-9)) {
      Fail("sync.poll_period_s must be at most the MPC period (" + std::to_string(mpc_period_s) +
           " s), got " + std::to_string(mpc_poll_period_s_));
    }
  }

  // The MPC's model is the dynamics model (hands locked at neutral).
  mpc_model_ = std::make_unique<mpc::RobotModelHandler>();
  if (const auto err =
          mpc_model_->Init(*reduced_model_, locomotion::ToRobotModelHandlerYaml(cfg_.model));
      err != mpc::RobotModelInitError::kNoError) {
    Fail("the MPC model handler refused the model (error " + std::to_string(static_cast<int>(err)) +
         ")");
  }
  // The state of the self-collision barrier, once per configure: the run's log
  // is the evidence that an overlay reached the controller. The load is the
  // factory's own, so a refusal here is the one activation would hit.
  std::optional<mpc::ContactRectangle> cop_box;  // the plan's CoP bounds, when the load took them
  {
    mpc::KinodynamicOCPConfig ocp_cfg;
    const auto err = mpc::LoadKinodynamicOCPConfig(kino, *mpc_model_, ocp_cfg);
    if (err == mpc::KinodynamicOCPConfigError::kNoError) {
      cop_box = ocp_cfg.constraints.contact_rectangle;
      RCLCPP_INFO(logger_, "[locomotion] %s",
                  ocp_cfg.constraints.self_collision.Describe().c_str());
    } else {
      RCLCPP_WARN(logger_,
                  "[locomotion] kinodynamic.* was refused at configure (KinodynamicOCPConfigError "
                  "%d); MPCFactory::Create will refuse it at activation",
                  static_cast<int>(err));
    }
  }
  const mpc::WbLayout layout = mpc::WbLayout::FromHandler(*mpc_model_);
  if (!layout.valid() || layout.nq != info_.nq || layout.nv != info_.nv ||
      layout.n_contact_vars != qp_.Contacts().max_contact_vars) {
    Fail("the MPC's state / contact layout is not the whole-body QP's");
  }

  // The stage reference: q_default's body joints go to the MPC (its model has
  // no hand joint); the hand joints are the hands' hold under the MPC.
  const YAML::Node ref_in = Section(cfg, "reference");
  const YAML::Node qd = ref_in["q_default"];
  if (!qd.IsDefined() || !qd.IsMap()) {
    Fail("reference.q_default must be a map");
  }
  std::map<std::string, std::size_t> full_index;
  for (std::size_t a = 0; a < full_joint_order_.size(); ++a) {
    full_index[full_joint_order_[a]] = a;
  }
  const std::set<std::string> body(body_joint_names_.begin(), body_joint_names_.end());
  std::set<std::string> hands_named;
  const Eigen::VectorXd neutral_full = pinocchio::neutral(*full_model_);
  YAML::Node qd_out(YAML::NodeType::Map);
  q_default_full_.fill(0.0);
  for (const auto& kv : qd) {
    const std::string name = kv.first.as<std::string>();
    if (body.count(name) != 0) {
      qd_out[name] = YAML::Clone(kv.second);
      continue;
    }
    const auto it = full_index.find(name);
    if (it == full_index.end()) {
      Fail("reference.q_default names '" + name + "', a joint of neither the body nor a hand");
    }
    double v = std::numeric_limits<double>::quiet_NaN();
    try {
      v = kv.second.as<double>();
    } catch (const YAML::Exception&) {
    }
    if (!std::isfinite(v)) {
      Fail("reference.q_default." + name + " must be a finite number");
    }
    // The MPC and the QP model the hand locked at its neutral value; a hold
    // anywhere else would put mass where neither model has it.
    if (v != neutral_full(static_cast<Eigen::Index>(7 + it->second))) {
      Fail("reference.q_default." + name +
           " must be the joint's neutral value (the hands are locked there in the dynamics "
           "model)");
    }
    q_default_full_[it->second] = v;
    hands_named.insert(name);
  }
  for (const auto& name : full_joint_order_) {
    if (body.count(name) == 0 && hands_named.count(name) == 0) {
      Fail("reference.q_default does not name the hand joint '" + name +
           "' (its hold under the MPC)");
    }
  }
  YAML::Node ref_out = YAML::Clone(ref_in);
  ref_out["q_default"] = qd_out;

  YAML::Node pm(YAML::NodeType::Map);
  pm["horizon_nodes"] = mpc_horizon_nodes_;
  pm["dt"] = mpc_dt_;
  for (const char* key : {"gait", "swing"}) {
    pm[key] = YAML::Clone(Section(cfg, key));
  }
  pm["reference"] = ref_out;
  if (const YAML::Node step = cfg["step_planner"]; step.IsDefined()) {
    pm["step_planner"] = YAML::Clone(step);  // optional: absent = off
  }
  phase_owned_ = std::make_unique<mpc::LocomotionPhaseManager>(*mpc_model_, contact_names_);
  if (const auto err = phase_owned_->Load(pm); err != mpc::LocomotionPhaseError::kNoError) {
    Fail(
        "the gait / swing / reference / step_planner sections were refused (LocomotionPhaseError " +
        std::to_string(static_cast<int>(err)) + ")");
  }
  phase_ = phase_owned_.get();
  if (const auto& step = phase_->step_planner();
      step.adjust_timing && step.handover_nodes < cfg_.mpc.period_nodes) {
    // A cut nobody follows is taken back by a solve in the last handover_nodes.
    Fail("step_planner.handover_nodes must be at least mpc.period_nodes (" +
         std::to_string(cfg_.mpc.period_nodes) + ") with adjust_timing, got " +
         std::to_string(step.handover_nodes));
  }
  if (const auto& step = phase_->step_planner(); step.enabled) {
    // The planner judges a landing by lengths the plan has keys of its own for;
    // apart, it would propose what the plan does not do. The load above read the
    // foothold section.
    const YAML::Node foothold = ref_in["foothold"];
    const double spacing = foothold["min_lateral_spacing"].as<double>();  // 0 = off
    if (foothold["enabled"].as<bool>() && spacing > 0.0 && step.lateral_reach[0] != spacing) {
      Fail("step_planner.lateral_reach[0] (" + std::to_string(step.lateral_reach[0]) +
           ") must be reference.foothold.min_lateral_spacing (" + std::to_string(spacing) + ")");
    }
    const auto& cop = step.cop_limit;
    if (cop_box && (cop_box->x_min != -cop[0] || cop_box->x_max != cop[0] ||
                    cop_box->y_min != -cop[1] || cop_box->y_max != cop[1])) {
      Fail("step_planner.cop_limit [" + std::to_string(cop[0]) + ", " + std::to_string(cop[1]) +
           "] must be the half lengths of mpc.kinodynamic.constraints.contact_rectangle, centred "
           "on the contact");
    }
  }
  // Which level a swing lands on is a behaviour switch an overlay can flip:
  // the run's log says which one it ran (the load above accepted the name).
  RCLCPP_INFO(logger_, "[locomotion] swing.touch_down_reference: %s",
              Section(cfg, "swing")["touch_down_reference"].as<std::string>().c_str());
  if (!phase_->events_on_node_grid()) {
    RCLCPP_WARN(logger_,
                "[locomotion] gait switching_times / switch_lead are not whole multiples of the "
                "MPC dt (%.4f s): a touch-down between two nodes reaches the plan's contact mode "
                "up to one dt late",
                mpc_dt_);
  }

  // The command: at rest at the configured stance height until a command
  // source drives the filter. The builder reads the height of a command that
  // has seen no sample yet.
  mpc::CommandFilterConfig command{};
  if (const auto err = mpc::LoadCommandFilterConfig(Section(cfg, "command"), command);
      err != mpc::CommandFilterError::kNoError) {
    Fail("command: was refused (CommandFilterError " + std::to_string(static_cast<int>(err)) + ")");
  }
  if (command_filter_.Init(command) != mpc::CommandFilterError::kNoError ||
      command_filter_.Reset(command.base_height) != mpc::CommandFilterError::kNoError) {
    Fail("the command filter refused command:");
  }
  if (command.sample_rate_hz > kMaxCommandRateHz) {
    Fail("command.sample_rate_hz must be at most " + std::to_string(kMaxCommandRateHz) +
         " (the command filter's wall timer)");
  }
  // Lock-step: the filter steps on the RT tick, so its period must be a whole
  // number of ticks (the Bessel stage assumes a fixed period).
  cmd_step_ticks_ = 0;
  if (mpc_lockstep_) {
    const double ticks = 1e9 / (command.sample_rate_hz * static_cast<double>(tick_dt_ns_));
    const double whole = std::round(ticks);
    if (!(whole >= 1.0) || std::abs(ticks - whole) > 1e-6) {
      Fail(
          "sync.mode lockstep needs the control rate to be a whole multiple of "
          "command.sample_rate_hz (" +
          std::to_string(ticks) + " ticks a step)");
    }
    cmd_step_ticks_ = static_cast<std::int64_t>(whole);
  }
  phase_->SetCommand(command_filter_.output());

  mpc_manager_.Init(m, layout, reduced_model_.get());
  if (!mpc_manager_.ConfigValid()) {
    Fail("the plan sampler refused max_policy_age_s / riccati / max_stale_solutions");
  }
  mpc_manager_.SetModelEpoch(model_epoch_);
  mpc_manager_.SetEnabled(false);  // on at activation

  mpc_enabled_ = true;
}

// ── The thread (aux thread) ──────────────────────────────────────────────────

bool LocomotionController::SpawnMpcThread(std::unique_ptr<mpc::MPCHandlerBase> handler) noexcept {
  if (mpc_thread_) {
    return true;
  }
  if (mpc_spawn_refused_ || !phase_owned_ || !mpc_model_) {
    RCLCPP_ERROR(logger_,
                 "[locomotion] the MPC thread was refused at an earlier activation (or was "
                 "stopped) — reconfigure the controller first");
    return false;
  }
  // Every refusal ends the same way: the handler and the phase manager may
  // have gone with a thread that never ran, and nothing retries.
  const auto refuse = [this]() noexcept {
    phase_ = nullptr;
    mpc_spawn_refused_ = true;
    return false;
  };
  try {
    const auto threads = rtc::SelectThreadConfigs();
    mpc::MpcThreadLaunchConfig launch{};
    launch.main = threads.mpc.main;
    launch.target_frequency_hz = 1.0 / (cfg_.mpc.period_nodes * mpc_dt_);
    if (!handler) {
      mpc::PhaseContext ctx;
      ctx.ocp_type = cfg_.mpc.node["ocp_type"] ? cfg_.mpc.node["ocp_type"].as<std::string>() : "";
      YAML::Node factory(YAML::NodeType::Map);
      factory["mpc"] = cfg_.mpc.node;
      ctx.cost_config.horizon_length = mpc_horizon_nodes_;
      ctx.cost_config.dt = mpc_dt_;
      const mpc::MPCFactoryStatus status =
          mpc::MPCFactory::Create(factory, *mpc_model_, ctx, handler, mpc_worker_slots_.count);
      if (status.error != mpc::MPCFactoryError::kNoError || !handler) {
        RCLCPP_ERROR(logger_,
                     "[locomotion] MPCFactory::Create refused mpc.* (err=%d, init=%d, config=%d); "
                     "this run's layout profile reserves %d MPC worker slot(s) — activation "
                     "refused",
                     static_cast<int>(status.error), static_cast<int>(status.init_error),
                     static_cast<int>(status.ocp_config_error), mpc_worker_slots_.count);
        return refuse();
      }
    }
    launch.solver_threads = handler->solver_config().num_threads;
    launch.workers = mpc_worker_slots_;
    if (mpc_lockstep_) {
      // One tick per request from the RT tick's grid (the channel is this
      // controller's, opened at configure); the tick waits for the solve, so
      // its late solves are published anyway.
      launch.trigger = mpc::SolveTrigger::kExternal;
      launch.channel = &mpc_channel_;
      launch.consumer_waits = true;
    } else {
      // A timer thread of its own: it polls for the state the RT tick writes
      // on its grid and solves each once. target_frequency_hz stays the MPC
      // period (the publish rules' window).
      launch.trigger = mpc::SolveTrigger::kPeriodic;
      launch.poll_frequency_hz = 1.0 / mpc_poll_period_s_;
    }
    auto thread = std::make_unique<mpc::HandlerMPCThread>();
    thread->Configure(*mpc_model_, std::move(handler), std::move(phase_owned_));
    if (mpc_lockstep_) {
      thread->SetConsumedWindowOffsetNs(
          static_cast<std::uint64_t>(mpc_delivery_ticks_ * tick_dt_ns_));
    }
    thread->Init(mpc_manager_, launch);
    // A record of an earlier thread run is not this one's: the RT tick reads
    // "none" until this thread writes its first (thread start orders the two
    // writers).
    mpc_solve_record_.StartWrite() = mpc::SolveRecord{};
    mpc_solve_record_.FinishWrite();
    thread->SetSolveRecordSink(&mpc_solve_record_);
    // This thread's lock-step wait counts start here (no tick of it has run).
    mpc_coalesced_base_ = mpc_channel_.CoalescedRequests();
    mpc_held_waits_.store(0, std::memory_order_relaxed);
    mpc_wait_timeout_count_ = 0;
    mpc_wait_timeout_.Store(MpcWaitTimeout{});
    if (!mpc_lockstep_) {
      // The state store may hold an earlier thread's last state: a polling
      // loop would solve it the moment it starts.
      thread->DiscardStoredState();
    }
    thread->Start();
    // One thread too: its loop entry can refuse (thread count, layout).
    if (!AwaitMpcPool(*thread)) {
      RCLCPP_ERROR(logger_,
                   "[locomotion] the MPC thread refused its %d-thread solver set-up (reason "
                   "on stderr) — activation refused",
                   launch.solver_threads);
      thread->StopAndJoin();
      return refuse();
    }
    mpc_thread_ = std::move(thread);
    RCLCPP_INFO(logger_,
                "[locomotion] MPC thread started: core=%d prio=%d %.2f Hz (%s), %d solver "
                "thread(s)",
                launch.main.cpu_core, launch.main.sched_priority, launch.target_frequency_hz,
                mpc_lockstep_ ? "on the tick's request" : "polled on its own timer",
                launch.solver_threads);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_, "[locomotion] the MPC thread could not start: %s", e.what());
    return refuse();
  }
  return true;
}

void LocomotionController::ReleaseTriggerTick() noexcept {
  // The channel's contract (rtc_mpc solve_trigger_channel.hpp): disarm before
  // the thread is paused or stopped. A lock-step tick waiting on the channel
  // wakes with "cancelled" at once and finishes its tick (the QP, the logs: a
  // few ms); a free run has no channel open and the disarm does nothing. Wait
  // for the tick to leave Compute, bounded so a stuck tick cannot hold the
  // nrt executor for the wait timeout itself.
  mpc_channel_.Disarm();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
  while (in_compute_.load(std::memory_order_acquire) &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
}

void LocomotionController::PauseMpc() noexcept {
  StopCommandTimer();  // its writer is the paused thread's phase manager
  mpc_manager_.SetEnabled(false);
  if (mpc_thread_) {
    ReleaseTriggerTick();
    mpc_thread_->Pause();
  }
}

void LocomotionController::StopMpcThread() noexcept {
  StopCommandTimer();  // before the thread: the timer writes its phase manager
  mpc_manager_.SetEnabled(false);
  mpc_timing_timer_.reset();
  mpc_timing_cb_group_.reset();
  if (mpc_thread_) {
    ReleaseTriggerTick();
    mpc_thread_->StopAndJoin();
    mpc_thread_.reset();
    phase_ = nullptr;  // owned by the thread
  }
  StoreMpcCounters();        // zeros: no thread
  mpc_failed_reported_ = 0;  // a later thread counts from 0
  mpc_timeouts_reported_ = 0;
  mpc_timing_ticks_ = 0;
}

void LocomotionController::LogMpcTick() noexcept {
  if (!mpc_thread_) {
    return;
  }
  StoreMpcCounters();
  mpc_thread_->TimingProducer().Drain([this](const rtc::RtTickTimingSample& s) {
    if (mpc_timing_logger_.IsOpen()) {
      mpc_timing_logger_.Log(s);
    }
  });
  const std::uint64_t nonfinite = cmd_nonfinite_outputs_.load(std::memory_order_relaxed);
  if (nonfinite > cmd_nonfinite_reported_) {
    RCLCPP_WARN(logger_,
                "[locomotion] the command filter put out a non-finite value on %lu tick(s); the "
                "planner kept the previous command",
                static_cast<unsigned long>(nonfinite - cmd_nonfinite_reported_));
    cmd_nonfinite_reported_ = nonfinite;
  }
  const std::uint64_t failed = mpc_thread_->FailedSolves();
  if (failed > mpc_failed_reported_) {
    RCLCPP_WARN(logger_, "[locomotion] %lu MPC solve(s) failed (total %lu, last error %d)",
                static_cast<unsigned long>(failed - mpc_failed_reported_),
                static_cast<unsigned long>(mpc_thread_->TotalSolves()),
                mpc_thread_->LastSolveErrorCode());
    mpc_failed_reported_ = failed;
  }
  // A lock-step wait past its timeout latched the fault on the RT tick, which
  // cannot log; it is named here. Outside the enabled gate below: a pause
  // right after the timeout must not hold the line back.
  const MpcWaitTimeout timeout = mpc_wait_timeout_.Load();
  if (timeout.count > mpc_timeouts_reported_) {
    RCLCPP_ERROR(logger_,
                 "[locomotion] %lu lock-step MPC wait(s) timed out (last: %.0f ms for the solve "
                 "requested at tick %lu; wait_timeout_s %g) — %s, /rtc_cm/reset_fault to resume",
                 static_cast<unsigned long>(timeout.count - mpc_timeouts_reported_),
                 static_cast<double>(timeout.wait_ns) * 1e-6,
                 static_cast<unsigned long>(timeout.trigger_tick), cfg_.mpc.wait_timeout_s,
                 timeout.latched ? "fault latched (mpc_wait)" : "a fault was already latched");
    mpc_timeouts_reported_ = timeout.count;
  }
  constexpr std::uint64_t kInfoEveryTicks = 10;
  if (mpc_manager_.Enabled() && ++mpc_timing_ticks_ % kInfoEveryTicks == 0) {
    const auto stats = mpc_manager_.GetSolveStats();
    RCLCPP_INFO(logger_,
                "[locomotion] mpc: solves %lu (failed %lu, deadline miss %lu, withheld %lu, "
                "overrun %lu), solve p50 %.1f ms p99 %.1f ms; refused: epoch %lu state %lu age %lu "
                "dim %lu implausible %lu (last check %u, held %lu); riccati: gain node clamps %lu, "
                "feedback skips %lu",
                static_cast<unsigned long>(mpc_thread_->TotalSolves()),
                static_cast<unsigned long>(failed),
                static_cast<unsigned long>(mpc_thread_->DeadlineMissCount()),
                static_cast<unsigned long>(mpc_thread_->WithheldCount()),
                static_cast<unsigned long>(MpcOverruns()), static_cast<double>(stats.p50_ns) * 1e-6,
                static_cast<double>(stats.p99_ns) * 1e-6,
                static_cast<unsigned long>(mpc_manager_.EpochRejections()),
                static_cast<unsigned long>(mpc_manager_.StateEpochRejections()),
                static_cast<unsigned long>(mpc_manager_.PolicyAgeRejections()),
                static_cast<unsigned long>(mpc_manager_.DimensionRejections()),
                static_cast<unsigned long>(plausibility_rejects_.load(std::memory_order_relaxed)),
                static_cast<unsigned>(last_reject_check_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(plan_holds_.load(std::memory_order_relaxed)),
                static_cast<unsigned long>(mpc_manager_.GainNodeClamps()),
                static_cast<unsigned long>(mpc_manager_.FeedbackSkips()));
  }
}

// ── The tick (RT thread) ─────────────────────────────────────────────────────

void LocomotionController::WriteMpcState() noexcept {
  mpc_manager_.SetContactMask(contact_mask_);
  mpc::ContactFacts facts;
  if (contact_observer_) {
    facts = contact_gate_.Facts(static_cast<double>(tick_dt_ns_) * 1e-9);
  }
  // Idle follows no plan, whatever it sampled.
  facts.schedule_revision =
      wbc_ref_.valid && ref_source_ != ReferenceSource::kIdle ? wbc_ref_.schedule_revision : 0;
  mpc_manager_.SetContactFacts(facts);
  mpc_manager_.WriteState(qp_state_.q, qp_state_.v, mpc_t_ns_, measured_.sequence);
}

void LocomotionController::RestartMpcStream() noexcept {
  // The gait first, then the epoch: a solve of the new stream must not run on
  // the old schedule.
  if (phase_ != nullptr) {
    phase_->RequestReset();
  }
  mpc_manager_.SetStateEpoch(++mpc_state_epoch_);
  mpc_manager_.RestartStand();
  // The grid restarts with the stream's first latched tick; a solve still
  // running answers its request (the manager refuses its plan by epoch) — the
  // lock-step's next grid tick waits for it before it triggers, a free run's
  // request behind it is coalesced.
  mpc_grid_known_ = false;
  wbc_ref_ = mpc::WbcReference{};
  u_fb_norm_ = 0.0;
  rejected_plan_id_ = 0;
  ForgetFollowedPlans();
  ref_source_ = ReferenceSource::kIdle;
  ApplyContactMask(all_contacts_mask_);
}

void LocomotionController::LockstepTick(const ControllerState& state) noexcept {
  const std::uint64_t it = state.iteration;
  mpc_wait_us_ = 0.0;
  // 1. A solve requested L ticks ago is due: wait for it, whatever the state
  //    source says this tick (the plan's age must not depend on it).
  if (mpc_trigger_outstanding_ &&
      it >= mpc_trigger_iter_ + static_cast<std::uint64_t>(mpc_delivery_ticks_)) {
    WaitForSolve();
  }
  // The command filter on the tick clock, every cmd_step_ticks_ ticks, with or
  // without a usable state (the input decays to rest on its own schedule).
  if (cmd_step_ticks_ > 0 && it % static_cast<std::uint64_t>(cmd_step_ticks_) == 0) {
    StepCommandOnTick();
  }
  if (fault_latched_tick_ || !(source_ok_ && reference_latched_)) {
    return;  // no plan to follow, nothing to send; the grid keeps its origin
  }
  // 2. The due plan (the manager's delivery delay makes it due now) before a
  //    new request can overwrite the buffer behind it.
  FollowPlan(state);
  if (fault_latched_tick_) {
    return;
  }
  // 3. The grid: the stream's first latched tick is its origin.
  if (!mpc_grid_known_) {
    mpc_grid_known_ = true;
    mpc_grid_origin_ = it;
  }
  if (!MpcGridTick(it - mpc_grid_origin_, static_cast<std::uint64_t>(mpc_period_ns_),
                   static_cast<std::uint64_t>(tick_dt_ns_))) {
    return;
  }
  if (mpc_trigger_outstanding_) {
    WaitForSolve();  // L < N never reaches here busy; a restart's old solve can
    if (fault_latched_tick_) {
      return;
    }
  }
  if (cmd_step_ticks_ > 0 && phase_ != nullptr) {
    phase_->SetCommand(cmd_latest_);  // the planner reads it at this solve, no other
  }
  WriteMpcState();
  mpc_channel_.RequestSolve();
  mpc_trigger_outstanding_ = mpc_channel_.Armed();
  mpc_trigger_iter_ = it;
}

void LocomotionController::FreeRunTick(const ControllerState& state) noexcept {
  if (!(source_ok_ && reference_latched_)) {
    // No plan to follow, nothing to send; the grid keeps its origin. A grid
    // tick without a usable state is skipped, as the lock-step's: the next
    // solve is a period later (the source's bad-tick budget bounds a run).
    return;
  }
  FollowPlan(state);  // may latch the fault (a plan lost off a still double support)
  if (fault_latched_tick_) {
    return;
  }
  // The grid, as the lock-step's: the stream's first latched tick is its
  // origin. The state goes out on it alone, so every solve's observation is a
  // grid tick; nothing is requested — the MPC thread's own timer finds the
  // state (a solve still running finds the newest one when it is done, and
  // counts the ones it never saw).
  const std::uint64_t it = state.iteration;
  if (!mpc_grid_known_) {
    mpc_grid_known_ = true;
    mpc_grid_origin_ = it;
  }
  if (!MpcGridTick(it - mpc_grid_origin_, static_cast<std::uint64_t>(mpc_period_ns_),
                   static_cast<std::uint64_t>(tick_dt_ns_))) {
    return;
  }
  WriteMpcState();
  mpc_trigger_iter_ = it;
}

void LocomotionController::WaitForSolve() noexcept {
  const auto t0 = std::chrono::steady_clock::now();
  const auto status = mpc_channel_.WaitIdle(mpc_wait_timeout_ns_);
  const auto waited = std::chrono::steady_clock::now() - t0;
  const auto waited_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(waited).count();
  mpc_wait_us_ = std::chrono::duration<double, std::micro>(waited).count();
  ++mpc_wait_count_;
  mpc_trigger_outstanding_ = false;
  // The overrun: this wait held the tick past its period (a timeout too). A
  // deactivation's release is not the solve being late.
  if (status != mpc::SolveTriggerChannel::WaitStatus::kCancelled && waited_ns > tick_dt_ns_) {
    mpc_held_waits_.fetch_add(1, std::memory_order_relaxed);
  }
  if (status == mpc::SolveTriggerChannel::WaitStatus::kTimeout) {
    // Latch does nothing over a fault already latched: the line says which.
    mpc_wait_timeout_.Store(MpcWaitTimeout{++mpc_wait_timeout_count_,
                                           static_cast<std::uint64_t>(waited_ns), mpc_trigger_iter_,
                                           !fault_latched_tick_});
    Latch(FaultCause::kMpcWait);
  }
}

void LocomotionController::FollowPlan(const ControllerState& state) noexcept {
  u_fb_norm_ = 0.0;
  // A plan refused once stays refused for every later sample of it.
  const bool sampled = mpc_manager_.SampleReference(qp_state_.q, qp_state_.v, mpc_t_ns_, wbc_ref_);
  RecordSample(sampled);
  bool usable = sampled && wbc_ref_.plan_id != rejected_plan_id_;
  if (usable) {
    if (const std::uint8_t check = Plausible(wbc_ref_, &sample_diag_.checked); check != 0) {
      sample_diag_.check = check;
      NoteRefusal(check);
      usable = HoldEarlierPlan();
    }
  }
  if (!usable) {
    wbc_ref_.valid = false;
  }
  const bool all_support = wbc_ref_.contact_mask == all_contacts_mask_;
  if (ref_source_ == ReferenceSource::kIdle) {
    // A published plan with every contact in support is a plan to stand on:
    // the producer's publish rules (a cold solve only once converged, else
    // the consumed nodes' residual) are the gate. (Under the E-STOP this is
    // not reached: nothing is latched, so nothing is followed.)
    if (!(usable && all_support)) {
      return;
    }
  } else if (!usable) {
    LosePlan(state);
    return;
  }
  ref_source_ = all_support ? ReferenceSource::kStand : ReferenceSource::kWalk;
  if (wbc_ref_.plan_id != followed_id_) {
    followed_before_id_ = followed_id_;
    followed_id_ = wbc_ref_.plan_id;
  }
  CopyPlan();
  ApplyPlannedContacts(wbc_ref_.contact_mask);
}

void LocomotionController::ForgetFollowedPlans() noexcept {
  followed_id_ = 0;
  followed_before_id_ = 0;
}

void LocomotionController::NoteRefusal(std::uint8_t check) noexcept {
  last_reject_check_.store(check, std::memory_order_relaxed);
  rejected_plan_id_ = wbc_ref_.plan_id;
  plausibility_rejects_.fetch_add(1, std::memory_order_relaxed);
}

void LocomotionController::RecordSample(bool sampled) noexcept {
  auto& s = sample_diag_;  // cleared at the top of the tick
  if (!sampled) {
    return;
  }
  const auto& r = wbc_ref_;
  s.plan_id = r.plan_id;
  s.converged = r.converged;
  s.iterations = r.iterations;
  s.prim_inf = r.prim_inf;
  s.prim_head = r.prim_inf_head;
  s.prim_node = r.prim_inf_node;
  s.dual_inf = r.dual_inf;
  s.mask = r.contact_mask;
  s.progress = r.progress;
  for (std::size_t j = 0; j < nb_; ++j) {  // a sample is finite (the manager's rule)
    const double a = std::abs(r.a_ref[6 + j]);
    if (a > s.a_joint_max) {
      s.a_joint_max = a;
      s.a_joint_idx = static_cast<std::int32_t>(j);
    }
  }
  MaxJointDelta(r, s.dq_max, s.dq_joint);
}

void LocomotionController::MaxJointDelta(const mpc::WbcReference& r, double& dq,
                                         std::int32_t& joint) const noexcept {
  dq = std::numeric_limits<double>::quiet_NaN();
  joint = -1;
  if (r.nq != info_.nq || r.nv != info_.nv) {
    return;  // another layout: q_ref's slots are not this model's joints
  }
  for (std::size_t j = 0; j < nb_; ++j) {
    const double d = std::abs(r.q_ref[7 + j] - qp_state_.q(static_cast<Eigen::Index>(7 + j)));
    if (joint < 0 || d > dq) {
      dq = d;
      joint = static_cast<std::int32_t>(j);
    }
  }
}

void LocomotionController::DescribeJointRefusal(const mpc::WbcReference& r,
                                                LocomotionPlanCheckDiag& d) const noexcept {
  const double delta = cfg_.mpc.sanity_joint_delta_rad;  // > 0 (the schema)
  const bool saturate = cfg_.mpc.sanity_joint_gap_saturate;
  double worst = 0.0;
  for (std::size_t j = 0; j < nb_; ++j) {
    const double q = r.q_ref[7 + j];
    const double q_now = qp_state_.q(static_cast<Eigen::Index>(7 + j));
    // Check 5's own condition says which joints it refuses (a NaN is refused).
    if (q >= joint_lo_[j] - delta && q <= joint_hi_[j] + delta &&
        (saturate || std::abs(q - q_now) <= delta)) {
      continue;
    }
    ++d.reject_n;
    const std::array<double, 3> past{(joint_lo_[j] - delta) - q, q - (joint_hi_[j] + delta),
                                     std::abs(q - q_now) - delta};
    const std::size_t bounds = saturate ? 2 : past.size();  // the gap refuses nothing then
    std::size_t k = 0;
    for (std::size_t i = 1; i < bounds; ++i) {
      if (past[i] > past[k]) {
        k = i;
      }
    }
    const double excess = past[k] / delta;
    if (d.reject_joint < 0 ||
        excess > worst) {  // the first refused joint unless one is past by more
      worst = excess;
      d.reject_joint = static_cast<std::int32_t>(j);
      d.reject_q = q;
      d.reject_kind = static_cast<std::uint8_t>(k + 1);
    }
  }
}

bool LocomotionController::HoldEarlierPlan() noexcept {
  // Only the plan followed before the refused one (none in idle): the
  // manager's earlier plan may be one this controller never followed.
  const std::uint64_t before =
      rejected_plan_id_ == followed_id_ ? followed_before_id_ : followed_id_;
  if (mpc_manager_.EarlierPlanId() != before ||
      !mpc_manager_.RejectActivePlan(qp_state_.q, qp_state_.v, mpc_t_ns_, wbc_ref_)) {
    return false;
  }
  // Followed before, but it is checked again on this tick (a refusal like any other).
  LocomotionPlanCheckDiag held{};
  const std::uint8_t check = Plausible(wbc_ref_, &held);
  auto& s = sample_diag_;
  s.hold_check = static_cast<std::int8_t>(check);
  s.hold_joint = held.reject_joint;
  std::int32_t unused = -1;
  MaxJointDelta(wbc_ref_, s.hold_dq_max, unused);
  if (check != 0) {
    NoteRefusal(check);
    return false;
  }
  plan_holds_.fetch_add(1, std::memory_order_relaxed);
  return true;
}

std::uint8_t LocomotionController::Plausible(const mpc::WbcReference& r,
                                             LocomotionPlanCheckDiag* detail) const noexcept {
  // 0 = plausible; otherwise the number of the check that failed (logged).
  // Only what makes a plan unusable as data is refused: every comparison is
  // written so that a NaN fails it. What a plan asks for — how far the base is
  // from the measured one, its height and speed, the size of its contact
  // forces, its accelerations — is not judged: the QP bounds what the robot is
  // asked to do, and a bound on the plan refused the plans of a pushed robot
  // that was still upright. The numbers 4, 6, 7, 8, 9, 10 and 11 are retired
  // so that a logged number keeps its meaning.
  const auto& s = cfg_.mpc;
  if (r.nq != info_.nq || r.nv != info_.nv) {
    return 1;
  }
  if (r.contact_mask == 0 || (r.contact_mask & ~all_contacts_mask_) != 0) {
    return 2;  // no support, or a contact the model does not have
  }
  const Eigen::Quaterniond q_ref(r.q_ref[6], r.q_ref[3], r.q_ref[4], r.q_ref[5]);
  if (!(std::abs(q_ref.squaredNorm() - 1.0) < kQuaternionTolerance)) {
    return 3;
  }
  if (detail != nullptr) {
    // Logged, not judged.
    const Eigen::Quaterniond q_meas(qp_state_.q(6), qp_state_.q(3), qp_state_.q(4), qp_state_.q(5));
    detail->quat_dist = q_ref.angularDistance(q_meas);
    std::array<double, LocomotionDiagLogPod::kMaxContacts> z{};
    const std::size_t nc = ContactHeights(z);
    // Over the plan's own stance contacts, as the reference states the height
    // (rtc_mpc SupportLevel); check 2 above left the mask with one at least.
    double support = 0.0;
    static_cast<void>(mpc::SupportLevel(z.data(), nc, r.contact_mask, support));
    detail->height = r.q_ref[2] - support;
  }
  for (std::size_t j = 0; j < nb_; ++j) {
    const double q = r.q_ref[7 + j];
    const double q_now = qp_state_.q(static_cast<Eigen::Index>(7 + j));
    if (!(q >= joint_lo_[j] - s.sanity_joint_delta_rad &&
          q <= joint_hi_[j] + s.sanity_joint_delta_rad &&
          (s.sanity_joint_gap_saturate || std::abs(q - q_now) <= s.sanity_joint_delta_rad))) {
      if (detail != nullptr) {
        DescribeJointRefusal(r, *detail);  // the loop stops here, at the first in body order
      }
      return 5;
    }
  }
  return 0;
}

double LocomotionController::PushingFeedbackScale() const noexcept {
  const auto& r = wbc_ref_;
  double scale = 1.0;
  std::size_t iz = 2;
  for (const auto& c : cfg_.model.contacts) {
    if (iz < static_cast<std::size_t>(std::max(r.n_contact_vars, 0))) {
      const double plan = std::max(r.wrench_ref[iz], 0.0);
      const double fb = r.wrench_fb[iz];
      if (plan + fb < 0.0) {
        scale = std::min(scale, plan / -fb);
      }
    }
    iz += static_cast<std::size_t>(c.dim);
  }
  return scale;
}

void LocomotionController::CopyPlan() noexcept {
  using ConstMap = Eigen::Map<const Eigen::VectorXd>;
  auto& r = wbc_ref_;
  ref_.q_des = ConstMap(r.q_ref.data(), ref_.q_des.size());
  ref_.v_des = ConstMap(r.v_ref.data(), ref_.v_des.size());
  ref_.a_des = ConstMap(r.a_ref.data(), ref_.a_des.size());
  if (cfg_.mpc.riccati_enabled) {
    // One feedback, so one factor for all of it (wbc_reference.hpp).
    if (const double scale = PushingFeedbackScale(); scale < 1.0) {
      for (double& a : r.u_fb_acc) {
        a *= scale;
      }
      for (double& w : r.wrench_fb) {
        w *= scale;
      }
      sample_diag_.fb_push_scale = scale;
    } else if (std::isfinite(mpc_manager_.FeedbackCapScale())) {
      sample_diag_.fb_push_scale = 1.0;
    }
    const ConstMap u_fb(r.u_fb_acc.data(), ref_.a_des.size());
    ref_.a_des += u_fb;
    u_fb_norm_ = u_fb.norm();
    sample_diag_.fb_cap_scale = mpc_manager_.FeedbackCapScale();
    sample_diag_.fb_cap_block = mpc_manager_.FeedbackCapBlock();
  }
  if (cfg_.mpc.sanity_joint_gap_saturate) {
    SaturateJointGap();
  }
  ref_.tau_ff.setZero();
  ref_.lambda_des.setZero();
  const Eigen::Index nl = std::min<Eigen::Index>(ref_.lambda_des.size(), r.n_contact_vars);
  ref_.lambda_des.head(nl) = ConstMap(r.wrench_ref.data(), nl);
  if (cfg_.mpc.riccati_enabled) {  // the same feedback's other half (wbc_reference.hpp)
    ref_.lambda_des.head(nl) += ConstMap(r.wrench_fb.data(), nl);
  }
  // A contact pushes: a normal force the plan has pulling is followed as none
  // (the feedback alone never gets one here but by rounding).
  Eigen::Index offset = 0;
  for (const auto& c : cfg_.model.contacts) {
    const Eigen::Index iz = offset + 2;
    if (iz < nl && ref_.lambda_des(iz) < 0.0) {
      ref_.lambda_des(iz) = 0.0;
    }
    offset += static_cast<Eigen::Index>(c.dim);
  }
}

void LocomotionController::SaturateJointGap() noexcept {
  const double delta = cfg_.mpc.sanity_joint_delta_rad;
  auto& s = sample_diag_;
  s.sat_joints = 0;
  for (std::size_t j = 0; j < nb_; ++j) {
    const auto iq = static_cast<Eigen::Index>(7 + j);
    const auto iv = static_cast<Eigen::Index>(6 + j);
    const double q_now = qp_state_.q(iq);
    const double gap = ref_.q_des(iq) - q_now;
    if (std::abs(gap) <= delta) {
      continue;
    }
    ref_.q_des(iq) = q_now + std::copysign(delta, gap);
    // The plan's rates belong to the pose it is not given. The base loses the
    // acceleration that went with the joint's, or the two would ask for
    // contact forces the plan does not have (wbc_reference.hpp).
    ref_.v_des(iv) = 0.0;
    ref_.a_des.head<6>() -= ref_.a_des(iv) * Eigen::Map<const Eigen::Matrix<double, 6, 1>>(
                                                 wbc_ref_.base_of_joint_acc[j].data());
    ref_.a_des(iv) = 0.0;
    if (s.sat_joints == 0 || std::abs(gap) > s.sat_dq_max) {
      s.sat_dq_max = std::abs(gap);
    }
    ++s.sat_joints;
  }
}

void LocomotionController::ApplyContactMask(std::uint32_t mask) noexcept {
  planned_mask_ = mask;
  if (contact_observer_) {
    // Not the plan's schedule any more: no contact is waited on, none is held
    // early, and every anchor pulls with its full gains again.
    contact_gate_.Reset();
    contact_observer_->Reset();
    if (rtc::tsid::ContactConstraint* rows = qp_.ContactRows()) {
      for (std::size_t c = 0; c < contact_frames_full_.size(); ++c) {
        rows->SetAnchorStiffness(c, Eigen::Matrix<double, 6, 1>::Ones());
      }
    }
  }
  WriteContactSet(mask);
}

void LocomotionController::ApplyPlannedContacts(std::uint32_t planned) noexcept {
  planned_mask_ = planned;
  if (!contact_observer_) {
    WriteContactSet(planned);
    return;
  }
  // Whole ticks, rounded down: the plan's own lift-off comes within a tick of
  // its support's end and is not to be held. A value that is no plan's
  // (not finite, over an hour) counts as none, here and below.
  constexpr double kMaxPlanS = 3600.0;
  const double support_s = wbc_ref_.landing_support_s;
  const double tick_s = static_cast<double>(tick_dt_ns_) * 1e-9;
  contact_gate_.SetPlannedSupport(support_s > 0.0 && support_s < kMaxPlanS
                                      ? static_cast<int>(std::floor(support_s / tick_s + 1e-6))
                                      : 0);
  // Whole ticks, rounded up: the first tick the plan has the contact closed.
  std::array<int, locomotion::kMaxGateContacts> touch_down{};
  for (std::size_t c = 0; c < std::min(touch_down.size(), wbc_ref_.touch_down_in_s.size()); ++c) {
    const double in_s = wbc_ref_.touch_down_in_s[c];
    if (in_s > 0.0 && in_s < kMaxPlanS) {
      touch_down[c] = std::max(static_cast<int>(std::ceil(in_s / tick_s - 1e-6)), 1);
    }
  }
  contact_gate_.SetPlannedTouchDowns(touch_down);
  // The observation meets the plan before the gate (contact_gate.hpp).
  const locomotion::ContactGateOutput g = contact_gate_.Step(
      planned, locomotion::ObservationForGate(contact_obs_, planned, contact_gate_,
                                              contact_frames_full_.size()));
  // Never a contact the model does not have, never fewer than the plan holds.
  const std::uint32_t mask = (g.mask | planned) & all_contacts_mask_;
  // A contact the support hold keeps closed is the plan's for the estimator's
  // prior too (EstimatorPrior): the plan holds it again once its clock catches up.
  planned_mask_ = planned | (g.support_hold & all_contacts_mask_);
  if (rtc::tsid::ContactConstraint* rows = qp_.ContactRows()) {
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    // Roll / pitch free while the sole settles (rows 3, 4 of the 6D error).
    const Vec6 settle = (Vec6() << 1.0, 1.0, 1.0, 0.0, 0.0, 1.0).finished();
    for (std::size_t c = 0; c < contact_frames_full_.size(); ++c) {
      const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
      if ((g.free & bit) != 0) {
        rows->SetAnchorStiffness(c, Vec6::Zero());
      } else if ((g.settle & bit) != 0) {
        rows->SetAnchorStiffness(c, settle);
      } else {
        rows->SetAnchorStiffness(c, Vec6::Ones());
      }
      if ((g.relatch & bit) != 0) {
        rows->Relatch(c);
      }
    }
  }
  WriteContactSet(mask);
}

void LocomotionController::WriteContactSet(std::uint32_t mask) noexcept {
  const int nc = static_cast<int>(contact_frames_full_.size());
  for (int i = 0; i < nc; ++i) {
    contacts_.SetActivationTarget(i, ((mask >> static_cast<unsigned>(i)) & 1U) != 0 ? 1.0 : 0.0,
                                  0.0);
  }
  contacts_.UpdateActivation(static_cast<double>(tick_dt_ns_) * 1e-9);
  contacts_.RecomputeActive(qp_.Contacts());
  contact_mask_ = mask;
}

std::size_t LocomotionController::ContactHeights(
    std::array<double, LocomotionDiagLogPod::kMaxContacts>& z) const noexcept {
  const std::size_t nc = std::min(contact_frames_full_.size(), z.size());
  for (std::size_t c = 0; c < nc; ++c) {
    z[c] = full_data_->oMf[contact_frames_full_[c]].translation().z();
  }
  return nc;
}

void LocomotionController::LosePlan(const ControllerState& state) noexcept {
  ForgetFollowedPlans();
  // The pose guard with the stance checks (header): a still double support
  // the guard passes is re-latched at once; anything else is the fault — a
  // swing foot cannot wait for the robot to settle.
  if (GuardPose(/*stance=*/true) == 0) {
    ref_source_ = ReferenceSource::kIdle;
    // A solve under way started from the stand that is lost: its plan is not
    // one for the stand latched below.
    mpc_manager_.RestartStand();
    ApplyContactMask(all_contacts_mask_);
    reference_latched_ = false;
    LatchReference(state);
  } else {
    Latch(FaultCause::kPlanLoss);
  }
}

}  // namespace integrated_bringup
