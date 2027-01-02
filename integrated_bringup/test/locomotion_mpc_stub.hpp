// The MPC seams of the locomotion_controller tests: the controller's test
// access, a stub handler whose plans are the measured state at rest, and the
// installed configuration with the MPC on. Header-only, shared by the MPC tests
// and the allocation gate.
#ifndef INTEGRATED_BRINGUP_TEST_LOCOMOTION_MPC_STUB_HPP_
#define INTEGRATED_BRINGUP_TEST_LOCOMOTION_MPC_STUB_HPP_

#include "locomotion_controller_rig.hpp"
#include "rtc_mpc/feedback/base_feedback_gain.hpp"
#include "rtc_mpc/handler/mpc_handler_base.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/reference/stage_reference.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/center-of-mass.hpp>
#pragma GCC diagnostic pop

#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string_view>
#include <thread>
#include <utility>

namespace integrated_bringup {

// The seams the tests need into the controller's MPC.
struct LocomotionControllerTestAccess {
  static bool Spawn(LocomotionController& c, std::unique_ptr<rtc::mpc::MPCHandlerBase> h) {
    return c.SpawnMpcThread(std::move(h));
  }

  /// The model the MPC's handlers are built on (MPC enabled).
  static const rtc::mpc::RobotModelHandler& MpcModel(const LocomotionController& c) {
    return *c.mpc_model_;
  }

  static std::uint32_t StateEpoch(const LocomotionController& c) { return c.mpc_state_epoch_; }

  /// The last state the controller wrote for the MPC thread.
  static rtc::mpc::SupportStretch StretchRule(const LocomotionController& c) {
    return c.support_stretch_;
  }

  static rtc::mpc::MPCStateSnapshot MpcState(const LocomotionController& c) {
    return c.mpc_manager_.ReadState();
  }

  /// The control tick [s].
  static double TickS(const LocomotionController& c) {
    return static_cast<double>(c.tick_dt_ns_) * 1e-9;
  }

  static std::uint32_t EstimatorPrior(const LocomotionController& c) { return c.EstimatorPrior(); }

  // The MPC counters as the 1 Hz timer reads them, and the timer itself.
  static std::uint64_t Overruns(const LocomotionController& c) { return c.MpcOverruns(); }

  static std::uint64_t WaitTimeouts(const LocomotionController& c) {
    return c.mpc_wait_timeout_.Load().count;
  }

  static std::uint64_t LastTimeoutWaitNs(const LocomotionController& c) {
    return c.mpc_wait_timeout_.Load().wait_ns;
  }

  static std::uint64_t LastTimeoutTriggerTick(const LocomotionController& c) {
    return c.mpc_wait_timeout_.Load().trigger_tick;
  }

  static bool LastTimeoutLatched(const LocomotionController& c) {
    return c.mpc_wait_timeout_.Load().latched;
  }

  static std::uint64_t TimeoutsReported(const LocomotionController& c) {
    return c.mpc_timeouts_reported_;
  }

  static void LogMpcTick(LocomotionController& c) { c.LogMpcTick(); }

  // The velocity command's subscription callbacks, called as the executor
  // would, and the slot they write.
  static void OnTwist(LocomotionController& c, const geometry_msgs::msg::Twist& m) {
    c.OnVelocityCommand(m);
  }

  static void OnJoy(LocomotionController& c, const sensor_msgs::msg::Joy& m) { c.OnJoyCommand(m); }

  static void OnExternalWrench(LocomotionController& c,
                               const geometry_msgs::msg::WrenchStamped& m) {
    c.OnExternalWrench(m);
  }

  static RawVelocityCommandSample RawCommand(const LocomotionController& c) {
    return c.raw_command_.Load();
  }

  static const rtc::tsid::ContactState& Contacts(const LocomotionController& c) {
    return c.contacts_;
  }

  /// The per-axis scale of contact `i`'s anchor gain in the QP's contact rows.
  static Eigen::Matrix<double, 6, 1> AnchorStiffness(const LocomotionController& c, std::size_t i) {
    return c.qp_.ContactRows()->AnchorStiffness(i);
  }

  /// The controller's model epoch moves on; the source keeps reporting the old
  /// one — the next tick's state is "of another model" (kModelEpoch).
  static void BumpModelEpoch(LocomotionController& c) { ++c.model_epoch_; }

  /// The packed E-STOP word (bit 0 active, the rest the edge count).
  static std::uint32_t EstopWord(const LocomotionController& c) {
    return c.estop_state_.load(std::memory_order_acquire);
  }

  /// The body channel whose joint is the reduced model's first (the stub's
  /// joint_offset moves that joint of the plan).
  static int ChannelOfFirstReducedJoint(const LocomotionController& c) {
    const auto& body = c.Indices().body;
    for (int k = 0; k < body.num_channels; ++k) {
      if (body.joint[static_cast<std::size_t>(k)] == c.reduced_to_full_.front()) {
        return k;
      }
    }
    return -1;
  }

  /// Reduced (body) joint j's slot in the full joint order (what the inekf source is given).
  static const std::vector<int>& ReducedToFull(const LocomotionController& c) {
    return c.reduced_to_full_;
  }

  /// The dynamics model's state the tick handed the WBC and the MPC.
  static const rtc::tsid::ControlState& QpState(const LocomotionController& c) {
    return c.qp_state_;
  }

  /// The plausibility check of `r` against the last tick's state: 0 or the failed check.
  static std::uint8_t Check(const LocomotionController& c, const rtc::mpc::WbcReference& r,
                            LocomotionPlanCheckDiag* detail = nullptr) {
    return c.Plausible(r, detail);
  }

  /// Guard refusals before kPoseGuard latches (round(0.5 s · control rate)).
  static std::uint32_t GuardSettleTicks(const LocomotionController& c) {
    return c.guard_settle_ticks_;
  }

  // The CSV channels, for a suite with no drain timer spinning.
  static std::size_t DrainLogs(LocomotionController& c) { return c.log_set_.DrainAll(); }

  static std::uint64_t LogDrops(const LocomotionController& c) {
    return c.log_set_.TotalDropCount();
  }

  static std::uint64_t LogUnwritten(const LocomotionController& c) {
    return c.log_set_.TotalUnwrittenCount();
  }

  /// The registered path of `instance`, empty when it is not registered.
  static std::filesystem::path LogPath(const LocomotionController& c, std::string_view instance) {
    for (const auto& [name, path] : c.log_set_.Channels()) {
      if (name == instance) {
        return path;
      }
    }
    return {};
  }
};

}  // namespace integrated_bringup

namespace loco_rig {

constexpr int kNodes = 32;
constexpr double kNodeDt = 0.035;
constexpr int kNq = 30;
constexpr int kNv = 29;
constexpr int kNu = 35;
constexpr int kContactVars = 12;

// A handler that solves nothing: each Solve copies the snapshot into a
// standing plan (every node the measured state, at rest, the weight split
// over the two soles) whose flags and faults the test sets.
class StandingStub final : public rtc::mpc::MPCHandlerBase {
 public:
  /// @p model must outlive the stub.
  StandingStub(double weight, const rtc::mpc::RobotModelHandler& model) : weight_(weight) {
    static_cast<void>(base_gain_.Init(model));
    cfg_.publish_deadline_ms = 0.0;
    cfg_.publish_prim_tol = 0.05;
  }

  rtc::mpc::MPCInitError Init(const rtc::mpc::MPCSolverConfig&, const rtc::mpc::RobotModelHandler&,
                              const rtc::mpc::OCPLimits&,
                              const rtc::mpc::PhaseContext&) noexcept override {
    return rtc::mpc::MPCInitError::kNoError;
  }

  rtc::mpc::MPCSolveError Solve(const rtc::mpc::PhaseContext& ctx,
                                const rtc::mpc::MPCStateSnapshot& state,
                                rtc::mpc::MPCSolution& out) noexcept override {
    std::this_thread::sleep_for(std::chrono::microseconds(sleep_us.load()));
    if (gate.load() >= 0) {  // wait for the test to allow this solve (bounded)
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (gate.load() == 0 && std::chrono::steady_clock::now() < end) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (gate.load() > 0) {
        gate.fetch_sub(1);
      }
    }
    {
      const std::lock_guard<std::mutex> lock(snapshot_mutex);
      snapshots[snapshot_count % kSnapshots] = state;
      ++snapshot_count;
    }
    if (ctx.horizon != nullptr) {  // what the phase manager built from the command
      horizon_command_sequence.store(ctx.horizon->command_sequence);
      horizon_base_vx.store(ctx.horizon->stages[0].v[0]);
    }
    if (fail.load()) {
      return rtc::mpc::MPCSolveError::kSolverException;
    }
    out.horizon_length = kNodes;
    out.dt_node = kNodeDt;
    out.nq = kNq;
    out.nv = kNv;
    out.nu = kNu;
    out.nx = kNq + kNv;
    out.ndx = 2 * kNv;
    out.n_contact_vars = kContactVars;
    out.gain_nodes = 0;
    rtc::mpc::MarkSolved(out, converged.load());
    out.cold_start = false;
    out.solve_duration_ns = 1234;
    out.observation_stamp_ns = state.timestamp_ns;
    out.observation_sequence = state.sequence;
    out.observation_source_sequence = state.source_sequence;
    out.model_epoch = state.model_epoch;
    out.state_epoch = state.state_epoch;
    out.schedule_revision = revision.load();
    out.landing_support_s = landing_support.load();
    out.horizon_offset_ns = std::llround(ctx.horizon_offset * 1e9);
    if (const double gain = joint_gain.load(); gain != 0.0) {
      // Every joint-acceleration row reads the first joint's position error.
      out.gain_nodes = 1;
      out.K_riccati[0].fill(0.0);
      for (int row = kContactVars; row < kNu; ++row) {
        out.K_riccati[0][static_cast<std::size_t>(row * out.ndx + 6)] = gain;
      }
      // … and the first contact's f_y and f_z, by wrench_gain and normal_gain.
      out.K_riccati[0][static_cast<std::size_t>(out.ndx + 6)] = wrench_gain.load();
      out.K_riccati[0][static_cast<std::size_t>(2 * out.ndx + 6)] = normal_gain.load();
    }
    const std::uint32_t m = mask.load();
    const int touch_down = touch_down_node.load();
    for (int k = 0; k <= kNodes; ++k) {
      auto& q = out.q_traj[static_cast<std::size_t>(k)];
      for (int i = 0; i < kNq; ++i) {
        q[static_cast<std::size_t>(i)] = state.q[static_cast<std::size_t>(i)];
      }
      q[7] += joint_offset.load();
      q[kNq - 1] += joint_offset_last.load();
      if (zero_quaternion.load()) {
        q[3] = q[4] = q[5] = q[6] = 0.0;
      }
      out.v_traj[static_cast<std::size_t>(k)].fill(0.0);
      // A rate flipping each node is a large joint acceleration (the
      // interval means below).
      out.v_traj[static_cast<std::size_t>(k)][6] = (k % 2 == 0 ? 1.0 : -1.0) * joint_rate.load();
      out.node_mode[static_cast<std::size_t>(k)] = k < touch_down ? m : 0b11U;
      out.node_prim_inf[static_cast<std::size_t>(k)] = 0.0;
    }
    for (int k = 0; k < kNodes; ++k) {
      // The interval mean of every tangent row, as the kinodynamic handler
      // ships it — the sampler's floating-plan acceleration.
      for (int i = 0; i < kNv; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        out.a_ff_traj[static_cast<std::size_t>(k)][ii] =
            (out.v_traj[static_cast<std::size_t>(k + 1)][ii] -
             out.v_traj[static_cast<std::size_t>(k)][ii]) /
            kNodeDt;
      }
      out.u_traj[static_cast<std::size_t>(k)].fill(0.0);
      auto& l = out.lambda_traj[static_cast<std::size_t>(k)];
      l.fill(0.0);
      const double fz = fz_scale.load() * weight_;
      const int support = __builtin_popcount(m);
      for (int c = 0; c < 2; ++c) {
        if ((m >> c) & 1U) {
          l[static_cast<std::size_t>(6 * c + 2)] = fz / support;
        }
      }
      l[2] -= pull.load();  // moved from the first contact to the second
      l[8] += pull.load();
    }
    out.base_gain = out.gain_nodes > 0 &&
                    base_gain_.Compute(Eigen::Map<const Eigen::VectorXd>(out.q_traj[0].data(), kNq),
                                       out.node_mode[0], out.K_riccati[0].data(),
                                       out.K_base[0].data(), out.base_of_joint_acc[0]);
    return rtc::mpc::MPCSolveError::kNoError;
  }

  [[nodiscard]] bool Initialised() const noexcept override { return true; }

  [[nodiscard]] const rtc::mpc::MPCSolverConfig& solver_config() const noexcept override {
    return cfg_;
  }

  [[nodiscard]] std::string_view ocp_type() const noexcept override { return "kinodynamic"; }

  [[nodiscard]] int horizon_length() const noexcept override { return kNodes; }

  [[nodiscard]] int nq() const noexcept override { return kNq; }

  [[nodiscard]] int nv() const noexcept override { return kNv; }

  [[nodiscard]] int nu() const noexcept override { return kNu; }

  [[nodiscard]] int n_contact_vars() const noexcept override { return kContactVars; }

  void SeedWarmStart(const rtc::mpc::MPCSolution&) noexcept override {}

  std::atomic<std::uint64_t> revision{0};    ///< the plan's schedule_revision
  std::atomic<double> landing_support{0.0};  ///< the plan's landing_support_s [s]
  std::atomic<int> sleep_us{0};
  std::atomic<bool> converged{true};
  std::atomic<bool> fail{false};
  std::atomic<std::uint32_t> mask{0b11U};
  /// The node every plan closes both contacts from (> kNodes: none does). The
  /// forces stay the mask's.
  std::atomic<int> touch_down_node{kNodes + 1};
  std::atomic<double> joint_offset{0.0};
  std::atomic<double> joint_offset_last{0.0};  ///< [rad] the last body joint's offset
  std::atomic<bool> zero_quaternion{false};
  std::atomic<double> fz_scale{1.0};
  std::atomic<double> pull{0.0};        ///< [N] normal force moved between the soles
  std::atomic<double> joint_rate{0.0};  ///< the first joint's rate, flipping sign each node [rad/s]
  std::atomic<double> joint_gain{0.0};  ///< the first joint's Riccati gain on every joint [1/s²]
  /// The first joint's gain on the first contact's f_y [N/rad], with a joint_gain.
  std::atomic<double> wrench_gain{0.0};
  std::atomic<double> normal_gain{0.0};  ///< the same on its f_z [N/rad]
  /// −1: solve freely; n ≥ 0: n more solves, then each waits (3 s at most)
  /// until the test allows another — one plan at a time, at a known tick.
  /// The MPC thread is its only decrementer; a waiting solve counts as a
  /// deadline miss / overrun, so no test asserts those counters while closed.
  std::atomic<int> gate{-1};
  // Read back from the last Solve's horizon: the command the planner integrated.
  std::atomic<std::uint64_t> horizon_command_sequence{0};
  std::atomic<double> horizon_base_vx{0.0};  ///< node 0 base v_x [m/s]
  // The states the solves were given, the last kSnapshots (snapshot_count total).
  static constexpr std::size_t kSnapshots = 256;
  std::mutex snapshot_mutex;
  std::array<rtc::mpc::MPCStateSnapshot, kSnapshots> snapshots{};
  std::size_t snapshot_count{0};

 private:
  double weight_;
  rtc::mpc::BaseFeedbackGain base_gain_;
  rtc::mpc::MPCSolverConfig cfg_{};
};

// A stub on `ctrl`'s MPC thread (configured, not yet activated); null on a refusal.
inline StandingStub* SpawnStandingStub(LocomotionController& ctrl) {
  const double weight =
      pinocchio::computeTotalMass(ctrl.FullModel()) * ctrl.FullModel().gravity.linear().norm();
  auto stub = std::make_unique<StandingStub>(
      weight, integrated_bringup::LocomotionControllerTestAccess::MpcModel(ctrl));
  StandingStub* const raw = stub.get();
  return integrated_bringup::LocomotionControllerTestAccess::Spawn(ctrl, std::move(stub)) ? raw
                                                                                          : nullptr;
}

inline YAML::Node MpcConfig() {
  YAML::Node cfg = YAML::Clone(fx::ShippedControllerNode(kProfile, kKey));
  cfg["mpc"]["enabled"] = true;
  PinTruthWithoutObservation(cfg);
  return cfg;
}

}  // namespace loco_rig

#endif  // INTEGRATED_BRINGUP_TEST_LOCOMOTION_MPC_STUB_HPP_
