// DemoTaskController unit tests (#149); no ROS node / DDS.
//   1. URDF-backed fixture (iiwa7_leap serial profile, mirroring
//      test_task_arm_cache_equivalence's model topology): CM bring-up by hand.
//      This controller gates ALL of ComputeControl behind the combined-model
//      cache, so an empty-URDF controller would exercise none of it.
//   2. Model-less tests: E-STOP wire path without arm_handle_, LoadConfig throws.
// The arm is a perfect position tracker; the hand is optionally pinned (object).

#include "csv_log_fixture.hpp"
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_task_controller.hpp"
#include "integrated_bringup/controllers/hand_sensor_layout.hpp"
#include "integrated_bringup/support/controller_log_registration.hpp"
#include "integrated_bringup/support/virtual_tcp.hpp"
#include "integrated_bringup/support/virtual_tcp_params.hpp"
#include "max_abs.hpp"
#include "rtc_controllers/compliance/task_dynamics.hpp"  // kMinMaxDamping

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/math.hpp>
#include <pinocchio/spatial.hpp>
#pragma GCC diagnostic pop

namespace {

using integrated_bringup::DemoTaskController;
using integrated_bringup::kHandSensorValuesPerFingertipCapacity;
using integrated_bringup::VirtualTcpMode;
using rtc::ControllerOutput;
using rtc::ControllerState;

using integrated_bringup::testfx::kArmDof;
using integrated_bringup::testfx::kArmHome;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::kHandDof;
using integrated_bringup::testfx::MakeIiwa7LeapDeviceConfigs;
using integrated_bringup::testfx::MakeIiwa7LeapState;
using integrated_bringup::testfx::SetFingertipForce;
using integrated_bringup::testfx::SharedIiwa7LeapBuilder;
using integrated_bringup::testfx::SharedIiwa7LeapModelConfig;

// Zero arm_safe_position makes E-STOP motion away from kArmHome observable.
// Speeds exceed the shipped config to keep tick counts small.
const char* const kTaskYaml = R"(
arm_dof: 7
kp_translation: [5.0, 5.0, 5.0]
kp_rotation: [2.0, 2.0, 2.0]
singularity_threshold: 0.02
max_damping: 0.05
null_kp: 0.5
enable_null_space: true
control_6dof: false
trajectory_speed: 0.5
trajectory_angular_speed: 2.0
hand_trajectory_speed: 3.0
max_traj_velocity: 1.0
max_traj_angular_velocity: 4.0
hand_max_traj_velocity: 6.28
estop:
  arm_safe_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
fsm:
  pi_rotation_margin: 0.15
  contact_stop_release_eps: 0.005
  contact_stop_lpf_cutoff_hz: 20.0
command_type: "position"
topics:
  iiwa7:
    subscribe:
      - topic: "iiwa7/joint_goal"
        role: "target"
  leap:
    subscribe:
      - topic: "leap/joint_goal"
        role: "target"
logs:
  - msg_type: rtc_msgs/DeviceStateLog
    instance: iiwa7_state
  # #310: pins the TaskDiagLog msg_type against LoadConfig's closed set.
  - msg_type: integrated_bringup/TaskDiagLog
    instance: task_diag
)";

// ZYX (yaw·pitch·roll), matching DrainTargetSlot and pinocchio::rpy::matrixToRpy.
Eigen::Matrix3d RpyToMatrix(double r, double p, double y) {
  return (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

double GeodesicAngle(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle();
}

// Production bring-up order (rt_controller_node_params.cpp): system model +
// shared builder → LoadConfig → control rate → device configs.
void BringUp(
    DemoTaskController& ctrl, const std::string& yaml,
    const std::map<std::string, rtc::DeviceNameConfig>& configs = MakeIiwa7LeapDeviceConfigs()) {
  ctrl.SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl.SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl.SetControlRate(1.0 / kDt);
  ctrl.LoadConfig(YAML::Load(yaml));
  ctrl.SetDeviceNameConfigs(configs);
}

// Translation offset from `tcp0`; values[3..] are null-space references around home.
template <typename Tcp>
std::array<double, kArmDof> ArmTarget(const Tcp& tcp0, double dx, double dy, double dz,
                                      double posture_offset = 0.0) {
  std::array<double, kArmDof> target{};
  target[0] = tcp0[0] + dx;
  target[1] = tcp0[1] + dy;
  target[2] = tcp0[2] + dz;
  for (int i = 3; i < kArmDof; ++i) {
    target[static_cast<std::size_t>(i)] = kArmHome[static_cast<std::size_t>(i)] + posture_offset;
  }
  return target;
}

void ExpectArmAtHome(const ControllerOutput& out, double tol, const char* what) {
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(out.devices[0].commands[static_cast<std::size_t>(i)],
                kArmHome[static_cast<std::size_t>(i)], tol)
        << "arm joint " << i << " " << what;
  }
}

rclcpp_lifecycle::State InactiveState() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

constexpr auto kSuccess = rtc::RTControllerInterface::CallbackReturn::SUCCESS;
constexpr auto kIdlePhase = static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle);

// ── URDF-backed fixture ──────────────────────────────────────────────────────

class TaskControllerUrdfTest : public ::testing::Test {
 protected:
  /// YAML LoadConfig receives; overridden to add blocks (e.g. `force_pi_grasp`).
  virtual std::string ControllerYaml() const { return kTaskYaml; }

  /// Grasp mode from the FIRST tick. Overridable because some published grasp
  /// fields are FSM latches: "never published" differs from "published, then
  /// switched away". The default is what LoadConfig resolved.
  virtual integrated_bringup::GraspHandMode InitialMode() const {
    return ctrl_->get_gains().grasp_hand_mode;
  }

  void SetUp() override {
    ctrl_ = std::make_unique<DemoTaskController>("", DemoTaskController::Gains{});
    BringUp(*ctrl_, ControllerYaml());
    SetHandMode(InitialMode());

    state_ = MakeIiwa7LeapState();
    // First tick: cache Update + arm/hand hold self-init.
    last_out_ = ctrl_->Compute(state_);
  }

  void SetHandMode(integrated_bringup::GraspHandMode mode) {
    auto g = ctrl_->get_gains();
    g.grasp_hand_mode = mode;
    ctrl_->set_gains(g);
  }

  void SetPairForce(float fz) {
    SetFingertipForce(state_, 0, fz);
    SetFingertipForce(state_, 1, fz);
  }

  // Force-only stream: inference groups, no raw sensor lane.
  void SetForceOnlyLane(int groups = 2) {
    state_.devices[1].num_inference_groups = groups;
    state_.devices[1].num_sensor_channels = 0;
  }

  template <typename Target>
  void ExpectTcpAt(const Target& target, double tol) {
    const auto tcp = ctrl_->tcp_position();
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(tcp[i], target[i], tol) << "tcp axis " << i;
    }
  }

  // Closed-loop tick; feedback_hand=false pins the hand (object blocking it).
  ControllerOutput RunTicks(int n, bool feedback_hand = true) {
    for (int i = 0; i < n; ++i) {
      state_.iteration += 1;
      last_out_ = ctrl_->Compute(state_);
      for (int j = 0; j < kArmDof; ++j) {
        state_.devices[0].positions[static_cast<std::size_t>(j)] =
            last_out_.devices[0].commands[static_cast<std::size_t>(j)];
      }
      if (feedback_hand && last_out_.num_devices > 1 &&
          last_out_.devices[1].num_channels == kHandDof) {
        for (int j = 0; j < kHandDof; ++j) {
          state_.devices[1].positions[static_cast<std::size_t>(j)] =
              last_out_.devices[1].commands[static_cast<std::size_t>(j)];
        }
      }
    }
    return last_out_;
  }

  Eigen::Matrix3d ActualRotation() const {
    return RpyToMatrix(last_out_.actual_task_positions[3], last_out_.actual_task_positions[4],
                       last_out_.actual_task_positions[5]);
  }

  std::unique_ptr<DemoTaskController> ctrl_;
  ControllerState state_;
  ControllerOutput last_out_;
};

// ── Self-init & hold ─────────────────────────────────────────────────────────

// With no target the arm holds the measured pose and publishes the arm-tip and
// all four serial-FK fingertip TFs.
TEST_F(TaskControllerUrdfTest, SelfInitHoldsMeasuredPoseAndPublishesTf) {
  auto out = RunTicks(5);
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.num_devices, 2);
  EXPECT_EQ(out.devices[0].goal_type, rtc::GoalType::kTask);
  ExpectArmAtHome(out, 1e-6, "drifted while holding");
  EXPECT_TRUE(out.arm_tip_pose_valid);
  EXPECT_FALSE(out.virtual_tcp_pose_valid);
  for (std::size_t f = 0; f < 4; ++f) {
    EXPECT_TRUE(out.task_link_pose_valid[f]) << "fingertip " << f;
  }
  // No sensor stream → no fingertips, no grasp.
  EXPECT_EQ(ctrl_->GetGraspStateForTesting().num_fingertips, 0);
  EXPECT_FALSE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_FALSE(ctrl_->GetToFSnapshotForTesting().populated);
}

// ── CLIK tracking ────────────────────────────────────────────────────────────

// 3-DOF: values[0..2] is the TCP target, values[3..6] null-space references.
TEST_F(TaskControllerUrdfTest, Clik3DofConvergesToTranslationTarget) {
  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.03, -0.02, 0.02);
  ctrl_->SetDeviceTarget(0, target);

  RunTicks(600);

  ExpectTcpAt(target, 1e-3);
  const auto err = ctrl_->position_error();
  EXPECT_LT(std::abs(err[0]), 1e-3);
  // Publish-side goal mirrors the commanded TCP target.
  EXPECT_NEAR(last_out_.task_goal_positions[0], target[0], 1e-12);
}

// 6-DOF: 0.3 rad about Z is well under the π-split margin (single segment).
TEST_F(TaskControllerUrdfTest, Clik6DofConvergesToPoseTarget) {
  auto gains = ctrl_->get_gains();
  gains.control_6dof = true;
  ctrl_->set_gains(gains);

  RunTicks(2);  // one output with actual_task_positions under 6-DOF read path
  const Eigen::Matrix3d r0 = ActualRotation();
  const Eigen::Matrix3d r_goal =
      r0 * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d rpy_goal = pinocchio::rpy::matrixToRpy(r_goal);

  const auto tcp0 = ctrl_->tcp_position();
  const std::array<double, 6> target = {tcp0[0] + 0.02, tcp0[1],     tcp0[2] - 0.02,
                                        rpy_goal[0],    rpy_goal[1], rpy_goal[2]};
  ctrl_->SetDeviceTarget(0, target);

  RunTicks(1200);

  const auto tcp = ctrl_->tcp_position();
  EXPECT_NEAR(tcp[0], target[0], 2e-3);
  EXPECT_NEAR(tcp[2], target[2], 2e-3);
  EXPECT_LT(GeodesicAngle(ActualRotation(), r_goal), 0.02);
  // 6-DOF publish goal carries the target orientation rpy.
  EXPECT_NEAR(last_out_.task_goal_positions[5], rpy_goal[2], 1e-9);
}

// ── §6.5 DLS at the binding (#282) ───────────────────────────────────────────
//
// The numerics of the migration — the two tiers and their oracle — live in
// test_task_dls_convergence.cpp. What has to be pinned HERE is that the shipped
// controller reaches that law at all, on the surfaces that bypass configure.
//
// From one fixed state the arm command is a direct readout of the joint velocity.

namespace {

// Arm command under the given gains, from a fresh controller.
//
// `six_dof`: all shipped robot configs run `control_6dof: true`, so both lanes
// are driven. `extended`: q = 0, where σ_min is EXACTLY 0 (the same pose sits at
// the bottom of test_task_dls_convergence.cpp's recorded σ_min range) — the only
// pose at which the σ₀ floor is observable.
std::array<double, kArmDof> CommandUnderGains(
    bool six_dof, bool extended, const std::function<void(DemoTaskController::Gains&)>& mutate) {
  DemoTaskController ctrl("", DemoTaskController::Gains{});
  BringUp(ctrl, kTaskYaml);

  auto state = MakeIiwa7LeapState();
  if (extended) {
    for (int i = 0; i < kArmDof; ++i) {
      state.devices[0].positions[static_cast<std::size_t>(i)] = 0.0;
    }
  }
  static_cast<void>(ctrl.Compute(state));  // seed the hold target from the measured pose

  // set_gains() bypasses LoadConfig and the parameter callback: the surface the
  // point-of-use halves of NUM-1 (λ_max) and NUM-2 (σ₀) exist for.
  auto g = ctrl.get_gains();
  g.control_6dof = six_dof;
  mutate(g);
  ctrl.set_gains(g);

  // The 6-DOF read path fills the rpy entries the pose target is relative to.
  state.iteration += 1;
  const ControllerOutput seed = ctrl.Compute(state);

  // A zero task velocity would make every damping setting give the same command.
  const auto tcp0 = ctrl.tcp_position();
  if (six_dof) {
    const std::array<double, 6> target = {tcp0[0] + 0.05,
                                          tcp0[1] - 0.04,
                                          tcp0[2] + 0.03,
                                          seed.actual_task_positions[3],
                                          seed.actual_task_positions[4],
                                          seed.actual_task_positions[5] + 0.2};
    ctrl.SetDeviceTarget(0, target);
  } else {
    ctrl.SetDeviceTarget(0, ArmTarget(tcp0, 0.05, -0.04, 0.03, 0.2));
  }

  // No command feedback: a tracker would walk off the `extended` singularity, and
  // the task error would not be the trajectory's own displacement. A
  // rest-to-rest quintic is zero at t = 0, so measure mid-trajectory.
  constexpr int kTrialTicks = 40;
  ControllerOutput out{};
  for (int t = 0; t < kTrialTicks; ++t) {
    state.iteration += 1;
    out = ctrl.Compute(state);
  }

  std::array<double, kArmDof> cmd{};
  for (int i = 0; i < kArmDof; ++i) {
    cmd[static_cast<std::size_t>(i)] = out.devices[0].commands[static_cast<std::size_t>(i)];
  }
  return cmd;
}

// NaN reads as infinity (max_abs.hpp), so all-NaN commands cannot pass `== 0`.
using integrated_bringup::testfx::MaxAbsDiff;

// Shell of radius `sigma0` with ceiling `lambda_max`; 100.0 puts every pose inside.
std::function<void(DemoTaskController::Gains&)> Shell(double sigma0, double lambda_max) {
  return [=](DemoTaskController::Gains& g) {
    g.singularity_threshold = sigma0;
    g.max_damping = lambda_max;
  };
}

bool AnyNonFinite(const std::array<double, kArmDof>& values) {
  return std::any_of(values.begin(), values.end(), [](double v) { return !std::isfinite(v); });
}

}  // namespace

// Both task dimensions: 3-DOF is kTaskYaml, 6-DOF is what the robot configs ship.
class TaskControllerDlsBinding : public ::testing::TestWithParam<bool> {
 protected:
  [[nodiscard]] std::array<double, kArmDof> Command(
      const std::function<void(DemoTaskController::Gains&)>& mutate, bool extended = false) const {
    return CommandUnderGains(GetParam(), extended, mutate);
  }
};

INSTANTIATE_TEST_SUITE_P(BothTaskDimensions, TaskControllerDlsBinding, ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool>& info) {
                           return info.param ? "SixDof" : "ThreeDof";
                         });

// At a well-conditioned pose the §6.5 ramp damps by exactly zero, so λ_max must
// not move the command (a constant-λ law would).
TEST_P(TaskControllerDlsBinding, LambdaMaxIsInertOutsideTheSingularityShell) {
  const auto a = Command([](DemoTaskController::Gains& g) { g.max_damping = 0.05; });
  const auto b = Command([](DemoTaskController::Gains& g) { g.max_damping = 0.5; });
  EXPECT_EQ(MaxAbsDiff(a, b), 0.0)
      << "λ_max changed the command at a well-conditioned pose — the binding is not running the "
         "§6.5 ramp (which is exactly 0 there), it is running something that always damps";
}

// Partner of the test above, which a controller ignoring λ_max would also pass.
TEST_P(TaskControllerDlsBinding, LambdaMaxMovesTheCommandInsideTheShell) {
  const auto a = Command(Shell(100.0, 0.05));
  const auto b = Command(Shell(100.0, 0.5));
  EXPECT_GT(MaxAbsDiff(a, b), 1e-9)
      << "inside the shell λ² = λ_max²(1 − (σ_min/σ₀)²), so λ_max must reach the command";
}

// NUM-1 point-of-use: a sub-floor λ_max from set_gains() passes neither
// LoadConfig nor the parameter callback, so only the tick's FloorMaxDamping
// can raise it.
TEST_P(TaskControllerDlsBinding, PointOfUseFloorsLambdaMaxFromSetGains) {
  const auto below = Command(Shell(100.0, 1e-9));  // below kMinMaxDamping
  const auto at_floor = Command(Shell(100.0, rtc::compliance::kMinMaxDamping));
  const auto unfloored = Command(Shell(100.0, 1e-3));  // a value the floor does NOT change

  EXPECT_EQ(MaxAbsDiff(below, at_floor), 0.0)
      << "a sub-floor λ_max from set_gains() must be raised to kMinMaxDamping on the tick";
  EXPECT_GT(MaxAbsDiff(at_floor, unfloored), 1e-12)
      << "vacuity guard: λ_max must be observable at all in this configuration, otherwise the "
         "equality above would hold for any floor or none";
}

// NUM-2 point-of-use: σ₀ ≤ 0 is not a stricter shell — λ² is 0 for every σ_min,
// so §6.5 is disarmed even at a singular pose, unreported (Eigen's LLT still
// says Success). With the floor the extended pose is inside the shell and λ_max
// reaches the command; without it the difference is exactly zero.
TEST_P(TaskControllerDlsBinding, PointOfUseFloorsSigma0FromSetGains) {
  const auto a = Command(Shell(0.0, 0.05), /*extended=*/true);
  const auto b = Command(Shell(0.0, 0.5), /*extended=*/true);

  EXPECT_GT(MaxAbsDiff(a, b), 1e-9)
      << "λ_max was inert at a rank-deficient pose under σ₀ = 0, i.e. λ² = 0: the σ₀ ≤ 0 that "
         "set_gains() wrote reached AdaptiveDampingSquared unfloored and disarmed §6.5 exactly "
         "where it is needed";
  for (const double v : a) {
    EXPECT_TRUE(std::isfinite(v)) << "the damped solve must still produce a finite command";
  }
}

// FloorMaxDamping passes a non-finite λ_max through so the corruption stays
// visible instead of running a shell that looks armed.
TEST_P(TaskControllerDlsBinding, NonFiniteLambdaMaxIsNotLaunderedIntoTheFloor) {
  const auto nan_gain = Command(Shell(100.0, std::numeric_limits<double>::quiet_NaN()));
  const auto floored = Command(Shell(100.0, rtc::compliance::kMinMaxDamping));
  const bool any_non_finite = AnyNonFinite(nan_gain);
  EXPECT_TRUE(any_non_finite)
      << "std::max(1e-4, NaN) == 1e-4 would have laundered this into a finite command; the "
         "non-finite value must survive to the downstream finite check";
  EXPECT_GT(MaxAbsDiff(nan_gain, floored), 0.0);
}

// σ₀ twin, and why FloorSigma0 is a symbol: `max(1e-6, NaN) == 1e-6` is a shell
// no pose enters. Passed through, the NaN reaches the command and
// ValidateControllerOutput rejects the tick.
TEST_P(TaskControllerDlsBinding, NonFiniteSigma0IsNotLaunderedIntoTheFloor) {
  const auto nan_gain = Command(Shell(std::numeric_limits<double>::quiet_NaN(), 0.05));
  const bool any_non_finite = AnyNonFinite(nan_gain);
  EXPECT_TRUE(any_non_finite)
      << "a NaN σ₀ was laundered into 1e-6 — the operator's corrupt gain has been traded for a "
         "silently disarmed singularity guard";
}

// A non-finite Jacobian makes DifferentialIk report ok=false and keep the
// PREVIOUS J+ and N; solving with them commands a plausible velocity from a
// stale inverse, so the binding holds (dq_ = 0, #292 kHoldExternal shape). The
// observable is NaN containment: only the joint whose measurement is NaN.
TEST_F(TaskControllerUrdfTest, NonFiniteJacobianHoldsInsteadOfSolvingWithAStaleInverse) {
  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.05, 0.0, 0.0);
  ctrl_->SetDeviceTarget(0, target);
  RunTicks(20);  // in motion, so a stale J+ would produce visible drift

  std::array<double, kArmDof> before{};
  for (int i = 0; i < kArmDof; ++i) {
    before[static_cast<std::size_t>(i)] = state_.devices[0].positions[static_cast<std::size_t>(i)];
  }
  // Vacuity guard: the arm must actually be moving, or "it held" is free.
  ASSERT_GT(std::abs(before[0] - kArmHome[0]) + std::abs(before[1] - kArmHome[1]), 1e-4)
      << "fixture drifted: the arm never left home, so holding proves nothing";
  const auto traj_before = last_out_.trajectory_task_positions;

  constexpr std::size_t kNanJoint = 2;
  state_.devices[0].positions[kNanJoint] = std::numeric_limits<double>::quiet_NaN();
  state_.iteration += 1;
  const auto out = ctrl_->Compute(state_);

  // The hold must not advance the trajectory clock, or resuming would dash to
  // catch up the accumulated task error.
  for (std::size_t i = 0; i < traj_before.size(); ++i) {
    EXPECT_DOUBLE_EQ(out.trajectory_task_positions[i], traj_before[i])
        << "trajectory reference component " << i
        << " advanced on a tick the control law could not be evaluated on";
  }

  for (int i = 0; i < kArmDof; ++i) {
    const auto u = static_cast<std::size_t>(i);
    const double cmd = out.devices[0].commands[u];
    if (u == kNanJoint) {
      EXPECT_FALSE(std::isfinite(cmd))
          << "joint " << i << " IS the non-finite measurement; laundering it would hide the fault";
      continue;
    }
    EXPECT_TRUE(std::isfinite(cmd))
        << "joint " << i
        << " went non-finite: the NaN spread through J+ instead of being contained by the hold";
    EXPECT_DOUBLE_EQ(cmd, before[u])
        << "joint " << i << " moved on a tick the law could not be evaluated on";
  }
}

// Near-π rotation triggers the split trajectory (two segments via the midpoint).
TEST_F(TaskControllerUrdfTest, PiRotationSplitTrajectoryConverges) {
  auto gains = ctrl_->get_gains();
  gains.control_6dof = true;
  ctrl_->set_gains(gains);

  RunTicks(2);
  const Eigen::Matrix3d r0 = ActualRotation();
  const double angle = M_PI - 0.05;  // > π - pi_rotation_margin (0.15) → split
  const Eigen::Matrix3d r_goal =
      r0 * Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d rpy_goal = pinocchio::rpy::matrixToRpy(r_goal);

  const auto tcp0 = ctrl_->tcp_position();
  const std::array<double, 6> target = {tcp0[0],     tcp0[1],     tcp0[2],
                                        rpy_goal[0], rpy_goal[1], rpy_goal[2]};
  ctrl_->SetDeviceTarget(0, target);

  RunTicks(2400);

  EXPECT_LT(GeodesicAngle(ActualRotation(), r_goal), 0.05);
  const auto tcp = ctrl_->tcp_position();
  EXPECT_NEAR(tcp[0], target[0], 5e-3);
}

// ── Hand trajectory ──────────────────────────────────────────────────────────

// With no contact every finger reaches the target.
TEST_F(TaskControllerUrdfTest, HandTrajectoryReachesTarget) {
  std::array<double, kHandDof> target{};
  target.fill(0.5);
  ctrl_->SetDeviceTarget(1, target);

  auto out = RunTicks(250);
  for (int i = 0; i < kHandDof; ++i) {
    EXPECT_NEAR(out.devices[1].commands[static_cast<std::size_t>(i)], 0.5, 1e-3)
        << "hand joint " << i;
  }
  // Publish lanes mirror the computed hand trajectory.
  EXPECT_NEAR(out.devices[1].trajectory_positions[0], 0.5, 1e-3);
  EXPECT_NEAR(out.devices[1].goal_positions[0], 0.5, 1e-12);
}

// ── Grasp detection (force-only capability) ──────────────────────────────────

// leap has_native_contact=false → |F| > grasp_force_threshold, derived binary
// contact_flag. A disabled fingertip contributes nothing.
TEST_F(TaskControllerUrdfTest, ForceOnlyGraspDetectionDerivesContactFlag) {
  SetForceOnlyLane(3);
  SetPairForce(5.0f);
  state_.devices[1].inference_enable[2] = false;

  RunTicks(2);

  const auto& gs = ctrl_->GetGraspStateForTesting();
  EXPECT_EQ(gs.num_fingertips, 3);
  EXPECT_EQ(gs.num_active_contacts, 2);
  EXPECT_TRUE(gs.grasp_detected);
  EXPECT_NEAR(gs.force_magnitude[0], 5.0f, 1e-4f);
  EXPECT_NEAR(gs.max_force, 5.0f, 1e-4f);
  // Derived binary flag despite the zero native slot.
  EXPECT_NEAR(gs.contact_flag[0], 1.0f, 1e-5f);
  EXPECT_TRUE(gs.inference_valid[0]);
  EXPECT_FALSE(gs.inference_valid[2]);
  EXPECT_NEAR(gs.contact_flag[2], 0.0f, 1e-6f);
}

// ── contact_stop (freeze / latch / release gate) ─────────────────────────────

namespace {
constexpr double kHandStart = 0.3;
constexpr double kHandGoal = 0.8;
}  // namespace

class TaskContactStopTest : public TaskControllerUrdfTest {
 protected:
  // Hand pinned at 0.3 and commanded toward 0.8, by default with 2 tips in firm
  // contact. Tick with feedback_hand=false.
  void PrimeContact(bool contact = true) {
    for (int i = 0; i < kHandDof; ++i) {
      state_.devices[1].positions[static_cast<std::size_t>(i)] = kHandStart;
    }
    SetForceOnlyLane();
    if (contact) {
      SetPairForce(5.0f);
    }

    std::array<double, kHandDof> target{};
    target.fill(kHandGoal);
    ctrl_->SetDeviceTarget(1, target);
  }

  // 0.5 N/s creep on both tips. The stiffness estimator samples only while force
  // changes, so a constant force would leave it at its seed.
  void CreepForce(int ticks) {
    for (int i = 0; i < ticks; ++i) {
      SetPairForce(0.5F + 0.001F * static_cast<float>(i));
      (void)RunTicks(1, /*feedback_hand=*/false);
    }
  }
};

// Contact → the hand freezes at the LPF'd measured position, not the 0.8 goal.

// Contact present → the hand freezes at the LPF'd measured position instead of
// following the trajectory to the 0.8 goal.
TEST_F(TaskContactStopTest, ContactFreezesHandAtMeasuredPosition) {
  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);

  EXPECT_TRUE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
}

// The mode reaches the tick through the Gains SeqLock snapshot (B-1 RT handoff).
// Only a non-default mode through the PUBLIC gains path proves it: contact_stop
// is what an ignored field leaves behind.
TEST_F(TaskContactStopTest, GraspModeTravelsThroughTheGainsSnapshot) {
  auto g = ctrl_->get_gains();
  g.grasp_hand_mode = integrated_bringup::GraspHandMode::kNone;
  ctrl_->set_gains(g);

  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);

  // Contact is observed either way — a tick that ignored the Gains field would
  // freeze the hand at 0.3 instead of driving it toward the 0.8 goal.
  ASSERT_TRUE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_GT(out.devices[1].commands[0], 0.5);
}

// The latch survives contact loss (object slips): no snap to the goal.
TEST_F(TaskContactStopTest, LatchHoldsAfterContactLost) {
  PrimeContact();
  RunTicks(150, /*feedback_hand=*/false);

  SetPairForce(0.0f);
  auto out = RunTicks(300, /*feedback_hand=*/false);

  EXPECT_FALSE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3);
  EXPECT_LT(out.devices[1].commands[0], 0.5);
}

// An opening goal on every gate joint (idx {1,4,7}, signs {+1,-1,-1}) drops the
// latch even with contact force present.
TEST_F(TaskContactStopTest, ReleaseGateClearsLatchDespiteContact) {
  PrimeContact();
  RunTicks(150, /*feedback_hand=*/false);

  std::array<double, kHandDof> open{};
  open.fill(kHandStart);
  open[1] = kHandStart + 0.3;   // +1 → target > actual = loosening
  open[4] = kHandStart - 0.25;  // -1 → target < actual = loosening
  open[7] = kHandStart - 0.25;  // -1
  ctrl_->SetDeviceTarget(1, open);
  auto out = RunTicks(300, /*feedback_hand=*/false);

  EXPECT_GT(out.devices[1].commands[1], kHandStart + 0.1);
  EXPECT_LT(out.devices[1].commands[4], kHandStart - 0.1);
}

// Hand E-STOP (independent of the arm one) drops the contact latch.
TEST_F(TaskContactStopTest, HandEstopDropsLatch) {
  PrimeContact();
  RunTicks(150, /*feedback_hand=*/false);

  SetPairForce(0.0f);  // contact gone, latch persists…
  RunTicks(50, /*feedback_hand=*/false);

  ctrl_->SetHandEstop(true);          // …until the hand E-STOP clears it
  EXPECT_FALSE(ctrl_->IsEstopped());  // controller-level E-STOP untouched
  RunTicks(2, /*feedback_hand=*/false);
  ctrl_->SetHandEstop(false);

  auto out = RunTicks(400, /*feedback_hand=*/false);
  // Latch dropped → trajectory resumed toward the 0.8 goal.
  EXPECT_GT(out.devices[1].commands[0], 0.5);
}

// Hand-state dropout while latched keeps the last hold position.
TEST_F(TaskContactStopTest, HandDropoutWhileLatchedHoldsPosition) {
  PrimeContact();
  RunTicks(150, /*feedback_hand=*/false);

  state_.devices[1].valid = false;
  auto out = RunTicks(5, /*feedback_hand=*/false);
  EXPECT_EQ(out.devices[1].num_channels, 0);  // no wire command without a device

  state_.devices[1].valid = true;
  out = RunTicks(5, /*feedback_hand=*/false);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3);
}

// ── contact_stop force LPF ───────────────────────────────────────────────────

// The freeze reads LPF'd force (one noisy sample must not latch) while published
// GraspState stays raw (BT consumers must not inherit the filter delay).
TEST_F(TaskContactStopTest, FilteredForceLagsRawWhilePublishedStaysRaw) {
  SetForceOnlyLane();
  // Settle at 0 first, so the step starts from a primed filter, not a seed.
  SetPairForce(0.0f);
  RunTicks(60);

  SetPairForce(5.0f);
  RunTicks(1);

  const auto gs = ctrl_->GetGraspStateForTesting();
  const auto agg = ctrl_->GetContactStopAggregatesForTesting();
  EXPECT_NEAR(gs.max_force, 5.0f, 1e-4f) << "published aggregate must stay raw";
  EXPECT_LT(agg.max_force, 5.0f * 0.9f) << "contact_stop aggregate must lag the step";

  // Same steady state: the filter costs delay, not gain.
  RunTicks(120);
  EXPECT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 5.0f, 1e-2f);
}

// The filtering laws are pinned in test_demo_joint_controller.cpp; this pins that
// THIS controller's Force-PI feed is the filtered bank, not the raw magnitude
// (the wiring lives in two files).
TEST_F(TaskContactStopTest, ForcePiFeedIsTheFilteredBankNotTheRawMagnitude) {
  SetForceOnlyLane();
  SetPairForce(0.0f);
  RunTicks(60);

  SetPairForce(5.0f);
  // Past the guard's max_hold_ticks, so only the filter separates raw and feed.
  RunTicks(5);

  EXPECT_NEAR(ctrl_->GetGraspStateForTesting().max_force, 5.0f, 1e-4f)
      << "published aggregate must stay raw";
  EXPECT_LT(ctrl_->GetForcePiFeedForTesting()[0], 4.0f)
      << "the servo feed must lag the step — a raw feed would already be at 5 N";

  RunTicks(200);
  EXPECT_NEAR(ctrl_->GetForcePiFeedForTesting()[0], 5.0f, 1e-2f)
      << "…and converge, so the filter costs delay, not gain";
}

// An invalid fingertip must not advance its filter with a zeroed force (the IIR
// would carry it after recovery). Re-entry seeds to the live force: an early
// freeze is the fail-safe direction.
TEST_F(TaskContactStopTest, InvalidFingertipFreezesFilterAndReEntrySeeds) {
  SetForceOnlyLane();
  SetPairForce(5.0f);
  RunTicks(150);
  ASSERT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 5.0f, 1e-2f);

  state_.devices[1].inference_enable[0] = false;
  state_.devices[1].inference_enable[1] = false;
  RunTicks(5);
  EXPECT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 0.0f, 1e-6f)
      << "invalid fingertips report no force";

  // Seeded at a much lower force: no residue of the old 5 N.
  SetPairForce(0.2f);
  RunTicks(1);
  EXPECT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 0.2f, 1e-4f);
}

// ── contact_stop force delta-spike guard ─────────────────────────────────────
//
// Wiring only (laws: test_fingertip_force_guard.cpp): the LPF gets the GUARDED
// triplet, the raw lane stays. Duplicated with the joint suite on purpose: each
// controller holds its own guard arrays.

// p1b failure mode: a 2-tick fz spike on a ~0.02 N lane left a filtered tail.
TEST_F(TaskContactStopTest, TwoTickForceSpikeIsHeldOutOfTheFilterWhileRawIsUntouched) {
  SetForceOnlyLane();
  SetPairForce(0.02f);
  RunTicks(80);
  ASSERT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 0.02f, 1e-3f)
      << "filter must be settled before the spike";

  SetFingertipForce(state_, 0, 6.406f);
  RunTicks(1);
  EXPECT_TRUE(ctrl_->WasForceGuardRejectedForTesting(0));
  EXPECT_NEAR(ctrl_->GetGraspStateForTesting().max_force, 6.406f, 1e-3f)
      << "published aggregate must stay raw";
  EXPECT_NEAR(ctrl_->GetGuardedFingertipForceForTesting()[2], 0.02f, 1e-4f);

  SetFingertipForce(state_, 0, 6.058f);
  RunTicks(1);
  EXPECT_TRUE(ctrl_->WasForceGuardRejectedForTesting(0))
      << "the second spike tick is compared against last_accepted, not the first spike";

  SetFingertipForce(state_, 0, 0.04f);
  RunTicks(1);
  EXPECT_FALSE(ctrl_->WasForceGuardRejectedForTesting(0));
  EXPECT_NEAR(ctrl_->GetGuardedFingertipForceForTesting()[2], 0.04f, 1e-4f);

  for (int i = 0; i < 20; ++i) {
    RunTicks(1);
    EXPECT_LT(ctrl_->GetContactStopAggregatesForTesting().max_force, 0.06f) << "tick " << i;
  }
}

// Without the consecutive-hold cap a genuine 6 N contact would be rejected on
// every tick (|6 - 0| > 4 forever) and the freeze would never trigger.
TEST_F(TaskContactStopTest, SustainedForceStepReachesTheFilterAfterTheHoldCap) {
  state_.devices[1].num_inference_groups = 2;
  state_.devices[1].num_sensor_channels = 0;
  SetFingertipForce(state_, 0, 0.0f);
  SetFingertipForce(state_, 1, 0.0f);
  RunTicks(60);

  SetFingertipForce(state_, 0, 6.0f);
  SetFingertipForce(state_, 1, 6.0f);
  for (int i = 0; i < 2; ++i) {
    RunTicks(1);
    EXPECT_TRUE(ctrl_->WasForceGuardRejectedForTesting(0)) << "hold tick " << i;
  }
  RunTicks(1);
  EXPECT_FALSE(ctrl_->WasForceGuardRejectedForTesting(0))
      << "hold cap must let a real step through";
  EXPECT_NEAR(ctrl_->GetGuardedFingertipForceForTesting()[2], 6.0f, 1e-4f);

  RunTicks(200);
  EXPECT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 6.0f, 1e-2f);
}

// NaN gets no hold cap: one admitted sample poisons the IIR for good.
TEST_F(TaskContactStopTest, NonFiniteForceNeverReachesTheFilter) {
  SetForceOnlyLane();
  SetPairForce(0.5f);
  RunTicks(80);
  ASSERT_NEAR(ctrl_->GetContactStopAggregatesForTesting().max_force, 0.5f, 1e-3f);

  SetFingertipForce(state_, 0, std::numeric_limits<float>::quiet_NaN());
  for (int i = 0; i < 20; ++i) {
    RunTicks(1);
    EXPECT_TRUE(ctrl_->WasForceGuardRejectedForTesting(0)) << "tick " << i;
    const float agg = ctrl_->GetContactStopAggregatesForTesting().max_force;
    EXPECT_TRUE(std::isfinite(agg)) << "tick " << i;
    EXPECT_NEAR(agg, 0.5f, 1e-3f) << "tick " << i;
  }

  SetFingertipForce(state_, 0, std::numeric_limits<float>::infinity());
  RunTicks(1);
  EXPECT_TRUE(ctrl_->WasForceGuardRejectedForTesting(0));
  EXPECT_TRUE(std::isfinite(ctrl_->GetContactStopAggregatesForTesting().max_force));

  SetFingertipForce(state_, 0, 0.6f);
  RunTicks(1);
  EXPECT_FALSE(ctrl_->WasForceGuardRejectedForTesting(0));
  EXPECT_NEAR(ctrl_->GetGuardedFingertipForceForTesting()[2], 0.6f, 1e-4f);
}

// ── "contact_stop never runs the PI law" — at the compute level ─────────────
//
// ComputeSecondary must own this guarantee itself, even with the PI controller
// built. Sister block to the joint controller's (the branch is written per
// controller).
namespace {
// Appended to kTaskYaml: the two conditions BuildGraspController ANDs.
// f_target=2.5 is the PI law's fingerprint in the published GraspState.
const char* const kForcePiBlock = R"(
grasp_controller_type: "force_pi"
force_pi_grasp:
  f_target: 2.5
  fingers:
    thumb:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    index:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
    middle:
      q_open:  [0.0, 0.0, 0.0]
      q_close: [0.5, 1.0, 0.7]
)";
}  // namespace

class TaskForcePiBuiltTest : public TaskContactStopTest {
 protected:
  std::string ControllerYaml() const override { return std::string(kTaskYaml) + kForcePiBlock; }

  integrated_bringup::GraspHandMode InitialMode() const override {
    // Precondition: without a built PI controller every assertion here would
    // pass for the wrong reason.
    EXPECT_EQ(ctrl_->get_gains().grasp_hand_mode, integrated_bringup::GraspHandMode::kForcePi);
    return integrated_bringup::GraspHandMode::kForcePi;
  }
};

class TaskContactStopWithPiBuiltTest : public TaskForcePiBuiltTest {
 protected:
  integrated_bringup::GraspHandMode InitialMode() const override {
    (void)TaskForcePiBuiltTest::InitialMode();  // keep the build precondition
    return integrated_bringup::GraspHandMode::kContactStop;
  }
};

// Control arm: under force_pi the freeze must NOT run; the FSM sits in kIdle, so
// the trajectory reaches its goal.
TEST_F(TaskForcePiBuiltTest, ForcePiModeSkipsTheFreezeAndPublishesPiDiagnostics) {
  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);

  ASSERT_TRUE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_GT(out.devices[1].commands[0], 0.5) << "contact_stop freeze ran under force_pi";
  EXPECT_NEAR(ctrl_->GetGraspStateForTesting().grasp_target_force, 2.5F, 1e-5F);
}

// The pin: same built PI controller, mode switched to contact_stop at runtime.
// The hand must freeze; a non-null grasp_controller_ must not decide on its own.
TEST_F(TaskForcePiBuiltTest, ContactStopModeFreezesEvenWhenThePiControllerExists) {
  SetHandMode(integrated_bringup::GraspHandMode::kContactStop);

  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);

  ASSERT_TRUE(ctrl_->GetGraspStateForTesting().grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
}

// Config-time shape: contact_stop from tick 1. Only here is the diagnostics half
// meaningful — grasp_phase / target_force / finger_s are FSM latches.
TEST_F(TaskContactStopWithPiBuiltTest, ContactStopFromTheFirstTickFreezesAndPublishesNothing) {
  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);

  const auto& gs = ctrl_->GetGraspStateForTesting();
  ASSERT_TRUE(gs.grasp_detected);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4);
  EXPECT_NEAR(gs.grasp_target_force, 0.0F, 1e-9F)
      << "PI target force published while the PI law was not running";
  EXPECT_EQ(gs.grasp_phase, 0U);
  for (std::size_t f = 0; f < 3; ++f) {
    EXPECT_NEAR(gs.finger_s[f], 0.0F, 1e-9F) << "finger " << f;
  }
}

// ── Mode-switch race closure (B-4a) ─────────────────────────────────────────
//
// Sibling block to the joint controller's; the rationale lives there.

// The latch mirror the non-RT quiet gate reads. No command assertion can see a
// tick that freezes but never mirrors.
TEST_F(TaskContactStopWithPiBuiltTest, LatchMirrorTracksTheLatchForTheQuietGate) {
  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting()) << "mirror set before any contact";

  PrimeContact();
  RunTicks(150, /*feedback_hand=*/false);
  EXPECT_TRUE(ctrl_->GetContactLatchedMirrorForTesting())
      << "hold engaged but the gate cannot see it";

  // Releasing drops the latch with contact present; the mirror must follow.
  std::array<double, kHandDof> open{};
  open.fill(kHandStart);
  open[1] = kHandStart + 0.3;
  open[4] = kHandStart - 0.25;
  open[7] = kHandStart - 0.25;
  ctrl_->SetDeviceTarget(1, open);
  RunTicks(300, /*feedback_hand=*/false);
  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting());
}

// The gate's OTHER input, the FSM phase mirror: stuck at 0 it reads as an idle
// hand, the state the gate treats as safe to switch.
TEST_F(TaskForcePiBuiltTest, PhaseMirrorLeavesIdleOnceAGraspIsCommanded) {
  ASSERT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));

  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0)) << "fixture built no PI controller";
  // CommandGrasp only arms; the FSM steps inside Update(), i.e. on a force_pi tick.
  PrimeContact();
  RunTicks(5, /*feedback_hand=*/false);

  EXPECT_NE(ctrl_->GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle))
      << "the quiet gate would admit a mode change mid-grasp";
}

// The race the quiet gate cannot close: contact engages between its mirror check
// and the mode Store. The hand would fall back to a trajectory aimed at the
// PRE-CONTACT goal. set_gains() here IS the race (it skips the gate).
TEST_F(TaskContactStopWithPiBuiltTest, SwitchingAwayWhileLatchedDoesNotSnapBackToTheOldGoal) {
  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);
  ASSERT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4) << "fixture never latched";
  ASSERT_TRUE(ctrl_->GetContactLatchedMirrorForTesting());

  SetHandMode(integrated_bringup::GraspHandMode::kForcePi);

  out = RunTicks(1, /*feedback_hand=*/false);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3) << "snapped back on the switch tick";
  out = RunTicks(300, /*feedback_hand=*/false);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3) << "ramped toward the old goal after";

  // The goal is re-seeded too, or the next re-plan walks back to 0.8.
  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandStart, 1e-3);
  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting());
}

// ── Quiet-gate mirrors across a re-configure (review C3) ─────────────────────
// Rationale on the joint twins.

TEST_F(TaskContactStopWithPiBuiltTest, ReconfigureClearsTheLatchMirror) {
  PrimeContact();
  (void)RunTicks(300, /*feedback_hand=*/false);
  ASSERT_TRUE(ctrl_->GetContactLatchedMirrorForTesting()) << "fixture never latched";

  ctrl_->LoadConfig(YAML::Load(ControllerYaml()));

  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting())
      << "re-configure left the gate believing the old hand was still holding";
  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));
}

// #424 — same contract as the joint controller's twin (rationale there); the fill
// is duplicated in the two compute paths.
TEST_F(TaskForcePiBuiltTest, PublishedStiffnessEstimateTracksTheControllersOwn) {
  ASSERT_TRUE(ctrl_->SetGraspKEstMaxForTesting(400.0)) << "fixture built no PI controller";
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();

  CreepForce(800);  // 0.5 N/s at 500 Hz

  const auto fs = ctrl_->GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs.empty());
  const auto published = ctrl_->GetPublishedGraspStateForTesting();

  bool left_seed = false;
  for (std::size_t i = 0; i < fs.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], static_cast<float>(fs[i].K_contact_est))
        << "finger " << i;
    if (fs[i].K_contact_est != 1.0) {
      left_seed = true;
    }
  }
  EXPECT_TRUE(left_seed) << "estimate never left its 1.0 seed, so the equality above cannot "
                            "tell a live mirror from a constant";
}

// Symmetric with the joint twin (rationale there).
TEST_F(TaskForcePiBuiltTest, EstopClearsAPopulatedForcePiDiagnostic) {
  ASSERT_TRUE(ctrl_->SetGraspKEstMaxForTesting(400.0)) << "fixture built no PI controller";
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  CreepForce(800);

  const auto fs = ctrl_->GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs.empty());
  const auto live = ctrl_->GetPublishedGraspStateForTesting();
  bool any_nonzero = false;
  for (std::size_t i = 0; i < fs.size(); ++i) {
    if (live.finger_s[i] != 0.0F || live.finger_filtered_force[i] != 0.0F ||
        live.finger_force_error[i] != 0.0F || live.finger_stiffness_est[i] != 0.0F) {
      any_nonzero = true;
    }
  }
  ASSERT_TRUE(any_nonzero) << "nothing was populated, so the E-STOP assertions below "
                              "would hold against a controller that never filled at all";

  ctrl_->TriggerEstop();
  (void)RunTicks(1, /*feedback_hand=*/false);

  const auto published = ctrl_->GetPublishedGraspStateForTesting();
  for (std::size_t i = 0; i < published.finger_s.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_s[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_filtered_force[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_force_error[i], 0.0F) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], 0.0F) << "finger " << i;
  }
}

TEST_F(TaskForcePiBuiltTest, ReconfigureClearsThePhaseMirror) {
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  (void)RunTicks(5, /*feedback_hand=*/false);
  ASSERT_NE(ctrl_->GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle));

  ctrl_->LoadConfig(YAML::Load(ControllerYaml()));

  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(),
            static_cast<uint8_t>(rtc::grasp::GraspPhase::kIdle))
      << "re-configure left the gate waiting on the old FSM";
  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting());
}

// ── FSM ownership when the PI law is not running (review C2) ─────────────────
// Symmetric with the joint controller (rationale there): the fix is shared
// (GraspController::Reset), driven from two independent compute paths.

TEST_F(TaskForcePiBuiltTest, LeavingForcePiMidGraspReleasesTheQuietGate) {
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0)) << "fixture built no PI controller";
  PrimeContact();
  (void)RunTicks(5, /*feedback_hand=*/false);
  ASSERT_NE(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "fixture never left Idle — the lock cannot be constructed";

  SetHandMode(integrated_bringup::GraspHandMode::kContactStop);
  (void)RunTicks(1, /*feedback_hand=*/false);

  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "the quiet gate is still waiting on an FSM nobody steps";
}

// `none` is the other away-mode, and ur5e_p1b ships block + "none": the reset
// must key on "the PI law does not run", not on "the freeze runs".
TEST_F(TaskForcePiBuiltTest, LeavingForcePiForNoneAlsoReleasesTheQuietGate) {
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  (void)RunTicks(5, /*feedback_hand=*/false);
  ASSERT_NE(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase);

  SetHandMode(integrated_bringup::GraspHandMode::kNone);
  (void)RunTicks(1, /*feedback_hand=*/false);

  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase) << "mode none left the gate locked";
}

TEST_F(TaskForcePiBuiltTest, ReturningToForcePiDoesNotResumeTheInterruptedGrasp) {
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  (void)RunTicks(5, /*feedback_hand=*/false);

  SetHandMode(integrated_bringup::GraspHandMode::kContactStop);
  (void)RunTicks(1, /*feedback_hand=*/false);

  SetHandMode(integrated_bringup::GraspHandMode::kForcePi);
  (void)RunTicks(50, /*feedback_hand=*/false);

  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "the old grasp resumed itself on the way back";
}

TEST_F(TaskContactStopWithPiBuiltTest, AGraspArmedUnderAnotherLawIsDisarmed) {
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  (void)RunTicks(1, /*feedback_hand=*/false);

  SetHandMode(integrated_bringup::GraspHandMode::kForcePi);
  (void)RunTicks(50, /*feedback_hand=*/false);

  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "a request armed under another law fired on the switch";
}

TEST_F(TaskForcePiBuiltTest, ActivationResetsTheFsmAndArmsTheServiceGate) {
  const auto inactive = InactiveState();
  // Activate FIRST — see the joint twin.
  EXPECT_FALSE(ctrl_->IsActiveForTesting()) << "active before any activation";
  ASSERT_EQ(ctrl_->on_activate(inactive), kSuccess);
  ASSERT_TRUE(ctrl_->IsActiveForTesting()) << "activation did not open the service gate";

  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  (void)RunTicks(5, /*feedback_hand=*/false);
  ASSERT_NE(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase);

  ASSERT_EQ(ctrl_->on_deactivate(inactive), kSuccess);
  EXPECT_FALSE(ctrl_->IsActiveForTesting()) << "grasp_command still accepted while Inactive";
  ASSERT_EQ(ctrl_->on_activate(inactive), kSuccess);

  EXPECT_TRUE(ctrl_->IsActiveForTesting());
  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase)
      << "re-activation resumed a mid-grasp FSM";
  (void)RunTicks(50, /*feedback_hand=*/false);
  EXPECT_EQ(ctrl_->GetGraspPhaseMirrorForTesting(), kIdlePhase);
}

// Guards the mode-edge comparison staying behind the `!estop_active_` gate with
// its only consumer: hoisted into Compute(), an E-STOP tick advanced the cache
// with nobody to act, and the hand resumed toward the pre-contact goal. Same test
// on the joint controller.
TEST_F(TaskContactStopWithPiBuiltTest, EstopTickDoesNotSwallowTheModeEdge) {
  PrimeContact();
  auto out = RunTicks(300, /*feedback_hand=*/false);
  ASSERT_NEAR(out.devices[1].commands[0], kHandStart, 1e-4) << "fixture never latched";
  ASSERT_TRUE(ctrl_->GetContactLatchedMirrorForTesting());

  ctrl_->TriggerEstop();
  auto g = ctrl_->get_gains();
  g.grasp_hand_mode = integrated_bringup::GraspHandMode::kForcePi;
  ctrl_->set_gains(g);
  (void)RunTicks(1, /*feedback_hand=*/false);
  ctrl_->ClearEstop();

  out = RunTicks(1, /*feedback_hand=*/false);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3)
      << "the E-STOP tick ate the edge — first live tick snapped back";
  out = RunTicks(300, /*feedback_hand=*/false);
  EXPECT_NEAR(out.devices[1].commands[0], kHandStart, 1e-3);
  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandStart, 1e-3) << "goal never re-seeded";
  EXPECT_FALSE(ctrl_->GetContactLatchedMirrorForTesting());
}

// The other half of the closure's guard: on a QUIET switch it must stay out of
// the way, or every switch discards the operator's pending target.
TEST_F(TaskContactStopWithPiBuiltTest, QuietSwitchKeepsTheOperatorsGoal) {
  PrimeContact(/*contact=*/false);  // no contact → no latch
  RunTicks(50, /*feedback_hand=*/false);
  ASSERT_FALSE(ctrl_->GetContactLatchedMirrorForTesting()) << "fixture latched without contact";

  SetHandMode(integrated_bringup::GraspHandMode::kForcePi);
  auto out = RunTicks(300, /*feedback_hand=*/false);

  EXPECT_NEAR(out.devices[1].goal_positions[0], kHandGoal, 1e-9)
      << "quiet switch discarded the goal";
  EXPECT_NEAR(out.devices[1].commands[0], kHandGoal, 1e-3);
}

// ── ToF snapshot ─────────────────────────────────────────────────────────────

// A raw sensor lane with ≥3 inference groups fills the 3-finger × 2-sensor
// snapshot (metres) and fingertip poses.
TEST_F(TaskControllerUrdfTest, ToFSnapshotPopulatedFromSensorLane) {
  auto& dev1 = state_.devices[1];
  dev1.num_inference_groups = 3;
  dev1.num_sensor_channels = 3 * static_cast<int>(kHandSensorValuesPerFingertipCapacity);
  for (int f = 0; f < 3; ++f) {
    SetFingertipForce(state_, f, 0.5f);
    const std::size_t base =
        static_cast<std::size_t>(f) * kHandSensorValuesPerFingertipCapacity + 8;
    dev1.sensor_data[base + 1] = 25;  // ToF A [mm]
    dev1.sensor_data[base + 2] = 50;  // ToF B [mm]
  }

  RunTicks(2);

  const auto& tof = ctrl_->GetToFSnapshotForTesting();
  ASSERT_TRUE(tof.populated);
  EXPECT_EQ(tof.num_fingers, 3);
  EXPECT_EQ(tof.sensors_per_finger, 2);
  EXPECT_NEAR(tof.distances[0], 0.025, 1e-9);
  EXPECT_NEAR(tof.distances[1], 0.050, 1e-9);
  EXPECT_TRUE(tof.valid[0]);
  EXPECT_TRUE(tof.valid[1]);
  // Fingertip pose rides along (unit quaternion).
  const auto& q = tof.tip_poses[0].quaternion;
  EXPECT_NEAR(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1.0, 1e-9);
}

// A force-only stream (no raw sensor lane) must NOT publish a junk snapshot.
TEST_F(TaskControllerUrdfTest, ToFSnapshotWithheldWithoutSensorLane) {
  SetForceOnlyLane(4);
  for (int f = 0; f < 4; ++f) {
    SetFingertipForce(state_, f, 0.5f);
  }
  RunTicks(2);
  EXPECT_FALSE(ctrl_->GetToFSnapshotForTesting().populated);
}

// ── Virtual TCP ──────────────────────────────────────────────────────────────

// Constant offset: the control point shifts by |offset| from the arm tip.
TEST_F(TaskControllerUrdfTest, VirtualTcpConstantOffsetPublishes) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kConstant;
  gains.vtcp.offset = {0.0, 0.0, 0.05};
  ctrl_->set_gains(gains);

  auto out = RunTicks(3);

  ASSERT_TRUE(out.virtual_tcp_pose_valid);
  ASSERT_TRUE(out.arm_tip_pose_valid);
  const double dx = out.virtual_tcp_pose.position[0] - out.arm_tip_pose.position[0];
  const double dy = out.virtual_tcp_pose.position[1] - out.arm_tip_pose.position[1];
  const double dz = out.virtual_tcp_pose.position[2] - out.arm_tip_pose.position[2];
  EXPECT_NEAR(std::sqrt(dx * dx + dy * dy + dz * dz), 0.05, 1e-6);

  // The ARM must not move (#292): the hold seed follows the frame.
  ExpectArmAtHome(out, 1e-6, "moved when the control frame changed");
}

// ── Control-frame contract (#292) ────────────────────────────────────────────
//
// These pin the WIRING; the transition law is pinned by ClassifyFrameTransition's
// tests in test_virtual_tcp.cpp. This fixture's hand FK is serial (member mask
// never moves), so kReplanExternal and kBindExternal-after-a-mask-change are
// unreachable here.
//
// Lever for "control frame is tool0 while vtcp is intended": device 1 validity —
// without it there are no fingertip poses and vtcp_valid_ is false.

// The p1b defect reduced: the control point jumps 0.2 m / ~90° in one tick with
// joints unchanged. SetUp latched a tool0 hold, so enabling vtcp now IS the
// first-valid edge.
TEST_F(TaskControllerUrdfTest, VtcpFirstValidDoesNotInjectArmMotion) {
  auto gains = ctrl_->get_gains();
  gains.control_6dof = true;  // p1b runs 6-DOF CLIK, which is what made it violent
  gains.vtcp.mode = VirtualTcpMode::kConstant;
  gains.vtcp.offset = {0.0, 0.0, 0.2};              // ≈ the measured 0.2098 m jump
  gains.vtcp.orientation = {1.5708, 0.0, -1.5708};  // p1b's virtual_tcp_orientation
  ctrl_->set_gains(gains);

  auto out = RunTicks(1);  // the edge tick itself
  ASSERT_TRUE(out.virtual_tcp_pose_valid);
  ExpectArmAtHome(out, 1e-9, "moved on the first-valid edge");
  // The goal is re-seeded into the controlled frame, so goal and actual agree.
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(out.task_goal_positions[i], out.actual_task_positions[i], 1e-9)
        << "task goal and actual disagree in component " << i;
  }

  out = RunTicks(20);  // and no drift accumulates afterwards
  ExpectArmAtHome(out, 1e-6, "drifted after the frame transition");
}

// A goal arriving while the frame is still tool0 is held, then fires unchanged.
TEST_F(TaskControllerUrdfTest, ExternalTargetBeforeFirstValidIsHeldThenExecuted) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kCentroid;
  ctrl_->set_gains(gains);

  state_.devices[1].valid = false;  // hand FK yields nothing → control frame is tool0
  RunTicks(1);
  ASSERT_FALSE(last_out_.virtual_tcp_pose_valid);

  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.03, -0.02, 0.02);
  ctrl_->SetDeviceTarget(0, target);

  auto out = RunTicks(30);
  ExpectArmAtHome(out, 1e-9, "moved while the goal's frame was unavailable");

  state_.devices[1].valid = true;  // frame arrives → the preserved goal executes
  RunTicks(1200);
  ASSERT_TRUE(last_out_.virtual_tcp_pose_valid);
  ExpectTcpAt(target, 2e-3);
}

// Losing the frame mid-flight holds the arm and preserves the goal verbatim.
TEST_F(TaskControllerUrdfTest, VtcpLossHoldsExternalGoalAndDoesNotReinterpret) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kCentroid;
  ctrl_->set_gains(gains);
  RunTicks(1);
  ASSERT_TRUE(last_out_.virtual_tcp_pose_valid);

  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.03, 0.0, 0.02);
  ctrl_->SetDeviceTarget(0, target);
  RunTicks(100);  // part-way through the trajectory

  const std::array<double, 3> goal_before = {last_out_.task_goal_positions[0],
                                             last_out_.task_goal_positions[1],
                                             last_out_.task_goal_positions[2]};
  std::array<double, kArmDof> cmd_before{};
  for (int i = 0; i < kArmDof; ++i) {
    cmd_before[static_cast<std::size_t>(i)] =
        last_out_.devices[0].commands[static_cast<std::size_t>(i)];
  }

  state_.devices[1].valid = false;
  auto out = RunTicks(50);
  ASSERT_FALSE(out.virtual_tcp_pose_valid);
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(out.devices[0].commands[static_cast<std::size_t>(i)],
                cmd_before[static_cast<std::size_t>(i)], 1e-9)
        << "arm joint " << i << " moved while the goal's frame was gone";
  }
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(out.task_goal_positions[i], goal_before[i], 1e-12)
        << "goal component " << i << " was rewritten while its frame was gone";
  }

  state_.devices[1].valid = true;
  RunTicks(1200);
  ExpectTcpAt(target, 2e-3);
}

// A frame flickering every tick causes no motion for a hold seed (each tick
// re-seeds to zero error), so no latch or hysteresis is needed.
TEST_F(TaskControllerUrdfTest, VtcpFlickerWithHoldSeedProducesNoMotion) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kCentroid;
  ctrl_->set_gains(gains);

  for (int k = 0; k < 40; ++k) {
    state_.devices[1].valid = (k % 2 == 0);
    RunTicks(1);
    for (int i = 0; i < kArmDof; ++i) {
      ASSERT_NEAR(last_out_.devices[0].commands[static_cast<std::size_t>(i)],
                  kArmHome[static_cast<std::size_t>(i)], 1e-9)
          << "arm joint " << i << " moved on flicker tick " << k;
    }
  }
}

// R1: a goal whose frame never returns expires; the arm is not frozen for good.
TEST_F(TaskControllerUrdfTest, ExternalGoalExpiresInsteadOfFreezingTheArm) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kCentroid;
  ctrl_->set_gains(gains);

  state_.devices[1].valid = false;
  RunTicks(1);
  ASSERT_FALSE(last_out_.virtual_tcp_pose_valid);

  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.05, 0.0, 0.0);
  ctrl_->SetDeviceTarget(0, target);

  // Inside the budget the goal differs from actual, so the expiry is observable.
  auto out = RunTicks(10);
  EXPECT_NEAR(out.task_goal_positions[0], target[0], 1e-12);
  EXPECT_GT(std::abs(out.task_goal_positions[0] - out.actual_task_positions[0]), 1e-3);

  out = RunTicks(static_cast<int>(integrated_bringup::kVtcpFrameWaitTicks) + 5);
  // Expired: goal is the hold seed at the controlled frame...
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(out.task_goal_positions[i], out.actual_task_positions[i], 1e-9)
        << "component " << i << " did not fall back to a hold seed";
  }
  // ...and the arm never moved to get there.
  ExpectArmAtHome(out, 1e-6, "moved across goal expiry");
}

// `virtual_tcp_mode: disabled`: both frames are always tool0 (kNone every tick).
TEST_F(TaskControllerUrdfTest, VirtualTcpDisabledPathUnchanged) {
  ASSERT_EQ(ctrl_->get_gains().vtcp.mode, VirtualTcpMode::kDisabled);
  EXPECT_FALSE(ctrl_->GetControlFrameIdForTesting().is_vtcp);

  auto out = RunTicks(20);
  EXPECT_FALSE(out.virtual_tcp_pose_valid);
  ExpectArmAtHome(out, 1e-6, "moved with the virtual TCP disabled");

  // An external goal still executes with no frame ceremony in the way.
  const auto tcp0 = ctrl_->tcp_position();
  const auto target = ArmTarget(tcp0, 0.03, 0.0, 0.02);
  ctrl_->SetDeviceTarget(0, target);
  RunTicks(600);
  ExpectTcpAt(target, 1e-3);
}

// ClassifyFrameTransition ignores the member mask in the two cases below, so a
// wrong derivation leaves no other trace.
TEST_F(TaskControllerUrdfTest, ControlFrameIdReportsMemberMaskPerMode) {
  auto gains = ctrl_->get_gains();
  gains.vtcp.mode = VirtualTcpMode::kCentroid;
  ctrl_->set_gains(gains);
  RunTicks(1);
  auto id = ctrl_->GetControlFrameIdForTesting();
  EXPECT_TRUE(id.is_vtcp);
  EXPECT_EQ(id.member_mask, 0b1111) << "all four serial-FK fingertips participate";

  // kConstant does not read fingertips: its mask is pinned across dropouts.
  gains.vtcp.mode = VirtualTcpMode::kConstant;
  gains.vtcp.offset = {0.0, 0.0, 0.05};
  ctrl_->set_gains(gains);
  RunTicks(1);
  id = ctrl_->GetControlFrameIdForTesting();
  EXPECT_TRUE(id.is_vtcp);
  EXPECT_EQ(id.member_mask, 0xFF);

  // No hand FK → no members; a surviving mask would be a stale set.
  state_.devices[1].valid = false;
  RunTicks(1);
  id = ctrl_->GetControlFrameIdForTesting();
  EXPECT_FALSE(id.is_vtcp);
  EXPECT_EQ(id.member_mask, 0);
}

// ── virtual_tcp_* parameters (#847) ─────────────────────────────────────────
//
// The set-parameters callback is the only runtime writer of gains.vtcp; it is
// driven directly (the compliance suite covers the node half). Inactive-only
// contract: stored values seed the hold after activation; a set while active is
// refused without touching the gains.

TEST_F(TaskControllerUrdfTest, VtcpParamSetInactiveSeedsAfterActivate) {
  const auto inactive = InactiveState();
  ASSERT_FALSE(ctrl_->IsActiveForTesting());
  ASSERT_EQ(ctrl_->get_gains().vtcp.mode, VirtualTcpMode::kDisabled)
      << "the fixture must start on tool0 for the set to move the control point";

  // One batch, as the GUI sends it.
  const auto r = ctrl_->OnGainParametersSetForTesting({
      rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "constant"),
      rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam,
                        std::vector<double>{0.0, 0.0, 0.05}),
      rclcpp::Parameter(integrated_bringup::kVirtualTcpOrientationParam,
                        std::vector<double>{0.0, 0.0, 0.0}),
  });
  ASSERT_TRUE(r.successful) << r.reason;
  const auto vtcp = ctrl_->get_gains().vtcp;
  ASSERT_EQ(vtcp.mode, VirtualTcpMode::kConstant);
  ASSERT_EQ(vtcp.offset, (std::array<double, 3>{0.0, 0.0, 0.05}));

  ASSERT_EQ(ctrl_->on_activate(inactive), kSuccess);

  // The seed tick must not spend the 5 cm as error.
  auto out = RunTicks(1);
  ASSERT_TRUE(out.virtual_tcp_pose_valid);
  ASSERT_TRUE(out.arm_tip_pose_valid);
  const double dx = out.virtual_tcp_pose.position[0] - out.arm_tip_pose.position[0];
  const double dy = out.virtual_tcp_pose.position[1] - out.arm_tip_pose.position[1];
  const double dz = out.virtual_tcp_pose.position[2] - out.arm_tip_pose.position[2];
  EXPECT_NEAR(std::sqrt(dx * dx + dy * dy + dz * dz), 0.05, 1e-6)
      << "the stored offset is not the one the controller runs with";
  ExpectArmAtHome(out, 1e-9, "moved on the first tick after activation");
  out = RunTicks(20);
  ExpectArmAtHome(out, 1e-6, "drifted after activation");
}

TEST_F(TaskControllerUrdfTest, VtcpParamSetRefusedWhileActive) {
  const auto inactive = InactiveState();
  ASSERT_EQ(ctrl_->on_activate(inactive), kSuccess);
  const auto before = ctrl_->get_gains();

  // Each key alone, each with a value that would be accepted while inactive.
  for (const auto& p : {
           rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "constant"),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam,
                             std::vector<double>{0.0, 0.0, 0.05}),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOrientationParam,
                             std::vector<double>{0.0, 0.0, 0.1}),
       }) {
    const auto r = ctrl_->OnGainParametersSetForTesting({p});
    EXPECT_FALSE(r.successful) << p.get_name() << " accepted while active";
    EXPECT_EQ(r.reason, integrated_bringup::kVtcpRefusedActiveReason);
  }
  // One refusal aborts the whole batch, ordinary gain included.
  const auto r = ctrl_->OnGainParametersSetForTesting({
      rclcpp::Parameter("null_kp", before.null_kp + 1.0),
      rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam,
                        std::vector<double>{0.0, 0.0, 0.05}),
  });
  EXPECT_FALSE(r.successful);

  const auto after = ctrl_->get_gains();
  EXPECT_EQ(after.vtcp.mode, before.vtcp.mode);
  EXPECT_EQ(after.vtcp.offset, before.vtcp.offset);
  EXPECT_EQ(after.vtcp.orientation, before.vtcp.orientation);
  EXPECT_EQ(after.null_kp, before.null_kp);

  // The gate is the activity flag, not a latch: deactivation reopens it.
  ASSERT_EQ(ctrl_->on_deactivate(inactive), kSuccess);
  const auto reopened = ctrl_->OnGainParametersSetForTesting({rclcpp::Parameter(
      integrated_bringup::kVirtualTcpOffsetParam, std::vector<double>{0.0, 0.0, 0.05})});
  EXPECT_TRUE(reopened.successful) << reopened.reason;
}

// ── E-STOP ───────────────────────────────────────────────────────────────────

// E-STOP drives the arm toward the YAML safe position at the velocity limit,
// keeps the arm-tip TF, withholds vtcp/fingertip TFs; the hand holds.
TEST_F(TaskControllerUrdfTest, EstopDrivesTowardSafePositionKeepsTf) {
  for (int i = 0; i < kHandDof; ++i) {
    state_.devices[1].positions[static_cast<std::size_t>(i)] = 0.4;
  }
  ctrl_->TriggerEstop();
  EXPECT_TRUE(ctrl_->IsEstopped());

  auto out = RunTicks(250);

  // Joint 1 (home 0.7, safe 0.0) has moved measurably toward zero.
  EXPECT_LT(out.devices[0].commands[1], 0.5);
  EXPECT_GT(out.devices[0].commands[1], 0.0);
  EXPECT_EQ(out.devices[0].goal_type, rtc::GoalType::kJoint);
  EXPECT_TRUE(out.arm_tip_pose_valid);
  EXPECT_FALSE(out.virtual_tcp_pose_valid);
  for (std::size_t f = 0; f < out.task_link_pose_valid.size(); ++f) {
    EXPECT_FALSE(out.task_link_pose_valid[f]);
  }
  // Hand holds its measured position under E-STOP.
  EXPECT_NEAR(out.devices[1].commands[0], 0.4, 1e-9);

  ctrl_->ClearEstop();
  EXPECT_FALSE(ctrl_->IsEstopped());
  out = RunTicks(3);
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.devices[0].goal_type, rtc::GoalType::kTask);
}

// ── Single-device configuration ──────────────────────────────────────────────

// num_devices == 1: every devices[1] block is skipped.
TEST_F(TaskControllerUrdfTest, SingleDeviceStateSkipsHandPaths) {
  state_.num_devices = 1;
  auto out = RunTicks(5);
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.num_devices, 1);
  ExpectArmAtHome(out, 1e-6, "moved on a single-device state");
}

// ── Over-reported device channels (#265 S-A / #172) ──────────────────────────

// `num_channels` is wire-derived and can exceed the model's nv, so every arm loop
// over nv-wide vectors must intersect the two. Channels past the model hold at
// measured, never 0 ("go to the origin" on a position lane).
TEST_F(TaskControllerUrdfTest, OverReportedChannelsHoldMeasuredAndStayInModelBounds) {
  constexpr int kExtra = 3;
  constexpr std::array<double, kExtra> kSpare = {0.31, -0.42, 0.53};
  state_.devices[0].num_channels = kArmDof + kExtra;
  for (int k = 0; k < kExtra; ++k) {
    state_.devices[0].positions[static_cast<std::size_t>(kArmDof + k)] =
        kSpare[static_cast<std::size_t>(k)];
  }

  // RunTicks feeds back only kArmDof channels; the spares keep their values.
  auto out = RunTicks(5);

  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.devices[0].num_channels, kArmDof + kExtra);
  // Model-backed channels are unaffected.
  ExpectArmAtHome(out, 1e-6, "drifted once the device over-reported channels");
  // Channels beyond the model hold at measured — not 0.0.
  for (int k = 0; k < kExtra; ++k) {
    EXPECT_DOUBLE_EQ(out.devices[0].commands[static_cast<std::size_t>(kArmDof + k)],
                     kSpare[static_cast<std::size_t>(k)])
        << "spare channel " << k << " was not held at its measured position";
  }
}

// ── Model-less tier ──────────────────────────────────────────────────────────

// Without LoadConfig/model, E-STOP still commands toward the zero safe position.
TEST(TaskControllerNoModelTest, EstopComputeWithoutModelIsSafe) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  ctrl.TriggerEstop();

  ControllerState state = MakeIiwa7LeapState();
  const auto out = ctrl.Compute(state);

  EXPECT_FALSE(out.arm_tip_pose_valid);  // no arm_handle_ → TF withheld
  for (int i = 0; i < kArmDof; ++i) {
    const double cmd = out.devices[0].commands[static_cast<std::size_t>(i)];
    EXPECT_TRUE(std::isfinite(cmd));
    // One clamped step from measured toward the (zero) safe position.
    EXPECT_NEAR(cmd, kArmHome[static_cast<std::size_t>(i)], 2.0 * kDt + 1e-9);
  }
  // Hand holds measured (zeros).
  EXPECT_NEAR(out.devices[1].commands[0], 0.0, 1e-12);
}

// ── LoadConfig validation ────────────────────────────────────────────────────

YAML::Node MinimalValidYaml() {
  return YAML::Load(R"(
arm_dof: 7
estop:
  arm_safe_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
fsm:
  pi_rotation_margin: 0.15
  contact_stop_release_eps: 0.005
)");
}

TEST(TaskControllerLoadConfigTest, MinimalYamlLoads) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  EXPECT_NO_THROW(ctrl.LoadConfig(MinimalValidYaml()));
}

// LoadConfig must resolve the mode BEFORE the gains Store (B-1); only a
// non-default value can tell. Sister pin on the joint controller (ordering is
// written per controller).
TEST(TaskControllerLoadConfigTest, GraspControllerTypeReachesGains) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["grasp_controller_type"] = "none";
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_EQ(ctrl.get_gains().grasp_hand_mode, integrated_bringup::GraspHandMode::kNone);
}

// ── #277 / NUM-6: the sixth posture-gain consumer ───────────────────────────
//
// K_p < 0 silently drifts the null-space posture AWAY from its target, and
// `null_kp` is a runtime ROS parameter here.
TEST(TaskControllerLoadConfigTest, NegativeNullKpIsFlooredByTheLoader) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["null_kp"] = -0.5;
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().null_kp, 0.0)
      << "a divergent posture gain reached the gains POD";

  // A floor, not a rewrite.
  cfg["null_kp"] = 0.5;
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().null_kp, 0.5);

  // Unconditional: an ABSENT key must not leave a negative value in the POD.
  auto g = ctrl.get_gains();
  g.null_kp = -0.5;
  ctrl.set_gains(g);
  auto no_key = MinimalValidYaml();
  ASSERT_FALSE(no_key["null_kp"]);
  ASSERT_NO_THROW(ctrl.LoadConfig(no_key));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().null_kp, 0.0)
      << "an absent key left a negative posture gain in the POD";
}

// ── #282: the retired `damping` key is ignored, never mapped ────────────────
//
// A constant λ is not the λ_max of an adaptive ramp (rtc_controllers/README.md),
// and a stale key must not stop a shipped config's bring-up.
TEST(TaskControllerLoadConfigTest, RetiredDampingKeyIsIgnoredAndNotMappedOntoMaxDamping) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["damping"] = 0.9;  // a value nothing should adopt
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));

  const auto g = ctrl.get_gains();
  EXPECT_DOUBLE_EQ(g.max_damping, DemoTaskController::Gains{}.max_damping)
      << "the retired constant λ was mapped onto λ_max — that mapping is the guess this "
         "contract exists to refuse";
  EXPECT_DOUBLE_EQ(g.singularity_threshold, DemoTaskController::Gains{}.singularity_threshold);
}

// Both §6.5 keys are read and floored with the shared symbols (NUM-1 / NUM-2).
TEST(TaskControllerLoadConfigTest, DlsKeysAreParsedAndFlooredByTheLoader) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["max_damping"] = 0.07;
  cfg["singularity_threshold"] = 0.03;
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().max_damping, 0.07);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().singularity_threshold, 0.03);

  // Sub-floor values are floored (σ₀ ≤ 0 would disarm §6.5 everywhere).
  cfg["max_damping"] = 1e-9;
  cfg["singularity_threshold"] = -1.0;
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().max_damping, rtc::compliance::kMinMaxDamping);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().singularity_threshold, rtc::compliance::kMinSigma0);

  // A floor is not a clamp: non-finite passes through for the downstream check.
  cfg["max_damping"] = ".nan";
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_TRUE(std::isnan(ctrl.get_gains().max_damping))
      << "a non-finite λ_max was laundered into the floor";

  // Same for σ₀: `std::max(kMinSigma0, NaN)` would return 1e-6.
  cfg["max_damping"] = 0.05;
  cfg["singularity_threshold"] = ".nan";
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_TRUE(std::isnan(ctrl.get_gains().singularity_threshold))
      << "a non-finite σ₀ was laundered into the floor";
}

// Runs LoadConfig(cfg) on a fresh controller; returns the error message or "".
std::string TaskLoadError(const YAML::Node& cfg) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  try {
    ctrl.LoadConfig(cfg);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

// ── #302: LoadConfig and OnGainParametersSet must agree on gain length ──────
//
// The parameter surface rejects size != 3, so the file loader must too.
// Message-matched so no unrelated throw can satisfy the assertion.
TEST(TaskControllerLoadConfigTest, MisShapedCartesianGainSequenceThrows) {
  auto over_long = MinimalValidYaml();
  over_long["kp_translation"] = std::vector<double>{1.0, 2.0, 3.0, 4.0};
  EXPECT_NE(TaskLoadError(over_long).find("kp_translation"), std::string::npos);
  EXPECT_NE(TaskLoadError(over_long).find("3-entry"), std::string::npos);

  auto short_seq = MinimalValidYaml();
  short_seq["kp_rotation"] = std::vector<double>{1.0, 2.0};
  EXPECT_NE(TaskLoadError(short_seq).find("kp_rotation"), std::string::npos);

  auto scalar = MinimalValidYaml();
  scalar["kp_translation"] = 0.5;
  EXPECT_NE(TaskLoadError(scalar).find("kp_translation"), std::string::npos);
}

TEST(TaskControllerLoadConfigTest, ExactWidthCartesianGainsAreAppliedAndAbsentKeysKeepDefaults) {
  // Non-vacuity for the case above. The whole triple is asserted: a partial fill
  // would leave a gain no operator wrote.
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  const auto defaults = ctrl.get_gains();

  auto cfg = MinimalValidYaml();
  cfg["kp_translation"] = std::vector<double>{7.0, 8.0, 9.0};
  ASSERT_NO_THROW(ctrl.LoadConfig(cfg));
  EXPECT_DOUBLE_EQ(ctrl.get_gains().kp_translation[0], 7.0);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().kp_translation[2], 9.0);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().kp_rotation[2], defaults.kp_rotation[2])
      << "an absent key must stay at its default, not become a config error";

  // A rejected reconfigure must not leave a half-written gain behind either.
  auto bad = MinimalValidYaml();
  bad["kp_translation"] = std::vector<double>{1.0, 2.0};
  EXPECT_THROW(ctrl.LoadConfig(bad), std::runtime_error);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().kp_translation[0], 7.0)
      << "a mis-shaped sequence partially overwrote the live gain";
  EXPECT_DOUBLE_EQ(ctrl.get_gains().kp_translation[2], 9.0);
}

TEST(TaskControllerLoadConfigTest, MissingEstopThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg.remove("estop");
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, MissingFsmThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg.remove("fsm");
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, PiRotationMarginOutOfRangeThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["fsm"]["pi_rotation_margin"] = 2.0;  // > π/2
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, ReleaseEpsOutOfRangeThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["fsm"]["contact_stop_release_eps"] = 0.5;  // > 0.1
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, LpfCutoffAboveNyquistThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  ctrl.SetControlRate(500.0);
  auto cfg = MinimalValidYaml();
  cfg["fsm"]["contact_stop_lpf_cutoff_hz"] = 400.0;  // ≥ control_rate/2
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

// The guard keys are optional, so a typo silently keeps the defaults: these three
// separate "YAML honoured" from "YAML parsed".
TEST(TaskControllerLoadConfigTest, ForceGuardKeysReachGains) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["fsm"]["contact_stop_force_guard_delta_n"] = 2.5;
  cfg["fsm"]["contact_stop_force_guard_max_hold_ticks"] = 5;
  ctrl.LoadConfig(cfg);
  EXPECT_DOUBLE_EQ(ctrl.get_gains().contact_stop_force_guard_delta_n, 2.5);
  EXPECT_EQ(ctrl.get_gains().contact_stop_force_guard_max_hold_ticks, 5);
}

TEST(TaskControllerLoadConfigTest, ForceGuardDeltaOutOfRangeThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  // 0 would reject every triplet whose axis moved at all.
  cfg["fsm"]["contact_stop_force_guard_delta_n"] = 0.0;
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, ForceGuardHoldTicksOutOfRangeThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["fsm"]["contact_stop_force_guard_max_hold_ticks"] = -1;
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

TEST(TaskControllerLoadConfigTest, UnknownLogMsgTypeThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  cfg["logs"] = YAML::Load(R"([{msg_type: rtc_msgs/Bogus}])");
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

// Lands on the arm_dof/length cross-check (#340).
TEST(TaskControllerLoadConfigTest, OversizedSafePositionThrows) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  auto cfg = MinimalValidYaml();
  YAML::Node big(YAML::NodeType::Sequence);
  for (int i = 0; i < 33; ++i) {  // > kDemoTaskMaxArmDof
    big.push_back(0.0);
  }
  cfg["estop"]["arm_safe_position"] = big;
  EXPECT_THROW(ctrl.LoadConfig(cfg), std::runtime_error);
}

// ── #340: `arm_dof` is the DoF source, cross-checked against the safe position ─
//
// The message is asserted too: LoadConfig has many other ways to throw.

// TaskLoadError of MinimalValidYaml() after `mutate`.
std::string TaskLoadConfigError(const std::function<void(YAML::Node&)>& mutate) {
  auto cfg = MinimalValidYaml();
  mutate(cfg);
  return TaskLoadError(cfg);
}

TEST(TaskArmDofSourceTest, UnmutatedFixtureLoads) {
  EXPECT_EQ(TaskLoadConfigError([](YAML::Node&) {}), "");
}

TEST(TaskArmDofSourceTest, SafePositionLengthDisagreeingWithArmDofThrows) {
  const std::string msg = TaskLoadConfigError([](YAML::Node& cfg) { cfg["arm_dof"] = 6; });
  EXPECT_NE(msg.find("demo_task_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("arm_safe_position"), std::string::npos) << msg;
}

TEST(TaskArmDofSourceTest, MissingArmDofThrowsWithMigrationInstructions) {
  const std::string msg = TaskLoadConfigError([](YAML::Node& cfg) { cfg.remove("arm_dof"); });
  EXPECT_NE(msg.find("demo_task_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("arm_dof: 7"), std::string::npos)
      << "the message must name the value implied by the safe-position length: " << msg;
}

TEST(TaskArmDofSourceTest, MissingEstopSectionThrowsFromTheSharedParser) {
  const std::string msg = TaskLoadConfigError([](YAML::Node& cfg) { cfg.remove("estop"); });
  EXPECT_NE(msg.find("demo_task_controller"), std::string::npos) << msg;
  EXPECT_NE(msg.find("estop"), std::string::npos) << msg;
}

TEST(TaskArmDofSourceTest, ArmDofAboveTheControllerCapThrows) {
  const std::string msg = TaskLoadConfigError(
      [](YAML::Node& cfg) { cfg["arm_dof"] = integrated_bringup::kDemoTaskMaxArmDof + 1; });
  EXPECT_NE(msg.find("arm_dof"), std::string::npos) << msg;
  EXPECT_NE(msg.find("out of range"), std::string::npos) << msg;
}

// ── E-STOP telemetry freshness (#234 P-1) ──────────────────────────────────
//
// An E-STOP tick that stores nothing ships the pre-E-STOP body under the current
// stamp. Read through the SeqLock: only that tells "filled, never stored" apart.
TEST_F(TaskControllerUrdfTest, EstopTickPublishesThisTicksBody) {
  state_.devices[1].num_inference_groups = 3;
  state_.devices[1].num_sensor_channels = 0;
  SetFingertipForce(state_, 0, 5.0f);
  SetFingertipForce(state_, 1, 5.0f);
  RunTicks(2);
  ASSERT_TRUE(ctrl_->GetPublishedGraspStateForTesting().grasp_detected);

  ctrl_->TriggerEstop();
  SetFingertipForce(state_, 0, 0.0f);
  SetFingertipForce(state_, 1, 0.0f);
  RunTicks(2);

  // NOTE: no force_pi block here, so these zeros pin "never filled", not
  // "cleared" — EstopClearsAPopulatedForcePiDiagnostic pins the clearing.
  const auto published = ctrl_->GetPublishedGraspStateForTesting();
  EXPECT_EQ(published.num_active_contacts, 0);
  EXPECT_FALSE(published.grasp_detected);
  EXPECT_NEAR(published.force_magnitude[0], 0.0f, 1e-4f);
  EXPECT_FALSE(published.pull.valid);
  EXPECT_FALSE(published.pull.slip_risk);
  for (std::size_t i = 0; i < published.finger_s.size(); ++i) {
    EXPECT_FLOAT_EQ(published.finger_s[i], 0.0f) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_filtered_force[i], 0.0f) << "finger " << i;
    EXPECT_FLOAT_EQ(published.finger_force_error[i], 0.0f) << "finger " << i;
    // A frozen stiffness estimate would read as live; 0.0 is unreachable while
    // the servo runs, so it marks not-computed (#424).
    EXPECT_FLOAT_EQ(published.finger_stiffness_est[i], 0.0f) << "finger " << i;
  }
}

}  // namespace

// ── grasp_diag.csv (#428), task lane ────────────────────────────────────────
//
// Symmetric with JointGraspDiagLogTest (the push site is duplicated). The task
// lane has NO E-STOP early-return: its valid=0 rows come from ComputeSecondary
// being skipped.

namespace {

namespace grasp_diag_fs = std::filesystem;

using integrated_bringup::testfx::ColumnIndex;
using integrated_bringup::testfx::ReadLines;
using integrated_bringup::testfx::SplitCsv;
using rtc::testing::ScopedSessionDir;

class TaskGraspDiagLogTest : public TaskForcePiBuiltTest {
 protected:
  ScopedSessionDir session_{"grasp_diag_task"};
  rtc::ControllerLogSet log_set_{"task_diag_test"};
  std::vector<std::string> finger_names_{"thumb", "index"};

  struct Entry {
    std::string msg_type;
    std::string instance;
  };

  void BindGraspDiag() {
    const std::vector<Entry> entries{{std::string(integrated_bringup::kGraspDiagLogMsgType),
                                      std::string(integrated_bringup::kGraspDiagLogInstance)}};
    integrated_bringup::LogRegistrationContext ctx{
        .logger = rclcpp::get_logger("grasp_diag_task_test"),
        .log_set = log_set_,
        .grasp_diag_enabled = true,
        .grasp_diag_finger_names = finger_names_,
    };
    auto reg = integrated_bringup::RegisterControllerLogs(entries, ctx);
    ASSERT_EQ(reg.status, integrated_bringup::LogRegistrationStatus::kSuccess);
    bound_ = static_cast<bool>(reg.handles.grasp_diag);
    ctrl_->SetGraspDiagLogHandleForTesting(std::move(reg.handles.grasp_diag));
  }

  grasp_diag_fs::path CsvPath() const {
    for (const auto& ch : log_set_.Channels()) {
      if (ch.first == integrated_bringup::kGraspDiagLogInstance) {
        return ch.second;
      }
    }
    return {};
  }

  bool bound_{false};
};

}  // namespace

TEST_F(TaskGraspDiagLogTest, EveryTickProducesOneRowAndKEstTracksTheControllersOwn) {
  BindGraspDiag();
  ASSERT_TRUE(bound_) << "channel did not register — the rest of this test is vacuous";
  ASSERT_TRUE(ctrl_->SetGraspKEstMaxForTesting(400.0));
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();

  // 800: at 400 this lane's estimate is still on its 1.0 seed, and the equality
  // below would pass against a column hardcoded to the seed.
  constexpr int kTicks = 800;
  for (int i = 0; i < kTicks; ++i) {
    const float f = 0.5F + 0.001F * static_cast<float>(i);
    SetFingertipForce(state_, 0, f);
    SetFingertipForce(state_, 1, f);
    (void)RunTicks(1, /*feedback_hand=*/false);
    // A single trailing drain would overrun the 512-deep ring.
    if (i % 100 == 99) {
      log_set_.DrainAll();
    }
  }
  log_set_.DrainAll();
  ASSERT_EQ(log_set_.TotalDropCount(), 0U);

  const auto lines = ReadLines(CsvPath());
  EXPECT_EQ(lines.size(), static_cast<std::size_t>(kTicks) + 1U) << "header + one row per tick";

  const auto header = SplitCsv(lines[0]);
  const auto last = SplitCsv(lines.back());
  const auto fs_states = ctrl_->GetGraspFingerStatesForTesting();
  ASSERT_FALSE(fs_states.empty());

  bool left_seed = false;
  for (std::size_t i = 0; i < fs_states.size() && i < finger_names_.size(); ++i) {
    const auto col = ColumnIndex(header, "k_est_" + finger_names_[i]);
    ASSERT_LT(col, header.size());
    EXPECT_FLOAT_EQ(std::stof(last[col]), static_cast<float>(fs_states[i].K_contact_est))
        << "finger " << finger_names_[i];
    if (fs_states[i].K_contact_est != 1.0) {
      left_seed = true;
    }
  }
  EXPECT_TRUE(left_seed) << "estimate never left its seed — the equality cannot tell a live "
                            "column from a constant";
}

// valid=0 by a different route than the joint lane: the per-tick `ran` flag is
// the only thing marking the row.
TEST_F(TaskGraspDiagLogTest, EstopTickStillLeavesAValidZeroRow) {
  BindGraspDiag();
  ASSERT_TRUE(bound_);
  ASSERT_TRUE(ctrl_->CommandGraspForTesting(2.0));
  PrimeContact();
  for (int i = 0; i < 50; ++i) {
    SetFingertipForce(state_, 0, 0.5F + 0.001F * static_cast<float>(i));
    SetFingertipForce(state_, 1, 0.5F + 0.001F * static_cast<float>(i));
    (void)RunTicks(1, /*feedback_hand=*/false);
  }
  ctrl_->TriggerEstop();
  (void)RunTicks(1, /*feedback_hand=*/false);
  log_set_.DrainAll();
  ASSERT_EQ(log_set_.TotalDropCount(), 0U) << "the ring overflowed; a missing row proves nothing";

  const auto lines = ReadLines(CsvPath());
  ASSERT_GE(lines.size(), 3U);
  const auto header = SplitCsv(lines[0]);
  const auto valid_col = ColumnIndex(header, "valid");
  ASSERT_LT(valid_col, header.size());
  EXPECT_EQ(SplitCsv(lines.back())[valid_col], "0");
  EXPECT_EQ(SplitCsv(lines[lines.size() - 2U])[valid_col], "1")
      << "the preceding servo tick must be valid, or this proves nothing";
}

// ── §7.3 joint tail: the arm command is bounded by the joint limits (#478) ───
//
// The tail's algebra and ORDER are test_joint_command_tail's; asserted here is
// that this binding CALLS it, on the arm device, with its configured limits.
namespace {

/// The shipped arm configs with the position band narrowed to `home ± half`.
std::map<std::string, rtc::DeviceNameConfig> NarrowArmBandForTask(double half) {
  auto configs = MakeIiwa7LeapDeviceConfigs();
  auto& limits = configs["iiwa7"].joint_limits.value();
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    limits.position_lower[ui] = kArmHome[ui] - half;
    limits.position_upper[ui] = kArmHome[ui] + half;
  }
  return configs;
}

/// Final arm command of one CLIK program under `configs`; only the configs differ
/// between the two runs.
std::array<double, kArmDof> RunToTargetUnderConfigs(
    const std::map<std::string, rtc::DeviceNameConfig>& configs, double* worst_step) {
  DemoTaskController ctrl("", DemoTaskController::Gains{});
  BringUp(ctrl, kTaskYaml, configs);

  auto state = MakeIiwa7LeapState();
  auto out = ctrl.Compute(state);  // seed the hold target from the measured pose

  const auto tcp0 = ctrl.tcp_position();
  // +0.10 m is well past what a 0.005 rad band can reach.
  const auto target = ArmTarget(tcp0, 0.10, -0.08, 0.06);
  ctrl.SetDeviceTarget(0, target);

  std::array<double, kArmDof> prev = kArmHome;
  *worst_step = 0.0;
  for (int k = 0; k < 1200; ++k) {
    state.iteration += 1;
    out = ctrl.Compute(state);
    for (int i = 0; i < kArmDof; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      const double q = out.devices[0].commands[ui];
      state.devices[0].positions[ui] = q;
      *worst_step = std::max(
          *worst_step, std::abs(q - prev[ui]) /
                           MakeIiwa7LeapDeviceConfigs()["iiwa7"].joint_limits->max_velocity[ui]);
      prev[ui] = q;
    }
  }
  std::array<double, kArmDof> last{};
  for (int i = 0; i < kArmDof; ++i) {
    last[static_cast<std::size_t>(i)] = out.devices[0].commands[static_cast<std::size_t>(i)];
  }
  return last;
}

}  // namespace

TEST(TaskControllerJointTail, TheArmCommandStaysInsideTheConfiguredBand) {
  constexpr double kHalf = 0.005;

  // POSITIVE CONTROL FIRST: the shipped band must let the program travel past kHalf.
  double free_step = 0.0;
  const auto free_run = RunToTargetUnderConfigs(MakeIiwa7LeapDeviceConfigs(), &free_step);
  double free_excursion = 0.0;
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    free_excursion = std::max(free_excursion, std::abs(free_run[ui] - kArmHome[ui]));
  }
  ASSERT_GT(free_excursion, kHalf)
      << "the unbounded run never left the band, so the bounded run proves nothing";

  double bounded_step = 0.0;
  const auto bounded = RunToTargetUnderConfigs(NarrowArmBandForTask(kHalf), &bounded_step);
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    EXPECT_GE(bounded[ui], kArmHome[ui] - kHalf - 1e-12) << "arm joint " << i << " below its band";
    EXPECT_LE(bounded[ui], kArmHome[ui] + kHalf + 1e-12) << "arm joint " << i << " above its band";
  }
  // The rebound bounds the step that SURVIVES the clamp.
  EXPECT_LE(bounded_step, kDt + 1e-12) << "a bounded command stepped past max_velocity·dt";
}

// ── §7.3 joint tail: what the band did is REPORTED too (#484) ───────────────
//
// An arm held against its band and a settled arm look identical in every other
// output (joint_tail_stats.hpp).
namespace {

/// Every arm joint's band moved entirely BELOW `kArmHome`. Only a base outside
/// the band lets the clamp WIDEN a step for the rebound; hence gap > v_max·dt.
std::map<std::string, rtc::DeviceNameConfig> ArmBandBelowHomeForTask(double gap, double width) {
  auto configs = MakeIiwa7LeapDeviceConfigs();
  auto& limits = configs["iiwa7"].joint_limits.value();
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    limits.position_upper[ui] = kArmHome[ui] - gap;
    limits.position_lower[ui] = kArmHome[ui] - gap - width;
  }
  return configs;
}

/// Holds at the measured pose under the band and returns the tail's counts.
void HoldUnderBand(const std::map<std::string, rtc::DeviceNameConfig>& configs, int ticks,
                   std::uint64_t* clamp_ticks, std::uint64_t* rebound_ticks) {
  DemoTaskController ctrl("", DemoTaskController::Gains{});
  BringUp(ctrl, kTaskYaml, configs);

  auto state = MakeIiwa7LeapState();
  auto out = ctrl.Compute(state);  // seed the hold target from the measured pose
  for (int k = 0; k < ticks; ++k) {
    state.iteration += 1;
    out = ctrl.Compute(state);
    for (int i = 0; i < kArmDof; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      state.devices[0].positions[ui] = out.devices[0].commands[ui];
    }
  }
  const auto& stats = ctrl.GetJointTailStatsForTesting();
  *clamp_ticks = stats.clamp_ticks.load();
  *rebound_ticks = stats.rebound_ticks.load();
}

}  // namespace

TEST(TaskControllerJointTail, TheTailReportIsCountedAndIsSilentOnAShippedBand) {
  // 50 mrad is far past one tick of travel (~3.4 mrad at 1.71 rad/s).
  constexpr double kGap = 0.05;
  constexpr int kTicks = 20;
  const auto& limits = MakeIiwa7LeapDeviceConfigs()["iiwa7"].joint_limits.value();
  double slowest_step = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kArmDof; ++i) {
    slowest_step = std::min(slowest_step, limits.max_velocity[static_cast<std::size_t>(i)] * kDt);
  }
  ASSERT_GT(kGap, slowest_step) << "the gap no longer outruns one tick of travel";

  // Asserted as a PAIR (cf. ComplianceMarginGate): a stuck-on counter would move too.
  std::uint64_t shipped_clamp = 0;
  std::uint64_t shipped_rebound = 0;
  HoldUnderBand(MakeIiwa7LeapDeviceConfigs(), kTicks, &shipped_clamp, &shipped_rebound);
  EXPECT_EQ(shipped_clamp, 0U) << "holding inside the shipped iiwa7 band clamped a command";
  EXPECT_EQ(shipped_rebound, 0U);

  std::uint64_t shifted_clamp = 0;
  std::uint64_t shifted_rebound = 0;
  HoldUnderBand(ArmBandBelowHomeForTask(kGap, /*width=*/0.5), kTicks, &shifted_clamp,
                &shifted_rebound);
  EXPECT_GT(shifted_clamp, 0U)
      << "the hold command sat outside the band and nothing counted the clamp";
  // The ORDER: rebound-first bounds the tiny pre-clamp step, then the clamp jumps
  // kGap and this counter reads 0.
  EXPECT_GT(shifted_rebound, 0U)
      << "the clamp widened the step and nothing rebounded it — 7.3's order is reversed";
}
