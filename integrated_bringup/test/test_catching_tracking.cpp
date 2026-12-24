// Catching tracking law, closed loop: sample → soft-catch reference → extended
// CLIK → arm command, on the shipped `ur5e_p1b` model and its real `catch_frame`.
//
// The oracle is independent: where the hand ended up is computed from a second
// pinocchio model driven at the commanded joints, never from the controller's
// cache (which can only agree with itself).
//
// The loop is closed with a perfect servo (state of tick n+1 = command of tick
// n), so a position-error assertion means "the law converges", not "the plant is
// slow". The clock is faked (SetClockForTesting) and advances one control period
// per tick, keeping the reference's time axis consistent with `dt`. The real
// clock path is covered by test_catching_supervisor_scenarios' *RealClock
// fixtures.

#include "arm_lag_fixture.hpp"
#include "catching_cloud_fixture.hpp"
#include "catching_tracking_fixture.hpp"
#include "integrated_bringup/controllers/demo_catching_controller.hpp"
#include "rtc_controllers/catching/catch_pose_ik_batch.hpp"
#include "rtc_urdf_bridge/pinocchio_model_builder.hpp"
#include "ur5e_p1b_test_fixture.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {

using integrated_bringup::DemoCatchingController;
using integrated_bringup::kCatchingArmDeviceIdx;
using integrated_bringup::testfx::CatchFrameOracle;
using integrated_bringup::testfx::FakeSteadyClock;
using integrated_bringup::testfx::kCatchFrame;
using integrated_bringup::testfx::kCatchXyz;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::kP1bHandDof;
using integrated_bringup::testfx::kUr5eArmDof;
using integrated_bringup::testfx::kUr5eHome;
using integrated_bringup::testfx::MakeConfigWithCatchFrame;
using integrated_bringup::testfx::SharedCatchFrameBuilder;
using integrated_bringup::testfx::TrackingYaml;
using rtc::ControllerOutput;
using rtc::ControllerState;

using namespace std::chrono_literals;

class CatchingTrackingTest : public ::testing::Test {
 protected:
  void SetUp() override {
    FakeSteadyClock::Restart();
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("catching_tracking_test");
    builder_ = SharedCatchFrameBuilder();
    oracle_ = std::make_unique<CatchFrameOracle>(*builder_);
    arm_names_ =
        integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs().at("ur5e").joint_state_names;
    topic_ = "/test_catching_tracking/prediction";

    // Where the catch frame starts, and where we will ask it to go.
    std::array<double, 64> home{};
    for (int i = 0; i < kUr5eArmDof; ++i) {
      home[static_cast<std::size_t>(i)] = kUr5eHome[static_cast<std::size_t>(i)];
    }
    start_pose_ = oracle_->PoseAt(arm_names_, home, kUr5eArmDof);
  }

  void TearDown() override {
    if (executor_) {
      executor_->remove_node(node_->get_node_base_interface());
    }
    pub_.reset();
    executor_.reset();
    node_.reset();
  }

  /// Bring the controller up with a plan at catch point `p_c` with approach axis
  /// `a_d`, then arm it. `tweak` edits the parsed YAML before configure so a case
  /// varies one key visibly. `t_c_offset_s` defaults to 5 s: the catch instant
  /// ends the approach (COMMITTED at t_c − T_freeze, DECEL at t_c), so it must
  /// lie beyond every run below.
  void BringUp(const Eigen::Vector3d& p_c, const Eigen::Vector3d& a_d, double gamma_f = 0.0,
               double t_c_offset_s = 5.0, const std::function<void(YAML::Node&)>& tweak = nullptr,
               const std::function<void(std::map<std::string, rtc::DeviceNameConfig>&)>&
                   device_tweak = nullptr) {
    ctrl_ = std::make_unique<DemoCatchingController>("");
    ctrl_->SetClockForTesting(&FakeSteadyClock::Now);
    ctrl_->SetSystemModelConfig(MakeConfigWithCatchFrame());
    ctrl_->SetSharedModelBuilder(builder_);
    // `device_tweak` edits the device limits (the position box comes from the
    // device, which the catching YAML cannot reach).
    auto devices = integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs();
    if (device_tweak) {
      device_tweak(devices);
    }
    ctrl_->SetDeviceNameConfigs(std::move(devices));
    const rclcpp_lifecycle::State prev;
    // on_configure runs LoadConfig itself (CM's 3-pass contract), so the YAML
    // goes in here; an empty node would re-parse nothing over the config.
    YAML::Node yaml = YAML::Load(TrackingYaml(topic_, p_c, a_d, gamma_f, t_c_offset_s));
    if (tweak) {
      tweak(yaml);
    }
    ASSERT_EQ(ctrl_->on_configure(prev, node_, yaml),
              DemoCatchingController::CallbackReturn::SUCCESS);
    ASSERT_EQ(ctrl_->on_activate(prev), DemoCatchingController::CallbackReturn::SUCCESS);
    ASSERT_EQ(ctrl_->GetPlannerThread(), nullptr)
        << "precondition: the planner wakes on the real clock (SetClockForTesting)";
    node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, true));

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_->get_node_base_interface());
    rclcpp::QoS qos{rclcpp::KeepLast(1)};
    qos.best_effort();
    pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic_, qos);

    // The measured state starts at the home posture.
    state_ = MakeState(kUr5eHome);
  }

  static ControllerState MakeState(const std::array<double, kUr5eArmDof>& arm) {
    ControllerState state{};
    state.num_devices = 2;
    state.dt = kDt;
    auto& a = state.devices[0];
    a.num_channels = kUr5eArmDof;
    a.valid = true;
    for (int i = 0; i < kUr5eArmDof; ++i) {
      a.positions[static_cast<std::size_t>(i)] = arm[static_cast<std::size_t>(i)];
    }
    auto& h = state.devices[1];
    h.num_channels = kP1bHandDof;
    h.valid = true;
    return state;
  }

  void PublishPrediction(std::uint64_t sequence, std::uint64_t generation = 42) {
    integrated_bringup::testing::CloudSpec spec;
    spec.n = 8;
    spec.sequence = sequence;
    spec.generation = generation;
    spec.p0 = ball_p0_;
    spec.vel = ball_vel_;
    auto msg = integrated_bringup::testing::MakeCloud(spec);
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const std::int64_t wall =
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() - 5'000'000;
    msg.header.stamp.sec = static_cast<std::int32_t>(wall / 1'000'000'000LL);
    msg.header.stamp.nanosec = static_cast<std::uint32_t>(wall % 1'000'000'000LL);
    pub_->publish(msg);
    for (int i = 0; i < 8; ++i) {
      executor_->spin_some(2ms);
    }
  }

  /// Run `ticks` closed-loop periods, re-publishing a prediction every 30 ms so
  /// the lane never goes stale; the clock steps one period per tick.
  void RunClosedLoop(int ticks, bool publish = true) {
    for (int t = 0; t < ticks; ++t) {
      if (publish && t % 15 == 0) {
        PublishPrediction(static_cast<std::uint64_t>(t / 15) + 1);
      }
      state_.iteration += 1;
      state_.t_relative_s = static_cast<double>(state_.iteration) * kDt;
      const ControllerOutput out = ctrl_->Compute(state_);
      last_output_ = out;
      if (out.devices[0].num_channels >= kUr5eArmDof) {
        // The perfect servo: what was commanded is what is measured next tick.
        for (int i = 0; i < kUr5eArmDof; ++i) {
          const auto ui = static_cast<std::size_t>(i);
          commanded_[ui] = out.devices[0].commands[ui];
          state_.devices[0].positions[ui] = out.devices[0].commands[ui];
        }
      }
      FakeSteadyClock::Step();
    }
  }

  pinocchio::SE3 CatchPose() { return oracle_->PoseAt(arm_names_, commanded_, kUr5eArmDof); }

  /// Largest per-joint |a − b| over the arm.
  static double LargestArmStep(const std::array<double, 64>& a, const std::array<double, 64>& b) {
    double largest = 0.0;
    for (int i = 0; i < kUr5eArmDof; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      largest = std::max(largest, std::abs(a[ui] - b[ui]));
    }
    return largest;
  }

  /// Lower `catching.enable` and let the node take it.
  void Disarm() {
    node_->set_parameter(rclcpp::Parameter(integrated_bringup::kCatchingEnableParam, false));
    executor_->spin_some(2ms);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<rtc_urdf_bridge::PinocchioModelBuilder> builder_;
  std::unique_ptr<CatchFrameOracle> oracle_;
  std::unique_ptr<DemoCatchingController> ctrl_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  std::vector<std::string> arm_names_;
  std::string topic_;
  pinocchio::SE3 start_pose_{pinocchio::SE3::Identity()};
  ControllerState state_{};
  ControllerOutput last_output_{};
  std::array<double, 64> commanded_{};
  /// Where the published prediction puts the ball (decode suite's diagonal by
  /// default; the lead-compensation case moves it into the arm's workspace).
  std::array<double, 3> ball_p0_{0.0, 0.0, 0.0};
  std::array<double, 3> ball_vel_{1.0, 2.0, 3.0};
};

// ── A static target converges ───────────────────────────────────────────────

TEST_F(CatchingTrackingTest, ConvergesToAStaticCatchPointAndAxis) {
  // γ_f = 0 makes the catch point the attractor (with γ ≡ 0 the ball drops out
  // of the dynamics): the static-target case. 6 cm away with the axis tilted
  // 15°, so both task rows have work to do.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.04, 0.03, 0.02);
  const Eigen::Vector3d z0 = start_pose_.rotation().col(2);
  const Eigen::Vector3d tilt_axis = z0.cross(Eigen::Vector3d::UnitZ()).normalized();
  const Eigen::Vector3d a_d = (Eigen::AngleAxisd(15.0 * M_PI / 180.0, tilt_axis) * z0).normalized();

  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, a_d));
  // Four ticks to cross IDLE → ARMED → TRACKING → APPROACH (one edge per tick;
  // the oracle plan is built when the supervisor is ready for one).
  RunClosedLoop(4);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach)
      << "the oracle plan never took the controller into APPROACH";

  // 1.4 s. The axis task sets the pace (K_a = 8 rad/s, 125 ms) and position is
  // tied to the remaining tilt (catch frame 0.145 m from the palm origin), so a
  // shorter run measures how far the law got, not where it converges.
  RunClosedLoop(700);

  const pinocchio::SE3 pose = CatchPose();
  const double position_error = (pose.translation() - p_c).norm();
  const Eigen::Vector3d z = pose.rotation().col(2);
  const double axis_error_deg = std::acos(std::clamp(z.dot(a_d), -1.0, 1.0)) * 180.0 / M_PI;

  EXPECT_LT(position_error, 1e-3) << "position error " << position_error * 1e3 << " mm";
  EXPECT_LT(axis_error_deg, 0.5) << "axis error " << axis_error_deg << " deg";
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach)
      << "the run aborted; last reason = " << static_cast<int>(ctrl_->GetLastReason());
}

// ── The boxes hold ──────────────────────────────────────────────────────────

/// Under each form of the CLIK's acceleration bound (kinematic, dynamic). The
/// run includes the tick the reference's saturation streak ends the approach:
/// under `dynamic` the command is at the velocity limit there, and a stop that
/// stepped it a second time on that tick left at twice the limit (#749).
class CatchingLimitsTest : public CatchingTrackingTest,
                           public ::testing::WithParamInterface<const char*> {};

TEST_P(CatchingLimitsTest, RespectsTheJointAndStepLimitsThroughout) {
  // A target far enough that the solver wants more than the joints can give —
  // when a box is all that stands between the law and a protective stop.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.45, -0.35, 0.30);
  const Eigen::Vector3d a_d = start_pose_.rotation().col(2);
  const std::string form = GetParam();
  // `sat_ticks` is set so the run ends as this case needs whatever the default:
  // the reference saturates from its first step and the streak ends the approach
  // at tick 60, before the lane goes stale (100 ticks, one repeated sequence).
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, a_d, 0.0, 5.0, [&form](YAML::Node& y) {
    y["catching"]["joint_cmd"]["accel_constraint"] = form;
    if (form == "kinematic") {
      // The form's own keys, high in the validator's range (no shipped value).
      y["catching"]["joint_cmd"]["task_accel_max_linear"] = 500.0;
      y["catching"]["joint_cmd"]["task_accel_max_angular"] = 500.0;
    }
    y["catching"]["supervisor"]["sat_ticks"] = 60;
  }));
  RunClosedLoop(4);  // IDLE → ARMED → TRACKING → APPROACH
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  const auto configs = integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs();
  const auto limits = configs.at("ur5e").joint_limits.value();
  std::array<double, kUr5eArmDof> previous = kUr5eHome;
  bool saturation_ended_the_approach = false;
  double speed_ratio = 0.0;         // this tick's worst |step| / limit
  double speed_ratio_before = 0.0;  // ...on the tick before the approach ended

  for (int t = 0; t < 200; ++t) {
    const bool in_approach = ctrl_->GetMode() == rtc::catching::Mode::kApproach;
    RunClosedLoop(1);
    if (in_approach && ctrl_->GetMode() != rtc::catching::Mode::kApproach) {
      saturation_ended_the_approach =
          ctrl_->GetMode() == rtc::catching::Mode::kRetreat &&
          ctrl_->GetLastReason() == rtc::catching::Reason::kRefSaturated;
      speed_ratio_before = speed_ratio;
    }
    if (last_output_.devices[0].num_channels < kUr5eArmDof) {
      continue;
    }
    speed_ratio = 0.0;
    for (int i = 0; i < kUr5eArmDof; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      const double q = last_output_.devices[0].commands[ui];
      // Position: inside the device box (the box itself is the contract).
      EXPECT_GE(q, limits.position_lower[ui] - 1e-9) << "joint " << i << " below its lower limit";
      EXPECT_LE(q, limits.position_upper[ui] + 1e-9) << "joint " << i << " above its upper limit";
      // Velocity: the per-tick step is bounded by the joint's limit; a solver
      // ignoring the box shows up as one large step.
      const double step = std::abs(q - previous[ui]) / kDt;
      EXPECT_LE(step, limits.max_velocity[ui] + 1e-6)
          << "joint " << i << " stepped at " << step << " rad/s on tick " << t;
      speed_ratio = std::max(speed_ratio, step / limits.max_velocity[ui]);
      previous[ui] = q;
    }
  }
  // The run has to contain the stop taking over from a moving arm (#749).
  EXPECT_TRUE(saturation_ended_the_approach)
      << "the approach did not end in the saturation abort; mode "
      << static_cast<int>(ctrl_->GetMode()) << ", last reason "
      << static_cast<int>(ctrl_->GetLastReason());
  if (form == "dynamic") {
    // ...with the command past half the velocity limit, so a second step on
    // that tick would have crossed the limit above.
    EXPECT_GT(speed_ratio_before, 0.5) << "the command was too slow for a doubled step to show";
  }
}

INSTANTIATE_TEST_SUITE_P(Forms, CatchingLimitsTest, ::testing::Values("kinematic", "dynamic"));

// ── The dynamic form bounds the arm torque ──────────────────────────────────

class CatchingTorqueTest : public CatchingTrackingTest {
 protected:
  static constexpr double kEta = 0.8;  // joint_cmd.eta_tau default

  /// Worst |τ_i| / (η·τ_max,i) over the arm across 300 ticks toward the far
  /// target. Oracle: RNEA on the actuated model (the one the controller drives,
  /// see CatchFrameOracle) along the commanded path, v_n = (q_n − q_{n−1})/dt,
  /// τ = RNEA(q_{n−1}, v_{n−1}, (v_n − v_{n−1})/dt). The hand sits at zero.
  double WorstTorqueRatio(const std::function<void(YAML::Node&)>& tweak, int& clik_failures) {
    const auto model =
        builder_->GetActuatedModel() ? builder_->GetActuatedModel() : builder_->GetFullModel();
    EXPECT_TRUE(model);
    pinocchio::Data data(*model);
    const auto limits =
        integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs().at("ur5e").joint_limits.value();
    std::array<Eigen::Index, kUr5eArmDof> vidx{};
    for (int i = 0; i < kUr5eArmDof; ++i) {
      const auto jid = model->getJointId(arm_names_[static_cast<std::size_t>(i)]);
      vidx[static_cast<std::size_t>(i)] = model->joints[jid].idx_v();
    }
    const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.45, -0.35, 0.30);
    const Eigen::Vector3d a_d = start_pose_.rotation().col(2);
    // t_c 5 s out (see BringUp): 300 ticks of APPROACH. No REF_SATURATED abort:
    // the far target saturates the reference by design (the load measured here),
    // and the streak rule would end the approach.
    BringUp(p_c, a_d, 0.0, 5.0, [&tweak](YAML::Node& y) {
      y["catching"]["supervisor"]["sat_ticks"] = 1000000;
      if (tweak) {
        tweak(y);
      }
    });
    if (::testing::Test::HasFatalFailure() || !model) {
      return 0.0;  // BringUp's ASSERT returned from BringUp only
    }
    RunClosedLoop(4);  // IDLE → ARMED → TRACKING → APPROACH
    EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

    Eigen::VectorXd q0 = Eigen::VectorXd::Zero(model->nq);
    Eigen::VectorXd q1 = q0;
    Eigen::VectorXd q2 = q0;
    const auto load = [&](Eigen::VectorXd& q) {
      for (int i = 0; i < kUr5eArmDof; ++i) {
        q[vidx[static_cast<std::size_t>(i)]] = commanded_[static_cast<std::size_t>(i)];
      }
    };
    // One tick at a time with our own publishing: RunClosedLoop(1) would repeat
    // sequence 1, which the lane de-duplicates, and the ball would go stale
    // (APPROACH → RETREAT holds the arm, a stop no torque bound describes).
    std::uint64_t sequence = 2;  // RunClosedLoop(4) above used 1
    const auto tick = [&](int t) {
      if (t % 15 == 0) {
        PublishPrediction(sequence++);
      }
      RunClosedLoop(1, /*publish=*/false);
    };
    load(q1);
    tick(0);
    load(q2);
    double worst = 0.0;
    clik_failures = 0;
    for (int t = 1; t <= 300; ++t) {
      q0 = q1;
      q1 = q2;
      tick(t);
      load(q2);
      EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach) << "tick " << t;
      clik_failures += ctrl_->GetLastSolve().converged ? 0 : 1;
      const Eigen::VectorXd v_prev = (q1 - q0) / kDt;
      const Eigen::VectorXd v = (q2 - q1) / kDt;
      const Eigen::VectorXd a = (v - v_prev) / kDt;
      const Eigen::VectorXd tau = pinocchio::rnea(*model, data, q1, v_prev, a);
      for (int i = 0; i < kUr5eArmDof; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        worst = std::max(worst, std::abs(tau[vidx[ui]]) / (kEta * limits.max_torque[ui]));
      }
    }
    return worst;
  }
};

TEST_F(CatchingTorqueTest, WithoutAnAccelerationConstraintTheFarTargetBreaksTheBound) {
  // Premise of the next case: with no binding acceleration constraint this run
  // demands more than η·τ_max, so a green dynamic run is the rows' doing.
  // "No binding constraint" is the kinematic form with unreachable bounds, not a
  // missing derived box: the supervisor's stop and homing ramp with that box (a
  // profile without it is parked, SupervisorValueMissing), and kinematic task
  // rows replace the per-joint box in the solve.
  int failures = 0;
  const double worst = WorstTorqueRatio(
      [](YAML::Node& y) {
        y["catching"]["joint_cmd"]["accel_constraint"] = "kinematic";
        // The validator's ceilings, far above what this run asks for.
        y["catching"]["joint_cmd"]["task_accel_max_linear"] = 500.0;
        y["catching"]["joint_cmd"]["task_accel_max_angular"] = 500.0;
      },
      failures);
  // The case needs "breaks it", not "by how much"; 1.05 keeps it clear of the
  // dynamic case's ≤ 1.001.
  EXPECT_GT(worst, 1.05) << "worst " << worst;
}

TEST_F(CatchingTorqueTest, TheDynamicFormKeepsTheArmTorqueInsideItsBound) {
  int failures = 0;
  const double worst = WorstTorqueRatio(
      [](YAML::Node& y) { y["catching"]["joint_cmd"]["accel_constraint"] = "dynamic"; }, failures);
  EXPECT_EQ(failures, 0) << "the torque rows made the QP fail";
  EXPECT_LE(worst, 1.0 + 1e-3) << "the arm torque left its bound";
  EXPECT_GT(worst, 0.8) << "the bound should be active in this run";
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach)
      << "the run aborted; last reason = " << static_cast<int>(ctrl_->GetLastReason());
}

// ── The command is continuous across the start of tracking ──────────────────

TEST_F(CatchingTrackingTest, TheFirstCommandedTickDoesNotJump) {
  // The hand-off from holding the activation pose to following the law is where
  // a seeding mistake shows up, as a step straight into a position interface.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.05, 0.0, 0.0);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, start_pose_.rotation().col(2)));

  RunClosedLoop(1);
  std::array<double, kUr5eArmDof> before{};
  for (int i = 0; i < kUr5eArmDof; ++i) {
    before[static_cast<std::size_t>(i)] =
        last_output_.devices[0].commands[static_cast<std::size_t>(i)];
  }
  RunClosedLoop(3);  // crosses into APPROACH and takes the first law ticks

  // By value: a reference into a temporary map's member dangles and reads as
  // zero limits.
  const auto configs = integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs();
  const auto limits = configs.at("ur5e").joint_limits.value();
  for (int i = 0; i < kUr5eArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    const double jump = std::abs(last_output_.devices[0].commands[ui] - before[ui]);
    // Three ticks at the joint's velocity limit bounds any honest command.
    EXPECT_LE(jump, 3.0 * limits.max_velocity[ui] * kDt + 1e-9)
        << "joint " << i << " jumped by " << jump << " rad when the law took over";
  }
}

// ── The QP's share of the tick ──────────────────────────────────────────────

TEST_F(CatchingTrackingTest, QpSolveTimeStaysInsideItsBudget) {
  // Budget (provisional): p99 <= 400 us, max <= 1500 us against a 2000 us tick.
  // Quantiles, not a mean: the tail is what misses ticks. This measures this
  // machine, so the numbers are also recorded as properties: a failure on a
  // slower host reads as "measure your host".
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.10, 0.05, 0.05);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, start_pose_.rotation().col(2)));
  RunClosedLoop(4);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  std::vector<double> solve_us;
  solve_us.reserve(400);
  for (int t = 0; t < 400; ++t) {
    RunClosedLoop(1);
    const auto& solve = ctrl_->GetLastSolve();
    if (solve.reached_solve) {
      solve_us.push_back(solve.solve_time_us);
    }
  }
  ASSERT_GT(solve_us.size(), 300U) << "too few solves to say anything about a tail";

  std::sort(solve_us.begin(), solve_us.end());
  const auto at = [&solve_us](double q) {
    const auto idx = static_cast<std::size_t>(q * static_cast<double>(solve_us.size() - 1));
    return solve_us[idx];
  };
  const double p50 = at(0.50);
  const double p99 = at(0.99);
  const double worst = solve_us.back();
  RecordProperty("solve_p50_us", static_cast<int>(p50));
  RecordProperty("solve_p99_us", static_cast<int>(p99));
  RecordProperty("solve_max_us", static_cast<int>(worst));

  EXPECT_LT(p99, 400.0) << "p99 " << p99 << " us (p50 " << p50 << ")";
  EXPECT_LT(worst, 1500.0) << "max " << worst << " us";
}

// ── The fault latch outlives an E-STOP clear ────────────────────────────────

TEST_F(CatchingTrackingTest, AQpFailureStreakLatchesAFaultThatClearEstopDoesNotRelease) {
  // Fault source: the QP failure streak, provoked by a plan whose approach axis
  // is not a unit vector (CLIK refuses it before the solve — a degenerate plan
  // from a planner would look the same).
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.05, 0.0, 0.0);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, Eigen::Vector3d::UnitZ(), 0.0, 1.0, [](YAML::Node& yaml) {
    yaml["diagnostic"]["oracle_plan"]["a_d"] = YAML::Load("[0.0, 0.0, 0.0]");
  }));
  // Each failure costs a cycle (APPROACH → ABORT_SAFE → RETREAT → ARMED →
  // TRACKING → fresh plan) and needs a new ball: after a re-arm the supervisor
  // refuses the last attempt's track, so a repeated prediction would park in
  // ARMED and the streak would never complete.
  bool planned = false;
  std::uint64_t generation = 42;
  std::uint64_t sequence = 1;
  bool was_aborting = false;
  for (int t = 0; t < 400 && !ctrl_->HasLatchedFault(); ++t) {
    if (t % 15 == 0) {
      PublishPrediction(sequence++, generation);
    }
    RunClosedLoop(1, /*publish=*/false);
    planned = planned || ctrl_->IsPlanActive();
    const bool aborting = ctrl_->GetMode() == rtc::catching::Mode::kAbortSafe;
    if (aborting && !was_aborting) {
      ++generation;  // the next attempt is at a new ball
    }
    was_aborting = aborting;
  }
  ASSERT_TRUE(planned) << "the oracle plan was never built";
  // The latch is raised in ABORT_SAFE; the escalation edge is the next tick's.
  RunClosedLoop(2, /*publish=*/false);
  EXPECT_TRUE(ctrl_->HasLatchedFault());
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kFault);

  // The two paths are separate: a global clear must not launder a controller
  // fault.
  ctrl_->TriggerEstop();
  RunClosedLoop(1);
  ctrl_->ClearEstop();
  RunClosedLoop(2);
  EXPECT_TRUE(ctrl_->HasLatchedFault()) << "ClearEstop released the controller fault";
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kFault);

  // The reset releases it, leaving the controller disarmed (a fault reset is not
  // an arming).
  ctrl_->ResetFault();
  RunClosedLoop(2);
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kIdle);
  EXPECT_FALSE(ctrl_->IsArmRequested());
}

// ── The lead compensation, measured on an injected delay ────────────────────

TEST_F(CatchingTrackingTest, LeadCompensationReducesTheErrorUnderAnActuationDelay) {
  // Without actuation lag, leading and not leading give identical commands, so
  // the delay comes from a fixture only this test reaches (#537), not from the
  // shipped `T_arm` (the sim servo's lag since #821). Run twice on the same
  // plant and ball, compensation off and on: asserting that it helps, not an
  // absolute error, measures the compensation and not this machine.
  constexpr int kDelayTicks = 25;  // 50 ms
  const double t_arm_s = kDelayTicks * kDt;

  // The ball is closest to the catch point at the catch instant, so a reference
  // that follows it late is in the wrong place — the error being measured.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.05, 0.02, 0.0);
  const Eigen::Vector3d a_d = start_pose_.rotation().col(2);

  const auto run = [&](bool lead_enabled) {
    ball_p0_ = {p_c.x() - 0.30, p_c.y(), p_c.z()};
    ball_vel_ = {0.75, 0.0, 0.0};  // 0.4 s of flight covers the 0.30 m
    BringUp(p_c, a_d, /*gamma_f=*/0.4, /*t_c_offset_s=*/0.4,
            [lead_enabled, t_arm_s](YAML::Node& yaml) {
              yaml["catching"]["joint_cmd"]["lag"]["T_arm"] = t_arm_s;
              yaml["catching"]["joint_cmd"]["lag"]["lead_enable"] = lead_enabled;
            });

    integrated_bringup::testing::ArmLagPlant<kUr5eArmDof> plant(kDelayTicks, kUr5eHome);

    // Closed loop through the delay: the controller measures what it commanded
    // `kDelayTicks` ticks ago.
    for (int t = 0; t < 260; ++t) {
      if (t % 15 == 0) {
        PublishPrediction(static_cast<std::uint64_t>(t / 15) + 1);
      }
      const ControllerOutput out = ctrl_->Compute(state_);
      std::array<double, kUr5eArmDof> cmd{};
      if (out.devices[0].num_channels >= kUr5eArmDof) {
        for (int i = 0; i < kUr5eArmDof; ++i) {
          cmd[static_cast<std::size_t>(i)] = out.devices[0].commands[static_cast<std::size_t>(i)];
        }
      } else {
        cmd = plant.Measured();
      }
      const auto& measured = plant.Step(cmd);
      for (int i = 0; i < kUr5eArmDof; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        commanded_[ui] = cmd[ui];
        state_.devices[0].positions[ui] = measured[ui];
      }
      FakeSteadyClock::Step();
    }
    // Judged on the measured configuration: the command is a pose the arm has
    // not reached.
    std::array<double, 64> measured_arm{};
    for (int i = 0; i < kUr5eArmDof; ++i) {
      measured_arm[static_cast<std::size_t>(i)] =
          state_.devices[0].positions[static_cast<std::size_t>(i)];
    }
    return (oracle_->PoseAt(arm_names_, measured_arm, kUr5eArmDof).translation() - p_c).norm();
  };

  const double without_lead = run(false);
  const double with_lead = run(true);
  RecordProperty("lead_off_error_mm", static_cast<int>(without_lead * 1e3));
  RecordProperty("lead_on_error_mm", static_cast<int>(with_lead * 1e3));

  EXPECT_LT(with_lead, without_lead)
      << "lead off " << without_lead * 1e3 << " mm, lead on " << with_lead * 1e3 << " mm";
}

// ── Readiness lost while the arm is moving ─────────────────────────────────

TEST_F(CatchingTrackingTest, DisarmingMidApproachRampsTheArmDownAndEndsInIdle) {
  // Operator lowers `catching.enable` mid-approach. The bug: the supervisor's
  // table had no row for it from APPROACH, so the mode did not move while the
  // carried command kept being sent — the commanded velocity went to zero in one
  // tick (the infinite deceleration `joint_stop.hpp` forbids) and the machine
  // never returned to IDLE.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.10, 0.08, 0.05);
  const Eigen::Vector3d a_d = start_pose_.rotation().col(2);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, a_d));
  RunClosedLoop(4);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  // Get the arm genuinely moving, then measure the speed it is moving at.
  RunClosedLoop(60);
  std::array<double, 64> before = commanded_;
  RunClosedLoop(1);
  const double moving_step = LargestArmStep(commanded_, before);
  ASSERT_GT(moving_step, 1e-5) << "the arm was not moving, so this case cannot show a freeze";

  Disarm();

  // The very next tick must route the readiness loss through the stop, not
  // drop the command where it stood.
  before = commanded_;
  RunClosedLoop(1);
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kAbortSafe)
      << "readiness lost in APPROACH did not reach the ramp";
  const double first_stop_step = LargestArmStep(commanded_, before);
  // A ramp bounded by qdd_max cannot shed a tick's motion in one tick; a freeze
  // would make this exactly zero.
  EXPECT_GT(first_stop_step, 0.2 * moving_step)
      << "the command stopped in one tick (" << first_stop_step << " vs " << moving_step
      << ") — that is a velocity step, not a deceleration";

  // And the cycle terminates: ABORT_SAFE until stopped, then RETREAT, then IDLE.
  // A disarm that does not end in IDLE is one the operator cannot see.
  RunClosedLoop(400, /*publish=*/false);
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kIdle)
      << "the machine never returned to IDLE after the disarm";
}

TEST_F(CatchingTrackingTest, TheStopStaysInsideTheBoxTheSolverWasGiven) {
  // `JointSpaceStopStep`'s bounds are the caller's box already narrowed by
  // limit_margin. Raw device limits would let the ramp leave the box CLIK was
  // kept in, and the backend's clamp is invisible to the solver. Observable only
  // where the two boxes differ: the shipped ±6.28 limits are nowhere near this
  // arm, so `shoulder_pan` is fenced 0.12 rad above home and the catch point
  // pushes it straight at the fence.
  // Margin differs from the fixture's own 0.05, so an override that never
  // reached the controller cannot satisfy the precondition below.
  constexpr double kMargin = 0.03;
  constexpr double kFence = 0.12;
  const double pan_home = kUr5eHome[0];
  ASSERT_NO_FATAL_FAILURE(BringUp(
      start_pose_.translation() + Eigen::Vector3d(0.02, 0.22, 0.0), start_pose_.rotation().col(2),
      /*gamma_f=*/0.0, /*t_c_offset_s=*/1.0,
      [kMargin](YAML::Node& y) { y["catching"]["robot"]["arm"]["limit_margin"] = kMargin; },
      [pan_home, kFence](std::map<std::string, rtc::DeviceNameConfig>& devices) {
        auto& lim = devices["ur5e"].joint_limits;
        ASSERT_TRUE(lim.has_value()) << "precondition: the fixture arm declares joint limits";
        lim->position_lower[0] = pan_home - kFence;
        lim->position_upper[0] = pan_home + kFence;
      }));
  RunClosedLoop(4);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  const auto lo = ctrl_->GetArmPositionBoxLowerForTesting();
  const auto hi = ctrl_->GetArmPositionBoxUpperForTesting();
  ASSERT_EQ(static_cast<int>(lo.size()), kUr5eArmDof) << "the margined box was never built";
  ASSERT_NEAR(hi[0], pan_home + kFence - kMargin, 1e-12) << "precondition: the box is margined";

  // Drive the pan joint at the fence, then pull readiness out from under it so
  // the QP-independent ramp — not CLIK — is what finishes the motion.
  RunClosedLoop(120);
  Disarm();
  RunClosedLoop(400, /*publish=*/false);

  for (int i = 0; i < kUr5eArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    EXPECT_GE(commanded_[ui], lo[ui] - 1e-9) << "joint " << i << " stopped below the solver's box";
    EXPECT_LE(commanded_[ui], hi[ui] + 1e-9) << "joint " << i << " stopped above the solver's box";
  }
}

TEST_F(CatchingTrackingTest, ANewBallReusingTheOldSequenceStillRetreats) {
  // A new epoch may restart its numbering at any value, and the supervisor's
  // epoch comparison lives inside the `is_new` branch: under a sequence-only
  // newness rule a new ball reusing the last number was tracked without the
  // supervisor being told the track changed (TRACK_CHANGED).
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.04, 0.03, 0.02);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, start_pose_.rotation().col(2)));
  RunClosedLoop(4);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  // A different ball, first snapshot, numbered like the previous track's last.
  const std::uint64_t reused = static_cast<std::uint64_t>(3 / 15) + 1;
  PublishPrediction(reused, /*generation=*/43);
  state_.iteration += 1;
  state_.t_relative_s = static_cast<double>(state_.iteration) * kDt;
  (void)ctrl_->Compute(state_);

  EXPECT_EQ(ctrl_->GetLastReason(), rtc::catching::Reason::kTrackChanged)
      << "a new track reusing the last sequence was read as a repeat";
  EXPECT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kRetreat)
      << "APPROACH did not drop the plan built for the previous ball";
}

TEST_F(CatchingTrackingTest, TheTrajectorySubscriptionStaysOnTheNodesDefaultGroup) {
  // `CatchingTrajInput` has no synchronisation and `ingress_diag_box_` is a
  // single-writer SeqLock; on_activate is a second writer to both. That is safe
  // only because the subscription callback and the lifecycle call share a thread
  // (the CM attaches every controller node's default group to one
  // SingleThreadedExecutor, which also runs switch_controller). An explicit or
  // reentrant group would make a data race whose only symptom is a torn
  // snapshot; this locks the half in this package (no SubscriptionOptions).
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.04, 0.03, 0.02);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, start_pose_.rotation().col(2)));

  bool found = false;
  node_->get_node_base_interface()->get_default_callback_group()->find_subscription_ptrs_if(
      [&](const rclcpp::SubscriptionBase::SharedPtr& sub) {
        if (std::string(sub->get_topic_name()).find(topic_) != std::string::npos) {
          found = true;
        }
        return false;
      });
  EXPECT_TRUE(found) << "the vision subscription is no longer on the node's default callback "
                        "group — on_activate's Reset()/Store() are then a real second writer";
}

TEST_F(CatchingTrackingTest, AnAbortCompletesAndReArmsWithNoVisionLeft) {
  // After a real abort vision stops and the snapshot goes stale within
  // `io.t_stale`. A supervisor that asked vision then would decide ABORT_SAFE,
  // which holds and never drops the plan or re-arms. `n_qp` is raised so the
  // failure aborts without latching a fault: the ordinary abort path.
  // under test is the ordinary abort path, not the escalation.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.05, 0.0, 0.0);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, Eigen::Vector3d::UnitZ(), 0.0, 1.0, [](YAML::Node& yaml) {
    yaml["diagnostic"]["oracle_plan"]["a_d"] = YAML::Load("[0.0, 0.0, 0.0]");
    yaml["catching"]["supervisor"]["n_qp"] = 1000;
  }));
  // Watch for the abort rather than one tick (at rest ABORT_SAFE can come and go
  // within ticks), from the first tick: the degenerate plan fails on the first
  // law tick. Without it the assertions below would pass on a controller that
  // never aborted.
  bool saw_plan = false;
  bool saw_abort = false;
  for (int t = 0; t < 12 && !saw_abort; ++t) {
    RunClosedLoop(1);
    saw_plan = saw_plan || ctrl_->IsPlanActive();
    saw_abort = ctrl_->GetMode() == rtc::catching::Mode::kAbortSafe;
  }
  ASSERT_TRUE(saw_plan);
  ASSERT_TRUE(saw_abort) << "precondition: the degenerate plan never aborted";

  // No more predictions: the lane goes stale (t_stale is 0.2 s here).
  RunClosedLoop(150, /*publish=*/false);
  EXPECT_NE(ctrl_->GetMode(), rtc::catching::Mode::kAbortSafe)
      << "the abort never completed with a stale vision lane";
  EXPECT_FALSE(ctrl_->IsPlanActive()) << "the aborted plan was never dropped";
}

// ── PROC-7: the per-tick record is rebuilt, not carried forward ─────────────

TEST_F(CatchingTrackingTest, ATickThatDoesNotRunTheLawClearsTheBlocksItDidNotCompute) {
  // Only a tick that reaches the reference generator and the QP fills those
  // blocks, so only a real model tells "cleared on the next tick" from "never
  // written" (PROC-7): a carried-forward record would make an E-STOP look like a
  // tick that solved normally, for a command nobody sent.
  const Eigen::Vector3d p_c = start_pose_.translation() + Eigen::Vector3d(0.04, 0.03, 0.02);
  const Eigen::Vector3d a_d = start_pose_.rotation().col(2);
  ASSERT_NO_FATAL_FAILURE(BringUp(p_c, a_d));
  RunClosedLoop(20);
  ASSERT_EQ(ctrl_->GetMode(), rtc::catching::Mode::kApproach);

  const auto tracking = ctrl_->GetLastTickRecord();
  ASSERT_TRUE(tracking.ref_valid) << "precondition: the law ran on this tick";
  ASSERT_TRUE(tracking.clik_ran);
  ASSERT_GT(tracking.clik_solve_us, 0.0);
  ASSERT_GT(Eigen::Vector3d(tracking.ref_x[0], tracking.ref_x[1], tracking.ref_x[2]).norm(), 0.0);
  ASSERT_TRUE(tracking.plan_valid);
  ASSERT_NEAR(tracking.plan_p_c[0], p_c.x(), 1e-9);
  ASSERT_GT(tracking.track_err_rad, 0.0);
  const std::uint64_t tracking_tick = tracking.tick;

  // A stop: the law does not run and CM substitutes its own hold, so this row is
  // the only record of the tick.
  ctrl_->TriggerEstop();
  RunClosedLoop(1, /*publish=*/false);

  const auto stopped = ctrl_->GetLastTickRecord();
  EXPECT_GT(stopped.tick, tracking_tick) << "the record is still the tracking tick's";
  EXPECT_TRUE(stopped.estop_active);
  EXPECT_FALSE(stopped.ref_valid);
  EXPECT_DOUBLE_EQ(stopped.ref_x[0], 0.0);
  EXPECT_DOUBLE_EQ(stopped.ref_gamma, 0.0);
  EXPECT_DOUBLE_EQ(stopped.ref_u_des[2], 0.0);
  EXPECT_FALSE(stopped.clik_ran);
  EXPECT_EQ(stopped.clik_status, -1) << "0 is ProxQP's SOLVED — a stopped tick must not claim it";
  EXPECT_DOUBLE_EQ(stopped.clik_solve_us, 0.0);
  EXPECT_DOUBLE_EQ(stopped.track_err_rad, 0.0);
  // The plan is gone by a different mechanism — the stop's reset invalidates it
  // (not merely "not computed this tick").
  EXPECT_FALSE(stopped.plan_valid) << "the stop did not invalidate the plan";
  EXPECT_DOUBLE_EQ(stopped.plan_p_c[0], 0.0);
}

// ── The catch frame's provisional flag ──────────────────────────────────────
//
// `urdf.extra_frames.<name>.provisional` in the robot config (not `catching:`),
// cleared by the user after checking a render; until then a real arm must not be
// driven to that frame. Every case above is the control (flag cleared, devices
// declare no backend so judged on the real-arm axis, and it arms). The cases
// below change only the flag; the shared builder's model does not depend on it.

class CatchFrameFlagTest : public CatchingTrackingTest {
 protected:
  /// Configure — no activation — with `model_cfg` as the robot's model config.
  /// `sim_backends` binds every device group to the simulator backend, which is
  /// what moves the configure off the real-arm axis.
  void Configure(const rtc_urdf_bridge::ModelConfig& model_cfg, bool sim_backends) {
    ctrl_ = std::make_unique<DemoCatchingController>("");
    ctrl_->SetClockForTesting(&FakeSteadyClock::Now);
    ctrl_->SetSystemModelConfig(model_cfg);
    ctrl_->SetSharedModelBuilder(builder_);
    auto devices = integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs();
    if (sim_backends) {
      for (auto& [name, device] : devices) {
        rtc::DeviceBackendBinding backend;
        backend.type = integrated_bringup::kCatchingSimBackendType;
        backend.state_topic = "/" + name + "/joint_states";
        backend.command_topic = "/" + name + "/joint_command";
        device.backend = backend;
      }
    }
    ctrl_->SetDeviceNameConfigs(std::move(devices));
    const rclcpp_lifecycle::State prev;
    const YAML::Node yaml = YAML::Load(
        TrackingYaml(topic_, start_pose_.translation(), start_pose_.rotation().col(2), 0.0, 5.0));
    ASSERT_EQ(ctrl_->on_configure(prev, node_, yaml),
              DemoCatchingController::CallbackReturn::SUCCESS);
  }

  /// The model config of every case above, with the catch frame's flag set.
  static rtc_urdf_bridge::ModelConfig ConfigWithFlag(bool provisional) {
    rtc_urdf_bridge::ModelConfig cfg = MakeConfigWithCatchFrame();
    cfg.extra_frames.back().provisional = provisional;
    return cfg;
  }

  /// How many of the first `count` entries carry the catch frame's key with
  /// `reason`.
  template <std::size_t N>
  static int CountFlagEntries(const std::array<rtc::catching::CatchingValidationEntry, N>& entries,
                              std::size_t count, rtc::catching::CatchingValidationReason reason) {
    int n = 0;
    for (std::size_t i = 0; i < count; ++i) {
      if (std::string_view(entries[i].key) == rtc::catching::kCatchFrameProvisionalKey &&
          entries[i].reason == reason) {
        ++n;
      }
    }
    return n;
  }

  int FlagFailures() const {
    const auto& report = ctrl_->GetValidationReport();
    return CountFlagEntries(report.failures, report.failure_count,
                            rtc::catching::CatchingValidationReason::kProvisionalOnRealArm);
  }

  int FlagWarnings() const {
    const auto& report = ctrl_->GetValidationReport();
    return CountFlagEntries(report.warnings, report.warning_count,
                            rtc::catching::CatchingValidationReason::kProvisionalWarning);
  }
};

TEST_F(CatchFrameFlagTest, AProvisionalCatchFrameParksARealArmConfiguration) {
  const rclcpp_lifecycle::State prev;

  // The control, stated here so the two halves are read together.
  ASSERT_NO_FATAL_FAILURE(Configure(ConfigWithFlag(false), /*sim_backends=*/false));
  ASSERT_TRUE(ctrl_->IsRealArmConfig()) << "precondition: judged on the strict axis";
  ASSERT_FALSE(ctrl_->IsSimOnlyDisabled()) << "precondition: the cleared profile arms";
  const std::size_t cleared_failures = ctrl_->GetValidationReport().failure_count;
  EXPECT_EQ(FlagFailures(), 0);
  ASSERT_EQ(ctrl_->on_cleanup(prev), DemoCatchingController::CallbackReturn::SUCCESS);

  ASSERT_NO_FATAL_FAILURE(Configure(ConfigWithFlag(true), /*sim_backends=*/false));
  ASSERT_TRUE(ctrl_->IsRealArmConfig());
  EXPECT_EQ(FlagFailures(), 1);
  EXPECT_EQ(ctrl_->GetValidationReport().failure_count, cleared_failures + 1)
      << "something other than the flag changed between the two configures";
  // on_configure parks only on consumed keys; a key outside that set would end
  // as a warning, so assert the park and not just the report.
  EXPECT_TRUE(ctrl_->IsSimOnlyDisabled()) << "an unconfirmed catch frame did not park a real arm";
  EXPECT_EQ(ctrl_->GetParkReason(), integrated_bringup::CatchingParkReason::kConsumedValues);
  EXPECT_EQ(ctrl_->on_activate(prev), DemoCatchingController::CallbackReturn::FAILURE);
  EXPECT_EQ(ctrl_->ActivationGeneration(), 0U) << "the base activation ran anyway";
}

TEST_F(CatchFrameFlagTest, AProvisionalCatchFrameOnlyWarnsInSim) {
  ASSERT_NO_FATAL_FAILURE(Configure(ConfigWithFlag(true), /*sim_backends=*/true));
  ASSERT_FALSE(ctrl_->IsRealArmConfig()) << "precondition: judged on the sim axis";
  EXPECT_EQ(FlagWarnings(), 1);
  EXPECT_EQ(FlagFailures(), 0);
  EXPECT_FALSE(ctrl_->IsSimOnlyDisabled());
  const rclcpp_lifecycle::State prev;
  EXPECT_EQ(ctrl_->on_activate(prev), DemoCatchingController::CallbackReturn::SUCCESS);
}

TEST_F(CatchFrameFlagTest, ACatchFrameWithNoFlagToReadCountsAsProvisional) {
  // The config no longer lists the frame under extra_frames (as for a catch
  // frame named after a URDF link). No flag is not a confirmation: otherwise
  // renaming to a URDF frame would walk a real arm past the gate.
  rtc_urdf_bridge::ModelConfig cfg = MakeConfigWithCatchFrame();
  cfg.extra_frames.clear();
  ASSERT_NO_FATAL_FAILURE(Configure(cfg, /*sim_backends=*/false));
  ASSERT_TRUE(ctrl_->IsRealArmConfig());
  EXPECT_EQ(FlagFailures(), 1);
  EXPECT_TRUE(ctrl_->IsSimOnlyDisabled());
  EXPECT_EQ(ctrl_->GetParkReason(), integrated_bringup::CatchingParkReason::kConsumedValues);
}

TEST_F(CatchFrameFlagTest, WithoutAModelTheFlagIsNotJudged) {
  // No URDF path means no model: the arm is held and nothing reads the catch
  // frame, so gating on it would park the hand step rig of an arm-less robot.
  rtc_urdf_bridge::ModelConfig cfg = ConfigWithFlag(true);
  cfg.urdf_path.clear();
  ctrl_ = std::make_unique<DemoCatchingController>("");
  ctrl_->SetSystemModelConfig(cfg);
  ctrl_->SetDeviceNameConfigs(integrated_bringup::testfx::MakeUr5eP1bDeviceConfigs());
  const rclcpp_lifecycle::State prev;
  const YAML::Node yaml = YAML::Load(
      TrackingYaml(topic_, start_pose_.translation(), start_pose_.rotation().col(2), 0.0, 5.0));
  ASSERT_EQ(ctrl_->on_configure(prev, node_, yaml),
            DemoCatchingController::CallbackReturn::SUCCESS);
  ASSERT_TRUE(ctrl_->IsRealArmConfig());
  EXPECT_EQ(FlagFailures(), 0);
  EXPECT_EQ(FlagWarnings(), 0);
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
