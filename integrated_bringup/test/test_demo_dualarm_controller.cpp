// DemoDualArmController — several task frames of one device group, on the
// synthetic dual_arm_trunk_hand fixture: standstill, trunk coupling, both hands
// against the weighted least-squares stationary point, goal frame conversion,
// feed-forward axes, fault latch, E-STOP, unreadable devices, measured
// transforms. Oracles are full-model FK by joint name (dualarm_test_rig.hpp)
// and a Gauss–Newton solve written here; neither shares a cache, reorder map or
// frame index with the controller.
//
// Each "refused / frozen / kept" case carries its passing case beside it, and
// cases that coincide under an ideal servo offset the measurement.

#include "dualarm_test_rig.hpp"
#include "integrated_bringup/support/owned_topics.hpp"
#include "max_abs.hpp"
#include "rtc_tsid/kinematics/se3_error.hpp"
#include "rtc_urdf_bridge/collision/capsule_model.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace dualarm_rig;  // NOLINT(google-build-using-namespace)
using integrated_bringup::DualArmDiagLogPod;
using integrated_bringup::DualArmTestAccess;
using integrated_bringup::TaskGoal;
using integrated_bringup::TaskGoalIngress;
using integrated_bringup::TaskGoalReject;
using Hold = DualArmDiagLogPod::Hold;
using GoalDrop = DualArmDiagLogPod::GoalDrop;

constexpr std::size_t kRight = 0;  // task order of the default rig
constexpr std::size_t kLeft = 1;

/// A double in scientific notation (std::to_string prints six decimals, which
/// turns every value this file records into "0.000000").
std::string Sci(double value) {
  std::ostringstream os;
  os.precision(6);
  os << std::scientific << value;
  return os.str();
}

using integrated_bringup::testfx::MaxAbsDiff;

/// `pose` moved by `delta` along the BASE frame's axes.
pinocchio::SE3 Shifted(const pinocchio::SE3& pose, const Eigen::Vector3d& delta) {
  return {pose.rotation(), pose.translation() + delta};
}

constexpr TaskGoalReject kAccepted = TaskGoalReject::kNone;

/// Task goals at the rig's pose, moved in the task's base frame.
pinocchio::SE3 RightGoal(const Eigen::Vector3d& delta) {
  return Shifted(FramePose(kBodyQ, kHandQ, kRoot, kRightFrame), delta);
}

pinocchio::SE3 LeftGoal(const Eigen::Vector3d& delta) {
  return Shifted(FramePose(kBodyQ, kHandQ, kLeftBase, kLeftFrame), delta);
}

TaskGoalReject Deliver(Harness& h, std::size_t k, const pinocchio::SE3& goal,
                       const std::string& frame_id = "") {
  return h.ctrl->DeliverTaskGoal(k, TaskGoalMsg(goal, frame_id));
}

auto Drops(const Harness& h, std::size_t k, GoalDrop why) {
  return h.ctrl->LastTick().tasks[k].drop_counts[static_cast<std::size_t>(why)];
}

/// What the next tick reads as the body's positions.
std::vector<double> Measured(const Harness& h) {
  std::vector<double> q = h.body_q;
  for (std::size_t i = 0; i < q.size(); ++i) {
    q[i] += h.body_offset[i];
  }
  return q;
}

/// Every tick's output has to be one the controller manager would accept.
void ExpectOutputAccepted(const Harness& h) {
  const auto verdict = rtc::ValidateControllerOutput(h.out, h.state);
  EXPECT_TRUE(verdict.Ok()) << rtc::OutputRejectReasonToString(verdict.reason) << " on tick "
                            << h.iteration;
}

/// Runs until every task's reference has stopped moving, then `settle` more.
void RunUntilReferencesRest(Harness& h, int settle, int limit = 20000) {
  for (int i = 0; i < limit; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    bool moving = false;
    for (std::size_t k = 0; k < pod.num_tasks; ++k) {
      moving = moving || pod.tasks[k].traj_active;
    }
    if (!moving) {
      break;
    }
  }
  h.Run(settle);
}

TEST(DualArmFixture, CanTellTheCasesApart) {
  const pinocchio::Model& model = *Builder()->GetFullModel();
  EXPECT_EQ(model.nv, kBodyDof + kHandDof);
  for (const char* frame : {"world", kRoot, kLeftBase, kLeftFrame, kRightFrame, kHandMount}) {
    EXPECT_TRUE(model.existFrame(frame)) << frame;
  }
  // world → pelvis is a rotation AND an offset, so the two frames' goals differ.
  const pinocchio::SE3 world_from_pelvis = FramePose(kBodyQ, kHandQ, "world", kRoot);
  EXPECT_GT(world_from_pelvis.translation().norm(), 0.1);
  EXPECT_GT(Eigen::AngleAxisd(world_from_pelvis.rotation()).angle(), 0.2);
  // Each task frame is rotated against its base: frame-axes and base-axes twists differ.
  EXPECT_GT(Eigen::AngleAxisd(FramePose(kBodyQ, kHandQ, kRoot, kRightFrame).rotation()).angle(),
            0.5);
  EXPECT_GT(Eigen::AngleAxisd(FramePose(kBodyQ, kHandQ, kLeftBase, kLeftFrame).rotation()).angle(),
            0.5);
  // A trunk joint moves the left tool in the pelvis, not in the torso.
  std::vector<double> trunk_moved = kBodyQ;
  trunk_moved[0] += 0.2;
  EXPECT_GT(PositionGap(FramePose(kBodyQ, kHandQ, kRoot, kLeftFrame),
                        FramePose(trunk_moved, kHandQ, kRoot, kLeftFrame)),
            1e-2);
  EXPECT_LT(PositionGap(FramePose(kBodyQ, kHandQ, kLeftBase, kLeftFrame),
                        FramePose(trunk_moved, kHandQ, kLeftBase, kLeftFrame)),
            1e-12);
  // The start pose is off every limit band, so no box is active at rest.
  std::vector<double> lower;
  std::vector<double> upper;
  std::vector<double> torque;
  BodyLimits(lower, upper, torque);
  for (std::size_t i = 0; i < kBodyQ.size(); ++i) {
    EXPECT_GT(kBodyQ[i], lower[i] + 0.2) << i;
    EXPECT_LT(kBodyQ[i], upper[i] - 0.2) << i;
  }
}

TEST(TaskGoalIngressTest, ValidatesAndStamps) {
  const std::vector<std::string> frames = {"world", "pelvis"};
  TaskGoalIngress ingress;
  rtc_msgs::msg::RobotTarget msg;
  msg.goal_type = "task";
  msg.task_target = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  const auto deliver = [&](std::uint32_t generation) {
    return integrated_bringup::DeliverTaskGoal(msg, frames, generation, ingress);
  };

  // An empty frame id is the task's own base frame: slot −1.
  EXPECT_EQ(deliver(7), kAccepted);
  TaskGoal goal = ingress.box.Load();
  EXPECT_EQ(goal.frame_slot, -1);
  EXPECT_EQ(goal.sequence, 1U);
  EXPECT_EQ(goal.generation, 7U);
  EXPECT_DOUBLE_EQ(goal.pose[5], 0.6);

  // A listed frame comes out as its index, and the sequence moves.
  msg.header.frame_id = "pelvis";
  EXPECT_EQ(deliver(8), kAccepted);
  goal = ingress.box.Load();
  EXPECT_EQ(goal.frame_slot, 1);
  EXPECT_EQ(goal.sequence, 2U);
  EXPECT_EQ(ingress.accepted.load(), 2U);

  // Refusals leave the box alone and are counted by reason.
  msg.header.frame_id = "torso_link";
  EXPECT_EQ(deliver(8), TaskGoalReject::kUnknownFrame);
  msg.header.frame_id = "world";
  msg.task_target[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(deliver(8), TaskGoalReject::kNonFinite);
  msg.task_target[2] = 0.3;
  msg.goal_type = "joint";
  EXPECT_EQ(deliver(8), TaskGoalReject::kGoalType);
  EXPECT_EQ(ingress.box.Load().sequence, 2U);
  EXPECT_EQ(ingress.RejectCount(TaskGoalReject::kUnknownFrame), 1U);
  EXPECT_EQ(ingress.RejectCount(TaskGoalReject::kNonFinite), 1U);
  EXPECT_EQ(ingress.RejectCount(TaskGoalReject::kGoalType), 1U);
  EXPECT_EQ(ingress.TotalRejects(), 3U);
}

TEST(DualArmConfigTest, ParsesTheRigAndRefusesWhatItCannotRun) {
  EXPECT_NO_THROW((void)integrated_bringup::ParseDualArmConfig(YAML::Load(Yaml())));

  const auto refused = [](const Knobs& knobs) {
    try {
      (void)integrated_bringup::ParseDualArmConfig(YAML::Load(Yaml(knobs)));
    } catch (const std::runtime_error& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  Knobs knobs;
  knobs.kind = "position_axis";
  EXPECT_NE(refused(knobs).find("kind"), std::string::npos);
  knobs = {};
  knobs.accel_constraint = "kinematic";
  EXPECT_NE(refused(knobs).find("accel_constraint"), std::string::npos);
  knobs = {};
  knobs.eta_tau = 1.21;
  EXPECT_NE(refused(knobs).find("eta_tau"), std::string::npos);
  knobs = {};
  knobs.eta_tau = 1.2;  // the top of the range is inside it
  EXPECT_TRUE(refused(knobs).empty()) << refused(knobs);
  knobs = {};
  knobs.left_base = kLeftFrame;  // a task relative to itself
  EXPECT_NE(refused(knobs).find("same frame"), std::string::npos);
  knobs = {};
  knobs.right_base = "";  // no "empty means world"
  EXPECT_NE(refused(knobs).find("base_frame"), std::string::npos) << refused(knobs);
  knobs = {};
  knobs.extra_posture_joint = kLeftJoints[0];  // one joint in two groups
  EXPECT_NE(refused(knobs).find("already in a posture group"), std::string::npos);
  knobs = {};
  knobs.linear_speed = 0.0;
  EXPECT_NE(refused(knobs).find("linear_speed"), std::string::npos);

  // A missing key is named, not defaulted.
  YAML::Node node = YAML::Load(Yaml());
  node["fault"].remove("track_err_max");
  try {
    (void)integrated_bringup::ParseDualArmConfig(node);
    ADD_FAILURE() << "a missing key was accepted";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("fault.track_err_max"), std::string::npos) << e.what();
  }
}

TEST(DualArmConfigTest, TheRuntimeRefusesWhatTheModelOrDevicesCannotGive) {
  EXPECT_TRUE(BringUp()->ConfigError().empty()) << BringUp()->ConfigError();

  const auto error = [](const Knobs& knobs) { return BringUp(knobs)->ConfigError(); };
  Knobs knobs;
  knobs.right_frame = "no_such_frame";
  EXPECT_NE(error(knobs).find("not a frame"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.left_base = "no_such_base";
  EXPECT_NE(error(knobs).find("not a frame"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.target_frames = {"world", "no_such_target"};
  EXPECT_NE(error(knobs).find("target_frames"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.extra_posture_joint = kHandJoints[0];  // a hand joint is not a body joint
  EXPECT_NE(error(knobs).find("not a joint of device group"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.limit_margin = 1.3;  // wider than half the trunk range
  EXPECT_NE(error(knobs).find("leaves no range"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.gain_linear = 1.0 / kDt + 1.0;  // K·h > 1
  EXPECT_NE(error(knobs).find("exceeds 1/dt"), std::string::npos) << error(knobs);
  knobs = {};
  knobs.gain_linear = 1.0 / kDt;  // K·h == 1 is inside
  EXPECT_TRUE(error(knobs).empty()) << error(knobs);

  // A device group with no torque limits cannot carry the torque rows.
  auto devices = Devices();
  devices["body"].joint_limits->max_torque.clear();
  EXPECT_NE(BringUp({}, &devices)->ConfigError().find("max_torque"), std::string::npos);

  // The config loaded a second time AFTER the device configs keeps a runtime.
  auto ctrl = BringUp();
  ctrl->LoadConfig(YAML::Load(Yaml()));
  EXPECT_TRUE(ctrl->ConfigError().empty()) << ctrl->ConfigError();
}

TEST(DualArmStandstill, NoGoalNoMotion) {
  Harness h;
  (void)h.Tick();
  ASSERT_TRUE(h.ctrl->LastTick().reseeded);
  const std::vector<double> q0 = h.Command();
  EXPECT_LT(MaxAbsDiff(q0, kBodyQ), 1e-15) << "the seed is the measurement";

  double worst = 0.0;
  int failures = 0;
  for (int i = 0; i < 1000; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    ASSERT_TRUE(pod.clik_ran) << "tick " << i;
    failures += pod.converged ? 0 : 1;
    // Premise of "at rest": no joint that cannot be held.
    EXPECT_EQ(pod.brake_static_infeasible, 0U);
    worst = std::max(worst, MaxAbsDiff(h.Command(), q0));
    ExpectOutputAccepted(h);
  }
  EXPECT_EQ(failures, 0);
  EXPECT_LE(worst, 1e-9) << "max |q_c(t) - q_c(0)| over 1000 ticks [rad]";
  RecordProperty("standstill_max_dq_rad", Sci(worst));
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
}

TEST(DualArmStandstill, ReactivationSeedsFromTheMeasurementAgain) {
  Harness h;
  h.Run(50);
  // The robot is somewhere else when the controller is activated again.
  for (std::size_t i = 0; i < h.body_q.size(); ++i) {
    h.body_q[i] += 0.02 * (i % 2 == 0 ? 1.0 : -1.0);
  }
  const std::vector<double> moved = h.body_q;
  ASSERT_EQ(h.ctrl->on_activate(rclcpp_lifecycle::State()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().reseeded);
  EXPECT_LT(MaxAbsDiff(h.Command(), moved), 1e-9);
  // The solve accepts the new command state: a stale anchor would fail its
  // command check until the latch.
  for (int i = 0; i < 20; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().converged) << "tick " << i;
    EXPECT_FALSE(h.ctrl->LastTick().command_mismatch);
  }
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_LT(MaxAbsDiff(h.Command(), moved), 1e-9);
}

/// Moves the left hand 5 cm; returns the largest change of a trunk command.
double TrunkTravelForALeftHandGoal(const Knobs& knobs, bool expect_premises) {
  Harness h(knobs);
  (void)h.Tick();
  const std::vector<double> q0 = h.Command();
  const std::string base = knobs.left_base;
  const pinocchio::SE3 start = FramePose(kBodyQ, kHandQ, base, kLeftFrame);
  EXPECT_EQ(h.ctrl->DeliverTaskGoal(kLeft, TaskGoalMsg(Shifted(start, {0.03, 0.03, 0.03}))),
            TaskGoalReject::kNone);
  double trunk = 0.0;
  for (int i = 0; i < 1500; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    EXPECT_TRUE(pod.converged) << "tick " << i;
    if (expect_premises) {
      // Premise: only the task rows and the posture term decided this tick.
      EXPECT_EQ(pod.accel_rows_binding, 0) << "tick " << i;
      EXPECT_EQ(pod.fb_saturated, 0U) << "tick " << i;
      EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U);
    }
    const std::vector<double> q = h.Command();
    for (std::size_t j = 0; j < 3; ++j) {
      trunk = std::max(trunk, std::abs(q[j] - q0[j]));
    }
  }
  // The hand did move: an arm that stayed put would also spare the trunk.
  EXPECT_GT(PositionGap(FramePose(h.Command(), kHandQ, base, kLeftFrame), start), 0.04);
  return trunk;
}

TEST(DualArmCoupling, ATorsoRelativeLeftHandDoesNotMoveTheTrunk) {
  const double relative = TrunkTravelForALeftHandGoal({}, /*expect_premises=*/true);
  EXPECT_LE(relative, 1e-9) << "trunk command change with the left hand relative to the torso";
  RecordProperty("trunk_travel_torso_relative_rad", Sci(relative));

  // Control: pelvis-based, the trunk joints are in the task's columns.
  Knobs pelvis_based;
  pelvis_based.left_base = kRoot;
  const double world_like = TrunkTravelForALeftHandGoal(pelvis_based, /*expect_premises=*/false);
  EXPECT_GE(world_like, 1e-3) << "trunk command change with the left hand relative to the pelvis";
  RecordProperty("trunk_travel_pelvis_relative_rad", Sci(world_like));
}

struct TaskSpec {
  std::string base;
  std::string frame;
  pinocchio::SE3 goal;  // in `base`
  double weight;
};

/// Gauss–Newton from `body_q` (hand at kHandQ) to where the QP returns v = 0:
///   Σ_k w_k·J_kᵀ·(K ⊙ e_k) + W_n·K_q·(q_des − q) = 0,
/// J_k the task Jacobian in its base frame's axes.
std::vector<double> StationaryPoint(std::vector<double> body_q, const std::vector<double>& q_des,
                                    const std::vector<TaskSpec>& tasks, const Knobs& knobs) {
  const pinocchio::Model& model = *Builder()->GetFullModel();
  pinocchio::Data data(model);
  const auto body = BodyJoints();
  std::vector<Eigen::Index> col(body.size());
  for (std::size_t i = 0; i < body.size(); ++i) {
    col[i] = model.joints[model.getJointId(body[i])].idx_v();
  }
  Eigen::VectorXd w_posture(kBodyDof);
  for (int i = 0; i < kBodyDof; ++i) {
    w_posture[i] = (i < 3) ? knobs.posture_weight_trunk : knobs.posture_weight_arm;
  }
  Eigen::Matrix<double, 6, 1> gain;
  gain << knobs.gain_linear, knobs.gain_linear, knobs.gain_linear, knobs.gain_angular,
      knobs.gain_angular, knobs.gain_angular;

  for (int iter = 0; iter < 200; ++iter) {
    const Eigen::VectorXd q = FullQ(body_q, kHandQ);
    pinocchio::computeJointJacobians(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    Eigen::MatrixXd hess = Eigen::MatrixXd::Zero(kBodyDof, kBodyDof);
    Eigen::VectorXd grad = Eigen::VectorXd::Zero(kBodyDof);
    for (const auto& task : tasks) {
      const auto fid = model.getFrameId(task.frame);
      const auto bid = model.getFrameId(task.base);
      Eigen::MatrixXd j_t = Eigen::MatrixXd::Zero(6, model.nv);
      Eigen::MatrixXd j_b = Eigen::MatrixXd::Zero(6, model.nv);
      pinocchio::getFrameJacobian(model, data, fid, pinocchio::LOCAL_WORLD_ALIGNED, j_t);
      pinocchio::getFrameJacobian(model, data, bid, pinocchio::LOCAL_WORLD_ALIGNED, j_b);
      const Eigen::Matrix3d r_b = data.oMf[bid].rotation();
      const Eigen::Vector3d arm = data.oMf[fid].translation() - data.oMf[bid].translation();
      Eigen::MatrixXd j_rel(6, kBodyDof);
      for (int i = 0; i < kBodyDof; ++i) {
        const Eigen::Vector3d ang = j_t.block<3, 1>(3, col[static_cast<std::size_t>(i)]) -
                                    j_b.block<3, 1>(3, col[static_cast<std::size_t>(i)]);
        const Eigen::Vector3d lin = j_t.block<3, 1>(0, col[static_cast<std::size_t>(i)]) -
                                    j_b.block<3, 1>(0, col[static_cast<std::size_t>(i)]) +
                                    arm.cross(j_b.block<3, 1>(3, col[static_cast<std::size_t>(i)]));
        j_rel.block<3, 1>(0, i) = r_b.transpose() * lin;
        j_rel.block<3, 1>(3, i) = r_b.transpose() * ang;
      }
      const Eigen::Matrix<double, 6, 1> error =
          rtc::tsid::ComputeTaskPoseError(data.oMf[bid].actInv(data.oMf[fid]), task.goal);
      grad += task.weight * j_rel.transpose() * gain.cwiseProduct(error);
      hess += task.weight * j_rel.transpose() * gain.asDiagonal() * j_rel;
    }
    for (int i = 0; i < kBodyDof; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      grad[i] += w_posture[i] * knobs.posture_gain * (q_des[ui] - body_q[ui]);
      hess(i, i) += w_posture[i] * knobs.posture_gain + 1e-12;
    }
    const Eigen::VectorXd step = hess.ldlt().solve(grad);
    for (int i = 0; i < kBodyDof; ++i) {
      body_q[static_cast<std::size_t>(i)] += step[i];
    }
    if (step.cwiseAbs().maxCoeff() < 1e-13) {
      break;
    }
  }
  return body_q;
}

TEST(DualArmTwoHands, BothGoalsOnOneTickReachTheWeightedLeastSquaresPoint) {
  const Knobs knobs;
  Harness h(knobs);
  (void)h.Tick();
  const pinocchio::SE3 right_goal = RightGoal({0.04, -0.03, 0.05});
  const pinocchio::SE3 left_goal = LeftGoal({-0.03, 0.04, 0.03});
  ASSERT_EQ(Deliver(h, kRight, right_goal), kAccepted);
  ASSERT_EQ(Deliver(h, kLeft, left_goal), kAccepted);

  int failures = 0;
  bool both_moved_together = false;
  for (int i = 0; i < 30000; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    failures += pod.converged ? 0 : 1;
    both_moved_together =
        both_moved_together || (pod.tasks[kRight].traj_active && pod.tasks[kLeft].traj_active);
  }
  EXPECT_EQ(failures, 0);
  EXPECT_TRUE(both_moved_together) << "the two references were never in motion on one tick";
  EXPECT_EQ(h.ctrl->LastTick().tasks[kRight].goal_sequence, 1U);
  EXPECT_EQ(h.ctrl->LastTick().tasks[kLeft].goal_sequence, 1U);

  const std::vector<double> q_c = h.Command();
  const std::vector<TaskSpec> tasks = {{kRoot, kRightFrame, right_goal, knobs.weight_right},
                                       {kLeftBase, kLeftFrame, left_goal, knobs.weight_left}};
  const std::vector<double> q_star = StationaryPoint(q_c, kBodyQ, tasks, knobs);
  EXPECT_LE(MaxAbsDiff(q_c, q_star), 1e-6)
      << "command against the weighted least-squares stationary point [rad]";
  RecordProperty("wls_stationary_gap_rad", Sci(MaxAbsDiff(q_c, q_star)));
  RecordProperty("wls_right_err_m",
                 Sci(PositionGap(FramePose(q_c, kHandQ, kRoot, kRightFrame), right_goal)));
  RecordProperty("wls_left_err_m",
                 Sci(PositionGap(FramePose(q_c, kHandQ, kLeftBase, kLeftFrame), left_goal)));
  // Not vacuous: the stationary point is not where the arm started.
  EXPECT_GT(MaxAbsDiff(q_star, kBodyQ), 1e-2);
}

TEST(DualArmTwoHands, WithNoPostureGainBothGoalsAreReached) {
  Knobs knobs;
  knobs.posture_gain = 0.0;  // the posture term then only damps
  Harness h(knobs);
  (void)h.Tick();
  const pinocchio::SE3 right_goal = RightGoal({0.04, -0.03, 0.05});
  const pinocchio::SE3 left_goal = LeftGoal({-0.03, 0.04, 0.03});
  ASSERT_EQ(Deliver(h, kRight, right_goal), kAccepted);
  ASSERT_EQ(Deliver(h, kLeft, left_goal), kAccepted);
  int failures = 0;
  for (int i = 0; i < 4000; ++i) {
    (void)h.Tick();
    failures += h.ctrl->LastTick().converged ? 0 : 1;
  }
  EXPECT_EQ(failures, 0);
  const std::vector<double> q_c = h.Command();
  const pinocchio::SE3 right = FramePose(q_c, kHandQ, kRoot, kRightFrame);
  const pinocchio::SE3 left = FramePose(q_c, kHandQ, kLeftBase, kLeftFrame);
  EXPECT_LE(PositionGap(right, right_goal), 1e-4);
  EXPECT_LE(RotationGap(right, right_goal), 1e-3);
  EXPECT_LE(PositionGap(left, left_goal), 1e-4);
  EXPECT_LE(RotationGap(left, left_goal), 1e-3);
  RecordProperty("kq0_right_err_m", Sci(PositionGap(right, right_goal)));
  RecordProperty("kq0_left_err_m", Sci(PositionGap(left, left_goal)));
}

TEST(DualArmGoalFrames, TheSameGoalInWorldAndInTheBaseFrameCommandTheSameMotion) {
  // One physical goal for the pelvis-based right hand, written two ways.
  const pinocchio::SE3 in_pelvis = RightGoal({0.03, 0.02, -0.04});
  const pinocchio::SE3 in_world = FramePose(kBodyQ, kHandQ, "world", kRoot).act(in_pelvis);
  ASSERT_GT(PositionGap(in_world, in_pelvis), 0.1) << "the two expressions must differ";

  Harness direct;
  Harness converted;
  Harness named_base;
  (void)direct.Tick();
  (void)converted.Tick();
  (void)named_base.Tick();
  ASSERT_EQ(Deliver(direct, kRight, in_pelvis), kAccepted);
  ASSERT_EQ(Deliver(converted, kRight, in_world, "world"), kAccepted);
  ASSERT_EQ(Deliver(named_base, kRight, in_pelvis, kRoot), kAccepted);
  (void)direct.Tick();
  (void)converted.Tick();
  (void)named_base.Tick();
  // The goal the controller holds, in the base frame.
  const auto& goal_direct = DualArmTestAccess::Tasks(*direct.ctrl)[kRight].goal;
  const auto& goal_converted = DualArmTestAccess::Tasks(*converted.ctrl)[kRight].goal;
  EXPECT_LE(PositionGap(goal_direct, goal_converted), 1e-12);
  EXPECT_LE(RotationGap(goal_direct, goal_converted), 1e-12);
  EXPECT_LE(PositionGap(goal_direct, in_pelvis), 1e-12) << "an empty frame id is the base frame";

  double worst = 0.0;
  double worst_named = 0.0;
  for (int i = 0; i < 1500; ++i) {
    (void)direct.Tick();
    (void)converted.Tick();
    (void)named_base.Tick();
    worst = std::max(worst, MaxAbsDiff(direct.Command(), converted.Command()));
    worst_named = std::max(worst_named, MaxAbsDiff(direct.Command(), named_base.Command()));
  }
  EXPECT_LE(worst, 1e-9) << "world-expressed against base-expressed, max over the motion [rad]";
  RecordProperty("frame_conversion_max_dq_rad", Sci(worst));
  EXPECT_LE(worst_named, 1e-9);
  EXPECT_GT(MaxAbsDiff(direct.Command(), kBodyQ), 1e-2) << "the goal did move the arm";
}

TEST(DualArmGoalFrames, AnUnknownFrameIsRefusedAndCounted) {
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 goal = RightGoal({0.03, 0.0, 0.0});
  // `hand_base` is a model frame, but not a configured goal frame.
  EXPECT_EQ(Deliver(h, kRight, goal, kHandMount), TaskGoalReject::kUnknownFrame);
  h.Run(50);
  const auto& pod = h.ctrl->LastTick();
  EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U);
  EXPECT_EQ(
      pod.tasks[kRight].ingress_counts[static_cast<std::size_t>(TaskGoalReject::kUnknownFrame)],
      1U);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9) << "a refused goal moved the arm";
}

TEST(DualArmGoalFrames, AGoalInAMovingFrameIsConvertedOnceWhenItIsApplied) {
  // A `world` goal for the torso-based left hand, then the torso moves.
  // Converted once it travels with the torso; converted every tick it would
  // stay put in the world.
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 in_torso = LeftGoal({0.02, 0.02, 0.0});
  const pinocchio::SE3 in_world = FramePose(kBodyQ, kHandQ, "world", kLeftBase).act(in_torso);
  ASSERT_EQ(Deliver(h, kLeft, in_world, "world"), kAccepted);
  RunUntilReferencesRest(h, 500);
  const pinocchio::SE3 goal_before = DualArmTestAccess::Tasks(*h.ctrl)[kLeft].goal;
  EXPECT_LE(PositionGap(goal_before, in_torso), 1e-9);
  const pinocchio::SE3 world_before = FramePose(h.Command(), kHandQ, "world", kLeftFrame);

  // Move the trunk through the posture target (in the right task's null space).
  std::vector<double> posture = kBodyQ;
  posture[0] += 0.5;
  h.ctrl->SetDeviceTarget(0, posture);
  h.Run(6000);
  const std::vector<double> q = h.Command();
  ASSERT_GE(std::abs(q[0] - kBodyQ[0]), 0.05) << "the trunk has to have moved for this to judge";

  const pinocchio::SE3 goal_after = DualArmTestAccess::Tasks(*h.ctrl)[kLeft].goal;
  EXPECT_EQ(PositionGap(goal_before, goal_after), 0.0) << "the goal was converted again";
  EXPECT_EQ(RotationGap(goal_before, goal_after), 0.0);
  // Same torso-relative pose, carried through the world.
  EXPECT_LE(PositionGap(FramePose(q, kHandQ, kLeftBase, kLeftFrame), in_torso), 2e-3);
  EXPECT_GT(PositionGap(FramePose(q, kHandQ, "world", kLeftFrame), world_before), 1e-2);
}

TEST(DualArmGoalFrames, AGoalHalfATurnAwayIsRefused) {
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 start = FramePose(kBodyQ, kHandQ, kRoot, kRightFrame);
  const pinocchio::SE3 flipped(
      start.rotation() * Eigen::AngleAxisd(3.1, Eigen::Vector3d::UnitX()).toRotationMatrix(),
      start.translation());
  ASSERT_EQ(Deliver(h, kRight, flipped), kAccepted);
  h.Run(20);
  const auto& pod = h.ctrl->LastTick();
  EXPECT_EQ(Drops(h, kRight, GoalDrop::kUnusable), 1U);
  EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9);

  // Control: a quarter turn is taken.
  const pinocchio::SE3 quarter(
      start.rotation() * Eigen::AngleAxisd(1.5, Eigen::Vector3d::UnitX()).toRotationMatrix(),
      start.translation());
  ASSERT_EQ(Deliver(h, kRight, quarter), kAccepted);
  h.Run(20);
  EXPECT_EQ(h.ctrl->LastTick().tasks[kRight].goal_sequence, 2U);
}

TEST(DualArmGoalFrames, AFinitePoseTooFarToPlanIsRefused) {
  // Finite components pass the ingress, but the distance overflows and an
  // infinite-duration trajectory has NaN coefficients.
  Harness h;
  (void)h.Tick();
  pinocchio::SE3 far = FramePose(kBodyQ, kHandQ, kRoot, kRightFrame);
  far.translation()[0] = 1e200;
  ASSERT_EQ(Deliver(h, kRight, far), kAccepted);
  for (int i = 0; i < 20; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().converged) << "tick " << i;
  }
  const auto& pod = h.ctrl->LastTick();
  EXPECT_EQ(Drops(h, kRight, GoalDrop::kUnusable), 1U);
  EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U);
  EXPECT_TRUE(std::isfinite(pod.tasks[kRight].ref_pos[0]));
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9);
}

TEST(DualArmGoalFrames, AGoalFromBeforeARebuildIsNotApplied) {
  // The ingress outlives a runtime rebuild and its goal names a slot of the old
  // runtime. No activation, so only the rebuild itself can leave it behind.
  auto ctrl = BringUp();
  const pinocchio::SE3 goal =
      FramePose(kBodyQ, kHandQ, "world", kRoot)
          .act(Shifted(FramePose(kBodyQ, kHandQ, kRoot, kRightFrame), {0.05, 0.0, 0.0}));
  ASSERT_EQ(ctrl->DeliverTaskGoal(kRight, TaskGoalMsg(goal, "torso_link")), kAccepted);
  Knobs fewer_frames;
  fewer_frames.target_frames = {"world"};  // slot 2 no longer exists
  ctrl->LoadConfig(YAML::Load(Yaml(fewer_frames)));
  ASSERT_TRUE(ctrl->ConfigError().empty()) << ctrl->ConfigError();
  Harness h(std::move(ctrl));
  h.Run(50);
  EXPECT_EQ(h.ctrl->LastTick().tasks[kRight].goal_sequence, 0U);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9) << "a goal from the previous runtime moved it";
}

TEST(DualArmFeedForward, TheReferenceTwistAloneCarriesTheFrame) {
  // All gains 0, so only the feed-forward twist moves the frame. It has to be in
  // the base frame's axes; the frame's own are rotated > 0.5 rad against them.
  Knobs knobs;
  knobs.gain_linear = 0.0;
  knobs.gain_angular = 0.0;
  knobs.posture_gain = 0.0;
  Harness h(knobs);
  (void)h.Tick();
  const pinocchio::SE3 start = FramePose(kBodyQ, kHandQ, kRoot, kRightFrame);
  const pinocchio::SE3 goal(
      start.rotation() * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()).toRotationMatrix(),
      start.translation() + Eigen::Vector3d(0.05, 0.0, 0.03));
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  RunUntilReferencesRest(h, 10);
  const pinocchio::SE3 reached = FramePose(h.Command(), kHandQ, kRoot, kRightFrame);
  // Open-loop integration: millimetres of drift are expected, centimetres are a
  // wrong axis.
  EXPECT_LE(PositionGap(reached, goal), 3e-3);
  RecordProperty("feedforward_only_err_m", Sci(PositionGap(reached, goal)));
  EXPECT_LE(RotationGap(reached, goal), 2e-2);
  EXPECT_GT(PositionGap(start, goal), 0.05);
}

TEST(DualArmGroupLanes, AJointGoalHasToNameTheWholeGroupAndATaskGoalIsRefused) {
  Harness h;
  (void)h.Tick();
  const auto goal_before = DualArmTestAccess::Tasks(*h.ctrl)[kRight].goal;

  // A task goal on a group topic arrives as six "joint" values.
  const std::vector<double> six = {0.1, 0.2, 0.3, 0.0, 0.0, 0.0};
  h.ctrl->SetDeviceTaskTarget(0, six);
  EXPECT_EQ(h.ctrl->GroupGoalRejectCount(), 1U);
  // A positional goal shorter than the group.
  h.ctrl->SetDeviceTarget(0, six);
  EXPECT_EQ(h.ctrl->GroupGoalRejectCount(), 2U);
  h.Run(20);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9) << "a refused goal moved the body";

  // Control: all 17 joints is a posture target; the task goals stay.
  std::vector<double> posture = kBodyQ;
  posture[6] += 0.3;  // left elbow
  h.ctrl->SetDeviceTarget(0, posture);
  EXPECT_EQ(h.ctrl->GroupGoalRejectCount(), 2U);
  h.Run(2000);
  const auto& cache = DualArmTestAccess::Cache(*h.ctrl);
  EXPECT_DOUBLE_EQ(DualArmTestAccess::PostureTarget(*h.ctrl)[cache.ext_to_pin_q(6)], posture[6]);
  EXPECT_EQ(PositionGap(DualArmTestAccess::Tasks(*h.ctrl)[kRight].goal, goal_before), 0.0);
  EXPECT_GT(MaxAbsDiff(h.Command(), kBodyQ), 1e-3) << "the posture target was not followed";
  EXPECT_EQ(h.ctrl->GetTargetUnhandledCount(), 0U);
}

TEST(DualArmGroupLanes, TheHandFollowsItsJointGoalAndIsLockedInTheSolve) {
  Harness h;
  (void)h.Tick();
  (void)h.Tick();
  const std::vector<double> hand_goal = {0.8, 0.1, 0.6, 0.9};
  h.ctrl->SetDeviceTarget(1, hand_goal);
  h.Run(600);
  EXPECT_LE(MaxAbsDiff(h.hand_q, hand_goal), 1e-9);
  // Task frames hang off the hand mount, so the body does not follow the hand.
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9);

  // A goal past the device limits stops at them.
  h.ctrl->SetDeviceTarget(1, std::vector<double>{2.5, -1.0, 0.5, 0.5});
  h.Run(600);
  EXPECT_NEAR(h.hand_q[0], 1.5, 1e-9);
  EXPECT_NEAR(h.hand_q[1], 0.0, 1e-9);
}

TEST(DualArmGroupLanes, AHandGoalBehindTheMotionDoesNotOvershoot) {
  Harness h;
  (void)h.Tick();
  (void)h.Tick();
  h.ctrl->SetDeviceTarget(1, std::vector<double>{1.5, 1.5, 1.5, 1.5});  // the upper limit
  for (int i = 0; i < 2000 && h.hand_q[0] < 1.2; ++i) {
    (void)h.Tick();
  }
  ASSERT_GE(h.hand_q[0], 1.2) << "the hand has to be on its way for this to judge";
  // A goal just behind a fast-moving hand, applied after the next tick's step of
  // the old trajectory.
  const double goal = h.hand_q[0] - 0.05;
  h.ctrl->SetDeviceTarget(1, std::vector<double>{goal, 0.3, 0.1, 0.4});
  const double before = h.hand_q[0];
  (void)h.Tick();
  const double at_restart = h.hand_q[0];
  ASSERT_GT(at_restart, before) << "the hand was not moving when the goal arrived";
  double peak = at_restart;
  for (int i = 0; i < 400; ++i) {
    (void)h.Tick();
    peak = std::max(peak, h.hand_q[0]);
    for (const double q : h.hand_q) {
      EXPECT_GE(q, 0.0);
      EXPECT_LE(q, 1.5);
    }
  }
  // Restarts from rest: it never travels on past the restart point.
  EXPECT_LE(peak, at_restart + 1e-12);
  EXPECT_NEAR(h.hand_q[0], goal, 1e-9);
}

TEST(DualArmGroupLanes, APostureGoalBeforeAPendingSeedIsCountedNotLost) {
  Harness h;
  h.Run(5);
  // A stop has ended, but the body has not reported since: the seed is pending.
  h.ctrl->TriggerEstop();
  (void)h.Tick();
  h.ctrl->ClearEstop();
  h.body_valid = false;
  std::vector<double> posture = kBodyQ;
  posture[6] += 0.3;
  h.ctrl->SetDeviceTarget(0, posture);
  (void)h.Tick();
  EXPECT_EQ(h.ctrl->GroupGoalRejectCount(), 1U);
  h.body_valid = true;
  h.Run(200);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9) << "the posture goal was applied after the seed";
}

TEST(DualArmGroupLanes, AGoalSentWhileInactiveIsDroppedAtActivation) {
  auto ctrl = BringUp();
  const pinocchio::SE3 goal = RightGoal({0.05, 0.0, 0.0});
  // Before the activation: the subscription is alive while Inactive.
  ASSERT_EQ(ctrl->DeliverTaskGoal(kRight, TaskGoalMsg(goal)), kAccepted);
  ASSERT_EQ(ctrl->on_activate(rclcpp_lifecycle::State()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  Harness h(std::move(ctrl));
  h.Run(200);
  const auto& pod = h.ctrl->LastTick();
  EXPECT_EQ(Drops(h, kRight, GoalDrop::kStale), 1U);
  EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-9) << "a goal from before the activation moved it";

  // Control: the same goal sent after the activation is taken.
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  h.Run(200);
  EXPECT_EQ(h.ctrl->LastTick().tasks[kRight].goal_sequence, 2U);
  EXPECT_GT(MaxAbsDiff(h.Command(), kBodyQ), 1e-3);
}

/// Every solve fails from the next tick: a non-finite reference pose is not
/// refused at the call, so it takes the branch that rewrites the solve outputs.
void PoisonReference(Harness& h, std::size_t k) {
  auto& task = DualArmTestAccess::Tasks(*h.ctrl)[k];
  task.traj_active = false;
  task.goal.translation()[0] = std::numeric_limits<double>::quiet_NaN();
}

TEST(DualArmFault, FiveFailedSolvesLatchAndOnlyTheResetServiceReleases) {
  Harness h;
  h.Run(10);
  const std::vector<double> held = h.Command();
  PoisonReference(h, kRight);
  for (int i = 0; i < 4; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().clik_ran);
    EXPECT_TRUE(h.ctrl->LastTick().reached_solve);
    EXPECT_FALSE(h.ctrl->LastTick().converged);
    EXPECT_FALSE(h.ctrl->HasLatchedFault()) << "latched after " << i + 1 << " failures";
    EXPECT_EQ(h.ctrl->LastTick().qp_fail_streak, i + 1);
    EXPECT_EQ(MaxAbsDiff(h.Command(), held), 0.0) << "a failed solve's output reached the command";
    ExpectOutputAccepted(h);
  }
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->HasLatchedFault());
  EXPECT_EQ(h.ctrl->LastTick().fault_cause, DualArmDiagLogPod::FaultCause::kQpFailStreak);
  EXPECT_EQ(MaxAbsDiff(h.Command(), held), 0.0);

  // Latched: no solve, command held, goals refused. The measurement is offset so
  // "held" and "followed the measurement" differ.
  for (auto& offset : h.body_offset) {
    offset = 0.02;
  }
  const pinocchio::SE3 goal =
      Shifted(FramePose(kBodyQ, kHandQ, kRoot, kLeftFrame), {0.05, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kLeft, goal), kAccepted);
  for (int i = 0; i < 20; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    EXPECT_FALSE(pod.clik_ran);
    EXPECT_EQ(pod.hold, Hold::kFault);
    EXPECT_EQ(MaxAbsDiff(h.Command(), held), 0.0);
    for (int j = 0; j < kBodyDof; ++j) {
      EXPECT_EQ(h.out.devices[0].commands[static_cast<std::size_t>(j)],
                held[static_cast<std::size_t>(j)]);
    }
    ExpectOutputAccepted(h);
  }
  EXPECT_EQ(Drops(h, kLeft, GoalDrop::kHeld), 1U);

  // Reset: cleared on the next tick, re-seeded from the (offset) MEASUREMENT,
  // every goal is "here", and the solve runs again.
  std::vector<double> measured = held;
  for (auto& value : measured) {
    value += 0.02;
  }
  h.ctrl->ResetFault();
  (void)h.Tick();
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_TRUE(h.ctrl->LastTick().reseeded);
  EXPECT_TRUE(h.ctrl->LastTick().converged);
  EXPECT_EQ(h.ctrl->LastTick().qp_fail_streak, 0);
  EXPECT_EQ(h.ctrl->LastTick().tasks[kLeft].goal_sequence, 0U) << "the refused goal came back";
  EXPECT_LE(MaxAbsDiff(h.Command(), measured), 1e-9) << "the command was not re-seeded";
  std::fill(h.body_offset.begin(), h.body_offset.end(), 0.0);
  for (int i = 0; i < 50; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().converged) << "tick " << i;
  }
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_LE(MaxAbsDiff(h.Command(), measured), 1e-9);
}

TEST(DualArmFault, ACallTheSolveRefusesCountsAsAFailure) {
  // A clamp does not remove a NaN gain, so the solve refuses the call.
  Harness h;
  h.Run(10);
  const std::vector<double> held = h.Command();
  auto gains = h.ctrl->GetGains();
  gains.task_gain_linear[kLeft] = std::numeric_limits<double>::quiet_NaN();
  h.ctrl->SetGains(gains);
  for (int i = 0; i < 5; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().rejected_input);
    EXPECT_FALSE(h.ctrl->LastTick().reached_solve);
    ExpectOutputAccepted(h);
  }
  EXPECT_TRUE(h.ctrl->HasLatchedFault());
  EXPECT_EQ(MaxAbsDiff(h.Command(), held), 0.0);
}

TEST(DualArmFault, AnEstopClearDoesNotReleaseItAndTheResetWorksDuringAnEstop) {
  Harness h;
  h.Run(10);
  PoisonReference(h, kRight);
  h.Run(5);
  ASSERT_TRUE(h.ctrl->HasLatchedFault());

  // A global E-STOP clear is not the reset.
  h.ctrl->TriggerEstop();
  (void)h.Tick();
  h.ctrl->ClearEstop();
  h.Run(3);
  EXPECT_TRUE(h.ctrl->HasLatchedFault()) << "an E-STOP clear released a controller fault";
  EXPECT_FALSE(h.ctrl->LastTick().clik_ran);

  // The manager's reset works under the global latch and reads the latch back two
  // ticks later: the request must not wait for the clear.
  h.ctrl->TriggerEstop();
  (void)h.Tick();
  h.ctrl->ResetFault();
  (void)h.Tick();
  EXPECT_FALSE(h.ctrl->HasLatchedFault()) << "the reset waited for the E-STOP to clear";
  EXPECT_TRUE(h.ctrl->LastTick().estop);
  h.ctrl->ClearEstop();
  h.Run(20);
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_TRUE(h.ctrl->LastTick().converged);
}

TEST(DualArmFault, TheHandIsHeldUnderTheLatchToo) {
  Harness h;
  h.Run(10);
  h.ctrl->SetDeviceTarget(1, std::vector<double>{1.2, 1.2, 1.2, 1.2});
  h.Run(20);
  ASSERT_GT(h.hand_q[0], kHandQ[0] + 1e-3) << "the hand has to be moving";
  ASSERT_LT(h.hand_q[0], 1.19);
  PoisonReference(h, kRight);
  h.Run(5);
  ASSERT_TRUE(h.ctrl->HasLatchedFault());
  const std::vector<double> held = h.hand_q;
  h.Run(200);
  EXPECT_EQ(MaxAbsDiff(h.hand_q, held), 0.0) << "the hand kept moving under a latched fault";
}

TEST(DualArmFault, AJointThatCannotBeHeldIsReportedByTheSolveNotFailed) {
  // A torque limit below gravity load does not fail the solve (the joint may
  // accelerate); only the per-joint flag the standstill test reads says so.
  auto devices = Devices();
  devices["body"].joint_limits->max_torque[6] = 1e-3;  // left elbow
  Harness h(BringUp({}, &devices));
  ASSERT_TRUE(h.ctrl->ConfigError().empty()) << h.ctrl->ConfigError();
  h.Run(3);
  const auto& pod = h.ctrl->LastTick();
  EXPECT_TRUE(pod.converged);
  const int elbow = DualArmTestAccess::Cache(*h.ctrl).ext_to_pin_v(6);
  EXPECT_NE((pod.brake_static_infeasible >> elbow) & 1U, 0U);
  EXPECT_GT(MaxAbsDiff(h.Command(), kBodyQ), 0.0) << "the joint is expected to sag";
}

TEST(DualArmFault, ATrackingErrorOverItsThresholdLatches) {
  Knobs knobs;
  knobs.track_err_max = 0.01;
  Harness h(knobs);
  h.Run(20);
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  // The plant stops following: the reference moves, the measurement does not.
  h.servo = false;
  const pinocchio::SE3 goal = RightGoal({0.08, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  // The solve is evaluated at its own command, not the frozen measurement, so it
  // keeps integrating and the gap grows.
  h.Run(600);
  EXPECT_TRUE(h.ctrl->HasLatchedFault());
  EXPECT_EQ(h.ctrl->LastTick().fault_cause, DualArmDiagLogPod::FaultCause::kTrackError);

  // Control: threshold 0 (the shipped value) never latches.
  Harness off;
  off.Run(20);
  off.servo = false;
  ASSERT_EQ(Deliver(off, kRight, goal), kAccepted);
  off.Run(600);
  EXPECT_FALSE(off.ctrl->HasLatchedFault());
  EXPECT_GT(off.ctrl->LastTick().track_err, 0.01);
}

TEST(DualArmEstop, TheCommandFreezesAndIsReseededFromTheMeasurementOnRelease) {
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 goal = RightGoal({0.08, 0.02, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  h.Run(150);
  ASSERT_TRUE(h.ctrl->LastTick().tasks[kRight].traj_active) << "stop it while it is moving";
  const std::vector<double> at_stop = h.Command();
  ASSERT_GT(MaxAbsDiff(at_stop, kBodyQ), 1e-3);

  // Stopped mid-reference: nothing integrates. The plant is frozen (the manager
  // holds the wire) and the measurement is moved off the last command.
  h.ctrl->TriggerEstop();
  h.servo = false;
  for (std::size_t i = 0; i < h.body_offset.size(); ++i) {
    h.body_offset[i] = (i % 2 == 0) ? 0.02 : -0.015;
  }
  const pinocchio::SE3 later = Shifted(goal, {0.0, 0.05, 0.0});
  for (int i = 0; i < 100; ++i) {
    if (i == 10) {
      // A goal issued during the stop must not land when it clears.
      ASSERT_EQ(Deliver(h, kRight, later), kAccepted);
    }
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    EXPECT_TRUE(pod.estop);
    EXPECT_FALSE(pod.clik_ran) << "the solve ran under an E-STOP, tick " << i;
    EXPECT_EQ(pod.hold, Hold::kEstop);
    EXPECT_FALSE(pod.tasks[kRight].valid) << "a held tick reported a pose error";
    EXPECT_EQ(MaxAbsDiff(h.Command(), at_stop), 0.0) << "the command moved under an E-STOP";
    // What goes out is the measurement of that tick.
    for (int j = 0; j < kBodyDof; ++j) {
      EXPECT_EQ(h.out.devices[0].commands[static_cast<std::size_t>(j)],
                h.state.devices[0].positions[static_cast<std::size_t>(j)]);
    }
    ExpectOutputAccepted(h);
  }

  // Released: the command starts where the robot IS, and nothing resumes.
  h.ctrl->ClearEstop();
  const std::vector<double> measured = Measured(h);
  ASSERT_GT(MaxAbsDiff(measured, at_stop), 1e-2) << "the offset is what tells the two apart";
  (void)h.Tick();
  const auto& pod = h.ctrl->LastTick();
  EXPECT_TRUE(pod.reseeded);
  EXPECT_TRUE(pod.clik_ran);
  EXPECT_TRUE(pod.converged);
  EXPECT_EQ(pod.tasks[kRight].goal_sequence, 0U) << "a goal survived the stop";
  EXPECT_FALSE(pod.tasks[kRight].traj_active);
  EXPECT_LE(MaxAbsDiff(h.Command(), measured), 1e-9) << "the command was not re-seeded";

  // From here the servo follows again, from the re-seeded command.
  h.body_q = measured;
  std::fill(h.body_offset.begin(), h.body_offset.end(), 0.0);
  h.servo = true;
  for (int i = 0; i < 300; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().converged) << "tick " << i;
    EXPECT_FALSE(h.ctrl->LastTick().command_mismatch) << "tick " << i;
  }
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_LE(MaxAbsDiff(h.Command(), measured), 1e-9) << "the motion resumed after the release";
  EXPECT_EQ(Drops(h, kRight, GoalDrop::kHeld), 1U);
}

TEST(DualArmEstop, ATriggerAndClearBetweenTwoTicksStillReseeds) {
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 goal = RightGoal({0.08, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  h.Run(100);
  ASSERT_TRUE(h.ctrl->LastTick().tasks[kRight].traj_active);
  h.ctrl->TriggerEstop();
  h.ctrl->ClearEstop();  // the tick never sees the flag raised
  (void)h.Tick();
  EXPECT_FALSE(h.ctrl->LastTick().estop);
  EXPECT_TRUE(h.ctrl->LastTick().reseeded);
  EXPECT_FALSE(h.ctrl->LastTick().tasks[kRight].traj_active) << "the motion carried on";
  EXPECT_EQ(h.ctrl->LastTick().tasks[kRight].goal_sequence, 0U);
}

TEST(DualArmEstop, TheFlagAloneStopsTheSolve) {
  // TriggerEstop() (another thread) raises the flag, then moves the epoch. A tick
  // between the two sees no re-seed request: the flag alone has to stop the solve.
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 goal = RightGoal({0.08, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  h.Run(100);
  ASSERT_TRUE(h.ctrl->LastTick().tasks[kRight].traj_active);
  const std::vector<double> at_stop = h.Command();

  h.ctrl->TriggerEstop();
  DualArmTestAccess::MarkEstopEpochServiced(*h.ctrl);
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().estop);
  EXPECT_FALSE(h.ctrl->LastTick().clik_ran) << "the solve ran on a tick that saw the E-STOP flag";
  EXPECT_EQ(MaxAbsDiff(h.Command(), at_stop), 0.0);
}

TEST(DualArmReadability, AnUnreadableBodyFreezesTheSolveAndSilencesTheGroup) {
  Harness h;
  (void)h.Tick();
  const pinocchio::SE3 goal = RightGoal({0.08, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  h.Run(100);
  const std::vector<double> before = h.Command();
  const pinocchio::SE3 ref_before = DualArmTestAccess::Tasks(*h.ctrl)[kRight].ref_pose;

  h.body_valid = false;
  for (int i = 0; i < 50; ++i) {
    (void)h.Tick();
    const auto& pod = h.ctrl->LastTick();
    EXPECT_FALSE(pod.clik_ran);
    EXPECT_EQ(pod.hold, Hold::kUnreadable);
    EXPECT_EQ(h.out.devices[0].num_channels, 0) << "an unreadable group was commanded";
    EXPECT_GT(h.out.devices[1].num_channels, 0) << "the hand was silenced with it";
    EXPECT_FALSE(h.out.arm_tip_pose_valid) << "a transform was published from no measurement";
    EXPECT_EQ(MaxAbsDiff(h.Command(), before), 0.0);
    ExpectOutputAccepted(h);
  }
  // Frozen, not advanced open-loop: the reference is where it was.
  EXPECT_EQ(PositionGap(DualArmTestAccess::Tasks(*h.ctrl)[kRight].ref_pose, ref_before), 0.0);

  // Readable again: the motion continues from where it stopped, with no jump.
  h.body_valid = true;
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().clik_ran);
  EXPECT_TRUE(h.ctrl->LastTick().converged);
  EXPECT_FALSE(h.ctrl->LastTick().reseeded);
  EXPECT_LT(MaxAbsDiff(h.Command(), before), 5e-3);
  h.Run(1500);
  EXPECT_LE(PositionGap(FramePose(h.Command(), kHandQ, kRoot, kRightFrame), goal), 2e-3);
}

TEST(DualArmReadability, ANonFiniteMeasurementIsNotSeededFromNorCommanded) {
  // The readability gate judges width and freshness, not values.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  {
    Harness h;
    h.body_offset[4] = nan;  // from the first tick on
    for (int i = 0; i < 10; ++i) {
      (void)h.Tick();
      EXPECT_FALSE(h.ctrl->LastTick().reseeded) << "seeded from a NaN measurement";
      EXPECT_EQ(h.out.devices[0].num_channels, 0);
      ExpectOutputAccepted(h);
    }
    h.body_offset[4] = 0.0;
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().reseeded);
    EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-15);
  }
  // Non-finite after a stop: the stop's hold must not put it on the wire, and the
  // release must not seed from it.
  Harness h;
  h.Run(10);
  const std::vector<double> before = h.Command();
  h.ctrl->TriggerEstop();
  h.servo = false;
  h.body_offset[2] = nan;
  for (int i = 0; i < 5; ++i) {
    (void)h.Tick();
    EXPECT_EQ(h.out.devices[0].num_channels, 0);
    ExpectOutputAccepted(h);
  }
  h.ctrl->ClearEstop();
  for (int i = 0; i < 5; ++i) {
    (void)h.Tick();
    EXPECT_FALSE(h.ctrl->LastTick().reseeded);
    EXPECT_EQ(h.out.devices[0].num_channels, 0);
    ExpectOutputAccepted(h);
  }
  for (const double q : h.Command()) {
    EXPECT_TRUE(std::isfinite(q));
  }
  h.body_offset[2] = 0.0;
  h.servo = true;
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().reseeded);
  EXPECT_LE(MaxAbsDiff(h.Command(), before), 1e-9);
}

TEST(DualArmReadability, AnUnreadableHandSilencesTheHandOnly) {
  Harness h;
  h.Run(5);
  h.hand_valid = false;
  for (int i = 0; i < 20; ++i) {
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().clik_ran) << "the body stopped for the hand";
    EXPECT_EQ(h.out.devices[1].num_channels, 0);
    EXPECT_EQ(h.out.devices[0].num_channels, kBodyDof);
    ExpectOutputAccepted(h);
  }
}

TEST(DualArmReadability, TheSeedWaitsForAReadableTick) {
  Harness h;
  h.body_valid = false;
  for (int i = 0; i < 10; ++i) {
    (void)h.Tick();
    EXPECT_FALSE(h.ctrl->LastTick().reseeded);
    EXPECT_EQ(h.ctrl->LastTick().hold, Hold::kNotSeeded);
    EXPECT_EQ(h.out.devices[0].num_channels, 0);
    ExpectOutputAccepted(h);
  }
  h.body_valid = true;
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().reseeded);
  EXPECT_LE(MaxAbsDiff(h.Command(), kBodyQ), 1e-15);
}

TEST(DualArmDiagnostics, TheErrorOfTaskZeroIsTheCoresInEitherTaskOrder) {
  for (const bool left_first : {false, true}) {
    Knobs knobs;
    knobs.left_first = left_first;
    Harness h(knobs);
    (void)h.Tick();
    const std::size_t right = left_first ? 1 : 0;
    const std::size_t left = left_first ? 0 : 1;
    const pinocchio::SE3 right_goal = RightGoal({0.05, 0.0, 0.02});
    const pinocchio::SE3 left_goal = LeftGoal({0.0, 0.04, 0.0});
    ASSERT_EQ(Deliver(h, right, right_goal), kAccepted);
    ASSERT_EQ(Deliver(h, left, left_goal), kAccepted);
    for (int i = 0; i < 200; ++i) {
      (void)h.Tick();
      // Same formula, same inputs as the core's own report of task 0.
      EXPECT_EQ(DualArmTestAccess::Tasks(*h.ctrl)[0].err_norm,
                DualArmTestAccess::Clik(*h.ctrl).TcpErrorNorm())
          << "left_first=" << left_first << " tick " << i;
    }
    EXPECT_GT(DualArmTestAccess::Tasks(*h.ctrl)[0].err_norm, 0.0);
    EXPECT_GT(DualArmTestAccess::Tasks(*h.ctrl)[1].err_norm, 0.0);
    const auto& pod = h.ctrl->LastTick();
    EXPECT_NEAR(std::hypot(pod.tasks[0].err_lin, pod.tasks[0].err_ang),
                DualArmTestAccess::Tasks(*h.ctrl)[0].err_norm, 1e-15);
  }
}

TEST(DualArmGains, AreBoundedWhereTheTickUsesThem) {
  Harness h;
  (void)h.Tick();
  auto gains = h.ctrl->GetGains();
  gains.task_gain_linear[kRight] = 10.0 / kDt;  // far past 1/dt
  gains.task_gain_angular[kRight] = -3.0;
  h.ctrl->SetGains(gains);
  (void)h.Tick();
  const auto& task = DualArmTestAccess::FrameTasks(*h.ctrl)[kRight];
  EXPECT_DOUBLE_EQ(task.gain[0], 1.0 / kDt);
  EXPECT_DOUBLE_EQ(task.gain[3], 0.0);
  EXPECT_TRUE(h.ctrl->LastTick().converged);

  // A speed of zero is floored where it divides, not divided by.
  gains = h.ctrl->GetGains();
  gains.linear_speed = 0.0;
  gains.angular_speed = 0.0;
  h.ctrl->SetGains(gains);
  const pinocchio::SE3 goal = RightGoal({0.01, 0.0, 0.0});
  ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
  (void)h.Tick();
  EXPECT_TRUE(h.ctrl->LastTick().tasks[kRight].traj_active);
  EXPECT_TRUE(std::isfinite(h.ctrl->LastTick().tasks[kRight].ref_pos[0]));
  EXPECT_TRUE(h.ctrl->LastTick().converged);
}

TEST(DualArmTransforms, AreTheMeasuredPosesNotTheCommandedOnes) {
  Harness h;
  h.Run(5);
  // Measurement and command apart: publishing must read the measurement.
  for (std::size_t i = 0; i < h.body_offset.size(); ++i) {
    h.body_offset[i] = (i % 3 == 0) ? 0.03 : -0.02;
  }
  h.servo = false;
  (void)h.Tick();
  const std::vector<double> measured = Measured(h);
  const std::vector<double> commanded = h.Command();
  ASSERT_GT(MaxAbsDiff(measured, commanded), 1e-2);

  ASSERT_TRUE(h.out.arm_tip_pose_valid);
  const pinocchio::SE3 tip = ToSe3(h.out.arm_tip_pose);
  EXPECT_LE(PositionGap(tip, FramePose(measured, h.hand_q, kRoot, kHandMount)), 1e-12);
  EXPECT_LE(RotationGap(tip, FramePose(measured, h.hand_q, kRoot, kHandMount)), 1e-7);
  EXPECT_GT(PositionGap(tip, FramePose(commanded, h.hand_q, kRoot, kHandMount)), 1e-4);

  // Slots: the fingertips first, then one per task frame.
  for (std::size_t f = 0; f < kTips.size(); ++f) {
    ASSERT_TRUE(h.out.task_link_pose_valid[f]) << kTips[f];
    EXPECT_LE(PositionGap(ToSe3(h.out.task_link_poses[f]),
                          FramePose(measured, h.hand_q, kRoot, kTips[f])),
              1e-12)
        << kTips[f];
  }
  const std::vector<std::string> task_frames = {kRightFrame, kLeftFrame};
  const std::vector<std::string> task_bases = {kRoot, kLeftBase};
  for (std::size_t k = 0; k < task_frames.size(); ++k) {
    const std::size_t slot = kTips.size() + k;
    ASSERT_TRUE(h.out.task_link_pose_valid[slot]) << task_frames[k];
    EXPECT_LE(PositionGap(ToSe3(h.out.task_link_poses[slot]),
                          FramePose(measured, h.hand_q, kRoot, task_frames[k])),
              1e-12)
        << task_frames[k];
    // The log's measured pose is in the task's BASE frame.
    const auto& row = h.ctrl->LastTick().tasks[k];
    ASSERT_TRUE(row.meas_valid);
    EXPECT_LE(PositionGap(ToSe3(row.meas_pos, row.meas_quat),
                          FramePose(measured, h.hand_q, task_bases[k], task_frames[k])),
              1e-12);
    // ... and its commanded pose is the one at the command the solve read.
    ASSERT_TRUE(row.valid);
    EXPECT_GT(PositionGap(ToSe3(row.cmd_pos, row.cmd_quat), ToSe3(row.meas_pos, row.meas_quat)),
              1e-4);
  }
}

constexpr std::size_t kLeftElbow = 6;      // device range [-0.3, 2.6]
constexpr double kLeftElbowBoxMax = 2.55;  // ... less the rig's 0.05 margin
constexpr double kSeedSlack = 3.14 * kDt;  // one tick at the joint's speed limit

TEST(DualArmSeed, AMeasurementInsideTheLimitMarginLatchesInsteadOfSolving) {
  // Another controller may park a joint between the solve's box and the device
  // limit; seeding there collapses the box onto a full-speed step back.
  for (const double past : {0.03, 2.0 * kSeedSlack}) {
    Harness h;
    h.body_q[kLeftElbow] = kLeftElbowBoxMax + past;
    const std::vector<double> start = h.body_q;
    for (int i = 0; i < 20; ++i) {
      (void)h.Tick();
      const auto& pod = h.ctrl->LastTick();
      EXPECT_FALSE(pod.clik_ran) << "the solve ran from outside its box, tick " << i;
      EXPECT_TRUE(h.ctrl->HasLatchedFault());
      EXPECT_EQ(pod.fault_cause, DualArmDiagLogPod::FaultCause::kSeedOutsideBox);
      EXPECT_EQ(pod.hold, Hold::kFault);
      EXPECT_EQ(MaxAbsDiff(h.Command(), start), 0.0) << "held anywhere but where the robot is";
      EXPECT_EQ(h.out.devices[0].num_channels, kBodyDof);
      ExpectOutputAccepted(h);
    }
    // Reset with the joint still there: the cause remains.
    h.ctrl->ResetFault();
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->HasLatchedFault());
    EXPECT_EQ(MaxAbsDiff(h.Command(), start), 0.0);

    // Something else moved the joint inside; then the reset.
    h.body_q[kLeftElbow] = kLeftElbowBoxMax - 0.05;
    const std::vector<double> inside = h.body_q;
    h.ctrl->ResetFault();
    (void)h.Tick();
    EXPECT_FALSE(h.ctrl->HasLatchedFault());
    EXPECT_TRUE(h.ctrl->LastTick().reseeded);
    EXPECT_TRUE(h.ctrl->LastTick().converged);
    EXPECT_LE(MaxAbsDiff(h.Command(), inside), 1e-9);
  }
}

TEST(DualArmSeed, AMeasurementJustPastTheBoxStartsOnItsEdge) {
  // A joint left ON its box edge reads a servo error past it: within one tick's
  // travel the seed is the edge, not a fault.
  for (const double past : {1e-4, 0.5 * kSeedSlack}) {
    Harness h;
    h.body_q[kLeftElbow] = kLeftElbowBoxMax + past;
    std::vector<double> want = h.body_q;
    want[kLeftElbow] = kLeftElbowBoxMax;
    for (int i = 0; i < 100; ++i) {
      (void)h.Tick();
      const auto& pod = h.ctrl->LastTick();
      EXPECT_TRUE(pod.clik_ran) << "tick " << i;
      EXPECT_TRUE(pod.converged) << "past " << past << " tick " << i;
      EXPECT_FALSE(pod.accel_rows_violated) << "tick " << i;
      EXPECT_LE(MaxAbsDiff(h.Command(), want), 1e-9) << "past " << past << " tick " << i;
      ExpectOutputAccepted(h);
    }
    EXPECT_FALSE(h.ctrl->HasLatchedFault());
  }
}

TEST(DualArmReadability, ANonFiniteHandReadingDoesNotReachTheBodySolve) {
  // Hand joints are in the solve's model: a non-finite reading silences the hand
  // only, and the body solves on the hand's last finite configuration.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const bool in_velocity : {false, true}) {
    Harness h;
    (void)h.Tick();
    const pinocchio::SE3 goal = RightGoal({0.05, 0.0, 0.0});
    ASSERT_EQ(Deliver(h, kRight, goal), kAccepted);
    h.Run(20);
    (in_velocity ? h.hand_qd : h.hand_q)[1] = nan;
    for (int i = 0; i < 30; ++i) {
      (void)h.Tick();
      const auto& pod = h.ctrl->LastTick();
      EXPECT_FALSE(pod.hand_readable);
      EXPECT_TRUE(pod.clik_ran) << "in_velocity=" << in_velocity << " tick " << i;
      EXPECT_TRUE(pod.converged) << "in_velocity=" << in_velocity << " tick " << i;
      EXPECT_EQ(h.out.devices[1].num_channels, 0) << "a NaN hand reading was commanded from";
      EXPECT_EQ(h.out.devices[0].num_channels, kBodyDof);
      for (const double q : h.Command()) {
        EXPECT_TRUE(std::isfinite(q));
      }
      // The body's own measured poses are still published, and finite.
      const std::size_t slot = kTips.size() + kRight;
      ASSERT_TRUE(h.out.task_link_pose_valid[slot]);
      EXPECT_TRUE(std::isfinite(h.out.task_link_poses[slot].position[0]));
      EXPECT_FALSE(h.out.task_link_pose_valid[0]) << "a fingertip pose from a NaN hand";
      ExpectOutputAccepted(h);
    }
    EXPECT_FALSE(h.ctrl->HasLatchedFault()) << "the hand's reading latched the body";
    EXPECT_TRUE(h.ctrl->LastTick().tasks[kRight].traj_active) << "the motion has to be under way";

    (in_velocity ? h.hand_qd : h.hand_q)[1] = in_velocity ? 0.0 : kHandQ[1];
    (void)h.Tick();
    EXPECT_TRUE(h.ctrl->LastTick().hand_readable);
    EXPECT_EQ(h.out.devices[1].num_channels, kHandDof);
  }
}

TEST(DualArmFault, AnEdgeUnderTheLatchKeepsTheHandCommanded) {
  // An activation or E-STOP edge retakes the seed: under a latched fault the
  // hand, like the body, is held — not silenced until the reset.
  for (const bool by_estop : {false, true}) {
    Harness h;
    h.Run(10);
    PoisonReference(h, kRight);
    h.Run(5);
    ASSERT_TRUE(h.ctrl->HasLatchedFault());
    if (by_estop) {
      h.ctrl->TriggerEstop();
      (void)h.Tick();
      h.ctrl->ClearEstop();
    } else {
      ASSERT_EQ(h.ctrl->on_activate(rclcpp_lifecycle::State()),
                rtc::RTControllerInterface::CallbackReturn::SUCCESS);
    }
    for (int i = 0; i < 10; ++i) {
      (void)h.Tick();
      ASSERT_TRUE(h.ctrl->HasLatchedFault());
      EXPECT_EQ(h.out.devices[0].num_channels, kBodyDof);
      EXPECT_EQ(h.out.devices[1].num_channels, kHandDof)
          << "by_estop=" << by_estop << ": the hand was silenced under the latch, tick " << i;
      ExpectOutputAccepted(h);
    }
    EXPECT_LE(MaxAbsDiff(h.hand_q, kHandQ), 1e-12);
    // ... held, not driven: a hand goal under the latch is still refused.
    h.ctrl->SetDeviceTarget(1, std::vector<double>{1.2, 1.2, 1.2, 1.2});
    h.Run(50);
    EXPECT_LE(MaxAbsDiff(h.hand_q, kHandQ), 1e-12);
  }
}

TEST(DualArmFault, AResetRequestedBeforeAnActivationIsNotCarriedIntoIt) {
  Harness h;
  h.Run(10);
  PoisonReference(h, kRight);
  h.Run(5);
  ASSERT_TRUE(h.ctrl->HasLatchedFault());
  // A request no tick consumed must not release the next activation's latch.
  h.ctrl->ResetFault();
  ASSERT_EQ(h.ctrl->on_activate(rclcpp_lifecycle::State()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  h.Run(5);
  EXPECT_TRUE(h.ctrl->HasLatchedFault()) << "a reset from before the activation released the latch";
  EXPECT_FALSE(h.ctrl->LastTick().clik_ran);

  // Control: a request made in this activation is taken on the next tick.
  h.ctrl->ResetFault();
  (void)h.Tick();
  EXPECT_FALSE(h.ctrl->HasLatchedFault());
  EXPECT_TRUE(h.ctrl->LastTick().converged);
}

TEST(DualArmReadability, TheGoalColumnsOfASilencedRowStillSayWhatWasAskedFor) {
  // The device-state log reads goal columns over the DEVICE's width even when the
  // command is withheld; unwritten they read "goal = 0".
  Harness h;
  h.Run(5);
  std::vector<double> posture = kBodyQ;
  posture[kLeftElbow] += 0.1;
  const std::vector<double> hand_goal = {0.8, 0.1, 0.6, 0.9};
  h.ctrl->SetDeviceTarget(0, posture);
  h.ctrl->SetDeviceTarget(1, hand_goal);
  h.Run(3);
  h.body_valid = false;
  h.hand_valid = false;
  for (int i = 0; i < 5; ++i) {
    (void)h.Tick();
    ASSERT_EQ(h.out.devices[0].num_channels, 0);
    ASSERT_EQ(h.out.devices[1].num_channels, 0);
    for (int j = 0; j < kBodyDof; ++j) {
      EXPECT_DOUBLE_EQ(h.out.devices[0].goal_positions[static_cast<std::size_t>(j)],
                       posture[static_cast<std::size_t>(j)])
          << "body joint " << j;
    }
    for (int j = 0; j < kHandDof; ++j) {
      EXPECT_DOUBLE_EQ(h.out.devices[1].goal_positions[static_cast<std::size_t>(j)],
                       hand_goal[static_cast<std::size_t>(j)])
          << "hand joint " << j;
    }
  }
}

TEST(DualArmReference, ThePeakSpeedCapHoldsOnAScrewPath) {
  // A screw path with a large rotation is longer than the straight line; the cap
  // is on the speed along the path.
  Harness h;
  (void)h.Tick();
  auto gains = h.ctrl->GetGains();
  gains.linear_speed = 100.0;  // so that the caps, not the speeds, set the duration
  gains.angular_speed = 100.0;
  h.ctrl->SetGains(gains);
  (void)h.Tick();

  auto& task = DualArmTestAccess::Tasks(*h.ctrl)[kRight];
  const pinocchio::SE3 start = task.ref_pose;
  const pinocchio::SE3 step(Eigen::AngleAxisd(2.8, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                            Eigen::Vector3d(2.0, 0.0, 0.0));
  const pinocchio::SE3 goal_pose = start.act(step);
  TaskGoal goal;
  goal.pose = TaskGoalMsg(goal_pose).task_target;
  goal.sequence = 1;
  ASSERT_TRUE(DualArmTestAccess::ApplyTaskGoal(*h.ctrl, kRight, goal));

  double peak_lin = 0.0;
  double peak_ang = 0.0;
  pinocchio::SE3 prev = task.ref_pose;
  for (int i = 0; i < 100000 && task.traj_active; ++i) {
    DualArmTestAccess::AdvanceReference(*h.ctrl, kRight, kDt);
    peak_lin = std::max(peak_lin, PositionGap(prev, task.ref_pose) / kDt);
    peak_ang = std::max(peak_ang, RotationGap(prev, task.ref_pose) / kDt);
    // The feed-forward the solve is handed is the same motion.
    EXPECT_LE(task.twist_ff.head<3>().norm(), 0.5 * (1.0 + 1e-9));
    prev = task.ref_pose;
  }
  ASSERT_FALSE(task.traj_active);
  EXPECT_LE(PositionGap(task.ref_pose, goal_pose), 1e-9);
  RecordProperty("screw_peak_linear_speed", Sci(peak_lin));
  RecordProperty("screw_peak_angular_speed", Sci(peak_ang));
  EXPECT_LE(peak_lin, 0.5 * (1.0 + 1e-3)) << "linear_speed_max is 0.5 m/s in the rig";
  EXPECT_GE(peak_lin, 0.5 * 0.98) << "the cap is the binding term here, so it is reached";
  EXPECT_LE(peak_ang, 1.0 * (1.0 + 1e-3));
}

class DualArmLifecycle : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  /// The controller manager's order: PreConfigure, device configs, on_configure.
  static rtc::RTControllerInterface::CallbackReturn Configure(
      DemoDualArmController& ctrl, const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
      const Knobs& knobs) {
    const YAML::Node yaml = YAML::Load(Yaml(knobs));
    if (ctrl.PreConfigure(node, yaml) != rtc::RTControllerInterface::CallbackReturn::SUCCESS) {
      return rtc::RTControllerInterface::CallbackReturn::FAILURE;
    }
    ctrl.SetDeviceNameConfigs(Devices(knobs.with_hand));
    return ctrl.on_configure(rclcpp_lifecycle::State(), node, yaml);
  }
};

TEST_F(DualArmLifecycle, ConfiguresItsTopicsAndRefusesAnUnresolvedFrame) {
  using Ret = rtc::RTControllerInterface::CallbackReturn;
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dualarm_refuse");
    auto ctrl = Make();
    Knobs knobs;
    knobs.left_frame = "no_such_frame";
    EXPECT_EQ(Configure(*ctrl, node, knobs), Ret::FAILURE);
  }
  {
    // A configure failing AFTER its subscriptions leaves none to duplicate.
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dualarm_half");
    auto ctrl = Make();
    Knobs knobs;
    knobs.log_entry_without_instance = true;
    EXPECT_EQ(Configure(*ctrl, node, knobs), Ret::FAILURE);
    EXPECT_TRUE(DualArmTestAccess::Topics(*ctrl).task_goal_subs.empty());
    EXPECT_EQ(DualArmTestAccess::Topics(*ctrl).num_tf_slots, 0);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("dualarm_ok");
  auto ctrl = Make();
  ASSERT_EQ(Configure(*ctrl, node, {}), Ret::SUCCESS);

  const auto& topics = DualArmTestAccess::Topics(*ctrl);
  // One goal subscription per task: default (non-RT) callback group, depth 1.
  ASSERT_EQ(topics.task_goal_subs.size(), 2U);
  const auto default_group = node->get_node_base_interface()->get_default_callback_group();
  for (const auto& sub : topics.task_goal_subs) {
    EXPECT_EQ(sub->get_actual_qos().depth(), 1U);
    const auto found = default_group->find_subscription_ptrs_if(
        [&sub](const rclcpp::SubscriptionBase::SharedPtr& candidate) { return candidate == sub; });
    EXPECT_NE(found, nullptr) << sub->get_topic_name() << " is not on the default callback group";
  }
  EXPECT_NE(std::string(topics.task_goal_subs[0]->get_topic_name()).find("right_hand/task_goal"),
            std::string::npos);
  EXPECT_NE(std::string(topics.task_goal_subs[1]->get_topic_name()).find("left_hand/task_goal"),
            std::string::npos);

  // Slots: hand mount, fingertips, task frames — all under the body root link.
  const std::vector<std::string> want = {"hand_base_actual", "finger_a_tip_actual",
                                         "finger_b_tip_actual", "catch_frame_actual",
                                         "left_tool_actual"};
  ASSERT_EQ(static_cast<std::size_t>(topics.num_tf_slots), want.size());
  for (std::size_t i = 0; i < want.size(); ++i) {
    EXPECT_EQ(topics.tf_slots[i].child_frame_id, want[i]);
    EXPECT_EQ(topics.tf_slots[i].parent_frame_id, kRoot);
    EXPECT_TRUE(topics.tf_slots[i].slot_valid);
  }

  // Parameters: a gain past 1/dt is refused, a speed of zero is floored.
  const auto refused =
      node->set_parameter(rclcpp::Parameter("tasks.right_hand.gain_linear", 1.0 / kDt + 1.0));
  EXPECT_FALSE(refused.successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().task_gain_linear[kRight], 10.0);
  EXPECT_TRUE(
      node->set_parameter(rclcpp::Parameter("tasks.right_hand.gain_linear", 20.0)).successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().task_gain_linear[kRight], 20.0);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("posture.trunk.gain", 0.5)).successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().posture_gain[0], 0.5);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("trajectory.linear_speed",
                                                     std::numeric_limits<double>::quiet_NaN()))
                   .successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("trajectory.linear_speed", 0.0)).successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().linear_speed, 1e-6);

  // A cleanup → configure cycle comes up again (fresh cache, fresh slots).
  EXPECT_EQ(ctrl->on_cleanup(rclcpp_lifecycle::State()), Ret::SUCCESS);
  // A set while cleaned up is judged at the next configure, and the node must
  // not keep showing a refused value.
  EXPECT_TRUE(
      node->set_parameter(rclcpp::Parameter("tasks.right_hand.gain_linear", 9999.0)).successful);
  EXPECT_EQ(Configure(*ctrl, node, {}), Ret::SUCCESS);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().task_gain_linear[kRight], 10.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("tasks.right_hand.gain_linear").as_double(), 10.0);
  // A value that passed its check stays across the cycle.
  EXPECT_DOUBLE_EQ(ctrl->GetGains().posture_gain[0], 0.5);
  EXPECT_EQ(DualArmTestAccess::Topics(*ctrl).task_goal_subs.size(), 2U);
  EXPECT_EQ(static_cast<std::size_t>(DualArmTestAccess::Topics(*ctrl).num_tf_slots), want.size());
}

}  // namespace

// The collision damper (#642): the left tool sent onto the torso capsule's axis
// goes inside d_safe without it and never with it. Distances come from the
// test's own CapsuleWorkspace at the command state, not the controller's.

namespace {

const char* const kDamperSpec = R"(
collision_capsules:
  capsules:
    - {name: torso, link: torso_link, p0: [0, 0, 0], p1: [0, 0, 0.25], radius: 0.08}
    - {name: l_fore, link: left_elbow_link, p0: [0, 0, 0], p1: [0.1, 0, 0], radius: 0.035}
    - {name: l_hand, link: left_wrist_yaw_link, p0: [0, 0, 0], p1: [0.05, 0.01, 0], radius: 0.03}
    - {name: r_fore, link: right_elbow_link, p0: [0, 0, 0], p1: [0.11, 0, 0], radius: 0.035}
    - {name: r_hand, link: hand_base, p0: [0, 0, 0], p1: [0.06, 0, 0.03], radius: 0.03}
  pairs:
    - [l_hand, r_hand]
    - [l_hand, r_fore]
    - [l_fore, r_hand]
    - [l_fore, r_fore]
    - [l_hand, torso]
    - [r_hand, torso]
)";

std::string WriteDamperSpec() {
  const std::filesystem::path path =
      std::filesystem::path(::testing::TempDir()) / "rtc_dualarm_damper_capsules.yaml";
  std::ofstream(path) << kDamperSpec;
  return path.string();
}

struct DamperRun {
  double min_distance{std::numeric_limits<double>::infinity()};
  int ticks_with_rows{0};
  int ticks_binding{0};
  int failures{0};
  double tick_p99_us{0.0};
  double tick_max_us{0.0};
};

// `ticks` ticks toward the goal, smallest pair distance at every command state.
DamperRun RunIntoTheTorso(Harness& h, int ticks) {
  const auto model = Builder()->GetFullModel();
  pinocchio::Data data(*model);
  rtc_urdf_bridge::CapsuleWorkspace ws;
  EXPECT_EQ(ws.Bind(rtc_urdf_bridge::CapsuleModel::ParseYaml(kDamperSpec, "rig"), *model, {}),
            rtc_urdf_bridge::CapsuleBindStatus::kOk)
      << ws.BindError();
  h.Run(10);
  // Left tool onto the torso capsule's axis, height and orientation kept: the
  // reference keeps pushing against the clearance after the trajectory ends.
  const pinocchio::SE3 start = FramePose(kBodyQ, kHandQ, kLeftBase, kLeftFrame);
  const pinocchio::SE3 goal(start.rotation(), Eigen::Vector3d(0.0, 0.0, start.translation().z()));
  EXPECT_EQ(h.ctrl->DeliverTaskGoal(kLeft, TaskGoalMsg(goal)), TaskGoalReject::kNone);
  DamperRun r;
  std::vector<double> us;
  us.reserve(static_cast<std::size_t>(ticks));
  for (int k = 0; k < ticks; ++k) {
    h.FillState();
    const auto t0 = std::chrono::steady_clock::now();
    h.out = h.ctrl->Compute(h.state);
    us.push_back(
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    h.AfterCompute();
    const auto& pod = h.ctrl->LastTick();
    r.failures += pod.clik_ran && !pod.converged ? 1 : 0;
    r.ticks_with_rows += pod.damper_rows > 0 ? 1 : 0;
    r.ticks_binding += pod.damper_rows_binding > 0 ? 1 : 0;
    pinocchio::forwardKinematics(*model, data, FullQ(h.Command(), h.hand_q));
    EXPECT_TRUE(ws.UpdatePlacements(*model, data));
    EXPECT_EQ(ws.EvaluateDistances(), 0U);
    r.min_distance = std::min(r.min_distance, ws.MinDistance());
  }
  std::sort(us.begin(), us.end());
  r.tick_p99_us = us[static_cast<std::size_t>(0.99 * static_cast<double>(us.size() - 1))];
  r.tick_max_us = us.back();
  return r;
}

}  // namespace

TEST(DualArmDamper, KeepsTheCommandStateOutsideDSafeWhereTheControlGoesIn) {
  Knobs knobs;
  knobs.linear_speed = 0.5;  // the hands meet within the run
  Harness control(knobs);
  const DamperRun off = RunIntoTheTorso(control, 3000);
  EXPECT_LT(off.min_distance, 0.02) << "the control never came close — the gate is vacuous";
  EXPECT_EQ(off.ticks_with_rows, 0);

  knobs.damper = true;
  knobs.damper_capsules_file = WriteDamperSpec();
  Harness damped(knobs);
  const DamperRun on = RunIntoTheTorso(damped, 3000);
  EXPECT_EQ(on.failures, 0);
  EXPECT_GE(on.min_distance, knobs.damper_d_safe - 1e-3) << "the command state went inside d_safe";
  EXPECT_GE(on.ticks_with_rows, 1);
  EXPECT_GE(on.ticks_binding, 1);
  EXPECT_FALSE(damped.ctrl->LastTick().fault_latched);
  std::cout << "[dualarm damper] control min " << off.min_distance << " m, damped min "
            << on.min_distance << " m, ticks with rows " << on.ticks_with_rows << ", binding "
            << on.ticks_binding << "; tick p99 off/on " << off.tick_p99_us << "/" << on.tick_p99_us
            << " us, max off/on " << off.tick_max_us << "/" << on.tick_max_us << " us\n";
}

TEST(DualArmDamper, TheBlockIsOptionalAndRefusedByName) {
  // Absent: off (the one default of this controller's config).
  {
    Harness h;
    h.Run(5);
    EXPECT_TRUE(h.ctrl->ConfigError().empty()) << h.ctrl->ConfigError();
    EXPECT_EQ(h.ctrl->LastTick().damper_rows, 0);
    EXPECT_TRUE(std::isnan(h.ctrl->LastTick().damper_min_dist));
  }
  // A file that does not exist: the configure names the key and the path.
  {
    Knobs knobs;
    knobs.damper = true;
    knobs.damper_capsules_file = "/nonexistent/capsules.yaml";
    auto ctrl = BringUp(knobs);
    ASSERT_FALSE(ctrl->ConfigError().empty());
    EXPECT_NE(ctrl->ConfigError().find("collision_damper"), std::string::npos)
        << ctrl->ConfigError();
    EXPECT_NE(ctrl->ConfigError().find("/nonexistent/capsules.yaml"), std::string::npos)
        << ctrl->ConfigError();
  }
  // d_influence not above d_safe: a range refusal throws out of LoadConfig.
  {
    Knobs knobs;
    knobs.damper = true;
    knobs.damper_capsules_file = WriteDamperSpec();
    knobs.damper_d_influence = 0.02;
    knobs.damper_d_safe = 0.02;
    try {
      (void)BringUp(knobs);
      ADD_FAILURE() << "the configuration was accepted";
    } catch (const std::exception& e) {
      EXPECT_NE(std::string(e.what()).find("clik.collision_damper.d_influence"), std::string::npos)
          << e.what();
    }
  }
}
