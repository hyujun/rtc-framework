// locomotion_controller on the installed g1_loco profile and the CM's own model:
// configure → activate, a standing tick the QP solves on the first try, the
// fault latch and its three exits (the reset service, activation, the cause
// staying), the E-STOP edges, and the configuration refusals. Every profile that
// ships the controller's YAML must load it (the model-free half).
#include "closed_chain_gravity_oracle.hpp"
#include "locomotion_controller_rig.hpp"
#include "rtc_controller_manager/controller_node_facts.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace loco_rig;  // NOLINT(google-build-using-namespace) — the shared rig

// ── Configuration ───────────────────────────────────────────────────────────

TEST_F(LocomotionControllerTest, ConfiguresWithTheFullAndTheReducedModel) {
  BringUp();
  // Kinematics on body + hands, dynamics on the body alone.
  EXPECT_EQ(ctrl_->FullModel().nv, 6 + 23 + 10);
  EXPECT_EQ(ctrl_->ReducedModel().nv, 6 + 23);
  const auto& idx = ctrl_->Indices();
  EXPECT_EQ(idx.num_joints, 33);
  EXPECT_EQ(idx.body.num_channels, 23);
  ASSERT_EQ(idx.num_hands, 1);
  EXPECT_EQ(idx.hands[0].num_channels, 10);
  // Every channel lands on the joint of its own name.
  const auto order = loco::JointOrder(ctrl_->FullModel());
  const auto devices = ShippedDevices(cfg_);
  for (int c = 0; c < idx.body.num_channels; ++c) {
    EXPECT_EQ(order[static_cast<std::size_t>(idx.body.joint[static_cast<std::size_t>(c)])],
              devices.at("g1").joint_state_names[static_cast<std::size_t>(c)]);
  }
  for (int c = 0; c < idx.hands[0].num_channels; ++c) {
    EXPECT_EQ(order[static_cast<std::size_t>(idx.hands[0].joint[static_cast<std::size_t>(c)])],
              devices.at("p1b").joint_state_names[static_cast<std::size_t>(c)]);
  }
}

TEST_F(LocomotionControllerTest, AHandJointMovesOnlyTheHandFramesOfTheFullModel) {
  BringUp();
  Tick();
  const auto sole0 = ctrl_->FullFramePlacement("left_sole");
  const auto torso0 = ctrl_->FullFramePlacement("torso_link");
  const auto tip0 = ctrl_->FullFramePlacement("l_index_tip_bracket");
  ASSERT_TRUE(sole0 && torso0 && tip0);
  const Eigen::VectorXd tau0 = ctrl_->LastSolve()->tau;

  state_.devices[kHand].positions[5] = -0.6;  // index_mcp_fe
  Tick();
  EXPECT_TRUE(ctrl_->FullFramePlacement("left_sole")->isApprox(*sole0, 0.0));
  EXPECT_TRUE(ctrl_->FullFramePlacement("torso_link")->isApprox(*torso0, 0.0));
  EXPECT_GT((ctrl_->FullFramePlacement("l_index_tip_bracket")->translation() - tip0->translation())
                .norm(),
            1e-3);
  // The dynamics model holds the hand at neutral: the hand pose is not an input.
  EXPECT_EQ(ctrl_->ReducedModel().nv, 29);
  static_cast<void>(tau0);
}

// ── Standing ────────────────────────────────────────────────────────────────

TEST_F(LocomotionControllerTest, TheFirstTickAfterActivationSolvesTheStance) {
  BringUp();
  const rtc::ControllerOutput out = Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  const rtc::tsid::CommandOutput* s = ctrl_->LastSolve();
  ASSERT_NE(s, nullptr);
  EXPECT_TRUE(s->tau_valid);
  EXPECT_EQ(s->rows_dropped, 0);
  // At rest on the reference: the QP's acceleration is solver noise.
  const double eps_abs = cfg_["whole_body_qp"]["solver"]["eps_abs"].as<double>();
  EXPECT_LE(s->a_opt.cwiseAbs().maxCoeff(), 100.0 * eps_abs);

  // Equations of motion, independently: S^T τ + Σ J_cᵀ λ = M a + h on the
  // dynamics model at the measured state.
  const pinocchio::Model& red = ctrl_->ReducedModel();
  pinocchio::Data d(red);
  const auto& m = ctrl_->LastMeasuredState();
  Eigen::VectorXd q = pinocchio::neutral(red);
  Eigen::VectorXd v = Eigen::VectorXd::Zero(red.nv);
  for (int i = 0; i < 7; ++i) {
    q(i) = m.q[static_cast<std::size_t>(i)];
  }
  const auto& idx = ctrl_->Indices();
  for (int c = 0; c < idx.body.num_channels; ++c) {
    q(7 + c) = state_.devices[kBody].positions[static_cast<std::size_t>(c)];
  }
  Eigen::VectorXd rhs = pinocchio::rnea(red, d, q, v, s->a_opt);
  pinocchio::computeJointJacobians(red, d, q);
  pinocchio::updateFramePlacements(red, d);
  Eigen::VectorXd lhs = Eigen::VectorXd::Zero(red.nv);
  lhs.tail(red.nv - 6) = s->tau;
  Eigen::Index offset = 0;
  for (const char* sole : {"left_sole", "right_sole"}) {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, red.nv);
    pinocchio::getFrameJacobian(red, d, red.getFrameId(sole), pinocchio::LOCAL_WORLD_ALIGNED, J);
    lhs += J.transpose() * s->lambda_opt.segment(offset, 6);
    offset += 6;
  }
  EXPECT_LE((lhs - rhs).cwiseAbs().maxCoeff(), 1e-6 * rhs.cwiseAbs().maxCoeff());

  // The wire: pd_feedforward on the body with the QP's torque, the target
  // started from the measurement at the latch (header, "The servo target"),
  // the shipped gains claimed; the hand held where it was, on its own servo
  // with its gravity as the feedforward (#1289: a position hold would have the
  // simulator's gravcomp take the hand's weight off the floating base). The
  // feedforward's value is LocomotionHandFeedforwardTest's.
  EXPECT_EQ(out.command_type, rtc::CommandType::kPdFeedforward);
  const auto& body = out.devices[kBody];
  ASSERT_EQ(body.num_channels, 23);
  for (std::size_t i = 0; i < 23; ++i) {
    EXPECT_EQ(body.feedforward[i], s->tau(static_cast<Eigen::Index>(i))) << i;
  }
  ExpectServoTargetFromMeasurement(out);
  ExpectShippedGains(out);
  const auto& hand = out.devices[kHand];
  EXPECT_EQ(hand.command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_FALSE(hand.has_pd_gains);
  ASSERT_EQ(hand.num_channels, 10);
  for (std::size_t i = 0; i < 10; ++i) {
    EXPECT_EQ(hand.commands[i], state_.devices[kHand].positions[i]) << i;
  }
}

TEST_F(LocomotionControllerTest, TheReferenceStaysLatchedWhileTheRobotMoves) {
  BringUp();
  Tick();
  const double q0 = state_.devices[kBody].positions[3];
  state_.devices[kBody].positions[3] += 0.05;  // the knee sags
  Tick();
  EXPECT_EQ(ctrl_->Reference().q_des(7 + 3), q0);  // the reference does not follow
}

TEST_F(LocomotionControllerTest, TheHandsHoldThePoseTheyHadAtTheLatch) {
  BringUp();
  state_.devices[kHand].positions[2] = 0.3;
  Tick();
  state_.devices[kHand].positions[2] = 0.7;  // the hand drifts (or is pushed)
  const rtc::ControllerOutput out = Tick();
  EXPECT_EQ(out.devices[kHand].commands[2], 0.3);  // held, not following
}

TEST_F(LocomotionControllerTest, AHandNotSeenAtTheLatchIsHeldWhereItFirstReports) {
  BringUp();
  state_.devices[kHand].valid = false;  // the hand has not reported yet
  rtc::ControllerOutput out = Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  EXPECT_EQ(out.devices[kHand].num_channels, 0);  // no hold at a made-up pose
  state_.devices[kHand].valid = true;
  state_.devices[kHand].positions[4] = 0.2;
  out = Tick();
  ASSERT_EQ(out.devices[kHand].num_channels, 10);
  EXPECT_EQ(out.devices[kHand].commands[4], 0.2);
  state_.devices[kHand].positions[4] = 0.5;
  out = Tick();
  EXPECT_EQ(out.devices[kHand].commands[4], 0.2);  // and held there
}

// ── The wbc servo target (header, "The servo target") ───────────────────────

YAML::Node WbcTargetConfig(double time_constant_s = 0.0) {
  YAML::Node cfg = ShippedConfig();
  cfg["pd_feedforward"]["target"] = "wbc";
  cfg["pd_feedforward"]["target_time_constant_s"] = time_constant_s;
  return cfg;
}

TEST_F(LocomotionControllerTest, TheWbcTargetStartsAtTheLatchFromTheMeasuredPose) {
  BringUp(WbcTargetConfig());
  const rtc::ControllerOutput out = Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  ExpectServoTargetFromMeasurement(out);
}

// The QP's reference stays where it was latched; the wbc target is the QP's own
// joint state, so it starts from where the knee is, not from the latch.
TEST_F(LocomotionControllerTest, TheWbcTargetFollowsTheRobotWhileTheReferenceStaysLatched) {
  BringUp(WbcTargetConfig());
  Tick();
  const double q0 = state_.devices[kBody].positions[3];
  state_.devices[kBody].positions[3] += 0.05;  // the knee sags
  const auto before = SnapshotServoTarget();
  const rtc::ControllerOutput out = Tick();
  EXPECT_EQ(ctrl_->Reference().q_des(7 + 3), q0);  // the reference does not follow
  ExpectServoTargetStep(before, out);
  EXPECT_GT(out.devices[kBody].commands[3], q0 + 0.05 - 1e-3);
}

// τ > 0: the target keeps exp(−dt/τ) of its gap to the measurement — a sag the
// QP did not ask for is not taken over at once, so the servo resists it.
TEST_F(LocomotionControllerTest, ALongerWbcTargetTimeConstantKeepsPartOfTheGap) {
  BringUp(WbcTargetConfig(0.05));
  Tick();
  const double q0 = state_.devices[kBody].positions[3];
  state_.devices[kBody].positions[3] += 0.05;  // the knee sags
  const auto before = SnapshotServoTarget();
  const rtc::ControllerOutput out = Tick();
  ExpectServoTargetStep(before, out);
  const double k = std::exp(-state_.dt / 0.05);
  // The kept share of the gap, up to the tick's own (small) motion.
  EXPECT_NEAR(out.devices[kBody].commands[3], q0 + 0.05 * (1.0 - k), 1e-3);
  EXPECT_LT(out.devices[kBody].commands[3], q0 + 0.05 - 1e-3);
}

// velocity_target — zero (shipped) sends the servo no velocity target; wbc sends
// the wbc target's velocity, so the servo's kd term is kd (v_t − v). A moving
// joint tells the two apart.
class LocomotionVelocityTargetTest : public LocomotionControllerTest {
 protected:
  double KneeVelocityTargetOnTheWire(const char* velocity_target) {
    YAML::Node cfg = WbcTargetConfig(0.05);
    cfg["pd_feedforward"]["velocity_target"] = velocity_target;
    BringUp(cfg);
    Tick();
    state_.devices[kBody].velocities[3] = 0.4;  // the knee moves
    const auto before = SnapshotServoTarget();
    const rtc::ControllerOutput out = Tick();
    EXPECT_EQ(LastMode(), Mode::kNominal);
    ExpectServoTargetStep(before, out);  // the wire's velocity, bit for bit
    return out.devices[kBody].pd_velocities[3];
  }
};

TEST_F(LocomotionVelocityTargetTest, ZeroSendsNone) {
  EXPECT_EQ(KneeVelocityTargetOnTheWire("zero"), 0.0);
}

TEST_F(LocomotionVelocityTargetTest, WbcSendsTheTargetsVelocity) {
  EXPECT_GT(std::abs(KneeVelocityTargetOnTheWire("wbc")), 1e-3);
}

// The target never leaves the joint's range; where it is clamped its velocity
// stops, so it does not keep pushing past the limit.
TEST_F(LocomotionControllerTest, TheWbcTargetIsClampedToTheJointRange) {
  BringUp(WbcTargetConfig());
  Tick();
  const double hi = ctrl_->ReducedModel().upperPositionLimit(7 + 3);
  state_.devices[kBody].positions[3] = hi - 1e-4;
  state_.devices[kBody].velocities[3] = 1.0;  // one tick of it passes the limit
  const rtc::ControllerOutput out = Tick();
  EXPECT_EQ(out.devices[kBody].commands[3], hi);
  EXPECT_EQ(ctrl_->ServoTargetVelocity()[3], 0.0);
}

// A tick without a valid state holds the target: the measurement it would be
// pulled toward is not this tick's.
TEST_F(LocomotionControllerTest, AStaleTickHoldsTheWbcTarget) {
  BringUp(WbcTargetConfig());
  Tick();
  const rtc::ControllerOutput held = Tick();
  const rtc::ControllerOutput out = StaleTick();
  ASSERT_EQ(LastMode(), Mode::kDegraded);
  for (std::size_t i = 0; i < 23; ++i) {
    EXPECT_EQ(out.devices[kBody].commands[i], held.devices[kBody].commands[i]) << i;
  }
}

// ── Degraded and fault ──────────────────────────────────────────────────────

TEST_F(LocomotionControllerTest, AShortSourceDropHoldsTheTorqueAndALongOneLatches) {
  BringUp();
  Tick();
  const Eigen::VectorXd tau = ctrl_->LastSolve()->tau;
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k < n; ++k) {
    const rtc::ControllerOutput out = StaleTick();
    ASSERT_EQ(LastMode(), Mode::kDegraded) << k;
    EXPECT_FALSE(ctrl_->HasLatchedFault()) << k;
    for (std::size_t i = 0; i < 23; ++i) {
      EXPECT_EQ(out.devices[kBody].feedforward[i], tau(static_cast<Eigen::Index>(i))) << i;
    }
  }
  for (std::size_t i = 0; i < 23; ++i) {
    state_.devices[kBody].velocities[i] = 0.1 * static_cast<double>(i) - 1.0;
  }
  const rtc::ControllerOutput out = StaleTick();
  EXPECT_EQ(LastMode(), Mode::kFault);
  EXPECT_TRUE(ctrl_->HasLatchedFault());
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kSource);
  ExpectDamping(out);
  // Latched: a good state does not release it on its own.
  ExpectDamping(Tick());
  EXPECT_EQ(LastMode(), Mode::kFault);
}

TEST_F(LocomotionControllerTest, TheResetServiceReleasesTheLatchAndReLatchesTheReference) {
  BringUp();
  Tick();
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k <= n; ++k) {
    StaleTick();
  }
  ASSERT_TRUE(ctrl_->HasLatchedFault());
  state_.devices[kBody].positions[0] += 0.02;  // the robot settled somewhere else
  ctrl_->ResetFault();
  const rtc::ControllerOutput out = Tick();
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_EQ(LastMode(), Mode::kNominal);
  EXPECT_EQ(ctrl_->Reference().q_des(7 + 0), state_.devices[kBody].positions[0]);
  ExpectServoTargetFromMeasurement(out);
}

TEST_F(LocomotionControllerTest, AResetWhileTheCauseStaysDoesNotCommandTheQp) {
  BringUp();
  Tick();
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k <= n; ++k) {
    StaleTick();
  }
  ASSERT_TRUE(ctrl_->HasLatchedFault());
  ctrl_->ResetFault();
  // Still no valid state: no reference to hold, so damping, never the QP.
  for (int k = 0; k < 3; ++k) {
    StaleTick();
    EXPECT_EQ(LastMode(), Mode::kWaiting) << k;
  }
}

TEST_F(LocomotionControllerTest, ActivationDropsALatchFromTheLastSession) {
  BringUp();
  Tick();
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k <= n; ++k) {
    StaleTick();
  }
  ASSERT_TRUE(ctrl_->HasLatchedFault());
  Deactivate();
  Activate();
  // The latch is the old session's; the first tick of this one starts over.
  Tick();
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_EQ(LastMode(), Mode::kNominal);
  EXPECT_EQ(ctrl_->LastDiag().tick_count, 1U);
}

// The rows the QP assembled, as the log records them: an anchor per contact
// in support (latched at the foot, so no error on that tick) and the joint box.
TEST_F(LocomotionControllerTest, TheDiagRecordsTheContactAnchorsAndTheJointBox) {
  BringUp();
  Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  const auto& d = ctrl_->LastDiag();
  const std::size_t nc = d.num_contacts;
  ASSERT_GE(nc, 2U);
  for (std::size_t i = 0; i < d.anchor_err.size(); ++i) {
    if (i < nc * 6) {
      EXPECT_LE(std::abs(d.anchor_err[i]), 1e-12) << "anchor_err " << i;
      EXPECT_TRUE(std::isfinite(d.anchor_acc[i])) << "anchor_acc " << i;
    } else {
      EXPECT_TRUE(std::isnan(d.anchor_err[i])) << "anchor_err " << i;
      EXPECT_TRUE(std::isnan(d.anchor_acc[i])) << "anchor_acc " << i;
    }
  }
  EXPECT_GT(d.jbox_width_min, 0.0);
  EXPECT_GE(d.jbox_width_joint, 0);
  EXPECT_EQ(d.jbox_inverted, 0);
  EXPECT_EQ(d.jbox_cut, 0);
  // The shipped rows have viability bounds (none of them reached, no joint
  // past one, standing) and soft roll / pitch rows: a residual per contact in
  // support, none past them.
  EXPECT_EQ(d.jbox_viab, 0);
  EXPECT_EQ(d.jbox_nonviable, 0);
  for (std::size_t c = 0; c < d.soft_res.size(); ++c) {
    if (c < nc) {
      EXPECT_TRUE(std::isfinite(d.soft_res[c])) << "soft_res " << c;
      EXPECT_GE(d.soft_res[c], 0.0) << "soft_res " << c;
    } else {
      EXPECT_TRUE(std::isnan(d.soft_res[c])) << "soft_res " << c;
    }
  }
  // A tick the QP does not run on has no rows.
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k <= n + 1; ++k) {
    StaleTick();
  }
  ASSERT_TRUE(ctrl_->HasLatchedFault());
  const auto& f = ctrl_->LastDiag();
  EXPECT_TRUE(std::isnan(f.anchor_err[0]));
  EXPECT_TRUE(std::isnan(f.jbox_width_min));
  EXPECT_EQ(f.jbox_width_joint, -1);
  EXPECT_EQ(f.jbox_inverted, -1);
  EXPECT_EQ(f.jbox_cut, -1);
}

// Hard contact rows and the one-tick joint box (the keys' absence), as the
// log records them: no soft residual and no viability count.
TEST_F(LocomotionControllerTest, TheDiagRecordsNoSoftResidualOrViabilityWithoutTheKeys) {
  YAML::Node cfg = ShippedConfig();
  YAML::Node qp = cfg["whole_body_qp"];
  qp["constraints"]["contact"].remove("soft_axes");
  qp["tasks"].remove("contact_soft");
  qp["constraints"]["joint_limit"].remove("viability_acceleration");
  BringUp(cfg);
  Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.jbox_viab, -1);
  EXPECT_EQ(d.jbox_nonviable, -1);
  for (const double r : d.soft_res) {
    EXPECT_TRUE(std::isnan(r));
  }
}

TEST_F(LocomotionControllerTest, ActivationWithTheCauseStillThereWaitsOnDamping) {
  BringUp();
  Tick();
  const int n = cfg_["fault"]["max_source_bad_ticks"].as<int>();
  for (int k = 0; k <= n; ++k) {
    StaleTick();
  }
  Deactivate();
  Activate();
  const rtc::ControllerOutput out = StaleTick();
  EXPECT_EQ(LastMode(), Mode::kWaiting);
  ExpectDamping(out);
}

// ── E-STOP ──────────────────────────────────────────────────────────────────

TEST_F(LocomotionControllerTest, EstopDampsAndTheClearReLatchesFromWhereTheRobotIs) {
  BringUp();
  Tick();
  ctrl_->TriggerEstop();
  ExpectDamping(Tick());
  state_.devices[kBody].positions[2] += 0.03;
  ctrl_->ClearEstop();
  const rtc::ControllerOutput out = Tick();
  EXPECT_EQ(LastMode(), Mode::kNominal);
  EXPECT_EQ(ctrl_->Reference().q_des(7 + 2), state_.devices[kBody].positions[2]);
  ExpectServoTargetFromMeasurement(out);
}

// ── Refusals ────────────────────────────────────────────────────────────────

TEST(LocomotionControllerConfig, RefusesEachMalformedRuntimeSection) {
  const auto refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    ExpectRefused(ShippedConfig(), spoil, what);
  };
  refused([](YAML::Node& c) { c["command_type"] = "torque"; }, "torque");
  refused([](YAML::Node& c) { c["pd_feedforward"]["kp"][0] = -1.0; }, "negative kp");
  refused([](YAML::Node& c) { c["pd_feedforward"]["kd"][1] = ".nan"; }, "NaN kd");
  refused([](YAML::Node& c) { c["pd_feedforward"].remove("kd"); }, "missing kd");
  refused([](YAML::Node& c) { c["pd_feedforward"]["extra"] = 1; }, "unknown key");
  refused([](YAML::Node& c) { c["pd_feedforward"].remove("target"); }, "missing target");
  refused([](YAML::Node& c) { c["pd_feedforward"]["target"] = "measured"; }, "unknown target");
  refused([](YAML::Node& c) { c["pd_feedforward"].remove("velocity_target"); },
          "missing velocity_target");
  refused([](YAML::Node& c) { c["pd_feedforward"]["velocity_target"] = "plan"; },
          "unknown velocity_target");
  refused(
      [](YAML::Node& c) {
        c["pd_feedforward"]["target"] = "plan";
        c["pd_feedforward"]["velocity_target"] = "wbc";
      },
      "the wbc velocity target without the wbc target");
  refused([](YAML::Node& c) { c["pd_feedforward"].remove("target_time_constant_s"); },
          "missing target_time_constant_s");
  refused([](YAML::Node& c) { c["pd_feedforward"]["target_time_constant_s"] = -0.01; },
          "negative target_time_constant_s");
  refused([](YAML::Node& c) { c["pd_feedforward"]["target_time_constant_s"] = ".inf"; },
          "infinite target_time_constant_s");
  refused([](YAML::Node& c) { c["fault"]["max_source_bad_ticks"] = 0; }, "zero bad ticks");
  refused([](YAML::Node& c) { c["pd_feedforward"]["start_hold"]["kp"][0] = 200.0; },
          "start_hold is not a key: one gain set");
  refused([](YAML::Node& c) { c["fault"].remove("damping_kd"); }, "missing damping");
  refused([](YAML::Node& c) { c["estimator"]["source"] = "imu"; }, "estimator source");
  refused([](YAML::Node& c) { c.remove("whole_body_qp"); }, "no whole_body_qp");
  EXPECT_NO_THROW(static_cast<void>(ParseLocomotionControllerConfig(ShippedConfig())));
}

TEST_F(LocomotionControllerTest, RefusesTopicsOutOfDeviceOrderAndGainsOfTheWrongLength) {
  {
    YAML::Node cfg = YAML::Clone(ShippedConfig());
    YAML::Node topics;
    topics["p1b"] = YAML::Clone(cfg["topics"]["p1b"]);
    topics["g1"] = YAML::Clone(cfg["topics"]["g1"]);
    cfg["topics"] = topics;
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_order");
    LocomotionController ctrl("");
    ctrl.SetSystemModelConfig(fx::ShippedModelConfig(kProfile));
    ctrl.SetSharedModelBuilder(fx::ShippedModelBuilder(kProfile));
    ctrl.SetControlRate(fx::kShippedProfileControlRateHz);
    EXPECT_NE(ctrl.PreConfigure(node, cfg), CallbackReturn::SUCCESS);
  }
  {
    YAML::Node cfg = YAML::Clone(ShippedConfig());
    cfg["pd_feedforward"]["kp"].push_back(10.0);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_len");
    LocomotionController ctrl("");
    ctrl.SetSystemModelConfig(fx::ShippedModelConfig(kProfile));
    ctrl.SetSharedModelBuilder(fx::ShippedModelBuilder(kProfile));
    ctrl.SetControlRate(fx::kShippedProfileControlRateHz);
    ASSERT_EQ(ctrl.PreConfigure(node, cfg), CallbackReturn::SUCCESS);
    ctrl.SetDeviceNameConfigs(ShippedDevices(cfg));
    EXPECT_EQ(ctrl.on_configure(rclcpp_lifecycle::State{}, node, cfg), CallbackReturn::FAILURE);
    EXPECT_NE(ctrl.ConfigError().find("one gain per body joint"), std::string::npos)
        << ctrl.ConfigError();
  }
}

// The IMU sites are read by position, so the list the manager hands over from
// the body backend (cm_imu_site_names.<group>) has to be model.imu.sites in
// order. A node that carries no such list (no manager built it) gives nothing
// to compare — every other test in this file configures that way.
TEST_F(LocomotionControllerTest, RefusesAnImuSiteOrderThatIsNotTheBackends) {
  const YAML::Node shipped = ShippedConfig();
  const auto group = shipped["model"]["body_group"].as<std::string>();
  const auto sites = shipped["model"]["imu"]["sites"].as<std::vector<std::string>>();
  ASSERT_GE(sites.size(), 2U) << "the swap below needs two sites";
  const std::string name = rtc::CmImuSiteNamesParam(group);
  int n = 0;
  const auto configure = [&](const rclcpp::ParameterValue& backend_sites, std::string* why) {
    YAML::Node cfg = YAML::Clone(shipped);
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        "test_loco_imu_sites_" + std::to_string(n++), "", opts);
    node->declare_parameter(name, backend_sites);
    auto ctrl = MakeController();
    EXPECT_EQ(ctrl->PreConfigure(node, cfg), CallbackReturn::SUCCESS);
    ctrl->SetDeviceNameConfigs(ShippedDevices(cfg));
    const auto ret = ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg);
    *why = ctrl->ConfigError();
    return ret;
  };
  std::string why;
  EXPECT_EQ(configure(rclcpp::ParameterValue(sites), &why), CallbackReturn::SUCCESS) << why;

  std::vector<std::string> swapped = sites;
  std::swap(swapped[0], swapped[1]);
  EXPECT_EQ(configure(rclcpp::ParameterValue(swapped), &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("model.imu.sites"), std::string::npos) << why;
  EXPECT_NE(why.find("[" + swapped[0] + ", " + swapped[1]), std::string::npos) << why;

  // A site more or fewer than the backend's is a mismatch too.
  EXPECT_EQ(configure(rclcpp::ParameterValue(std::vector<std::string>{sites[0]}), &why),
            CallbackReturn::FAILURE);
  EXPECT_NE(why.find("model.imu.sites"), std::string::npos) << why;

  // Not a string array: not the manager's fact, nothing to compare.
  EXPECT_EQ(configure(rclcpp::ParameterValue(std::string("pelvis")), &why), CallbackReturn::SUCCESS)
      << why;
}

// ── The hand hold's feedforward (#1289) ────────────────────────────────────

class LocomotionHandFeedforwardTest : public LocomotionControllerTest {
 protected:
  // The hand bent off its seed, the base tilted (the pose guard refuses only
  // the latch, not the hand's gravity), standing otherwise.
  void BringUpTilted() {
    BringUp();
    auto& hand = state_.devices[kHand];
    for (int c = 0; c < hand.num_channels; ++c) {
      hand.positions[static_cast<std::size_t>(c)] = 0.05 + 0.03 * static_cast<double>(c % 3);
    }
    const Eigen::Quaterniond tilt(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX()) *
                                  Eigen::AngleAxisd(-0.15, Eigen::Vector3d::UnitY()));
    auto& pose = state_.devices[kBody].base_pose;
    pose[3] = tilt.x();
    pose[4] = tilt.y();
    pose[5] = tilt.z();
    pose[6] = tilt.w();
  }

  // Ticks until the hand is in pd_feedforward, then until its projection has
  // converged; false when it never switches.
  bool SettleHand() {
    for (int k = 0; k < 200; ++k) {
      last_out_ = Tick();
      if (last_out_.devices[kHand].command_type == rtc::CommandType::kPdFeedforward) {
        TickFor(50);
        return true;
      }
    }
    return false;
  }

  // gain × the oracle's gravity of each hand channel, clamped to max_torque.
  [[nodiscard]] std::vector<double> ExpectedFeedforward(double gain) const {
    const auto& body_names = devices_.at("g1").joint_state_names;
    const auto& hand_names = devices_.at("p1b").joint_state_names;
    std::map<std::string, double> q;
    for (std::size_t c = 0; c < body_names.size(); ++c) {
      q[body_names[c]] = state_.devices[kBody].positions[c];
    }
    for (std::size_t c = 0; c < hand_names.size(); ++c) {
      q[hand_names[c]] = state_.devices[kHand].positions[c];
    }
    const auto& b = state_.devices[kBody].base_pose;
    const fx::RootPose root{b[0], b[1], b[2], b[3], b[4], b[5], b[6]};
    const auto g =
        fx::GravityByPotentialGradient(*fx::ShippedModelBuilder(kProfile), root, q, hand_names);
    const auto& lim = devices_.at("p1b").joint_limits->max_torque;
    std::vector<double> out;
    out.reserve(hand_names.size());
    for (std::size_t c = 0; c < hand_names.size(); ++c) {
      out.push_back(std::clamp(gain * g.at(hand_names[c]), -lim[c], lim[c]));
    }
    return out;
  }

  void ExpectHandFeedforward(const rtc::ControllerOutput& out, double gain) const {
    const auto& hand = out.devices[kHand];
    ASSERT_EQ(hand.command_type, rtc::CommandType::kPdFeedforward);
    EXPECT_FALSE(hand.has_pd_gains) << "the hand stays on its own servo";
    const auto expected = ExpectedFeedforward(gain);
    ASSERT_EQ(hand.num_channels, static_cast<int>(expected.size()));
    double largest = 0.0;
    for (std::size_t c = 0; c < expected.size(); ++c) {
      EXPECT_NEAR(hand.feedforward[c], expected[c], 1e-4) << c;
      largest = std::max(largest, std::abs(expected[c]));
    }
    EXPECT_GT(largest, 1e-3) << "a gravity this small cannot tell the cases apart";
  }
};

// The hold: pd_feedforward on the hand's own servo, the feedforward its
// loop-consistent gravity at the measured (tilted) base, the target the hold.
TEST_F(LocomotionHandFeedforwardTest, TheHandIsHeldOnItsGravityAtTheMeasuredBase) {
  BringUpTilted();
  ASSERT_TRUE(SettleHand()) << "the hand never left the kPosition hold";
  ExpectHandFeedforward(last_out_, cfg_["hand_feedforward"]["gravity_gain"].as<double>());
  const auto& hand = last_out_.devices[kHand];
  const std::array<double, rtc::kMaxDeviceChannels> hold = hand.commands;
  for (int c = 0; c < hand.num_channels; ++c) {
    EXPECT_EQ(hand.commands[static_cast<std::size_t>(c)], hold[static_cast<std::size_t>(c)]);
  }
  EXPECT_EQ(ctrl_->LastDiag().hand_ff_mask, 1U);
  EXPECT_EQ(ctrl_->LastDiag().hand_gravity_age, 0U);
  EXPECT_GT(ctrl_->LastDiag().hand_ff_max_abs, 0.0);
}

// The gain scales the feedforward; the clamp is the roster's max_torque.
TEST_F(LocomotionHandFeedforwardTest, TheGainScalesItAndMaxTorqueClampsIt) {
  YAML::Node cfg = YAML::Clone(ShippedConfig());
  cfg["hand_feedforward"]["gravity_gain"] = 0.5;
  auto devices = ShippedDevices(cfg);
  devices.at("p1b").joint_limits->max_torque.assign(devices.at("p1b").joint_state_names.size(),
                                                    1e-3);
  ConfigureWithDevices(cfg, devices);
  Activate();
  MakeStanding();
  auto& hand = state_.devices[kHand];
  for (int c = 0; c < hand.num_channels; ++c) {
    hand.positions[static_cast<std::size_t>(c)] = 0.05 + 0.03 * static_cast<double>(c % 3);
  }
  ASSERT_TRUE(SettleHand());
  const auto& out = last_out_.devices[kHand];
  const auto expected = ExpectedFeedforward(0.5);
  bool clamped = false;
  for (std::size_t c = 0; c < expected.size(); ++c) {
    EXPECT_NEAR(out.feedforward[c], expected[c], 1e-4) << c;
    EXPECT_LE(std::abs(out.feedforward[c]), 1e-3) << c;
    clamped = clamped || std::abs(expected[c]) == 1e-3;
  }
  EXPECT_TRUE(clamped) << "the bound never bit — the case tests nothing";
}

// Once on its gravity a hand stays in pd_feedforward through an E-STOP edge
// and a fault reset (each switch would move the simulator's lift on and off);
// a new activation starts it in the kPosition hold again until its gravity is
// evaluated — here held off by a hand far from where the projection is.
TEST_F(LocomotionHandFeedforwardTest, OnlyANewActivationReturnsTheHandToPosition) {
  BringUpTilted();
  ASSERT_TRUE(SettleHand());
  ctrl_->TriggerEstop();
  for (int k = 0; k < 5; ++k) {
    EXPECT_EQ(Tick().devices[kHand].command_type, rtc::CommandType::kPdFeedforward) << k;
  }
  ctrl_->ClearEstop();
  for (int k = 0; k < 5; ++k) {
    EXPECT_EQ(Tick().devices[kHand].command_type, rtc::CommandType::kPdFeedforward) << k;
  }
  ctrl_->ResetFault();
  EXPECT_EQ(Tick().devices[kHand].command_type, rtc::CommandType::kPdFeedforward);

  Deactivate();
  Activate();
  auto& hand = state_.devices[kHand];
  for (int c = 0; c < hand.num_channels; ++c) {
    hand.positions[static_cast<std::size_t>(c)] += 0.3;  // past one tick's seed increment
  }
  EXPECT_EQ(Tick().devices[kHand].command_type, rtc::CommandType::kPosition)
      << "the projection walks in: no gravity yet this session";
  EXPECT_EQ(ctrl_->LastDiag().hand_ff_mask, 0U);
  ASSERT_TRUE(SettleHand());
  ExpectHandFeedforward(last_out_, cfg_["hand_feedforward"]["gravity_gain"].as<double>());
}

// A tick that cannot evaluate the gravity keeps the last one: a jump the
// projection walks into holds the feedforward, and so does a stale body lane.
TEST_F(LocomotionHandFeedforwardTest, ATickWithoutGravityKeepsTheLastFeedforward) {
  BringUpTilted();
  ASSERT_TRUE(SettleHand());
  const auto before = last_out_.devices[kHand].feedforward;
  const int nc = last_out_.devices[kHand].num_channels;
  auto& hand = state_.devices[kHand];
  for (int c = 0; c < nc; ++c) {
    hand.positions[static_cast<std::size_t>(c)] += 0.3;
  }
  const auto held = Tick();
  ASSERT_EQ(held.devices[kHand].command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_GT(ctrl_->LastDiag().hand_gravity_held, 0U);
  EXPECT_EQ(ctrl_->LastDiag().hand_gravity_age, 1U);
  for (int c = 0; c < nc; ++c) {
    EXPECT_EQ(held.devices[kHand].feedforward[static_cast<std::size_t>(c)],
              before[static_cast<std::size_t>(c)])
        << c;
  }
  const auto stale = StaleTick();
  EXPECT_EQ(stale.devices[kHand].command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_EQ(ctrl_->LastDiag().hand_gravity_age, 2U);
}

// gravity_gain 0: no model — pd_feedforward with no feedforward from the
// first readable tick (the diagnostic arm of the hand's own servo).
TEST_F(LocomotionHandFeedforwardTest, AZeroGainSendsPdFeedforwardWithNone) {
  YAML::Node cfg = YAML::Clone(ShippedConfig());
  cfg["hand_feedforward"]["gravity_gain"] = 0.0;
  BringUp(cfg);
  const auto out = Tick();
  const auto& hand = out.devices[kHand];
  ASSERT_EQ(hand.command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_FALSE(hand.has_pd_gains);
  for (int c = 0; c < hand.num_channels; ++c) {
    EXPECT_EQ(hand.feedforward[static_cast<std::size_t>(c)], 0.0) << c;
  }
  EXPECT_EQ(ctrl_->LastDiag().hand_ff_mask, 0U);
}

TEST_F(LocomotionHandFeedforwardTest, RefusesAGainOutOfRangeAndAHandWithoutMaxTorque) {
  const YAML::Node base = ShippedConfig();
  ExpectRefused(base, [](YAML::Node& c) { c.remove("hand_feedforward"); }, "missing section");
  ExpectRefused(
      base, [](YAML::Node& c) { c["hand_feedforward"].remove("gravity_gain"); }, "missing gain");
  ExpectRefused(base, [](YAML::Node& c) { c["hand_feedforward"]["extra"] = 1.0; }, "unknown key");
  ExpectRefused(
      base, [](YAML::Node& c) { c["hand_feedforward"]["gravity_gain"] = -0.1; }, "negative");
  ExpectRefused(
      base, [](YAML::Node& c) { c["hand_feedforward"]["gravity_gain"] = 2.01; }, "above 2");
  ExpectRefused(base, [](YAML::Node& c) { c["hand_feedforward"]["gravity_gain"] = ".nan"; }, "NaN");
  {
    YAML::Node cfg = YAML::Clone(base);
    cfg["hand_feedforward"]["gravity_gain"] = 2.0;  // the top of the range: accepted
    EXPECT_NO_THROW(static_cast<void>(ParseLocomotionControllerConfig(cfg)));
  }
  auto configure = [&](const YAML::Node& cfg, std::vector<double> max_torque, std::string* why) {
    auto devices = ShippedDevices(cfg);
    devices.at("p1b").joint_limits->max_torque = std::move(max_torque);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_hand_ff");
    LocomotionController ctrl("");
    ctrl.SetSystemModelConfig(fx::ShippedModelConfig(kProfile));
    ctrl.SetSharedModelBuilder(fx::ShippedModelBuilder(kProfile));
    ctrl.SetControlRate(fx::kShippedProfileControlRateHz);
    EXPECT_EQ(ctrl.PreConfigure(node, cfg), CallbackReturn::SUCCESS);
    ctrl.SetDeviceNameConfigs(devices);
    const auto r = ctrl.on_configure(rclcpp_lifecycle::State{}, node, cfg);
    *why = ctrl.ConfigError();
    return r;
  };
  const auto n = ShippedDevices(base).at("p1b").joint_state_names.size();
  std::string why;
  EXPECT_EQ(configure(base, {}, &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("p1b.joint_limits.max_torque"), std::string::npos) << why;
  std::vector<double> bad(n, 1.0);
  bad[2] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(configure(base, bad, &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("max_torque[2]"), std::string::npos) << why;
  // Without a gravity gain the bound is not read.
  YAML::Node zero = YAML::Clone(base);
  zero["hand_feedforward"]["gravity_gain"] = 0.0;
  EXPECT_EQ(configure(zero, {}, &why), CallbackReturn::SUCCESS) << why;
}

// Every profile that ships the YAML loads it; the gain lists match the body roster.
TEST(LocomotionControllerConfig, EveryProfileThatShipsTheYamlLoadsIt) {
  for (const char* profile : {"g1_loco", "b7_loco"}) {
    SCOPED_TRACE(profile);
    const YAML::Node cfg = fx::ShippedControllerNode(profile, kKey);
    LocomotionControllerConfig parsed;
    ASSERT_NO_THROW(parsed = ParseLocomotionControllerConfig(cfg));
    const auto devices = fx::ShippedSimConfigs(profile, cfg);
    const auto& roster = devices.at(parsed.model.body_group).joint_state_names;
    EXPECT_EQ(parsed.pd_kp.size(), roster.size());
    EXPECT_EQ(parsed.pd_kd.size(), roster.size());
    EXPECT_EQ(parsed.damping_kd.size(), roster.size());
    ASSERT_EQ(cfg["topics"].size(), 1 + parsed.model.hand_groups.size());
    // A hand gravity feedforward needs every hand roster's max_torque (the
    // profile without an in-repo model, b7_loco, is checked only here).
    EXPECT_GT(parsed.hand_gravity_gain, 0.0);
    for (const auto& group : parsed.model.hand_groups) {
      const auto& dev = devices.at(group);
      ASSERT_TRUE(dev.joint_limits.has_value()) << group;
      ASSERT_EQ(dev.joint_limits->max_torque.size(), dev.joint_state_names.size()) << group;
      for (const double lim : dev.joint_limits->max_torque) {
        EXPECT_TRUE(std::isfinite(lim) && lim > 0.0) << group;
      }
    }
  }
}

}  // namespace
