// locomotion_controller with its MPC (mpc.enabled): the reference sources
// (idle → stand on a usable plan, back to idle or the plan-loss fault when the
// plan is lost), the plausibility check, the contact mask, the state stream's
// restarts (reset, E-STOP, activation), the thread's lifetime, the hand hold,
// the layout-profile refusal, and the `mpc:` schema. The plans come from a stub
// handler on the real MPC thread (one producer, as in the run); one smoke test
// runs the installed MPC itself.
#include "integrated_bringup/controllers/locomotion/pose_guard.hpp"
#include "locomotion_mpc_stub.hpp"
#include "rtc_controllers/testing/bit_compare.hpp"

#include <geometry_msgs/msg/twist.hpp>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/centroidal-derivatives.hpp>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#pragma GCC diagnostic pop
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace loco_rig;  // NOLINT(google-build-using-namespace) — the shared rig
using integrated_bringup::LocomotionControllerTestAccess;
using integrated_bringup::LocomotionDiagLogPod;
using Source = LocomotionController::ReferenceSource;
using namespace std::chrono_literals;

class LocomotionMpcTest : public LocomotionControllerTest {
 protected:
  // The rig's bring-up with the MPC on and the stub's thread spawned before
  // the activation (which then only resumes it).
  void BringUpWithStub(YAML::Node cfg = MpcConfig()) {
    Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_mpc");
    ASSERT_TRUE(ctrl_->MpcEnabled());
    stub_ = SpawnStandingStub(*ctrl_);
    ASSERT_NE(stub_, nullptr);
    Activate();
    MakeStanding();
  }

  bool Standing() { return ctrl_->Source() == Source::kStand; }

  /// The base height over the soles MakeStanding stands the rig at — what the
  /// shipped profile's `mpc.activation_height: measured` puts the command at.
  double StandHeight() const { return HeightOverSoles(); }

  void ReachStand() {
    ASSERT_TRUE(TickUntil([this] { return Standing(); })) << SourceName();
  }

  std::string SourceName() const {
    std::string s = "source " + std::to_string(static_cast<int>(ctrl_->Source())) + ", plan " +
                    std::to_string(ctrl_->LastDiag().plan_id) + ", rejects " +
                    std::to_string(ctrl_->LastDiag().plausibility_rejects);
    const auto& m = ctrl_->MpcManager();
    s += ", received " + std::to_string(m.HasEverReceivedSolution()) +
         ", refused epoch/state/age/dim " + std::to_string(m.EpochRejections()) + "/" +
         std::to_string(m.StateEpochRejections()) + "/" + std::to_string(m.PolicyAgeRejections()) +
         "/" + std::to_string(m.DimensionRejections());
    if (const auto* t = dynamic_cast<const rtc::mpc::HandlerMPCThread*>(ctrl_->MpcThread())) {
      s += ", solves " + std::to_string(t->TotalSolves()) + " failed " +
           std::to_string(t->FailedSolves()) + " (last " + std::to_string(t->LastSolveErrorCode()) +
           ") withheld " + std::to_string(t->WithheldCount()) + " cold withheld " +
           std::to_string(t->ColdWithheldCount()) + " deadline " +
           std::to_string(t->DeadlineMissCount());
    }
    return s;
  }

  StandingStub* stub_{nullptr};
};

// ── The reference sources ────────────────────────────────────────────────────

TEST_F(LocomotionMpcTest, AConvergedStandingPlanIsFollowedBlockForBlock) {
  BringUpWithStub();
  ReachStand();
  const auto& ref = ctrl_->Reference();
  const auto& plan = ctrl_->LastPlanSample();
  ASSERT_TRUE(plan.valid);
  ASSERT_EQ(plan.nq, ref.q_des.size());
  for (Eigen::Index i = 0; i < ref.q_des.size(); ++i) {
    EXPECT_EQ(ref.q_des(i), plan.q_ref[static_cast<std::size_t>(i)]) << i;
  }
  for (Eigen::Index i = 0; i < ref.v_des.size(); ++i) {
    EXPECT_EQ(ref.v_des(i), plan.v_ref[static_cast<std::size_t>(i)]) << i;
    EXPECT_EQ(ref.a_des(i), plan.a_ref[static_cast<std::size_t>(i)]) << i;  // the stub: no gain
  }
  for (Eigen::Index i = 0; i < ref.lambda_des.size(); ++i) {
    EXPECT_EQ(ref.lambda_des(i), plan.wrench_ref[static_cast<std::size_t>(i)]) << i;
  }
  EXPECT_EQ(LastMode(), Mode::kNominal);
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.ref_source, static_cast<std::uint8_t>(Source::kStand));
  EXPECT_EQ(d.plan_id, plan.plan_id);
  EXPECT_TRUE(d.mpc_converged);
  EXPECT_EQ(d.mpc_solve_us, 1.234);
  EXPECT_GE(d.policy_age_us, 0.0);
  EXPECT_EQ(d.contact_mask, 0b11U);
  // The body's position target is the QP's own state, carried on from the
  // tick before (header, "The servo target") — not the plan's pose.
  const auto before = SnapshotServoTarget();
  last_out_ = Tick();
  ExpectServoTargetStep(before, last_out_);
}

// One budget for every solve: a published plan that did not converge is still a
// usable plan, so idle -> stand needs only the plan and its contacts.
TEST_F(LocomotionMpcTest, AnUnconvergedPublishedPlanIsStoodOn) {
  BringUpWithStub();
  stub_->converged = false;
  ReachStand();
  EXPECT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
  EXPECT_FALSE(ctrl_->LastDiag().mpc_converged);
  EXPECT_EQ(LastMode(), Mode::kNominal);
}

TEST_F(LocomotionMpcTest, AnUnconvergedOnlinePlanKeepsTheStand) {
  BringUpWithStub();
  ReachStand();
  stub_->converged = false;
  const auto latched_before = ctrl_->LastDiag().fault_count;
  TickFor(150);
  EXPECT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
  EXPECT_FALSE(ctrl_->LastDiag().mpc_converged);
  EXPECT_EQ(ctrl_->LastDiag().fault_count, latched_before);
}

// A plan that is finite but unusable as data is never followed: idle,
// re-latched, counted — and it is not a fault.
TEST_F(LocomotionMpcTest, AnImplausiblePlanFallsBackToIdleWithoutAFault) {
  const std::pair<const char*, std::function<void(StandingStub&)>> spoils[] = {
      {"joint far from the measurement", [](StandingStub& s) { s.joint_offset = 1e3; }},
      {"zero quaternion", [](StandingStub& s) { s.zero_quaternion = true; }},
      {"a contact the model does not have", [](StandingStub& s) { s.mask = 0b111U; }},
      {"no support at all", [](StandingStub& s) { s.mask = 0U; }},
  };
  for (const auto& [what, spoil] : spoils) {
    SCOPED_TRACE(what);
    BringUpWithStub();
    ReachStand();
    const auto rejects = ctrl_->LastDiag().plausibility_rejects;
    spoil(*stub_);
    ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kIdle; })) << SourceName();
    EXPECT_GT(ctrl_->LastDiag().plausibility_rejects, rejects);
    EXPECT_FALSE(ctrl_->HasLatchedFault());
    EXPECT_EQ(LastMode(), Mode::kNominal);
    TickFor(30);
    EXPECT_EQ(ctrl_->Source(), Source::kIdle) << "an implausible plan stays refused";
    // The re-latched pose is the measured one.
    const auto pose = StandPose();
    for (std::size_t j = 0; j < pose.size(); ++j) {
      EXPECT_NEAR(ctrl_->Reference().q_des(7 + static_cast<Eigen::Index>(j)), pose[j], 1e-12) << j;
    }
    ctrl_.reset();
  }
}

// What a plan asks for is not judged (Plausible): its base pose, height and
// speed and the size of its contact forces refuse nothing.
TEST_F(LocomotionMpcTest, APlanIsNotRefusedForWhatItAsksFor) {
  BringUpWithStub();
  ReachStand();
  const rtc::mpc::WbcReference good = ctrl_->LastPlanSample();
  ASSERT_TRUE(good.valid);
  const auto check = [this](const rtc::mpc::WbcReference& r) {
    return static_cast<int>(LocomotionControllerTestAccess::Check(*ctrl_, r, nullptr));
  };
  ASSERT_EQ(check(good), 0);
  rtc::mpc::WbcReference r = good;
  r.q_ref[3] = std::sin(0.5);  // the base rolled 1 rad from the measured one
  r.q_ref[4] = r.q_ref[5] = 0.0;
  r.q_ref[6] = std::cos(0.5);
  EXPECT_EQ(check(r), 0) << "base orientation";
  r = good;
  r.q_ref[2] += 0.5;
  EXPECT_EQ(check(r), 0) << "base height";
  r = good;
  r.v_ref[0] = 10.0;
  EXPECT_EQ(check(r), 0) << "base speed";
  for (const double scale : {0.0, 0.05, 10.0}) {
    r = good;
    for (auto& w : r.wrench_ref) {
      w *= scale;
    }
    EXPECT_EQ(check(r), 0) << "contact forces x " << scale;
  }
  r = good;
  r.wrench_ref[2] = -200.0;
  EXPECT_EQ(check(r), 0) << "a pulling contact";
}

// A contact pushes: a normal force the plan has pulling is followed as zero,
// and the plan is followed.
TEST_F(LocomotionMpcTest, APullingNormalForceIsFollowedAsZero) {
  BringUpWithStub();
  ReachStand();
  const auto rejects = ctrl_->LastDiag().plausibility_rejects;
  stub_->pull = 1e4;  // more than the sole carries
  ASSERT_TRUE(TickUntil([this] { return ctrl_->LastPlanSample().wrench_ref[2] < 0.0; }))
      << "the stub's plan pulls on the first contact";
  const auto& plan = ctrl_->LastPlanSample();
  const auto& ref = ctrl_->Reference();
  EXPECT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
  EXPECT_EQ(ctrl_->LastDiag().plausibility_rejects, rejects);
  EXPECT_EQ(ref.lambda_des(2), 0.0);
  EXPECT_EQ(ref.lambda_des(8), plan.wrench_ref[8]) << "the pushing contact is the plan's";
  EXPECT_EQ(ref.lambda_des(0), plan.wrench_ref[0]);
}

// A plan's joint accelerations are not judged (Plausible): a plan whose joint
// rate flips sign each node — far past any joint's acceleration rating — is
// followed, not refused.
TEST_F(LocomotionMpcTest, APlanWithLargeJointAccelerationsIsFollowed) {
  BringUpWithStub();
  ReachStand();
  const auto rejects = ctrl_->LastDiag().plausibility_rejects;
  stub_->joint_rate = 30.0;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->LastDiag().sample.a_joint_max > 1e3; }))
      << "the stub's plan carries the large acceleration";
  const auto followed = ctrl_->LastDiag().plan_id;
  // Later plans, each with the same acceleration, are taken in turn.
  ASSERT_TRUE(TickUntil([&] { return ctrl_->LastDiag().plan_id > followed; })) << SourceName();
  EXPECT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
  EXPECT_EQ(ctrl_->LastDiag().plausibility_rejects, rejects);
  EXPECT_FALSE(ctrl_->HasLatchedFault());
}

// ── A fresh plan refused in stand / walk ────────────────────────────────────

// joint_gap: refuse is stated here (g1_loco ships saturate): a far joint is what
// makes these tests' plan a refused one.
class LocomotionMpcHoldTest : public LocomotionMpcTest {
 protected:
  static YAML::Node RefusingConfig() {
    YAML::Node cfg = MpcConfig();
    cfg["mpc"]["sanity"]["joint_gap"] = "refuse";
    return cfg;
  }

  // Standing on a plan with the stub closed: the held plan is the last one
  // taken and no other is in flight. The age bound is lifted so that the
  // test, not the clock, decides when the next plan comes.
  void StandOnAClosedStub(YAML::Node cfg = RefusingConfig()) {
    cfg["mpc"]["max_policy_age_s"] = 0.0;  // the horizon bound still applies
    BringUpWithStub(cfg);
    ReachStand();
    stub_->gate = 0;
    TickFor(60);  // a solve in flight lands and is taken
    const auto published = ctrl_->MpcManager().GetSolveStats().count;
    TickFor(30);
    ASSERT_EQ(ctrl_->MpcManager().GetSolveStats().count, published) << "the stub is closed";
    ASSERT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
    held_ = ctrl_->LastDiag().plan_id;
    ASSERT_NE(held_, 0U);
  }

  // Let one solve through and wait until its plan is published (the
  // manager counts a publish after the buffer write); the next tick takes it.
  // The solve is the one parked at the gate; with none parked (the RT tick
  // requests solves on its grid only), tick until a grid tick requests one.
  void ReleaseOnePlan() {
    const auto published = ctrl_->MpcManager().GetSolveStats().count;
    stub_->gate = 1;
    const auto parked = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    while (stub_->gate.load() != 0 && std::chrono::steady_clock::now() < parked) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    for (std::int64_t i = 0; stub_->gate.load() != 0 && i <= ctrl_->MpcGridTicks(); ++i) {
      last_out_ = Tick();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((stub_->gate.load() != 0 || ctrl_->MpcManager().GetSolveStats().count == published) &&
           std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_EQ(stub_->gate.load(), 0);
    ASSERT_EQ(ctrl_->MpcManager().GetSolveStats().count, published + 1);
  }

  void TearDown() override {
    if (stub_ != nullptr) {
      stub_->gate = -1;
    }
    LocomotionMpcTest::TearDown();
  }

  std::uint64_t held_{0};
};

TEST_F(LocomotionMpcHoldTest, ARefusedFreshPlanKeepsThePlanBeforeItAndTheNextPlanReplacesIt) {
  StandOnAClosedStub();
  state_.devices[kBody].base_twist[0] = 0.3;  // [m/s] moving: losing the plan would be the fault
  const auto d0 = ctrl_->LastDiag();
  stub_->joint_offset = 1e3;
  ReleaseOnePlan();
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.plausibility_rejects, d0.plausibility_rejects + 1);
  EXPECT_EQ(d.plan_holds, d0.plan_holds + 1);
  EXPECT_GT(d.sample.plan_id, held_) << "the refused plan is logged";
  EXPECT_EQ(d.sample.check, 5U);
  EXPECT_EQ(d.plan_id, held_) << "the plan before it is followed";
  EXPECT_EQ(ctrl_->Source(), Source::kStand);
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  // The diag's check quantities: the refused joint (the stub moves the first),
  // its bound, and the plan before it checked again and held.
  {
    const auto& k = d.sample.checked;
    const double q_now = LocomotionControllerTestAccess::QpState(*ctrl_).q(7);
    EXPECT_EQ(k.reject_joint, 0);
    EXPECT_EQ(k.reject_kind, 3U) << "past joint_delta_rad from the measured angle";
    EXPECT_EQ(k.reject_n, 1);
    EXPECT_EQ(d.sample.dq_joint, 0);
    EXPECT_NEAR(d.sample.dq_max, std::abs(k.reject_q - q_now), 1e-12);
    EXPECT_NEAR(d.sample.dq_max, 1e3, 1e-9);
    EXPECT_NEAR(k.quat_dist, 0.0, 1e-9) << "logged once the quaternion is a unit one";
    EXPECT_EQ(d.sample.hold_check, 0) << "the plan before it was checked again and held";
    EXPECT_EQ(d.sample.hold_joint, -1);
    EXPECT_NEAR(d.sample.hold_dq_max, 0.0, 1e-9);
  }
  const std::uint64_t refused = d.sample.plan_id;
  TickFor(20);
  EXPECT_EQ(ctrl_->LastDiag().plan_id, held_) << "the refused plan stays refused";
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  {
    // The held plan is sampled and passes: no refusal, no second check, and
    // the logged height is the base's over the soles (the stub plans the
    // measured state).
    const auto& s = ctrl_->LastDiag().sample;
    EXPECT_EQ(s.check, 0U);
    EXPECT_EQ(s.checked.reject_joint, -1);
    EXPECT_EQ(s.checked.reject_n, 0);
    EXPECT_EQ(s.hold_check, -1);
    EXPECT_TRUE(std::isnan(s.hold_dq_max));
    EXPECT_NEAR(s.checked.height, HeightOverSoles(), 1e-9);
    EXPECT_NEAR(s.dq_max, 0.0, 1e-9);
  }

  stub_->joint_offset = 0.0;
  ReleaseOnePlan();
  last_out_ = Tick();
  EXPECT_GT(ctrl_->LastDiag().plan_id, refused);
  EXPECT_EQ(ctrl_->Source(), Source::kStand);
  EXPECT_EQ(ctrl_->LastDiag().plan_holds, d0.plan_holds + 1);
}

// A plan followed for a while and refused later gives way the same way: the
// plan offset within the bound is followed, then the measurement moves so
// that it is past the bound and the plan before it is not.
TEST_F(LocomotionMpcHoldTest, APlanRefusedAfterItWasFollowedGivesWayToThePlanBeforeIt) {
  StandOnAClosedStub();
  state_.devices[kBody].base_twist[0] = 0.3;
  const int c = LocomotionControllerTestAccess::ChannelOfFirstReducedJoint(*ctrl_);
  ASSERT_GE(c, 0);
  stub_->joint_offset = 0.4;  // [rad] within joint_delta_rad (0.5)
  ReleaseOnePlan();
  TickFor(5);
  const auto d0 = ctrl_->LastDiag();
  ASSERT_GT(d0.plan_id, held_) << "the offset plan is followed";
  state_.devices[kBody].positions[static_cast<std::size_t>(c)] -=
      0.2;  // 0.6 from it, 0.2 from the one before
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.sample.check, 5U);
  EXPECT_EQ(d.plan_holds, d0.plan_holds + 1);
  EXPECT_EQ(d.plan_id, held_);
  EXPECT_EQ(ctrl_->Source(), Source::kStand);
  EXPECT_FALSE(ctrl_->HasLatchedFault()) << SourceName();
  const auto& k = d.sample.checked;
  EXPECT_EQ(k.reject_joint, 0);
  EXPECT_EQ(k.reject_kind, 3U);
  EXPECT_EQ(k.reject_n, 1);
  EXPECT_EQ(d.sample.dq_joint, 0);
  EXPECT_NEAR(d.sample.dq_max,
              std::abs(k.reject_q - LocomotionControllerTestAccess::QpState(*ctrl_).q(7)), 1e-12);
  EXPECT_NEAR(d.sample.dq_max, 0.6, 1e-9);
  EXPECT_EQ(d.sample.hold_check, 0);
  EXPECT_NEAR(d.sample.hold_dq_max, 0.2, 1e-9) << "the plan before it, 0.2 from the measurement";
}

// Check 5 stops at the first joint past a bound in body order; the diag
// names the joint past its bound by the most (in joint_delta_rad), wherever
// it is in that order.
TEST_F(LocomotionMpcHoldTest, TheDiagNamesTheJointPastItsBoundByTheMost) {
  StandOnAClosedStub();
  state_.devices[kBody].base_twist[0] = 0.3;
  const int last = static_cast<int>(LocomotionControllerTestAccess::QpState(*ctrl_).q.size()) - 8;
  ASSERT_GT(last, 0);
  stub_->joint_offset = 0.6;       // [rad] first in body order, 0.2 past
  stub_->joint_offset_last = 0.9;  // [rad] last, 0.8 past
  ReleaseOnePlan();
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  ASSERT_EQ(d.sample.check, 5U);
  EXPECT_EQ(d.sample.checked.reject_joint, last);
  EXPECT_EQ(d.sample.checked.reject_kind, 3U);
  EXPECT_EQ(d.sample.checked.reject_n, 2);
  EXPECT_EQ(d.sample.dq_joint, last);
  EXPECT_NEAR(d.sample.dq_max, 0.9, 1e-9);
  EXPECT_EQ(d.sample.hold_check, 0);
}

// ── sanity.joint_gap: saturate ───────────────────────────────────────────────

class LocomotionMpcSaturateTest : public LocomotionMpcHoldTest {
 protected:
  static constexpr double kDelta = 0.5;  // [rad] sanity.joint_delta_rad

  void StandSaturating() {
    YAML::Node cfg = MpcConfig();
    ASSERT_EQ(cfg["mpc"]["sanity"]["joint_delta_rad"].as<double>(), kDelta);
    cfg["mpc"]["sanity"]["joint_gap"] = "saturate";
    StandOnAClosedStub(cfg);
  }

  double Measured(Eigen::Index j) const {
    return LocomotionControllerTestAccess::QpState(*ctrl_).q(7 + j);
  }

  Eigen::Index Joints() const {
    return LocomotionControllerTestAccess::QpState(*ctrl_).q.size() - 7;
  }
};

// A joint past joint_delta_rad does not refuse the plan: its reference stops at
// the bound with no velocity and no acceleration, the feedback's included; every
// other joint has the plan's own values.
TEST_F(LocomotionMpcSaturateTest, AFarJointIsPulledToTheBoundAndTheRestIsThePlans) {
  StandSaturating();
  state_.devices[kBody].base_twist[0] = 0.3;  // losing the plan would be the fault
  EXPECT_EQ(ctrl_->LastDiag().sample.sat_joints, 0) << "nothing past the bound yet";
  EXPECT_TRUE(std::isnan(ctrl_->LastDiag().sample.sat_dq_max));
  const auto d0 = ctrl_->LastDiag();
  stub_->joint_offset = 0.6;
  stub_->joint_offset_last = -0.9;
  stub_->joint_rate = 1.0;
  stub_->joint_gain = 5.0;
  ReleaseOnePlan();
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  const auto& plan = ctrl_->LastPlanSample();
  ASSERT_GT(d.plan_id, held_) << SourceName();
  EXPECT_EQ(ctrl_->Source(), Source::kStand);
  EXPECT_EQ(d.plausibility_rejects, d0.plausibility_rejects);
  EXPECT_EQ(d.plan_holds, d0.plan_holds);
  EXPECT_EQ(d.sample.check, 0U);
  EXPECT_EQ(d.sample.checked.reject_n, 0);
  EXPECT_EQ(d.sample.sat_joints, 2);
  EXPECT_NEAR(d.sample.sat_dq_max, 0.9, 1e-9);
  EXPECT_NEAR(d.sample.dq_max, 0.9, 1e-9) << "the sample is logged as planned";

  const auto& ref = ctrl_->Reference();
  const Eigen::Index last = Joints() - 1;
  EXPECT_NEAR(ref.q_des(7), Measured(0) + kDelta, 1e-12);
  EXPECT_NEAR(ref.q_des(7 + last), Measured(last) - kDelta, 1e-12);
  // The plan did ask for rates there, so the zeros are the saturation's.
  ASSERT_NE(plan.v_ref[6], 0.0);
  ASSERT_NE(plan.a_ref[6], 0.0);
  for (const Eigen::Index j : {Eigen::Index{0}, last}) {
    ASSERT_NE(plan.u_fb_acc[static_cast<std::size_t>(6 + j)], 0.0) << j;
    EXPECT_EQ(ref.v_des(6 + j), 0.0) << j;
    EXPECT_EQ(ref.a_des(6 + j), 0.0) << j;
  }
  for (Eigen::Index i = 0; i < ref.q_des.size(); ++i) {
    if (i != 7 && i != 7 + last) {
      EXPECT_EQ(ref.q_des(i), plan.q_ref[static_cast<std::size_t>(i)]) << i;
    }
  }
  for (Eigen::Index i = 0; i < ref.v_des.size(); ++i) {
    if (i != 6 && i != 6 + last) {
      const auto k = static_cast<std::size_t>(i);
      EXPECT_EQ(ref.v_des(i), plan.v_ref[k]) << i;
      double want = plan.a_ref[k] + plan.u_fb_acc[k];
      if (i < 6) {  // less the base's share of the two joints'
        for (const Eigen::Index j : {Eigen::Index{0}, last}) {
          const auto jj = static_cast<std::size_t>(j);
          ASSERT_NE(plan.base_of_joint_acc[jj][k], 0.0);
          want -= (plan.a_ref[6 + jj] + plan.u_fb_acc[6 + jj]) * plan.base_of_joint_acc[jj][k];
        }
      }
      EXPECT_NEAR(ref.a_des(i), want, i < 6 ? 1e-9 : 0.0) << i;
    }
  }
  ASSERT_NE(ref.a_des(7), 0.0) << "the feedback stays on a joint within the bound";
  EXPECT_EQ(LastMode(), Mode::kNominal);

  // The bound follows the measurement: back within it, the plan's own value.
  const int c = LocomotionControllerTestAccess::ChannelOfFirstReducedJoint(*ctrl_);
  ASSERT_GE(c, 0);
  state_.devices[kBody].positions[static_cast<std::size_t>(c)] += 0.2;
  last_out_ = Tick();
  EXPECT_EQ(ctrl_->LastDiag().sample.sat_joints, 1);
  EXPECT_EQ(ctrl_->Reference().q_des(7), ctrl_->LastPlanSample().q_ref[7]);
}

// ── The Riccati feedback in the reference ────────────────────────────────────

class LocomotionFeedbackTest : public LocomotionMpcSaturateTest {
 protected:
  /// The plan's configuration this tick, before any joint of it is saturated.
  Eigen::VectorXd PlanQ() const {
    return Eigen::Map<const Eigen::VectorXd>(ctrl_->LastPlanSample().q_ref.data(), kNq);
  }

  /// The rate of the centroidal momentum at the plan's pose, at rest, for the acceleration @p a.
  Eigen::Matrix<double, 6, 1> MomentumRate(const Eigen::VectorXd& a) const {
    const pinocchio::Model& model = ctrl_->ReducedModel();
    pinocchio::Data data(model);
    return pinocchio::computeCentroidalMomentumTimeVariation(model, data, PlanQ(),
                                                             Eigen::VectorXd::Zero(kNv), a)
        .toVector();
  }

  /// The feedback of this tick's reference keeps the momentum equation: what it
  /// adds to the acceleration target against what it adds to the force target.
  void ExpectTheFeedbackBalances() const {
    const auto& plan = ctrl_->LastPlanSample();
    const auto& ref = ctrl_->Reference();
    const Eigen::VectorXd a_plan = Eigen::Map<const Eigen::VectorXd>(plan.a_ref.data(), kNv);
    const Eigen::VectorXd w_plan =
        Eigen::Map<const Eigen::VectorXd>(plan.wrench_ref.data(), kContactVars);
    const Eigen::Matrix<double, 6, 1> dh = MomentumRate(ref.a_des) - MomentumRate(a_plan);
    const Eigen::Matrix<double, 6, 1> want = AboutCom(ref.lambda_des - w_plan);
    for (Eigen::Index i = 0; i < 6; ++i) {
      EXPECT_NEAR(dh(i), want(i), 1e-7) << i;
    }
  }

  /// The contact wrenches @p w about the centre of mass at the plan's pose.
  Eigen::Matrix<double, 6, 1> AboutCom(const Eigen::VectorXd& w) const {
    const pinocchio::Model& model = ctrl_->ReducedModel();
    pinocchio::Data data(model);
    const Eigen::Vector3d com = pinocchio::centerOfMass(model, data, PlanQ());
    pinocchio::framesForwardKinematics(model, data, PlanQ());
    Eigen::Matrix<double, 6, 1> h = Eigen::Matrix<double, 6, 1>::Zero();
    const auto& frames = LocomotionControllerTestAccess::MpcModel(*ctrl_).contact_frames();
    for (std::size_t c = 0; c < 2; ++c) {
      const auto at = static_cast<Eigen::Index>(6 * c);
      const auto id = static_cast<pinocchio::FrameIndex>(frames[c].frame_id);
      const Eigen::Vector3d f = w.segment<3>(at);
      h.head<3>() += f;
      h.tail<3>() += (data.oMf[id].translation() - com).cross(f) + w.segment<3>(at + 3);
    }
    return h;
  }
};

// What the feedback adds to the whole-body QP's acceleration target and what
// it adds to its contact-force target are the two sides of one momentum
// equation: dropping or rescaling either half shows here. The plan is at rest,
// so its sample is at the node's configuration, where the equation is exact.
TEST_F(LocomotionFeedbackTest, TheFeedbackInTheReferenceKeepsTheMomentumEquation) {
  StandSaturating();
  stub_->joint_offset = 0.1;
  stub_->joint_gain = 5.0;
  stub_->wrench_gain = 40.0;
  ReleaseOnePlan();
  last_out_ = Tick();
  ASSERT_GT(ctrl_->LastDiag().plan_id, held_) << SourceName();
  ASSERT_EQ(LastMode(), Mode::kNominal);

  const auto& plan = ctrl_->LastPlanSample();
  const auto& ref = ctrl_->Reference();
  const Eigen::VectorXd a_plan = Eigen::Map<const Eigen::VectorXd>(plan.a_ref.data(), kNv);
  const Eigen::VectorXd w_plan =
      Eigen::Map<const Eigen::VectorXd>(plan.wrench_ref.data(), kContactVars);
  const Eigen::VectorXd w_fb = ref.lambda_des - w_plan;
  ASSERT_GT(std::abs(w_fb(1)), 0.5) << "the gain's force row";
  ASSERT_GT((ref.a_des - a_plan).tail(kNv - 6).norm(), 0.1) << "the gain's joint rows";
  ExpectTheFeedbackBalances();
  EXPECT_EQ(ctrl_->LastDiag().sample.fb_push_scale, 1.0);
  // The log's halves are what was added (wrench_des − fb_wrench is the plan's).
  const auto& d = ctrl_->LastDiag();
  for (Eigen::Index i = 0; i < 6; ++i) {
    EXPECT_NEAR(d.fb_base[static_cast<std::size_t>(i)], ref.a_des(i) - a_plan(i), 1e-9) << i;
  }
  for (Eigen::Index i = 0; i < kContactVars; ++i) {
    EXPECT_NEAR(d.fb_wrench[static_cast<std::size_t>(i)], w_fb(i), 1e-9) << i;
  }
}

// A saturated joint loses its acceleration, and the base the share that went
// with it: the rest still balances the unchanged contact forces.
TEST_F(LocomotionFeedbackTest, ASaturatedJointLeavesTheMomentumEquation) {
  StandSaturating();
  stub_->joint_offset = 0.6;
  stub_->joint_gain = 5.0;
  stub_->wrench_gain = 40.0;
  ReleaseOnePlan();
  last_out_ = Tick();
  ASSERT_GT(ctrl_->LastDiag().plan_id, held_) << SourceName();
  ASSERT_EQ(ctrl_->LastDiag().sample.sat_joints, 1);
  const auto& plan = ctrl_->LastPlanSample();
  ASSERT_GT(std::abs(plan.u_fb_acc[6]), 0.1) << "the joint had a share to lose";
  ASSERT_EQ(ctrl_->Reference().a_des(6), 0.0);
  ExpectTheFeedbackBalances();
}

// A feedback that would make a sole pull is scaled down as a whole, to where
// that sole carries nothing: its other rows shrink with the normal force.
TEST_F(LocomotionFeedbackTest, AFeedbackThatWouldPullIsScaledDownWhole) {
  StandSaturating();
  stub_->joint_offset = 0.1;
  stub_->joint_gain = 5.0;
  stub_->wrench_gain = 40.0;
  ReleaseOnePlan();
  last_out_ = Tick();
  ASSERT_EQ(ctrl_->LastDiag().sample.fb_push_scale, 1.0) << SourceName();
  const double joint = ctrl_->LastPlanSample().u_fb_acc[6];
  const double lateral = ctrl_->LastPlanSample().wrench_fb[1];
  ASSERT_GT(std::abs(joint), 0.1);

  held_ = ctrl_->LastDiag().plan_id;
  stub_->normal_gain = 1e5;  // times the joint's error: far more than the sole carries
  ReleaseOnePlan();
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  const auto& plan = ctrl_->LastPlanSample();
  ASSERT_GT(d.plan_id, held_) << SourceName();
  const double scale = d.sample.fb_push_scale;
  ASSERT_GT(scale, 0.0);
  ASSERT_LT(scale, 0.9);
  EXPECT_NEAR(plan.u_fb_acc[6], scale * joint, 1e-9);
  EXPECT_NEAR(plan.wrench_fb[1], scale * lateral, 1e-9);
  ASSERT_GT(plan.wrench_ref[2], 1.0) << "the plan has the sole carrying";
  EXPECT_NEAR(ctrl_->Reference().lambda_des(2), 0.0, 1e-9);
  ExpectTheFeedbackBalances();
}

// What saturation does not cover is refused as before: a joint past its widened
// range (also when another joint is only far), a non-finite angle.
TEST_F(LocomotionMpcSaturateTest, TheRangeAndANonFiniteAngleStillRefuse) {
  StandSaturating();
  const rtc::mpc::WbcReference good = ctrl_->LastPlanSample();
  ASSERT_TRUE(good.valid);
  const auto check = [this](const rtc::mpc::WbcReference& r,
                            integrated_bringup::LocomotionPlanCheckDiag* d = nullptr) {
    return static_cast<int>(LocomotionControllerTestAccess::Check(*ctrl_, r, d));
  };
  ASSERT_EQ(check(good), 0);
  const auto last = static_cast<std::size_t>(7 + Joints() - 1);

  rtc::mpc::WbcReference far = good;
  far.q_ref[last] += 0.9;
  EXPECT_EQ(check(far), 0) << "far from the measurement alone is not refused";
  for (const double sign : {1.0, -1.0}) {
    rtc::mpc::WbcReference out = far;
    out.q_ref[7] = sign * 10.0;
    integrated_bringup::LocomotionPlanCheckDiag d{};
    EXPECT_EQ(check(out, &d), 5) << sign;
    EXPECT_EQ(d.reject_joint, 0) << sign;
    EXPECT_EQ(d.reject_n, 1) << "the far joint is not among the refused, " << sign;
    EXPECT_EQ(d.reject_kind, sign > 0.0 ? 2U : 1U) << "the range, not the gap";
  }
  for (const double bad :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    rtc::mpc::WbcReference out = good;
    out.q_ref[7] = bad;
    EXPECT_EQ(check(out), 5) << bad;
  }
}

// A refused plan gives way to the one before it, and that one is saturated too.
TEST_F(LocomotionMpcSaturateTest, TheHeldPlanIsSaturatedAsWell) {
  StandSaturating();
  state_.devices[kBody].base_twist[0] = 0.3;
  const auto holds = ctrl_->LastDiag().plan_holds;
  const int c = LocomotionControllerTestAccess::ChannelOfFirstReducedJoint(*ctrl_);
  ASSERT_GE(c, 0);
  stub_->joint_offset = 1e3;  // past the range
  ReleaseOnePlan();
  state_.devices[kBody].positions[static_cast<std::size_t>(c)] -= 0.6;
  last_out_ = Tick();
  const auto& d = ctrl_->LastDiag();
  EXPECT_FALSE(ctrl_->HasLatchedFault()) << SourceName();
  EXPECT_EQ(d.sample.check, 5U);
  EXPECT_EQ(d.sample.checked.reject_kind, 2U);
  EXPECT_EQ(d.plan_holds, holds + 1);
  EXPECT_EQ(d.plan_id, held_);
  EXPECT_EQ(d.sample.hold_check, 0);
  EXPECT_EQ(d.sample.sat_joints, 1);
  EXPECT_NEAR(d.sample.sat_dq_max, 0.6, 1e-9) << "the held plan's, not the refused one's";
  EXPECT_NEAR(ctrl_->Reference().q_des(7), Measured(0) + kDelta, 1e-12);
}

// Refusing: nothing is saturated and the columns say so.
TEST_F(LocomotionMpcHoldTest, RefusingLogsNoSaturation) {
  StandOnAClosedStub();
  EXPECT_EQ(ctrl_->LastDiag().sample.sat_joints, -1);
  EXPECT_TRUE(std::isnan(ctrl_->LastDiag().sample.sat_dq_max));
}

// Only a plan this controller followed is held: a stand entered from idle on
// plan B has no plan before it, although the manager still holds the plan idle
// sampled before B (single support here, so idle did not stand on it).
TEST_F(LocomotionMpcHoldTest, APlanIdleOnlySampledIsNotHeld) {
  YAML::Node cfg = RefusingConfig();
  cfg["mpc"]["max_policy_age_s"] = 0.0;
  Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_mpc");
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  stub_->gate = 0;
  Activate();
  MakeStanding();
  TickFor(30);
  stub_->mask = 0b01U;
  ReleaseOnePlan();
  TickFor(5);
  ASSERT_EQ(ctrl_->Source(), Source::kIdle);
  ASSERT_NE(ctrl_->MpcManager().ActivePlanId(), 0U);
  stub_->mask = 0b11U;
  stub_->joint_offset = 0.4;
  ReleaseOnePlan();
  TickFor(5);
  ASSERT_EQ(ctrl_->Source(), Source::kStand) << SourceName();
  state_.devices[kBody].base_twist[0] = 0.3;
  const int c = LocomotionControllerTestAccess::ChannelOfFirstReducedJoint(*ctrl_);
  ASSERT_GE(c, 0);
  state_.devices[kBody].positions[static_cast<std::size_t>(c)] -= 0.2;
  last_out_ = Tick();
  EXPECT_TRUE(ctrl_->HasLatchedFault()) << SourceName();
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kPlanLoss);
  EXPECT_EQ(ctrl_->LastDiag().plan_holds, 0U);
  EXPECT_EQ(ctrl_->LastDiag().sample.check, 5U);
  EXPECT_EQ(ctrl_->LastDiag().sample.hold_check, -1) << "no plan to check again";
  EXPECT_TRUE(std::isnan(ctrl_->LastDiag().sample.hold_dq_max));
}

// A plan lost off a still double support: the solve parked at the gate read a
// state of the stand before, so its plan — still within its age — is refused
// after the re-latch, and the first one from a later state is stood on.
TEST_F(LocomotionMpcHoldTest, ALostPlanRefusesTheSolveUnderWay) {
  BringUpWithStub();
  ReachStand();
  stub_->gate = 0;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kIdle; })) << SourceName();
  ASSERT_FALSE(ctrl_->HasLatchedFault());
  const auto refused = ctrl_->MpcManager().StateEpochRejections();
  const auto aged = ctrl_->MpcManager().PolicyAgeRejections();
  ReleaseOnePlan();
  last_out_ = Tick();
  EXPECT_EQ(ctrl_->Source(), Source::kIdle) << SourceName();
  EXPECT_EQ(ctrl_->MpcManager().StateEpochRejections(), refused + 1);
  EXPECT_EQ(ctrl_->MpcManager().PolicyAgeRejections(), aged)
      << "refused for its stand, not its age";
  stub_->gate = -1;
  ReachStand();
}

// The plan before it is checked again on that tick: if the measurement moved
// away from it too, the plan is lost then, not a tick later.
TEST_F(LocomotionMpcHoldTest, ThePlanBeforeARefusedOneIsCheckedAgainBeforeItIsHeld) {
  StandOnAClosedStub();
  state_.devices[kBody].base_twist[0] = 0.3;
  const auto holds = ctrl_->LastDiag().plan_holds;
  ReleaseOnePlan();
  state_.devices[kBody].positions[0] += 0.6;  // [rad] past joint_delta_rad from both plans
  last_out_ = Tick();
  EXPECT_TRUE(ctrl_->HasLatchedFault()) << SourceName();
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kPlanLoss);
  EXPECT_EQ(ctrl_->LastDiag().plan_holds, holds);
  const auto& s = ctrl_->LastDiag().sample;
  EXPECT_EQ(s.check, 5U);
  EXPECT_EQ(s.checked.reject_n, 1);
  ASSERT_GE(s.checked.reject_joint, 0);
  EXPECT_EQ(s.hold_check, 5) << "the plan before it, checked again, is refused too";
  EXPECT_EQ(s.hold_joint, s.checked.reject_joint);
  EXPECT_NEAR(s.dq_max, 0.6, 1e-9);
  EXPECT_NEAR(s.hold_dq_max, 0.6, 1e-9);
}

// A tick that samples no plan logs none of the check's quantities.
TEST_F(LocomotionMpcHoldTest, ATickWithoutASampleLogsNoCheckQuantity) {
  YAML::Node cfg = MpcConfig();
  Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_mpc");
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  stub_->gate = 0;  // no solve is let through: nothing to sample
  Activate();
  MakeStanding();
  TickFor(5);
  ASSERT_EQ(ctrl_->MpcManager().ActivePlanId(), 0U);
  const auto& s = ctrl_->LastDiag().sample;
  EXPECT_EQ(s.plan_id, 0U);
  EXPECT_TRUE(std::isnan(s.dq_max));
  EXPECT_EQ(s.dq_joint, -1);
  EXPECT_TRUE(std::isnan(s.checked.quat_dist));
  EXPECT_TRUE(std::isnan(s.checked.height));
  EXPECT_EQ(s.checked.reject_joint, -1);
  EXPECT_EQ(s.checked.reject_n, 0);
  EXPECT_EQ(s.hold_check, -1);
}

// Refusals in a row: the plan before them is held until it ages out, then the
// lost-plan path runs as before (here: moving, so the fault).
TEST_F(LocomotionMpcTest, RefusalsInARowHoldThePlanOnlyUntilItAgesOut) {
  BringUpWithStub();
  ReachStand();
  state_.devices[kBody].base_twist[0] = 0.3;
  const auto age_rejects = ctrl_->MpcManager().PolicyAgeRejections();
  stub_->joint_offset = 1e3;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->HasLatchedFault(); })) << SourceName();
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kPlanLoss);
  EXPECT_GT(ctrl_->LastDiag().plan_holds, 0U);
  EXPECT_GT(ctrl_->MpcManager().PolicyAgeRejections(), age_rejects);
}

// Idle → stand is unchanged: a refused plan in idle holds nothing.
TEST_F(LocomotionMpcTest, InIdleARefusedPlanHoldsNothing) {
  Configure(MpcConfig(), rclcpp::NodeOptions{}, "test_locomotion_mpc");
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  stub_->mask = 0b01U;  // plausible plans idle does not stand on
  Activate();
  MakeStanding();
  ASSERT_TRUE(TickUntil([this] { return ctrl_->MpcManager().HasEverReceivedSolution(); }));
  TickFor(30);
  ASSERT_EQ(ctrl_->Source(), Source::kIdle);
  stub_->joint_offset = 1e3;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->LastDiag().plausibility_rejects >= 3; }))
      << SourceName();
  EXPECT_EQ(ctrl_->LastDiag().plan_holds, 0U);
  EXPECT_EQ(ctrl_->Source(), Source::kIdle);
  EXPECT_FALSE(ctrl_->HasLatchedFault());
}

TEST_F(LocomotionMpcTest, ALostPlanReLatchesTheMeasuredPoseOnAStillDoubleSupport) {
  BringUpWithStub();
  ReachStand();
  const auto age_rejects = ctrl_->MpcManager().PolicyAgeRejections();
  stub_->fail = true;  // no new plan: the held one ages out (max_policy_age_s)
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kIdle; })) << SourceName();
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_GT(ctrl_->MpcManager().PolicyAgeRejections(), age_rejects);
  EXPECT_EQ(ctrl_->LastDiag().plan_id, 0U);
  const auto& c = LocomotionControllerTestAccess::Contacts(*ctrl_);
  EXPECT_EQ(c.active_count, 2);
  stub_->fail = false;
  ReachStand();  // and back
}

TEST_F(LocomotionMpcTest, ALostPlanOffAStillDoubleSupportLatchesThePlanLossFault) {
  BringUpWithStub();
  ReachStand();
  state_.devices[kBody].base_twist[0] = 0.3;  // [m/s] the base moving
  stub_->fail = true;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->HasLatchedFault(); })) << SourceName();
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kPlanLoss);
  EXPECT_EQ(ctrl_->Source(), Source::kFault);
  ExpectDamping(last_out_);
}

// ── The contact mask ─────────────────────────────────────────────────────────

TEST_F(LocomotionMpcTest, ASwingMaskTakesTheContactOutAndBackInFully) {
  BringUpWithStub();
  ReachStand();
  stub_->mask = 0b01U;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->Source() == Source::kWalk; })) << SourceName();
  {
    const auto& c = LocomotionControllerTestAccess::Contacts(*ctrl_);
    EXPECT_EQ(c.contacts[0].activation, 1.0);
    EXPECT_EQ(c.contacts[1].activation, 0.0);
    EXPECT_FALSE(c.contacts[1].active);
    EXPECT_EQ(c.active_count, 1);
    EXPECT_EQ(ctrl_->LastDiag().contact_mask, 0b01U);
  }
  stub_->mask = 0b11U;
  ReachStand();
  const auto& c = LocomotionControllerTestAccess::Contacts(*ctrl_);
  EXPECT_EQ(c.contacts[1].activation, 1.0);
  EXPECT_TRUE(c.contacts[1].active);
  EXPECT_EQ(c.active_count, 2);
}

// ── Restarts of the state stream ─────────────────────────────────────────────

TEST_F(LocomotionMpcTest, AResetRestartsTheStreamAndTheGait) {
  BringUpWithStub();
  ReachStand();
  state_.devices[kBody].base_twist[0] = 0.3;
  stub_->fail = true;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->HasLatchedFault(); }));
  state_.devices[kBody].base_twist[0] = 0.0;
  stub_->fail = false;
  const auto epoch = LocomotionControllerTestAccess::StateEpoch(*ctrl_);
  ctrl_->ResetFault();
  last_out_ = Tick();
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_EQ(LocomotionControllerTestAccess::StateEpoch(*ctrl_), epoch + 1);
  EXPECT_EQ(ctrl_->Source(), Source::kIdle);
  EXPECT_FALSE(ctrl_->LastPlanSample().valid) << "no plan of the old stream is sampled";
  EXPECT_EQ(ctrl_->LastDiag().mpc_state_epoch, epoch + 1);
  ReachStand();
  EXPECT_EQ(ctrl_->LastPlanSample().state_epoch, epoch + 1);
}

TEST_F(LocomotionMpcTest, EitherEstopEdgeRestartsTheStreamAndNoStandWhileStopped) {
  BringUpWithStub();
  ReachStand();
  const auto epoch = LocomotionControllerTestAccess::StateEpoch(*ctrl_);
  ctrl_->TriggerEstop();
  last_out_ = Tick();
  EXPECT_EQ(LocomotionControllerTestAccess::StateEpoch(*ctrl_), epoch + 1);
  EXPECT_EQ(ctrl_->Source(), Source::kIdle);
  TickFor(100);
  EXPECT_EQ(ctrl_->Source(), Source::kIdle) << "no stand while the E-STOP holds";
  ExpectDamping(last_out_);
  ctrl_->ClearEstop();
  last_out_ = Tick();
  EXPECT_EQ(LocomotionControllerTestAccess::StateEpoch(*ctrl_), epoch + 2);
  ReachStand();
}

TEST_F(LocomotionMpcTest, AReactivationSamplesNoPlanOfTheLastSession) {
  BringUpWithStub();
  ReachStand();
  const auto epoch = LocomotionControllerTestAccess::StateEpoch(*ctrl_);
  Deactivate();
  EXPECT_FALSE(ctrl_->MpcManager().Enabled());
  Activate();
  EXPECT_TRUE(ctrl_->MpcManager().Enabled());
  last_out_ = Tick();
  EXPECT_EQ(LocomotionControllerTestAccess::StateEpoch(*ctrl_), epoch + 1);
  EXPECT_EQ(ctrl_->Source(), Source::kIdle);
  EXPECT_FALSE(ctrl_->LastPlanSample().valid);
  ReachStand();
  EXPECT_EQ(ctrl_->LastPlanSample().state_epoch, epoch + 1);
}

// ── The thread ───────────────────────────────────────────────────────────────

TEST_F(LocomotionMpcTest, CleanupStopsTheThreadWithinOnePeriodAndOneSolve) {
  BringUpWithStub();
  ReachStand();
  constexpr int kSolveUs = 50'000;
  stub_->sleep_us = kSolveUs;
  TickFor(20);
  Deactivate();
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(ctrl_->on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_EQ(ctrl_->MpcThread(), nullptr);
  EXPECT_LE(took, kNodeDt + kSolveUs * 1e-6 + 1.0);
  stub_ = nullptr;
}

TEST_F(LocomotionMpcTest, UnderTheMpcTheHandsHoldTheirDefaultPose) {
  BringUpWithStub();
  auto& hand = state_.devices[kHand];
  for (int c = 0; c < hand.num_channels; ++c) {
    hand.positions[static_cast<std::size_t>(c)] = 0.3;
  }
  last_out_ = Tick();
  const auto q_default = cfg_["reference"]["q_default"];
  const auto names = ShippedDevices(cfg_).at("p1b").joint_state_names;
  const auto& out = last_out_.devices[kHand];
  ASSERT_EQ(out.num_channels, static_cast<int>(names.size()));
  for (std::size_t c = 0; c < names.size(); ++c) {
    EXPECT_EQ(out.commands[c], q_default[names[c]].as<double>()) << names[c];
  }
}

TEST_F(LocomotionMpcTest, TheMpcOffLayoutRefusesTheActivation) {
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("rt_layout_profile", "mpc_off")});
  Configure(MpcConfig(), opts, "test_locomotion_mpc_off");
  EXPECT_EQ(ctrl_->on_activate(rclcpp_lifecycle::State{}), CallbackReturn::FAILURE);
  EXPECT_EQ(ctrl_->MpcThread(), nullptr) << "refused before anything was spawned";
}

// The installed MPC itself: the thread starts, its first plan (the standing
// solve) reaches the sampler, and the thread pauses and stops. No timing is
// asserted — whether the online solves then meet their publish deadline is the
// host's (the control PCs decide the budgets), so standing on them is not
// asserted either.
TEST_F(LocomotionMpcTest, SmokeTheInstalledMpcDeliversAPlan) {
  cfg_ = MpcConfig();
  BringUp(cfg_);
  ASSERT_NE(ctrl_->MpcThread(), nullptr);
  ASSERT_TRUE(TickUntil([this] { return ctrl_->MpcManager().HasEverReceivedSolution(); }, 120s))
      << SourceName();
  EXPECT_FALSE(ctrl_->HasLatchedFault()) << SourceName();
  EXPECT_EQ(LastMode(), Mode::kNominal);
  TickFor(20);
  Deactivate();
  ASSERT_EQ(ctrl_->on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  EXPECT_EQ(ctrl_->MpcThread(), nullptr);
}

// ── Without the MPC ──────────────────────────────────────────────────────────

void ExpectSameOutput(const rtc::ControllerOutput& a, const rtc::ControllerOutput& b) {
  ASSERT_EQ(a.num_devices, b.num_devices);
  EXPECT_EQ(a.valid, b.valid);
  EXPECT_EQ(a.command_type, b.command_type);
  const auto same = [](const auto& x, const auto& y) {
    return std::memcmp(x.data(), y.data(), sizeof(x)) == 0;
  };
  for (int d = 0; d < a.num_devices; ++d) {
    const auto& x = a.devices[static_cast<std::size_t>(d)];
    const auto& y = b.devices[static_cast<std::size_t>(d)];
    SCOPED_TRACE(d);
    EXPECT_EQ(x.num_channels, y.num_channels);
    EXPECT_EQ(x.command_type, y.command_type);
    EXPECT_EQ(x.goal_type, y.goal_type);
    EXPECT_EQ(x.has_pd_gains, y.has_pd_gains);
    EXPECT_TRUE(same(x.commands, y.commands));
    EXPECT_TRUE(same(x.feedforward, y.feedforward));
    EXPECT_TRUE(same(x.pd_kp, y.pd_kp));
    EXPECT_TRUE(same(x.pd_kd, y.pd_kd));
    EXPECT_TRUE(same(x.goal_positions, y.goal_positions));
    EXPECT_TRUE(same(x.target_positions, y.target_positions));
    EXPECT_TRUE(same(x.trajectory_positions, y.trajectory_positions));
    EXPECT_TRUE(same(x.trajectory_velocities, y.trajectory_velocities));
  }
}

// `mpc:` absent and mpc.enabled false are the same controller, bit for bit.
TEST_F(LocomotionMpcTest, NoMpcSectionAndADisabledOneGiveTheSameOutput) {
  YAML::Node without = YAML::Clone(ShippedConfig());
  without.remove("mpc");
  BringUp(without);
  ASSERT_FALSE(ctrl_->MpcEnabled());
  std::vector<rtc::ControllerOutput> a;
  for (int k = 0; k < 10; ++k) {
    state_.devices[kBody].positions[0] += 1e-3;
    a.push_back(Tick());
  }
  BringUp(ShippedConfig());  // enabled: false
  ASSERT_FALSE(ctrl_->MpcEnabled());
  ASSERT_EQ(ctrl_->MpcThread(), nullptr);
  for (int k = 0; k < 10; ++k) {
    state_.devices[kBody].positions[0] += 1e-3;
    ExpectSameOutput(a[static_cast<std::size_t>(k)], Tick());
  }
  EXPECT_EQ(ctrl_->LastDiag().plan_id, 0U);
  EXPECT_EQ(ctrl_->LastDiag().mpc_state_epoch, 0U) << "the MPC stream never started";
}

// ── The schema ───────────────────────────────────────────────────────────────

TEST(LocomotionMpcConfig, TheConsumerKeysAreRequiredAndChecked) {
  const auto refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    ExpectRefused(MpcConfig(), spoil, what);
  };
  refused([](YAML::Node& c) { c["mpc"].remove("enabled"); }, "no enabled");
  refused([](YAML::Node& c) { c["mpc"]["riccati"].remove("enabled"); }, "no riccati.enabled");
  refused([](YAML::Node& c) { c["mpc"].remove("max_policy_age_s"); }, "no max_policy_age_s");
  refused([](YAML::Node& c) { c["mpc"].remove("period_nodes"); }, "no period_nodes");
  refused([](YAML::Node& c) { c["mpc"]["sanity"].remove("joint_delta_rad"); },
          "no joint_delta_rad");
  refused([](YAML::Node& c) { c["mpc"]["sanity"].remove("joint_gap"); }, "no joint_gap");
  refused([](YAML::Node& c) { c["mpc"]["sanity"]["joint_gap"] = "clamp"; }, "unknown joint_gap");
  refused([](YAML::Node& c) { c["mpc"]["sanity"]["joint_gap"] = YAML::Load("[refuse]"); },
          "joint_gap not a string");
  refused([](YAML::Node& c) { c["mpc"]["period_nodes"] = 0; }, "period 0");
  refused([](YAML::Node& c) { c["mpc"]["max_policy_age_s"] = -0.1; }, "negative age");
  refused([](YAML::Node& c) { c["mpc"]["sanity"]["joint_delta_rad"] = 0.0; }, "zero bound");
  refused([](YAML::Node& c) { c["mpc"]["enabled"] = "maybe"; }, "not a bool");
  refused([](YAML::Node& c) { c["mpc"]["enable"] = true; }, "misspelt key");
  refused([](YAML::Node& c) { c["mpc"]["riccati"]["gain"] = 1.0; }, "unknown riccati key");
  refused([](YAML::Node& c) { c["mpc"]["sanity"]["joint_accel"] = 500.0; }, "retired sanity key");
  const auto parsed = ParseLocomotionControllerConfig(MpcConfig());
  EXPECT_TRUE(parsed.mpc.present);
  EXPECT_TRUE(parsed.mpc.enabled);
  EXPECT_TRUE(parsed.mpc.riccati_enabled);
  EXPECT_EQ(parsed.mpc.period_nodes, 2);
  EXPECT_EQ(parsed.mpc.max_policy_age_s, 0.35);
  // Every shipped loco profile carries an `mpc:` section the consumer's parse
  // accepts (the launches set `enabled` from enable_mpc, default false).
  for (const char* profile : {"g1_loco", "b7_loco"}) {
    const auto shipped = ParseLocomotionControllerConfig(fx::ShippedControllerNode(profile, kKey));
    EXPECT_TRUE(shipped.mpc.present) << profile;
    EXPECT_GE(shipped.mpc.period_nodes, 1) << profile;
    EXPECT_GT(shipped.mpc.max_policy_age_s, 0.0) << profile;
    // g1_loco saturates (#1300 S3-6); b7_loco, not walked with it, refuses.
    EXPECT_EQ(shipped.mpc.sanity_joint_gap_saturate, std::string(profile) == "g1_loco") << profile;
  }
  for (const bool on : {true, false}) {
    YAML::Node cfg = MpcConfig();
    cfg["mpc"]["sanity"]["joint_gap"] = on ? "saturate" : "refuse";
    EXPECT_EQ(ParseLocomotionControllerConfig(cfg).mpc.sanity_joint_gap_saturate, on);
  }
}

TEST_F(LocomotionMpcTest, TheStageReferenceMustNameTheHandsAndNoStrangers) {
  const auto refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    YAML::Node cfg = MpcConfig();
    spoil(cfg);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_qdefault");
    EXPECT_NE(MakeController()->PreConfigure(node, cfg), CallbackReturn::SUCCESS) << what;
  };
  refused([](YAML::Node& c) { c["reference"]["q_default"]["no_such_joint"] = 0.0; }, "stranger");
  refused([](YAML::Node& c) { c["reference"]["q_default"].remove("thumb_mcp_joint"); },
          "hand joint missing");
  refused([](YAML::Node& c) { c["reference"]["q_default"].remove("left_knee_joint"); },
          "body joint missing");
  refused([](YAML::Node& c) { c.remove("gait"); }, "no gait");
  refused([](YAML::Node& c) { c["reference"]["q_default"]["thumb_mcp_joint"] = 0.4; },
          "a hand hold off the dynamics model's lock");
  refused(
      [](YAML::Node& c) {
        c["command"]["sample_rate_hz"] = 2000.0;
        c["command"]["cutoff_hz"] = 2.4;
      },
      "a command timer faster than a millisecond");
  const auto handover_below_a_period = [](YAML::Node& c, bool adjust_timing) {
    c["step_planner"]["enabled"] = true;
    c["step_planner"]["adjust_timing"] = adjust_timing;
    c["step_planner"]["handover_nodes"] = c["mpc"]["period_nodes"].as<int>() - 1;
  };
  refused([&](YAML::Node& c) { handover_below_a_period(c, true); },
          "a touch-down moved with no solve left to take it back");
  // The planner's copies of the plan's lengths: apart from them, only with the planner off.
  const auto other_spacing = [](YAML::Node& c) {
    c["reference"]["foothold"]["min_lateral_spacing"] =
        c["step_planner"]["lateral_reach"][0].as<double>() + 0.01;
  };
  const auto other_cop = [](YAML::Node& c) {
    c["mpc"]["kinodynamic"]["constraints"]["contact_rectangle"]["y_max"] =
        c["step_planner"]["cop_limit"][1].as<double>() + 0.001;
  };
  refused(other_spacing, "a least step width the landing target does not have");
  refused(other_cop, "a CoP limit the plan does not have");
  YAML::Node planner_off = MpcConfig();
  other_spacing(planner_off);
  other_cop(planner_off);
  planner_off["step_planner"]["enabled"] = false;
  planner_off["step_planner"]["adjust_timing"] = false;
  auto off_node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_planner_off");
  EXPECT_EQ(MakeController()->PreConfigure(off_node, planner_off), CallbackReturn::SUCCESS);
  // Positive controls: the same planner that moves nothing, and the installed
  // sections, build.
  YAML::Node moves_nothing = MpcConfig();
  handover_below_a_period(moves_nothing, false);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_loco_handover");
  EXPECT_EQ(MakeController()->PreConfigure(node, moves_nothing), CallbackReturn::SUCCESS);
  BringUpWithStub();
}

// ── The velocity command and the status topic ────────────────────────────────
//
// The controller's node is spun here (the CM's nrt_callback executor in a run):
// the Twist callback, the command timer and the status subscription all run on
// it, between ticks.

using integrated_bringup::LocomotionStatusKey;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

class LocomotionCommandTest : public LocomotionMpcTest {
 protected:
  static constexpr const char* kTwistTopic = "/g1/cmd_vel";
  static constexpr const char* kStatusTopic = "/g1/locomotion_status";

  void SetUp() override {
    helper_ = std::make_shared<rclcpp::Node>("test_locomotion_command_helper");
    twist_pub_ = helper_->create_publisher<geometry_msgs::msg::Twist>(kTwistTopic, rclcpp::QoS(1));
    status_sub_ = helper_->create_subscription<DiagnosticStatus>(
        kStatusTopic, rclcpp::QoS(1), [this](DiagnosticStatus::ConstSharedPtr m) {
          last_status_ = *m;
          ++status_count_;
        });
    executor_.add_node(helper_);
  }

  void TearDown() override {
    StopSpinning();
    executor_.remove_node(helper_);
  }

  void BringUpSpinning(YAML::Node cfg = MpcConfig()) {
    BringUpWithStub(cfg);
    SpinController();
  }

  void SpinController() {
    spun_ = node_->get_node_base_interface();
    executor_.add_node(spun_);
  }

  void StopSpinning() {
    if (spun_) {
      executor_.remove_node(spun_);
      spun_.reset();
    }
  }

  // Spin the executor and tick the controller for `d`, publishing `twist` at
  // 50 Hz when given.
  void SpinFor(std::chrono::milliseconds d, const geometry_msgs::msg::Twist* twist = nullptr) {
    const auto end = std::chrono::steady_clock::now() + d;
    auto next_pub = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (twist != nullptr && std::chrono::steady_clock::now() >= next_pub) {
        twist_pub_->publish(*twist);
        next_pub += 20ms;
      }
      executor_.spin_some(1ms);
      if (ctrl_) {
        last_out_ = Tick();
      }
      std::this_thread::sleep_for(2ms);
    }
  }

  static geometry_msgs::msg::Twist Twist(double vx, double vy = 0.0, double wz = 0.0) {
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.linear.y = vy;
    t.angular.z = wz;
    return t;
  }

  // One snapshot publish, then the message the helper received.
  bool PublishStatus() {
    const auto before = status_count_;
    rtc::PublishSnapshot snap{};
    snap.stamp_ns = NowNs();
    ctrl_->PublishNonRtSnapshot(snap);
    const auto end = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < end && status_count_ == before) {
      executor_.spin_some(1ms);
      std::this_thread::sleep_for(2ms);
    }
    return status_count_ != before;
  }

  const std::string& Value(LocomotionStatusKey key) const {
    return last_status_.values[static_cast<std::size_t>(key)].value;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr spun_;  ///< the controller node, when added
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
  rclcpp::Subscription<DiagnosticStatus>::SharedPtr status_sub_;
  DiagnosticStatus last_status_{};
  int status_count_{0};
};

TEST_F(LocomotionCommandTest, ATwistReachesTheFilterAndThePlanner) {
  BringUpSpinning();
  ASSERT_TRUE(ctrl_->VelocityCommandSubscribed());
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 1U);
  ReachStand();
  const auto seq0 = stub_->horizon_command_sequence.load();
  const auto twist = Twist(0.3);
  SpinFor(800ms, &twist);
  EXPECT_GT(ctrl_->VelocityCommandsReceived(), 10U);
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.valid);
  EXPECT_TRUE(cmd.fresh);
  EXPECT_NEAR(cmd.v_x, 0.3, 0.02) << "the Bessel stage settled on the command";
  EXPECT_EQ(cmd.v_y, 0.0);
  EXPECT_EQ(cmd.base_height, StandHeight());
  EXPECT_GT(cmd.sequence, 20U) << "one filter step per timer period (100 Hz nominal; a loaded host "
                                  "skips periods)";
  EXPECT_EQ(cmd.nonfinite_count, 0U);
  // The planner integrated it: the horizon's node 0 base velocity is the command.
  EXPECT_GT(stub_->horizon_command_sequence.load(), seq0);
  EXPECT_NEAR(stub_->horizon_base_vx.load(), cmd.v_x, 0.02);
}

TEST_F(LocomotionCommandTest, ATwistPastTheLimitsIsHeldAtThem) {
  BringUpSpinning();
  const auto v_max = MpcConfig()["command"]["v_max"].as<std::vector<double>>();
  ASSERT_EQ(v_max.size(), 3U);
  const auto twist = Twist(v_max[0] + 1.0, -v_max[1] - 1.0, v_max[2] + 1.0);
  SpinFor(800ms, &twist);
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.fresh);
  EXPECT_NEAR(cmd.v_x, v_max[0], 0.02);
  EXPECT_NEAR(cmd.v_y, -v_max[1], 0.02);
  EXPECT_NEAR(cmd.omega_z, v_max[2], 0.02);
  EXPECT_LE(cmd.v_x, v_max[0]);
  EXPECT_GE(cmd.v_y, -v_max[1]);
  EXPECT_LE(cmd.omega_z, v_max[2]);
}

TEST_F(LocomotionCommandTest, AStaleTwistDecaysToRestAndStaysValid) {
  BringUpSpinning();
  const auto twist = Twist(0.3);
  SpinFor(600ms, &twist);
  ASSERT_NEAR(ctrl_->LastCommand().v_x, 0.3, 0.02);
  SpinFor(1200ms);  // nothing published: stale after command.t_stale (0.5 s)
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.valid) << "a sample was seen since the reset";
  EXPECT_FALSE(cmd.fresh);
  EXPECT_GT(cmd.stale_count, 0U);
  EXPECT_NEAR(cmd.v_x, 0.0, 1e-3);
  EXPECT_EQ(cmd.base_height, StandHeight()) << "the height stays where the activation put it";
}

TEST_F(LocomotionCommandTest, ANonFiniteAxisKeepsTheLastAcceptedValue) {
  BringUpSpinning();
  const auto good = Twist(0.3);
  SpinFor(600ms, &good);
  ASSERT_NEAR(ctrl_->LastCommand().v_x, 0.3, 0.02);
  const auto bad = Twist(std::numeric_limits<double>::quiet_NaN(), 0.2);
  SpinFor(600ms, &bad);
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.fresh);
  EXPECT_NEAR(cmd.v_x, 0.3, 0.02) << "the NaN axis holds the last accepted value";
  EXPECT_NEAR(cmd.v_y, 0.2, 0.02) << "the other axes pass";
  EXPECT_GT(cmd.nonfinite_count, 0U);
  ASSERT_TRUE(PublishStatus());
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdNonFiniteTicks), std::to_string(cmd.nonfinite_count))
      << "the operator's NaN shows on the status topic";
}

// The diagnostic log carries what the timer last handed over, the phase
// manager's gait with it, and the sampled plan's base velocity.
TEST_F(LocomotionCommandTest, TheDiagLogCarriesTheCommandTheGaitAndThePlanVelocity) {
  BringUpSpinning();
  ReachStand();
  const auto twist = Twist(0.3, 0.1, 0.2);
  SpinFor(800ms, &twist);
  const auto cmd = ctrl_->LastCommand();
  const auto& d = ctrl_->LastDiag();
  // The timer may step between the tick's read and LastCommand: one 10 ms
  // filter step apart at most, on a Bessel output that has settled.
  EXPECT_NEAR(d.cmd_vx, cmd.v_x, 0.01);
  EXPECT_NEAR(d.cmd_vy, cmd.v_y, 0.01);
  EXPECT_NEAR(d.cmd_wz, cmd.omega_z, 0.01);
  EXPECT_EQ(d.cmd_h, cmd.base_height);
  EXPECT_TRUE(d.cmd_valid);
  EXPECT_GE(d.gait_latest, 0) << "the phase manager's gait index";
  const auto& plan = ctrl_->LastPlanSample();
  ASSERT_TRUE(plan.valid);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(d.ref_base_v[i], plan.v_ref[i]) << i;
  }
  SpinFor(1200ms);  // stale after command.t_stale
  EXPECT_FALSE(ctrl_->LastDiag().cmd_valid) << "a decaying command is not a fresh one";
}

TEST_F(LocomotionCommandTest, WithoutATopicKeyNothingIsSubscribed) {
  YAML::Node cfg = MpcConfig();
  cfg.remove("velocity_command");
  // The shipped profile's measured activation height runs the filter's timer
  // by itself (AMeasuredActivationHeightNeedsNoCommandTopic); without it:
  cfg["mpc"]["activation_height"] = "config";
  BringUpSpinning(cfg);
  EXPECT_FALSE(ctrl_->VelocityCommandSubscribed());
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 0U);
  const auto twist = Twist(0.3);
  SpinFor(200ms, &twist);
  EXPECT_EQ(ctrl_->VelocityCommandsReceived(), 0U);
  EXPECT_EQ(ctrl_->LastCommand().sequence, 0U) << "no timer either";
}

TEST_F(LocomotionCommandTest, WithoutAnMpcTheTopicKeyIsInert) {
  YAML::Node cfg = ShippedConfig();  // mpc.enabled false
  ASSERT_TRUE(cfg["velocity_command"]);
  BringUp(cfg);
  EXPECT_FALSE(ctrl_->MpcEnabled());
  EXPECT_FALSE(ctrl_->VelocityCommandSubscribed());
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 0U);
  TickFor(3);
  const auto& d = ctrl_->LastDiag();
  EXPECT_FALSE(d.cmd_valid);
  EXPECT_EQ(d.gait_latest, -1) << "no phase manager";
  EXPECT_TRUE(std::isnan(d.ref_base_v[0])) << "no plan";
}

TEST_F(LocomotionCommandTest, AnActivationResetsTheCommand) {
  BringUpSpinning();
  const auto twist = Twist(0.3);
  SpinFor(600ms, &twist);
  ASSERT_NEAR(ctrl_->LastCommand().v_x, 0.3, 0.02);
  Deactivate();
  const auto seq = ctrl_->LastCommand().sequence;
  SpinFor(100ms, &twist);
  EXPECT_EQ(ctrl_->LastCommand().sequence, seq) << "no filter step while inactive";
  Activate();
  const auto cmd = ctrl_->LastCommand();
  EXPECT_EQ(cmd.sequence, 0U);
  EXPECT_FALSE(cmd.valid);
  EXPECT_EQ(cmd.v_x, 0.0);
  EXPECT_EQ(cmd.base_height, cfg_["command"]["base_height"].as<double>());
  SpinFor(600ms, &twist);  // and the path is up again
  EXPECT_NEAR(ctrl_->LastCommand().v_x, 0.3, 0.02);
}

// mpc.activation_height: measured under free_run: the tick hands the height
// to the wall timer, the filter's one writer.
TEST_F(LocomotionCommandTest, AMeasuredActivationHeightReachesTheFilterThroughTheTimer) {
  YAML::Node cfg = MpcConfig();
  cfg["mpc"]["activation_height"] = "measured";
  BringUpSpinning(cfg);
  const double stands = HeightOverSoles();
  ASSERT_NE(stands, cfg["command"]["base_height"].as<double>());
  ReachStand();
  const auto twist = Twist(0.3);
  SpinFor(600ms, &twist);
  const auto cmd = ctrl_->LastCommand();
  EXPECT_EQ(cmd.base_height, stands);
  EXPECT_NEAR(cmd.v_x, 0.3, 0.02) << "the command path runs on";
  EXPECT_EQ(ctrl_->LastDiag().cmd_h, stands);
}

TEST_F(LocomotionCommandTest, AMeasuredActivationHeightNeedsNoCommandTopic) {
  YAML::Node cfg = MpcConfig();
  cfg.remove("velocity_command");
  cfg["mpc"]["activation_height"] = "measured";
  BringUpSpinning(cfg);
  EXPECT_FALSE(ctrl_->VelocityCommandSubscribed());
  SpinFor(300ms);
  EXPECT_EQ(ctrl_->LastCommand().base_height, HeightOverSoles())
      << "the timer runs for the height alone";
}

TEST_F(LocomotionCommandTest, TheStatusTopicCarriesTheSourceThePlanAndTheCommand) {
  BringUpSpinning();
  ReachStand();
  const auto twist = Twist(0.3);
  SpinFor(1200ms, &twist);  // past one 1 Hz read of the MPC counters
  ASSERT_TRUE(PublishStatus());
  EXPECT_EQ(last_status_.level, DiagnosticStatus::OK);
  EXPECT_EQ(last_status_.message, "stand");
  EXPECT_EQ(last_status_.name, "locomotion_controller");
  EXPECT_EQ(last_status_.hardware_id, cfg_["model"]["body_group"].as<std::string>());
  ASSERT_EQ(last_status_.values.size(), integrated_bringup::kLocomotionStatusKeyCount);
  for (std::size_t i = 0; i < last_status_.values.size(); ++i) {
    EXPECT_EQ(last_status_.values[i].key,
              integrated_bringup::LocomotionStatusKeyName(static_cast<LocomotionStatusKey>(i)));
  }
  EXPECT_EQ(Value(LocomotionStatusKey::kSource), "stand");
  EXPECT_EQ(Value(LocomotionStatusKey::kMode), "nominal");
  EXPECT_EQ(Value(LocomotionStatusKey::kFaultCause), "none");
  EXPECT_EQ(Value(LocomotionStatusKey::kPlanId), std::to_string(ctrl_->LastDiag().plan_id));
  EXPECT_EQ(Value(LocomotionStatusKey::kContactMask), "3");
  EXPECT_EQ(Value(LocomotionStatusKey::kConverged), "1");
  EXPECT_GT(std::stoull(Value(LocomotionStatusKey::kSolves)), 0U) << "the 1 Hz counter read";
  EXPECT_EQ(Value(LocomotionStatusKey::kFailedSolves), "0");
  EXPECT_NEAR(std::stod(Value(LocomotionStatusKey::kCmdVx)), 0.3, 0.02);
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdValid), "1");
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdFresh), "1");
  char height[integrated_bringup::kLocomotionStatusValueChars];
  std::snprintf(height, sizeof(height), "%.6g", StandHeight());
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdHeight), height);
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdNonFiniteTicks), "0");
  EXPECT_NE(Value(LocomotionStatusKey::kPolicyAgeMs), "-1");
  // The fault: the plan lost off a still double support.
  state_.devices[kBody].base_twist[0] = 0.3;
  stub_->fail = true;
  ASSERT_TRUE(TickUntil([this] { return ctrl_->HasLatchedFault(); }));
  ASSERT_TRUE(PublishStatus());
  EXPECT_EQ(last_status_.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(last_status_.message, "fault");
  EXPECT_EQ(Value(LocomotionStatusKey::kFaultCause), "plan_loss");
  EXPECT_EQ(Value(LocomotionStatusKey::kMode), "fault");
}

TEST_F(LocomotionCommandTest, TheStatusPublisherIsSilentBeforeActivation) {
  Configure(MpcConfig(), rclcpp::NodeOptions{}, "test_locomotion_mpc");
  SpinController();
  SpinFor(200ms);  // the helper's subscription matches
  EXPECT_FALSE(PublishStatus()) << "a lifecycle publisher publishes only while active";
}

TEST(LocomotionStatus, TheLevelFollowsTheModeAndTheSource) {
  using integrated_bringup::LocomotionStatusLevel;
  LocomotionDiagLogPod s{};
  s.mode = static_cast<std::uint8_t>(Mode::kNominal);
  s.ref_source = static_cast<std::uint8_t>(Source::kIdle);
  EXPECT_EQ(LocomotionStatusLevel(s, false), DiagnosticStatus::OK)
      << "no MPC: the latched pose is the plan";
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::WARN)
      << "an MPC without a usable plan";
  s.ref_source = static_cast<std::uint8_t>(Source::kStand);
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::OK);
  s.ref_source = static_cast<std::uint8_t>(Source::kWalk);
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::OK);
  s.mode = static_cast<std::uint8_t>(Mode::kDegraded);
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::WARN);
  s.mode = static_cast<std::uint8_t>(Mode::kWaiting);
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::WARN);
  s.mode = static_cast<std::uint8_t>(Mode::kNominal);
  s.estop = true;
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::ERROR);
  s.estop = false;
  s.fault_latched = true;
  s.ref_source = static_cast<std::uint8_t>(Source::kFault);
  EXPECT_EQ(LocomotionStatusLevel(s, true), DiagnosticStatus::ERROR);
}

TEST(LocomotionStatus, EveryKeyHasADistinctNameAndEveryValueFormats) {
  std::set<std::string> names;
  LocomotionDiagLogPod s{};
  s.policy_age_us = 12345.0;
  rtc::mpc::FilteredCommand cmd{};
  cmd.v_x = 0.25;
  cmd.nonfinite_count = 3;
  cmd.ignored_axis_count = 4;
  integrated_bringup::LocomotionMpcCounters c{};
  c.solves = 7;
  for (std::size_t i = 0; i < integrated_bringup::kLocomotionStatusKeyCount; ++i) {
    const auto key = static_cast<LocomotionStatusKey>(i);
    const std::string name = integrated_bringup::LocomotionStatusKeyName(key);
    EXPECT_FALSE(name.empty());
    EXPECT_NE(name, "unknown");
    EXPECT_TRUE(names.insert(name).second) << name;
    char buf[integrated_bringup::kLocomotionStatusValueChars];
    integrated_bringup::FormatLocomotionStatusValue(key, s, cmd, c, buf, sizeof(buf));
    EXPECT_GT(std::strlen(buf), 0U) << name;
  }
  const auto value = [&](LocomotionStatusKey key) {
    char buf[integrated_bringup::kLocomotionStatusValueChars];
    integrated_bringup::FormatLocomotionStatusValue(key, s, cmd, c, buf, sizeof(buf));
    return std::string(buf);
  };
  EXPECT_EQ(value(LocomotionStatusKey::kPolicyAgeMs), "-1") << "no plan (plan_id 0)";
  s.plan_id = 9;
  EXPECT_EQ(value(LocomotionStatusKey::kPolicyAgeMs), "12.345");
  EXPECT_EQ(value(LocomotionStatusKey::kCmdVx), "0.25");
  EXPECT_EQ(value(LocomotionStatusKey::kSolves), "7");
  EXPECT_EQ(value(LocomotionStatusKey::kCmdNonFiniteTicks), "3");
  EXPECT_EQ(value(LocomotionStatusKey::kCmdIgnoredAxisTicks), "4");
}

TEST(LocomotionCommandConfig, TheTopicKeyIsOptionalAndChecked) {
  const auto refused = [](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    ExpectRefused(MpcConfig(), spoil, what);
  };
  refused([](YAML::Node& c) { c["velocity_command"]["topic"] = ""; }, "empty topic");
  refused([](YAML::Node& c) { c["velocity_command"].remove("topic"); }, "no topic");
  refused([](YAML::Node& c) { c["velocity_command"]["qos"] = 1; }, "unknown key");
  refused([](YAML::Node& c) { c["velocity_command"] = "g1/cmd_vel"; }, "not a map");
  const auto parsed = ParseLocomotionControllerConfig(MpcConfig());
  EXPECT_EQ(parsed.velocity_command_topic, "g1/cmd_vel");
  YAML::Node without = MpcConfig();
  without.remove("velocity_command");
  EXPECT_TRUE(ParseLocomotionControllerConfig(without).velocity_command_topic.empty());
}

TEST(LocomotionDiagLog, TheHeaderAndARowHaveTheSameColumns) {
  const std::vector<std::string> contacts{"a", "b"};
  const std::vector<std::string> joints{"j0", "j1", "j2"};
  const auto cols = integrated_bringup::LocomotionDiagLogColumnsFor(contacts, joints);
  std::ostringstream header;
  integrated_bringup::WriteLocomotionDiagLogHeader(header, contacts, joints, cols);
  std::ostringstream row;
  integrated_bringup::WriteLocomotionDiagLogRow(row, LocomotionDiagLogPod{}, cols);
  const auto count = [](const std::string& s) { return std::count(s.begin(), s.end(), ','); };
  EXPECT_EQ(count(header.str()), count(row.str()));
  EXPECT_NE(header.str().find(",ref_source,plan_id,policy_age_us,"), std::string::npos);
  EXPECT_NE(header.str().find(",cmd_vx,cmd_vy,cmd_wz,cmd_h,cmd_valid,gait_latest,ref_base_vx,"
                              "ref_base_vy,ref_base_vz,meas_contact_valid,plan_holds,"),
            std::string::npos);
  // The lane's force is simulator truth: it is in the truth log, not here.
  EXPECT_EQ(header.str().find("meas_fz"), std::string::npos);
  // The replay inputs, then the MPC lock-step,
  // then the level start, then the hand feedforward, then the rows the QP assembled, then the
  // observed contact, then the observer's own reading, then what the
  // plausibility check measured, appended last; an empty pod reads "no
  // sample, never received, free-run, nothing waited, no hand on
  // gravity, no joint box, no contact observation, no reading, nothing
  // checked".
  const std::string tail =
      ",cmd_input,cmd_deadman,est_imu_valid,est_imu_age_us,mpc_sync_lockstep,mpc_trigger_tick,"
      "mpc_wait_us,mpc_wait_count,mpc_pending_superseded,"
      "est_level,est_level_used,est_level_gated,"
      "hand_ff_mask,hand_gravity_age,hand_gravity_held,hand_ff_max_abs,"
      "anchor_err_a_x,anchor_err_a_y,anchor_err_a_z,anchor_err_a_rx,anchor_err_a_ry,"
      "anchor_err_a_rz,anchor_err_b_x,anchor_err_b_y,anchor_err_b_z,anchor_err_b_rx,"
      "anchor_err_b_ry,anchor_err_b_rz,anchor_acc_a_x,anchor_acc_a_y,anchor_acc_a_z,"
      "anchor_acc_a_rx,anchor_acc_a_ry,anchor_acc_a_rz,anchor_acc_b_x,anchor_acc_b_y,"
      "anchor_acc_b_z,anchor_acc_b_rx,anchor_acc_b_ry,anchor_acc_b_rz,"
      "jbox_width_min,jbox_width_joint,jbox_inverted,jbox_cut,jbox_viab,jbox_nonviable,"
      "soft_res_a,soft_res_b,obs_contact_loaded,obs_contact_valid,contact_phase_a,contact_phase_b,"
      "contact_early,contact_late,contact_timeouts,"
      "obs_fz_a,obs_fz_b,obs_contact_touch,obs_seed_ticks,"
      "sample_dq_max,sample_dq_joint,sample_quat_dist,sample_reject_joint,sample_reject_q,"
      "sample_reject_kind,sample_reject_n,sample_height,sample_hold_check,sample_hold_joint,"
      "sample_hold_dq_max,"
      "mpc_ref_psi0,mpc_ref_psi1,mpc_ref_psi1_wm,mpc_ref_anchor,mpc_ref_anchor_dx,"
      "mpc_ref_anchor_dy,mpc_ref_support_z,mpc_ref_base_z,"
      "support_holds,hold_caps,"
      "ref_sat_joints,ref_sat_dq_max,"
      "support_extend_ticks,"
      "mpc_ref_heading_err,"
      "dcm_why,dcm_cut,dcm_cut_least,dcm_candidates,dcm_remaining,dcm_cost_now,dcm_cost_best,"
      "dcm_dx,dcm_dy,dcm_dx_free,dcm_dy_free,dcm_schedule_id,"
      "dcm_shift,dcm_awaiting,dcm_revision,"
      "dcm_refused_time,dcm_refused_swing,dcm_refused_speed,dcm_reach_x,dcm_reach_y,"
      "fb_cap_scale,fb_cap_block,"
      "fb_base_vx,fb_base_vy,fb_base_vz,fb_base_wx,fb_base_wy,fb_base_wz,"
      "fb_wrench_a_fx,fb_wrench_a_fy,fb_wrench_a_fz,fb_wrench_a_tx,fb_wrench_a_ty,fb_wrench_a_tz,"
      "fb_wrench_b_fx,fb_wrench_b_fy,fb_wrench_b_fz,fb_wrench_b_tx,fb_wrench_b_ty,fb_wrench_b_tz,"
      "fb_push_scale";
  ASSERT_GE(header.str().size(), tail.size());
  EXPECT_EQ(header.str().substr(header.str().size() - tail.size()), tail);
  const std::string row_tail =
      ",0,-1,0,0,0,0,0,0,0,0,0,0,0,0"
      ",0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0"
      ",0,-1,-1,-1,-1,-1,0,0"
      ",-1,-1,-1,-1,-1,-1,-1"
      ",0,0,-1,-1"
      ",nan,-1,nan,-1,nan,0,0,nan,-1,-1,nan"
      ",nan,nan,nan,-1,nan,nan,nan,nan"             // the reference trace: no value
      ",-1,-1"                                      // the support hold: off
      ",-1,nan"                                     // the joint saturation: off
      ",-1"                                         // the support extension: off
      ",nan"                                        // the heading hold: off
      ",-1,-1,-1,-1,nan,nan,nan,nan,nan,nan,nan,0"  // the step planner: off
      ",0,0,0"                                      // no touch-down moved
      ",-1,-1,-1,-1,-1"                             // no candidate judged
      ",nan,-1"                                     // no feedback computed
      ",0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,nan";   // an empty pod's
  EXPECT_EQ(row.str().substr(row.str().size() - row_tail.size()), row_tail);
}

// The measured contact force: group c of the body's inference lane, fz at
// value 3, logged only while that group is fresh and the lane has the model's
// contact count.
class LocomotionContactForceLogTest : public LocomotionControllerTest {
 protected:
  void BringUpWithLane(int values_per_group) {
    YAML::Node cfg = ShippedConfig();
    auto devices = ShippedDevices(cfg);
    rtc::DeviceSensorLayout layout;
    layout.inference_values_per_group = values_per_group;
    devices.at("g1").sensor_layout = layout;
    ConfigureWithDevices(cfg, devices);
    Activate();
    MakeStanding();
  }

  void SetLane(int groups, int stride) {
    auto& body = state_.devices[kBody];
    body.num_inference_groups = groups;
    for (int g = 0; g < groups; ++g) {
      const auto at = static_cast<std::size_t>(g * stride);
      body.inference_data[at + 3] = -150.0F - static_cast<float>(g);
      body.inference_enable[static_cast<std::size_t>(g)] = true;
    }
  }
};

TEST_F(LocomotionContactForceLogTest, AFreshGroupSetsItsBitAndAStaleOneClearsIt) {
  BringUpWithLane(7);
  SetLane(2, 7);
  TickFor(1);
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.meas_contact_valid, 0b11U);
  state_.devices[kBody].inference_enable[1] = false;  // the value is held, the flag drops
  TickFor(1);
  EXPECT_EQ(ctrl_->LastDiag().meas_contact_valid, 0b01U);
}

TEST_F(LocomotionContactForceLogTest, ALaneThatDoesNotFitTheContactsHasNoBit) {
  BringUpWithLane(7);
  SetLane(3, 7);  // a group count other than the model's two contacts
  TickFor(1);
  EXPECT_EQ(ctrl_->LastDiag().meas_contact_valid, 0U);
}

TEST_F(LocomotionContactForceLogTest, ALaneTooNarrowForAForceHasNoBit) {
  BringUpWithLane(3);
  SetLane(2, 3);
  TickFor(1);
  EXPECT_EQ(ctrl_->LastDiag().meas_contact_valid, 0U);
}

TEST_F(LocomotionContactForceLogTest, NoSensorLayoutIsNoLane) {
  BringUp();  // the rig's device configs carry no sensor_layout
  SetLane(2, 7);
  TickFor(1);
  EXPECT_EQ(ctrl_->LastDiag().meas_contact_valid, 0U);
}

// ── R-tier columns (locomotion-controller.md "Log tiers") ──────────────────

// wrench_des is the λ target the QP was handed on that tick, per contact at
// its own offset; NaN on a tick the QP did not run.
void ExpectWrenchDesIsTheQpTarget(const LocomotionController& ctrl, const YAML::Node& cfg) {
  const auto& d = ctrl.LastDiag();
  const Eigen::VectorXd& lambda = ctrl.Reference().lambda_des;
  Eigen::Index offset = 0;
  const YAML::Node contacts = cfg["model"]["contacts"];
  for (std::size_t c = 0; c < contacts.size(); ++c) {
    const int dim = contacts[c]["dim"].as<int>();
    for (int k = 0; k < 6; ++k) {
      const double got = d.wrench_des[c * 6 + static_cast<std::size_t>(k)];
      if (k < dim) {
        EXPECT_TRUE(rtc::testing::BitsEqual(got, lambda(offset + k))) << c << ' ' << k;
      } else {
        EXPECT_TRUE(std::isnan(got)) << "a point contact has no moment: " << c << ' ' << k;
      }
    }
    offset += dim;
  }
}

void ExpectWrenchDesNaN(const LocomotionController& ctrl) {
  for (const double x : ctrl.LastDiag().wrench_des) {
    EXPECT_TRUE(std::isnan(x));
  }
}

TEST_F(LocomotionMpcTest, WrenchDesIsTheStandPlansTargetTheQpWasHanded) {
  BringUpWithStub();
  ReachStand();
  for (int k = 0; k < 20; ++k) {
    last_out_ = Tick();
    ASSERT_EQ(ctrl_->Source(), Source::kStand);
    ASSERT_EQ(LastMode(), Mode::kNominal);
    ExpectWrenchDesIsTheQpTarget(*ctrl_, cfg_);
  }
  // The MPC's own record: its last attempt, published, after the plan the
  // WBC follows at the latest; seq never goes back.
  const auto& m = ctrl_->LastDiag().mpc_last;
  EXPECT_GT(m.seq, 0U);
  EXPECT_EQ(m.outcome, rtc::mpc::SolveOutcome::kPublished);
  EXPECT_GE(m.plan_id, ctrl_->LastDiag().plan_id);
  std::uint64_t seq = m.seq;
  for (int k = 0; k < 20; ++k) {
    last_out_ = Tick();
    EXPECT_GE(ctrl_->LastDiag().mpc_last.seq, seq);
    seq = ctrl_->LastDiag().mpc_last.seq;
  }
}

// Idle (no MPC): the lever-rule static share, with one point contact (dim 3)
// beside a 6-dim one so a wrong offset shows.
TEST_F(LocomotionMpcTest, WrenchDesUnderIdleWithAPointContact) {
  YAML::Node cfg = YAML::Clone(ShippedConfig());
  cfg["model"]["contacts"][0]["dim"] = 3;
  Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_wrench_des");
  Activate();
  MakeStanding();
  for (int k = 0; k < 5; ++k) {
    last_out_ = Tick();
  }
  ASSERT_EQ(LastMode(), Mode::kNominal);
  ASSERT_EQ(ctrl_->Source(), Source::kIdle);
  ExpectWrenchDesIsTheQpTarget(*ctrl_, cfg);
  EXPECT_EQ(ctrl_->LastDiag().mpc_last.seq, 0U) << "no MPC, no record";
  EXPECT_EQ(ctrl_->LastDiag().mpc_last.outcome, rtc::mpc::SolveOutcome::kNone);
}

TEST_F(LocomotionMpcTest, WrenchDesIsNaNWhenTheQpDidNotRun) {
  Configure(ShippedConfig(), rclcpp::NodeOptions{}, "test_locomotion_wrench_nan");
  Activate();
  last_out_ = ctrl_->Compute(state_);  // no lane yet: waiting
  ASSERT_EQ(LastMode(), Mode::kWaiting);
  ExpectWrenchDesNaN(*ctrl_);
  MakeStanding();
  last_out_ = Tick();
  ASSERT_EQ(LastMode(), Mode::kNominal);
  last_out_ = StaleTick();  // a short source drop: the hold
  ASSERT_EQ(LastMode(), Mode::kDegraded);
  ExpectWrenchDesNaN(*ctrl_);
  for (int k = 0; k < 8; ++k) {
    last_out_ = StaleTick();
  }
  ASSERT_EQ(LastMode(), Mode::kFault);
  last_out_ = Tick();  // latched: damping, no QP
  ASSERT_EQ(LastMode(), Mode::kFault);
  ExpectWrenchDesNaN(*ctrl_);
}

// servo_kp / servo_kd are kp (q_cmd − q) and kd (v_cmd − q̇) from the tick's own
// inputs and the wire's two targets, each one (v_cmd is 0 under
// velocity_target: zero and under damping); their sum is tau_servo to rounding;
// under damping the kp term is 0.
TEST_F(LocomotionMpcTest, TheServoSplitIsItsTwoTerms) {
  Configure(ShippedConfig(), rclcpp::NodeOptions{}, "test_locomotion_servo_split");
  Activate();
  MakeStanding();
  const auto kp = cfg_["pd_feedforward"]["kp"].as<std::vector<double>>();
  const auto kd = cfg_["pd_feedforward"]["kd"].as<std::vector<double>>();
  auto& body = state_.devices[kBody];
  for (int c = 0; c < body.num_channels; ++c) {
    body.velocities[static_cast<std::size_t>(c)] = 0.01 * (c + 1) * (c % 2 == 0 ? 1.0 : -1.0);
  }
  const auto check = [&](bool damping) {
    const auto& d = ctrl_->LastDiag();
    const auto& out = last_out_.devices[kBody];
    for (std::size_t i = 0; i < kp.size(); ++i) {
      const double q = body.positions[i];
      const double v = body.velocities[i];
      EXPECT_TRUE(rtc::testing::BitsEqual(d.servo_kp[i], kp[i] * (out.commands[i] - q))) << i;
      EXPECT_TRUE(rtc::testing::BitsEqual(d.servo_kd[i], kd[i] * (out.pd_velocities[i] - v))) << i;
      const double sum = d.servo_kp[i] + d.servo_kd[i];
      EXPECT_LE(std::abs(d.tau_servo[i] - sum),
                1e-12 * std::max(1.0, std::abs(d.servo_kp[i]) + std::abs(d.servo_kd[i])))
          << i;
      if (damping) {
        EXPECT_EQ(out.pd_velocities[i], 0.0) << "damping sends no velocity target: " << i;
        EXPECT_EQ(d.servo_kp[i], 0.0) << "damping commands the measured q: " << i;
      }
    }
  };
  for (int k = 0; k < 3; ++k) {
    last_out_ = Tick();
  }
  ASSERT_EQ(LastMode(), Mode::kNominal);
  EXPECT_EQ(ctrl_->LastDiag().state_source, 0U) << "truth";
  check(false);
  for (int k = 0; k < 9; ++k) {
    last_out_ = StaleTick();
  }
  last_out_ = Tick();
  ASSERT_EQ(LastMode(), Mode::kFault);
  check(true);
}

TEST_F(LocomotionMpcTest, TheStateSourceColumnIsOneUnderTheEstimator) {
  YAML::Node cfg = YAML::Clone(ShippedConfig());
  cfg["estimator"]["source"] = "inekf";
  Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_state_source");
  Activate();
  MakeStanding();
  last_out_ = Tick();
  EXPECT_EQ(ctrl_->LastDiag().state_source, 1U);
}

// ── velocity_command.type joy (and the Twist path's sample, unchanged) ──────

// The Twist callback's whole sample, bit for bit: the six axes as sent (also
// NaN, ±inf, −0.0, a denormal and 1e300 — the filter, not the callback, judges
// them), sequence + 1, the receive time between the steady clock before and
// after the call, and the source fields at their Twist values.
TEST_F(LocomotionCommandTest, TheTwistCallbackStoresTheWholeSampleUnchanged) {
  BringUpSpinning();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<std::array<double, 6>, 8> fixtures{{
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {1.0, 1.0, 1.0, 1.0, 1.0, 1.0},
      {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0},
      {nan, 0.5, -0.25, nan, 0.0, nan},
      {inf, -inf, 0.125, inf, -inf, 2.0},
      {-0.0, -0.0, -0.0, -0.0, -0.0, -0.0},
      {4.9e-324, -4.9e-324, 2.2e-308, 0.0, 0.0, 1e-310},
      {1e300, -1e300, 1e300, -1e300, 1e300, -1e300},
  }};
  for (std::size_t i = 0; i < fixtures.size(); ++i) {
    SCOPED_TRACE(i);
    const auto& f = fixtures[i];
    geometry_msgs::msg::Twist t;
    t.linear.x = f[0];
    t.linear.y = f[1];
    t.linear.z = f[2];
    t.angular.x = f[3];
    t.angular.y = f[4];
    t.angular.z = f[5];
    const auto before = LocomotionControllerTestAccess::RawCommand(*ctrl_);
    const std::int64_t t0 = rtc::SteadyNowNs();
    LocomotionControllerTestAccess::OnTwist(*ctrl_, t);
    const std::int64_t t1 = rtc::SteadyNowNs();
    const auto s = LocomotionControllerTestAccess::RawCommand(*ctrl_);
    const std::array<double, 6> got{s.twist.linear_x,  s.twist.linear_y,  s.twist.linear_z,
                                    s.twist.angular_x, s.twist.angular_y, s.twist.angular_z};
    EXPECT_EQ(std::memcmp(got.data(), f.data(), sizeof(got)), 0) << "the axes bit for bit";
    EXPECT_EQ(s.sequence, before.sequence + 1);
    EXPECT_GE(s.recv_steady_ns, t0);
    EXPECT_LE(s.recv_steady_ns, t1);
    EXPECT_EQ(s.source.input, 0U);
    EXPECT_EQ(s.source.deadman, -1);
    EXPECT_EQ(s.source.joy_rejects, 0U);
  }
}

class LocomotionJoyCommandTest : public LocomotionCommandTest {
 protected:
  static constexpr const char* kJoyTopic = "/g1/joy";
  static constexpr std::size_t kLefty = 1;
  static constexpr std::size_t kDeadman = 9;  // leftshoulder

  void SetUp() override {
    LocomotionCommandTest::SetUp();
    joy_pub_ = helper_->create_publisher<sensor_msgs::msg::Joy>(kJoyTopic, rclcpp::QoS(1));
  }

  // The stick scale these cases expect is their own, not the shipped limit.
  static YAML::Node JoyMpcConfig() {
    YAML::Node cfg = MpcConfig();
    SetJoyCommand(cfg);
    cfg["command"]["v_max"] = std::vector<double>{2.0, 1.2, 1.0};
    return cfg;
  }

  static sensor_msgs::msg::Joy Joy(float lefty, int deadman) {
    sensor_msgs::msg::Joy j;
    j.axes.assign(6, 0.0F);
    j.buttons.assign(21, 0);
    j.axes[kLefty] = lefty;
    j.buttons[kDeadman] = deadman;
    return j;
  }

  // Spin, tick and publish `joy` at 50 Hz until `done` holds or `deadline`
  // passes; whether it held.
  bool SpinUntil(const std::function<bool()>& done, std::chrono::milliseconds deadline,
                 const sensor_msgs::msg::Joy* joy) {
    const auto end = std::chrono::steady_clock::now() + deadline;
    auto next_pub = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (joy != nullptr && std::chrono::steady_clock::now() >= next_pub) {
        joy_pub_->publish(*joy);
        next_pub += 20ms;
      }
      executor_.spin_some(1ms);
      last_out_ = Tick();
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return done();
  }

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
};

// The Joy callback's sample: every message — a zero one too (released,
// too short, a NaN axis) — refreshes the receive time on the steady clock and
// the sequence; header.stamp is not read (an hour off either way changes
// nothing); deadman and rejects ride in the sample.
TEST_F(LocomotionJoyCommandTest, TheJoyCallbackStoresEveryMessageWithItsReceiveTime) {
  BringUpSpinning(JoyMpcConfig());
  auto nan_axis = Joy(std::numeric_limits<float>::quiet_NaN(), 1);
  auto too_short = Joy(0.25F, 1);
  too_short.buttons.resize(5);

  struct Case {
    sensor_msgs::msg::Joy msg;
    double vx;
    int deadman;
    std::uint64_t reject;
  };

  const std::vector<Case> cases{
      {Joy(0.25F, 1), 0.5, 1, 0}, {Joy(0.25F, 0), 0.0, 0, 0}, {Joy(0.25F, 2), 0.0, 0, 0},
      {nan_axis, 0.0, 1, 1},      {too_short, 0.0, -1, 1},
  };
  for (const std::int32_t stamp_sec : {0, 3600, -3600}) {
    for (std::size_t i = 0; i < cases.size(); ++i) {
      SCOPED_TRACE(std::to_string(stamp_sec) + " / " + std::to_string(i));
      sensor_msgs::msg::Joy msg = cases[i].msg;
      msg.header.stamp.sec = stamp_sec;
      const auto before = LocomotionControllerTestAccess::RawCommand(*ctrl_);
      const std::int64_t t0 = rtc::SteadyNowNs();
      LocomotionControllerTestAccess::OnJoy(*ctrl_, msg);
      const std::int64_t t1 = rtc::SteadyNowNs();
      const auto s = LocomotionControllerTestAccess::RawCommand(*ctrl_);
      EXPECT_EQ(s.twist.linear_x, cases[i].vx);
      EXPECT_EQ(s.twist.linear_y, 0.0);
      EXPECT_EQ(s.twist.angular_z, 0.0);
      EXPECT_EQ(s.sequence, before.sequence + 1);
      EXPECT_GE(s.recv_steady_ns, t0);
      EXPECT_LE(s.recv_steady_ns, t1);
      EXPECT_EQ(s.source.input, 1U);
      EXPECT_EQ(s.source.deadman, cases[i].deadman);
      EXPECT_EQ(s.source.joy_rejects, before.source.joy_rejects + cases[i].reject);
    }
  }
}

TEST_F(LocomotionJoyCommandTest, OnlyTheConfiguredSubscriptionExists) {
  BringUpSpinning(JoyMpcConfig());
  ASSERT_TRUE(
      SpinUntil([this] { return helper_->count_subscribers(kJoyTopic) == 1U; }, 2000ms, nullptr));
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 0U);
  EXPECT_TRUE(ctrl_->VelocityCommandSubscribed());
  EXPECT_EQ(ctrl_->LastCommandSource().input, 1U) << "tagged joy before the first message";
  EXPECT_EQ(ctrl_->LastCommandSource().deadman, 0);
}

TEST_F(LocomotionJoyCommandTest, ACleanupReleasesTheJoySubscription) {
  BringUpSpinning(JoyMpcConfig());
  ASSERT_TRUE(
      SpinUntil([this] { return helper_->count_subscribers(kJoyTopic) == 1U; }, 2000ms, nullptr));
  Deactivate();
  ASSERT_EQ(ctrl_->on_cleanup(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
  EXPECT_FALSE(ctrl_->VelocityCommandSubscribed());
  EXPECT_TRUE(
      SpinUntil([this] { return helper_->count_subscribers(kJoyTopic) == 0U; }, 2000ms, nullptr));
}

TEST_F(LocomotionJoyCommandTest, TheTwistModeHasNoJoySubscription) {
  BringUpSpinning();
  SpinFor(200ms);
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 1U);
  EXPECT_EQ(helper_->count_subscribers(kJoyTopic), 0U);
  EXPECT_EQ(ctrl_->LastCommandSource().input, 0U);
  EXPECT_EQ(ctrl_->LastCommandSource().deadman, -1);
}

TEST_F(LocomotionJoyCommandTest, WithoutAnMpcNothingIsSubscribed) {
  YAML::Node cfg = JoyMpcConfig();
  cfg["mpc"]["enabled"] = false;
  Configure(cfg, rclcpp::NodeOptions{}, "test_locomotion_mpc");
  SpinController();
  SpinFor(200ms);
  EXPECT_FALSE(ctrl_->VelocityCommandSubscribed());
  EXPECT_EQ(helper_->count_subscribers(kJoyTopic), 0U);
  EXPECT_EQ(helper_->count_subscribers(kTwistTopic), 0U);
  EXPECT_EQ(ctrl_->LastCommandSource().input, 0U) << "no Joy subscription: not tagged joy";
  EXPECT_EQ(ctrl_->LastCommandSource().deadman, -1);
}

TEST_F(LocomotionJoyCommandTest, AJoyReachesTheFilterAndThePlanner) {
  BringUpSpinning(JoyMpcConfig());
  ReachStand();
  const auto seq0 = stub_->horizon_command_sequence.load();
  const auto joy = Joy(0.15F, 1);  // 0.15 × v_max 2.0 = 0.3 m/s
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &joy))
      << ctrl_->LastCommand().v_x;
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.fresh);
  EXPECT_EQ(cmd.v_y, 0.0);
  const auto source = ctrl_->LastCommandSource();
  EXPECT_EQ(source.input, 1U);
  EXPECT_EQ(source.deadman, 1);
  EXPECT_EQ(source.joy_rejects, 0U);
  ASSERT_TRUE(SpinUntil(
      [&] {
        return stub_->horizon_command_sequence.load() > seq0 &&
               std::abs(stub_->horizon_base_vx.load() - ctrl_->LastCommand().v_x) <= 0.02;
      },
      2000ms, &joy))
      << "the planner's node 0 base velocity follows the command";
  last_out_ = Tick();
  EXPECT_EQ(ctrl_->LastDiag().cmd_input, 1U);
  EXPECT_EQ(ctrl_->LastDiag().cmd_deadman, 1);
}

TEST_F(LocomotionJoyCommandTest, ReleasingTheDeadmanStopsAsAFreshCommand) {
  BringUpSpinning(JoyMpcConfig());
  const auto go = Joy(0.15F, 1);
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &go));
  const auto stale0 = ctrl_->LastCommand().stale_count;
  const auto released = Joy(0.15F, 0);  // the stick still pushed, the deadman let go
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x) < 1e-3; }, 2000ms, &released));
  const auto cmd = ctrl_->LastCommand();
  EXPECT_TRUE(cmd.fresh) << "a released deadman is a command, not silence";
  EXPECT_EQ(cmd.stale_count - stale0, 0U);
  EXPECT_EQ(ctrl_->LastCommandSource().deadman, 0);
  ASSERT_TRUE(PublishStatus());
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdInput), "1");
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdDeadman), "0");
}

TEST_F(LocomotionJoyCommandTest, ASilentPadStopsThroughStale) {
  BringUpSpinning(JoyMpcConfig());
  const auto go = Joy(0.15F, 1);
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &go));
  const auto stale0 = ctrl_->LastCommand().stale_count;
  // nothing published with the deadman still held: stale after command.t_stale
  ASSERT_TRUE(SpinUntil(
      [this] {
        const auto c = ctrl_->LastCommand();
        return std::abs(c.v_x) < 1e-3 && !c.fresh;
      },
      2000ms, nullptr));
  EXPECT_GT(ctrl_->LastCommand().stale_count - stale0, 0U);
}

TEST_F(LocomotionJoyCommandTest, AnUnreadableJoyIsZeroAndCounted) {
  BringUpSpinning(JoyMpcConfig());
  const auto go = Joy(0.15F, 1);
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &go));
  auto bad = Joy(std::numeric_limits<float>::quiet_NaN(), 1);
  ASSERT_TRUE(SpinUntil(
      [this] {
        return std::abs(ctrl_->LastCommand().v_x) < 1e-3 &&
               ctrl_->LastCommandSource().joy_rejects > 0U;
      },
      2000ms, &bad))
      << "unlike a Twist, a NaN axis does not hold the last value";
  EXPECT_TRUE(ctrl_->LastCommand().fresh);
  const auto rejects = ctrl_->LastCommandSource().joy_rejects;
  ASSERT_TRUE(PublishStatus());
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdJoyRejects), std::to_string(rejects));
}

TEST_F(LocomotionJoyCommandTest, AReactivationStartsFromRestInJoyMode) {
  BringUpSpinning(JoyMpcConfig());
  const auto go = Joy(0.15F, 1);
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &go));
  Deactivate();
  SpinFor(100ms);
  Activate();
  const auto cmd = ctrl_->LastCommand();
  EXPECT_EQ(cmd.sequence, 0U);
  EXPECT_FALSE(cmd.valid);
  EXPECT_EQ(cmd.v_x, 0.0) << "nothing from the last session";
  EXPECT_EQ(ctrl_->LastCommandSource().input, 1U);
  EXPECT_EQ(ctrl_->LastCommandSource().deadman, 0);
  EXPECT_EQ(ctrl_->LastCommandSource().joy_rejects, 0U);
  EXPECT_EQ(helper_->count_subscribers(kJoyTopic), 1U);
  ASSERT_TRUE(
      SpinUntil([this] { return std::abs(ctrl_->LastCommand().v_x - 0.3) <= 0.02; }, 2000ms, &go));
}

TEST_F(LocomotionCommandTest, TheStatusTopicCarriesTheTwistSourceKeys) {
  BringUpSpinning();
  const auto twist = Twist(0.3);
  SpinFor(300ms, &twist);
  ASSERT_TRUE(PublishStatus());
  ASSERT_EQ(last_status_.values.size(), integrated_bringup::kLocomotionStatusKeyCount);
  EXPECT_EQ(last_status_.values[static_cast<std::size_t>(LocomotionStatusKey::kCmdInput)].key,
            "cmd_input");
  EXPECT_EQ(last_status_.values[static_cast<std::size_t>(LocomotionStatusKey::kCmdDeadman)].key,
            "cmd_deadman");
  EXPECT_EQ(last_status_.values[static_cast<std::size_t>(LocomotionStatusKey::kCmdJoyRejects)].key,
            "cmd_joy_rejects");
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdInput), "0");
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdDeadman), "-1");
  EXPECT_EQ(Value(LocomotionStatusKey::kCmdJoyRejects), "0");
  last_out_ = Tick();
  EXPECT_EQ(ctrl_->LastDiag().cmd_input, 0U);
  EXPECT_EQ(ctrl_->LastDiag().cmd_deadman, -1);
}

// ── The observed contact (contact_observation) ───────────────────────────────

// The gate on the rig: the stub's plan mask is the schedule, the body's force
// lane the observation. The windows are far longer than any test, so a tick
// count never decides an outcome here (test_contact_gate.cpp has the counts).
// The support hold (shipped on) is off unless a test turns it on: it needs the
// late wait, and keeps down a sole the plan lifts.
class LocomotionContactGateTest : public LocomotionMpcTest {
 protected:
  static YAML::Node GateConfig(bool early, bool late) {
    YAML::Node cfg = MpcConfig();
    YAML::Node co = cfg["contact_observation"];
    co["source"] = "force_lane";
    co["load_threshold_n"] = 20.0;
    co["confirm_ticks"] = 1;
    co["early"] = early;
    co["late"] = late;
    co["early_window_s"] = 100.0;
    co["late_grace_s"] = 0.0;
    co["late_timeout_s"] = 100.0;
    co["settle_s"] = 0.0;
    co["support_hold"]["enabled"] = false;
    return cfg;
  }

  void BringUpWithLane(const YAML::Node& cfg) {
    const auto devices = ShippedLaneDevices(cfg);
    stride_ = static_cast<std::size_t>(devices.at("g1").sensor_layout->inference_values_per_group);
    ConfigureWithDevices(cfg, devices, rclcpp::NodeOptions{}, "test_locomotion_contact_gate");
    ASSERT_TRUE(ctrl_->MpcEnabled());
    stub_ = SpawnStandingStub(*ctrl_);
    ASSERT_NE(stub_, nullptr);
    Activate();
    MakeStanding();
    state_.devices[kBody].num_inference_groups = 2;
    SetForce(0, 150.0);
    SetForce(1, 150.0);
  }

  // The floor on sole `c` with `fz` [N] (the lane holds foot-on-floor).
  void SetForce(std::size_t c, double fz) {
    state_.devices[kBody].inference_data[c * stride_ + 3] = static_cast<float>(-fz);
  }

  // A tick with the force lane stamped now, like every other lane.
  rtc::ControllerOutput LaneTick() {
    auto& body = state_.devices[kBody];
    const int64_t now = NowNs();
    for (std::size_t c = 0; c < 2; ++c) {
      body.inference_enable[c] = true;
      body.inference_recv_steady_ns[c] = now;
    }
    return Tick();
  }

  bool LaneTickUntil(const std::function<bool()>& done) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < end) {
      last_out_ = LaneTick();
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return false;
  }

  bool Applied(std::uint32_t mask) {
    return LaneTickUntil([this, mask] { return ctrl_->LastDiag().contact_mask == mask; });
  }

  int Phase(std::size_t c) const {
    const std::int32_t p = ctrl_->LastDiag().contact_phases;
    return p < 0 ? -1 : (p >> static_cast<int>(4 * c)) & 0xF;
  }

  Eigen::Matrix<double, 6, 1> Stiffness(std::size_t c) const {
    return LocomotionControllerTestAccess::AnchorStiffness(*ctrl_, c);
  }

  // Sole 1 planned back into contact with no load on it: the wait.
  void ReachTheWait() {
    ASSERT_TRUE(LaneTickUntil([this] { return Standing(); })) << SourceName();
    stub_->mask = 0b01U;
    SetForce(1, 0.0);
    ASSERT_TRUE(Applied(0b01U)) << SourceName();
    stub_->mask = 0b11U;
    ASSERT_TRUE(Applied(0b11U)) << SourceName();
    ASSERT_EQ(Phase(1), 3) << "waiting";
    ASSERT_EQ(Stiffness(1), Vec6::Zero());
  }

  using Vec6 = Eigen::Matrix<double, 6, 1>;
  std::size_t stride_{0};
};

// Without an observation (`source: none`, the rig's) nothing of it runs,
// whatever the lane says.
TEST_F(LocomotionContactGateTest, WithoutAnObservationTheContactsAreThePlansMask) {
  YAML::Node cfg = MpcConfig();
  ASSERT_EQ(cfg["contact_observation"]["source"].as<std::string>(), "none");
  BringUpWithLane(cfg);
  ASSERT_TRUE(LaneTickUntil([this] { return Standing(); })) << SourceName();
  stub_->mask = 0b01U;  // both soles loaded, sole 1 planned off
  ASSERT_TRUE(Applied(0b01U)) << SourceName();
  stub_->mask = 0b11U;
  SetForce(1, 0.0);  // planned on, no load
  ASSERT_TRUE(Applied(0b11U)) << SourceName();
  LaneTick();
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.obs_contact_loaded, -1);
  EXPECT_EQ(d.obs_contact_valid, -1);
  EXPECT_EQ(d.contact_phases, -1);
  EXPECT_EQ(d.contact_early, -1);
  EXPECT_EQ(d.contact_late, -1);
  EXPECT_EQ(d.contact_timeouts, -1);
  EXPECT_EQ(Stiffness(0), Vec6::Ones());
  EXPECT_EQ(Stiffness(1), Vec6::Ones());
}

TEST_F(LocomotionContactGateTest, APlannedContactWaitsForItsLoadAndIsThenAnchoredAnew) {
  BringUpWithLane(GateConfig(/*early=*/false, /*late=*/true));
  ReachTheWait();
  {
    const auto& d = ctrl_->LastDiag();
    EXPECT_EQ(d.obs_contact_valid, 0b11);
    EXPECT_EQ(d.obs_contact_loaded, 0b01);
    EXPECT_EQ(Phase(0), 0);
    EXPECT_EQ(Stiffness(0), Vec6::Ones());
    const auto& c = LocomotionControllerTestAccess::Contacts(*ctrl_);
    EXPECT_TRUE(c.contacts[1].active) << "closed as planned";
    EXPECT_EQ(c.active_count, 2);
  }
  // The robot moves while the anchor does not pull: both anchors are off the
  // soles now, by the base's step.
  state_.devices[kBody].base_pose[2] += 0.004;
  ASSERT_TRUE(LaneTickUntil([this] {
    const auto& d = ctrl_->LastDiag();
    return std::abs(d.anchor_err[2]) > 1e-3 && std::abs(d.anchor_err[6 + 2]) > 1e-3;
  })) << SourceName();
  ASSERT_EQ(Phase(1), 3);
  // The load: sole 1's anchor is taken where the foot is, sole 0's stays.
  SetForce(1, 150.0);
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(1) == 0; })) << SourceName();
  const auto& d = ctrl_->LastDiag();
  EXPECT_LE(std::abs(d.anchor_err[6 + 2]), 1e-12);
  EXPECT_GT(std::abs(d.anchor_err[2]), 1e-3);
  EXPECT_EQ(Stiffness(1), Vec6::Ones());
  EXPECT_EQ(d.contact_timeouts, 0);
  EXPECT_EQ(d.contact_late, 1);
  EXPECT_EQ(d.contact_early, 0);
  EXPECT_EQ(d.contact_mask, 0b11U);
}

TEST_F(LocomotionContactGateTest, ASwingFootUnderLoadClosesItsContactBeforeThePlanDoes) {
  YAML::Node cfg = GateConfig(/*early=*/true, /*late=*/false);
  cfg["contact_observation"]["early_window_s"] = 0.3;
  BringUpWithLane(cfg);
  ASSERT_TRUE(LaneTickUntil([this] { return Standing(); })) << SourceName();
  // Lifted, then under load while the plan's touch-down is 0.98 s ahead: outside
  // the window.
  stub_->touch_down_node = 28;
  stub_->mask = 0b01U;
  SetForce(1, 0.0);
  ASSERT_TRUE(Applied(0b01U)) << SourceName();
  SetForce(1, 150.0);
  LaneTick();
  ASSERT_EQ(Phase(1), 1) << "swing";
  EXPECT_EQ(ctrl_->LastDiag().contact_mask, 0b01U);
  // A plan that brings it forward to 0.28 s: inside, on the first swing.
  stub_->touch_down_node = 8;
  ASSERT_TRUE(Applied(0b11U)) << SourceName();
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(ctrl_->LastPlanSample().contact_mask, 0b01U) << "the plan still swings it";
  EXPECT_EQ(Phase(1), 2) << "early";
  EXPECT_EQ(d.contact_early, 1);
  EXPECT_EQ(LocomotionControllerTestAccess::EstimatorPrior(*ctrl_), 0b11U)
      << "the force lane's estimator prior is the mask the QP held";
  EXPECT_EQ(ctrl_->Source(), Source::kWalk);
  const auto& c = LocomotionControllerTestAccess::Contacts(*ctrl_);
  EXPECT_TRUE(c.contacts[1].active);
  EXPECT_EQ(c.active_count, 2);
  // The plan's own touch-down takes it over.
  stub_->mask = 0b11U;
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(1) == 0; })) << SourceName();
  EXPECT_EQ(ctrl_->LastDiag().contact_mask, 0b11U);
  EXPECT_EQ(ctrl_->LastDiag().contact_early, 1);
}

// Off the plan's schedule (a restarted stream, a lost plan) nothing is waited
// on and every anchor pulls with its full gains.
TEST_F(LocomotionContactGateTest, ARestartedStreamEndsTheWait) {
  BringUpWithLane(GateConfig(/*early=*/true, /*late=*/true));
  ReachTheWait();
  ctrl_->TriggerEstop();
  last_out_ = LaneTick();
  EXPECT_EQ(ctrl_->Source(), Source::kIdle);
  EXPECT_EQ(Phase(1), 0);
  EXPECT_EQ(Stiffness(0), Vec6::Ones());
  EXPECT_EQ(Stiffness(1), Vec6::Ones());
  EXPECT_EQ(ctrl_->LastDiag().contact_mask, 0b11U);
  // Back on a plan with both soles planned and sole 1 still without load:
  // held as planned — no swing came before it.
  ctrl_->ClearEstop();
  ASSERT_TRUE(LaneTickUntil([this] { return Standing(); })) << SourceName();
  EXPECT_EQ(Phase(1), 0);
  EXPECT_EQ(Stiffness(1), Vec6::Ones());
}

// support_hold: while sole 1 waits, sole 0, lifted by the plan meanwhile, stays
// down. The load ends it: the gait in force (stance) plans no support after a
// touch-down, so nothing is held after it.
TEST_F(LocomotionContactGateTest, TheSupportHoldHoldsTheOtherSoleWhileOneWaits) {
  YAML::Node cfg = GateConfig(/*early=*/false, /*late=*/true);
  YAML::Node sh = cfg["contact_observation"]["support_hold"];
  sh["enabled"] = true;
  sh["hold_max_s"] = 50.0;
  BringUpWithLane(cfg);
  ReachTheWait();
  stub_->mask = 0b10U;  // the plan lifts sole 0 while sole 1 waits
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(0) == 5; })) << SourceName();
  for (int k = 0; k < 10; ++k) {
    last_out_ = LaneTick();
    EXPECT_EQ(ctrl_->LastDiag().contact_mask, 0b11) << "sole 0 held, tick " << k;
    EXPECT_EQ(Phase(0), 5) << k;
    EXPECT_EQ(LocomotionControllerTestAccess::EstimatorPrior(*ctrl_) & 0b01U, 0b01U)
        << "the estimator's prior holds it too, tick " << k;
  }
  EXPECT_EQ(ctrl_->LastDiag().support_holds, 1);
  SetForce(1, 150.0);
  ASSERT_TRUE(Applied(0b10U)) << SourceName();
  EXPECT_EQ(Phase(1), 0);
  EXPECT_EQ(Phase(0), 1) << "lifted once sole 1 is down";
  EXPECT_EQ(ctrl_->LastDiag().hold_caps, 0);
}

// support_hold: after the late load sole 0 stays down for the support the
// followed plan names, and the snapshot names that plan's schedule.
TEST_F(LocomotionContactGateTest, TheSupportHoldRunsForThePlansSupport) {
  constexpr int kHeld = 25;
  YAML::Node cfg = GateConfig(/*early=*/false, /*late=*/true);
  YAML::Node sh = cfg["contact_observation"]["support_hold"];
  sh["enabled"] = true;
  sh["hold_max_s"] = 50.0;
  BringUpWithLane(cfg);
  stub_->landing_support = (kHeld + 0.5) * LocomotionControllerTestAccess::TickS(*ctrl_);
  stub_->revision = 5;
  ReachTheWait();
  EXPECT_TRUE(LaneTickUntil([this] {
    const auto f = LocomotionControllerTestAccess::MpcState(*ctrl_).contacts;
    return f.schedule_revision == 5U && f.waiting == 0b10U;
  }));
  stub_->mask = 0b10U;  // the plan lifts sole 0 while sole 1 waits
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(0) == 5; })) << SourceName();
  SetForce(1, 150.0);
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(1) != 3; })) << SourceName();
  int held = 0;  // from the touch-down's own tick on
  while (Phase(0) == 5 && held < 10 * kHeld) {
    ++held;
    last_out_ = LaneTick();
  }
  EXPECT_EQ(held, kHeld);
}

// support_hold: the snapshot says how much longer the
// support is to be — the wait so far, kept after the load for the next one.
TEST_F(LocomotionContactGateTest, TheMpcIsAskedToLengthenTheSupportByTheWait) {
  YAML::Node cfg = GateConfig(/*early=*/false, /*late=*/true);
  YAML::Node sh = cfg["contact_observation"]["support_hold"];
  sh["enabled"] = true;
  sh["hold_max_s"] = 50.0;
  BringUpWithLane(cfg);
  ReachTheWait();
  const std::int32_t asked0 = ctrl_->LastDiag().support_extend_ticks;
  EXPECT_GE(asked0, 1);
  for (int k = 1; k <= 5; ++k) {
    last_out_ = LaneTick();
    EXPECT_EQ(ctrl_->LastDiag().support_extend_ticks, asked0 + k) << k;
  }
  const double tick_s = LocomotionControllerTestAccess::TickS(*ctrl_);
  ASSERT_GT(tick_s, 0.0);
  ASSERT_TRUE(LaneTickUntil([this, tick_s] {
    return LocomotionControllerTestAccess::MpcState(*ctrl_).contacts.waiting_s > 5.5 * tick_s;
  })) << "it reaches the MPC";
  SetForce(1, 150.0);
  ASSERT_TRUE(LaneTickUntil([this] { return Phase(1) == 0; })) << SourceName();
  const std::int32_t asked = ctrl_->LastDiag().support_extend_ticks;
  EXPECT_GT(asked, asked0 + 5);
  for (int k = 0; k < 5; ++k) {
    last_out_ = LaneTick();
    EXPECT_EQ(ctrl_->LastDiag().support_extend_ticks, asked) << "expected of the next one";
  }
  ctrl_->TriggerEstop();
  last_out_ = LaneTick();
  EXPECT_EQ(ctrl_->LastDiag().support_extend_ticks, 0) << "a restarted stream expects nothing";
}

TEST_F(LocomotionContactGateTest, WithoutTheSupportHoldTheScheduleIsThePlans) {
  BringUpWithLane(GateConfig(/*early=*/false, /*late=*/true));
  ReachTheWait();
  for (int k = 0; k < 40; ++k) {
    last_out_ = LaneTick();
  }
  EXPECT_EQ(ctrl_->LastDiag().support_holds, -1);
  EXPECT_EQ(ctrl_->LastDiag().hold_caps, -1);
  EXPECT_EQ(ctrl_->LastDiag().support_extend_ticks, -1);
  EXPECT_EQ(rtc::mpc::SupportExtension(LocomotionControllerTestAccess::MpcState(*ctrl_).contacts,
                                       LocomotionControllerTestAccess::StretchRule(*ctrl_)),
            0.0);
  stub_->mask = 0b10U;
  ASSERT_TRUE(Applied(0b10U)) << "sole 0 lifts on the plan";
}

// The profile as shipped, unpinned: the estimated base and the residual
// observation with late and settle, which configure accepts with the MPC on.
TEST_F(LocomotionContactGateTest, TheShippedProfileRunsTheEstimateAndTheResidualObservation) {
  YAML::Node cfg = YAML::Clone(fx::ShippedControllerNode(kProfile, kKey));
  ASSERT_TRUE(cfg["mpc"]["enabled"].as<bool>());
  ASSERT_EQ(cfg["estimator"]["source"].as<std::string>(), "inekf");
  const auto co = ParseLocomotionControllerConfig(cfg).contact_observation;
  EXPECT_TRUE(co.enabled);
  EXPECT_EQ(co.source, integrated_bringup::ContactObservationSource::kResidual);
  EXPECT_TRUE(co.late);
  EXPECT_GT(co.settle_s, 0.0);
  EXPECT_TRUE(co.support_hold.enabled);
  ConfigureWithDevices(cfg, ShippedDevices(cfg), rclcpp::NodeOptions{},
                       "test_locomotion_shipped_observation");
  EXPECT_TRUE(ctrl_->MpcEnabled());
  EXPECT_TRUE(ctrl_->WantsStandbyObservation()) << "the estimate starts in standby";
}

// The residual on the rig: it reads the body's torques (none here — the rig's
// joints hold no effort, so the reading is the model's weight on nothing; the
// unit test has the loads), warms up, then gives a verdict every tick, and the
// estimator is given the plan's mask.
TEST_F(LocomotionContactGateTest, TheResidualObserverRunsOnTheTickWithThePlansPrior) {
  YAML::Node cfg = GateConfig(/*early=*/true, /*late=*/true);
  cfg["contact_observation"]["source"] = "residual";
  ConfigureWithDevices(cfg, ShippedDevices(cfg), rclcpp::NodeOptions{},
                       "test_locomotion_contact_residual");
  ASSERT_TRUE(ctrl_->MpcEnabled());
  stub_ = SpawnStandingStub(*ctrl_);
  ASSERT_NE(stub_, nullptr);
  Activate();
  MakeStanding();
  ASSERT_TRUE(LaneTickUntil([this] { return Standing(); })) << SourceName();
  ASSERT_TRUE(LaneTickUntil([this] { return ctrl_->LastDiag().obs_seed_ticks > 20; }))
      << SourceName();
  const auto& d = ctrl_->LastDiag();
  EXPECT_EQ(d.obs_contact_valid, 0b11);
  EXPECT_TRUE(std::isfinite(d.obs_fz[0]));
  EXPECT_TRUE(std::isfinite(d.obs_fz[1]));
  EXPECT_EQ(d.obs_contact_touch, 0b11) << "at rest";
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  stub_->mask = 0b01U;
  ASSERT_TRUE(LaneTickUntil([this] { return ctrl_->LastPlanSample().contact_mask == 0b01U; }))
      << SourceName();
  LaneTick();
  EXPECT_EQ(LocomotionControllerTestAccess::EstimatorPrior(*ctrl_), 0b01U) << "the plan's mask";
}

// The lost plan's stance checks read the observation (#1300 S4): sole 1 is
// seen without load while the gate waits on it, so the pose is not re-latched
// — the unloaded bit alone refuses it. (A lost plan that re-latches resets the
// gate as a restarted stream does: ARestartedStreamEndsTheWait.)
TEST_F(LocomotionContactGateTest, ALostPlanDuringTheWaitLatchesPlanLossOnTheUnloadedBit) {
  BringUpWithLane(GateConfig(/*early=*/true, /*late=*/true));
  ReachTheWait();
  stub_->fail = true;  // the plan ages out on a still double support, sole 1 unloaded
  ASSERT_TRUE(LaneTickUntil([this] { return ctrl_->HasLatchedFault(); })) << SourceName();
  EXPECT_EQ(static_cast<Cause>(ctrl_->LastDiag().fault_cause), Cause::kPlanLoss);
  EXPECT_EQ(ctrl_->LastDiag().pose_guard_mask, loco::kPoseGuardUnloaded);
}

TEST(LocomotionContactObservationConfig, EveryKeyIsRequiredAndChecked) {
  YAML::Node base = YAML::Clone(ShippedConfig());
  ASSERT_TRUE(base["contact_observation"]) << "the shipped section (the rig turns it off)";
  EXPECT_FALSE(ParseLocomotionControllerConfig(base).contact_observation.enabled);
  {
    YAML::Node on = YAML::Clone(base);
    on["contact_observation"]["source"] = "force_lane";
    on["contact_observation"]["early"] = true;
    on["contact_observation"]["settle_s"] = 0.1;
    const auto co = ParseLocomotionControllerConfig(on).contact_observation;
    EXPECT_TRUE(co.enabled);
    EXPECT_TRUE(co.early);
    EXPECT_EQ(co.late, base["contact_observation"]["late"].as<bool>());  // the section's own
    EXPECT_EQ(co.settle_s, 0.1);
    EXPECT_EQ(co.load_threshold_n, base["contact_observation"]["load_threshold_n"].as<double>());
    EXPECT_EQ(co.confirm_ticks, base["contact_observation"]["confirm_ticks"].as<int>());
  }
  {
    YAML::Node absent = YAML::Clone(base);
    absent.remove("contact_observation");
    EXPECT_FALSE(ParseLocomotionControllerConfig(absent).contact_observation.enabled);
  }
  const auto refused = [&base](const std::function<void(YAML::Node)>& spoil, const char* what) {
    ExpectRefused(base, [&spoil](YAML::Node& c) { spoil(c["contact_observation"]); }, what);
  };
  refused([](YAML::Node co) { co["source"] = "torque"; }, "unknown source");
  refused([](YAML::Node co) { co["extra"] = 1; }, "unknown key");
  for (const char* key : {"source", "load_threshold_n", "confirm_ticks", "early", "late",
                          "early_window_s", "late_grace_s", "late_timeout_s", "settle_s"}) {
    refused([key](YAML::Node co) { co.remove(key); }, key);
  }
  refused([](YAML::Node co) { co["load_threshold_n"] = 0.0; }, "threshold 0");
  refused([](YAML::Node co) { co["load_threshold_n"] = ".nan"; }, "threshold NaN");
  refused([](YAML::Node co) { co["confirm_ticks"] = 0; }, "confirm 0");
  refused([](YAML::Node co) { co["confirm_ticks"] = 1.5; }, "confirm not whole");
  refused([](YAML::Node co) { co["early"] = 3; }, "early not a bool");
  refused([](YAML::Node co) { co["early_window_s"] = -0.1; }, "negative window");
  refused([](YAML::Node co) { co["late_grace_s"] = -0.01; }, "negative grace");
  refused([](YAML::Node co) { co["late_timeout_s"] = 0.0; }, "timeout 0");
  refused([](YAML::Node co) { co["settle_s"] = -1.0; }, "negative settle");
}

TEST(LocomotionContactObservationConfig, TheResidualSectionIsRequiredAndChecked) {
  YAML::Node base = YAML::Clone(ShippedConfig());
  ASSERT_TRUE(base["contact_observation"]["residual"]) << "shipped for an overlay to switch on";
  {
    YAML::Node on = YAML::Clone(base);
    on["contact_observation"]["source"] = "residual";
    const auto co = ParseLocomotionControllerConfig(on).contact_observation;
    EXPECT_TRUE(co.enabled);
    EXPECT_EQ(co.source, integrated_bringup::ContactObservationSource::kResidual);
    ASSERT_TRUE(co.has_residual);
    const YAML::Node r = base["contact_observation"]["residual"];
    EXPECT_EQ(co.residual.observer_gain, r["observer_gain"].as<double>());
    EXPECT_EQ(co.residual.load_threshold_n, r["load_threshold_n"].as<double>());
    EXPECT_EQ(co.residual.confirm_ticks, r["confirm_ticks"].as<int>());
    EXPECT_EQ(co.residual.kin_window_s, r["kin_window_s"].as<double>());
  }
  {
    YAML::Node no_section = YAML::Clone(base);
    no_section["contact_observation"].remove("residual");
    EXPECT_FALSE(ParseLocomotionControllerConfig(no_section).contact_observation.has_residual)
        << "optional while the source is not residual";
    no_section["contact_observation"]["source"] = "residual";
    ExpectRefused(no_section, [](YAML::Node&) {}, "residual without its section");
  }
  const auto refused = [&base](const std::function<void(YAML::Node)>& spoil, const char* what) {
    ExpectRefused(
        base, [&spoil](YAML::Node& c) { spoil(c["contact_observation"]["residual"]); }, what);
  };
  refused([](YAML::Node r) { r["extra"] = 1; }, "unknown key");
  for (const char* key :
       {"observer_gain", "base_row_weight", "damping", "load_threshold_n", "confirm_ticks",
        "kin_speed_mps", "kin_descent_mps", "kin_rise_mps", "kin_window_s", "kin_hold_s"}) {
    refused([key](YAML::Node r) { r.remove(key); }, key);
    refused([key](YAML::Node r) { r[key] = 0.0; }, key);
    refused([key](YAML::Node r) { r[key] = ".nan"; }, key);
  }
  refused([](YAML::Node r) { r["confirm_ticks"] = 2.5; }, "confirm not whole");
  refused([](YAML::Node r) { r["damping"] = -1e-3; }, "negative damping");
}

TEST(LocomotionContactObservationConfig, TheSupportHoldSectionIsOptionalAndChecked) {
  YAML::Node base = YAML::Clone(ShippedConfig());
  ASSERT_TRUE(base["contact_observation"]["support_hold"]) << "shipped";
  {
    const auto sh = ParseLocomotionControllerConfig(base).contact_observation.support_hold;
    EXPECT_TRUE(sh.enabled) << "shipped on (#1300 S3-6)";
    EXPECT_EQ(sh.hold_max_s,
              base["contact_observation"]["support_hold"]["hold_max_s"].as<double>());
  }
  {
    YAML::Node off = YAML::Clone(base);
    off["contact_observation"]["support_hold"]["enabled"] = false;
    EXPECT_FALSE(ParseLocomotionControllerConfig(off).contact_observation.support_hold.enabled);
  }
  {
    YAML::Node absent = YAML::Clone(base);
    absent["contact_observation"].remove("support_hold");
    EXPECT_FALSE(ParseLocomotionControllerConfig(absent).contact_observation.support_hold.enabled);
  }
  {
    YAML::Node no_late = YAML::Clone(base);
    no_late["contact_observation"]["late"] = false;
    no_late["contact_observation"]["support_hold"]["enabled"] = true;
    ExpectRefused(no_late, [](YAML::Node&) {}, "support_hold without the late wait");
  }
  const auto refused = [&base](const std::function<void(YAML::Node)>& spoil, const char* what) {
    ExpectRefused(
        base, [&spoil](YAML::Node& c) { spoil(c["contact_observation"]["support_hold"]); }, what);
  };
  refused([](YAML::Node h) { h["extra"] = 1; }, "unknown key");
  refused([](YAML::Node h) { h.remove("enabled"); }, "enabled");
  refused([](YAML::Node h) { h.remove("hold_max_s"); }, "hold_max_s");
  refused([](YAML::Node h) { h["hold_max_s"] = 0.0; }, "no hold");
  refused([](YAML::Node h) { h["hold_max_s"] = -0.1; }, "negative hold");
  refused([](YAML::Node h) { h["hold_max_s"] = ".nan"; }, "NaN hold");
  refused([](YAML::Node h) { h["enabled"] = 2; }, "enabled not a bool");
  refused([](YAML::Node h) { h["stretch_plan"] = true; }, "stretch_plan, a removed key");
}

// Asked for, the observation is there or configure fails — never a silent run
// without it.
TEST_F(LocomotionContactGateTest, ConfigureIsRefusedWithoutTheLaneOrTheMpc) {
  const auto configure = [this](const YAML::Node& cfg,
                                const std::map<std::string, rtc::DeviceNameConfig>& devices,
                                std::string* why) {
    static int n = 0;
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        "test_loco_contact_obs_" + std::to_string(n++), "", opts);
    auto ctrl = MakeController();
    EXPECT_EQ(ctrl->PreConfigure(node, cfg), CallbackReturn::SUCCESS);
    ctrl->SetDeviceNameConfigs(devices);
    const auto ret = ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg);
    *why = ctrl->ConfigError();
    return ret;
  };
  const YAML::Node on = GateConfig(true, true);
  std::string why;
  EXPECT_EQ(configure(on, ShippedLaneDevices(on), &why), CallbackReturn::SUCCESS) << why;
  // The same devices without the body group's sensor_layout: no lane.
  EXPECT_EQ(configure(on, ShippedDevices(on), &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("contact force lane"), std::string::npos) << why;
  {
    auto narrow = ShippedLaneDevices(on);
    narrow.at("g1").sensor_layout->inference_values_per_group = 3;
    EXPECT_EQ(configure(on, narrow, &why), CallbackReturn::FAILURE);
    EXPECT_NE(why.find("contact force lane"), std::string::npos) << why;
  }
  YAML::Node no_mpc = YAML::Clone(on);
  no_mpc["mpc"]["enabled"] = false;
  EXPECT_EQ(configure(no_mpc, ShippedLaneDevices(no_mpc), &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("mpc.enabled"), std::string::npos) << why;
  // The wait works through the anchor: no Baumgarte term, no `late`.
  YAML::Node no_anchor = YAML::Clone(on);
  no_anchor["whole_body_qp"]["constraints"]["contact"].remove("baumgarte");
  EXPECT_EQ(configure(no_anchor, ShippedLaneDevices(no_anchor), &why), CallbackReturn::FAILURE);
  EXPECT_NE(why.find("Baumgarte"), std::string::npos) << why;
  no_anchor["contact_observation"]["late"] = false;
  EXPECT_EQ(configure(no_anchor, ShippedLaneDevices(no_anchor), &why), CallbackReturn::SUCCESS)
      << why;
  // A planner that moves the touch-downs goes with an early contact.
  YAML::Node timing = YAML::Clone(on);
  timing["step_planner"]["enabled"] = true;
  timing["step_planner"]["adjust_timing"] = true;
  ASSERT_TRUE(timing["contact_observation"]["early"].as<bool>());
  EXPECT_EQ(configure(timing, ShippedLaneDevices(timing), &why), CallbackReturn::SUCCESS) << why;
  // A duration far past any walk is the cap, not an overflowed tick count.
  YAML::Node longest = YAML::Clone(on);
  longest["contact_observation"]["late_timeout_s"] = 1e300;
  EXPECT_EQ(configure(longest, ShippedLaneDevices(longest), &why), CallbackReturn::SUCCESS) << why;
  // The residual needs no lane, but the MPC and whole ticks for its windows.
  YAML::Node residual = YAML::Clone(on);
  residual["contact_observation"]["source"] = "residual";
  EXPECT_EQ(configure(residual, ShippedDevices(residual), &why), CallbackReturn::SUCCESS) << why;
  {
    YAML::Node r = YAML::Clone(residual);
    r["mpc"]["enabled"] = false;
    EXPECT_EQ(configure(r, ShippedDevices(r), &why), CallbackReturn::FAILURE);
    EXPECT_NE(why.find("source residual needs mpc.enabled"), std::string::npos) << why;
  }
  {
    YAML::Node r = YAML::Clone(residual);
    r["contact_observation"]["residual"]["kin_window_s"] = 0.021;
    EXPECT_EQ(configure(r, ShippedDevices(r), &why), CallbackReturn::FAILURE);
    EXPECT_NE(why.find("whole numbers"), std::string::npos) << why;
  }
  {
    YAML::Node r = YAML::Clone(residual);
    r["contact_observation"]["residual"]["kin_hold_s"] = 1.0;  // past the history's capacity
    EXPECT_EQ(configure(r, ShippedDevices(r), &why), CallbackReturn::FAILURE);
    EXPECT_NE(why.find("kin_window / kin_hold"), std::string::npos) << why;
  }
  // Off, neither is asked for.
  YAML::Node off = YAML::Clone(no_mpc);
  off["contact_observation"]["source"] = "none";
  EXPECT_EQ(configure(off, ShippedDevices(off), &why), CallbackReturn::SUCCESS) << why;
}

}  // namespace
