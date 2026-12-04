// locomotion_controller with `estimator.source: inekf` on the installed g1_loco
// profile: the start on the activation tick, the start timeout, a restart of
// the estimate (a new state epoch) before and after the latch, the same q / v
// to the WBC and the MPC, the planned mask handed to the source, and the
// estimator's columns under the E-STOP and the fault.
#include "locomotion_controller_rig.hpp"
#include "locomotion_mpc_stub.hpp"
#include "rtc_controllers/testing/bit_compare.hpp"

#include <gtest/gtest.h>

#include <bit>
#include <map>
#include <vector>

namespace {

using namespace loco_rig;  // NOLINT(google-build-using-namespace) — the shared rig
using integrated_bringup::LocomotionControllerTestAccess;
using loco::StateSourceStatus;
using ReferenceSource = LocomotionController::ReferenceSource;

YAML::Node InekfConfig(bool mpc) {
  YAML::Node cfg = mpc ? MpcConfig() : YAML::Clone(ShippedConfig());
  cfg["estimator"]["source"] = "inekf";
  return cfg;
}

using rtc::testing::BitsEqual;

class LocomotionEstimatorTest : public LocomotionControllerTest {
 protected:
  // An IMU that is not still (the start gate refuses every sample).
  void Shake(double rate) { state_.devices[kBody].imu[0][0] = rate; }

  // The next tick reads an IMU sample 11 periods after the last: a reset.
  void SkipImuSamples() { state_.devices[kBody].imu_sequence[0] += 10; }

  const loco::MeasuredRobotState& Measured() const { return ctrl_->LastMeasuredState(); }

  // round(init.timeout_s · control rate), as the controller counts it.
  int InitTimeoutTicks() const {
    return static_cast<int>(
        std::lround(cfg_["estimator"]["inekf"]["init"]["timeout_s"].as<double>() *
                    fx::kShippedProfileControlRateHz));
  }

  Cause LastCause() const { return static_cast<Cause>(ctrl_->LastDiag().fault_cause); }

  void ExpectTheLastTicksMask(const YAML::Node& cfg);
};

// ── start ───────────────────────────────────────────────────────────────────

TEST_F(LocomotionEstimatorTest, TheActivationTickStartsTheEstimateAndLatches) {
  BringUp(InekfConfig(false));
  ASSERT_NE(nullptr, dynamic_cast<const loco::InekfStateSource*>(ctrl_->StateSource()));
  state_.devices[kBody].base_pose[0] = 5.0;  // a truth lane the estimate must not follow
  last_out_ = Tick();
  EXPECT_TRUE(Measured().valid) << loco::ToString(Measured().status);
  EXPECT_TRUE(Measured().estimator.initialized);
  EXPECT_EQ(loco::StateSourceKind::kEstimated, Measured().kind);
  EXPECT_EQ(Mode::kNominal, LastMode());
  // The truth lane is never read: the base is over the soles' mean (the gauge).
  EXPECT_LT(std::abs(Measured().q[0]), 0.1);
  TickFor(20);
  EXPECT_EQ(Mode::kNominal, LastMode());
  EXPECT_EQ(0b11U, Measured().estimator.estimated_mask) << "both soles in stance";
}

TEST_F(LocomotionEstimatorTest, AWindowOfThreeWaitsTwoTicksWithoutAFault) {
  YAML::Node cfg = InekfConfig(false);
  cfg["estimator"]["inekf"]["init"]["window_ticks"] = 3;
  BringUp(cfg);
  for (int t = 1; t <= 2; ++t) {
    last_out_ = Tick();
    EXPECT_EQ(Mode::kWaiting, LastMode()) << t;
    EXPECT_EQ(StateSourceStatus::kNotInitialized, Measured().status) << t;
    EXPECT_FALSE(ctrl_->HasLatchedFault());
  }
  last_out_ = Tick();
  EXPECT_EQ(Mode::kNominal, LastMode());
}

TEST_F(LocomotionEstimatorTest, AnEstimateThatDoesNotStartInTimeLatchesTheSourceFault) {
  BringUp(InekfConfig(false));
  const int timeout = InitTimeoutTicks();
  Shake(0.1);
  for (int t = 1; t < timeout; ++t) {
    last_out_ = Tick();
    ASSERT_EQ(Mode::kWaiting, LastMode()) << t;
    ASSERT_FALSE(ctrl_->HasLatchedFault()) << t;
  }
  last_out_ = Tick();
  EXPECT_EQ(Mode::kFault, LastMode());
  EXPECT_EQ(Cause::kSource, LastCause());
  ExpectDamping(last_out_);
}

TEST_F(LocomotionEstimatorTest, AnEstimateWithoutAnImuTimesOutToo) {
  BringUp(InekfConfig(false));
  const int timeout = InitTimeoutTicks();
  state_.devices[kBody].imu_valid[0] = false;
  for (int t = 1; t < timeout; ++t) {
    last_out_ = Tick();
    ASSERT_EQ(StateSourceStatus::kImuMissing, Measured().status);
    ASSERT_FALSE(ctrl_->HasLatchedFault()) << t;
  }
  last_out_ = Tick();
  EXPECT_EQ(Cause::kSource, LastCause());
}

TEST_F(LocomotionEstimatorTest, TheStartTimeoutDoesNotRunUnderTheEstopAndRestartsAtTheClear) {
  BringUp(InekfConfig(false));
  const int timeout = InitTimeoutTicks();
  Shake(0.1);
  ctrl_->TriggerEstop();
  for (int t = 0; t < timeout + 20; ++t) {
    last_out_ = Tick();
  }
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  ctrl_->ClearEstop();
  for (int t = 1; t < timeout; ++t) {
    last_out_ = Tick();
    ASSERT_FALSE(ctrl_->HasLatchedFault()) << t;
  }
  last_out_ = Tick();
  EXPECT_EQ(Cause::kSource, LastCause());
}

// ── the start hold ──────────────────────────────────────────────────────────

class LocomotionStartHoldTest : public LocomotionEstimatorTest {
 protected:
  // The torque each body joint carries, as the previous controller left it.
  void SetEfforts(double base) {
    auto& dev = state_.devices[kBody];
    for (int i = 0; i < dev.num_channels; ++i) {
      dev.efforts[static_cast<std::size_t>(i)] = base + 0.25 * i;
    }
  }

  // What the hold should carry from the body lane as it is now.
  struct Capture {
    std::vector<double> q;
    std::vector<double> tau;
  };

  Capture CaptureNow() const {
    const auto& dev = state_.devices[kBody];
    const int n = static_cast<int>(cfg_["fault"]["damping_kd"].size());
    const bool effort_ok = rtc::IsLaneReadable(dev, rtc::StateLane::kEffort, n);
    Capture c;
    for (int i = 0; i < n; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      c.q.push_back(dev.positions[ui]);
      c.tau.push_back(effort_ok && std::isfinite(dev.efforts[ui]) ? dev.efforts[ui] : 0.0);
    }
    return c;
  }

  // The body output of a hold tick: the captured pose, the captured torque
  // clamped to the joint limit, the start_hold gains on the wire.
  void ExpectStartHold(const rtc::ControllerOutput& out, const Capture& c) const {
    const auto& body = out.devices[kBody];
    const auto kp = cfg_["pd_feedforward"]["start_hold"]["kp"].as<std::vector<double>>();
    const auto kd = cfg_["pd_feedforward"]["start_hold"]["kd"].as<std::vector<double>>();
    const auto run_kp = cfg_["pd_feedforward"]["kp"].as<std::vector<double>>();
    const auto& limits = devices_.at("g1").joint_limits;
    const int n = static_cast<int>(kd.size());
    ASSERT_EQ(body.num_channels, n);
    ASSERT_TRUE(body.has_pd_gains);
    for (std::size_t i = 0; i < kd.size(); ++i) {
      const double lim = limits && !limits->max_torque.empty()
                             ? limits->max_torque[i]
                             : std::numeric_limits<double>::infinity();
      const double ff = std::clamp(c.tau[i], -lim, lim);
      EXPECT_TRUE(BitsEqual(body.commands[i], c.q[i])) << i;
      EXPECT_TRUE(BitsEqual(body.feedforward[i], ff))
          << i << ": " << body.feedforward[i] << " vs " << ff;
      EXPECT_EQ(body.pd_kp[i], kp[i]) << i;
      EXPECT_EQ(body.pd_kd[i], kd[i]) << i;
      ASSERT_NE(kp[i], run_kp[i]) << i << ": the shipped hold gains are not the run gains";
    }
  }

  // The body moves on: the pose sags, the lane's torque and speed change.
  void Drift(double dq) {
    auto& dev = state_.devices[kBody];
    for (int i = 0; i < dev.num_channels; ++i) {
      const auto ui = static_cast<std::size_t>(i);
      dev.positions[ui] += dq;
      dev.velocities[ui] = 0.3;
      dev.efforts[ui] -= 1.0;
    }
  }
};

TEST_F(LocomotionStartHoldTest, AnUnstartedEstimateHoldsTheFirstPoseWithItsTorqueUntilTheTimeout) {
  BringUp(InekfConfig(false));
  const int timeout = InitTimeoutTicks();
  Shake(0.1);
  SetEfforts(-11.0);
  auto& dev = state_.devices[kBody];
  dev.efforts[2] = std::nan("");  // one joint without a finite torque holds its pose only
  const auto& limits = devices_.at("g1").joint_limits;
  ASSERT_TRUE(limits && !limits->max_torque.empty());
  dev.efforts[4] = 10.0 * limits->max_torque[4];  // beyond the joint's limit: the sum clamps
  const Capture c = CaptureNow();
  ASSERT_EQ(0.0, c.tau[2]);
  last_out_ = Tick();
  ASSERT_EQ(Mode::kWaiting, LastMode());
  ExpectStartHold(last_out_, c);
  EXPECT_EQ(limits->max_torque[4], last_out_.devices[kBody].feedforward[4]);
  for (int t = 2; t < timeout; ++t) {
    Drift(1e-3);
    last_out_ = Tick();
    ASSERT_EQ(Mode::kWaiting, LastMode()) << t;
    ASSERT_FALSE(ctrl_->HasLatchedFault()) << t;
    ExpectStartHold(last_out_, c);
  }
  last_out_ = Tick();
  EXPECT_EQ(Mode::kFault, LastMode()) << "the timeout is the same tick";
  EXPECT_EQ(Cause::kSource, LastCause());
  ExpectDamping(last_out_);
}

TEST_F(LocomotionStartHoldTest, WithoutAReadableEffortLaneTheHoldKeepsThePoseOnly) {
  BringUp(InekfConfig(false));
  Shake(0.1);
  SetEfforts(-5.0);
  state_.devices[kBody].effort_hole_mask = ~std::uint64_t{0};
  const Capture c = CaptureNow();
  for (const double tau : c.tau) {
    ASSERT_EQ(0.0, tau);
  }
  last_out_ = Tick();
  ExpectStartHold(last_out_, c);
}

TEST_F(LocomotionStartHoldTest, TheEstopDampsAndEveryNewEpisodeCapturesAfresh) {
  BringUp(InekfConfig(false));
  const int timeout = InitTimeoutTicks();
  Shake(0.1);
  SetEfforts(-11.0);
  const Capture first = CaptureNow();
  last_out_ = Tick();
  ExpectStartHold(last_out_, first);

  // The E-STOP: damping (the CM holds the robot anyway), the capture dropped.
  ctrl_->TriggerEstop();
  Drift(2e-3);
  last_out_ = Tick();
  EXPECT_EQ(Mode::kWaiting, LastMode());
  ExpectDamping(last_out_);
  ctrl_->ClearEstop();
  Drift(2e-3);
  const Capture after_clear = CaptureNow();
  last_out_ = Tick();
  ExpectStartHold(last_out_, after_clear);
  ASSERT_NE(first.q[0], after_clear.q[0]);

  // The timeout's fault: damping; a reset holds again from where the body is.
  for (int t = 2; t <= timeout; ++t) {
    last_out_ = Tick();
  }
  ASSERT_EQ(Mode::kFault, LastMode());
  ExpectDamping(last_out_);
  Drift(2e-3);
  ctrl_->ResetFault();
  const Capture after_reset = CaptureNow();
  last_out_ = Tick();
  EXPECT_EQ(Mode::kWaiting, LastMode());
  ExpectStartHold(last_out_, after_reset);
  ASSERT_NE(after_clear.q[0], after_reset.q[0]);

  // A deactivation in the middle of a hold: the next activation captures afresh.
  Drift(2e-3);
  last_out_ = Tick();
  ExpectStartHold(last_out_, after_reset);
  Deactivate();
  Drift(2e-3);
  Activate();
  const Capture after_activation = CaptureNow();
  last_out_ = Tick();
  ExpectStartHold(last_out_, after_activation);
}

TEST_F(LocomotionStartHoldTest, AFirstSampleThatSwaysStartsOnTheNextStillOneUnderTheHold) {
  BringUp(InekfConfig(false));
  SetEfforts(-11.0);
  const Capture c = CaptureNow();
  Shake(0.025);  // above core.stationary_gyro_tolerance
  last_out_ = Tick();
  ASSERT_EQ(Mode::kWaiting, LastMode());
  ExpectStartHold(last_out_, c);
  Shake(0.0);
  last_out_ = Tick();
  EXPECT_TRUE(Measured().estimator.initialized);
  EXPECT_EQ(Mode::kNominal, LastMode());
}

TEST_F(LocomotionStartHoldTest, AStartedEstimateWhosePoseTheGuardRefusesWaitsInDamping) {
  BringUp(InekfConfig(false));
  SetEfforts(-11.0);
  // A still IMU tilted past the guard's limit: the estimate starts tilted.
  const double tilt = cfg_["fault"]["pose_guard"]["base_tilt_rad"].as<double>() + 0.1;
  auto& imu = state_.devices[kBody].imu[0];
  const double g = std::hypot(imu[3], imu[4], imu[5]);
  imu = {0.0, 0.0, 0.0, g * std::sin(tilt), 0.0, g * std::cos(tilt)};
  last_out_ = Tick();
  ASSERT_TRUE(Measured().estimator.initialized) << loco::ToString(Measured().status);
  EXPECT_EQ(Mode::kWaiting, LastMode());
  EXPECT_NE(0U, ctrl_->LastDiag().pose_guard_mask);
  ExpectDamping(last_out_);
}

// ── a restart of the estimate ───────────────────────────────────────────────

TEST_F(LocomotionEstimatorTest, ARestartAfterTheLatchFaultsOnThatTickAndRestartsTheMpcStream) {
  Configure(InekfConfig(true));
  ASSERT_NE(nullptr, SpawnStandingStub(*ctrl_));
  Activate();
  MakeStanding();
  ASSERT_TRUE(TickUntil([&] { return ctrl_->Source() == ReferenceSource::kStand; }));
  for (int rep = 0; rep < 3; ++rep) {
    const std::uint32_t stream = LocomotionControllerTestAccess::StateEpoch(*ctrl_);
    const std::uint32_t epoch = Measured().state_epoch;
    SkipImuSamples();
    last_out_ = Tick();
    EXPECT_EQ(epoch + 1, Measured().state_epoch) << rep;
    EXPECT_EQ(stream + 1, LocomotionControllerTestAccess::StateEpoch(*ctrl_)) << rep;
    EXPECT_EQ(Mode::kFault, LastMode()) << rep;
    EXPECT_EQ(Cause::kSource, LastCause()) << rep;
    EXPECT_FALSE(ctrl_->LastPlanSample().valid) << rep;  // nothing of the old state followed
    TickFor(5);
    EXPECT_EQ(Mode::kFault, LastMode());
    // The reset re-latches on the restarted estimate; no plan of the old
    // stream is followed again.
    ctrl_->ResetFault();
    ASSERT_TRUE(TickUntil([&] { return ctrl_->Source() == ReferenceSource::kStand; })) << rep;
    EXPECT_EQ(LocomotionControllerTestAccess::StateEpoch(*ctrl_),
              ctrl_->LastPlanSample().state_epoch);
  }
}

TEST_F(LocomotionEstimatorTest, ARestartBeforeTheLatchOnlyRestartsTheStream) {
  Configure(InekfConfig(true));
  ASSERT_NE(nullptr, SpawnStandingStub(*ctrl_));
  Activate();
  MakeStanding();
  ctrl_->TriggerEstop();  // nothing latches while it holds; the estimate still runs
  TickFor(5);
  ASSERT_TRUE(Measured().estimator.initialized);
  const std::uint32_t stream = LocomotionControllerTestAccess::StateEpoch(*ctrl_);
  SkipImuSamples();
  last_out_ = Tick();
  EXPECT_EQ(stream + 1, LocomotionControllerTestAccess::StateEpoch(*ctrl_));
  EXPECT_FALSE(ctrl_->HasLatchedFault());
  EXPECT_EQ(Mode::kWaiting, LastMode());
}

TEST_F(LocomotionEstimatorTest, TheTruthSourceNeverChangesItsEpochAfterTheActivation) {
  BringUp();
  TickFor(10);
  const std::uint32_t epoch = Measured().state_epoch;
  SkipImuSamples();  // truth steps on no IMU (it only records it)
  TickFor(10);
  EXPECT_EQ(epoch, Measured().state_epoch);
  EXPECT_EQ(Mode::kNominal, LastMode());
  EXPECT_EQ(0U, ctrl_->LastDiag().estimator.reset_count);
}

// A truth-driven run logs the estimator's inputs for an offline replay: the
// primary site's sample, sequence and receipt, and the prior the tick held.
TEST_F(LocomotionEstimatorTest, TheTruthSourceRecordsThePrimaryImuInTheDiagnostic) {
  BringUp();
  const YAML::Node imu = cfg_["model"]["imu"];
  ASSERT_EQ(imu["primary_site"].as<std::string>(), imu["sites"][0].as<std::string>());
  auto& body = state_.devices[kBody];
  body.imu[0] = {0.01, -0.02, 0.03, 0.1, -0.2, 9.8};
  TickFor(3);
  const auto& e = ctrl_->LastDiag().estimator;
  EXPECT_EQ(0U, ctrl_->LastDiag().state_source);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_TRUE(BitsEqual(body.imu[0][i], e.imu[i])) << i;
  }
  EXPECT_TRUE(e.imu_valid);
  EXPECT_EQ(body.imu_sequence[0], e.imu_sequence);
  EXPECT_GE(e.imu_age_ns, 0);
  EXPECT_EQ(0b11U, e.planned_mask) << "all contacts after activation";
  EXPECT_FALSE(e.initialized);
  body.imu_valid[0] = false;
  TickFor(1);
  EXPECT_FALSE(ctrl_->LastDiag().estimator.imu_valid);
  EXPECT_EQ(Mode::kNominal, LastMode()) << "truth does not need the IMU";
}

// ── same state to the WBC and the MPC ───────────────────────────────────────

TEST_F(LocomotionEstimatorTest, TheWbcAndTheMpcGetTheSameStateBitForBit) {
  Configure(InekfConfig(true));
  StandingStub* stub = SpawnStandingStub(*ctrl_);
  ASSERT_NE(nullptr, stub);
  Activate();
  MakeStanding();

  struct Seen {
    Eigen::VectorXd q;
    Eigen::VectorXd v;
  };

  std::map<std::uint64_t, Seen> by_sequence;
  std::vector<int> body_to_full;
  {
    const auto full_order = loco::JointOrder(ctrl_->FullModel());
    for (const auto& name : loco::JointOrder(ctrl_->ReducedModel())) {
      body_to_full.push_back(static_cast<int>(
          std::find(full_order.begin(), full_order.end(), name) - full_order.begin()));
    }
  }
  int mismatches = 0;
  for (int t = 0; t < 200; ++t) {
    state_.devices[kBody].joint_sequence = 1000 + static_cast<std::uint64_t>(t);
    last_out_ = Tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    if (!Measured().valid) {
      continue;
    }
    const auto& qp = LocomotionControllerTestAccess::QpState(*ctrl_);
    const auto& m = Measured();
    for (std::size_t i = 0; i < 7; ++i) {
      mismatches += BitsEqual(qp.q(static_cast<Eigen::Index>(i)), m.q[i]) ? 0 : 1;
    }
    for (std::size_t i = 0; i < 6; ++i) {
      mismatches += BitsEqual(qp.v(static_cast<Eigen::Index>(i)), m.v[i]) ? 0 : 1;
    }
    for (std::size_t j = 0; j < body_to_full.size(); ++j) {
      const auto a = static_cast<std::size_t>(body_to_full[j]);
      mismatches += BitsEqual(qp.q(static_cast<Eigen::Index>(7 + j)), m.q[7 + a]) ? 0 : 1;
      mismatches += BitsEqual(qp.v(static_cast<Eigen::Index>(6 + j)), m.v[6 + a]) ? 0 : 1;
    }
    EXPECT_EQ(m.sequence, ctrl_->LastDiag().source_sequence);
    by_sequence[m.sequence] = Seen{qp.q, qp.v};
  }
  EXPECT_EQ(0, mismatches);
  std::size_t compared = 0;
  {
    const std::lock_guard<std::mutex> lock(stub->snapshot_mutex);
    const std::size_t n = std::min(stub->snapshot_count, StandingStub::kSnapshots);
    for (std::size_t k = 0; k < n; ++k) {
      const auto& s = stub->snapshots[k];
      const auto it = by_sequence.find(s.source_sequence);
      if (it == by_sequence.end()) {
        continue;
      }
      ++compared;
      for (Eigen::Index i = 0; i < it->second.q.size(); ++i) {
        EXPECT_TRUE(BitsEqual(it->second.q(i), s.q[static_cast<std::size_t>(i)])) << "q" << i;
      }
      for (Eigen::Index i = 0; i < it->second.v.size(); ++i) {
        EXPECT_TRUE(BitsEqual(it->second.v(i), s.v[static_cast<std::size_t>(i)])) << "v" << i;
      }
    }
  }
  EXPECT_GE(compared, 3U) << "the MPC solved on the ticks' states";
  RecordProperty("snapshots_compared", static_cast<int>(compared));
}

// Either source records the prior it was given — the last tick's mask, not
// this tick's (a truth-driven replay steps on the same timing as online).
void LocomotionEstimatorTest::ExpectTheLastTicksMask(const YAML::Node& cfg) {
  Configure(cfg);
  StandingStub* stub = SpawnStandingStub(*ctrl_);
  ASSERT_NE(nullptr, stub);
  Activate();
  MakeStanding();
  last_out_ = Tick();
  EXPECT_EQ(0b11U, ctrl_->LastDiag().estimator.planned_mask) << "all contacts after activation";
  ASSERT_TRUE(TickUntil([&] { return ctrl_->Source() == ReferenceSource::kStand; }));
  stub->mask = 0b01U;  // a swing of the second contact in the plan
  std::uint32_t previous = ctrl_->LastDiag().contact_mask;
  int changes = 0;
  for (int t = 0; t < 300; ++t) {
    last_out_ = Tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const auto& d = ctrl_->LastDiag();
    if (d.fault_latched) {
      break;
    }
    EXPECT_EQ(previous, d.estimator.planned_mask) << t;
    changes += d.contact_mask != previous ? 1 : 0;
    previous = d.contact_mask;
  }
  EXPECT_GE(changes, 1) << "the plan's mask reached the controller";
}

TEST_F(LocomotionEstimatorTest, TheSourceIsGivenTheLastTicksContactMask) {
  ExpectTheLastTicksMask(InekfConfig(true));
}

TEST_F(LocomotionEstimatorTest, TheTruthSourceRecordsTheLastTicksContactMask) {
  ExpectTheLastTicksMask(MpcConfig());
}

// ── telemetry under the E-STOP and the fault ────────────────────────────────

TEST_F(LocomotionEstimatorTest, TheEstimatorColumnsKeepRunningUnderTheEstopAndTheFault) {
  BringUp(InekfConfig(false));
  TickFor(5);
  ASSERT_EQ(Mode::kNominal, LastMode());
  ctrl_->TriggerEstop();
  std::uint64_t seq = ctrl_->LastDiag().estimator.imu_sequence;
  const std::uint32_t epoch = ctrl_->LastDiag().estimator.reset_count;
  for (int t = 0; t < 50; ++t) {
    last_out_ = Tick();
    const auto& d = ctrl_->LastDiag();
    EXPECT_EQ(seq + 1, d.estimator.imu_sequence) << t;
    EXPECT_EQ(epoch, d.estimator.reset_count) << t;
    EXPECT_TRUE(d.estimator.initialized) << t;
    EXPECT_EQ(Mode::kWaiting, LastMode());
    seq = d.estimator.imu_sequence;
  }
  ctrl_->ClearEstop();
  TickFor(3);
  ASSERT_EQ(Mode::kNominal, LastMode());

  SkipImuSamples();
  last_out_ = Tick();
  ASSERT_EQ(Mode::kFault, LastMode());
  seq = ctrl_->LastDiag().estimator.imu_sequence;
  const std::uint32_t resets = ctrl_->LastDiag().estimator.reset_count;
  for (int t = 0; t < 50; ++t) {
    last_out_ = Tick();
    const auto& d = ctrl_->LastDiag();
    EXPECT_EQ(seq + 1, d.estimator.imu_sequence) << t;
    EXPECT_EQ(resets, d.estimator.reset_count) << t;
    EXPECT_EQ(Mode::kFault, LastMode());
    seq = d.estimator.imu_sequence;
  }
  ctrl_->ResetFault();
  TickFor(2);
  EXPECT_EQ(Mode::kNominal, LastMode());
}

// ── configure ───────────────────────────────────────────────────────────────

TEST_F(LocomotionEstimatorTest, ConfigureRefusesAFrameOffTheRootAnotherPeriodOrATypo) {
  const auto refused = [&](const std::function<void(YAML::Node&)>& spoil, const char* what) {
    YAML::Node cfg = InekfConfig(false);
    spoil(cfg);
    auto ctrl = MakeController();
    EXPECT_ANY_THROW(ctrl->LoadConfig(cfg)) << what;
  };
  refused([](YAML::Node& c) { c["estimator"]["inekf"]["imu_frame"] = "imu_in_torso"; },
          "a frame on the waist");
  refused([](YAML::Node& c) { c["estimator"]["inekf"]["imu_frame"] = "no_such_frame"; },
          "an unknown frame");
  refused([](YAML::Node& c) { c["estimator"]["inekf"]["imu"]["sample_period_s"] = 0.001; },
          "a sample period other than the control period");
  refused([](YAML::Node& c) { c["estimator"]["source"] = "InEKF"; }, "a misspelt source");
  // The installed section with either source configures.
  auto ctrl = MakeController();
  EXPECT_NO_THROW(ctrl->LoadConfig(InekfConfig(false)));
  auto truth = MakeController();
  YAML::Node cfg = ShippedConfig();
  cfg["estimator"]["inekf"]["imu_frame"] = "imu_in_torso";  // checked under truth too
  EXPECT_ANY_THROW(truth->LoadConfig(cfg));
}

}  // namespace
