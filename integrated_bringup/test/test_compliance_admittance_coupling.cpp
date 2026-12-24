// ── The §7 admittance law, as this binding wires it (#469 S3) ────────────────
//
// Asserts the WIRING, not the law (rtc_controllers owns and tests the ODE). Each
// half has its own exact oracle, joined at the probe the tick stages:
//
//   published wrench ──▶ WrenchPipeline ──▶ wrench_lwa ──▶ ×α ──▶ Integrator ──▶ x̃
//                       [ frame / sign / staleness ]      [ bit-identical to a
//                                                           local integrator ]
//
// The wrench is INJECTED, not grown from fingertip forces: `FromPullEstimate` and
// the estimate are covered elsewhere (#469 S1, #177 crit#4), and going through
// fingertip FK would leave α, dt, the params snapshot and the composition frame
// unasserted. The skipped publish call site gets its own test at the bottom.
//
// Every profile ships `bias_calibration_samples: 0` (#469 D-A5), so nothing is
// sized against an averaging window; the no-load prologue is for the §10.7
// activation ramp. Only the averaging tests ask for a count (#497).
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "integrated_bringup/support/virtual_tcp_params.hpp"
#include "shipped_config_test_fixture.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace {

using integrated_bringup::DemoComplianceController;
using rtc::ControllerOutput;
using rtc::ControllerState;
using rtc::compliance::ComplianceState;
using rtc::compliance::Wrench6;

using integrated_bringup::testfx::kArmDof;
using integrated_bringup::testfx::kArmHome;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::MakeIiwa7LeapDeviceConfigs;
using integrated_bringup::testfx::MakeIiwa7LeapState;
using integrated_bringup::testfx::MergeShippedShared;
using integrated_bringup::testfx::SharedIiwa7LeapBuilder;
using integrated_bringup::testfx::SharedIiwa7LeapModelConfig;
using integrated_bringup::testfx::ShippedControllerNode;

constexpr const char* kProfile = "iiwa7_leap";
// The 0.5 s activation ramp (250 ticks) with slack, so a change in
// `activation_ramp_time` does not fail here first.
constexpr int kSettleTicks = 400;
// K_p^a = 0 (D-A3): first-order velocity response, τ = Λ_d/K_d = 50 ms, so 800
// ticks = 32 τ and ẋ̃ is settled.
constexpr int kResponseTicks = 800;

// No constant mirrors a gain: K_d, Λ_d and the §7.5 bounds are READ BACK from the
// controller (GetAdmittanceParamsForTesting), so a retune cannot fail here as
// "did not settle at F/K_d".
//
// kProbeForceX is this file's INPUT. With K_p = 0 only the §7.5 guards bound the
// response: at K_d = 40, 2 N gives ẋ̃ = 0.05 m/s and ~0.078 m over
// kResponseTicks, inside both (asserted against the read-back bounds).
constexpr double kProbeForceX = 2.0;  ///< [N] — see above

// For the tests about the averaging mechanism; no profile ships a count (D-A5).
constexpr int kBiasSamplesUnderTest = 100;

YAML::Node ComplianceConfig() {
  YAML::Node cfg = ShippedControllerNode(kProfile, "demo_compliance_controller");
  MergeShippedShared(cfg, kProfile);
  return cfg;
}

rclcpp_lifecycle::State InactiveState() {
  return rclcpp_lifecycle::State(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
}

/// A controller on the iiwa7_leap model, nothing loaded yet.
std::unique_ptr<DemoComplianceController> NewController() {
  auto ctrl = std::make_unique<DemoComplianceController>("", DemoComplianceController::Gains{});
  ctrl->SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl->SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl->SetControlRate(1.0 / kDt);
  return ctrl;
}

/// LoadConfig FIRST, device configs second (the CM's order): OnDeviceConfigsSet
/// resolves frame ids against the model LoadConfig builds. The joint-tail tests
/// pass a narrowed or shifted `devices` band.
std::unique_ptr<DemoComplianceController> BringUp(
    const YAML::Node& cfg,
    const std::map<std::string, rtc::DeviceNameConfig>& devices = MakeIiwa7LeapDeviceConfigs()) {
  auto ctrl = NewController();
  ctrl->LoadConfig(cfg);
  ctrl->SetDeviceNameConfigs(devices);
  // ACTIVATE, or the #196 activation-generation gate drops every SetDeviceTarget.
  EXPECT_EQ(ctrl->on_activate(InactiveState()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  return ctrl;
}

/// Bitwise: same code on the same input, and a tolerance would absorb the
/// plumbing error sought (dropped α, dt off by a tick, stale params).
bool SameBits(double a, double b) {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

/// A wrench with `fx` only: a transposed frame shows up on another axis.
Wrench6 ForceX(double fx) {
  return Wrench6{{fx, 0.0, 0.0, 0.0, 0.0, 0.0}};
}

/// Drives the controller as production does, including the application point:
/// the previous tick's control-frame origin (the pull adapter publishes one tick
/// behind). Publishing at the world origin instead would add a real lever-arm
/// moment; `offset` does that on purpose in the transport test.
struct Driver {
  DemoComplianceController* ctrl;
  ControllerState state = MakeIiwa7LeapState();
  std::array<double, kArmDof> arm_meas = kArmHome;
  std::uint64_t iteration = 0;
  Eigen::Vector3d offset{Eigen::Vector3d::Zero()};
  Eigen::Vector3d apply_point{Eigen::Vector3d::Zero()};

  void FeedMeasurement() {
    for (int i = 0; i < kArmDof; ++i) {
      state.devices[0].positions[static_cast<std::size_t>(i)] =
          arm_meas[static_cast<std::size_t>(i)];
    }
  }

  /// One tick with the joint loop closed, publishing `w` unless it is null.
  DemoComplianceController::ComplianceProbe Tick(const Wrench6* w) {
    FeedMeasurement();
    state.iteration = ++iteration;
    state.t_relative_s = static_cast<double>(iteration) * kDt;
    if (w != nullptr) {
      ctrl->PublishExternalWrenchForTesting(*w, apply_point + offset);
    }
    const ControllerOutput out = ctrl->Compute(state);
    const auto probe = ctrl->GetComplianceProbeForTesting();
    apply_point = probe.task_origin;
    for (int i = 0; i < kArmDof && i < out.devices[0].num_channels; ++i) {
      arm_meas[static_cast<std::size_t>(i)] = out.devices[0].commands[static_cast<std::size_t>(i)];
    }
    return probe;
  }

  /// Run `n` ticks publishing `w` on each; returns the last probe.
  DemoComplianceController::ComplianceProbe Run(int n, const Wrench6& w) {
    DemoComplianceController::ComplianceProbe probe;
    for (int k = 0; k < n; ++k) {
      probe = Tick(&w);
    }
    return probe;
  }

  /// Same, publishing NOTHING — the withheld case (§10.6 / D-A7).
  DemoComplianceController::ComplianceProbe RunSilent(int n) {
    DemoComplianceController::ComplianceProbe probe;
    for (int k = 0; k < n; ++k) {
      probe = Tick(nullptr);
    }
    return probe;
  }
};

// ── The pipeline half: frame, sign, magnitude ───────────────────────────────

TEST(ComplianceAdmittanceCoupling, APublishedForceReachesTheLawOnItsOwnAxis) {
  auto ctrl = BringUp(ComplianceConfig());
  const auto& law = ctrl->GetAdmittanceParamsForTesting().admittance;
  Driver d{ctrl.get()};

  d.Run(kSettleTicks, Wrench6{});  // ramp runs against no load
  const auto probe = d.Run(kResponseTicks, ForceX(kProbeForceX));

  ASSERT_TRUE(probe.engaged) << "the arm lane never ran — every assertion below would be vacuous";
  ASSERT_EQ(probe.alpha, 1.0) << "the §10.7 ramp never completed in " << kSettleTicks << " ticks";

  // A transpose or a borrowed sensor rotation shows up here.
  EXPECT_NEAR(probe.wrench_lwa[0], kProbeForceX, 0.04) << "fx did not survive conditioning";
  EXPECT_NEAR(probe.wrench_lwa[1], 0.0, 1e-9) << "fy appeared from nowhere";
  EXPECT_NEAR(probe.wrench_lwa[2], 0.0, 1e-9) << "fz appeared from nowhere";
  // One tick of travel is the only lever arm; the transport test covers a real one.
  EXPECT_LT(probe.wrench_lwa.tail<3>().norm(), 1e-3) << "a moment grew from a pure force";

  // §7.2 with K_p = 0 (D-A3): the steady state is a VELOCITY ẋ̃ = F/K_d; the
  // position only integrates to the §7.4 box. Neither bound may be what answers.
  EXPECT_NEAR(probe.velocity[0], kProbeForceX / law.damping[0], 2e-3)
      << "the compliant frame did not settle at F/K_d";
  EXPECT_NEAR(probe.velocity[1], 0.0, 1e-6) << "velocity leaked onto y";
  EXPECT_NEAR(probe.velocity[2], 0.0, 1e-6) << "velocity leaked onto z";
  EXPECT_LT(probe.velocity.tail<3>().norm(), 1e-3) << "an angular velocity grew from a pure force";

  EXPECT_GT(probe.deviation[0], 0.01) << "the frame never moved, so ẋ̃ above proves nothing";
  EXPECT_LT(probe.deviation[0], law.max_displacement_lin - 0.01)
      << "the frame reached the §7.4 box, so the velocity above is the guard's and not K_d's";
  EXPECT_NEAR(probe.deviation[1], 0.0, 1e-6) << "deviation leaked onto y";
  EXPECT_NEAR(probe.deviation[2], 0.0, 1e-6) << "deviation leaked onto z";
  EXPECT_LT(probe.deviation.tail<3>().norm(), 1e-3)
      << "an angular deviation grew from a pure force";
}

// Every profile ships `external_wrench.filter_enabled: false` — the pull
// estimator already low-passes, and a second filter had nothing left to remove
// (the evidence is written in ur5e_p1b's YAML). The config tests pin the KEY;
// this pins that configure carries it to the pipeline: a step in the published
// force is the law's input on the very tick it arrives.
//
// Paired with the same program on a filter-ON copy. Equality with the step is
// also what a pipeline would read if something seeded its filter AT the step,
// so without a control that the probe demonstrably shows filtering, the
// equality would prove nothing about the filter at all.
TEST(ComplianceAdmittanceCoupling, TheShippedProfileHandsAForceStepToTheLawUnfiltered) {
  const auto first_tick_of_step = [](const YAML::Node& cfg) {
    auto ctrl = BringUp(cfg);
    Driver d{ctrl.get()};
    d.Run(kSettleTicks, Wrench6{});  // any filter settles on zero first
    return d.Run(1, ForceX(kProbeForceX)).wrench_lwa[0];
  };

  EXPECT_DOUBLE_EQ(first_tick_of_step(ComplianceConfig()), kProbeForceX)
      << "the shipped profile filters the pull wrench a second time";

  YAML::Node filtered = ComplianceConfig();
  filtered["external_wrench"]["filter_enabled"] = true;
  filtered["external_wrench"]["filter_cutoff_force"] = 20.0;
  filtered["external_wrench"]["filter_cutoff_torque"] = 15.0;
  EXPECT_LT(first_tick_of_step(filtered), 0.5 * kProbeForceX)
      << "the filter-on control passed the step straight through, so the probe cannot see a "
         "filter and the equality above proves nothing";
}

TEST(ComplianceAdmittanceCoupling, TheApplicationPointIsTransportedToTheTaskFrame) {
  // Swapping `p_sensor` and `p_task` flips the moment sign and leaves the force:
  // offset +Z with force +X gives r x f = (0, d*fx, 0).
  constexpr double kOffsetZ = 0.2;
  constexpr double kFx = 10.0;
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  d.offset = Eigen::Vector3d(0.0, 0.0, kOffsetZ);
  const auto probe = d.Run(kResponseTicks, ForceX(kFx));

  EXPECT_NEAR(probe.wrench_lwa[3], 0.0, 1e-2) << "tau_x";
  EXPECT_NEAR(probe.wrench_lwa[4], kOffsetZ * kFx, 5e-2)
      << "tau_y is not (p_apply - p_task) x f — check which argument is the sensor and which is "
         "the task frame";
  EXPECT_NEAR(probe.wrench_lwa[5], 0.0, 1e-2) << "tau_z";
}

TEST(ComplianceAdmittanceCoupling, TheSignFollowsTheForce) {
  // An inverted sign once flipped every contact gate (p1b). Asserted as a
  // RELATION between two runs, and at kProbeForceX: a larger force pins both on
  // the ±§7.4 box, whose symmetry says nothing about the law.
  auto pos = BringUp(ComplianceConfig());
  const double box = pos->GetAdmittanceParamsForTesting().admittance.max_displacement_lin;
  Driver dp{pos.get()};
  dp.Run(kSettleTicks, Wrench6{});
  const double x_pos = dp.Run(kResponseTicks, ForceX(kProbeForceX)).deviation[0];

  auto neg = BringUp(ComplianceConfig());
  Driver dn{neg.get()};
  dn.Run(kSettleTicks, Wrench6{});
  const double x_neg = dn.Run(kResponseTicks, ForceX(-kProbeForceX)).deviation[0];

  ASSERT_LT(std::abs(x_pos), box - 0.01)
      << "the frame reached the §7.4 box, so the symmetry below is the guard's and not the law's";
  ASSERT_LT(std::abs(x_neg), box - 0.01)
      << "the frame reached the §7.4 box, so the symmetry below is the guard's and not the law's";
  EXPECT_GT(x_pos, 0.0);
  EXPECT_LT(x_neg, 0.0);
  EXPECT_NEAR(x_pos, -x_neg, 1e-9) << "the law is not symmetric — a sign is being applied twice";
}

// ── The integrator half: exactly the core, driven by exactly this α ─────────

TEST(ComplianceAdmittanceCoupling, TheDeviationIsExactlyWhatTheCoreIntegratorHolds) {
  auto ctrl = BringUp(ComplianceConfig());
  const auto& params = ctrl->GetAdmittanceParamsForTesting().admittance;
  rtc::compliance::AdmittanceIntegrator oracle;

  Driver d{ctrl.get()};
  // The load starts BEFORE the §10.7 ramp ends (250 ticks) — see below.
  constexpr int kLoadStartTick = 150;
  constexpr int kTotalTicks = kSettleTicks + kResponseTicks;
  int compared = 0;
  int ramping_under_load = 0;
  for (int k = 0; k < kTotalTicks; ++k) {
    const Wrench6 w = (k < kLoadStartTick) ? Wrench6{} : ForceX(10.0);
    const auto probe = d.Run(1, w);
    ASSERT_TRUE(probe.engaged) << "held at tick " << k;

    // Wrench and α are staged BEFORE the step: same call as the controller's.
    oracle.Step(params, probe.alpha * probe.wrench_lwa, kDt);
    const Eigen::Matrix<double, 6, 1> expected = oracle.deviation();
    for (int i = 0; i < 6; ++i) {
      ASSERT_TRUE(SameBits(probe.deviation[i], expected[i]))
          << "tick " << k << " component " << i << ": " << probe.deviation[i] << " vs "
          << expected[i];
    }
    ++compared;
    if (probe.alpha < 1.0 && probe.wrench_lwa.norm() > 0.0) {
      ++ramping_under_load;
    }
  }
  EXPECT_EQ(compared, kTotalTicks);
  // Positive control for α: ticks that are ramping AND loaded. Otherwise α
  // multiplies zero and a deleted α term passes.
  EXPECT_GT(ramping_under_load, 0)
      << "no tick was both ramping and loaded, so α is multiplied by zero and untested";
}

// ── The composition: does X_c actually reach the arm? ───────────────────────

TEST(ComplianceAdmittanceCoupling, TheArmTracksTheCompliantFrameAndNotTheTrajectory) {
  // A controller that computes x̃ but never composes it would pass everything
  // above: same program with and without force, compared at the control frame.
  auto loaded = BringUp(ComplianceConfig());
  Driver dl{loaded.get()};
  const Eigen::Vector3d start = dl.Run(kSettleTicks, Wrench6{}).tcp_position;

  // Tracked every tick: the ν_c FEEDFORWARD is invisible once the frame stops
  // (K_ik closes the gap), leaving a lag ẋ̃/K_ik while ẋ̃ is up.
  //
  // Deliberately loud (10 N, saturating `max_velocity_lin`): the guards act on x̃
  // before the arm, and the dropped term is then ~50 mm of lag against ~0.
  double worst_lag = 0.0;
  double peak_speed = 0.0;
  DemoComplianceController::ComplianceProbe with_force;
  for (int k = 0; k < kResponseTicks; ++k) {
    with_force = dl.Run(1, ForceX(10.0));
    worst_lag = std::max(
        worst_lag, std::abs((with_force.tcp_position.x() - start.x()) - with_force.deviation[0]));
    peak_speed = std::max(peak_speed, std::abs(with_force.velocity[0]));
  }
  ASSERT_GT(peak_speed, 5e-3) << "the compliant frame never moved fast enough for a lag to show";
  EXPECT_LT(worst_lag, 1.5e-3) << "the arm lagged the compliant frame by " << worst_lag
                               << " m — the ν_c feedforward is not reaching the IK";

  auto free_run = BringUp(ComplianceConfig());
  Driver df{free_run.get()};
  df.Run(kSettleTicks, Wrench6{});
  const auto without = df.Run(kResponseTicks, Wrench6{});

  ASSERT_TRUE(without.deviation.isZero(0.0)) << "the control run was not force-free";

  const Eigen::Vector3d moved = with_force.tcp_position - without.tcp_position;
  // A RELATION to x̃, so it survives gain changes.
  EXPECT_NEAR(moved.x(), with_force.deviation[0], 5e-3)
      << "the compliant frame moved but the arm did not follow it";
  EXPECT_GT(moved.x(), 0.01) << "the whole displacement is within the assertion's tolerance";
  EXPECT_LT(std::abs(moved.y()), 5e-3);
  EXPECT_LT(std::abs(moved.z()), 5e-3);
}

// ── §10.6: withholding, not zeroing ─────────────────────────────────────────

TEST(ComplianceAdmittanceCoupling, AWithheldWrenchGoesStaleAndDegradesRatherThanHolding) {
  auto ctrl = BringUp(ComplianceConfig());
  const auto& law = ctrl->GetAdmittanceParamsForTesting().admittance;
  const auto& timing = ctrl->GetAdmittanceParamsForTesting().wrench;
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  const auto loaded = d.Run(kResponseTicks, ForceX(kProbeForceX));
  ASSERT_GT(loaded.deviation[0], 0.01) << "nothing was displaced, so nothing can be seen to fade";
  // Against the §7.4 box "held" below would pass on the guard (#469 D-A3).
  ASSERT_LT(loaded.deviation[0], law.max_displacement_lin - 0.01)
      << "the frame is against the box, so 'held' would be the guard's doing";
  ASSERT_FALSE(loaded.status.stale);

  // Past `timeout` AND `fadeout_time` several times over.
  constexpr int kSilentTicks = 200;
  const auto faded = d.RunSilent(kSilentTicks);
  EXPECT_TRUE(faded.status.stale) << "an aged sample was not reported stale";
  EXPECT_EQ(faded.state, ComplianceState::kDegraded)
      << "wrench_timeout must degrade — never SAFE_STOP (§3.2)";
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(faded.wrench_lwa[i], 0.0, 1e-9)
        << "component " << i << " was HELD at its last value instead of fading to zero";
  }
  // The frame must neither RELAX (a spring would pull a dropped grasp back) nor
  // KEEP ACCRUING (a wrench HELD instead of faded walks to the box).
  EXPECT_GT(faded.deviation[0], loaded.deviation[0] - 1e-3)
      << "the frame sprang back — K_p^a is no longer zero and a dropped grasp now retracts";
  const double settled_speed = kProbeForceX / law.damping[0];
  // Bound derived: driven for `timeout` + `fadeout_time` at most at F/K_d, then
  // coasting with τ = Λ_d/K_d (2τ covers the tail). The held-wrench mutant is
  // about 20 mm and stays outside.
  const double coast_bound = settled_speed * (timing.timeout + timing.fadeout_time +
                                              2.0 * law.inertia[0] / law.damping[0]);
  EXPECT_LT(faded.deviation[0], loaded.deviation[0] + coast_bound)
      << "the frame kept travelling after the source died — the wrench was held, not faded";
  EXPECT_LT(faded.velocity.head<3>().norm(), 1e-3)
      << "the compliant frame never came to rest, so it is still being driven by something";
}

// ── AC2: every held branch collapses the frame, and none accrues ────────────

TEST(ComplianceAdmittanceCoupling, AnEstopCollapsesTheCompliantFrameAndDoesNotAccrue) {
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  ASSERT_GT(d.Run(kResponseTicks, ForceX(10.0)).deviation[0], 0.01);

  ctrl->TriggerEstop();
  const auto held = d.Run(50, ForceX(10.0));
  EXPECT_FALSE(held.engaged);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(held.deviation[i], 0.0)
        << "component " << i
        << ": the deviation survived the E-STOP and would be commanded on "
           "resume";
  }
  // The force kept arriving; a lane accruing while held would show here.
  EXPECT_EQ(held.velocity.norm(), 0.0);
}

TEST(ComplianceAdmittanceCoupling, AnUnreadableArmCollapsesTheCompliantFrame) {
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  ASSERT_GT(d.Run(kResponseTicks, ForceX(10.0)).deviation[0], 0.01);

  // F5 device-readability gate: holding must reset, as E-STOP does.
  d.state.devices[0].num_channels = kArmDof - 2;
  const auto held = d.Run(20, ForceX(10.0));
  EXPECT_FALSE(held.engaged);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(held.deviation[i], 0.0) << "component " << i;
  }
}

TEST(ComplianceAdmittanceCoupling, ASafeStopHoldsPositionAndCollapsesTheFrame) {
  // sigma_below_critical forced by the threshold (the CLIK tracks too closely for
  // pose_error_limit). The arm is GIVEN a target and compared to a fault-free
  // twin: with no target it holds either way and the branch could be deleted.
  // The goal is a task POSE; at 0.01 m/s the run must be long to show travel.
  const std::array<double, 6> target = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};
  constexpr int kTravelTicks = 800;  // 1.6 s ⇒ ~16 mm at the shipped speed

  auto healthy = BringUp(ComplianceConfig());
  healthy->SetDeviceTarget(0, std::span<const double>(target));
  Driver dh{healthy.get()};
  const Eigen::Vector3d start = dh.Run(1, Wrench6{}).tcp_position;
  const auto moving = dh.Run(kTravelTicks, Wrench6{});
  ASSERT_NE(moving.state, ComplianceState::kSafeStop);
  const double travelled = (moving.tcp_position - start).norm();
  // Sub-millimetre at the shipped speed; the faulted run holds to 1e-9 rad.
  ASSERT_GT(travelled, 1e-4) << "the control arm never moved, so 'it stopped' asserts nothing";

  YAML::Node cfg = ComplianceConfig();
  cfg["singularity_critical"] = 100.0;
  auto ctrl = BringUp(cfg);
  ctrl->SetDeviceTarget(0, std::span<const double>(target));
  Driver d{ctrl.get()};
  const auto stopped = d.Run(kTravelTicks + 1, Wrench6{});

  ASSERT_EQ(stopped.state, ComplianceState::kSafeStop)
      << "the fixture never tripped the fault it is about";
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(stopped.deviation[i], 0.0)
        << "component " << i << ": a latched SAFE_STOP left a displacement waiting to be commanded";
  }

  // Position hold on the OUTPUT: "the arm stopped" is a claim about the command.
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(d.arm_meas[static_cast<std::size_t>(i)], kArmHome[static_cast<std::size_t>(i)],
                1e-9)
        << "joint " << i << " travelled under a latched SAFE_STOP while its healthy twin covered "
        << travelled << " m";
  }
  d.FeedMeasurement();
  d.state.iteration = ++d.iteration;
  const ControllerOutput out = ctrl->Compute(d.state);
  ASSERT_EQ(out.devices[0].num_channels, kArmDof);
  for (int i = 0; i < kArmDof; ++i) {
    EXPECT_NEAR(out.devices[0].commands[static_cast<std::size_t>(i)],
                d.arm_meas[static_cast<std::size_t>(i)], 1e-12)
        << "joint " << i << " kept moving under SAFE_STOP";
  }
}

// ── The seam injection skips: the publish call site ─────────────────────────

TEST(ComplianceAdmittanceCoupling, WithoutASourceTheLawRunsOnNoWrenchAtAll) {
  // No injection and no fingertip forces, so the frame must not move. Passes with
  // the publish call site deleted — the next test covers that.
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  const auto probe = d.RunSilent(kSettleTicks);

  ASSERT_TRUE(probe.engaged);
  EXPECT_FALSE(probe.status.valid)
      << "the pipeline reported a sample although nothing published one";
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(probe.deviation[i], 0.0)
        << "component " << i << ": the frame moved with no wrench behind it";
  }
}

TEST(ComplianceAdmittanceCoupling, TheTickItselfFeedsThePipelineFromTheSource) {
  // The one seam injection skips: every other test stays green with
  // `wrench_pipeline_.Publish(...)` in ComputeSecondary deleted (an arm that
  // silently never complies). Here a pinch is staged on the fingertip lane and
  // only the tick can carry it: decode → FK → pull → FromPullEstimate → Publish.
  //
  // Virtual TCP on: `FromPullEstimate` withholds unless `vtcp.valid`, and the
  // iiwa7_leap sim profile ships it disabled; hardware profiles ship `centroid`.
  YAML::Node cfg = ComplianceConfig();
  cfg["virtual_tcp_mode"] = "centroid";
  auto ctrl = BringUp(cfg);
  Driver d{ctrl.get()};

  // DeriveFingertipCounts bounds the decode loop by this; at 0 nothing is read.
  auto& dev1 = d.state.devices[1];
  dev1.num_inference_groups = 4;
  // A COMPRESSIVE pinch: contact activates on f_n = −n̂·f_obj, so +y in the
  // fingertip LINK frame (±z is nearly orthogonal to the pinch axis and the thumb
  // never activates). Sign is the lane's link-on-environment convention
  // (force_sign +1); if wrong, the assertion's reason code says so.
  for (int f = 0; f < 4; ++f) {
    dev1.inference_enable[static_cast<std::size_t>(f)] = true;
    const int base =
        f * static_cast<int>(integrated_bringup::kHandInferenceValuesPerFingertipCapacity);
    for (int c = 0; c < 4; ++c) {
      dev1.inference_data[static_cast<std::size_t>(base + c)] = 0.0F;
    }
    dev1.inference_data[static_cast<std::size_t>(base + 2)] = 5.0F;  // f_y, link frame
  }

  const auto probe = d.RunSilent(kSettleTicks);

  ASSERT_TRUE(probe.engaged) << "the arm lane never ran — the assertion below would be vacuous";
  EXPECT_TRUE(probe.status.valid)
      << "no sample ever reached the pipeline: the tick did not publish the estimate its own "
         "source produced, so the law would never see a real wrench in production "
         "(PullInvalidReason="
      << static_cast<int>(probe.invalid_reason) << ")";
}

// ── The controller-local fault latch (#260, §10.6) ──────────────────────────

TEST(ComplianceAdmittanceCoupling, ALatchedFaultSurvivesReactivationAndExitsOnlyThroughResetFault) {
  // The cause must be able to GO AWAY, or "still latched" asserts nothing: raise
  // it by a threshold, then remove it by reconfiguring (LoadConfig).
  YAML::Node faulted = ComplianceConfig();
  faulted["singularity_critical"] = 100.0;  // above any sigma_min this posture has
  auto ctrl = BringUp(faulted);
  // A GOAL, or the arm sits at the zero configuration where sigma_min is 0 and
  // every threshold latches.
  const std::array<double, 6> target = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};
  ctrl->SetDeviceTarget(0, std::span<const double>(target));
  Driver d{ctrl.get()};

  ASSERT_EQ(d.Run(2, Wrench6{}).state, ComplianceState::kSafeStop)
      << "the fixture never tripped the fault it is about";
  // #260: else /rtc_cm/reset_fault sees the base class's `false`.
  EXPECT_TRUE(ctrl->HasLatchedFault()) << "the latch is invisible off the RT thread";

  // An absent key keeps the parser's previous value, so name it.
  YAML::Node healed = ComplianceConfig();
  healed["singularity_critical"] = 0.005;
  ctrl->LoadConfig(healed);
  // LoadConfig zeroes the integrated command, which would put the arm back in the
  // singular configuration; a fresh goal re-seeds it from the measurement.
  ctrl->SetDeviceTarget(0, std::span<const double>(target));
  ASSERT_EQ(d.Run(2, Wrench6{}).state, ComplianceState::kSafeStop)
      << "SAFE_STOP is latched: removing the cause must not release it";

  // §10.6 forbids automatic recovery: a deactivate/activate cycle clears nothing,
  // and a request made below Active dies at the boundary.
  const rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
  ASSERT_EQ(ctrl->on_deactivate(active), rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  ctrl->ResetFault();  // unconsumed — no tick runs while Inactive
  ASSERT_EQ(ctrl->on_activate(InactiveState()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);

  const auto after_cycle = d.Run(2, Wrench6{});
  EXPECT_EQ(after_cycle.state, ComplianceState::kSafeStop)
      << "re-activation laundered a latched SAFE_STOP: the arm resumed compliant motion with the "
         "fault cause never diagnosed and no record that it fired";
  EXPECT_TRUE(ctrl->HasLatchedFault());

  // The one exit, consumed at the head of the next tick.
  ctrl->ResetFault();
  const auto after_reset = d.Run(2, Wrench6{});
  EXPECT_NE(after_reset.state, ComplianceState::kSafeStop)
      << "the reset request never reached the state machine";
  EXPECT_FALSE(ctrl->HasLatchedFault());
}

TEST(ComplianceAdmittanceCoupling, AHeldTickReportsTheLatchedStateRatherThanHolding) {
  // A held tick does not step the FSM and must report its actual state; forcing
  // HOLDING would hide a latched SAFE_STOP from the diagnostic row.
  YAML::Node cfg = ComplianceConfig();
  cfg["singularity_critical"] = 100.0;
  auto ctrl = BringUp(cfg);
  Driver d{ctrl.get()};
  ASSERT_EQ(d.Run(2, Wrench6{}).state, ComplianceState::kSafeStop);

  d.state.devices[0].num_channels = kArmDof - 2;  // F5 gate: the arm goes unreadable
  const auto held = d.Run(5, Wrench6{});
  ASSERT_FALSE(held.engaged) << "the hold path never ran";
  EXPECT_EQ(held.state, ComplianceState::kSafeStop)
      << "a held tick reported HOLDING while the state machine was latched";
}

// ── Holds that are not the F5 gate (#469 review) ────────────────────────────

TEST(ComplianceAdmittanceCoupling, AMidFunctionHoldExpiresTheWrenchLikeEveryOtherHold) {
  // The non-finite-Jacobian hold returns mid-ComputeControl, before the pipeline
  // Update: the wrench age (advanced in Read()) would freeze, and the resume tick
  // would apply a stale force at full weight (§10.6 last-value hold).
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  const auto running = d.Run(kResponseTicks, ForceX(10.0));
  ASSERT_TRUE(running.engaged);
  ASSERT_TRUE(running.status.valid) << "the fixture never got a wrench into the pipeline";
  ASSERT_GT(running.deviation[0], 0.01) << "the law was not actually running";

  // Non-finite joint state, deliberately NOT the F5 gate.
  d.arm_meas[0] = std::numeric_limits<double>::quiet_NaN();
  const auto held = d.RunSilent(10);

  EXPECT_FALSE(held.engaged) << "the mid-function hold never disengaged the law";
  EXPECT_FALSE(held.status.valid)
      << "the pipeline still owns the pre-hold sample: its age froze for the whole hold instead of "
         "expiring, so the resume tick would hand a stale wrench to the law at full weight";
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(held.deviation[i], 0.0)
        << "component " << i << ": the deviation survived a hold and would be commanded on resume";
  }
}

TEST(ComplianceAdmittanceCoupling, AControlFrameHoldExpiresTheWrenchLikeEveryOtherHold) {
  // The second mid-function return (frame transition), up to
  // kComplianceVtcpFrameWaitTicks: an external goal authored in one control frame
  // while another is live (#292).
  YAML::Node cfg = ComplianceConfig();
  cfg["virtual_tcp_mode"] = "centroid";
  auto ctrl = BringUp(cfg);
  const std::array<double, 6> target = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};
  ctrl->SetDeviceTarget(0, std::span<const double>(target));  // EXTERNAL: not a hold seed
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  const auto running = d.Run(200, ForceX(10.0));
  ASSERT_TRUE(running.engaged);
  ASSERT_TRUE(running.status.valid) << "the fixture never got a wrench into the pipeline";

  // A live gains write: ClassifyFrameTransition's kHoldExternal.
  auto g = ctrl->get_gains();
  g.vtcp.mode = integrated_bringup::VirtualTcpMode::kDisabled;
  ctrl->set_gains(g);

  const auto held = d.RunSilent(20);
  EXPECT_FALSE(held.engaged) << "the frame hold never disengaged the law";
  EXPECT_FALSE(held.status.valid)
      << "the pipeline still owns the pre-hold sample: through a hold that can run for "
      << "1000 ticks its age would not advance at all, and the resume tick would apply a "
      << "two-second-old wrench at full weight";
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(held.deviation[i], 0.0) << "component " << i << ": the deviation survived the hold";
  }
}

TEST(ComplianceAdmittanceCoupling, AHoldClearsTheSourceVerdictItCanNoLongerRefresh) {
  // ComputeSecondary is the only writer of the source verdict and does not run
  // under E-STOP; uncleared, a dead estimate's verdict gates the FSM on resume.
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.state.devices[1].num_inference_groups = 4;
  for (int f = 0; f < 3; ++f) {
    integrated_bringup::testfx::SetFingertipForce(d.state, f, 3.0F);
  }
  const auto with_source = d.Run(50, Wrench6{});
  ASSERT_NE(with_source.invalid_reason, 0)
      << "the pull lane never produced a verdict, so this test cannot show it being cleared";

  ctrl->TriggerEstop();
  const auto halted = d.Run(5, Wrench6{});
  ASSERT_FALSE(halted.engaged);
  EXPECT_EQ(halted.invalid_reason, 0)
      << "the verdict outlived the estimate it describes and would gate the FSM on resume";
  EXPECT_FALSE(halted.quality_low);
}

// PROC-7: an E-STOP tick stores this tick's GraspState. Read through the
// SeqLock: a tick that stored nothing republishes the pre-E-STOP body.
TEST(ComplianceAdmittanceCoupling, AnEstopTickPublishesThisTicksGraspState) {
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};
  d.state.devices[1].num_inference_groups = 4;
  for (int f = 0; f < 3; ++f) {
    integrated_bringup::testfx::SetFingertipForce(d.state, f, 5.0F);
  }
  d.Run(1, Wrench6{});
  ASSERT_TRUE(ctrl->GetPublishedGraspStateForTesting().grasp_detected);

  // Released during the E-STOP: the published body must follow the sensors.
  ctrl->TriggerEstop();
  for (int f = 0; f < 3; ++f) {
    integrated_bringup::testfx::SetFingertipForce(d.state, f, 0.0F);
  }
  d.Run(1, Wrench6{});
  const auto published = ctrl->GetPublishedGraspStateForTesting();
  EXPECT_EQ(published.num_active_contacts, 0);
  EXPECT_FALSE(published.grasp_detected);
  EXPECT_FALSE(published.pull.valid);
}

// ── §10.7 ramp vs §10.6 lattice ─────────────────────────────────────────────

TEST(ComplianceAdmittanceCoupling, ABiasReEntryReArmsTheActivationRamp) {
  // Withheld pulls let the controller reach RUNNING with the bias still owed; the
  // ramp must not be spent on that idle stretch, or the first real force lands at
  // alpha = 1. The average count is SET here: no profile ships one (D-A5).
  YAML::Node cfg = ComplianceConfig();
  cfg["external_wrench"]["bias_calibration_samples"] = kBiasSamplesUnderTest;
  auto ctrl = BringUp(cfg);
  Driver d{ctrl.get()};

  const auto idle = d.RunSilent(kSettleTicks);
  ASSERT_EQ(idle.alpha, 1.0) << "the no-source path must still reach RUNNING (D-A7)";
  ASSERT_FALSE(idle.status.valid);

  // Measured ON the commit tick: a ramp restarted at data arrival would have
  // accrued ~0.4 by then, a suspended one only this tick's dt.
  double alpha_at_commit = -1.0;
  for (int k = 0; k < 200 && alpha_at_commit < 0.0; ++k) {
    const auto p = d.Run(1, ForceX(10.0));
    if (p.status.bias_calibrated) {
      alpha_at_commit = p.alpha;
    }
  }
  ASSERT_GE(alpha_at_commit, 0.0)
      << "the average never committed — this test is not about what it thinks";
  EXPECT_LT(alpha_at_commit, 0.01)
      << "the ramp had already run during the bias average, so the first wrench the law ever "
         "conditioned entered at alpha="
      << alpha_at_commit << " instead of at the start of the ramp";

  // And it still finishes.
  EXPECT_EQ(d.Run(kSettleTicks, ForceX(10.0)).alpha, 1.0);
}

// ── #497: a source that dies mid-average must not hold the arm ──────────────

TEST(ComplianceAdmittanceCoupling, AnAverageThatCanNoLongerCommitReleasesTheRampAndDegrades) {
  // #497 (p1b `260904_1023`): 22 samples against a 100-sample average, then the
  // producer went quiet and alpha stayed 0 with nothing raised. Two mechanisms:
  //   1. `bias_average_owed` suspended the ramp on an unpayable debt
  //      (`WrenchInput::Read`'s `valid` is STICKY);
  //   2. the re-entry edge re-fired every tick, forcing BIAS_CALIBRATING, which
  //      ignores degrade causes, so `wrench_timeout` never showed as DEGRADED.
  // Order matters: no producer, short burst, silence — the edge exists only
  // because the gate was released first.
  YAML::Node cfg = ComplianceConfig();
  cfg["external_wrench"]["bias_calibration_samples"] = kBiasSamplesUnderTest;
  auto ctrl = BringUp(cfg);
  Driver d{ctrl.get()};

  const auto idle = d.RunSilent(kSettleTicks);
  ASSERT_EQ(idle.alpha, 1.0) << "the no-source path must still reach RUNNING (D-A7)";

  // The average CANNOT commit from here.
  constexpr int kSamplesBeforeTheProducerDies = 22;
  int begins = 0;
  for (int k = 0; k < kSamplesBeforeTheProducerDies; ++k) {
    if (d.Run(1, ForceX(kProbeForceX)).status.begin_bias_calibration) {
      ++begins;
    }
  }

  // Past `timeout`, then the 0.5 s ramp twice over.
  constexpr int kSilentTicksAfterDeath = 800;
  DemoComplianceController::ComplianceProbe last;
  for (int k = 0; k < kSilentTicksAfterDeath; ++k) {
    last = d.RunSilent(1);
    if (last.status.begin_bias_calibration) {
      ++begins;
    }
  }

  EXPECT_EQ(begins, 1) << "BIAS_CALIBRATING was re-entered " << begins
                       << " times. The re-entry is an EDGE — a producer that stopped publishing "
                          "must not re-announce it on every tick (#497 mechanism 2)";
  EXPECT_FALSE(last.status.bias_calibrated)
      << "the average committed from 22 samples, so this test is not about what it thinks";
  EXPECT_EQ(last.alpha, 1.0)
      << "the ramp is still suspended on an average that can never commit (#497 mechanism 1) — "
         "alpha="
      << last.alpha;
  EXPECT_EQ(last.state, ComplianceState::kDegraded)
      << "a dead producer must be VISIBLE. wrench_timeout was raised the whole time; it reaches "
         "the FSM only at the HOLDING edge, which a suspended ramp never gets to";
}

TEST(ComplianceAdmittanceCoupling, TheRampArmsOnTheFirstWrenchEvenWithNoBiasAverage) {
  // THE SHIPPED CONFIG's version of the same question, and the one no test
  // With `bias_calibration_samples: 0` (every profile), the re-entry edge never
  // fires, yet the first wrench of a grasp must still enter at alpha ≈ 0 (§10.7)
  // rather than after an idle stretch spent the ramp. Config exactly as shipped.
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};

  const auto idle = d.RunSilent(kSettleTicks);
  ASSERT_EQ(idle.alpha, 1.0) << "the ramp did not complete against the idle stretch, so the "
                                "hazard this test is about was never set up";
  ASSERT_FALSE(idle.status.valid) << "something published during the idle stretch";

  const auto first = d.Run(1, ForceX(kProbeForceX));
  ASSERT_TRUE(first.status.valid) << "the wrench never arrived";
  ASSERT_TRUE(first.status.bias_calibrated)
      << "an average is running — this profile is supposed to ship bias_calibration_samples: 0";
  EXPECT_LT(first.alpha, 0.01)
      << "the first wrench of the grasp entered the law at alpha=" << first.alpha
      << " — the ramp was spent on ticks with nothing to ramp and never re-armed";
  EXPECT_GT(first.alpha, 0.0) << "the ramp is not advancing at all, which is a different bug";

  // And it climbs from there rather than staying pinned.
  EXPECT_EQ(d.Run(kSettleTicks, ForceX(kProbeForceX)).alpha, 1.0);
}

// ── #469 D-A15: a re-seed from the measurement collapses x̃ with it ─────────

/// Any reachable goal: the defect is in how X_d is re-seeded, not where it goes.
constexpr std::array<double, 6> kSomeGoal = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};

TEST(ComplianceAdmittanceCoupling, ANewGoalCollapsesTheCompliantFrameInsteadOfCountingItTwice) {
  // A goal re-seeds X_d from the MEASURED control frame, which already realises
  // X_d ⊕ x̃: a standing x̃ would count twice (up to 0.15 m of error on one tick,
  // under `pose_error_limit`). Permanent since D-A3 removed the spring (#469).
  auto ctrl = BringUp(ComplianceConfig());
  const auto& law = ctrl->GetAdmittanceParamsForTesting().admittance;
  Driver d{ctrl.get()};

  d.Run(kSettleTicks, Wrench6{});
  const auto loaded = d.Run(kResponseTicks, ForceX(kProbeForceX));
  ASSERT_GT(loaded.deviation[0], 0.01)
      << "no deviation was accrued, so nothing can be double-counted";
  ASSERT_LT(loaded.deviation[0], law.max_displacement_lin - 0.01)
      << "the frame is against the §7.4 box, which bounds the step this test measures";
  const Eigen::Vector3d before = loaded.tcp_position;

  ctrl->SetDeviceTarget(0, std::span<const double>(kSomeGoal));
  // Goal tick UNLOADED, to measure the step alone.
  const auto seeded = d.Run(1, Wrench6{});
  // Not exactly zero: this tick's Step sees the decaying filter (~4e-6 m).
  EXPECT_LT(std::abs(seeded.deviation[0]), 1e-4)
      << "x̃ survived the re-seed — X_d moved onto the measurement that already contained it";

  // And the arm did not move: the collapse is not a jump. Legitimate travel is
  // ~1 mm of trajectory against ~31 mm for a frame counted twice.
  constexpr int kWatchTicks = 50;
  const auto after = d.Run(kWatchTicks, Wrench6{});
  EXPECT_LT((after.tcp_position - before).norm(), 5e-3)
      << "the arm was commanded away from where it stood — either the deviation was applied "
         "twice, or collapsing it pulled the arm back and threw the guided pose away";
}

TEST(ComplianceAdmittanceCoupling, TheDisplacementEnvelopeIsSpentPerReSeedNotPerActivation) {
  // With K_p^a = 0 nothing else returns x̃, so a re-seed gives the envelope back.
  auto ctrl = BringUp(ComplianceConfig());
  const auto& law = ctrl->GetAdmittanceParamsForTesting().admittance;
  Driver d{ctrl.get()};

  d.Run(kSettleTicks, Wrench6{});
  const double first = d.Run(kResponseTicks, ForceX(kProbeForceX)).deviation[0];
  ASSERT_GT(first, 0.01);

  ctrl->SetDeviceTarget(0, std::span<const double>(kSomeGoal));
  d.Run(1, Wrench6{});
  const double second = d.Run(kResponseTicks, ForceX(kProbeForceX)).deviation[0];

  EXPECT_NEAR(second, first, 5e-3)
      << "the second guide did not start from zero — the envelope is still being spent per "
         "activation";
  EXPECT_LT(second, law.max_displacement_lin - 0.01)
      << "the second guide ran into the §7.4 box, which is what a frame that accumulates across "
         "re-seeds does";
}

TEST(ComplianceAdmittanceCoupling, AControlFrameKindChangeDisownsTheWrenchWithTheFrame) {
  // Only `verdict.publish` (needs `vtcp.valid`) moves `wrench_apply_point_`: when
  // the vTCP drops, the control point hops to tool0, the apply point stays, and
  // the transport invents a moment (D-A2) that K_p^a_rot = 0 never returns. So a
  // frame KIND change must disown the sample.
  // vTCP turned on by hand: hardware profiles ship `centroid`, iiwa7_leap ships
  // `disabled`, under which the kind could never change.
  auto ctrl = BringUp(ComplianceConfig());
  Driver d{ctrl.get()};

  const Eigen::Vector3d tool0_origin = d.Run(1, Wrench6{}).task_origin;
  auto gains = ctrl->get_gains();
  gains.vtcp.mode = integrated_bringup::VirtualTcpMode::kCentroid;
  ctrl->set_gains(gains);

  const Eigen::Vector3d vtcp_origin = d.Run(kSettleTicks, Wrench6{}).task_origin;
  ASSERT_GT((vtcp_origin - tool0_origin).norm(), 0.01)
      << "the control point never moved onto the virtual TCP, so there is no frame KIND for the "
         "change below to flip — every assertion after this would be vacuous";

  const auto loaded = d.Run(kResponseTicks, ForceX(kProbeForceX));
  ASSERT_GT(loaded.deviation[0], 0.01) << "nothing was accrued to be carried across the change";
  ASSERT_TRUE(loaded.status.valid) << "there is no sample to disown";

  // Back off: kReseed with the frame KIND changed (as a vTCP that stops
  // resolving mid-grasp).
  gains.vtcp.mode = integrated_bringup::VirtualTcpMode::kDisabled;
  ctrl->set_gains(gains);

  const auto flipped = d.Run(1, ForceX(kProbeForceX));
  EXPECT_FALSE(flipped.status.valid)
      << "the sample outlived the frame it was measured in — its apply point now names a point "
         "the control frame has left";
  EXPECT_LT(flipped.wrench_lwa.tail<3>().norm(), 1e-9)
      << "the transport turned the vTCP offset into a lever arm and invented a moment (D-A2 says "
         "this wrench carries none)";
  EXPECT_TRUE(flipped.deviation.isZero(0.0))
      << "the compliant frame survived a re-seed onto a different control point";
}

// ── Config validation ───────────────────────────────────────────────────────

TEST(ComplianceAdmittanceCoupling, ANonPositiveDegradedRecoveryTimeIsRejected) {
  // A zero dwell (which `std::max(0.0, v)` admitted) chatters DEGRADED ↔ RUNNING.
  for (const double bad : {0.0, -0.1}) {
    YAML::Node cfg = ComplianceConfig();
    cfg["degraded_recovery_time"] = bad;
    auto ctrl = NewController();
    try {
      ctrl->LoadConfig(cfg);
      ADD_FAILURE() << "degraded_recovery_time = " << bad << " was accepted";
    } catch (const std::runtime_error& e) {
      // Named, so an unrelated throw cannot pass.
      EXPECT_NE(std::string(e.what()).find("degraded_recovery_time"), std::string::npos)
          << "threw for a different reason: " << e.what();
    }
  }
}

// ── §7.3 joint tail: the arm command is bounded by the joint limits (#478) ───
//
// The tail algebra is rtc_controllers' (test_joint_command_tail); here: this
// binding CALLS it on the arm device with its limits and margin.

/// The arm band narrowed to `home ± half` — §7.5 caps the compliant frame's
/// travel, so no wrench here would reach a real limit.
std::map<std::string, rtc::DeviceNameConfig> NarrowArmBand(double half) {
  auto configs = MakeIiwa7LeapDeviceConfigs();
  auto& limits = configs["iiwa7"].joint_limits.value();
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    limits.position_lower[ui] = kArmHome[ui] - half;
    limits.position_upper[ui] = kArmHome[ui] + half;
  }
  return configs;
}

/// Settle, push 30 N, and return how far any arm joint ended up from home.
double FreeExcursion(DemoComplianceController& ctrl) {
  Driver d{&ctrl};
  d.Run(kSettleTicks, Wrench6{});
  d.Run(kResponseTicks, ForceX(30.0));
  double excursion = 0.0;
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    excursion = std::max(excursion, std::abs(d.arm_meas[ui] - kArmHome[ui]));
  }
  return excursion;
}

TEST(ComplianceJointTail, TheArmCommandStaysInsideTheConfiguredBand) {
  constexpr double kHalf = 0.005;

  // Positive control: unbounded, the same program must travel past kHalf.
  const double free_excursion = FreeExcursion(*BringUp(ComplianceConfig()));
  ASSERT_GT(free_excursion, kHalf)
      << "the unbounded run never left the band, so the bounded run proves nothing";

  auto ctrl = NewController();
  ctrl->LoadConfig(ComplianceConfig());
  ctrl->SetDeviceNameConfigs(NarrowArmBand(kHalf));
  ASSERT_EQ(ctrl->on_activate(InactiveState()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);

  Driver d{ctrl.get()};
  std::array<double, kArmDof> prev = kArmHome;
  bool moved = false;
  const auto tick = [&](int n, const Wrench6& w) {
    for (int k = 0; k < n; ++k) {
      d.Run(1, w);
      for (int i = 0; i < kArmDof; ++i) {
        const auto ui = static_cast<std::size_t>(i);
        const double q = d.arm_meas[ui];
        ASSERT_GE(q, kArmHome[ui] - kHalf - 1e-12) << "joint " << i << " below its band";
        ASSERT_LE(q, kArmHome[ui] + kHalf + 1e-12) << "joint " << i << " above its band";
        // Bounds the step that SURVIVES the clamp, not the solve output.
        const double v_max = MakeIiwa7LeapDeviceConfigs()["iiwa7"].joint_limits->max_velocity[ui];
        ASSERT_LE(std::abs(q - prev[ui]), v_max * kDt + 1e-12) << "joint " << i << " jumped";
        moved = moved || std::abs(q - kArmHome[ui]) > 1e-9;
        prev[ui] = q;
      }
    }
  };
  tick(kSettleTicks, Wrench6{});
  tick(kResponseTicks, ForceX(30.0));
  EXPECT_TRUE(moved) << "the arm never moved at all — the band was never tested";
}

// ── §7.3 joint tail: what the band did is REPORTED (#484) ───────────────
//
// An arm held against its band and a settled arm are the same flat trajectory
// otherwise. Asserted on `GetJointTailStatsForTesting()`, not the throttled WARN
// (its state is a process-global static, so order-dependent).

/// Every arm band moved entirely BELOW `kArmHome`. Only a base outside the band
/// makes the clamp WIDEN the step, which is what exercises the REBOUND; hence
/// `gap` > `max_velocity·dt`.
std::map<std::string, rtc::DeviceNameConfig> ArmBandBelowHome(double gap, double width) {
  auto configs = MakeIiwa7LeapDeviceConfigs();
  auto& limits = configs["iiwa7"].joint_limits.value();
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    limits.position_upper[ui] = kArmHome[ui] - gap;
    limits.position_lower[ui] = kArmHome[ui] - gap - width;
  }
  return configs;
}

TEST(ComplianceJointTail, TheClampIsSilentOnAShippedBandAndCountedOnANarrowedOne) {
  constexpr double kHalf = 0.005;

  // Negative control first: the shipped band must be quiet, or a stuck counter
  // would pass the narrowed run.
  double free_excursion = 0.0;
  {
    auto ctrl = BringUp(ComplianceConfig());
    free_excursion = FreeExcursion(*ctrl);
    EXPECT_TRUE(ctrl->GetJointTailStatsForTesting().Quiet())
        << "the shipped iiwa7 band clamped a command — either the limits moved or the counter is "
           "stuck on";
  }
  // ...and it must travel past the narrowed band.
  // ...and the same program must travel further than the narrowed band is wide,
  // or the run below would be quiet because nothing moved.
  ASSERT_GT(free_excursion, kHalf)
      << "the unbounded run never left the band, so the bounded run proves nothing";

  auto ctrl = BringUp(ComplianceConfig(), NarrowArmBand(kHalf));
  Driver d{ctrl.get()};
  d.Run(kSettleTicks, Wrench6{});
  d.Run(kResponseTicks, ForceX(30.0));

  const auto& stats = ctrl->GetJointTailStatsForTesting();
  EXPECT_GT(stats.clamp_ticks.load(), 0U) << "the arm was held at the band and nothing counted it";
  EXPECT_GE(stats.clamp_joint_events.load(), stats.clamp_ticks.load())
      << "joint-events cannot be fewer than the ticks that produced them";
  EXPECT_GE(stats.max_clamped_joints.load(), 1U);
  EXPECT_NE(stats.first_tick.load(), 0U) << "the tick window was never stamped";
  EXPECT_LE(stats.first_tick.load(), stats.last_tick.load());
  EXPECT_FALSE(stats.Quiet());

  // Per-activation totals.
  ASSERT_EQ(ctrl->on_activate(InactiveState()),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(stats.Quiet()) << "on_activate did not reset the joint-tail totals";
}

TEST(ComplianceJointTail, AClampThatWidensTheStepIsCountedAsARebound) {
  // One tick of travel is ~3.4 mrad (1.71 rad/s · kDt); the gap is far past it.
  constexpr double kGap = 0.05;
  const auto& limits = MakeIiwa7LeapDeviceConfigs()["iiwa7"].joint_limits.value();
  double slowest_step = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kArmDof; ++i) {
    slowest_step = std::min(slowest_step, limits.max_velocity[static_cast<std::size_t>(i)] * kDt);
  }
  ASSERT_GT(kGap, slowest_step) << "the gap no longer outruns one tick of travel";

  auto ctrl = BringUp(ComplianceConfig(), ArmBandBelowHome(kGap, /*width=*/0.5));
  Driver d{ctrl.get()};
  d.Run(20, Wrench6{});  // no wrench needed: the base is outside the band already

  const auto& stats = ctrl->GetJointTailStatsForTesting();
  EXPECT_GT(stats.clamp_ticks.load(), 0U);
  // The ORDER: rebound before clamp is a no-op and the arm jumps kGap in one
  // tick with this counter at 0.
  EXPECT_GT(stats.rebound_ticks.load(), 0U)
      << "the clamp widened the step and nothing rebounded it — §7.3's order is reversed";
  EXPECT_GE(stats.rebound_joint_events.load(), stats.rebound_ticks.load());
}

// ── virtual_tcp_* parameters (#847) ─────────────────────────────────────────
//
// Inactive-only, as in the task binding; here the vTCP is also the wrench
// application point. BringUp() leaves the controller active.
TEST(ComplianceVtcpParams, VtcpParamSetRefusedWhileActive) {
  auto ctrl = BringUp(ComplianceConfig());
  ASSERT_TRUE(ctrl->IsActiveForTesting());
  const auto before = ctrl->get_gains().vtcp;

  for (const auto& p : {
           rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "centroid"),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam,
                             std::vector<double>{0.0, 0.0, 0.05}),
           rclcpp::Parameter(integrated_bringup::kVirtualTcpOrientationParam,
                             std::vector<double>{0.0, 0.0, 0.1}),
       }) {
    const auto r = ctrl->OnGainParametersSetForTesting({p});
    EXPECT_FALSE(r.successful) << p.get_name() << " accepted while active";
    EXPECT_EQ(r.reason, integrated_bringup::kVtcpRefusedActiveReason);
  }
  const auto after = ctrl->get_gains().vtcp;
  EXPECT_EQ(after.mode, before.mode);
  EXPECT_EQ(after.offset, before.offset);
  EXPECT_EQ(after.orientation, before.orientation);
}

// A negative or non-finite δ is the parser's (NUM-6b); an inverted band is this
// fixture's (rationale in compliance/lifecycle.cpp). It drives the CM's real
// order (Pass 1 → 2 → 3), which is what makes the gate reachable.
class RclcppSuite : public ::testing::Test {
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
};

class ComplianceMarginGate : public RclcppSuite {
 protected:
  /// The full CM order for one margin value: Pass 1, Pass 2, Pass 3.
  static rtc::RTControllerInterface::CallbackReturn ConfigureWithMargin(double margin) {
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    auto node =
        std::make_shared<rclcpp_lifecycle::LifecycleNode>("compliance_margin_gate", "", opts);
    auto ctrl = NewController();
    YAML::Node cfg = ComplianceConfig();
    cfg["joint_limit_margin"] = margin;
    ctrl->LoadConfig(cfg);
    ctrl->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
    return ctrl->on_configure(rclcpp_lifecycle::State{}, node, cfg);
  }
};

TEST_F(ComplianceMarginGate, AMarginThatInvertsAJointBandIsRejected) {
  // Derived from the configs, so a limit change cannot stale it.
  const auto limits = MakeIiwa7LeapDeviceConfigs()["iiwa7"].joint_limits.value();
  double narrowest = std::numeric_limits<double>::infinity();
  for (int i = 0; i < kArmDof; ++i) {
    const auto ui = static_cast<std::size_t>(i);
    narrowest = std::min(narrowest, limits.position_upper[ui] - limits.position_lower[ui]);
  }
  ASSERT_TRUE(std::isfinite(narrowest));

  // A PAIR differing in one number, so the refusal is attributable to the margin.
  EXPECT_EQ(ConfigureWithMargin(narrowest / 2.0 - 1e-3),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS)
      << "a margin that leaves the band intact was refused";
  EXPECT_EQ(ConfigureWithMargin(narrowest / 2.0 + 1e-3),
            rtc::RTControllerInterface::CallbackReturn::FAILURE)
      << "a margin of " << (narrowest / 2.0 + 1e-3) << " rad inverted a " << narrowest
      << " rad band and was accepted";
}

// The node half of #847, same Pass 1 → 3 order: only here does a set go through
// rclcpp's parameter path, and only here can a value be stored while the hook is
// gone (cleaned up) and reach the gains unvalidated.
class ComplianceVtcpParamsNode : public RclcppSuite {
 protected:
  void SetUp() override {
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("compliance_vtcp_params", "", opts);
    ctrl_ = NewController();
    cfg_ = ComplianceConfig();
    ctrl_->LoadConfig(cfg_);
    ctrl_->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
    ASSERT_EQ(ctrl_->on_configure(rclcpp_lifecycle::State{}, node_, cfg_),
              rtc::RTControllerInterface::CallbackReturn::SUCCESS);
    seed_ = ctrl_->get_gains().vtcp;
  }

  std::vector<double> NodeArray(const char* name) const {
    return node_->get_parameter(name).as_double_array();
  }

  static std::vector<double> AsVector(const std::array<double, 3>& a) {
    return {a.begin(), a.end()};
  }

  const rclcpp_lifecycle::State inactive_{lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                          "inactive"};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<DemoComplianceController> ctrl_;
  YAML::Node cfg_;
  integrated_bringup::VirtualTcpConfig seed_;
};

TEST_F(ComplianceVtcpParamsNode, DeclaresTheYamlSeedAndGatesTheRealHookOnActivity) {
  EXPECT_EQ(node_->get_parameter(integrated_bringup::kVirtualTcpModeParam).as_string(),
            integrated_bringup::VirtualTcpModeName(seed_.mode));
  EXPECT_EQ(NodeArray(integrated_bringup::kVirtualTcpOffsetParam), AsVector(seed_.offset));
  EXPECT_EQ(NodeArray(integrated_bringup::kVirtualTcpOrientationParam),
            AsVector(seed_.orientation));

  // Inactive: one atomic set reaches the gains.
  const std::vector<double> moved{0.0, 0.0, 0.05};
  auto r = node_->set_parameters_atomically(
      {rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam, moved)});
  ASSERT_TRUE(r.successful) << r.reason;
  EXPECT_EQ(AsVector(ctrl_->get_gains().vtcp.offset), moved);

  // An integer array is refused by the declared type.
  r = node_->set_parameters_atomically({rclcpp::Parameter(
      integrated_bringup::kVirtualTcpOffsetParam, std::vector<int64_t>{0, 0, 1})});
  EXPECT_FALSE(r.successful);
  EXPECT_EQ(AsVector(ctrl_->get_gains().vtcp.offset), moved);

  // Active: the hook refuses; neither gains nor server moves.
  ASSERT_EQ(ctrl_->on_activate(inactive_), rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  r = node_->set_parameters_atomically({rclcpp::Parameter(
      integrated_bringup::kVirtualTcpOffsetParam, std::vector<double>{0.0, 0.0, 0.09})});
  EXPECT_FALSE(r.successful);
  EXPECT_EQ(r.reason, integrated_bringup::kVtcpRefusedActiveReason);
  EXPECT_EQ(AsVector(ctrl_->get_gains().vtcp.offset), moved);
  EXPECT_EQ(NodeArray(integrated_bringup::kVirtualTcpOffsetParam), moved);
}

// on_cleanup drops the hook but leaves the parameters declared, so a set is then
// stored unchecked. The next configure must keep a valid value and fall back to
// the YAML seed (gains AND server) for an invalid one.
TEST_F(ComplianceVtcpParamsNode, AValueStoredWhileCleanedUpIsCheckedAtTheNextConfigure) {
  ASSERT_EQ(ctrl_->on_cleanup(inactive_), rtc::RTControllerInterface::CallbackReturn::SUCCESS);

  const std::vector<double> kept{0.0, 0.0, 0.07};
  ASSERT_TRUE(
      node_->set_parameter(rclcpp::Parameter(integrated_bringup::kVirtualTcpOffsetParam, kept))
          .successful);
  ASSERT_TRUE(
      node_->set_parameter(rclcpp::Parameter(integrated_bringup::kVirtualTcpModeParam, "bogus"))
          .successful)
      << "the hook is still registered after cleanup, so this test no longer reaches the "
         "configure-time check";

  // The same Pass 1 → 3 order SetUp used.
  ctrl_->LoadConfig(cfg_);
  ctrl_->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
  ASSERT_EQ(ctrl_->on_configure(rclcpp_lifecycle::State{}, node_, cfg_),
            rtc::RTControllerInterface::CallbackReturn::SUCCESS);

  const auto g = ctrl_->get_gains().vtcp;
  EXPECT_EQ(g.mode, seed_.mode) << "an off-whitelist stored mode reached the gains";
  EXPECT_EQ(node_->get_parameter(integrated_bringup::kVirtualTcpModeParam).as_string(),
            integrated_bringup::VirtualTcpModeName(seed_.mode))
      << "the server still holds the refused mode, so a later get reports a frame not in use";
  EXPECT_EQ(AsVector(g.offset), kept) << "a valid stored offset did not survive reconfigure";
  EXPECT_EQ(NodeArray(integrated_bringup::kVirtualTcpOffsetParam), kept);
}

}  // namespace
