// ── DemoComplianceController ≡ DemoTaskController while the wrench is withheld
//
// Outside the §7 admittance lane the compliance controller is a renamed copy of
// DemoTaskController (#469 S2), and with the external wrench withheld the law
// contributes nothing: identical output on identical input is the specification
// of everything it copied, checked only here.
//
// Needed because adding a controller breaks nothing: the per-controller suites
// enumerate controller names by hand, so a rename that changed which YAML key is
// read or a source left out of CMakeLists ships green. Equivalence composes with
// those suites (they assert DemoTaskController is right in scenario S, this file
// that compliance does the SAME in S), so the tick programs transcribe their
// scenarios: narrow device, invalid device, E-STOP ramp, mid-flight target,
// fingertip contact. Where those suites also list demo_compliance they watch what
// the copy does NOT share; this file does not cover that.
//
// Compared (narrowed by the law, #469 S3):
//   * config, minus the blocks and three renamed gains the compliance controller
//     owns, each with its own assertion here;
//   * behaviour WHILE THE WRENCH IS WITHHELD — RunAndCompare asserts the
//     withholding, or this would go vacuous once the fixture gains a grasp.
// The law itself: test_compliance_admittance_coupling.cpp.
//
// Comparison is BITWISE: the owned lanes are inert here (wrench withheld,
// `joint_limit_margin` 0, no §7 fault), so every double must match; a tolerance
// would absorb the small divergence a bad rename produces. Also NaN == NaN.
// ─────────────────────────────────────────────────────────────────────────────
#include "iiwa7_leap_test_fixture.hpp"
#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "integrated_bringup/controllers/demo_task_controller.hpp"
#include "integrated_bringup/logging/compliance_diag_log_pod.hpp"
#include "integrated_bringup/support/compliance_wrench_source.hpp"
#include "integrated_bringup/support/demo_shared_config.hpp"
#include "rtc_controllers/params/task_admittance_params.hpp"
#include "shipped_config_test_fixture.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using integrated_bringup::ApplyDemoSharedConfig;
using integrated_bringup::ComplianceWrenchSource;
using integrated_bringup::DemoComplianceController;
using integrated_bringup::DemoSharedConfig;
using integrated_bringup::DemoTaskController;
using rtc::ControllerOutput;
using rtc::ControllerState;
using rtc::DeviceOutput;

using integrated_bringup::testfx::kArmDof;
using integrated_bringup::testfx::kArmHome;
using integrated_bringup::testfx::kDt;
using integrated_bringup::testfx::kHandDof;
using integrated_bringup::testfx::MakeIiwa7LeapDeviceConfigs;
using integrated_bringup::testfx::MakeIiwa7LeapState;
using integrated_bringup::testfx::MergeShippedShared;
using integrated_bringup::testfx::ResolvedShared;
using integrated_bringup::testfx::SetFingertipForce;
using integrated_bringup::testfx::SharedIiwa7LeapBuilder;
using integrated_bringup::testfx::SharedIiwa7LeapModelConfig;
using integrated_bringup::testfx::ShippedControllerNode;

// Tripwire for SameOutput()'s hand-written member list — see the test that
// reads it. Updated together with that list, never on its own.
constexpr std::size_t kExpectedControllerOutputSize = 41944;

// Only iiwa7_leap gets the behavioural half (the URDF fixture models it); the
// other two are held by the config comparison alone.

constexpr std::array<const char*, 3> kProfiles = {"iiwa7_leap", "ur5e_p1a", "ur5e_p1b"};

// ── Bitwise field-by-field output comparison ─────────────────────────────────

bool SameBits(double a, double b) {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

template <std::size_t N>
::testing::AssertionResult SameArray(const std::array<double, N>& a, const std::array<double, N>& b,
                                     const char* what) {
  for (std::size_t i = 0; i < N; ++i) {
    if (!SameBits(a[i], b[i])) {
      return ::testing::AssertionFailure()
             << what << "[" << i << "]: task=" << a[i] << " compliance=" << b[i];
    }
  }
  return ::testing::AssertionSuccess();
}

::testing::AssertionResult SamePose(const rtc::Pose& a, const rtc::Pose& b, const char* what) {
  for (std::size_t i = 0; i < a.position.size(); ++i) {
    if (!SameBits(a.position[i], b.position[i])) {
      return ::testing::AssertionFailure() << what << ".position[" << i << "]";
    }
  }
  for (std::size_t i = 0; i < a.quaternion.size(); ++i) {
    if (!SameBits(a.quaternion[i], b.quaternion[i])) {
      return ::testing::AssertionFailure() << what << ".quaternion[" << i << "]";
    }
  }
  return ::testing::AssertionSuccess();
}

// Every field named: a byte loop would also compare uninitialised padding.
::testing::AssertionResult SameDevice(const DeviceOutput& a, const DeviceOutput& b, int d) {
  const std::string p = "devices[" + std::to_string(d) + "].";
  if (a.num_channels != b.num_channels) {
    return ::testing::AssertionFailure()
           << p << "num_channels: task=" << a.num_channels << " compliance=" << b.num_channels;
  }
  if (a.goal_type != b.goal_type) {
    return ::testing::AssertionFailure() << p << "goal_type";
  }
  if (a.command_type != b.command_type) {
    return ::testing::AssertionFailure() << p << "command_type";
  }
  if (a.has_pd_gains != b.has_pd_gains) {
    return ::testing::AssertionFailure() << p << "has_pd_gains";
  }
  for (const auto& [lhs, rhs, name] :
       {std::tuple{&a.commands, &b.commands, "commands"},
        std::tuple{&a.goal_positions, &b.goal_positions, "goal_positions"},
        std::tuple{&a.target_positions, &b.target_positions, "target_positions"},
        std::tuple{&a.target_velocities, &b.target_velocities, "target_velocities"},
        std::tuple{&a.trajectory_positions, &b.trajectory_positions, "trajectory_positions"},
        std::tuple{&a.trajectory_velocities, &b.trajectory_velocities, "trajectory_velocities"},
        std::tuple{&a.feedforward, &b.feedforward, "feedforward"},
        std::tuple{&a.pd_kp, &b.pd_kp, "pd_kp"}, std::tuple{&a.pd_kd, &b.pd_kd, "pd_kd"},
        std::tuple{&a.pd_velocities, &b.pd_velocities, "pd_velocities"}}) {
    const auto r = SameArray(*lhs, *rhs, (p + name).c_str());
    if (!r) {
      return r;
    }
  }
  return ::testing::AssertionSuccess();
}

::testing::AssertionResult SameOutput(const ControllerOutput& a, const ControllerOutput& b) {
  if (a.num_devices != b.num_devices) {
    return ::testing::AssertionFailure()
           << "num_devices: task=" << a.num_devices << " compliance=" << b.num_devices;
  }
  if (a.valid != b.valid) {
    return ::testing::AssertionFailure() << "valid: task=" << a.valid << " compliance=" << b.valid;
  }
  if (a.command_type != b.command_type) {
    return ::testing::AssertionFailure() << "command_type";
  }
  // Every slot: writing an undeclared device is a divergence too.
  for (int d = 0; d < ControllerOutput::kMaxDevices; ++d) {
    const auto r = SameDevice(a.devices[static_cast<std::size_t>(d)],
                              b.devices[static_cast<std::size_t>(d)], d);
    if (!r) {
      return r;
    }
  }
  for (const auto& [lhs, rhs, name] :
       {std::tuple{&a.actual_task_positions, &b.actual_task_positions, "actual_task_positions"},
        std::tuple{&a.task_goal_positions, &b.task_goal_positions, "task_goal_positions"},
        std::tuple{&a.trajectory_task_positions, &b.trajectory_task_positions,
                   "trajectory_task_positions"},
        std::tuple{&a.trajectory_task_velocities, &b.trajectory_task_velocities,
                   "trajectory_task_velocities"}}) {
    const auto r = SameArray(*lhs, *rhs, name);
    if (!r) {
      return r;
    }
  }
  if (a.arm_tip_pose_valid != b.arm_tip_pose_valid) {
    return ::testing::AssertionFailure() << "arm_tip_pose_valid";
  }
  if (a.virtual_tcp_pose_valid != b.virtual_tcp_pose_valid) {
    return ::testing::AssertionFailure() << "virtual_tcp_pose_valid";
  }
  if (const auto r = SamePose(a.arm_tip_pose, b.arm_tip_pose, "arm_tip_pose"); !r) {
    return r;
  }
  if (const auto r = SamePose(a.virtual_tcp_pose, b.virtual_tcp_pose, "virtual_tcp_pose"); !r) {
    return r;
  }
  for (std::size_t i = 0; i < a.task_link_poses.size(); ++i) {
    if (a.task_link_pose_valid[i] != b.task_link_pose_valid[i]) {
      return ::testing::AssertionFailure() << "task_link_pose_valid[" << i << "]";
    }
    const auto r = SamePose(a.task_link_poses[i], b.task_link_poses[i],
                            ("task_link_poses[" + std::to_string(i) + "]").c_str());
    if (!r) {
      return r;
    }
  }
  return ::testing::AssertionSuccess();
}

// ── Tick programs ────────────────────────────────────────────────────────────

// One tick's stimulus, identical for both controllers.
struct Tick {
  int arm_channels{kArmDof};  ///< < kArmDof exercises the device-readability gate
  bool arm_valid{true};       ///< false exercises the F5 device-validity gate
  bool hand_valid{true};
  bool estop{false};
  double fingertip_fz{0.0};           ///< > 0 puts a finger in contact
  std::vector<double> arm_target{};   ///< non-empty → SetDeviceTarget(0, ·)
  std::vector<double> hand_target{};  ///< non-empty → SetDeviceTarget(1, ·)
};

// Templated: the two classes share no base exposing these.
template <class Ctrl>
void ApplyTick(Ctrl& ctrl, const Tick& t) {
  if (t.estop != ctrl.IsEstopped()) {
    if (t.estop) {
      ctrl.TriggerEstop();
    } else {
      ctrl.ClearEstop();
    }
  }
  if (!t.arm_target.empty()) {
    ctrl.SetDeviceTarget(0, std::span<const double>(t.arm_target));
  }
  if (!t.hand_target.empty()) {
    ctrl.SetDeviceTarget(1, std::span<const double>(t.hand_target));
  }
}

// State for a tick, with `arm_meas` as the measurement; the loop is closed from
// the TASK command (any mismatch has already failed the comparison).
ControllerState MakeTickState(const Tick& t, const std::array<double, kArmDof>& arm_meas,
                              std::uint64_t iteration) {
  ControllerState state = MakeIiwa7LeapState();
  state.iteration = iteration;
  state.t_relative_s = static_cast<double>(iteration) * kDt;

  auto& dev0 = state.devices[0];
  dev0.num_channels = t.arm_channels;
  dev0.valid = t.arm_valid;
  // An unreported joint reads 0.0, so the narrow tick really exercises the gate.
  dev0.positions = {};
  for (int i = 0; i < t.arm_channels && i < kArmDof; ++i) {
    dev0.positions[static_cast<std::size_t>(i)] = arm_meas[static_cast<std::size_t>(i)];
  }

  state.devices[1].valid = t.hand_valid;
  if (t.fingertip_fz != 0.0) {
    for (int f = 0; f < 3; ++f) {
      SetFingertipForce(state, f, static_cast<float>(t.fingertip_fz));
    }
  }
  return state;
}

template <class Ctrl>
std::unique_ptr<Ctrl> BringUp(const YAML::Node& cfg) {
  auto ctrl = std::make_unique<Ctrl>("", typename Ctrl::Gains{});
  ctrl->SetSystemModelConfig(SharedIiwa7LeapModelConfig());
  ctrl->SetSharedModelBuilder(SharedIiwa7LeapBuilder());
  ctrl->SetControlRate(1.0 / kDt);
  ctrl->LoadConfig(cfg);
  ctrl->SetDeviceNameConfigs(MakeIiwa7LeapDeviceConfigs());
  // ACTIVATE, or the #196 activation-generation gate drops every `arm_target`
  // and "nominal tracking" compares two arms holding still.
  const rclcpp_lifecycle::State inactive(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                         "inactive");
  EXPECT_EQ(ctrl->on_activate(inactive), rtc::RTControllerInterface::CallbackReturn::SUCCESS);
  return ctrl;
}

/// A profile's shipped controller node with the shared config merged in.
YAML::Node MergedShipped(const std::string& profile, const char* controller) {
  YAML::Node cfg = ShippedControllerNode(profile, controller);
  MergeShippedShared(cfg, profile);
  return cfg;
}

// Drive both controllers through the same program and compare every tick.
void RunAndCompare(const std::vector<Tick>& program, const char* what) {
  const std::string profile = "iiwa7_leap";
  const YAML::Node task_cfg = MergedShipped(profile, "demo_task_controller");
  const YAML::Node comp_cfg = MergedShipped(profile, "demo_compliance_controller");

  auto task = BringUp<DemoTaskController>(task_cfg);
  auto comp = BringUp<DemoComplianceController>(comp_cfg);

  std::array<double, kArmDof> arm_meas{};
  for (int i = 0; i < kArmDof; ++i) {
    arm_meas[static_cast<std::size_t>(i)] = kArmHome[static_cast<std::size_t>(i)];
  }

  for (std::size_t k = 0; k < program.size(); ++k) {
    const Tick& t = program[k];
    ApplyTick(*task, t);
    ApplyTick(*comp, t);

    const ControllerState state = MakeTickState(t, arm_meas, static_cast<std::uint64_t>(k) + 1);
    const ControllerOutput a = task->Compute(state);
    const ControllerOutput b = comp->Compute(state);

    // Precondition (#469 S3): the only regime where the two must agree. If this
    // fires the fixture grew a wrench source — the program belongs in the
    // coupling suite, not in a looser tolerance.
    const auto probe = comp->GetComplianceProbeForTesting();
    ASSERT_FALSE(probe.status.valid)
        << what << ": tick " << k
        << " produced an external wrench — equivalence with demo_task is not claimed there";
    ASSERT_TRUE(probe.deviation.isZero(0.0))
        << what << ": tick " << k << " moved the compliant frame";

    EXPECT_TRUE(SameOutput(a, b)) << what << ": diverged at tick " << k;
    if (::testing::Test::HasFailure()) {
      return;  // one divergence is the finding; the rest is noise
    }

    // Close the loop so the arm actually travels.
    for (int i = 0; i < kArmDof && i < a.devices[0].num_channels; ++i) {
      arm_meas[static_cast<std::size_t>(i)] = a.devices[0].commands[static_cast<std::size_t>(i)];
    }
  }
}

std::vector<Tick> Repeat(Tick t, int n) {
  return std::vector<Tick>(static_cast<std::size_t>(n), t);
}

void Append(std::vector<Tick>& dst, const std::vector<Tick>& src) {
  dst.insert(dst.end(), src.begin(), src.end());
}

// ── 1. The shipped configs are one config ───────────────────────────────────
//
// Covers ur5e_p1a / ur5e_p1b too. Parsed nodes, not text: comments and the
// top-level key differ by design.
// Keys the compliance controller owns, excluded from the equality and each
// covered by the tests after it (an exclusion without one is a hole).
constexpr std::array<const char*, 3> kComplianceOwnedKeys = {
    "external_wrench",  // no sibling equivalent — the whole point of the controller
    "pull_estimator",   // per-profile override, see the D-A8 test below
    "stiffness",        // §7.2 K_p^a — D-A3, see the hand-guiding test below
};

// §7 keys deciding how the arm answers a pull, written out rather than inherited
// from core defaults. Also excluded; asserted by
// EveryProfileWritesTheAdmittanceResponse and its neighbours.
constexpr std::array<const char*, 8> kAdmittanceResponseKeys = {
    "damping",                         // K_d
    "desired_inertia",                 // Λ_d
    "min_desired_inertia",             // §7.4 floor under Λ_d
    "max_compliant_displacement",      // §7.4 box
    "max_compliant_linear_velocity",   // §7.5
    "max_compliant_angular_velocity",  // §7.5
    "activation_ramp_time",            // §10.7
    "degraded_recovery_time",          // read by LoadConfig, not the §7 parser
};

// ...and those inside the wholly-excluded `external_wrench`.
constexpr std::array<const char*, 4> kWrenchResponseKeys = {
    "deadband",
    "filter_enabled",
    "timeout",
    "fadeout_time",
};

// Gains the two files SPELL differently (#469 D-A13): the compliance controller
// uses the §7 names (ParseTaskAdmittanceParams reads its node). Excluded from
// the textual comparison, re-asserted pairwise below.
struct RenamedGain {
  const char* compliance;  ///< §7 spelling, what demo_compliance_controller.yaml says
  const char* task;        ///< CLIK spelling, what demo_task_controller.yaml says
};

constexpr std::array<RenamedGain, 3> kRenamedGains = {{
    {"ik_kp_pos", "kp_translation"},
    {"ik_kp_rot", "kp_rotation"},
    {"nullspace_kp", "null_kp"},
}};

// Only ONE ENTRY of `logs:` is compliance-owned (#469 S4): excluding the key
// would stop comparing the other channels.
YAML::Node WithoutComplianceDiagLogEntry(const YAML::Node& logs) {
  YAML::Node out(YAML::NodeType::Sequence);
  for (const auto& entry : logs) {
    if (entry["msg_type"] && entry["msg_type"].as<std::string>() ==
                                 std::string(integrated_bringup::kComplianceDiagLogMsgType)) {
      continue;
    }
    out.push_back(entry);
  }
  return out;
}

// Strips only the file's own spelling of each pair, so a compliance file still
// carrying the old one is not hidden.
YAML::Node WithoutComplianceOwnedKeys(const YAML::Node& node, bool is_compliance) {
  YAML::Node out = YAML::Clone(node);
  for (const char* key : kComplianceOwnedKeys) {
    out.remove(key);
  }
  for (const char* key : kAdmittanceResponseKeys) {
    out.remove(key);
  }
  for (const auto& g : kRenamedGains) {
    out.remove(is_compliance ? g.compliance : g.task);
  }
  if (is_compliance && out["logs"] && out["logs"].IsSequence()) {
    out["logs"] = WithoutComplianceDiagLogEntry(out["logs"]);
  }
  return out;
}

TEST(ComplianceTaskEquivalence, ShippedConfigsAreTheSameConfig) {
  for (const char* profile : kProfiles) {
    const YAML::Node task = ShippedControllerNode(profile, "demo_task_controller");
    const YAML::Node comp = ShippedControllerNode(profile, "demo_compliance_controller");
    EXPECT_EQ(YAML::Dump(WithoutComplianceOwnedKeys(comp, /*is_compliance=*/true)),
              YAML::Dump(WithoutComplianceOwnedKeys(task, /*is_compliance=*/false)))
        << profile
        << ": demo_compliance_controller.yaml has drifted from its sibling outside the blocks it "
           "owns. Everything else must stay identical — if this divergence is deliberate, move the "
           "newly-owned block into kComplianceOwnedKeys and give it its own assertion, rather "
           "than deleting this test.";
  }
}

// ── 1b. What the excluded keys must say ─────────────────────────────────────

// §7 name present on the compliance side (else the parser default, silently),
// CLIK name ABSENT there (parsed-but-unread trap, D-A13), values equal.
TEST(ComplianceTaskEquivalence, RenamedGainsCarryTheSiblingsValues) {
  for (const char* profile : kProfiles) {
    const YAML::Node task = ShippedControllerNode(profile, "demo_task_controller");
    const YAML::Node comp = ShippedControllerNode(profile, "demo_compliance_controller");
    for (const auto& g : kRenamedGains) {
      ASSERT_TRUE(comp[g.compliance])
          << profile << ": demo_compliance_controller.yaml is missing '" << g.compliance
          << "' — the §7 parser would fall back to its default and nothing else would say so";
      EXPECT_FALSE(comp[g.task]) << profile << ": demo_compliance_controller.yaml still carries '"
                                 << g.task << "', which this controller does not read (#469 D-A13)";
      ASSERT_TRUE(task[g.task]) << profile << ": demo_task_controller.yaml lost '" << g.task << "'";
      EXPECT_EQ(YAML::Dump(comp[g.compliance]), YAML::Dump(task[g.task]))
          << profile << ": '" << g.compliance << "' has drifted from the sibling's '" << g.task
          << "'";
    }
  }
}

// `logs:` half (#469 S4): the entry must be here (else no compliance_diag.csv,
// whose only symptom is an absent file) and NOT on the sibling, whose LoadConfig
// rejects the msg_type.
TEST(ComplianceTaskEquivalence, EveryProfileOwnsTheDiagLaneAndTheSiblingDoesNot) {
  for (const char* profile : kProfiles) {
    const YAML::Node comp = ShippedControllerNode(profile, "demo_compliance_controller");
    ASSERT_TRUE(comp["logs"] && comp["logs"].IsSequence()) << profile;
    int found = 0;
    for (const auto& entry : comp["logs"]) {
      if (entry["msg_type"] && entry["msg_type"].as<std::string>() ==
                                   std::string(integrated_bringup::kComplianceDiagLogMsgType)) {
        ++found;
        EXPECT_EQ(entry["instance"].as<std::string>(),
                  std::string(integrated_bringup::kComplianceDiagLogInstance))
            << profile << ": the registration branch gates on this exact instance string";
      }
    }
    EXPECT_EQ(found, 1) << profile
                        << ": demo_compliance_controller.yaml must carry exactly one "
                           "ComplianceDiagLog entry";

    const YAML::Node task = ShippedControllerNode(profile, "demo_task_controller");
    for (const auto& entry : task["logs"]) {
      EXPECT_NE(entry["msg_type"].as<std::string>(),
                std::string(integrated_bringup::kComplianceDiagLogMsgType))
          << profile << ": demo_task_controller has no §7 law to diagnose";
    }
  }
}

TEST(ComplianceTaskEquivalence, EveryProfileNamesTheOnlyImplementedWrenchSource) {
  for (const char* profile : kProfiles) {
    const YAML::Node comp = ShippedControllerNode(profile, "demo_compliance_controller");
    ASSERT_TRUE(comp["external_wrench"] && comp["external_wrench"]["source"])
        << profile << ": required 'external_wrench.source' is missing — LoadConfig throws on this";
    EXPECT_EQ(comp["external_wrench"]["source"].as<std::string>(),
              std::string(integrated_bringup::kPullEstimatorSourceName))
        << profile;
  }
  // No wrench source on a controller with no law: nobody would read it.
  for (const char* profile : kProfiles) {
    EXPECT_FALSE(ShippedControllerNode(profile, "demo_task_controller")["external_wrench"])
        << profile << ": demo_task_controller has no compliance law to feed";
  }
}

// #469 D-A8: the integrated pull estimate must be a DELTA on every profile.
// With K_p^a = 0 a constant offset integrates to constant velocity up to the
// displacement limit. p1b's shared block ships `use_baseline_subtraction: false`
// on purpose (#177), so the controller's own YAML overrides it. Asserted on the
// RESOLVED config so a new profile cannot silently inherit the wrong regime.
TEST(ComplianceTaskEquivalence, EveryProfileGivesTheComplianceLaneABaselinedEstimate) {
  for (const char* profile : kProfiles) {
    const DemoSharedConfig comp = ResolvedShared(profile, "demo_compliance_controller");
    EXPECT_TRUE(comp.pull_use_baseline_subtraction)
        << profile
        << ": the compliance controller resolves to an absolute-with-offset pull estimate. Add "
           "`pull_estimator: {use_baseline_subtraction: true}` to its YAML — do NOT flip the "
           "shared block, which the other three controllers read.";
    // With the baseline on, a gravity model would subtract the weight twice.
    EXPECT_TRUE(comp.pull_estimator_params.gravity_force.isZero(0.0))
        << profile << ": gravity_force is non-zero while the baseline snapshot is on";
  }
}

// #469 D-A3 / D-A5, on the RESOLVED §7 parse. Both decide WHICH LAW RUNS, so a
// profile that omits the key must fail rather than inherit the core default.
//
// K_p^a = 0 IS THE LAW: with a spring the steady state is a position, without it
// a velocity, and a lost grasp leaves the arm standing instead of snapping home.
//
// bias_calibration_samples = 0 IS AN INTERLOCK: the pull baseline already removes
// the bias, and `bias_calibrated` would wait on N samples a grasp-gated source
// need not deliver before going stale — the §10.7 ramp then stays at alpha 0.
TEST(ComplianceTaskEquivalence, EveryProfileShipsTheHandGuidingLawAndOneBiasRemoval) {
  for (const char* profile : kProfiles) {
    const YAML::Node node = ShippedControllerNode(profile, "demo_compliance_controller");

    // Presence on the text AND value on the parse: the §7 loaders return early on
    // an absent node, so a value assertion also passes on a default, and these
    // keys are excluded from ShippedConfigsAreTheSameConfig. `payload_mass`'s
    // default equals the shipped value, so only presence can see its absence.
    ASSERT_TRUE(node["stiffness"])
        << profile
        << ": no `stiffness` key — K_p^a is whatever the core default is, and D-A3 is "
           "a decision about which law runs, not a tuning to inherit";
    ASSERT_TRUE(node["external_wrench"])
        << profile << ": no `external_wrench` block — the source is required with no default";
    ASSERT_TRUE(node["external_wrench"]["bias_calibration_samples"])
        << profile << ": no `external_wrench.bias_calibration_samples` key (D-A5)";
    ASSERT_TRUE(node["external_wrench"]["payload_mass"])
        << profile << ": no `external_wrench.payload_mass` key (D-A5)";

    rtc::params::TaskAdmittanceParams params;
    rtc::params::TaskAdmittanceConfig config;
    rtc::params::ParseTaskAdmittanceParams(node, params, config);

    for (std::size_t i = 0; i < params.admittance.stiffness.size(); ++i) {
      EXPECT_EQ(params.admittance.stiffness[i], 0.0)
          << profile << ": K_p^a[" << i
          << "] is non-zero — D-A3 is hand-guiding, and the core default is a spring";
    }
    EXPECT_EQ(config.wrench.bias_samples, 0)
        << profile
        << ": external_wrench.bias_calibration_samples must be 0 (D-A5). The pull baseline "
           "already removes the bias, and a grasp-gated source cannot promise N samples before "
           "it goes stale — when it does not, the §10.7 ramp never leaves alpha = 0.";
    EXPECT_EQ(config.wrench.payload_mass, 0.0)
        << profile << ": this wrench measures a force on the grasped object, not a tool load";

    // The sibling has no admittance law to read a `stiffness` key.
    EXPECT_FALSE(ShippedControllerNode(profile, "demo_task_controller")["stiffness"])
        << profile << ": demo_task_controller has no §7.2 virtual dynamics to gain";
  }
}

// The rest of the pull response, written out so a default moving in
// rtc_controllers cannot quietly retune a shipped arm. PRESENCE is the
// load-bearing half: every key ships AT its core default, so no value assertion
// could notice a deleted line. Values assert only what keeps the law the law.
TEST(ComplianceTaskEquivalence, EveryProfileWritesTheAdmittanceResponse) {
  for (const char* profile : kProfiles) {
    const YAML::Node node = ShippedControllerNode(profile, "demo_compliance_controller");
    for (const char* key : kAdmittanceResponseKeys) {
      EXPECT_TRUE(node[key]) << profile << ": no `" << key
                             << "` — the arm would run on whatever rtc_controllers defaults to";
    }
    ASSERT_TRUE(node["external_wrench"]) << profile;
    for (const char* key : kWrenchResponseKeys) {
      EXPECT_TRUE(node["external_wrench"][key])
          << profile << ": no `external_wrench." << key
          << "` — the arm would run on whatever rtc_controllers defaults to";
    }

    rtc::params::TaskAdmittanceParams params;
    rtc::params::TaskAdmittanceConfig config;
    rtc::params::ParseTaskAdmittanceParams(node, params, config);
    const auto& law = params.admittance;

    // K_d = 0 is legal beside a spring; with K_p = 0 a zero-damped axis
    // accelerates until the velocity guard.
    for (std::size_t i = 0; i < law.damping.size(); ++i) {
      EXPECT_GT(law.damping[i], 0.0) << profile << ": K_d[" << i << "] is not positive";
    }
    // `<= 0` switches these guards OFF (§7.5 idiom).
    EXPECT_GT(law.max_displacement_lin, 0.0) << profile << ": §7.4 linear box disabled";
    EXPECT_GT(law.max_displacement_ang, 0.0) << profile << ": §7.4 angular box disabled";
    EXPECT_GT(law.max_velocity_lin, 0.0) << profile << ": §7.5 linear ceiling disabled";
    EXPECT_GT(law.max_velocity_ang, 0.0) << profile << ": §7.5 angular ceiling disabled";
    // No ramp steps the arm (§10.7); zero fade drops a held force at once (§10.6).
    EXPECT_GT(params.activation_ramp_time, 0.0) << profile << ": §10.7 ramp disabled";
    EXPECT_GT(params.wrench.timeout, 0.0) << profile;
    EXPECT_GT(params.wrench.fadeout_time, 0.0) << profile << ": §10.6 fade is a step";

    // One low-pass, the pull estimator's (see ur5e_p1b's YAML). With the filter
    // off the core ignores the cutoffs, so none may be written.
    EXPECT_FALSE(config.wrench.filter_enabled)
        << profile << ": the pull wrench is low-passed a second time on top of the estimator";
    if (!config.wrench.filter_enabled) {
      EXPECT_FALSE(node["external_wrench"]["filter_cutoff_force"])
          << profile << ": `filter_cutoff_force` is written but the filter it tunes is off";
      EXPECT_FALSE(node["external_wrench"]["filter_cutoff_torque"])
          << profile << ": `filter_cutoff_torque` is written but the filter it tunes is off";
    }

    // The sibling has no §7 law, so any of these there would be read by nobody.
    const YAML::Node task = ShippedControllerNode(profile, "demo_task_controller");
    for (const char* key : kAdmittanceResponseKeys) {
      EXPECT_FALSE(task[key]) << profile << ": demo_task_controller has no §7 law to feed `" << key
                              << "`";
    }
  }
}

// ONE response across the profiles: the behavioural suite
// (test_compliance_admittance_coupling) drives iiwa7_leap only, so ur5e values
// are covered only by being equal. Tuning one profile should be a decision.
TEST(ComplianceTaskEquivalence, TheThreeProfilesShipOneAdmittanceResponse) {
  const char* reference = kProfiles[0];
  const YAML::Node ref = ShippedControllerNode(reference, "demo_compliance_controller");
  for (const char* profile : kProfiles) {
    const YAML::Node node = ShippedControllerNode(profile, "demo_compliance_controller");
    for (const char* key : kAdmittanceResponseKeys) {
      EXPECT_EQ(YAML::Dump(node[key]), YAML::Dump(ref[key]))
          << profile << ": `" << key << "` differs from " << reference;
    }
    for (const char* key : kWrenchResponseKeys) {
      EXPECT_EQ(YAML::Dump(node["external_wrench"][key]), YAML::Dump(ref["external_wrench"][key]))
          << profile << ": `external_wrench." << key << "` differs from " << reference;
    }
  }
}

// Keys the §7 parser reads and this binding never uses — configuration that
// changes nothing:
//   * `integrate_from_measured` — the tick integrates the COMMAND and re-seeds
//     from measurement only on hold, so even the `true` default is not what runs;
//   * `command_divergence_limit` — joint-axis guard; here it is
//     `pose_error_limit` (#478);
//   * `saturation_persist_time` — torque-lane fault on a position lane;
//   * `external_wrench.enabled` — must be true, the default (§7.1);
//   * `external_wrench.sensor_frame` / `payload_com` — the source hands over a
//     base-frame force and there is no payload.
constexpr std::array<const char*, 3> kUnreadAdmittanceKeys = {
    "integrate_from_measured",
    "command_divergence_limit",
    "saturation_persist_time",
};
constexpr std::array<const char*, 3> kUnreadWrenchKeys = {
    "enabled",
    "sensor_frame",
    "payload_com",
};

TEST(ComplianceTaskEquivalence, NoProfileWritesAnAdmittanceKeyThisBindingDoesNotRead) {
  for (const char* profile : kProfiles) {
    const YAML::Node node = ShippedControllerNode(profile, "demo_compliance_controller");
    for (const char* key : kUnreadAdmittanceKeys) {
      EXPECT_FALSE(node[key]) << profile << ": `" << key
                              << "` is parsed but this binding never reads it";
    }
    ASSERT_TRUE(node["external_wrench"]) << profile;
    for (const char* key : kUnreadWrenchKeys) {
      EXPECT_FALSE(node["external_wrench"][key]) << profile << ": `external_wrench." << key
                                                 << "` is parsed but this binding never reads it";
    }
  }
}

// ── 2. The comparator sees the whole struct ─────────────────────────────────
//
// SameOutput names fields by hand; the size is the proxy for "a field was added".
// When this fails, add the field to SameOutput, then update the constant.
TEST(ComplianceTaskEquivalence, OutputStructHasNotGrownPastTheComparator) {
  EXPECT_EQ(sizeof(ControllerOutput), kExpectedControllerOutputSize)
      << "rtc::ControllerOutput changed size — SameOutput() in this file compares members by "
         "hand and may now be missing one.";
}

// ── 3. Behavioural equivalence, scenario by scenario ────────────────────────

TEST(ComplianceTaskEquivalence, NominalTrackingIsIdentical) {
  std::vector<Tick> program = Repeat(Tick{}, 20);
  // A task-space goal mid-flight, or CLIK / trajectory / virtual-TCP never run.
  program[2].arm_target = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};
  program[2].hand_target = std::vector<double>(kHandDof, 0.3);
  Append(program, Repeat(Tick{}, 80));
  RunAndCompare(program, "nominal tracking");
}

TEST(ComplianceTaskEquivalence, NarrowArmDeviceIsRefusedIdentically) {
  std::vector<Tick> program = Repeat(Tick{}, 10);  // seed from a readable device first
  Tick narrow;
  narrow.arm_channels = kArmDof - 1;
  Append(program, Repeat(narrow, 10));
  Append(program, Repeat(Tick{}, 10));  // and the recovery is identical too
  RunAndCompare(program, "narrow arm device");
}

TEST(ComplianceTaskEquivalence, InvalidDevicesAreRefusedIdentically) {
  std::vector<Tick> program = Repeat(Tick{}, 10);
  Tick arm_out;
  arm_out.arm_valid = false;
  Append(program, Repeat(arm_out, 5));
  Tick hand_out;
  hand_out.hand_valid = false;
  Append(program, Repeat(hand_out, 5));
  Append(program, Repeat(Tick{}, 10));
  RunAndCompare(program, "invalid devices");
}

TEST(ComplianceTaskEquivalence, EstopRampAndReleaseAreIdentical) {
  std::vector<Tick> program = Repeat(Tick{}, 10);
  program[2].arm_target = {0.45, 0.10, 0.55, 0.0, 0.0, 0.0};
  Tick stopped;
  stopped.estop = true;
  Append(program, Repeat(stopped, 40));  // long enough for the safe-position ramp to move
  Append(program, Repeat(Tick{}, 20));   // and for the release to be identical
  RunAndCompare(program, "estop ramp");
}

TEST(ComplianceTaskEquivalence, FingertipContactIsSeenIdentically) {
  std::vector<Tick> program = Repeat(Tick{}, 10);
  program[2].hand_target = std::vector<double>(kHandDof, 0.6);
  Tick touching;
  touching.fingertip_fz = 4.0;  // past the profile's contact and force thresholds
  touching.hand_target = {};
  Append(program, Repeat(touching, 40));
  RunAndCompare(program, "fingertip contact");
}

// ── 4. external_wrench.source, through the real configure path ──────────────
//
// A file that parses as text can still throw at configure.

// iiwa7_leap only (the fixture builds one robot); the ur5e profiles are never run
// through LoadConfig.
TEST(ComplianceWrenchSourceConfig, TheShippedProfileConfiguresToThePullEstimator) {
  const YAML::Node cfg = MergedShipped("iiwa7_leap", "demo_compliance_controller");
  std::unique_ptr<DemoComplianceController> ctrl;
  ASSERT_NO_THROW(ctrl = BringUp<DemoComplianceController>(cfg));
  EXPECT_EQ(ctrl->GetWrenchSourceForTesting(), ComplianceWrenchSource::kPullEstimator);
}

TEST(ComplianceWrenchSourceConfig, AMissingSourceRefusesToConfigure) {
  YAML::Node cfg = MergedShipped("iiwa7_leap", "demo_compliance_controller");
  cfg.remove("external_wrench");
  // No default: a silent one would look like a config that named the source.
  EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);
}

TEST(ComplianceWrenchSourceConfig, AnUnimplementedSourceRefusesToConfigure) {
  YAML::Node cfg = MergedShipped("iiwa7_leap", "demo_compliance_controller");
  // momentum_observer was named by the design (#469 S6) and never built (#502):
  // refuse it like a typo.
  cfg["external_wrench"]["source"] = "momentum_observer";
  EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);

  cfg["external_wrench"]["source"] = "pull_estimatorr";
  EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);
}

// The §7 schema is parsed off this SAME node; without this, deleting the
// ParseTaskAdmittanceParams call leaves every other test green. The positive
// control runs FIRST and is an ASSERT, else the rejections prove nothing.
TEST(ComplianceWrenchSourceConfig, AMalformedAdmittanceSchemaRefusesToConfigure) {
  const YAML::Node base = MergedShipped("iiwa7_leap", "demo_compliance_controller");
  ASSERT_NO_THROW(BringUp<DemoComplianceController>(base))
      << "the shipped profile must configure — every rejection below is measured against it";

  {
    // §7.2: the law divides by the virtual inertia. A value error rather than a
    // length error, which yaml-cpp's conversion would also catch.
    YAML::Node cfg = YAML::Clone(base);
    cfg["desired_inertia"] = std::vector<double>{1.0, 1.0, 0.0, 1.0, 1.0, 1.0};
    EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);
  }
  {
    // §7.1: force is admittance's INPUT, so `enabled: false` is rejected. The
    // `external_wrench` map is SHARED with the core, `source` included.
    YAML::Node cfg = YAML::Clone(base);
    cfg["external_wrench"]["enabled"] = false;
    EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);
  }
  {
    // The parser forces a position command lane (there is no torque lane); the
    // binding's own reader would map any non-"torque" string and never throw.
    YAML::Node cfg = YAML::Clone(base);
    cfg["command_type"] = "torque";
    EXPECT_THROW(BringUp<DemoComplianceController>(cfg), std::runtime_error);
  }
  {
    // A scalar `damping` is the λ retired in #282. The parser refuses it too (as a
    // mis-shaped K_d), so only the message shows the binding's own check.
    YAML::Node cfg = YAML::Clone(base);
    cfg["damping"] = 0.01;
    try {
      BringUp<DemoComplianceController>(cfg);
      ADD_FAILURE() << "a scalar `damping` configured";
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find("max_damping"), std::string::npos)
          << "refused, but not as the retired λ: " << e.what();
    }
  }
}

// Response keys through the REAL configure path: `degraded_recovery_time` is read
// by LoadConfig itself, and `damping` has a second reader there (retired-λ check)
// that must leave a K_d sequence to the §7 parser. Distinct values: the shipped
// ones equal the core defaults and would read back even if never read.
TEST(ComplianceWrenchSourceConfig, TheResponseKeysReachTheControllerThroughConfigure) {
  YAML::Node cfg = MergedShipped("iiwa7_leap", "demo_compliance_controller");
  const std::vector<double> k_d = {41.0, 42.0, 43.0, 1.1, 1.2, 1.3};
  const double recovery = 0.7;
  cfg["damping"] = k_d;
  cfg["degraded_recovery_time"] = recovery;

  std::unique_ptr<DemoComplianceController> ctrl;
  ASSERT_NO_THROW(ctrl = BringUp<DemoComplianceController>(cfg))
      << "a K_d sequence was refused at configure";
  const auto& law = ctrl->GetAdmittanceParamsForTesting().admittance;
  for (std::size_t i = 0; i < k_d.size(); ++i) {
    EXPECT_EQ(law.damping[i], k_d[i]) << "K_d[" << i << "] did not reach the law";
  }
  EXPECT_EQ(ctrl->GetDegradedRecoveryTimeForTesting(), recovery);
}

}  // namespace
