// ── F5 gate closure diagnostic, at the binding (issues #307, #284) ───────────
//
// A gate closed by WIDTH, or by a HOLE (#284: a slot the model reads was not written), stays
// closed and its only other trace is an absence: the arm-tip frame stops appearing in
// /<key>/transforms. §3.7 of rtc_controllers/docs/compliance-conventions.md owns the contract.
// The base package tests the predicates; this file pins that all four shipped bindings emit the
// diagnostic, agree on WHEN, and hand the predicate the right device and width (the half a
// copy-paste between near-identical blocks gets wrong).
//
// OWN TEST BINARY: RCLCPP_*_THROTTLE state is static per call site, so per process.
// test_device_readability_gate.cpp would consume the windows, and a suppressed line looks like
// a line never written.
//
// TWO ctest REGISTRATIONS: hand_dof_ has two sources with different prescriptions at the same
// call sites, so pinning both needs two processes. CMakeLists.txt filters on `*DeclaredWidth*`
// and its COMPLEMENT, so no test silently never runs.
//
// ONE TEST PER BINDING: each silence assertion is honest only if no earlier case fired that call
// site, and gtest may reorder cases (--gtest_shuffle). --gtest_repeat cannot work: log_clock_
// is RCL_STEADY_TIME, so the windows stay consumed.

#include "integrated_bringup/controllers/demo_compliance_controller.hpp"
#include "integrated_bringup/controllers/demo_joint_controller.hpp"
#include "integrated_bringup/controllers/demo_task_controller.hpp"
#include "integrated_bringup/controllers/demo_wbc_controller.hpp"

#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <yaml-cpp/yaml.h>

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace {

using integrated_bringup::DemoComplianceController;
using integrated_bringup::DemoJointController;
using integrated_bringup::DemoTaskController;
using integrated_bringup::DemoWbcController;
using rtc::ControllerState;

constexpr int kArmDof = 6;
constexpr int kHandChannels = 10;
constexpr int kNarrowArm = 4;
constexpr int kNarrowHand = 8;
constexpr double kDt = 0.002;

// The holed slots (#284), DIFFERENT per axis: the slot number is all that distinguishes the
// hand branch from a copy-paste reaching for the arm's device or width. Both sit inside their
// axis' model width, so only the hole term fires.
constexpr int kArmHoleSlot = 2;
constexpr int kHandHoleSlot = 7;

double MeasuredArm(std::size_t i) {
  return 0.11 + 0.07 * static_cast<double>(i);
}

double MeasuredHand(std::size_t i) {
  return -0.23 - 0.05 * static_cast<double>(i);
}

double SafeArm(std::size_t i) {
  return 1.30 - 0.09 * static_cast<double>(i);
}

// Only the reported channels carry a measurement (an unreported joint reads back as 0.0).
// `valid` is a separate axis: the two gate terms are diagnosed differently.
ControllerState MakeState(int arm_channels, int hand_channels = kHandChannels,
                          bool arm_valid = true) {
  ControllerState state{};
  state.num_devices = 2;
  state.dt = kDt;
  state.iteration = 1;

  auto& dev0 = state.devices[0];
  dev0.num_channels = arm_channels;
  dev0.valid = arm_valid;
  for (std::size_t i = 0; i < static_cast<std::size_t>(arm_channels); ++i) {
    dev0.positions[i] = MeasuredArm(i);
  }

  auto& dev1 = state.devices[1];
  dev1.num_channels = hand_channels;
  dev1.valid = true;
  for (std::size_t i = 0; i < static_cast<std::size_t>(hand_channels); ++i) {
    dev1.positions[i] = MeasuredHand(i);
  }
  return state;
}

// A slot the model reads was not written (#284). Width stays untouched
// (`num_channels >= model_dim`), so the two causes' call sites stay independently observable.
ControllerState WithHole(ControllerState state, std::size_t dev_idx, int slot) {
  state.devices[dev_idx].hole_mask = uint64_t{1} << slot;
  return state;
}

// arm_dof and estop.arm_safe_position, common to every binding's config.
std::string ArmYamlHead() {
  std::string yaml = "arm_dof: " + std::to_string(kArmDof) + "\nestop:\n  arm_safe_position: [";
  for (int i = 0; i < kArmDof; ++i) {
    yaml += (i ? ", " : "") + std::to_string(SafeArm(static_cast<std::size_t>(i)));
  }
  return yaml + "]\n";
}

std::string MinimalJointYaml() {
  std::string yaml =
      ArmYamlHead() +
      "fsm:\n  contact_stop_release_eps: 0.005\n  contact_stop_lpf_cutoff_hz: 20.0\n";
  return yaml + "command_type: \"position\"\n";
}

std::string MinimalTaskYaml() {
  return ArmYamlHead() + "fsm:\n  pi_rotation_margin: 0.15\n  contact_stop_release_eps: 0.005\n";
}

// demo_task's config plus the one block compliance owns, derived so that the two bindings
// cannot disagree on the INPUT. Also a second sensor for the required-source rule (#469 S2).
std::string MinimalComplianceYaml() {
  return MinimalTaskYaml() + "external_wrench:\n  source: \"pull_estimator\"\n";
}

// Two topic groups so the bindings resolve a SECONDARY device name; without one hand_dof_
// falls back to the device's first report.
std::string TopicsTwoGroups() {
  return "topics:\n"
         "  arm:\n    subscribe:\n      - {topic: \"target\", role: \"target\"}\n"
         "  hand:\n    subscribe:\n      - {topic: \"hand_target\", role: \"target\"}\n";
}

// The production shape: the hand group names its joints, so hand_dof_ comes from config and a
// shortfall is a mismatch the operator can edit.
std::map<std::string, rtc::DeviceNameConfig> MakeHandDeclaringConfigs() {
  std::map<std::string, rtc::DeviceNameConfig> configs;

  const auto add = [&configs](const std::string& name, const std::string& stem, int n) {
    rtc::DeviceNameConfig cfg;
    cfg.device_name = name;
    for (int i = 0; i < n; ++i) {
      cfg.joint_state_names.push_back(stem + std::to_string(i));
    }
    configs[name] = std::move(cfg);
  };
  add("arm", "a", kArmDof);
  add("hand", "h", kHandChannels);
  return configs;
}

// ── Log capture ─────────────────────────────────────────────────────────────
//
// The log line is the only observable (a counter would put test-only state on the RT path).
// The handler is process-global, which this single-TU binary can afford.
class LogSink {
 public:
  static void Install() {
    Clear();
    Previous() = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(&LogSink::Handler);
  }

  static void Restore() {
    if (Previous() != nullptr) {
      rcutils_logging_set_output_handler(Previous());
      Previous() = nullptr;
    }
  }

  static void Clear() {
    const std::lock_guard<std::mutex> lock(Mutex());
    Lines().clear();
  }

  // Captured WARN lines containing every needle.
  static std::vector<std::string> WarningsMatching(const std::vector<std::string>& needles) {
    const std::lock_guard<std::mutex> lock(Mutex());
    std::vector<std::string> hits;
    for (const auto& [sev, text] : Lines()) {
      if (sev != RCUTILS_LOG_SEVERITY_WARN) {
        continue;
      }
      bool all = true;
      for (const auto& needle : needles) {
        if (text.find(needle) == std::string::npos) {
          all = false;
          break;
        }
      }
      if (all) {
        hits.push_back(text);
      }
    }
    return hits;
  }

 private:
  static constexpr std::size_t kBufferSize = 2048;

  static void Handler(const rcutils_log_location_t* /*location*/, int severity,
                      const char* /*name*/, rcutils_time_point_value_t /*timestamp*/,
                      const char* format, va_list* args) {
    // Value-initialised: on an encoding failure vsnprintf need not NUL-terminate.
    char buffer[kBufferSize]{};
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    const std::lock_guard<std::mutex> lock(Mutex());
    Lines().emplace_back(severity, std::string(buffer));
  }

  static std::vector<std::pair<int, std::string>>& Lines() {
    static std::vector<std::pair<int, std::string>> lines;
    return lines;
  }

  static std::mutex& Mutex() {
    static std::mutex m;
    return m;
  }

  static rcutils_logging_output_handler_t& Previous() {
    static rcutils_logging_output_handler_t previous = nullptr;
    return previous;
  }
};

// Every arm message carries both widths and the KEY to edit (#340). The key needle is QUOTED:
// bare "arm_dof" would be satisfied by the "arm_dof=6" needle.
std::vector<std::string> ArmNeedles() {
  return {"num_channels=" + std::to_string(kNarrowArm), "arm_dof=" + std::to_string(kArmDof),
          "'arm_dof'"};
}

// The hand's prescription depends on the source of hand_dof_, so each variant is pinned by a
// phrase the other does not contain.
std::vector<std::string> HandNeedlesFromDeclaredWidth() {
  return {"num_channels=" + std::to_string(kNarrowHand),
          "hand_dof=" + std::to_string(kHandChannels), "fix the hand group's 'joint_state_names'"};
}

std::vector<std::string> HandNeedlesFromDeviceReport() {
  return {"num_channels=" + std::to_string(kNarrowHand),
          "hand_dof=" + std::to_string(kHandChannels), "narrowed mid-session"};
}

// The hole axis (#284): WHICH slot (catches a wrong device or width), the width pair (tells it
// apart from the width message) and the KEY `joint_command_names`, the reference list that
// defines the slot index. It does not vary with the source of hand_dof_.
std::vector<std::string> ArmHoleNeedles() {
  return {"arm device slot " + std::to_string(kArmHoleSlot),
          "num_channels=" + std::to_string(kArmDof), "arm_dof=" + std::to_string(kArmDof),
          "'joint_command_names'"};
}

std::vector<std::string> HandHoleNeedles() {
  return {"hand device slot " + std::to_string(kHandHoleSlot),
          "num_channels=" + std::to_string(kHandChannels),
          "hand_dof=" + std::to_string(kHandChannels), "'joint_command_names'"};
}

// Any hole diagnostic on either axis, without the axis word.
std::vector<std::string> AnyHoleDiagnostic() {
  return {"was never written although"};
}

// Any F5 diagnostic at all, regardless of axis or values. Used for the silent
// cases, where the claim is that NOTHING was said.
std::vector<std::string> AnyDiagnostic() {
  return {"F5 gate closed"};
}

// The per-binding sequence, in the one order that keeps every assertion honest; identical for
// each binding (#307 acceptance criterion 4).
template <typename Controller>
void ExerciseBothAxes(Controller& ctrl) {
  {
    // Resolves hand_dof_ (and arm_dof_ when YAML is bypassed) from the first readable tick.
    SCOPED_TRACE("step 1 — a fully readable tick says nothing");
    static_cast<void>(ctrl.Compute(MakeState(kArmDof)));
    ASSERT_TRUE(LogSink::WarningsMatching(AnyDiagnostic()).empty());
  }
  {
    // Narrow AND unreported: the width term is true, so only the `dev.valid` term can refuse
    // this tick. CM's startup gate hides unreported devices in production (§3.7), and
    // diagnosing them would duplicate its init timeout.
    SCOPED_TRACE("step 2 — an unreported device is the startup shape, not a misconfiguration");
    static_cast<void>(ctrl.Compute(MakeState(kNarrowArm, kHandChannels, /*arm_valid=*/false)));
    ASSERT_TRUE(LogSink::WarningsMatching(AnyDiagnostic()).empty());
  }
  {
    // First and only fire of this binding's arm site.
    SCOPED_TRACE("step 3 — the arm width shortfall names both widths and the key to fix");
    static_cast<void>(ctrl.Compute(MakeState(kNarrowArm)));
    EXPECT_EQ(LogSink::WarningsMatching(ArmNeedles()).size(), 1u);
  }
  {
    // Fires the hand site only. No device config, so hand_dof_ came from the device's first
    // report: the source with no key to edit.
    SCOPED_TRACE("step 4 — the secondary axis is diagnosed like the arm, with its own key (#291)");
    static_cast<void>(ctrl.Compute(MakeState(kArmDof, kNarrowHand)));
    EXPECT_EQ(LogSink::WarningsMatching(HandNeedlesFromDeviceReport()).size(), 1u);
    EXPECT_TRUE(LogSink::WarningsMatching(HandNeedlesFromDeclaredWidth()).empty())
        << "sent the operator to a key this configuration never declared";
  }
  {
    // The third closure cause (#284): proves the binding calls the predicate with the right
    // device and width. Both hole sites are still untouched.
    SCOPED_TRACE("step 5 — a hole inside a wide-enough arm names the slot, not the width");
    static_cast<void>(ctrl.Compute(WithHole(MakeState(kArmDof), 0, kArmHoleSlot)));
    EXPECT_EQ(LogSink::WarningsMatching(ArmHoleNeedles()).size(), 1u);
    EXPECT_EQ(LogSink::WarningsMatching(AnyHoleDiagnostic()).size(), 1u)
        << "the arm's hole was also reported on another axis";
  }
  {
    // A DIFFERENT slot from the arm's: devices[0] or arm_dof_ on this axis fails the needle.
    SCOPED_TRACE("step 6 — the secondary axis reports its own slot (#291 + #284)");
    static_cast<void>(ctrl.Compute(WithHole(MakeState(kArmDof), 1, kHandHoleSlot)));
    EXPECT_EQ(LogSink::WarningsMatching(HandHoleNeedles()).size(), 1u);
    EXPECT_EQ(LogSink::WarningsMatching(AnyHoleDiagnostic()).size(), 2u)
        << "one hole per axis, each from its own call site";
  }
}

// The declared-width source (#307), hand axis only: the arm's prescription is unconditional.
template <typename Controller>
void ExerciseDeclaredHandWidth(Controller& ctrl) {
  {
    SCOPED_TRACE("step 1 — a fully readable tick says nothing");
    static_cast<void>(ctrl.Compute(MakeState(kArmDof)));
    ASSERT_TRUE(LogSink::WarningsMatching(AnyDiagnostic()).empty());
  }
  {
    SCOPED_TRACE("step 2 — a declared width names the key that declares it");
    static_cast<void>(ctrl.Compute(MakeState(kArmDof, kNarrowHand)));
    EXPECT_EQ(LogSink::WarningsMatching(HandNeedlesFromDeclaredWidth()).size(), 1u);
    EXPECT_TRUE(LogSink::WarningsMatching(HandNeedlesFromDeviceReport()).empty())
        << "blamed the backend for a width this configuration declared itself";
  }
  {
    // The hole prescription does NOT branch on the source of hand_dof_ (the width one does):
    // the slot index is always into the declared reference list.
    SCOPED_TRACE("step 3 — the hole prescription is the same whichever key declared the width");
    static_cast<void>(ctrl.Compute(WithHole(MakeState(kArmDof), 1, kHandHoleSlot)));
    EXPECT_EQ(LogSink::WarningsMatching(HandHoleNeedles()).size(), 1u);
  }
}

class GateDiagnosticTest : public ::testing::Test {
 protected:
  void SetUp() override { LogSink::Install(); }

  void TearDown() override { LogSink::Restore(); }
};

TEST_F(GateDiagnosticTest, DemoJointReportsEveryClosureCauseOnBothAxes) {
  DemoJointController ctrl{""};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalJointYaml())));
  ExerciseBothAxes(ctrl);
}

TEST_F(GateDiagnosticTest, DemoTaskReportsEveryClosureCauseOnBothAxes) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalTaskYaml())));
  ExerciseBothAxes(ctrl);
}

TEST_F(GateDiagnosticTest, DemoComplianceReportsEveryClosureCauseOnBothAxes) {
  DemoComplianceController ctrl{"", DemoComplianceController::Gains{}};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalComplianceYaml())));
  ExerciseBothAxes(ctrl);
}

// No LoadConfig: this binding resolves arm_dof_ from the first readable tick, so step 1 also
// catches a helper that reports on `num_channels < 0`.
TEST_F(GateDiagnosticTest, DemoWbcReportsEveryClosureCauseOnBothAxes) {
  DemoWbcController ctrl{""};
  ExerciseBothAxes(ctrl);
}

// ── The declared-width source, in its own process ────────────────────────────
// Runs under the `*DeclaredWidth*` ctest registration (CMakeLists.txt): these fire the same
// hand call sites as above. (Per binding: each has its own statics.)

class GateDiagnosticDeclaredWidthTest : public GateDiagnosticTest {};

TEST_F(GateDiagnosticDeclaredWidthTest, DemoJointNamesTheKeyThatDeclaredTheWidth) {
  DemoJointController ctrl{""};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalJointYaml() + TopicsTwoGroups())));
  ctrl.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  ExerciseDeclaredHandWidth(ctrl);
}

TEST_F(GateDiagnosticDeclaredWidthTest, DemoTaskNamesTheKeyThatDeclaredTheWidth) {
  DemoTaskController ctrl{"", DemoTaskController::Gains{}};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalTaskYaml() + TopicsTwoGroups())));
  ctrl.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  ExerciseDeclaredHandWidth(ctrl);
}

TEST_F(GateDiagnosticDeclaredWidthTest, DemoComplianceNamesTheKeyThatDeclaredTheWidth) {
  DemoComplianceController ctrl{"", DemoComplianceController::Gains{}};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(MinimalComplianceYaml() + TopicsTwoGroups())));
  ctrl.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  ExerciseDeclaredHandWidth(ctrl);
}

// Topics only: this binding needs the secondary group name, not the arm_dof key.
TEST_F(GateDiagnosticDeclaredWidthTest, DemoWbcNamesTheKeyThatDeclaredTheWidth) {
  DemoWbcController ctrl{""};
  ASSERT_NO_THROW(ctrl.LoadConfig(YAML::Load(TopicsTwoGroups())));
  ctrl.SetDeviceNameConfigs(MakeHandDeclaringConfigs());
  ExerciseDeclaredHandWidth(ctrl);
}

}  // namespace
