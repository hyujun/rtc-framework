// Shipped demo_wbc_controller.yaml lint (C-0.2).
//
// SE3Task's runtime identity is its inner `name:` (default "se3"), NOT the YAML
// map key, while phase_presets, GetTask("se3_tcp") and se3_task_active_in_phase
// use the map key. A mismatch leaves the task never deactivated and never given
// a reference: it tracks identity and fights every phase. A config invariant, so
// the shipped YAML is parsed directly (RTC_WBC_CONFIG_DIR from CMake).
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

namespace {

#ifndef RTC_WBC_CONFIG_DIR
#error "RTC_WBC_CONFIG_DIR must be defined by CMake"
#endif

struct ConfigCase {
  std::string robot;
  std::string path;
};

std::vector<ConfigCase> ShippedConfigs() {
  const std::string dir = RTC_WBC_CONFIG_DIR;
  return {
      {"ur5e_p1a", dir + "/ur5e_p1a/controllers/demo_wbc_controller.yaml"},
      {"ur5e_p1b", dir + "/ur5e_p1b/controllers/demo_wbc_controller.yaml"},
      {"iiwa7_leap", dir + "/iiwa7_leap/controllers/demo_wbc_controller.yaml"},
  };
}

// The arm's root_link / tip_link: the first urdf.sub_models entry (the one the
// controllers take as the arm) of _base.yaml, else sim.yaml.
struct ArmLinks {
  std::string root;
  std::string tip;
};

ArmLinks ShippedArmLinks(const std::string& robot) {
  const std::string dir = std::string(RTC_WBC_CONFIG_DIR) + "/" + robot + "/";
  for (const char* name : {"_base.yaml", "sim.yaml"}) {
    YAML::Node root;
    try {
      root = YAML::LoadFile(dir + name);
    } catch (const YAML::BadFile&) {
      continue;
    }
    const YAML::Node sub_models = root["/**"]["ros__parameters"]["urdf"]["sub_models"];
    if (sub_models && sub_models.IsMap() && sub_models.size() > 0) {
      const YAML::Node arm = sub_models.begin()->second;
      return {arm["root_link"].as<std::string>(), arm["tip_link"].as<std::string>()};
    }
  }
  return {};
}

// A task block's effective SE3Task name, as SE3Task::Init resolves it.
std::string ResolvedName(const YAML::Node& task_cfg) {
  if (task_cfg["name"]) {
    return task_cfg["name"].as<std::string>();
  }
  return "se3";
}

// Every `type: se3` task must resolve to its map key.
TEST(DemoWbcConfigLint, Se3TaskNameMatchesMapKey) {
  for (const auto& cfg : ShippedConfigs()) {
    YAML::Node root = YAML::LoadFile(cfg.path);
    ASSERT_TRUE(root["demo_wbc_controller"]) << cfg.robot << ": missing top-level key";
    const YAML::Node tasks = root["demo_wbc_controller"]["tsid"]["tasks"];
    ASSERT_TRUE(tasks && tasks.IsMap()) << cfg.robot << ": tsid.tasks missing or not a map";

    bool saw_se3 = false;
    for (auto it = tasks.begin(); it != tasks.end(); ++it) {
      const auto key = it->first.as<std::string>();
      const YAML::Node task_cfg = it->second;
      if (task_cfg["type"] && task_cfg["type"].as<std::string>() == "se3") {
        saw_se3 = true;
        EXPECT_EQ(ResolvedName(task_cfg), key)
            << cfg.robot << ": se3 task '" << key << "' resolves to name '"
            << ResolvedName(task_cfg) << "'. Add `name: \"" << key << "\"` to the block.";
      }
    }
    EXPECT_TRUE(saw_se3) << cfg.robot << ": expected at least one se3 task in tsid.tasks";
  }
}

// #551: the CLIK backbone parks a joint at integration.position_margin; the TSID
// joint_limit box collapses to full braking inside its own position_margin. If
// that band is not strictly narrower, a joint resting on a limit is inside it on
// every tick (p1b idle was primal-infeasible). The runtime only WARNs.
TEST(DemoWbcConfigLint, TsidJointLimitMarginIsBelowIntegrationMargin) {
  for (const auto& cfg : ShippedConfigs()) {
    YAML::Node root = YAML::LoadFile(cfg.path);
    const YAML::Node ctrl = root["demo_wbc_controller"];
    ASSERT_TRUE(ctrl) << cfg.robot << ": missing top-level key";
    ASSERT_TRUE(ctrl["integration"] && ctrl["integration"]["position_margin"])
        << cfg.robot << ": integration.position_margin missing";
    const double clik_margin = ctrl["integration"]["position_margin"].as<double>();

    const YAML::Node constraints = ctrl["tsid"]["constraints"];
    ASSERT_TRUE(constraints && constraints.IsMap()) << cfg.robot << ": tsid.constraints missing";
    bool saw_joint_limit = false;
    for (auto it = constraints.begin(); it != constraints.end(); ++it) {
      const auto key = it->first.as<std::string>();
      const YAML::Node c_cfg = it->second;
      if (!c_cfg["type"] || c_cfg["type"].as<std::string>() != "joint_limit")
        continue;
      saw_joint_limit = true;
      // Same default JointLimitConstraint::Init applies when the key is absent.
      const double tsid_margin = c_cfg["position_margin"].as<double>(0.05);
      EXPECT_LT(tsid_margin, clik_margin)
          << cfg.robot << ": tsid.constraints." << key << ".position_margin (" << tsid_margin
          << ") must be strictly below integration.position_margin (" << clik_margin << ")";
    }
    EXPECT_TRUE(saw_joint_limit) << cfg.robot << ": expected a joint_limit constraint";
  }
}

// #340: `arm_dof` is required with no fallback (the controller throws at
// configure), and most fixtures here are inline YAML, so this pins the shipped
// files. Covers every shipped controller that parses it; profiles are discovered
// from the config tree (a hand-written list missed the humanoid profiles).
std::vector<ConfigCase> AllShippedControllerConfigs() {
  const std::filesystem::path dir = RTC_WBC_CONFIG_DIR;
  std::vector<ConfigCase> out;
  for (const auto& profile : std::filesystem::directory_iterator(dir)) {
    for (const char* ctrl : {"demo_joint_controller", "demo_task_controller", "demo_wbc_controller",
                             "demo_compliance_controller"}) {
      const auto path = profile.path() / "controllers" / (std::string(ctrl) + ".yaml");
      if (std::filesystem::exists(path)) {
        out.push_back({profile.path().filename().string() + "/" + ctrl, path.string()});
      }
    }
  }
  std::sort(out.begin(), out.end(),
            [](const ConfigCase& a, const ConfigCase& b) { return a.robot < b.robot; });
  return out;
}

TEST(DemoControllerConfigLint, ArmDofIsPresentAndMatchesSafePositionLength) {
  const auto configs = AllShippedControllerConfigs();
  ASSERT_FALSE(configs.empty()) << "no shipped controller YAML found under " << RTC_WBC_CONFIG_DIR;

  for (const auto& cfg : configs) {
    YAML::Node root = YAML::LoadFile(cfg.path);
    const auto key = cfg.robot.substr(cfg.robot.find('/') + 1);
    const YAML::Node ctrl = root[key];
    ASSERT_TRUE(ctrl) << cfg.robot << ": missing top-level key '" << key << "'";

    ASSERT_TRUE(ctrl["arm_dof"]) << cfg.robot
                                 << ": required key 'arm_dof' is missing — this config throws at "
                                    "configure (#340)";
    const int arm_dof = ctrl["arm_dof"].as<int>();
    EXPECT_GT(arm_dof, 0) << cfg.robot;

    const YAML::Node safe = ctrl["estop"]["arm_safe_position"];
    ASSERT_TRUE(safe && safe.IsSequence()) << cfg.robot << ": estop.arm_safe_position missing";
    EXPECT_EQ(static_cast<int>(safe.size()), arm_dof)
        << cfg.robot << ": estop.arm_safe_position length " << safe.size() << " != arm_dof "
        << arm_dof << " — LoadConfig throws on this";
  }
}

// Every task key referenced in a phase_preset is defined under tsid.tasks (a
// typo would silently no-op).
TEST(DemoWbcConfigLint, PhasePresetTaskKeysExist) {
  for (const auto& cfg : ShippedConfigs()) {
    YAML::Node root = YAML::LoadFile(cfg.path);
    const YAML::Node tsid = root["demo_wbc_controller"]["tsid"];
    ASSERT_TRUE(tsid) << cfg.robot << ": missing tsid block";
    const YAML::Node tasks = tsid["tasks"];
    const YAML::Node presets = tsid["phase_presets"];
    if (!presets || !presets.IsMap()) {
      continue;  // presets are optional
    }
    for (auto pit = presets.begin(); pit != presets.end(); ++pit) {
      const auto phase = pit->first.as<std::string>();
      const YAML::Node ptasks = pit->second["tasks"];
      if (!ptasks || !ptasks.IsMap()) {
        continue;
      }
      for (auto tit = ptasks.begin(); tit != ptasks.end(); ++tit) {
        const auto task_key = tit->first.as<std::string>();
        EXPECT_TRUE(static_cast<bool>(tasks[task_key]))
            << cfg.robot << ": phase '" << phase << "' references undefined task '" << task_key
            << "'";
      }
    }
  }
}

// Stage C-2: a present `clik` block is well-formed (a typo would silently fall
// back to defaults).
TEST(DemoWbcConfigLint, ClikBlockWellFormed) {
  for (const auto& cfg : ShippedConfigs()) {
    YAML::Node root = YAML::LoadFile(cfg.path);
    const YAML::Node wbc = root["demo_wbc_controller"];
    ASSERT_TRUE(wbc) << cfg.robot << ": missing top-level key";

    const YAML::Node clik = wbc["clik"];
    if (clik && clik.IsMap()) {
      ASSERT_TRUE(clik["damping_sq"]) << cfg.robot << ": clik block missing damping_sq";
      EXPECT_GT(clik["damping_sq"].as<double>(), 0.0)
          << cfg.robot << ": clik.damping_sq must be > 0 (ClikReferenceGenerator::Init contract)";

      // Every scalar Init() gates on finiteness (#316 D-9): non-finite is boot-fatal
      // (on_configure FAILURE), and `.nan` / `.inf` parse as legal YAML.
      for (const char* key :
           {"damping_sq", "w_task", "w_arm", "w_hand", "v_limit", "anchor_drift_max"}) {
        if (clik[key]) {
          EXPECT_TRUE(std::isfinite(clik[key].as<double>()))
              << cfg.robot << ": clik." << key
              << " must be finite (ClikReferenceGenerator::Init contract)";
        }
      }
    }
  }
}

}  // namespace

// F3 (#779): the device's urdf.root_link / tip_link are the SSoT of the arm's
// base and EE frames; the SE3 tasks and MPC models name them again, and a drifted
// copy tracks one frame while goals are converted into another.
TEST(DemoWbcConfigLint, ArmFramesMatchTheDeviceRootAndTip) {
  for (const auto& cfg : ShippedConfigs()) {
    const ArmLinks arm = ShippedArmLinks(cfg.robot);
    ASSERT_FALSE(arm.root.empty()) << cfg.robot << ": no urdf.sub_models";
    ASSERT_FALSE(arm.tip.empty()) << cfg.robot << ": no urdf.sub_models";

    const YAML::Node tasks = YAML::LoadFile(cfg.path)["demo_wbc_controller"]["tsid"]["tasks"];
    int se3_tasks = 0;
    for (const auto& kv : tasks) {
      const YAML::Node task = kv.second;
      if (!task["type"] || task["type"].as<std::string>() != "se3") {
        continue;
      }
      ++se3_tasks;
      const auto key = kv.first.as<std::string>();
      EXPECT_EQ(task["frame"].as<std::string>(), arm.tip) << cfg.robot << " tsid.tasks." << key;
      EXPECT_EQ(task["base_frame"].as<std::string>(), arm.root)
          << cfg.robot << " tsid.tasks." << key;
    }
    EXPECT_GT(se3_tasks, 0) << cfg.robot << ": no se3 task — nothing was checked";

    const std::string mpc_dir =
        std::string(RTC_WBC_CONFIG_DIR) + "/" + cfg.robot + "/controllers/mpc/";
    for (const char* ocp : {"contact_light.yaml", "contact_rich.yaml"}) {
      const YAML::Node model = YAML::LoadFile(mpc_dir + ocp)["mpc"]["model"];
      ASSERT_TRUE(model) << cfg.robot << " mpc/" << ocp << ": no mpc.model";
      EXPECT_EQ(model["end_effector_frame"].as<std::string>(), arm.tip)
          << cfg.robot << " mpc/" << ocp;
      if (model["base_frame"]) {
        EXPECT_EQ(model["base_frame"].as<std::string>(), arm.root) << cfg.robot << " mpc/" << ocp;
      }
    }
  }
}
