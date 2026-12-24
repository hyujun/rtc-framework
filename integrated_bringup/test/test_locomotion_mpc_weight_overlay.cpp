// locomotion_controller.mpc.kinodynamic weights through a sim overlay (g1_loco). The fixtures in
// test/data/weight_overlay/ are what tools weight_overlay (rtc_tools) writes (kept equal by
// test_weight_overlay.py); they are loaded as a ROS params file, written over the controller's
// YAML tree by rtc::ApplyControllerParamOverrides (the CM's own typing, path judgement and
// write), and loaded by rtc_mpc's kinodynamic OCP config loader. Two claims:
//   - EVERY weight leaf at its theta = 0 value (the shipped number, as a float) yields a config
//     bit-equal to the shipped YAML's;
//   - one group at theta != 0 yields shipped × 10^theta on exactly that group's entries.
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "integrated_bringup/support/mpc_self_collision.hpp"
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_controller_manager/controller_param_overrides.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "shipped_catching_bringup_fixture.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/multibody.hpp>
#pragma GCC diagnostic pop

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace fx = integrated_bringup::testfx;
namespace loco = integrated_bringup::locomotion;

constexpr const char* kProfile = "g1_loco";
constexpr const char* kController = "locomotion_controller";   // the overlay's config key
constexpr const char* kNodeName = "integrated_rt_controller";  // the overlay's node
constexpr const char* kFixtureDir = RTC_WEIGHT_OVERLAY_FIXTURE_DIR;

YAML::Node InstalledLocomotionConfig() {
  const std::string main = ament_index_cpp::get_package_share_directory("integrated_bringup") +
                           "/config/" + kProfile + "/controllers/locomotion_controller.yaml";
  YAML::Node root = rtc::LoadControllerConfig(main, kController);
  // The loader needs an absolute capsule spec path; resolve it as the controller does.
  if (root["mpc"].IsMap()) {
    root["mpc"] = integrated_bringup::WithResolvedSelfCollisionPath(root["mpc"]);
  }
  return root;
}

bool BitEqual(const Eigen::Ref<const Eigen::VectorXd>& a,
              const Eigen::Ref<const Eigen::VectorXd>& b) {
  return a.size() == b.size() &&
         std::memcmp(a.data(), b.data(), sizeof(double) * static_cast<std::size_t>(a.size())) == 0;
}

// Loads the overlay as its node's ROS params and writes them into @p root through the CM's
// override function. Returns the number of leaves the overlay names under the controller.
std::size_t ApplyOverlay(YAML::Node root, const std::string& overlay_path) {
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context);
  options.arguments({"--ros-args", "--params-file", overlay_path});
  options.automatically_declare_parameters_from_overrides(true);
  options.start_parameter_services(false);
  options.start_parameter_event_publisher(false);
  std::size_t written = 0;
  {
    rclcpp_lifecycle::LifecycleNode node(kNodeName, options);
    // The weight overlay writes only doubles and double arrays.
    const std::string prefix = std::string(kController) + ".";
    for (const auto& pname : node.list_parameters({kController}, 20).names) {
      if (pname.rfind(prefix, 0) != 0) {
        continue;
      }
      const auto type = node.get_parameter(pname).get_type();
      EXPECT_TRUE(type == rclcpp::ParameterType::PARAMETER_DOUBLE ||
                  type == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
          << pname << " is not a double or a double array";
      ++written;
    }
    rtc::ApplyControllerParamOverrides(node, root, kController);
  }
  context->shutdown("test done");
  return written;
}

class LocomotionMpcWeightOverlay : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = InstalledLocomotionConfig();
    ASSERT_TRUE(root_["mpc"]["kinodynamic"].IsMap());
    // The MPC model: every joint outside the body roster (the hand) locked at neutral, as
    // test_locomotion_mpc_config.cpp builds it.
    const auto full = fx::ShippedModelBuilder(kProfile)->GetFullModel();
    ASSERT_NE(full, nullptr);
    const YAML::Node roster = fx::ShippedSimParams(kProfile)["devices"]["g1"]["joint_state_names"];
    ASSERT_TRUE(roster.IsSequence());
    std::vector<std::string> body;
    for (const auto& j : roster) {
      body.push_back(j.as<std::string>());
    }
    std::vector<pinocchio::JointIndex> lock;
    for (pinocchio::JointIndex j = 2; j < static_cast<pinocchio::JointIndex>(full->njoints); ++j) {
      if (std::find(body.begin(), body.end(), full->names[j]) == body.end()) {
        lock.push_back(j);
      }
    }
    model_ = pinocchio::buildReducedModel(*full, lock, pinocchio::neutral(*full));
    const loco::HumanoidModelConfig cfg = loco::LoadHumanoidModelConfig(root_["model"], kProfile);
    ASSERT_EQ(handler_.Init(model_, loco::ToRobotModelHandlerYaml(cfg)),
              rtc::mpc::RobotModelInitError::kNoError);
  }

  rtc::mpc::KinodynamicOCPConfig Load(const YAML::Node& tree) const {
    rtc::mpc::KinodynamicOCPConfig cfg;
    EXPECT_EQ(rtc::mpc::LoadKinodynamicOCPConfig(tree["mpc"]["kinodynamic"], handler_, cfg),
              rtc::mpc::KinodynamicOCPConfigError::kNoError);
    return cfg;
  }

  YAML::Node root_;
  pinocchio::Model model_;
  rtc::mpc::RobotModelHandler handler_;
};

// Every weight vector of two loaded configs, bit for bit.
void ExpectSameWeights(const rtc::mpc::KinodynamicOCPConfig& got,
                       const rtc::mpc::KinodynamicOCPConfig& want) {
  EXPECT_TRUE(BitEqual(got.state_weights, want.state_weights));
  EXPECT_TRUE(BitEqual(got.terminal_weights, want.terminal_weights));
  EXPECT_TRUE(BitEqual(got.input_weights, want.input_weights));
  EXPECT_TRUE(BitEqual(got.contact_tracking.swing, want.contact_tracking.swing));
  EXPECT_TRUE(BitEqual(got.contact_tracking.stance, want.contact_tracking.stance));
  EXPECT_EQ(got.terminal_scaling, want.terminal_scaling);
}

// Writing every weight leaf at its theta = 0 value changes nothing.
TEST_F(LocomotionMpcWeightOverlay, AnOverlayOfEveryKeyAtThetaZeroLoadsTheShippedConfigBitForBit) {
  const rtc::mpc::KinodynamicOCPConfig shipped = Load(root_);
  YAML::Node tree = YAML::Clone(root_);
  const std::size_t written =
      ApplyOverlay(tree, std::string(kFixtureDir) + "/all_keys_theta0.yaml");
  // state and terminal: 4 lists each (base position, orientation, linear and angular velocity)
  // and 2 × 23 joint leaves each; input: 2 lists + 23 joint leaves; contact_tracking: 6 lists
  // in each of its two phases
  EXPECT_EQ(written, 2U * (4U + 2U * 23U) + 2U + 23U + 2U * 6U);
  ExpectSameWeights(Load(tree), shipped);
}

struct ScaledGroup {
  const char* fixture;
  double theta;
  // key paths under mpc.kinodynamic: a list is scaled element-wise, a map value-wise
  std::vector<std::vector<std::string>> paths;
};

// One group at theta != 0. Python's 10.0 ** theta and std::pow are not promised to agree to the
// last bit, so scaled entries compare to a relative 1e-15, the others bit for bit.
TEST_F(LocomotionMpcWeightOverlay, OneGroupAtThetaScalesExactlyThatGroup) {
  const std::vector<ScaledGroup> cases = {
      {"joint_position_m0p5.yaml",
       -0.5,
       {{"state_weights", "joints"}, {"terminal_weights", "joints"}}},
      {"base_orientation_p0p5.yaml",
       0.5,
       {{"state_weights", "base_orientation"}, {"terminal_weights", "base_orientation"}}},
  };
  const rtc::mpc::KinodynamicOCPConfig shipped = Load(root_);
  for (const ScaledGroup& c : cases) {
    SCOPED_TRACE(c.fixture);
    YAML::Node got_tree = YAML::Clone(root_);
    EXPECT_GT(ApplyOverlay(got_tree, std::string(kFixtureDir) + "/" + c.fixture), 0U);
    const rtc::mpc::KinodynamicOCPConfig got = Load(got_tree);

    YAML::Node want_tree = YAML::Clone(root_);
    const double scale = std::pow(10.0, c.theta);
    for (const auto& path : c.paths) {
      YAML::Node n = want_tree["mpc"]["kinodynamic"];
      for (const auto& key : path) {
        n.reset(n[key]);
      }
      if (n.IsSequence()) {
        for (std::size_t i = 0; i < n.size(); ++i) {
          n[i] = n[i].as<double>() * scale;
        }
      } else {
        for (auto it = n.begin(); it != n.end(); ++it) {
          it->second = it->second.as<double>() * scale;
        }
      }
    }
    const rtc::mpc::KinodynamicOCPConfig want = Load(want_tree);

    // what the group does not own is the shipped value, bit for bit
    EXPECT_TRUE(BitEqual(got.input_weights, shipped.input_weights));
    EXPECT_TRUE(BitEqual(got.contact_tracking.swing, shipped.contact_tracking.swing));
    EXPECT_TRUE(BitEqual(got.contact_tracking.stance, shipped.contact_tracking.stance));
    EXPECT_EQ(got.terminal_scaling, shipped.terminal_scaling);
    // what it owns moved, and equals shipped × 10^theta
    EXPECT_FALSE(BitEqual(got.state_weights, shipped.state_weights));
    EXPECT_FALSE(BitEqual(got.terminal_weights, shipped.terminal_weights));
    ASSERT_EQ(got.state_weights.size(), want.state_weights.size());
    for (Eigen::Index i = 0; i < got.state_weights.size(); ++i) {
      const auto k = static_cast<std::size_t>(i);
      const double w = want.state_weights[i];
      const double t = want.terminal_weights[i];
      if (w == shipped.state_weights[i]) {
        EXPECT_EQ(got.state_weights[i], w) << "state entry " << k << " is not in the group";
      } else {
        EXPECT_NEAR(got.state_weights[i], w, std::abs(w) * 1e-15) << "state entry " << k;
      }
      if (t == shipped.terminal_weights[i]) {
        EXPECT_EQ(got.terminal_weights[i], t) << "terminal entry " << k << " is not in the group";
      } else {
        EXPECT_NEAR(got.terminal_weights[i], t, std::abs(t) * 1e-15) << "terminal entry " << k;
      }
    }
  }
}

}  // namespace
