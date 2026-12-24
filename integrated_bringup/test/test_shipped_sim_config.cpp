// Every shipped config/<profile>/mujoco_simulator.yaml must survive rclcpp's
// parameter loader with the types the node declares. It is only parsed at node
// construction, and the Stop hook's PyYAML gate accepts what rclcpp rejects:
//   - an empty sequence (`objects: []`) yields PARAMETER_NOT_SET and throws;
//   - integer literals (`position: [0, 0, 0.2]`) give an INTEGER array that
//     never matches a declared DOUBLE array.
// rtc_mujoco_sim's test_shipped_config covers that package's templates and owns
// the empty-sequence positive control; this covers the robot bringup copies.
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_map.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <vector>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace integrated_bringup {
namespace {

// Enumerated, not globbed: a profile losing its file must fail here.
const std::vector<std::string> kProfiles{"ur5e_p1a", "ur5e_p1b", "iiwa7_leap", "g1_p1b",
                                         "g1_loco",  "b7_loco",  "p2",         "p2_left"};

std::string SimConfigPath(const std::string& profile) {
  return std::string(RTC_DEMO_SHARED_CONFIG_DIR) + "/" + profile + "/mujoco_simulator.yaml";
}

// Substring match on "/mujoco_simulator": launches may namespace the node.
std::vector<rclcpp::Parameter> ParamsForNode(const rclcpp::ParameterMap& map) {
  for (const auto& [node_name, params] : map) {
    if (node_name.find("mujoco_simulator") != std::string::npos) {
      return params;
    }
  }
  return {};
}

class ShippedSimConfig : public ::testing::TestWithParam<std::string> {};

TEST_P(ShippedSimConfig, LoadsThroughRclcppParameterMap) {
  const auto path = SimConfigPath(GetParam());
  ASSERT_TRUE(std::filesystem::exists(path)) << path;
  EXPECT_NO_THROW({
    const auto map = rclcpp::parameter_map_from_yaml_file(path);
    EXPECT_FALSE(map.empty()) << path << ": loaded but produced no parameters";
  });
}

// Loading without a throw also passes keys under the wrong node name and
// integer arrays.
TEST_P(ShippedSimConfig, DeclaredArrayKeysLoadAsDoubleArrays) {
  const auto path = SimConfigPath(GetParam());
  const auto params = ParamsForNode(rclcpp::parameter_map_from_yaml_file(path));
  ASSERT_FALSE(params.empty()) << path << ": no mujoco_simulator parameters found";

  // Every key the node declares as a double array.
  const std::vector<std::string> double_array_keys{
      "servo_kp",
      "servo_kd",
      "object_pool.position",
      "object_pool.position_variation",
      "object_pool.rpy",
      "object_pool.rpy_variation",
      "object_pool.park_position",
      // The projectile ball lane.
      "projectile_ball.spawn_position_m",
      "projectile_ball.park_position_m",
      "projectile_ball.launch_direction",
      "projectile_ball.launch_spin_rad_s",
      "projectile_ball.launch_spin_variation_rad_s",
      "projectile_ball.publish.position_noise_stddev_m",
  };

  int checked = 0;
  for (const auto& p : params) {
    const bool is_initial_qpos = p.get_name().find(".initial_qpos") != std::string::npos;
    bool is_listed = false;
    for (const auto& key : double_array_keys) {
      if (p.get_name() == key) {
        is_listed = true;
        break;
      }
    }
    if (!is_listed && !is_initial_qpos) {
      continue;
    }
    EXPECT_EQ(p.get_type(), rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
        << path << ": '" << p.get_name() << "' loaded as " << p.get_type_name()
        << ". Write every entry with a decimal point (0.0, not 0) — a ROS 2 params "
           "sequence takes its type from its entries.";
    ++checked;
  }
  EXPECT_GT(checked, 0) << path << ": no double-array key found — this assertion would be vacuous";
}

INSTANTIATE_TEST_SUITE_P(Profiles, ShippedSimConfig, ::testing::ValuesIn(kProfiles),
                         [](const ::testing::TestParamInfo<std::string>& profile_info) {
                           return profile_info.param;
                         });

}  // namespace
}  // namespace integrated_bringup
