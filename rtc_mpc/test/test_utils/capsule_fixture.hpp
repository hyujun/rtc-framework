#pragma once

/// @file capsule_fixture.hpp
/// @brief The test capsule spec on the public G1 (test/data/g1_walk_capsules.yaml:
///        groups `arm_torso` 12 pairs, `arm_leg` 10, `knees` 1, and `ghost` 1 on
///        a link the model lacks) and the `constraints.self_collision` section
///        that reads it. The data directory is set per test target by
///        add_mpc_gtest. Not installed — header is test-local by design.

#include <yaml-cpp/yaml.h>

#include <cstddef>
#include <string>

namespace rtc::mpc::test_utils {

inline const std::string kG1WalkCapsules =
    std::string(RTC_MPC_TEST_DATA_DIR) + "/g1_walk_capsules.yaml";

inline constexpr std::size_t kArmTorsoPairs = 12;
inline constexpr std::size_t kArmLegPairs = 10;

/// `constraints.self_collision` on the test spec: `arm_torso` (μ 1500,
/// δ 0.01, no margin key) enabled as given, `arm_leg` (μ 1500, δ 0.02,
/// margin 0.015) enabled as given.
inline YAML::Node SelfCollisionSection(bool arm_torso, bool arm_leg) {
  YAML::Node n;
  n["capsules_file"] = kG1WalkCapsules;
  n["groups"]["arm_torso"]["enabled"] = arm_torso;
  n["groups"]["arm_torso"]["mu"] = 1500.0;
  n["groups"]["arm_torso"]["delta"] = 0.01;
  n["groups"]["arm_leg"]["enabled"] = arm_leg;
  n["groups"]["arm_leg"]["mu"] = 1500.0;
  n["groups"]["arm_leg"]["delta"] = 0.02;
  n["groups"]["arm_leg"]["margin"] = 0.015;
  return n;
}

}  // namespace rtc::mpc::test_utils
