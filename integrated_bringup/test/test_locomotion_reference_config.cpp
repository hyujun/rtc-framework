// locomotion_controller.command.* · gait.* · swing.* · reference.* of every profile
// that ships the planner (g1_loco, b7_loco): the installed files, composed by the CM's own loader
// (rtc::LoadControllerConfig — the `include:` merge included), load through rtc_mpc's reference/
// loaders and initialise the stage they configure. The schema and every refusal are rtc_mpc's own
// tests; this one is the wiring between the shipped fragment and that loader. No ROS node and no
// robot model: a profile whose model is outside this repository is held here.
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/gait_scheduler.hpp"
#include "rtc_mpc/reference/gait_table.hpp"
#include "rtc_mpc/reference/stage_reference_builder.hpp"
#include "rtc_mpc/reference/surface_frame.hpp"
#include "rtc_mpc/reference/swing_trajectory.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace {

class LocomotionReferenceConfig : public ::testing::TestWithParam<const char*> {
 protected:
  [[nodiscard]] static std::string ProfileDir() {
    return ament_index_cpp::get_package_share_directory("integrated_bringup") + "/config/" +
           GetParam();
  }

  [[nodiscard]] static YAML::Node InstalledLocomotionConfig() {
    return rtc::LoadControllerConfig(ProfileDir() + "/controllers/locomotion_controller.yaml",
                                     "locomotion_controller");
  }
};

TEST_P(LocomotionReferenceConfig, TheInstalledCommandSectionLoadsAndInitsTheFilter) {
  const YAML::Node command = InstalledLocomotionConfig()["command"];
  ASSERT_TRUE(command.IsMap()) << "the include: merge did not bring command.* in";
  rtc::mpc::CommandFilterConfig cfg;
  ASSERT_EQ(rtc::mpc::LoadCommandFilterConfig(command, cfg),
            rtc::mpc::CommandFilterError::kNoError);
  rtc::mpc::CommandFilter filter;
  EXPECT_EQ(filter.Init(cfg), rtc::mpc::CommandFilterError::kNoError);
  EXPECT_EQ(filter.output().base_height, cfg.base_height);
  // The filter starts inside the range it clamps the commanded height to.
  EXPECT_GT(cfg.base_height, cfg.h_min);
  EXPECT_LE(cfg.base_height, cfg.h_max);
}

// The one test that wires contact names to bits: the gait's names are the
// model's contacts, in model order — so walk's single supports are bit 0 then 1.
TEST_P(LocomotionReferenceConfig, TheInstalledGaitSectionBitsFollowTheModelContactOrder) {
  const YAML::Node root = InstalledLocomotionConfig();
  const YAML::Node contacts = root["model"]["contacts"];
  ASSERT_TRUE(contacts.IsSequence());
  std::vector<std::string> names;
  for (const auto& c : contacts) {
    names.push_back(c["name"].as<std::string>());
  }
  rtc::mpc::GaitTable table;
  std::vector<std::string> gaits;
  ASSERT_EQ(rtc::mpc::LoadGaitTable(root["gait"], names, table, &gaits),
            rtc::mpc::GaitTableError::kNoError);
  ASSERT_EQ(gaits, (std::vector<std::string>{"stance", "slow_walk", "walk"}));
  const rtc::mpc::GaitTemplate& walk = table.gaits[2];
  ASSERT_EQ(walk.n_phases, 4U);
  EXPECT_EQ(walk.mode[0], 0b01U);  // contacts[0] alone
  EXPECT_EQ(walk.mode[1], 0b11U);
  EXPECT_EQ(walk.mode[2], 0b10U);  // contacts[1] alone
  EXPECT_EQ(walk.mode[3], 0b11U);
  EXPECT_EQ(table.gaits[0].mode[0], 0b11U);
  rtc::mpc::GaitScheduler scheduler;
  EXPECT_EQ(scheduler.Init(table, 1.0), rtc::mpc::GaitSchedulerError::kNoError);
}

TEST_P(LocomotionReferenceConfig, TheInstalledSwingSectionLoadsAndBuildsASwing) {
  const YAML::Node root = InstalledLocomotionConfig();
  ASSERT_TRUE(root["swing"].IsMap()) << "the include: merge did not bring swing.* in";
  EXPECT_FALSE(root["terrain"].IsDefined()) << "heights come from the measured soles";
  rtc::mpc::SwingConfig swing;
  ASSERT_EQ(rtc::mpc::LoadSwingConfig(root["swing"], swing), rtc::mpc::SwingError::kNoError);
  EXPECT_EQ(swing.touch_down_reference, rtc::mpc::TouchDownReference::kStance);
  // The shipped values plan a walk-length swing between two surfaces: it
  // leaves the one the contact stood on and lands over the other.
  const double lift_off_z = 0.03;
  const double touch_down_z = -0.02;
  rtc::mpc::SwingInterval stretch;
  stretch.lift_off = 0.0;
  stretch.touch_down = 0.6;
  rtc::mpc::SwingTrajectory s = rtc::mpc::SwingTrajectory::Stance(0.0);
  ASSERT_EQ(rtc::mpc::BuildSwing(stretch, swing, lift_off_z, touch_down_z, s),
            rtc::mpc::SwingError::kNoError);
  EXPECT_NEAR(s.Evaluate(stretch.lift_off).z, lift_off_z, 1e-12);
  EXPECT_NEAR(s.Evaluate(stretch.touch_down - 1e-9).z, touch_down_z + swing.touch_down_offset,
              1e-6);
  EXPECT_EQ(s.Evaluate(stretch.touch_down).z, touch_down_z) << "stance on the landing surface";
  EXPECT_GT(s.Evaluate(0.3).z, lift_off_z);
}

// reference.* names exactly the actuated joints of the shipped rosters (the body
// group in model order, then every hand group) — the joints the CM's actuated
// model moves; arm swing ships on, the shoulder rolls opened (left +, right −,
// equal magnitude) so the swinging hand clears the hip. The groups are the
// profile's own (model.body_group, model.hand_groups).
TEST_P(LocomotionReferenceConfig, TheInstalledReferenceSectionCoversTheShippedRosters) {
  const YAML::Node root = InstalledLocomotionConfig();
  ASSERT_TRUE(root["reference"].IsMap()) << "the include: merge did not bring reference.* in";
  const YAML::Node devices =
      YAML::LoadFile(ProfileDir() + "/_base.yaml")["/**"]["ros__parameters"]["devices"];
  std::vector<std::string> groups = {root["model"]["body_group"].as<std::string>()};
  ASSERT_TRUE(root["model"]["hand_groups"].IsSequence());
  for (const auto& g : root["model"]["hand_groups"]) {
    groups.push_back(g.as<std::string>());
  }
  ASSERT_GE(groups.size(), 2U) << "both shipped profiles carry a hand";
  std::vector<std::string> joints;
  std::vector<std::string> hand_joints;
  for (const std::string& group : groups) {
    ASSERT_TRUE(devices[group]["joint_state_names"].IsSequence()) << group;
    for (const auto& j : devices[group]["joint_state_names"]) {
      joints.push_back(j.as<std::string>());
      if (group != groups.front()) {
        hand_joints.push_back(j.as<std::string>());
      }
    }
  }
  ASSERT_FALSE(joints.empty());
  ASSERT_FALSE(hand_joints.empty());
  rtc::mpc::ReferenceConfig cfg;
  ASSERT_EQ(rtc::mpc::LoadReferenceConfig(root["reference"], joints, cfg),
            rtc::mpc::ReferenceError::kNoError);
  EXPECT_EQ(cfg.q_default.size(), joints.size());
  EXPECT_TRUE(cfg.arm_swing_enabled);
  // Every arm-swing joint the YAML names is carried over, and no more.
  EXPECT_EQ(cfg.arm_swing_joints.size(), root["reference"]["arm_swing"]["joints"].size());
  EXPECT_FALSE(cfg.arm_swing_joints.empty());
  const auto q = [&](const std::string& name) {
    const auto it = std::find_if(cfg.q_default.begin(), cfg.q_default.end(),
                                 [&](const auto& e) { return e.first == name; });
    return it == cfg.q_default.end() ? std::nan("") : it->second;
  };
  // The shoulder rolls open the arms outward (left +, right −) by the same
  // finite amount, well inside any shoulder range — the value is tuning.
  const double left_roll = q("left_shoulder_roll_joint");
  const double right_roll = q("right_shoulder_roll_joint");
  ASSERT_TRUE(std::isfinite(left_roll));
  ASSERT_TRUE(std::isfinite(right_roll));
  EXPECT_GT(left_roll, 0.0);
  EXPECT_LT(right_roll, 0.0);
  EXPECT_DOUBLE_EQ(left_roll, -right_roll);
  EXPECT_LT(std::abs(left_roll), M_PI / 2.0);
  // The hands are held at 0 under the MPC: the controller refuses any value
  // but the joint's neutral one (the hands are locked there in its dynamics
  // model), and a revolute joint's neutral value is 0.
  for (const std::string& j : hand_joints) {
    EXPECT_EQ(q(j), 0.0) << j;
  }
  // Every arm-swing joint has room to swing both ways from q_default: the
  // builder clamps the swung value to the joint's limits, so a default on a
  // limit would cut half of the swing off. The limits are the roster's.
  const YAML::Node body = devices[groups.front()];
  const auto names = body["joint_state_names"].as<std::vector<std::string>>();
  const auto lower = body["joint_limits"]["position_lower"].as<std::vector<double>>();
  const auto upper = body["joint_limits"]["position_upper"].as<std::vector<double>>();
  ASSERT_EQ(lower.size(), names.size());
  ASSERT_EQ(upper.size(), names.size());
  for (const auto& a : cfg.arm_swing_joints) {
    const auto it = std::find(names.begin(), names.end(), a.name);
    ASSERT_NE(it, names.end()) << a.name << " swings but is not a body joint";
    const auto i = static_cast<std::size_t>(it - names.begin());
    const double room = std::min(q(a.name) - lower[i], upper[i] - q(a.name));
    EXPECT_GT(room, cfg.arm_swing_gain * 1.0) << a.name << ": no room for a 1 m/s swing";
  }
  // One roster joint missing is refused — the loader does check coverage.
  joints.push_back("a_joint_no_roster_has");
  EXPECT_EQ(rtc::mpc::LoadReferenceConfig(root["reference"], joints, cfg),
            rtc::mpc::ReferenceError::kMissingJoint);
}

INSTANTIATE_TEST_SUITE_P(ShippedProfiles, LocomotionReferenceConfig,
                         ::testing::Values("g1_loco", "b7_loco"));

}  // namespace
