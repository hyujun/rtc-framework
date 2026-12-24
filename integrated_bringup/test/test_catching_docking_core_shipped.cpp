// mpc_docking numeric core on the SHIPPED catch sub-models (#739).
//
// rtc_controllers' own suite solves on the plain arm URDFs, because the
// hand-locked sub-models are xacro and only this package builds them. The
// hand's mass enters the torque rows, so the core is solved here on the models
// the planner will actually hand it: `ur5e_catch` and `iiwa7_catch`, each with its shipped catch
// frame and the shipped joint ratings.
//
// Convergence is not judged: the capture-set parameters are the synthetic ones
// of the core's fixture (the identified values are not shipped), so a verdict
// here would be a verdict on made-up numbers. What IS asserted is only that the
// models are the shipped ones (name, frame, joint count, hand mass present)
// and that every solve returns a result.
#include "rtc_controllers/catching/mpc_docking_segment_core.hpp"
#include "rtc_controllers/testing/mpc_docking_fixture.hpp"
#include "shipped_catch_arm_fixture.hpp"

#include <gtest/gtest.h>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace dk = rtc::testing::mpc_docking;
namespace fx = rtc::testing::mpc_segment_core;

using integrated_bringup::testfx::ShippedArm;
using integrated_bringup::testfx::ShippedArms;

TEST(DockingCoreShipped, SubModelsAreTheShippedHandLockedArms) {
  const std::vector<ShippedArm> arms = ShippedArms();
  ASSERT_EQ(arms.size(), 2U);
  EXPECT_EQ(arms[0].rig.arm.name, "ur5e_catch");
  EXPECT_EQ(arms[0].rig.model.nv, 6);
  EXPECT_EQ(arms[1].rig.arm.name, "iiwa7_catch");
  EXPECT_EQ(arms[1].rig.model.nv, 7);
  // The hand is IN the model the torque rows are computed on: the sub-model
  // locks the hand's joints, it does not drop the hand. Compared with the
  // plain arm URDF the core's own suite uses (a reduced `ur5e` / `iiwa7`
  // sub-model would not do — it carries the locked hand too).
  const std::array<double, 2> plain_arm_mass{pinocchio::computeTotalMass(*fx::RealArm6().model),
                                             pinocchio::computeTotalMass(*fx::RealArm7().model)};
  for (std::size_t i = 0; i < arms.size(); ++i) {
    const ShippedArm& a = arms[i];
    ASSERT_TRUE(a.rig.arm.model);
    EXPECT_LT(a.rig.arm.frame, a.rig.model.frames.size()) << a.rig.arm.name;
    EXPECT_GT(a.catch_mass, plain_arm_mass[i] + 0.1) << a.rig.arm.name;
    EXPECT_GT(a.rig.limits.tau_max.minCoeff(), 0.0);
    EXPECT_GT(a.rig.limits.qd_max.minCoeff(), 0.0);
    ::testing::Test::RecordProperty(a.rig.arm.name + "_mass_over_plain_arm_g",
                                    static_cast<int>((a.catch_mass - plain_arm_mass[i]) * 1e3));
  }
}

// Smoke: one configure and one solve per arm on the fixture's 0.3 s approach.
TEST(DockingCoreShipped, RecordsTheBaseGrid) {
  for (const ShippedArm& a : ShippedArms()) {
    ASSERT_TRUE(a.rig.arm.model);
    const dk::SolveTally tally = dk::SolveGeneratedThrows(a.rig, 1);
    EXPECT_EQ(tally.cases, 1) << a.rig.arm.name;
  }
}

}  // namespace
