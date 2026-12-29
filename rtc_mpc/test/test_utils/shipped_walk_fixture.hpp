#pragma once

/// @file shipped_walk_fixture.hpp
/// @brief The g1_loco profile's walk as shipped — copies of its gait, swing,
///        and reference sections (this package reads no profile file)
///        — the shipped stand, and a window of it on the public G1. Shared by
///        the kinodynamic OCP, receding-horizon and phase-manager suites. Not
///        installed — test-local by design.

#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_mode_manager.hpp"
#include "rtc_mpc/reference/gait_table.hpp"
#include "rtc_mpc/reference/stage_reference.hpp"
#include "rtc_mpc/reference/stage_reference_builder.hpp"
#include "rtc_mpc/reference/surface_frame.hpp"
#include "test_utils/kinodynamic_ocp_fixture.hpp"
#include "test_utils/loco_reference_fixture.hpp"
#include "test_utils/shipped_walk_yaml.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <string>
#include <vector>

namespace rtc::mpc::test_utils {

/// The shipped stand: `G1Stand`'s base and legs, every joint the shipped
/// `q_default` names at its value — the arms as the sim's initial_qpos and
/// demo_joint_controller's arm_safe_position hold them when locomotion takes
/// over. The hand's joints, absent from the public G1, are skipped.
inline Eigen::VectorXd ShippedStand(const pinocchio::Model& model) {
  Eigen::VectorXd q = G1Stand(model);
  const YAML::Node root = YAML::Load(kShippedReferenceYaml);
  const YAML::Node q_default = root["q_default"];
  for (const auto& entry : q_default) {
    const std::string name = entry.first.as<std::string>();
    if (model.existJointName(name)) {
      q[model.joints[model.getJointId(name)].idx_q()] = entry.second.as<double>();
    }
  }
  return q;
}

/// A window of the shipped walk at @p t0, straight at @p v_x [m/s], the
/// shipped nominal pelvis height (0.7644 m): stance from `t0 − 4 − lead`, walk
/// requested at once, taken over before `t0` (policy off). @p lead [s] moves
/// the warm-up, and with it every gait event, earlier against `t0` and its
/// node grid; 0 is the window the gates without a lead were registered on.
struct ShippedWalkWindow {
  rtc::mpc::ContactModeManager scheduler;
  rtc::mpc::StageReferenceBuilder builder;

  ShippedWalkWindow(const pinocchio::Model& model, const rtc::mpc::RobotModelHandler& handler,
                    const Eigen::VectorXd& stand, double t0, double v_x, double lead = 0.0) {
    rtc::mpc::GaitTable table;
    const std::vector<std::string> contacts = {"left_foot", "right_foot"};
    EXPECT_EQ(rtc::mpc::LoadGaitTable(YAML::Load(kShippedGaitYaml), contacts, table),
              rtc::mpc::GaitTableError::kNoError);
    EXPECT_EQ(scheduler.Init(table, kKinoNodes * kKinoDt), rtc::mpc::ContactModeError::kNoError);
    rtc::mpc::ReferenceConfig ref;
    EXPECT_EQ(rtc::mpc::LoadReferenceConfig(YAML::Load(kShippedReferenceYaml),
                                            ActuatedJointNames(model), ref),
              rtc::mpc::ReferenceError::kNoError);
    EXPECT_EQ(builder.Init(handler, ref, ShippedSwing(), rtc::mpc::FlatSurface(0.0), kKinoNodes + 1,
                           kKinoDt),
              rtc::mpc::ReferenceError::kNoError);
    scheduler.SetPolicyEnabled(false);
    rtc::mpc::FilteredCommand walk;
    walk.v_x = 0.5;
    walk.valid = true;
    EXPECT_EQ(scheduler.Advance(t0 - 4.0 - lead, walk, rtc::mpc::PlanarVelocity{}),
              rtc::mpc::ContactModeError::kNoError);
    scheduler.RequestGait(2);
    for (const double t :
         {t0 - 3.9 - lead, t0 - 3.0 - lead, t0 - 2.0 - lead, t0 - 1.0 - lead, t0}) {
      EXPECT_EQ(scheduler.Advance(t, walk, rtc::mpc::PlanarVelocity{}),
                rtc::mpc::ContactModeError::kNoError);
    }
    EXPECT_EQ(scheduler.current_gait(), 2U);
    EXPECT_FALSE(scheduler.switch_pending());
    cmd = RegisteredCommand();
    cmd.v_x = v_x;
    cmd.v_y = 0.0;
    cmd.omega_z = 0.0;
    cmd.base_height = 0.7644;
    EXPECT_EQ(scheduler.Advance(t0, cmd, rtc::mpc::PlanarVelocity{}),
              rtc::mpc::ContactModeError::kNoError);
    EXPECT_EQ(builder.Build(scheduler.View(), SnapshotAt(model, stand), cmd),
              rtc::mpc::ReferenceError::kNoError);
  }

  [[nodiscard]] const HorizonReference& horizon() const { return builder.active(); }

  rtc::mpc::FilteredCommand cmd;  ///< the command of the window (and of later ticks)
};

/// The gait table's contact names of the G1 soles fixture, in its contact order.
inline std::vector<std::string> ShippedContactNames() {
  return {"left_foot", "right_foot"};
}

/// The `LocomotionPhaseManager` section of the shipped profile: the OCP's
/// horizon and the gait, swing and reference sections above.
inline YAML::Node ShippedLocomotionYaml() {
  YAML::Node n;
  n["horizon_nodes"] = kKinoNodes;
  n["dt"] = kKinoDt;
  n["gait"] = YAML::Load(kShippedGaitYaml);
  n["swing"] = YAML::Load(kShippedSwingYaml);
  n["reference"] = YAML::Load(kShippedReferenceYaml);
  return n;
}

/// The same with the step planner on.
inline YAML::Node LocomotionYamlWithStepPlanner() {
  YAML::Node n = ShippedLocomotionYaml();
  n["step_planner"] =
      YAML::Load(R"({enabled: true, adjust_timing: false, max_cut_nodes: 5, handover_nodes: 2,
    min_remaining_nodes: 4, min_swing_nodes: 8, weight_dcm: 25.0, weight_position: 1.0,
    weight_time: 0.24, cut_threshold: 0.02, step_width: 0.14, forward_reach: 0.45,
    lateral_reach: [0.13, 0.45], cop_limit: [0.07, 0.02], relative_foot_speed_max: 3.0})");
  return n;
}

}  // namespace rtc::mpc::test_utils
