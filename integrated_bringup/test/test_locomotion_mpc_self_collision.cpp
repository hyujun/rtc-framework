// locomotion_controller.mpc.kinodynamic.constraints.self_collision (g1_loco): the shipped
// section, through the path helper the controller uses (integrated_bringup/support/
// mpc_self_collision.hpp), on the walking MPC's model — the dynamics model the controller builds
// (loco::BuildBodyModel, the hands locked). Every listed group binds with exactly the spec's pair
// count; at the walking reference posture (reference.q_default) every pair is clear of its
// group's margin + delta by 5 mm, so the cost is exactly zero there; with both groups enabled the
// OCP carries the "self_collision" cost on every stage, with the shipped (off) values it does not.
// Skips without the g1_loco test model. No ROS node.
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "integrated_bringup/support/mpc_self_collision.hpp"
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/capsule_barrier_cost.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"
#include "shipped_catching_bringup_fixture.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <aligator/core/stage-model.hpp>
#include <aligator/modelling/costs/sum-of-costs.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody.hpp>
#pragma GCC diagnostic pop

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cstddef>
#include <memory>
#include <string>

namespace {

namespace fx = integrated_bringup::testfx;
namespace loco = integrated_bringup::locomotion;
namespace mpc = rtc::mpc;
namespace rub = rtc_urdf_bridge;

constexpr const char* kProfile = "g1_loco";
constexpr double kClearance = 0.005;  // [m] beyond margin + delta at the reference posture

class LocomotionMpcSelfCollision : public ::testing::Test {
 protected:
  void SetUp() override {
    const std::string main = ament_index_cpp::get_package_share_directory("integrated_bringup") +
                             "/config/" + kProfile + "/controllers/locomotion_controller.yaml";
    root_ = rtc::LoadControllerConfig(main, "locomotion_controller");
    ASSERT_TRUE(root_["mpc"].IsMap());
    mpc_node_ = integrated_bringup::WithResolvedSelfCollisionPath(root_["mpc"]);
    const loco::HumanoidModelConfig cfg = loco::LoadHumanoidModelConfig(root_["model"], kProfile);
    const auto builder = fx::ShippedModelBuilder(kProfile);
    const auto full = builder->GetActuatedModel();
    const auto tree = builder->GetTreeModel(cfg.body_group);
    if (!full || !tree) {
      GTEST_SKIP() << "no g1_loco test model";
    }
    model_ = loco::BuildBodyModel(*full, *tree).reduced;
    ASSERT_NE(model_, nullptr);
    ASSERT_EQ(handler_.Init(*model_, loco::ToRobotModelHandlerYaml(cfg)),
              mpc::RobotModelInitError::kNoError);
  }

  mpc::KinodynamicOCPConfig Load(const YAML::Node& mpc_node) const {
    mpc::KinodynamicOCPConfig cfg;
    EXPECT_EQ(mpc::LoadKinodynamicOCPConfig(mpc_node["kinodynamic"], handler_, cfg),
              mpc::KinodynamicOCPConfigError::kNoError);
    return cfg;
  }

  // reference.q_default on the walking model (free-flyer at identity).
  Eigen::VectorXd WalkingReference() const {
    Eigen::VectorXd q = pinocchio::neutral(*model_);
    for (const auto& kv : root_["reference"]["q_default"]) {
      const std::string name = kv.first.as<std::string>();
      if (model_->existJointName(name)) {  // the hand: locked at neutral in this model
        q[model_->idx_qs[model_->getJointId(name)]] = kv.second.as<double>();
      }
    }
    return q;
  }

  // The shipped section with every listed group switched on.
  YAML::Node BothGroupsOn() const {
    YAML::Node n = YAML::Clone(mpc_node_);
    for (auto kv : n["kinodynamic"]["constraints"]["self_collision"]["groups"]) {
      kv.second["enabled"] = true;
    }
    return n;
  }

  // The stage costs of an OCP built on `cfg`, `nullptr` if it did not build.
  static std::unique_ptr<mpc::KinodynamicOCP> BuildOcp(const mpc::KinodynamicOCPConfig& cfg,
                                                       const mpc::RobotModelHandler& handler) {
    auto ocp = std::make_unique<mpc::KinodynamicOCP>(cfg);
    mpc::PhaseContext ctx;
    ctx.ocp_type = std::string(mpc::KinodynamicOCP::kType);
    ctx.cost_config.horizon_length = cfg.horizon_nodes;
    ctx.cost_config.dt = cfg.dt;
    if (ocp->Build(ctx, handler, {}) != mpc::OCPBuildError::kNoError) {
      return nullptr;
    }
    return ocp;
  }

  YAML::Node root_;
  YAML::Node mpc_node_;
  std::shared_ptr<const pinocchio::Model> model_;
  mpc::RobotModelHandler handler_;
};

TEST_F(LocomotionMpcSelfCollision, TheShippedSectionResolvesItsSpecPathAndBindsEveryListedGroup) {
  // The profile writes the spec under the share config dir; the helper makes it absolute.
  const YAML::Node shipped = root_["mpc"]["kinodynamic"]["constraints"]["self_collision"];
  ASSERT_TRUE(shipped.IsMap());
  EXPECT_NE(shipped["capsules_file"].as<std::string>().front(), '/');
  const mpc::KinodynamicOCPConfig cfg = Load(mpc_node_);
  const mpc::SelfCollisionConfig& sc = cfg.constraints.self_collision;
  ASSERT_NE(sc.capsules, nullptr);
  EXPECT_EQ(sc.capsules_file.front(), '/');
  ASSERT_EQ(sc.groups.size(), 2U);
  for (const mpc::SelfCollisionGroupConfig& g : sc.groups) {
    const auto index = sc.capsules->FindPairGroup(g.name);
    ASSERT_TRUE(index.has_value()) << g.name;
    rub::CapsuleWorkspace::BindOptions opt;
    opt.base_pairs = false;
    opt.pair_groups = {g.name};
    rub::CapsuleWorkspace ws;
    ASSERT_EQ(ws.Bind(sc.capsules, *model_, opt), rub::CapsuleBindStatus::kOk)
        << g.name << ": " << ws.BindError();
    EXPECT_EQ(ws.NumSelfPairs(), sc.capsules->NumGroupPairs(*index)) << g.name;
    EXPECT_GE(ws.NumSelfPairs(), 1U) << g.name;
  }
}

TEST_F(LocomotionMpcSelfCollision, TheShippedValuesAreOffAndOutsideTheBandAtTheReferencePosture) {
  const mpc::KinodynamicOCPConfig cfg = Load(mpc_node_);
  const mpc::SelfCollisionConfig& sc = cfg.constraints.self_collision;
  ASSERT_NE(sc.capsules, nullptr);
  EXPECT_FALSE(sc.any_enabled) << "the section ships off pending the #1312 evaluation";
  const Eigen::VectorXd q = WalkingReference();
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = false;
  for (const auto& g : sc.groups) {
    opt.pair_groups.push_back(g.name);
  }
  rub::CapsuleWorkspace ws;
  ASSERT_EQ(ws.Bind(sc.capsules, *model_, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  pinocchio::Data data(*model_);
  pinocchio::computeJointJacobians(*model_, data, q);
  ASSERT_TRUE(ws.UpdatePlacements(*model_, data));
  ASSERT_EQ(ws.EvaluateDistances(), 0U) << "no invalid pair at the reference posture";
  for (const mpc::SelfCollisionGroupConfig& g : sc.groups) {
    const auto index = sc.capsules->FindPairGroup(g.name);
    ASSERT_TRUE(index.has_value()) << g.name;
    const auto range = ws.GroupRange(*index);
    ASSERT_GT(range.end, range.begin) << g.name;
    const double want = g.margin + g.barrier.delta + kClearance;
    for (std::size_t i = range.begin; i < range.end; ++i) {
      const rub::CapsulePairInfo& p = ws.Pair(i);
      EXPECT_GE(ws.Distance(i), want)
          << g.name << ": " << sc.capsules->Spec().capsules[p.capsule_a].name << " - "
          << sc.capsules->Spec().capsules[p.capsule_b].name;
    }
  }
}

TEST_F(LocomotionMpcSelfCollision, TheCostIsInTheStageStackOnlyWhenAGroupIsEnabled) {
  const std::string key(mpc::KinodynamicOCP::kSelfCollisionCostKey);
  const auto has_cost = [&key](mpc::KinodynamicOCP& ocp) {
    std::size_t with = 0;
    for (const auto& stage : ocp.problem().stages_) {
      auto* stack = stage->getCost<aligator::CostStackTpl<double>>();
      EXPECT_NE(stack, nullptr);
      if (stack != nullptr && stack->components_.count(key) != 0U) {
        ++with;
      }
    }
    return with;
  };

  const auto off = BuildOcp(Load(mpc_node_), handler_);
  ASSERT_NE(off, nullptr);
  EXPECT_EQ(has_cost(*off), 0U) << "the shipped (disabled) values add no cost";

  const mpc::KinodynamicOCPConfig on_cfg = Load(BothGroupsOn());
  ASSERT_TRUE(on_cfg.constraints.self_collision.any_enabled);
  const auto on = BuildOcp(on_cfg, handler_);
  ASSERT_NE(on, nullptr);
  EXPECT_EQ(has_cost(*on), on->problem().stages_.size());

  // At the reference posture the cost is exactly zero (every pair is clear of its band).
  const Eigen::VectorXd q = WalkingReference();
  Eigen::VectorXd x = Eigen::VectorXd::Zero(model_->nq + model_->nv);
  x.head(model_->nq) = q;
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(handler_.nu());
  auto& stage = *on->problem().stages_.front();
  auto* stack = stage.getCost<aligator::CostStackTpl<double>>();
  ASSERT_NE(stack, nullptr);
  const auto* cost = stack->getComponent<mpc::CapsuleBarrierCost>(key);
  ASSERT_NE(cost, nullptr);
  EXPECT_EQ(cost->groups().size(), 2U);
  auto d = cost->createData();
  cost->evaluate(x, u, *d);
  cost->computeGradients(x, u, *d);
  cost->computeHessians(x, u, *d);
  EXPECT_EQ(d->value_, 0.0);
  EXPECT_EQ(d->grad_.cwiseAbs().maxCoeff(), 0.0);
  EXPECT_EQ(d->hess_.cwiseAbs().maxCoeff(), 0.0);
}

}  // namespace
