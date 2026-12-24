// locomotion_controller.mpc.kinodynamic.constraints.self_collision (g1_loco): the shipped
// section, through the path helper the controller uses (integrated_bringup/support/
// mpc_self_collision.hpp), on the walking MPC's model — the dynamics model the controller builds
// (loco::BuildBodyModel, the hands locked). Every listed group binds with exactly the spec's pair
// count. The section ships with every group on (#1312, #1329) and the OCP then carries the
// "self_collision" cost on every stage; with every group off it carries none. At the walking
// reference posture (reference.q_default) no pair is in contact (each is 5 mm beyond its margin)
// and arm_leg and leg_leg are clear of their bands, so each alone costs exactly zero there;
// arm_torso's shipped delta reaches into the reference posture (#1312 decision), so the shipped
// cost there is finite, not negative, and its gradient pushes the pairs apart. With the hip rolls
// turned in until a leg_leg pair is inside its band, leg_leg alone costs and its gradient pushes
// the legs apart. Skips without the g1_loco test model. No ROS node.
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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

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

  // The shipped section with each listed group switched on iff `on(name)`.
  template <typename On>
  YAML::Node WithGroups(On on) const {
    YAML::Node n = YAML::Clone(mpc_node_);
    for (auto kv : n["kinodynamic"]["constraints"]["self_collision"]["groups"]) {
      kv.second["enabled"] = on(kv.first.as<std::string>());
    }
    return n;
  }

  // The smallest signed distance over the pairs of `groups` (every listed group if empty) at `q`.
  double MinGroupDistance(const mpc::SelfCollisionConfig& sc, const Eigen::VectorXd& q,
                          const std::vector<std::string>& groups = {}) const {
    rub::CapsuleWorkspace::BindOptions opt;
    opt.base_pairs = false;
    for (const auto& g : sc.groups) {
      if (groups.empty() || std::find(groups.begin(), groups.end(), g.name) != groups.end()) {
        opt.pair_groups.push_back(g.name);
      }
    }
    rub::CapsuleWorkspace ws;
    EXPECT_EQ(ws.Bind(sc.capsules, *model_, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
    pinocchio::Data data(*model_);
    pinocchio::computeJointJacobians(*model_, data, q);
    EXPECT_TRUE(ws.UpdatePlacements(*model_, data));
    EXPECT_EQ(ws.EvaluateDistances(), 0U);
    double d = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < ws.NumSelfPairs(); ++i) {
      d = std::min(d, ws.Distance(i));
    }
    return d;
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
  ASSERT_EQ(sc.groups.size(), 3U);  // arm_torso, arm_leg, leg_leg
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

TEST_F(LocomotionMpcSelfCollision, TheShippedGroupsAreOnAndTheReferencePostureIsOutOfContact) {
  const mpc::KinodynamicOCPConfig cfg = Load(mpc_node_);
  const mpc::SelfCollisionConfig& sc = cfg.constraints.self_collision;
  ASSERT_NE(sc.capsules, nullptr);
  EXPECT_TRUE(sc.any_enabled);
  for (const mpc::SelfCollisionGroupConfig& g : sc.groups) {
    EXPECT_TRUE(g.enabled) << g.name << ": every group ships on (#1312, #1329)";
  }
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
    // No pair in contact; arm_leg and leg_leg also clear of their bands (arm_torso's delta
    // reaches in, #1312).
    const double want = g.margin + kClearance + (g.name == "arm_torso" ? 0.0 : g.barrier.delta);
    for (std::size_t i = range.begin; i < range.end; ++i) {
      const rub::CapsulePairInfo& p = ws.Pair(i);
      EXPECT_GE(ws.Distance(i), want)
          << g.name << ": " << sc.capsules->Spec().capsules[p.capsule_a].name << " - "
          << sc.capsules->Spec().capsules[p.capsule_b].name;
    }
  }
}

TEST_F(LocomotionMpcSelfCollision, TheCostIsInEveryStageWhenShippedAndInNoneWithEveryGroupOff) {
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
  // The self-collision cost of the first stage of `ocp`, at the reference posture at rest.
  const Eigen::VectorXd q = WalkingReference();
  Eigen::VectorXd x = Eigen::VectorXd::Zero(model_->nq + model_->nv);
  x.head(model_->nq) = q;
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(handler_.nu());
  const auto at_reference = [&](mpc::KinodynamicOCP& ocp, std::size_t groups) {
    auto& stage = *ocp.problem().stages_.front();
    auto* stack = stage.getCost<aligator::CostStackTpl<double>>();
    EXPECT_NE(stack, nullptr);
    const auto* cost =
        stack == nullptr ? nullptr : stack->getComponent<mpc::CapsuleBarrierCost>(key);
    EXPECT_NE(cost, nullptr);
    if (cost == nullptr) {
      return std::shared_ptr<aligator::CostDataAbstractTpl<double>>{};
    }
    EXPECT_EQ(cost->groups().size(), groups);
    auto d = cost->createData();
    cost->evaluate(x, u, *d);
    cost->computeGradients(x, u, *d);
    cost->computeHessians(x, u, *d);
    return d;
  };

  const mpc::KinodynamicOCPConfig shipped_cfg = Load(mpc_node_);
  ASSERT_TRUE(shipped_cfg.constraints.self_collision.any_enabled);
  const auto shipped = BuildOcp(shipped_cfg, handler_);
  ASSERT_NE(shipped, nullptr);
  EXPECT_EQ(has_cost(*shipped), shipped->problem().stages_.size());

  const auto off = BuildOcp(Load(WithGroups([](const std::string&) { return false; })), handler_);
  ASSERT_NE(off, nullptr);
  EXPECT_EQ(has_cost(*off), 0U) << "every group off adds no cost";

  // The shipped cost at the reference posture: finite, not negative, and a short step down its
  // gradient moves the closest pair apart (the barrier pushes, not pulls). The reference posture
  // is inside arm_torso's band (mpc.yaml says so), so the gradient is not zero there.
  const auto d = at_reference(*shipped, shipped_cfg.constraints.self_collision.groups.size());
  ASSERT_NE(d, nullptr);
  EXPECT_TRUE(std::isfinite(d->value_));
  EXPECT_GE(d->value_, 0.0);
  EXPECT_TRUE(d->grad_.allFinite());
  EXPECT_TRUE(d->hess_.allFinite());
  const auto& sc = shipped_cfg.constraints.self_collision;
  const auto torso = std::find_if(sc.groups.begin(), sc.groups.end(),
                                  [](const auto& g) { return g.name == "arm_torso"; });
  ASSERT_NE(torso, sc.groups.end());
  EXPECT_LT(MinGroupDistance(sc, q, {"arm_torso"}), torso->margin + torso->barrier.delta)
      << "the reference posture is inside arm_torso's band";
  const Eigen::VectorXd g_q = d->grad_.head(model_->nv);  // the configuration tangent
  ASSERT_GT(g_q.norm(), 0.0);
  // 1e-3 along the unit tangent direction: well inside the band's reach, far from its edge.
  const Eigen::VectorXd q_step = pinocchio::integrate(*model_, q, (-1e-3 / g_q.norm()) * g_q);
  EXPECT_GT(MinGroupDistance(sc, q_step), MinGroupDistance(sc, q));

  // arm_leg alone, and leg_leg alone, are clear of their bands there: exactly zero.
  for (const std::string only : {"arm_leg", "leg_leg"}) {
    const mpc::KinodynamicOCPConfig one_cfg =
        Load(WithGroups([&only](const std::string& name) { return name == only; }));
    const auto one = BuildOcp(one_cfg, handler_);
    ASSERT_NE(one, nullptr) << only;
    const auto dl = at_reference(*one, 1U);
    ASSERT_NE(dl, nullptr) << only;
    EXPECT_EQ(dl->value_, 0.0) << only;
    EXPECT_EQ(dl->grad_.cwiseAbs().maxCoeff(), 0.0) << only;
    EXPECT_EQ(dl->hess_.cwiseAbs().maxCoeff(), 0.0) << only;
  }
}

TEST_F(LocomotionMpcSelfCollision, LegLegCostsAndPushesApartWhereTheLegsCloseIn) {
  // The reference posture with both hip rolls turned the same amount towards the other leg, as
  // far as it takes to bring a leg_leg pair inside the band but not into contact.
  const mpc::KinodynamicOCPConfig cfg =
      Load(WithGroups([](const std::string& name) { return name == "leg_leg"; }));
  const mpc::SelfCollisionConfig& sc = cfg.constraints.self_collision;
  const auto legs = std::find_if(sc.groups.begin(), sc.groups.end(),
                                 [](const auto& g) { return g.name == "leg_leg"; });
  ASSERT_NE(legs, sc.groups.end());
  const double band = legs->margin + legs->barrier.delta;
  ASSERT_TRUE(model_->existJointName("left_hip_roll_joint"));
  ASSERT_TRUE(model_->existJointName("right_hip_roll_joint"));
  const auto left = model_->idx_qs[model_->getJointId("left_hip_roll_joint")];
  const auto right = model_->idx_qs[model_->getJointId("right_hip_roll_joint")];
  Eigen::VectorXd q = WalkingReference();
  bool found = false;
  for (const double sign : {1.0, -1.0}) {
    for (double a = 0.01; a <= 0.6 && !found; a += 0.01) {
      Eigen::VectorXd trial = WalkingReference();
      trial[left] -= sign * a;
      trial[right] += sign * a;
      const double d = MinGroupDistance(sc, trial, {"leg_leg"});
      if (d < legs->margin) {
        break;  // stepped over the band
      }
      if (d < band - 0.005) {
        q = trial;
        found = true;
      }
    }
    if (found) {
      break;
    }
  }
  ASSERT_TRUE(found) << "no hip roll brings a leg_leg pair inside its band";

  const auto ocp = BuildOcp(cfg, handler_);
  ASSERT_NE(ocp, nullptr);
  auto* stack = ocp->problem().stages_.front()->getCost<aligator::CostStackTpl<double>>();
  ASSERT_NE(stack, nullptr);
  const auto* cost = stack->getComponent<mpc::CapsuleBarrierCost>(
      std::string(mpc::KinodynamicOCP::kSelfCollisionCostKey));
  ASSERT_NE(cost, nullptr);
  Eigen::VectorXd x = Eigen::VectorXd::Zero(model_->nq + model_->nv);
  x.head(model_->nq) = q;
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(handler_.nu());
  auto d = cost->createData();
  cost->evaluate(x, u, *d);
  cost->computeGradients(x, u, *d);
  EXPECT_GT(d->value_, 0.0);
  const Eigen::VectorXd g_q = d->grad_.head(model_->nv);
  ASSERT_GT(g_q.norm(), 0.0);
  const Eigen::VectorXd q_step = pinocchio::integrate(*model_, q, (-1e-3 / g_q.norm()) * g_q);
  EXPECT_GT(MinGroupDistance(sc, q_step, {"leg_leg"}), MinGroupDistance(sc, q, {"leg_leg"}));
}

}  // namespace
