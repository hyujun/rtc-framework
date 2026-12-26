// locomotion_controller.mpc.kinodynamic.constraints.self_collision (g1_loco): the shipped section,
// through the controller's path helper, on the walking MPC's model (loco::BuildBodyModel, hands
// locked). Every listed group binds with exactly the spec's pair count; the arm and leg groups ship
// on (#1312, #1329), foot_foot and knee_knee off (#1332), and the OCP then carries the
// "self_collision" cost on every stage, none with all groups off. At reference.q_default no pair is
// in contact and arm_leg / leg_leg are clear of their bands (each alone costs exactly zero);
// arm_torso's delta reaches into the posture (#1312), so the shipped cost there is finite,
// non-negative and pushes the pairs apart. With the hip rolls turned in, leg_leg alone costs and
// pushes the legs apart. foot_foot + knee_knee on with `collision` off is the same cost as the
// shipped `collision`, alone and in the whole stage, in every contact mode
// (#1332). Skips without the g1_loco test model. No ROS
// node.
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "integrated_bringup/support/mpc_self_collision.hpp"
#include "rtc_controller_manager/controller_config_loader.hpp"
#include "rtc_mpc/dynamics/kinodynamic_dynamics.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/barrier_costs.hpp"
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
#include <aligator/core/stage-data.hpp>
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
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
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
  ASSERT_EQ(sc.groups.size(), 5U);  // arm_torso, arm_leg, leg_leg, foot_foot, knee_knee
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
    // The foot and knee groups are the sphere pairs of `collision`, which ships on (#1332).
    const bool sphere_pairs = g.name == "foot_foot" || g.name == "knee_knee";
    EXPECT_EQ(g.enabled, !sphere_pairs) << g.name;
    EXPECT_EQ(g.activation, sphere_pairs ? mpc::CapsuleBarrierActivation::kContactReleased
                                         : mpc::CapsuleBarrierActivation::kAlways)
        << g.name;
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
    // No pair in contact; arm_leg and leg_leg also clear of their bands (#1312).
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

  // At the reference posture: finite, non-negative, and a short step down the gradient moves the
  // closest pair apart (pushes, not pulls); inside arm_torso's band, so the gradient is non-zero.
  const auto d = at_reference(*shipped, shipped_cfg.constraints.self_collision
                                            .EnabledGroups(mpc::CapsuleBarrierActivation::kAlways)
                                            .size());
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
  // Both hip rolls turned towards the other leg until a leg_leg pair is inside the band, not in
  // contact.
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

// The largest entry of |a - b| over `rel` times the largest of |a| plus `floor`: ≤ 1 passes. The
// floor is for the edge of the band, where the cost goes to zero as a power of the distance.
template <typename A, typename B>
double Excess(const A& a, const B& b, double rel, double floor) {
  return (a - b).cwiseAbs().maxCoeff() / (rel * a.cwiseAbs().maxCoeff() + floor);
}

TEST_F(LocomotionMpcSelfCollision, TheFootAndKneeGroupsAreTheSameCostAsTheSpherePairs) {
  const mpc::KinodynamicOCPConfig spheres_cfg = Load(mpc_node_);
  ASSERT_TRUE(spheres_cfg.constraints.collision_enabled);
  YAML::Node moved = YAML::Clone(mpc_node_);
  YAML::Node constraints = moved["kinodynamic"]["constraints"];
  constraints["collision"]["enabled"] = false;
  constraints["self_collision"]["groups"]["foot_foot"]["enabled"] = true;
  constraints["self_collision"]["groups"]["knee_knee"]["enabled"] = true;
  const mpc::KinodynamicOCPConfig capsules_cfg = Load(moved);
  const auto spheres = BuildOcp(spheres_cfg, handler_);
  const auto capsules = BuildOcp(capsules_cfg, handler_);
  ASSERT_NE(spheres, nullptr);
  ASSERT_NE(capsules, nullptr);

  using Stack = aligator::CostStackTpl<double>;
  auto& stage_s = *spheres->problem().stages_.front();
  auto& stage_c = *capsules->problem().stages_.front();
  const auto* cost_s = stage_s.getCost<Stack>()->getComponent<mpc::CollisionBarrierCost>(
      std::string(mpc::KinodynamicOCP::kCollisionCostKey));
  const auto* cost_c = stage_c.getCost<Stack>()->getComponent<mpc::CapsuleBarrierCost>(
      std::string(mpc::KinodynamicOCP::kSelfCollisionReleasedCostKey));
  ASSERT_NE(cost_s, nullptr);
  ASSERT_NE(cost_c, nullptr);
  EXPECT_EQ(static_cast<std::size_t>(cost_c->n_pairs()),
            spheres_cfg.constraints.collision_pairs.size());
  const auto data_s = cost_s->createData();
  const auto data_c = cost_c->createData();
  const auto sdata_s = stage_s.createData();
  const auto sdata_c = stage_c.createData();
  auto& capsule_data = static_cast<mpc::CapsuleBarrierData&>(*data_c);
  const double delta = spheres_cfg.constraints.collision.delta;

  mpc::KinodynamicDynamics dyn;
  ASSERT_EQ(dyn.Init(handler_), mpc::KinodynamicError::kNoError);
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(handler_.nu());
  const auto left = model_->idx_qs[model_->getJointId("left_hip_roll_joint")];
  const auto right = model_->idx_qs[model_->getJointId("right_hip_roll_joint")];
  std::mt19937 rng(1332);  // NOLINT(*-magic-numbers) — a fixed draw
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> inward(0.0, 0.25);
  constexpr int kPostures = 1500;
  constexpr double kRel = 1e-9;
  int in_band = 0;
  int overlapping = 0;
  double worst_cost = 0.0;
  double worst_stage = 0.0;
  for (int n = 0; n < kPostures; ++n) {
    // Near, wide and far around the walking reference, the hips rolled in to bring the feet close.
    const double sigma = std::array<double, 3>{0.05, 0.15, 0.4}[static_cast<std::size_t>(n % 3)];
    Eigen::VectorXd dq(model_->nv);
    Eigen::VectorXd x(model_->nq + model_->nv);
    for (Eigen::Index i = 0; i < model_->nv; ++i) {
      dq[i] = sigma * normal(rng);
      x[model_->nq + i] = normal(rng);
    }
    Eigen::VectorXd q = pinocchio::integrate(*model_, WalkingReference(), dq);
    const double roll = inward(rng);
    q[left] -= roll;
    q[right] += roll;
    x.head(model_->nq) = q;
    for (std::uint32_t mode = 0; mode < dyn.n_modes(); ++mode) {
      ASSERT_TRUE(dyn.SetMode(*mpc::KinodynamicDynamics::OdeOf(stage_s), mode));
      ASSERT_TRUE(dyn.SetMode(*mpc::KinodynamicDynamics::OdeOf(stage_c), mode));
      const auto run = [&](const auto& cost, auto& data) {
        cost.evaluate(x, u, data);
        cost.computeGradients(x, u, data);
        cost.computeHessians(x, u, data);
      };
      run(*cost_s, *data_s);
      run(*cost_c, *data_c);
      ASSERT_TRUE(std::isfinite(data_c->value_));
      if (mode == dyn.n_modes() - 1U) {  // full stance: neither acts
        ASSERT_EQ(data_s->value_, 0.0);
        ASSERT_EQ(data_c->value_, 0.0);
        ASSERT_EQ(data_c->grad_.cwiseAbs().maxCoeff(), 0.0);
        ASSERT_EQ(data_c->hess_.cwiseAbs().maxCoeff(), 0.0);
      } else if (mode == 0) {  // the distances do not depend on the mode: count once
        const double h = *std::min_element(capsule_data.h.begin(), capsule_data.h.end());
        in_band += h < delta ? 1 : 0;
        overlapping += h < 0.0 ? 1 : 0;
        for (std::size_t p = 0; p < capsule_data.h.size(); ++p) {
          ASSERT_TRUE(capsule_data.workspace.PairValid(p)) << "posture " << n << " pair " << p;
        }
      }
      const auto excess = [](const auto& a, const auto& b) {
        const Eigen::Matrix<double, 1, 1> va(a.value_);
        const Eigen::Matrix<double, 1, 1> vb(b.value_);
        return std::max({Excess(va, vb, kRel, 1e-12), Excess(a.grad_, b.grad_, kRel, 1e-10),
                         Excess(a.hess_, b.hess_, kRel, 1e-9)});
      };
      const double e_cost = excess(*data_s, *data_c);
      ASSERT_LE(e_cost, 1.0) << "the cost alone, posture " << n << " mode " << mode;
      worst_cost = std::max(worst_cost, e_cost);
      const auto run_stage = [&](auto& stage, auto& data) {
        stage.evaluate(x, u, data);
        stage.computeFirstOrderDerivatives(x, u, data);
        stage.computeSecondOrderDerivatives(x, u, data);
      };
      run_stage(stage_s, *sdata_s);
      run_stage(stage_c, *sdata_c);
      const double e_stage = excess(*sdata_s->cost_data, *sdata_c->cost_data);
      ASSERT_LE(e_stage, 1.0) << "the whole stage, posture " << n << " mode " << mode;
      worst_stage = std::max(worst_stage, e_stage);
    }
  }
  std::printf(
      "[report] %d postures x %u modes: %d in the band, %d overlapping; worst difference / "
      "tolerance: cost %.2g, stage %.2g\n",
      kPostures, dyn.n_modes(), in_band, overlapping, worst_cost, worst_stage);
  // The comparison saw the barrier act, inside its band and in overlap.
  EXPECT_GE(in_band, 300);      // NOLINT(*-magic-numbers)
  EXPECT_GE(overlapping, 100);  // NOLINT(*-magic-numbers)
}

}  // namespace
