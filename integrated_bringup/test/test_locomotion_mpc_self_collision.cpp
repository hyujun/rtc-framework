// locomotion_controller.mpc.kinodynamic.constraints.self_collision (g1_loco): the shipped section,
// through the controller's path helper, on the walking MPC's model (loco::BuildBodyModel, hands
// locked). Every listed group binds with exactly the spec's pair count; the arm, leg and foot
// groups ship on (#1312, #1329, #1332), and the OCP then carries the
// "self_collision" cost on every stage, none with all groups off. At reference.q_default no pair is
// in contact and arm_leg / leg_leg are clear of their bands (each alone costs exactly zero);
// arm_torso's delta reaches into the posture (#1312), so the shipped cost there is finite,
// non-negative and pushes the pairs apart. With the hip rolls turned in, leg_leg alone costs and
// pushes the legs apart. foot_foot is the barrier on the distance of the two foot
// capsules, computed here from the model, and zero in full stance (#1332, #1343). Skips without the
// g1_loco test model. No ROS node.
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
  ASSERT_EQ(sc.groups.size(), 4U);  // arm_torso, arm_leg, leg_leg, foot_foot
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
    EXPECT_TRUE(g.enabled) << g.name;
    // The feet land inside their band: acting in full stance would push the planted feet apart.
    EXPECT_EQ(g.activation, g.name == "foot_foot" ? mpc::CapsuleBarrierActivation::kContactReleased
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

// The distance between the segments [a0, a1] and [b0, b1]: its square is convex in the two
// parameters, so the least is the free minimum where that is on both segments, else an end of one
// against the other.
double SegmentDistance(const Eigen::Vector3d& a0, const Eigen::Vector3d& a1,
                       const Eigen::Vector3d& b0, const Eigen::Vector3d& b1) {
  const auto to_segment = [](const Eigen::Vector3d& p, const Eigen::Vector3d& s0,
                             const Eigen::Vector3d& s1) {
    const Eigen::Vector3d d = s1 - s0;
    const double t = std::clamp((p - s0).dot(d) / d.squaredNorm(), 0.0, 1.0);
    return (p - s0 - t * d).norm();
  };
  double best = std::min({to_segment(a0, b0, b1), to_segment(a1, b0, b1), to_segment(b0, a0, a1),
                          to_segment(b1, a0, a1)});
  Eigen::Matrix<double, 3, 2> A;
  A << (a1 - a0), (b0 - b1);
  const Eigen::Vector2d st = A.colPivHouseholderQr().solve(b0 - a0);
  if (st.minCoeff() >= 0.0 && st.maxCoeff() <= 1.0) {
    best = std::min(best, (a0 + st[0] * (a1 - a0) - b0 - st[1] * (b1 - b0)).norm());
  }
  return best;
}

// The shipped foot group against what it stands for: B(h) on the two foot capsules,
// h = the distance of their axes - r_a - r_b, placed by the model here, and its central
// differences.
TEST_F(LocomotionMpcSelfCollision, TheFootGroupIsTheBarrierOnTheCapsuleDistance) {
  const mpc::KinodynamicOCPConfig cfg =
      Load(WithGroups([](const std::string& name) { return name == "foot_foot"; }));
  const mpc::SelfCollisionConfig& sc = cfg.constraints.self_collision;
  const auto feet = std::find_if(sc.groups.begin(), sc.groups.end(),
                                 [](const auto& g) { return g.name == "foot_foot"; });
  ASSERT_NE(feet, sc.groups.end());
  const auto ocp = BuildOcp(cfg, handler_);
  ASSERT_NE(ocp, nullptr);
  auto& stage = *ocp->problem().stages_.front();
  const auto* cost =
      stage.getCost<aligator::CostStackTpl<double>>()->getComponent<mpc::CapsuleBarrierCost>(
          std::string(mpc::KinodynamicOCP::kSelfCollisionReleasedCostKey));
  ASSERT_NE(cost, nullptr);
  auto data = cost->createData();

  // The pair by name from the bound workspace; the placements from the model.
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = false;
  opt.pair_groups = {"foot_foot"};
  rub::CapsuleWorkspace ws;
  ASSERT_EQ(ws.Bind(sc.capsules, *model_, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  ASSERT_EQ(ws.NumSelfPairs(), 1U);
  pinocchio::Data pd(*model_);
  const auto end = [&](std::size_t capsule, bool second) -> Eigen::Vector3d {
    const auto& c = sc.capsules->Spec().capsules[capsule];
    return pd.oMf[model_->getFrameId(c.link)].act(second ? c.p1 : c.p0);
  };
  double h_min = 0.0;
  const auto expected = [&](const Eigen::VectorXd& q) {
    pinocchio::framesForwardKinematics(*model_, pd, q);
    double v = 0.0;
    h_min = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < ws.NumSelfPairs(); ++i) {
      const rub::CapsulePairInfo& p = ws.Pair(i);
      const auto& shapes = sc.capsules->Spec().capsules;
      const double h = SegmentDistance(end(p.capsule_a, false), end(p.capsule_a, true),
                                       end(p.capsule_b, false), end(p.capsule_b, true)) -
                       shapes[p.capsule_a].radius - shapes[p.capsule_b].radius - feet->margin;
      h_min = std::min(h_min, h);
      v += feet->barrier.Value(h);
    }
    return v;
  };

  mpc::KinodynamicDynamics dyn;
  ASSERT_EQ(dyn.Init(handler_), mpc::KinodynamicError::kNoError);
  const Eigen::VectorXd u = Eigen::VectorXd::Zero(handler_.nu());
  const auto left = model_->idx_qs[model_->getJointId("left_hip_roll_joint")];
  const auto right = model_->idx_qs[model_->getJointId("right_hip_roll_joint")];
  std::mt19937 rng(1332);  // NOLINT(*-magic-numbers) — a fixed draw
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> inward(0.0, 0.25);
  int in_band = 0;
  int overlapping = 0;
  for (int n = 0; n < 300; ++n) {
    // Near, wide and far around the walking reference, the hips rolled in to bring the feet close.
    const double sigma = std::array<double, 3>{0.05, 0.15, 0.4}[static_cast<std::size_t>(n % 3)];
    Eigen::VectorXd dq(model_->nv);
    for (Eigen::Index i = 0; i < model_->nv; ++i) {
      dq[i] = sigma * normal(rng);
    }
    Eigen::VectorXd q = pinocchio::integrate(*model_, WalkingReference(), dq);
    const double roll = inward(rng);
    q[left] -= roll;
    q[right] += roll;
    Eigen::VectorXd x = Eigen::VectorXd::Zero(model_->nq + model_->nv);
    x.head(model_->nq) = q;
    const double want = expected(q);
    in_band += h_min < feet->barrier.delta ? 1 : 0;
    overlapping += h_min < 0.0 ? 1 : 0;
    for (std::uint32_t mode = 0; mode < dyn.n_modes(); ++mode) {
      ASSERT_TRUE(dyn.SetMode(*mpc::KinodynamicDynamics::OdeOf(stage), mode));
      cost->evaluate(x, u, *data);
      cost->computeGradients(x, u, *data);
      if (mode == dyn.n_modes() - 1U) {  // full stance
        ASSERT_EQ(data->value_, 0.0);
        ASSERT_EQ(data->grad_.cwiseAbs().maxCoeff(), 0.0);
        continue;
      }
      ASSERT_NEAR(data->value_, want, 1e-12 + 1e-9 * want) << "posture " << n << " mode " << mode;
    }
    // One direction per posture: the change of the sum along the unit tangent of the draw.
    ASSERT_TRUE(dyn.SetMode(*mpc::KinodynamicDynamics::OdeOf(stage), 0));
    cost->evaluate(x, u, *data);
    cost->computeGradients(x, u, *data);
    const Eigen::VectorXd dir = dq.normalized();
    constexpr double kStep = 1e-6;
    const double fd = (expected(pinocchio::integrate(*model_, q, kStep * dir)) -
                       expected(pinocchio::integrate(*model_, q, -kStep * dir))) /
                      (2.0 * kStep);
    const double slope = data->grad_.head(model_->nv).dot(dir);
    ASSERT_NEAR(slope, fd, 1e-6 + 1e-5 * std::abs(fd)) << "posture " << n;
  }
  // The comparison saw the barrier act, inside its band and in overlap.
  EXPECT_GE(in_band, 60);
  EXPECT_GE(overlapping, 20);
}

}  // namespace
