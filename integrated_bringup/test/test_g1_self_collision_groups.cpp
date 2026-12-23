// The pair groups of the shipped G1 capsule spec (config/g1_p1b/collision_capsules.yaml,
// `pair_groups:`) on the two models that read it: the walking stack's dynamics model
// (loco::BuildBodyModel — the hands locked, a free-flyer root; the WBC and the MPC both
// run on it) and the manipulation profile's segment model (fixed base). Every group binds
// on the walking model. On the manipulation model a group binds, alone and with the base
// pairs, unless one of its pairs has both links fixed to the base (the legs are fixed there:
// such a pair has no distance to plan and the workspace refuses it, kBothOnUniverse — #1329);
// on the walking model the groups bind without
// the base pairs (the walking consumers' option), the group ranges tile the self pairs,
// every group pair is apart at the shipped walking reference posture (reference.q_default),
// and ∇_v d passes the floating-base central-difference gate. Both models are the
// profiles' TEST models (robot_descriptions' G1 body, the synthetic p1b_surrogate hand),
// so the hand shapes sit on links the surrogate has too. Skips without the test models.
#include "capsule_fd_gate.hpp"
#include "g1_p1b_test_fixture.hpp"
#include "integrated_bringup/controllers/locomotion/humanoid_model_config.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"
#include "shipped_catching_bringup_fixture.hpp"

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <yaml-cpp/yaml.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace fx = integrated_bringup::testfx;
namespace loco = integrated_bringup::locomotion;
namespace rub = rtc_urdf_bridge;

constexpr const char* kLocoProfile = "g1_loco";

std::string ConfigDir() {
  return std::string(RTC_DEMO_SHARED_CONFIG_DIR);
}

std::shared_ptr<const rub::CapsuleModel> Spec() {
  return rub::CapsuleModel::LoadYaml(ConfigDir() + "/g1_p1b/collision_capsules.yaml");
}

std::vector<std::string> AllGroups(const rub::CapsuleModel& spec) {
  std::vector<std::string> names;
  for (std::size_t g = 0; g < spec.NumPairGroups(); ++g) {
    names.push_back(spec.PairGroupName(g));
  }
  return names;
}

// The walking stack's dynamics model, built the controller's way.
std::shared_ptr<const pinocchio::Model> WalkingModel() {
  const auto builder = fx::ShippedModelBuilder(kLocoProfile);
  const auto full = builder->GetActuatedModel();
  const auto tree = builder->GetTreeModel("g1");
  if (!full || !tree) {
    return nullptr;
  }
  return loco::BuildBodyModel(*full, *tree).reduced;
}

// reference.q_default on the walking model (free-flyer at identity).
Eigen::VectorXd WalkingReference(const pinocchio::Model& model) {
  const YAML::Node q_default = YAML::LoadFile(
      ConfigDir() + "/" + kLocoProfile +
      "/controllers/locomotion/reference.yaml")["locomotion_controller"]["reference"]["q_default"];
  Eigen::VectorXd q = pinocchio::neutral(model);
  for (const auto& kv : q_default) {
    const std::string name = kv.first.as<std::string>();
    if (!model.existJointName(name)) {
      continue;  // the hand: locked at neutral in this model
    }
    q[model.idx_qs[model.getJointId(name)]] = kv.second.as<double>();
  }
  return q;
}

// True when a pair of group `g` has both capsules on links fixed to the base of `model`
// (parent joint 0).
bool HasPairFixedToTheBase(const rub::CapsuleModel& spec, std::size_t g,
                           const pinocchio::Model& model) {
  const auto on_base = [&](std::size_t capsule) {
    const std::string& link = spec.Spec().capsules[capsule].link;
    return model.existFrame(link, pinocchio::BODY) &&
           model.frames[model.getFrameId(link, pinocchio::BODY)].parentJoint == 0;
  };
  for (std::size_t i = 0; i < spec.NumGroupPairs(g); ++i) {
    const auto [a, b] = spec.GroupPairIndices(g, i);
    if (on_base(a) && on_base(b)) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(G1SelfCollisionGroups, TheShippedSpecCarriesGroups) {
  const auto spec = Spec();
  EXPECT_GE(spec->NumPairGroups(), 1U);
  for (std::size_t g = 0; g < spec->NumPairGroups(); ++g) {
    EXPECT_GE(spec->NumGroupPairs(g), 1U) << spec->PairGroupName(g);
  }
}

TEST(G1SelfCollisionGroups, EveryGroupBindsOnTheWalkingModelWithoutTheBasePairs) {
  const auto model = WalkingModel();
  if (!model) {
    GTEST_SKIP() << "no g1_loco test model";
  }
  const auto spec = Spec();
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = false;
  opt.pair_groups = AllGroups(*spec);
  rub::CapsuleWorkspace ws;
  ASSERT_EQ(ws.Bind(spec, *model, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  EXPECT_EQ(ws.NumBasePairs(), 0U);
  EXPECT_EQ(ws.NumBallPairs(), 0U);
  // The group ranges tile [0, NumSelfPairs()) in spec order.
  std::size_t next = 0;
  for (std::size_t g = 0; g < spec->NumPairGroups(); ++g) {
    const auto r = ws.GroupRange(g);
    EXPECT_EQ(r.begin, next) << spec->PairGroupName(g);
    EXPECT_EQ(r.end - r.begin, spec->NumGroupPairs(g)) << spec->PairGroupName(g);
    next = r.end;
  }
  EXPECT_EQ(next, ws.NumSelfPairs());
  // Each group alone binds too (a consumer may enable one).
  for (const std::string& name : AllGroups(*spec)) {
    rub::CapsuleWorkspace one;
    rub::CapsuleWorkspace::BindOptions o;
    o.base_pairs = false;
    o.pair_groups = {name};
    EXPECT_EQ(one.Bind(spec, *model, o), rub::CapsuleBindStatus::kOk)
        << name << ": " << one.BindError();
  }
}

TEST(G1SelfCollisionGroups, EveryGroupWithAMovingPairBindsOnTheManipulationModel) {
  fx::G1CatchModels models = fx::LoadG1CatchModels();
  if (!models.segment.rig.arm.model) {
    GTEST_SKIP() << "no g1_p1b test model";
  }
  const pinocchio::Model& model = *models.segment.rig.arm.model;
  const auto spec = Spec();
  // A group one of whose pairs has both links fixed to the base cannot bind on this model.
  std::vector<std::string> movable;
  for (std::size_t g = 0; g < spec->NumPairGroups(); ++g) {
    const std::string& name = spec->PairGroupName(g);
    if (!HasPairFixedToTheBase(*spec, g, model)) {
      movable.push_back(name);
      continue;
    }
    rub::CapsuleWorkspace fixed;
    rub::CapsuleWorkspace::BindOptions o;
    o.base_pairs = false;
    o.pair_groups = {name};
    EXPECT_EQ(fixed.Bind(spec, model, o), rub::CapsuleBindStatus::kBothOnUniverse) << name;
  }
  ASSERT_FALSE(movable.empty());
  // Groups on top of the shipped consumers' options (base pairs and the ball).
  rub::CapsuleWorkspace with_base;
  rub::CapsuleWorkspace::BindOptions opt;
  opt.with_ball = true;
  opt.catch_frame = models.segment.rig.arm.frame;
  opt.pair_groups = movable;
  ASSERT_EQ(with_base.Bind(spec, model, opt), rub::CapsuleBindStatus::kOk) << with_base.BindError();
  EXPECT_EQ(with_base.NumBasePairs(), spec->NumPairs());
  // The groups alone.
  rub::CapsuleWorkspace groups_only;
  rub::CapsuleWorkspace::BindOptions o;
  o.base_pairs = false;
  o.pair_groups = movable;
  ASSERT_EQ(groups_only.Bind(spec, model, o), rub::CapsuleBindStatus::kOk)
      << groups_only.BindError();
}

TEST(G1SelfCollisionGroups, EveryGroupPairIsApartAtTheWalkingReferencePosture) {
  const auto model = WalkingModel();
  if (!model) {
    GTEST_SKIP() << "no g1_loco test model";
  }
  const auto spec = Spec();
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = false;
  opt.pair_groups = AllGroups(*spec);
  rub::CapsuleWorkspace ws;
  ASSERT_EQ(ws.Bind(spec, *model, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  pinocchio::Data data(*model);
  const Eigen::VectorXd q = WalkingReference(*model);
  pinocchio::computeJointJacobians(*model, data, q);
  ASSERT_TRUE(ws.UpdatePlacements(*model, data));
  EXPECT_EQ(ws.EvaluateDistances(), 0U) << "no invalid pair at the reference posture";
  for (std::size_t i = 0; i < ws.NumSelfPairs(); ++i) {
    const rub::CapsulePairInfo& p = ws.Pair(i);
    EXPECT_GT(ws.Distance(i), 0.0) << spec->Spec().capsules[p.capsule_a].name << " - "
                                   << spec->Spec().capsules[p.capsule_b].name;
  }
}

TEST(G1SelfCollisionGroups, TheGroupGradientsPassTheFloatingBaseGate) {
  const auto model = WalkingModel();
  if (!model) {
    GTEST_SKIP() << "no g1_loco test model";
  }
  const auto spec = Spec();
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = false;
  opt.pair_groups = AllGroups(*spec);
  rub::CapsuleWorkspace ws;
  ASSERT_EQ(ws.Bind(spec, *model, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  pinocchio::Data data(*model);
  rtc::test::FloatingFdOptions fopt;
  fopt.fd.seed = 1312;    // NOLINT(cppcoreguidelines-avoid-magic-numbers) — a fixed draw
  fopt.fd.samples = 300;  // NOLINT(cppcoreguidelines-avoid-magic-numbers)
  const rtc::test::CapsuleFdStats st =
      rtc::test::CheckFloatingBaseGradientsAgainstFd(*model, data, *spec, ws, fopt);
  rtc::test::PrintCapsuleFdStats("walking model, groups", st);
  // The gate's own EXPECTs judge every compared pair; this pins that it compared enough.
  EXPECT_GE(st.separated, 300) << "too few separated samples";  // NOLINT(*-magic-numbers)
}
