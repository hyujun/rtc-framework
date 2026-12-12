// ClosedChainGravity (#1289): the loop-consistent gravity of a closed-chain
// group at a measured free-flyer root, on the g1_loco test model (the public
// G1 with a synthetic hand of the real hand's loop topology).
#include "closed_chain_gravity_oracle.hpp"
#include "integrated_bringup/support/closed_chain_gravity.hpp"
#include "rtc_urdf_bridge/rt_closed_chain_handle.hpp"
#include "shipped_catching_bringup_fixture.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/math/rpy.hpp>
#pragma GCC diagnostic pop

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace integrated_bringup {
namespace {

namespace fx = testfx;

constexpr double kTauTol = 1e-4;  // N·m, the hand-gravity oracle tolerance (hand_joint's)

class ClosedChainGravityTest : public ::testing::Test {
 protected:
  void SetUp() override {
    builder_ = fx::ShippedModelBuilder("g1_loco");
    const auto actuated = builder_->GetActuatedModel();
    ASSERT_NE(actuated, nullptr) << "the test model has no closure";
    for (pinocchio::JointIndex j = 2; j < static_cast<pinocchio::JointIndex>(actuated->njoints);
         ++j) {
      inputs_.push_back(actuated->names[j]);
    }
    const auto body = builder_->GetTreeModel("g1");
    ASSERT_NE(body, nullptr);
    std::vector<std::string> body_names(body->names.begin(), body->names.end());
    const rtc_urdf_bridge::RtClosedChainHandle probe(
        builder_->GetFullModel(), builder_->GetConstraintModels(),
        builder_->GetClosureActuatedJointIds(), builder_->GetClosureReferenceConfig());
    for (const auto& name : probe.GetIndependentJointNames()) {
      if (std::find(body_names.begin(), body_names.end(), name) == body_names.end()) {
        hand_.push_back(name);
      } else {
        body_.push_back(name);
      }
    }
    ASSERT_FALSE(hand_.empty());
    ASSERT_FALSE(body_.empty());
    // The joints' values: the seed, the hand bent off it, the body moved.
    const auto full = builder_->GetFullModel();
    const Eigen::VectorXd& seed = builder_->GetClosureReferenceConfig();
    for (const auto& name : inputs_) {
      q_[name] = seed[full->idx_qs[full->getJointId(name)]];
    }
    for (std::size_t k = 0; k < hand_.size(); ++k) {
      q_[hand_[k]] += 0.04 * static_cast<double>(k % 3 + 1);
    }
    for (std::size_t k = 0; k < body_.size(); ++k) {
      q_[body_[k]] += (k % 2 == 0 ? 0.2 : -0.15);
    }
  }

  void Configure(ClosedChainGravity& g) const {
    g.Configure(builder_->GetFullModel(), builder_->GetConstraintModels(),
                builder_->GetClosureActuatedJointIds(), builder_->GetClosureReferenceConfig(),
                inputs_, {hand_});
  }

  static fx::RootPose Root(double roll, double pitch, double yaw, double x, double y, double z) {
    const Eigen::Quaterniond quat(pinocchio::rpy::rpyToMatrix(roll, pitch, yaw));
    return {x, y, z, quat.x(), quat.y(), quat.z(), quat.w()};
  }

  [[nodiscard]] std::vector<double> Input(const fx::RootPose& root) const {
    std::vector<double> q(root.begin(), root.end());
    for (const auto& name : inputs_) {
      q.push_back(q_.at(name));
    }
    return q;
  }

  // Evaluate until the projection has walked in and converged; returns the
  // last status.
  static ClosedChainGravity::Status Settle(ClosedChainGravity& g, const std::vector<double>& q,
                                           std::uint32_t refresh = 1U) {
    ClosedChainGravity::Status st;
    for (int i = 0; i < 200; ++i) {
      st = g.Evaluate(q, refresh);
    }
    return st;
  }

  [[nodiscard]] std::vector<double> Copy(const ClosedChainGravity& g) const {
    const auto s = g.Gravity(0);
    return {s.begin(), s.end()};
  }

  std::shared_ptr<rtc_urdf_bridge::PinocchioModelBuilder> builder_;
  std::vector<std::string> inputs_;  // the actuated model's joints after the root
  std::vector<std::string> body_;    // independent joints off the hand
  std::vector<std::string> hand_;    // the reported group
  std::map<std::string, double> q_;
};

double MaxAbsDiff(const std::vector<double>& a, const std::vector<double>& b) {
  double m = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    m = std::max(m, std::abs(a[i] - b[i]));
  }
  return m;
}

// The contract: at a tilted, translated root with the body moved, the group's
// gravity is ∂V/∂q_a of the loop-consistent configuration — the oracle's.
TEST_F(ClosedChainGravityTest, ATiltedRootGivesThePotentialGradient) {
  ClosedChainGravity g;
  Configure(g);
  const auto root = Root(0.35, -0.25, 1.1, 0.3, -0.2, 0.8);
  const auto st = Settle(g, Input(root));
  ASSERT_TRUE(st.fresh) << "held " << st.held << " singular " << st.singular;
  const auto oracle = fx::GravityByPotentialGradient(*builder_, root, q_, hand_);
  const auto got = g.Gravity(0);
  ASSERT_EQ(got.size(), hand_.size());
  double largest = 0.0;
  for (std::size_t k = 0; k < hand_.size(); ++k) {
    EXPECT_NEAR(got[k], oracle.at(hand_[k]), kTauTol) << hand_[k];
    largest = std::max(largest, std::abs(got[k]));
  }
  EXPECT_GT(largest, 10.0 * kTauTol) << "a gravity this small cannot tell the cases apart";
}

// The root enters: the same joints under an upright root give another torque —
// the reason the handle's own reduced gravity (root at the seed) is not used.
TEST_F(ClosedChainGravityTest, TheRootTiltChangesTheGravity) {
  ClosedChainGravity g;
  Configure(g);
  ASSERT_TRUE(Settle(g, Input(Root(0, 0, 0, 0, 0, 0))).fresh);
  const auto upright = Copy(g);
  ASSERT_TRUE(Settle(g, Input(Root(0.35, -0.25, 0, 0, 0, 0))).fresh);
  EXPECT_GT(MaxAbsDiff(upright, Copy(g)), 10.0 * kTauTol);
}

// Yaw and translation leave gravity alone (it is along world z).
TEST_F(ClosedChainGravityTest, YawAndTranslationDoNotChangeIt) {
  ClosedChainGravity g;
  Configure(g);
  ASSERT_TRUE(Settle(g, Input(Root(0.2, 0.1, 0.0, 0, 0, 0))).fresh);
  const auto a = Copy(g);
  ASSERT_TRUE(Settle(g, Input(Root(0.2, 0.1, 0.0, 1.5, -2.0, 0.4))).fresh);
  EXPECT_LT(MaxAbsDiff(a, Copy(g)), 1e-9);
}

// With the root at the identity (the handle's own seed root) the result is the
// handle's reduced gravity G_aᵀ g — two routes to the same number.
TEST_F(ClosedChainGravityTest, AnUprightRootMatchesTheHandlesReducedGravity) {
  ClosedChainGravity g;
  Configure(g);
  const auto identity = Root(0, 0, 0, 0, 0, 0);
  ASSERT_TRUE(Settle(g, Input(identity)).fresh);

  rtc_urdf_bridge::RtClosedChainHandle handle(
      builder_->GetFullModel(), builder_->GetConstraintModels(),
      builder_->GetClosureActuatedJointIds(), builder_->GetClosureReferenceConfig());
  const auto indep = handle.GetIndependentJointNames();
  std::vector<double> q_a;
  q_a.reserve(indep.size());
  for (const auto& name : indep) {
    q_a.push_back(q_.at(name));
  }
  rtc_urdf_bridge::RtClosedChainHandle::Status st;
  for (int i = 0; i < 200; ++i) {
    st = handle.Update(q_a);
  }
  ASSERT_FALSE(st.held || st.singular);
  ASSERT_FALSE(handle.UpdateDynamics({}).held);
  const auto g_a = handle.GetGeneralizedGravity();
  const auto got = g.Gravity(0);
  for (std::size_t k = 0; k < hand_.size(); ++k) {
    const auto it = std::find(indep.begin(), indep.end(), hand_[k]);
    const auto col = static_cast<Eigen::Index>(it - indep.begin());
    EXPECT_NEAR(got[k], g_a[col], 1e-9) << hand_[k];
  }
}

// Before the first committed tick there is no gravity: a far hand walks in
// (held ticks) and the result stays zero until the projection commits.
TEST_F(ClosedChainGravityTest, NothingIsCommittedWhileTheProjectionWalksIn) {
  for (auto& name : hand_) {
    q_[name] += 0.3;  // well past one tick's seed increment
  }
  ClosedChainGravity g;
  Configure(g);
  const auto q = Input(Root(0, 0, 0, 0, 0, 0));
  const auto first = g.Evaluate(q, 1U);
  EXPECT_TRUE(first.held);
  EXPECT_FALSE(first.fresh);
  for (const double v : g.Gravity(0)) {
    EXPECT_EQ(v, 0.0);
  }
  EXPECT_TRUE(Settle(g, q).fresh);
}

// A group that is not refreshed keeps its place in the projection: its input
// may move (a stale hand's held value) without moving its gravity — while the
// root, which is not a group's, still does.
TEST_F(ClosedChainGravityTest, AGroupNotRefreshedKeepsItsPlace) {
  ClosedChainGravity g;
  Configure(g);
  const auto root = Root(0.1, 0.0, 0.0, 0, 0, 0);
  ASSERT_TRUE(Settle(g, Input(root)).fresh);
  const auto before = Copy(g);
  for (auto& name : hand_) {
    q_[name] += 0.1;
  }
  ASSERT_TRUE(Settle(g, Input(root), /*refresh=*/0U).fresh);
  EXPECT_LT(MaxAbsDiff(before, Copy(g)), 1e-12);
  ASSERT_TRUE(Settle(g, Input(root), 1U).fresh);
  EXPECT_GT(MaxAbsDiff(before, Copy(g)), 10.0 * kTauTol);
}

// A non-finite input commits nothing and keeps the last gravity.
TEST_F(ClosedChainGravityTest, ANonFiniteInputKeepsTheLastGravity) {
  ClosedChainGravity g;
  Configure(g);
  auto q = Input(Root(0, 0, 0, 0, 0, 0));
  ASSERT_TRUE(Settle(g, q).fresh);
  const auto before = Copy(g);
  q[7] = std::numeric_limits<double>::quiet_NaN();  // a body joint
  const auto st = g.Evaluate(q, 1U);
  EXPECT_FALSE(st.fresh);
  EXPECT_EQ(MaxAbsDiff(before, Copy(g)), 0.0);
  const auto shorter = g.Evaluate(std::span<const double>(q.data(), 7), 1U);
  EXPECT_FALSE(shorter.fresh);
  EXPECT_TRUE(shorter.held);
}

// Without loops the group's gravity is the model's, read at its velocity index.
TEST_F(ClosedChainGravityTest, WithoutLoopsItIsTheModelsGravity) {
  const auto actuated = builder_->GetActuatedModel();
  ClosedChainGravity g;
  g.Configure(actuated, {}, {}, Eigen::VectorXd{}, inputs_, {hand_});
  EXPECT_FALSE(g.has_loops());
  const auto root = Root(0.2, -0.1, 0.3, 0, 0, 0.7);
  const auto q = Input(root);
  ASSERT_TRUE(g.Evaluate(q, 1U).fresh);
  pinocchio::Data data(*actuated);
  const Eigen::Map<const Eigen::VectorXd> qe(q.data(), static_cast<Eigen::Index>(q.size()));
  const Eigen::VectorXd ref = pinocchio::computeGeneralizedGravity(*actuated, data, qe);
  const auto got = g.Gravity(0);
  for (std::size_t k = 0; k < hand_.size(); ++k) {
    EXPECT_NEAR(got[k], ref[actuated->idx_vs[actuated->getJointId(hand_[k])]], 1e-12);
  }
}

TEST_F(ClosedChainGravityTest, AWrongGroupIsRefused) {
  ClosedChainGravity g;
  auto configure = [&](const std::vector<std::vector<std::string>>& groups) {
    g.Configure(builder_->GetFullModel(), builder_->GetConstraintModels(),
                builder_->GetClosureActuatedJointIds(), builder_->GetClosureReferenceConfig(),
                inputs_, groups);
  };
  EXPECT_THROW(configure({{"no_such_joint"}}), std::invalid_argument);
  EXPECT_THROW(configure({{hand_[0]}, {hand_[0]}}), std::invalid_argument) << "reported twice";
  EXPECT_FALSE(g.configured()) << "a refusal leaves it unconfigured";
  EXPECT_TRUE(g.Gravity(0).empty());
}

}  // namespace
}  // namespace integrated_bringup
