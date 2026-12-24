// Soft contact axes (#1300 A): ContactConstraint `soft_axes` + ContactSoftTask
// on the public G1 locomotion rig (loco_wbc_fixture.hpp). The axis mask poses
// one target either as an equality row or as a cost: all-hard is today's QP
// bit for bit, a soft axis writes 0 = 0 and the task carries the same target,
// and the soft solution approaches the hard one as the weight grows.
#include "loco_wbc_fixture.hpp"
#include "rtc_tsid/formulation/task_factory.hpp"
#include "rtc_tsid/formulation/wqp_formulation.hpp"
#include "rtc_tsid/tasks/contact_soft_task.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace rtc::tsid {
namespace {

using namespace rtc::tsid::test;  // NOLINT — the shared rig

YAML::Node WithSoftAxes(const std::vector<int>& axes, double weight) {
  YAML::Node n = YAML::Load(kLocoWbq);
  YAML::Node mask(YAML::NodeType::Sequence);
  for (const int a : axes) {
    mask.push_back(a);
  }
  n["constraints"]["contact"]["soft_axes"] = mask;
  if (weight > 0.0) {
    n["tasks"]["contact_soft"]["weight"] = weight;
  }
  return n;
}

// Roll and pitch soft, yaw hard: yaw has no restoring gain and the friction
// cone holds its moment at zero, so a soft yaw row would let the QP spin the
// foot to buy torso yaw.
const std::vector<int> kRotation = {0, 0, 0, 1, 1, 0};

int JointV(const pinocchio::Model& m, const char* name) {
  return m.joints[m.getJointId(name)].idx_v();
}

int JointQ(const pinocchio::Model& m, const char* name) {
  return m.joints[m.getJointId(name)].idx_q();
}

bool SameBits(const Eigen::VectorXd& x, const Eigen::VectorXd& y) {
  return x.size() == y.size() &&
         std::memcmp(x.data(), y.data(), sizeof(double) * static_cast<std::size_t>(x.size())) == 0;
}

// Two solves: the first latches the anchors at q_stand, the second is taken
// with the left ankle rolled by `roll` and the right ankle rolling at `w`
// (rad/s), so the rotational targets are not zero.
const CommandOutput& SolveDisturbed(LocoRig& r, double roll, double w) {
  const pinocchio::Model& m = *r.model;
  const Eigen::VectorXd q0 = QStand(m);
  Eigen::VectorXd v = Eigen::VectorXd::Zero(m.nv);
  r.Set(q0, v);
  r.WeightOn({0, 1});
  (void)r.Solve();
  Eigen::VectorXd q = q0;
  q(JointQ(m, "left_ankle_roll_joint")) += roll;
  v(JointV(m, "right_ankle_roll_joint")) = w;
  r.Set(q, v);
  r.ref.q_des = q0;
  return r.Solve();
}

TEST(ContactSoft, AnAllHardMaskIsTodaysQpBitForBit) {
  LocoRig plain;
  LocoRig explicit_hard(WithSoftAxes({0, 0, 0, 0, 0, 0}, 0.0));
  EXPECT_FALSE(explicit_hard.b.ContactRows()->HasSoftAxes());
  EXPECT_EQ(explicit_hard.b.ContactSoft(), nullptr);
  for (const double roll : {0.0, 0.03, -0.05}) {
    const CommandOutput& a = SolveDisturbed(plain, roll, 0.4);
    const CommandOutput& b = SolveDisturbed(explicit_hard, roll, 0.4);
    ASSERT_TRUE(a.tau_valid);
    ASSERT_TRUE(b.tau_valid);
    EXPECT_TRUE(SameBits(a.a_opt, b.a_opt));
    EXPECT_TRUE(SameBits(a.lambda_opt, b.lambda_opt));
    EXPECT_TRUE(SameBits(a.tau, b.tau));
  }
}

TEST(ContactSoft, ASoftAxisLeavesAZeroRowAndTheTaskCarriesTheSameTarget) {
  LocoRig hard;
  LocoRig soft(WithSoftAxes(kRotation, 1.0e3));
  ASSERT_NE(soft.b.ContactSoft(), nullptr);
  (void)SolveDisturbed(hard, 0.04, 0.5);
  (void)SolveDisturbed(soft, 0.04, 0.5);

  const int n_vars = hard.info.nv + hard.b.Contacts().max_contact_vars;
  const int rows = hard.b.Contacts().max_contact_vars;
  Eigen::MatrixXd Ah = Eigen::MatrixXd::Zero(rows, n_vars);
  Eigen::VectorXd bh = Eigen::VectorXd::Zero(rows);
  Eigen::MatrixXd As = Ah;
  Eigen::VectorXd bs = bh;
  hard.b.ContactRows()->ComputeEquality(hard.cache, hard.contacts, hard.info, n_vars, Ah, bh);
  soft.b.ContactRows()->ComputeEquality(soft.cache, soft.contacts, soft.info, n_vars, As, bs);

  ContactSoftTask& task = *soft.b.ContactSoft();
  task.UpdateResidualDim(soft.contacts);
  ASSERT_EQ(task.ResidualDim(), 4);  // two feet × roll, pitch
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(4, n_vars);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(4);
  task.ComputeResidual(soft.cache, soft.ref, soft.contacts, n_vars, J, r);

  int t = 0;
  for (int c = 0; c < 2; ++c) {
    for (int k = 0; k < 6; ++k) {
      const int row = 6 * c + k;
      if (kRotation[static_cast<std::size_t>(k)] == 0) {
        EXPECT_TRUE(SameBits(Ah.row(row).transpose(), As.row(row).transpose())) << row;
        EXPECT_EQ(bh(row), bs(row)) << row;
        continue;
      }
      EXPECT_EQ(As.row(row).lpNorm<Eigen::Infinity>(), 0.0) << row;
      EXPECT_EQ(bs(row), 0.0) << row;
      // The task row is the hard row and its right-hand side.
      EXPECT_TRUE(SameBits(J.row(t).transpose(), Ah.row(row).transpose())) << row;
      EXPECT_EQ(r(t), bh(row)) << row;
      ++t;
    }
  }
  // The rotational target is not zero here, so the check above is not vacuous.
  EXPECT_GT(soft.b.ContactRows()->TargetAcceleration(0).tail<3>().norm(), 1.0);
}

// axis_weights replaces `weight` per axis: the cost of a row is w_k · ‖row‖²,
// which the task poses as the plain row scaled by √(w_k / weight). The same
// weight on every axis is the QP without the key; a lighter roll axis gives
// that axis, and no other, up.
TEST(ContactSoft, AxisWeightsWeighEachSoftAxisOnItsOwn) {
  auto with_axes = [](const char* axis_weights) {
    YAML::Node n = WithSoftAxes(kRotation, 1.0e3);
    n["tasks"]["contact_soft"]["axis_weights"] = YAML::Load(axis_weights);
    return n;
  };
  LocoRig plain(WithSoftAxes(kRotation, 1.0e3));
  LocoRig same(with_axes("[1.0e3, 1.0e3, 1.0e3, 1.0e3, 1.0e3, 1.0e3]"));
  LocoRig roll(with_axes("[1.0e3, 1.0e3, 1.0e3, 10.0, 1.0e3, 1.0e3]"));
  const Eigen::VectorXd a_plain = SolveDisturbed(plain, 0.04, 0.5).a_opt;
  const Eigen::VectorXd a_same = SolveDisturbed(same, 0.04, 0.5).a_opt;
  (void)SolveDisturbed(roll, 0.04, 0.5);
  EXPECT_TRUE(SameBits(a_plain, a_same));

  const int n_vars = plain.info.nv + plain.b.Contacts().max_contact_vars;
  auto rows = [&](LocoRig& r, Eigen::MatrixXd& J, Eigen::VectorXd& res) {
    J = Eigen::MatrixXd::Zero(4, n_vars);
    res = Eigen::VectorXd::Zero(4);
    r.b.ContactSoft()->UpdateResidualDim(r.contacts);
    ASSERT_EQ(r.b.ContactSoft()->ResidualDim(), 4);
    r.b.ContactSoft()->ComputeResidual(r.cache, r.ref, r.contacts, n_vars, J, res);
  };
  Eigen::MatrixXd J_plain;
  Eigen::MatrixXd J_roll;
  Eigen::VectorXd r_plain;
  Eigen::VectorXd r_roll;
  rows(plain, J_plain, r_plain);
  rows(roll, J_roll, r_roll);
  EXPECT_EQ(roll.b.ContactSoft()->Weight(), 1.0e3);
  for (int t = 0; t < 4; ++t) {  // per foot: roll, pitch
    const double scale = (t % 2 == 0) ? std::sqrt(10.0 / 1.0e3) : 1.0;
    EXPECT_TRUE(J_roll.row(t).isApprox(scale * J_plain.row(t), 1e-14)) << t;
    EXPECT_NEAR(r_roll(t), scale * r_plain(t), 1e-12 * (1.0 + std::abs(r_plain(t)))) << t;
  }
  EXPECT_GT(std::abs(r_plain(0)), 1.0);  // the rolled ankle's target is not zero

  auto refused = [&](const char* axis_weights) {
    EXPECT_THROW(LocoRig{with_axes(axis_weights)}, std::invalid_argument) << axis_weights;
  };
  refused("[1.0e3, 1.0e3, 1.0e3, 10.0, 1.0e3]");        // five values
  refused("[1.0e3, 1.0e3, 1.0e3, 0.0, 1.0e3, 1.0e3]");  // not > 0
  refused("[1.0e3, 1.0e3, 1.0e3, .nan, 1.0e3, 1.0e3]");
  refused("10.0");
  // Every value is finite and > 0; the row scale √(w_k / weight) is not.
  auto extreme = [&](double weight, const char* axis_weights) {
    YAML::Node n = with_axes(axis_weights);
    n["tasks"]["contact_soft"]["weight"] = weight;
    EXPECT_THROW(LocoRig{n}, std::invalid_argument) << axis_weights;
  };
  extreme(1.0e-200, "[1.0, 1.0, 1.0, 1.0e200, 1.0, 1.0]");  // overflow: inf
  extreme(1.0e200, "[1.0, 1.0, 1.0, 1.0e-200, 1.0, 1.0]");  // underflow: 0

  // SetWeight after Init (a phase preset): the cost of an axis is still its
  // axis weight — Weight() · scale² = w_k — and a weight that has no scale
  // (0 switches the cost off) leaves the plain rows, never inf or NaN.
  ContactSoftTask& task = *roll.b.ContactSoft();
  task.SetWeight(100.0);
  rows(roll, J_roll, r_roll);
  for (int t = 0; t < 4; ++t) {
    const double w_k = (t % 2 == 0) ? 10.0 : 1.0e3;
    const double scale = std::sqrt(w_k / 100.0);
    EXPECT_TRUE(J_roll.row(t).isApprox(scale * J_plain.row(t), 1e-14)) << t;
    EXPECT_NEAR(r_roll(t), scale * r_plain(t), 1e-12 * (1.0 + std::abs(r_plain(t)))) << t;
  }
  task.SetWeight(0.0);
  rows(roll, J_roll, r_roll);
  EXPECT_TRUE(J_roll.allFinite());
  EXPECT_TRUE(SameBits(r_roll, r_plain));
  task.SetWeight(1.0e3);
  rows(roll, J_roll, r_roll);
  EXPECT_NEAR(r_roll(0), std::sqrt(10.0 / 1.0e3) * r_plain(0),
              1e-12 * (1.0 + std::abs(r_plain(0))));
}

// For exact minimisers the soft rows' residual cannot grow with the weight;
// the distance to the hard solution need not shrink monotonically, but it
// vanishes in the limit (the hard QP is feasible here).
TEST(ContactSoft, TheSoftResidualShrinksAndTheSolutionReachesTheHardOne) {
  LocoRig hard;
  const CommandOutput& h = SolveDisturbed(hard, 0.04, 0.5);
  ASSERT_TRUE(h.tau_valid);
  const Eigen::VectorXd a_hard = h.a_opt;
  double last = std::numeric_limits<double>::infinity();
  double dist = 0.0;
  for (const double w : {1.0e1, 1.0e2, 1.0e3, 1.0e4, 1.0e6, 1.0e8}) {
    LocoRig soft(WithSoftAxes(kRotation, w));
    const CommandOutput& s = SolveDisturbed(soft, 0.04, 0.5);
    ASSERT_TRUE(s.tau_valid) << w;
    ContactSoftTask& task = *soft.b.ContactSoft();
    const int n_vars = soft.info.nv + soft.b.Contacts().max_contact_vars;
    task.UpdateResidualDim(soft.contacts);
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(task.ResidualDim(), n_vars);
    Eigen::VectorXd r = Eigen::VectorXd::Zero(task.ResidualDim());
    task.ComputeResidual(soft.cache, soft.ref, soft.contacts, n_vars, J, r);
    const double res = (J.leftCols(soft.info.nv) * s.a_opt - r).norm();
    EXPECT_LE(res, last + 1.0e-6) << w;  // the solver's tolerance
    last = res;
    dist = (s.a_opt - a_hard).lpNorm<Eigen::Infinity>();
  }
  EXPECT_LT(dist, 1.0e-2 * a_hard.lpNorm<Eigen::Infinity>());
}

TEST(ContactSoft, TheTaskLatchesTheAnchorOfAContactThatClosesThisTick) {
  LocoRig soft(WithSoftAxes(kRotation, 1.0e3));
  const pinocchio::Model& m = *soft.model;
  soft.Set(QStand(m), Eigen::VectorXd::Zero(m.nv));
  soft.Release(1);
  soft.WeightOn({0});
  (void)soft.Solve();
  EXPECT_FALSE(soft.b.ContactRows()->AnchorLatched(1));
  soft.contacts.contacts[1].active = true;
  soft.contacts.contacts[1].activation = 1.0;
  soft.contacts.contacts[1].activation_target = 1.0;
  soft.contacts.RecomputeActive(soft.b.Contacts());
  ContactSoftTask& task = *soft.b.ContactSoft();
  task.UpdateResidualDim(soft.contacts);
  const int n_vars = soft.info.nv + soft.b.Contacts().max_contact_vars;
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(task.ResidualDim(), n_vars);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(task.ResidualDim());
  task.ComputeResidual(soft.cache, soft.ref, soft.contacts, n_vars, J, r);
  EXPECT_TRUE(soft.b.ContactRows()->AnchorLatched(1));
  EXPECT_TRUE(soft.b.ContactRows()->HasTarget(1));
  EXPECT_EQ(soft.b.ContactRows()->AnchorError(1).norm(), 0.0);
}

// The ankle-roll joint at its margin band edge rolling outward while the foot
// stands: the one-tick joint box asks the joint to brake within the tick.
// With the stance foot's rotation held by equality rows the QP has no
// solution; with the rotation rows soft the foot may turn and it has one.
TEST(ContactSoft, AnAnkleBrakingAtItsLimitIsSolvableOnlyWithSoftRotation) {
  auto solve = [](const YAML::Node& wbq) {
    LocoRig r(wbq);
    const pinocchio::Model& m = *r.model;
    Eigen::VectorXd q = QStand(m);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(m.nv);
    r.Set(q, v);
    r.Release(1);
    r.WeightOn({0});
    (void)r.Solve();  // latch the stance anchor
    const int jq = JointQ(m, "left_ankle_roll_joint");
    q(jq) = m.upperPositionLimit(jq) - 0.05;  // the band edge (position_margin 0.05)
    v(JointV(m, "left_ankle_roll_joint")) = 1.5;
    r.Set(q, v);
    return r.Solve().tau_valid;
  };
  EXPECT_FALSE(solve(YAML::Load(kLocoWbq)));
  EXPECT_TRUE(solve(WithSoftAxes(kRotation, 1.0e3)));
}

TEST(ContactSoft, YamlRefusalsHaveAnAcceptedTwin) {
  EXPECT_NO_THROW(LocoRig{WithSoftAxes(kRotation, 1.0e3)});
  EXPECT_NO_THROW(LocoRig{WithSoftAxes({0, 0, 0, 1, 1, 1}, 1.0e3)});
  EXPECT_NO_THROW(LocoRig{WithSoftAxes({1, 1, 1, 1, 1, 0}, 1.0e3)});
  auto refused = [](const YAML::Node& n) { EXPECT_THROW(LocoRig{n}, std::invalid_argument); };
  refused(WithSoftAxes({0, 0, 1, 1, 1}, 1.0e3));     // five values
  refused(WithSoftAxes({0, 0, 0, 2, 1, 1}, 1.0e3));  // not 0 / 1
  refused(WithSoftAxes(kRotation, 0.0));             // a soft axis without the task
  refused(WithSoftAxes({0, 0, 0, 0, 0, 0}, 1.0e3));  // the task without a soft axis
  refused(WithSoftAxes(kRotation, -1.0));            // weight ≤ 0 (written, then refused)
  YAML::Node bad_key = WithSoftAxes(kRotation, 1.0e3);
  bad_key["tasks"]["contact_soft"]["kp"] = 10.0;  // the target is the constraint's
  refused(bad_key);
  YAML::Node scalar = WithSoftAxes(kRotation, 1.0e3);
  scalar["constraints"]["contact"]["soft_axes"] = 1;
  refused(scalar);
}

// The generic task factory has no soft task to put in the rows' place: a
// contact_constraint entry with a soft axis is refused there, and the same
// entry without one builds.
TEST(ContactSoft, TheTaskFactoryRefusesSoftAxesItCannotPose) {
  LocoRig rig;
  const TaskFactoryContext ctx{rig.model.get(), &rig.info, &rig.cache, &rig.b.Contacts()};
  auto build = [&](const char* entry) {
    WQPFormulation f;
    YAML::Node cfg;
    cfg["formulation_type"] = "wqp";
    f.Init(*rig.model, rig.info, rig.b.Contacts(), cfg);
    YAML::Node constraints;
    constraints["contact"] = YAML::Load(entry);
    return BuildConstraints(constraints, ctx, f).built.size();
  };
  EXPECT_THROW(static_cast<void>(build("{type: contact_constraint, baumgarte: {kp: 1.0, kd: 2.0}, "
                                       "soft_axes: [0, 0, 0, 1, 1, 0]}")),
               std::invalid_argument);
  EXPECT_EQ(build("{type: contact_constraint, baumgarte: {kp: 1.0, kd: 2.0}, "
                  "soft_axes: [0, 0, 0, 0, 0, 0]}"),
            1U);
}

}  // namespace
}  // namespace rtc::tsid
