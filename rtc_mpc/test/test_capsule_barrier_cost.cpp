/// @file test_capsule_barrier_cost.cpp
/// @brief The capsule-pair self-collision barrier on the public G1 with the
///        test capsule spec (test/data/g1_walk_capsules.yaml): value against
///        an independent per-group sum, gradient against central differences
///        (separated, in the band, penetrating, outside the band), the
///        Gauss–Newton Hessian against an independent outer-product sum and
///        PSD; exact zeros outside the band; the two activations; group
///        selection and per-group barriers; the binding contracts; the value
///        where two axes share an end point and its continuity; near parallel
///        axes (measured); the invalid-pair policy (a non-finite elbow); and
///        an OCP solve that pulls the arms into the trunk (the head of the
///        plan stays out; the terminal tail is reported).
///
/// Pre-registered: the G1 gate set (seed 20261114, 250 samples); groups
/// `arm_torso` μ 1500, δ 0.05, s 0.01 and `arm_leg` μ 800, δ 0.08, s 0 (wide
/// bands, so many pairs are in them); central differences h = 1e-6 on the
/// state tangent, element-wise `|g − g_fd| ≤ 1e-6 + 1e-5·|g_fd|` on every
/// sample whose in-band pairs are all valid and have axes with |cos| ≤ 0.995
/// (near-parallel axes make the nearest points jump — measured separately,
/// recorded, not gated); value and the Hessian against the independent sums
/// rel 1e-12; PSD to −1e-12 of the Hessian's largest entry.

#include "rtc_mpc/dynamics/kinodynamic_dynamics.hpp"
#include "rtc_mpc/handler/kinodynamic_mpc.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/barrier_costs.hpp"
#include "rtc_mpc/ocp/capsule_barrier_cost.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"
#include "rtc_urdf_bridge/collision/capsule_model.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"
#include "test_utils/capsule_fixture.hpp"
#include "test_utils/g1_fixture.hpp"
#include "test_utils/jacobian_compare.hpp"
#include "test_utils/kinodynamic_fixture.hpp"
#include "test_utils/kinodynamic_ocp_fixture.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Eigenvalues>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace tu = rtc::mpc::test_utils;
using rtc::mpc::CapsuleBarrierActivation;
using rtc::mpc::CapsuleBarrierCost;
using rtc::mpc::CapsuleBarrierData;
using rtc::mpc::CapsuleBarrierGroup;
using rtc::mpc::KinodynamicDynamics;
using rtc::mpc::PolynomialBarrier;
using rtc_urdf_bridge::CapsuleModel;
using rtc_urdf_bridge::CapsuleWorkspace;
using tu::ColumnErr;
using tu::CompareColumns;
using tu::KinoSample;
using Ode = KinodynamicDynamics::Ode;
using Space = KinodynamicDynamics::Space;

constexpr std::uint32_t kGateSeed = 20261114U;
constexpr double kH = 1e-6;
constexpr double kAbsTol = 1e-6;
constexpr double kRelTol = 1e-5;
constexpr double kParallelCos = 0.995;

bool BitwiseZero(double v) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  return bits == 0U;
}

bool AllBitwiseZero(const Eigen::Ref<const Eigen::MatrixXd>& m) {
  for (Eigen::Index j = 0; j < m.cols(); ++j) {
    for (Eigen::Index i = 0; i < m.rows(); ++i) {
      if (!BitwiseZero(m(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool AllNaN(const Eigen::Ref<const Eigen::MatrixXd>& m) {
  return m.unaryExpr([](double v) { return std::isnan(v) ? 1.0 : 0.0; }).minCoeff() == 1.0;
}

double RelDiff(double got, double exp) {
  return std::abs(got - exp) / std::max(1.0, std::abs(exp));
}

/// The barrier_costs.hpp closed form, branch by branch.
double BarrierValue(const PolynomialBarrier& b, double h) {
  const double d = b.delta;
  if (h >= d) {
    return 0.0;
  }
  const double base = 0.5 * h * h - d * h / 2.0 + d * d / 6.0;
  return h <= 0.0 ? b.mu * base : b.mu * (-h * h * h / (6.0 * d) + base);
}

double BarrierSlope(const PolynomialBarrier& b, double h) {
  const double d = b.delta;
  if (h >= d) {
    return 0.0;
  }
  const double base = h - d / 2.0;
  return h <= 0.0 ? b.mu * base : b.mu * (-h * h / (2.0 * d) + base);
}

double BarrierSecond(const PolynomialBarrier& b, double h) {
  return h >= b.delta ? 0.0 : (h <= 0.0 ? b.mu : b.mu * (1.0 - h / b.delta));
}

/// Central differences of a scalar @p f(x) on the state tangent.
template <typename F>
Eigen::VectorXd TangentGradientFd(const Space& space, const Eigen::VectorXd& x, F&& f) {
  const int ndx = space.ndx();
  Eigen::VectorXd g(ndx);
  Eigen::VectorXd dx = Eigen::VectorXd::Zero(ndx);
  Eigen::VectorXd xp(x.size());
  Eigen::VectorXd xm(x.size());
  for (int j = 0; j < ndx; ++j) {
    dx[j] = kH;
    space.integrate(x, dx, xp);
    dx[j] = -kH;
    space.integrate(x, dx, xm);
    dx[j] = 0.0;
    g[j] = (f(xp) - f(xm)) / (2.0 * kH);
  }
  return g;
}

struct Eval {
  double value{0.0};
  Eigen::VectorXd grad;
  Eigen::MatrixXd hess;
};

Eval RunAll(const CapsuleBarrierCost& cost, rtc::mpc::CapsuleBarrierCost::CostData& d,
            const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
  cost.evaluate(x, u, d);
  cost.computeGradients(x, u, d);
  cost.computeHessians(x, u, d);
  return {d.value_, d.grad_, d.hess_};
}

class CapsuleBarrierCostTest : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!std::filesystem::exists(tu::kG1Urdf)) {
      GTEST_SKIP() << "G1 URDF not found at " << tu::kG1Urdf;
    }
    model_ = tu::BuildG1Floating();
    ASSERT_EQ(handler_.Init(model_, YAML::Load(tu::kG1SolesYaml)),
              rtc::mpc::RobotModelInitError::kNoError);
    ASSERT_EQ(dyn_.Init(handler_), rtc::mpc::KinodynamicError::kNoError);
    oracle_.emplace(model_, tu::G1SoleFrames(model_), dyn_.force_size());
    spec_ = CapsuleModel::LoadYaml(tu::kG1WalkCapsules);
    stand_ = tu::G1Stand(model_);
  }

  [[nodiscard]] Eigen::VectorXd StateAt(const Eigen::VectorXd& q) const {
    Eigen::VectorXd x = Eigen::VectorXd::Zero(model_.nq + model_.nv);
    x.head(model_.nq) = q;
    return x;
  }

  [[nodiscard]] Eigen::VectorXd ZeroInput() const { return Eigen::VectorXd::Zero(dyn_.nu()); }

  void SetJoint(Eigen::VectorXd& q, const char* joint, double v) const {
    q[model_.joints[model_.getJointId(joint)].idx_q()] = v;
  }

  /// An independent workspace on @p names, measured (distances and
  /// gradients, no cutoff) at @p q.
  std::unique_ptr<CapsuleWorkspace> Measure(const std::vector<std::string>& names,
                                            const Eigen::VectorXd& q) const {
    auto ws = std::make_unique<CapsuleWorkspace>();
    CapsuleWorkspace::BindOptions o;
    o.base_pairs = false;
    o.pair_groups = names;
    EXPECT_EQ(ws->Bind(spec_, model_, o), rtc_urdf_bridge::CapsuleBindStatus::kOk);
    pinocchio::Data pd(model_);
    pinocchio::computeJointJacobians(model_, pd, q);
    EXPECT_TRUE(ws->UpdatePlacements(model_, pd));
    ws->EvaluateDistances();
    EXPECT_TRUE(ws->EvaluateGradients(model_, pd));
    return ws;
  }

  /// |cos| of the angle between the axes of pair @p p of @p ws at @p q (1
  /// for a zero-length axis).
  [[nodiscard]] double AxisCos(const CapsuleWorkspace& ws, std::size_t p,
                               const Eigen::VectorXd& q) const {
    pinocchio::Data pd(model_);
    pinocchio::framesForwardKinematics(model_, pd, q);
    const auto& caps = spec_->Spec().capsules;
    const auto axis = [&](std::size_t c) {
      const auto fid = model_.getFrameId(caps[c].link, pinocchio::BODY);
      return Eigen::Vector3d(pd.oMf[fid].rotation() * (caps[c].p1 - caps[c].p0));
    };
    const Eigen::Vector3d a = axis(ws.Pair(p).capsule_a);
    const Eigen::Vector3d b = axis(ws.Pair(p).capsule_b);
    if (a.norm() < 1e-12 || b.norm() < 1e-12) {
      return 1.0;
    }
    return std::abs(a.dot(b)) / (a.norm() * b.norm());
  }

  /// Arms abducted clear of the body (both shoulder rolls 0.6 rad outward).
  [[nodiscard]] Eigen::VectorXd ArmsOut() const {
    Eigen::VectorXd q = stand_;
    SetJoint(q, "left_shoulder_roll_joint", 0.6);
    SetJoint(q, "right_shoulder_roll_joint", -0.6);
    return q;
  }

  pinocchio::Model model_;
  rtc::mpc::RobotModelHandler handler_;
  KinodynamicDynamics dyn_;
  std::optional<tu::KinoOracle> oracle_;
  std::shared_ptr<const CapsuleModel> spec_;
  Eigen::VectorXd stand_;
};

const std::vector<CapsuleBarrierGroup> kWideGroups{
    {"arm_torso", PolynomialBarrier{1500.0, 0.05}, 0.01},
    {"arm_leg", PolynomialBarrier{800.0, 0.08}, 0.0},
};

TEST_F(CapsuleBarrierCostTest, DerivativesMatchCentralDifferencesAndTheGaussNewtonSum) {
  const Space& space = *dyn_.space();
  const int nv = model_.nv;
  const Ode ode = dyn_.MakeOde(dyn_.n_modes() - 1U).value();
  CapsuleBarrierCost cost(space, ode, spec_, kWideGroups, CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(cost.Bind(&ode));
  EXPECT_EQ(cost.n_pairs(), static_cast<int>(tu::kArmTorsoPairs + tu::kArmLegPairs));
  EXPECT_DOUBLE_EQ(cost.cutoff(), 0.08);
  const std::map<std::string, CapsuleBarrierGroup> by_name{{"arm_torso", kWideGroups[0]},
                                                           {"arm_leg", kWideGroups[1]}};
  const std::vector<std::string> names{"arm_torso", "arm_leg"};
  const auto samples = tu::G1GateSamples(*oracle_, kGateSeed);
  auto d = cost.createData();
  auto fd = cost.createData();
  ColumnErr worst_g;
  double worst_value = 0.0;
  double worst_h = 0.0;
  double min_eig_ratio = 0.0;
  int used = 0;
  int skipped = 0;
  int pass_g = 0;
  int separated_in_band = 0;
  int penetrating = 0;
  int outside = 0;
  int fd_separated_in_band = 0;  // measured pairs of FD-checked samples
  int fd_penetrating = 0;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const KinoSample& s = samples[i];
    const Eigen::VectorXd q = s.x.head(model_.nq);
    const auto ws = Measure(names, q);
    double v = 0.0;
    Eigen::MatrixXd hgn = Eigen::MatrixXd::Zero(nv, nv);
    bool skip = false;
    int sample_separated_in_band = 0;
    int sample_penetrating = 0;
    for (std::size_t p = 0; p < ws->NumPairs(); ++p) {
      const CapsuleBarrierGroup& g =
          by_name.at(spec_->PairGroupName(static_cast<std::size_t>(ws->Pair(p).group)));
      const auto& caps = spec_->Spec().capsules;
      const double dist =
          ws->PairValid(p)
              ? ws->Distance(p)
              : -(caps[ws->Pair(p).capsule_a].radius + caps[ws->Pair(p).capsule_b].radius);
      const double h = dist - g.margin;
      v += BarrierValue(g.barrier, h);
      if (h < g.barrier.delta) {
        separated_in_band += h > 0.0 ? 1 : 0;
        penetrating += h < 0.0 ? 1 : 0;
        skip = skip || !ws->PairValid(p) || AxisCos(*ws, p, q) > kParallelCos;
        if (ws->PairValid(p)) {
          hgn += BarrierSecond(g.barrier, h) * ws->Gradient(p) * ws->Gradient(p).transpose();
          sample_separated_in_band += h > 0.0 ? 1 : 0;
          sample_penetrating += h < 0.0 ? 1 : 0;
        }
      } else {
        ++outside;
      }
    }
    const Eval e = RunAll(cost, *d, s.x, s.u);
    worst_value = std::max(worst_value, RelDiff(e.value, v));
    EXPECT_LE(RelDiff(e.value, v), 1e-12) << "sample " << i;

    // The Hessian: the Gauss–Newton sum on the q block, zero elsewhere, PSD.
    const Eigen::MatrixXd hq = e.hess.topLeftCorner(nv, nv);
    const double scale = std::max(1.0, hgn.cwiseAbs().maxCoeff());
    const double herr = (hq - hgn).cwiseAbs().maxCoeff() / scale;
    worst_h = std::max(worst_h, herr);
    EXPECT_LE(herr, 1e-12) << "sample " << i;
    Eigen::MatrixXd rest = e.hess;
    rest.topLeftCorner(nv, nv).setZero();
    EXPECT_TRUE(AllBitwiseZero(rest)) << "sample " << i;
    EXPECT_TRUE(AllBitwiseZero(e.grad.tail(e.grad.size() - nv))) << "sample " << i;
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(0.5 * (hq + hq.transpose()));
    min_eig_ratio = std::min(min_eig_ratio, eig.eigenvalues().minCoeff() / scale);
    EXPECT_GE(eig.eigenvalues().minCoeff() / scale, -1e-12) << "sample " << i;

    if (skip) {
      ++skipped;
      continue;
    }
    ++used;
    fd_separated_in_band += sample_separated_in_band;
    fd_penetrating += sample_penetrating;
    const Eigen::VectorXd g_fd = TangentGradientFd(space, s.x, [&](const Eigen::VectorXd& xx) {
      cost.evaluate(xx, s.u, *fd);
      return fd->value_;
    });
    const ColumnErr eg =
        CompareColumns(Eigen::MatrixXd(e.grad), Eigen::MatrixXd(g_fd), 0, 1, kAbsTol, kRelTol);
    worst_g.Fold(eg);
    pass_g += eg.ratio <= 1.0 ? 1 : 0;
    EXPECT_LE(eg.ratio, 1.0) << "sample " << i << " abs " << eg.abs;
  }
  EXPECT_EQ(pass_g, used);
  EXPECT_GE(used, 100);
  EXPECT_GT(separated_in_band, 0);
  EXPECT_GT(penetrating, 0);
  EXPECT_GT(outside, 0);
  // Both branches of the barrier inside the band reach the FD comparison on measured pairs.
  EXPECT_GT(fd_separated_in_band, 0);
  EXPECT_GT(fd_penetrating, 0);
  std::printf(
      "capsule barrier: %d samples FD-checked (%d skipped: invalid or near-parallel in band); "
      "pairs separated in band %d, penetrating %d, outside %d (FD-checked measured: in band %d, "
      "penetrating %d); value worst rel %.3e; gradient vs FD worst err/tol %.3e (abs %.3e); "
      "Hessian vs GN sum worst %.3e; min eigenvalue / scale %.3e\n",
      used, skipped, separated_in_band, penetrating, outside, fd_separated_in_band, fd_penetrating,
      worst_value, worst_g.ratio, worst_g.abs, worst_h, min_eig_ratio);
  RecordProperty("fd_worst_ratio_capsule_gradient", std::to_string(worst_g.ratio));
}

// Every pair at d ≥ s + δ: value, gradient and Hessian are +0, also on a data
// that was active before.
TEST_F(CapsuleBarrierCostTest, OutsideTheBandEverythingIsExactlyZero) {
  const Space& space = *dyn_.space();
  const Ode ode = dyn_.MakeOde(0b01).value();
  const Eigen::VectorXd q = ArmsOut();
  const auto ws = Measure({"arm_torso", "arm_leg"}, q);
  double dmin = std::numeric_limits<double>::infinity();
  for (std::size_t p = 0; p < ws->NumPairs(); ++p) {
    ASSERT_TRUE(ws->PairValid(p));
    dmin = std::min(dmin, ws->Distance(p));
  }
  std::printf("arms out: smallest pair distance %.4f m\n", dmin);
  ASSERT_GT(dmin, 0.01);
  const PolynomialBarrier b{1500.0, 0.5 * dmin};
  CapsuleBarrierCost cost(space, ode, spec_,
                          {{"arm_torso", b, 0.25 * dmin}, {"arm_leg", b, 0.25 * dmin}},
                          CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(cost.Bind(&ode));
  auto d = cost.createData();
  // First an active point (a gate sample with a pair in the band), then outside.
  const auto samples = tu::G1GateSamples(*oracle_, kGateSeed);
  bool was_active = false;
  for (const KinoSample& s : samples) {
    if (RunAll(cost, *d, s.x, s.u).value > 0.0) {
      was_active = true;
      break;
    }
  }
  ASSERT_TRUE(was_active);
  const Eval e = RunAll(cost, *d, StateAt(q), ZeroInput());
  EXPECT_TRUE(BitwiseZero(e.value));
  EXPECT_TRUE(AllBitwiseZero(e.grad));
  EXPECT_TRUE(AllBitwiseZero(e.hess));
}

TEST_F(CapsuleBarrierCostTest, ContactReleasedIsZeroInFullStanceAndAlwaysIsNot) {
  const Space& space = *dyn_.space();
  Ode ode = dyn_.MakeOde(dyn_.n_modes() - 1U).value();
  const std::vector<CapsuleBarrierGroup> groups{{"arm_torso", PolynomialBarrier{1500.0, 0.3}, 0.0},
                                                {"arm_leg", PolynomialBarrier{1500.0, 0.3}, 0.0}};
  CapsuleBarrierCost released(space, ode, spec_, groups,
                              CapsuleBarrierActivation::kContactReleased);
  CapsuleBarrierCost always(space, ode, spec_, groups, CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(released.Bind(&ode));
  ASSERT_TRUE(always.Bind(&ode));
  auto dr = released.createData();
  auto da = always.createData();
  const Eigen::VectorXd x = StateAt(stand_);
  const Eigen::VectorXd u = ZeroInput();
  // Full stance.
  const Eval a_full = RunAll(always, *da, x, u);
  EXPECT_GT(a_full.value, 0.0);
  EXPECT_FALSE(a_full.grad.isZero());
  EXPECT_FALSE(a_full.hess.isZero());
  const Eval r_full = RunAll(released, *dr, x, u);
  EXPECT_TRUE(BitwiseZero(r_full.value));
  EXPECT_TRUE(AllBitwiseZero(r_full.grad));
  EXPECT_TRUE(AllBitwiseZero(r_full.hess));
  // One contact released: the same as kAlways.
  ASSERT_TRUE(dyn_.SetMode(ode, 0b10));
  const Eval r_swing = RunAll(released, *dr, x, u);
  const Eval a_swing = RunAll(always, *da, x, u);
  EXPECT_GT(r_swing.value, 0.0);
  EXPECT_EQ(r_swing.value, a_swing.value);
  EXPECT_EQ(r_swing.grad, a_swing.grad);
  EXPECT_EQ(r_swing.hess, a_swing.hess);
  EXPECT_EQ(a_swing.value, a_full.value);
  // And back to full stance.
  ASSERT_TRUE(dyn_.SetMode(ode, dyn_.n_modes() - 1U));
  const Eval r_back = RunAll(released, *dr, x, u);
  EXPECT_TRUE(BitwiseZero(r_back.value));
  EXPECT_TRUE(AllBitwiseZero(r_back.grad));
  EXPECT_TRUE(AllBitwiseZero(r_back.hess));
}

// Only the chosen groups are bound (the base pair and the other groups are
// not), and each group's own barrier and margin apply: the cost of two
// groups is the sum of the costs of each alone.
TEST_F(CapsuleBarrierCostTest, BindsOnlyTheChosenGroupsAndAppliesEachGroupsBarrier) {
  const Space& space = *dyn_.space();
  const Ode ode = dyn_.MakeOde(0b00).value();
  const auto make = [&](const std::vector<CapsuleBarrierGroup>& g) {
    auto c = std::make_unique<CapsuleBarrierCost>(space, ode, spec_, g,
                                                  CapsuleBarrierActivation::kAlways);
    EXPECT_TRUE(c->Bind(&ode));
    return c;
  };
  const PolynomialBarrier b{1000.0, 0.1};
  EXPECT_EQ(make({{"arm_leg", b, 0.0}})->n_pairs(), 10);
  EXPECT_EQ(make({{"arm_torso", b, 0.0}})->n_pairs(), 12);
  EXPECT_EQ(make({{"arm_torso", b, 0.0}, {"knees", b, 0.0}})->n_pairs(), 13);
  EXPECT_EQ(make({{"knees", b, 0.0}, {"arm_leg", b, 0.0}, {"arm_torso", b, 0.0}})->n_pairs(), 23);

  const CapsuleBarrierGroup torso{"arm_torso", PolynomialBarrier{1500.0, 0.06}, 0.02};
  const CapsuleBarrierGroup leg{"arm_leg", PolynomialBarrier{300.0, 0.12}, 0.005};
  const CapsuleBarrierGroup leg_other{"arm_leg", PolynomialBarrier{3000.0, 0.04}, 0.0};
  const auto both = make({torso, leg});
  const auto both_other = make({leg_other, torso});
  const auto only_torso = make({torso});
  const auto only_leg = make({leg});
  const auto only_leg_other = make({leg_other});
  EXPECT_DOUBLE_EQ(both->cutoff(), 0.125);
  auto d_both = both->createData();
  auto d_both_other = both_other->createData();
  auto d_torso = only_torso->createData();
  auto d_leg = only_leg->createData();
  auto d_leg_other = only_leg_other->createData();
  const auto samples = tu::G1GateSamples(*oracle_, kGateSeed);
  int torso_active = 0;
  int leg_active = 0;
  for (std::size_t i = 0; i < 60; ++i) {
    const KinoSample& s = samples[i];
    const Eval eb = RunAll(*both, *d_both, s.x, s.u);
    const Eval ebo = RunAll(*both_other, *d_both_other, s.x, s.u);
    const Eval et = RunAll(*only_torso, *d_torso, s.x, s.u);
    const Eval el = RunAll(*only_leg, *d_leg, s.x, s.u);
    const Eval elo = RunAll(*only_leg_other, *d_leg_other, s.x, s.u);
    torso_active += et.value > 0.0 ? 1 : 0;
    leg_active += el.value > 0.0 ? 1 : 0;
    EXPECT_LE(RelDiff(eb.value, et.value + el.value), 1e-12) << "sample " << i;
    EXPECT_LE(RelDiff(ebo.value, et.value + elo.value), 1e-12) << "sample " << i;
    const double gs = std::max(1.0, eb.grad.cwiseAbs().maxCoeff());
    EXPECT_LE((eb.grad - et.grad - el.grad).cwiseAbs().maxCoeff(), 1e-12 * gs) << "sample " << i;
    EXPECT_LE((ebo.grad - et.grad - elo.grad).cwiseAbs().maxCoeff(),
              1e-12 * std::max(1.0, ebo.grad.cwiseAbs().maxCoeff()))
        << "sample " << i;
    const double hs = std::max(1.0, eb.hess.cwiseAbs().maxCoeff());
    EXPECT_LE((eb.hess - et.hess - el.hess).cwiseAbs().maxCoeff(), 1e-12 * hs) << "sample " << i;
  }
  EXPECT_GT(torso_active, 0);
  EXPECT_GT(leg_active, 0);
}

TEST_F(CapsuleBarrierCostTest, BindingContracts) {
  const Space& space = *dyn_.space();
  const Ode ode = dyn_.MakeOde(0b00).value();
  const PolynomialBarrier b{1500.0, 0.01};
  const auto make = [&](std::shared_ptr<const CapsuleModel> spec,
                        std::vector<CapsuleBarrierGroup> g) {
    CapsuleBarrierCost c(space, ode, std::move(spec), std::move(g),
                         CapsuleBarrierActivation::kAlways);
    (void)c;
  };
  EXPECT_THROW(make(nullptr, {{"arm_torso", b, 0.0}}), std::invalid_argument);
  EXPECT_THROW(make(spec_, {}), std::invalid_argument);
  EXPECT_THROW(make(spec_, {{"nope", b, 0.0}}), std::invalid_argument);
  EXPECT_THROW(make(spec_, {{"arm_torso", b, 0.0}, {"arm_torso", b, 0.0}}), std::invalid_argument);
  // A capsule on a link the model lacks: the group does not bind.
  EXPECT_THROW(make(spec_, {{"ghost", b, 0.0}}), std::invalid_argument);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const PolynomialBarrier bad :
       {PolynomialBarrier{0.0, 0.01}, PolynomialBarrier{-1.0, 0.01}, PolynomialBarrier{1500.0, 0.0},
        PolynomialBarrier{nan, 0.01}, PolynomialBarrier{1500.0, nan}}) {
    EXPECT_THROW(make(spec_, {{"arm_torso", bad, 0.0}}), std::invalid_argument)
        << bad.mu << " " << bad.delta;
  }
  EXPECT_THROW(make(spec_, {{"arm_torso", b, -0.001}}), std::invalid_argument);
  EXPECT_THROW(make(spec_, {{"arm_torso", b, nan}}), std::invalid_argument);

  CapsuleBarrierCost cost(space, ode, spec_, {{"arm_torso", b, 0.0}},
                          CapsuleBarrierActivation::kAlways);
  EXPECT_EQ(cost.bound_ode(), nullptr);
  EXPECT_THROW((void)cost.createData(), std::logic_error);
  const Ode one(space, model_, model_.gravity.linear(), std::vector<bool>{false},
                std::vector<pinocchio::FrameIndex>{oracle_->contacts()[0]}, 6);
  EXPECT_FALSE(cost.Bind(&one));
  EXPECT_EQ(cost.bound_ode(), nullptr);
  ASSERT_TRUE(cost.Bind(&ode));
  EXPECT_EQ(cost.bound_ode(), &ode);
  auto d = cost.createData();
  const Eigen::VectorXd x = StateAt(stand_);
  // Unbound after createData: NaN everywhere it writes.
  ASSERT_TRUE(cost.Bind(nullptr));
  const Eval e = RunAll(cost, *d, x, ZeroInput());
  EXPECT_TRUE(std::isnan(e.value));
  EXPECT_TRUE(AllNaN(e.grad.head(model_.nv)));
  EXPECT_TRUE(AllNaN(e.hess.topLeftCorner(model_.nv, model_.nv)));
  // Bound again: the Hessian without the gradients of this evaluate is NaN.
  ASSERT_TRUE(cost.Bind(&ode));
  cost.evaluate(x, ZeroInput(), *d);
  cost.computeHessians(x, ZeroInput(), *d);
  EXPECT_EQ(static_cast<const CapsuleBarrierData&>(*d).status, CapsuleBarrierData::Status::kActive);
  EXPECT_TRUE(AllNaN(d->hess_.topLeftCorner(model_.nv, model_.nv)));
}

// Two capsules whose axes share an end point at the stand (a column on the
// trunk, a bar on the pelvis): the deepest penetration, −(r_a + r_b) − s,
// whether coal measures the pair (it does here: the end points agree only to
// rounding) or the invalid policy stands in for it, and the value continuous
// as the waist turns the column off the shared point.
TEST_F(CapsuleBarrierCostTest, AnInvalidPairIsTheDeepestPenetrationAndTheValueIsContinuous) {
  const Space& space = *dyn_.space();
  pinocchio::Data pd(model_);
  pinocchio::framesForwardKinematics(model_, pd, stand_);
  const auto torso = model_.getFrameId("torso_link", pinocchio::BODY);
  const auto pelvis = model_.getFrameId("pelvis", pinocchio::BODY);
  const Eigen::Vector3d x_torso(0.02, 0.01, 0.1);
  const Eigen::Vector3d x_pelvis = pd.oMf[pelvis].actInv(pd.oMf[torso].act(x_torso));
  char buf[1024];
  std::snprintf(buf, sizeof(buf), R"(
collision_capsules:
  capsules:
    - {name: column, link: torso_link, p0: [%.17g, %.17g, %.17g], p1: [%.17g, %.17g, %.17g], radius: 0.03}
    - {name: bar, link: pelvis, p0: [%.17g, %.17g, %.17g], p1: [%.17g, %.17g, %.17g], radius: 0.02}
  pairs: []
  pair_groups:
    cross:
      - [column, bar]
)",
                x_torso.x(), x_torso.y(), x_torso.z(), x_torso.x(), x_torso.y(), x_torso.z() + 0.1,
                x_pelvis.x(), x_pelvis.y(), x_pelvis.z(), x_pelvis.x() + 0.1, x_pelvis.y(),
                x_pelvis.z());
  const auto spec = CapsuleModel::ParseYaml(buf, "cross");
  const Ode ode = dyn_.MakeOde(0b00).value();
  const double s = 0.004;
  const PolynomialBarrier b{1500.0, 0.01};
  CapsuleBarrierCost cost(space, ode, spec, {{"cross", b, s}}, CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(cost.Bind(&ode));
  auto d = cost.createData();
  const Eval at = RunAll(cost, *d, StateAt(stand_), ZeroInput());
  const bool valid = static_cast<const CapsuleBarrierData&>(*d).workspace.PairValid(0);
  const double h0 = -0.05 - s;
  EXPECT_LE(RelDiff(at.value, BarrierValue(b, h0)), 1e-12);
  EXPECT_TRUE(at.grad.allFinite());
  EXPECT_TRUE(at.hess.allFinite());
  if (!valid) {
    EXPECT_TRUE(AllBitwiseZero(at.grad));
    EXPECT_TRUE(AllBitwiseZero(at.hess));
  }
  const double slope = std::abs(b.mu * (h0 - 0.5 * b.delta));  // |B'(h0)|
  double worst = 0.0;
  for (const double eps : {1e-9, 1e-7, 1e-5, 1e-3}) {
    Eigen::VectorXd q = stand_;
    SetJoint(q, "waist_yaw_joint", eps);
    const Eval e = RunAll(cost, *d, StateAt(q), ZeroInput());
    // A point of the column moves at most 1 m · eps.
    const double bound = 2.0 * slope * eps + 1e-12 * std::abs(at.value);
    worst = std::max(worst, std::abs(e.value - at.value) / bound);
    EXPECT_LE(std::abs(e.value - at.value), bound) << "eps " << eps;
  }
  std::printf("shared end point: coal %s the pair at the stand; worst jump / bound %.3e\n",
              valid ? "measures" : "refuses (invalid policy)", worst);
}

// Near-parallel axes (an arm hanging next to the trunk): measured, not gated.
TEST_F(CapsuleBarrierCostTest, NearParallelAxesFiniteDifferenceIsMeasured) {
  const Space& space = *dyn_.space();
  const Ode ode = dyn_.MakeOde(0b00).value();
  CapsuleBarrierCost cost(space, ode, spec_, {{"arm_torso", PolynomialBarrier{1500.0, 0.2}, 0.0}},
                          CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(cost.Bind(&ode));
  auto d = cost.createData();
  auto fd = cost.createData();
  double worst_ratio = 0.0;
  double worst_abs = 0.0;
  double max_cos = 0.0;
  for (int i = 0; i <= 20; ++i) {
    Eigen::VectorXd q = stand_;
    SetJoint(q, "left_shoulder_roll_joint", -0.02 + 0.002 * i);
    const auto ws = Measure({"arm_torso"}, q);
    max_cos = std::max(max_cos, AxisCos(*ws, 0, q));  // upper_l | trunk_l
    const Eigen::VectorXd x = StateAt(q);
    const Eval e = RunAll(cost, *d, x, ZeroInput());
    ASSERT_TRUE(std::isfinite(e.value));
    ASSERT_TRUE(e.grad.allFinite());
    const Eigen::VectorXd g_fd = TangentGradientFd(space, x, [&](const Eigen::VectorXd& xx) {
      cost.evaluate(xx, ZeroInput(), *fd);
      return fd->value_;
    });
    const ColumnErr eg =
        CompareColumns(Eigen::MatrixXd(e.grad), Eigen::MatrixXd(g_fd), 0, 1, kAbsTol, kRelTol);
    worst_ratio = std::max(worst_ratio, eg.ratio);
    worst_abs = std::max(worst_abs, eg.abs);
  }
  std::printf(
      "near-parallel (upper arm | trunk, max |cos| %.6f): gradient vs FD worst err/tol %.3e (abs "
      "%.3e) — recorded, not gated\n",
      max_cos, worst_ratio, worst_abs);
  RecordProperty("near_parallel_max_cos", std::to_string(max_cos));
  RecordProperty("near_parallel_fd_worst_ratio", std::to_string(worst_ratio));
  RecordProperty("near_parallel_fd_worst_abs", std::to_string(worst_abs));
}

// A non-finite elbow: nothing throws; the pairs of that arm cannot be
// measured (invalid) and count as their deepest penetration with zero
// gradient, the others as measured.
TEST_F(CapsuleBarrierCostTest, ANonFiniteStateMakesItsPairsInvalidAndDoesNotThrow) {
  const Space& space = *dyn_.space();
  const Ode ode = dyn_.MakeOde(0b00).value();
  CapsuleBarrierCost cost(space, ode, spec_, kWideGroups, CapsuleBarrierActivation::kAlways);
  ASSERT_TRUE(cost.Bind(&ode));
  auto d = cost.createData();
  Eigen::VectorXd x = StateAt(stand_);
  SetJoint(x, "left_elbow_joint", std::numeric_limits<double>::quiet_NaN());
  Eval e;
  EXPECT_NO_THROW(e = RunAll(cost, *d, x, ZeroInput()));
  const auto& ws = static_cast<const CapsuleBarrierData&>(*d).workspace;
  const std::map<std::string, CapsuleBarrierGroup> by_name{{"arm_torso", kWideGroups[0]},
                                                           {"arm_leg", kWideGroups[1]}};
  const auto& caps = spec_->Spec().capsules;
  const int nv = model_.nv;
  double v = 0.0;
  int invalid = 0;
  int measured_in_band = 0;
  Eigen::VectorXd g_sum = Eigen::VectorXd::Zero(nv);  // the measured pairs' B'·∇d
  for (std::size_t p = 0; p < ws.NumPairs(); ++p) {
    const CapsuleBarrierGroup& g =
        by_name.at(spec_->PairGroupName(static_cast<std::size_t>(ws.Pair(p).group)));
    const double dist =
        ws.PairValid(p) ? ws.Distance(p)
                        : -(caps[ws.Pair(p).capsule_a].radius + caps[ws.Pair(p).capsule_b].radius);
    invalid += ws.PairValid(p) ? 0 : 1;
    const double h = dist - g.margin;
    v += BarrierValue(g.barrier, h);
    if (ws.PairValid(p) && h < g.barrier.delta) {
      g_sum += BarrierSlope(g.barrier, h) * ws.Gradient(p);
      ++measured_in_band;
    }
  }
  EXPECT_GT(invalid, 0);
  EXPECT_LE(RelDiff(e.value, v), 1e-12);
  // The invalid pairs add no gradient: the gradient is the measured pairs' alone, finite.
  EXPECT_GT(measured_in_band, 0);
  EXPECT_TRUE(e.grad.allFinite());
  EXPECT_TRUE(e.hess.allFinite());
  const double g_scale = std::max(1.0, g_sum.cwiseAbs().maxCoeff());
  EXPECT_LE((e.grad.head(nv) - g_sum).cwiseAbs().maxCoeff() / g_scale, 1e-12);
  EXPECT_TRUE(AllBitwiseZero(e.grad.tail(e.grad.size() - nv)));
  std::printf("NaN elbow: %d invalid pairs, value %g, gradient finite %d\n", invalid, e.value,
              e.grad.allFinite() ? 1 : 0);
}

// ── An OCP that pulls an arm into the trunk ──────────────────────────────────

class CapsuleBarrierSolve : public CapsuleBarrierCostTest {
 protected:
  /// The smallest `arm_torso` distance of a plan: over the nodes 1 … N/2
  /// (the head a receding horizon executes), over the running nodes 1 … N−1
  /// (the barrier's), and at the terminal node N (no barrier there).
  struct PlanDistances {
    double head{std::numeric_limits<double>::infinity()};
    double running{std::numeric_limits<double>::infinity()};
    double terminal{std::numeric_limits<double>::infinity()};
    bool converged{false};
    std::string deepest;  ///< the pair of the smallest distance
    int deepest_node{0};
  };

  /// Plans from the stand toward @p q_ref (every node), with the
  /// `self_collision` section @p section (not a map: none).
  PlanDistances Plan(const Eigen::VectorXd& q_ref, const YAML::Node& section) {
    YAML::Node node = YAML::Clone(tu::G1KinodynamicNode());
    if (section.IsMap()) {
      node["constraints"]["self_collision"] = section;
    }
    rtc::mpc::KinodynamicOCPConfig cfg;
    EXPECT_EQ(rtc::mpc::LoadKinodynamicOCPConfig(node, handler_, cfg),
              rtc::mpc::KinodynamicOCPConfigError::kNoError);
    rtc::mpc::MPCSolverConfig solver;
    solver.prim_tol = 1e-4;
    solver.dual_tol = 1e-4;
    solver.mu_init = 1e-2;
    solver.max_iters = 300;
    solver.max_al_iters = 20;
    solver.step_acceptance = rtc::mpc::MPCStepAcceptance::kFilter;
    auto mpc = std::make_unique<rtc::mpc::KinodynamicMPC>(cfg);
    const auto h = tu::StanceHorizon(handler_, q_ref);
    rtc::mpc::PhaseContext ctx;
    ctx.ocp_type = std::string(rtc::mpc::KinodynamicOCP::kType);
    ctx.cost_config.horizon_length = tu::kKinoNodes;
    ctx.cost_config.dt = tu::kKinoDt;
    ctx.horizon = h.get();
    EXPECT_EQ(mpc->Init(solver, handler_, {}, ctx), rtc::mpc::MPCInitError::kNoError);
    auto out = std::make_unique<rtc::mpc::MPCSolution>();
    EXPECT_EQ(mpc->Solve(ctx, tu::SnapshotAt(model_, stand_), *out),
              rtc::mpc::MPCSolveError::kNoError);
    PlanDistances r;
    r.converged = out->converged;
    for (int k = 1; k <= out->horizon_length; ++k) {
      const Eigen::Map<const Eigen::VectorXd> q(out->q_traj[static_cast<std::size_t>(k)].data(),
                                                model_.nq);
      EXPECT_TRUE(q.allFinite()) << "node " << k;
      const auto ws = Measure({"arm_torso"}, Eigen::VectorXd(q));
      if (k <= out->horizon_length / 2) {
        for (std::size_t p = 0; p < ws->NumPairs(); ++p) {
          if (ws->PairValid(p)) {
            r.head = std::min(r.head, ws->Distance(p));
          }
        }
      }
      double& dmin = k < out->horizon_length ? r.running : r.terminal;
      for (std::size_t p = 0; p < ws->NumPairs(); ++p) {
        if (ws->PairValid(p)) {
          if (ws->Distance(p) < dmin) {
            const auto& caps = spec_->Spec().capsules;
            r.deepest = caps[ws->Pair(p).capsule_a].name + "|" + caps[ws->Pair(p).capsule_b].name;
            r.deepest_node = k;
          }
          dmin = std::min(dmin, ws->Distance(p));
        }
      }
    }
    return r;
  }
};

// The section's arm_torso group: μ 1500, δ 0.01, s 0. The reference rolls
// both upper arms 0.6 rad into the trunk; without the barrier the plan
// follows it into the capsules, with it the head of the plan stays out of
// them (d ≥ s = 0; the band δ is where the barrier and the arm weight
// balance). The terminal node carries no barrier (a running cost only) and
// its weight pulls the last nodes in: reported, not gated.
TEST_F(CapsuleBarrierSolve, AnArmPulledIntoTheTrunkStaysOutOfIt) {
  {
    const auto ws = Measure({"arm_torso"}, stand_);
    double d0 = std::numeric_limits<double>::infinity();
    for (std::size_t p = 0; p < ws->NumPairs(); ++p) {
      d0 = std::min(d0, ws->Distance(p));
    }
    std::printf("[report] stand: smallest arm_torso distance %.4f m\n", d0);
    ASSERT_GT(d0, 0.01);  // the start is outside the band
  }
  Eigen::VectorXd q_ref = stand_;
  SetJoint(q_ref, "left_shoulder_roll_joint", -0.6);
  SetJoint(q_ref, "right_shoulder_roll_joint", 0.6);
  const PlanDistances off = Plan(q_ref, YAML::Node());
  const PlanDistances on = Plan(q_ref, tu::SelfCollisionSection(true, false));
  std::printf(
      "[report] arms pulled in: smallest planned arm_torso distance, nodes 1..N/2 / running nodes "
      "/ "
      "terminal: off %.4f / %.4f / %.4f m (converged %d), on %.4f / %.4f / %.4f m (converged %d); "
      "s + delta = 0.0100 m\n",
      off.head, off.running, off.terminal, off.converged ? 1 : 0, on.head, on.running, on.terminal,
      on.converged ? 1 : 0);
  std::printf("[report] deepest pair: off %s (node %d), on %s (node %d)\n", off.deepest.c_str(),
              off.deepest_node, on.deepest.c_str(), on.deepest_node);
  RecordProperty("planned_head_distance_off", std::to_string(off.head));
  RecordProperty("planned_head_distance_on", std::to_string(on.head));
  RecordProperty("planned_running_distance_on", std::to_string(on.running));
  RecordProperty("planned_terminal_distance_on", std::to_string(on.terminal));
  ASSERT_LT(off.head, -0.01);  // the reference really drives the arms into the trunk
  EXPECT_GE(on.head, 0.0);
}

}  // namespace
