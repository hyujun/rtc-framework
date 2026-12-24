// HandJointController: the feedforward lane and the reference lane. The wire
// torque is the hand's gravity term at the measured pose, loop closures
// included, under the header's hold policy. The oracles share nothing with the
// RT handle:
//   - closed chain gravity: ∂U/∂q_a by central differences on the configurations
//     the non-RT ClosedChainHandle converges to;
//   - closed chain inertia: G_fdᵀ·M_full·G_fd, G_fd by central differences of
//     that projection, M_full·x by RNEA at zero velocity;
//   - plain tree: pinocchio gravity / RNEA on the tree model by joint NAME;
//   - q̈_ref: second difference of the reference put on the wire.
#include "hand_joint_test_rig.hpp"
#include "integrated_bringup/support/controller_log_registration.hpp"
#include "rtc_base/testing/isolated_session_dir.hpp"
#include "rtc_controllers/params/dynamics_feedforward_params.hpp"
#include "rtc_urdf_bridge/closed_chain_handle.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/energy.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifndef RTC_DEMO_SHARED_CONFIG_DIR
#error "RTC_DEMO_SHARED_CONFIG_DIR must be defined by CMake"
#endif

namespace {

using namespace hand_joint_rig;  // NOLINT(google-build-using-namespace)
using integrated_bringup::HandJointMode;
using integrated_bringup::HandJointModeName;
using integrated_bringup::JointFeedforwardLogPod;
using integrated_bringup::ParseHandJointConfig;
using integrated_bringup::ParseHandJointMode;

using LifecycleReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

std::size_t NDof(const HandJointController& ctrl) {
  return static_cast<std::size_t>(ctrl.Dof());
}

/// One tick on the measurement `q`.
ControllerOutput Step(HandJointController& ctrl, const std::vector<double>& q, std::uint64_t t,
                      bool valid = true) {
  return ctrl.Compute(MakeState(q, valid, t));
}

/// Largest |inertia term| of the last tick.
double PeakInertiaTerm(const HandJointController& ctrl) {
  double peak = 0.0;
  for (std::size_t i = 0; i < NDof(ctrl); ++i) {
    peak = std::max(peak, std::abs(ctrl.LastInertiaTerm()[i]));
  }
  return peak;
}

std::map<std::string, double> ByName(const std::vector<std::string>& names,
                                     const std::vector<double>& values) {
  std::map<std::string, double> out;
  for (std::size_t i = 0; i < names.size(); ++i) {
    out[names[i]] = values[i];
  }
  return out;
}

void SetMode(HandJointController& ctrl, HandJointMode mode) {
  auto gains = ctrl.GetGains();
  gains.mode = mode;
  ctrl.SetGains(gains);
}

constexpr double kTauTol = 1e-4;  // N·m, the pre-registered oracle tolerance

std::size_t IndexOf(const std::vector<std::string>& names, const std::string& name) {
  const auto it = std::find(names.begin(), names.end(), name);
  EXPECT_NE(it, names.end()) << name;
  return static_cast<std::size_t>(it - names.begin());
}

// Closed-chain oracle ∂U/∂q_a: by independent-joint name in and out.
std::map<std::string, double> PotentialGradient(const Rig& rig,
                                                const std::map<std::string, double>& q_by_name) {
  const auto model = rig.builder->GetFullModel();
  rub::ClosedChainHandle oracle(model, rig.builder->GetConstraintModels(),
                                rig.builder->GetClosureActuatedJointIds(), {});
  const std::vector<std::string> indep = oracle.GetIndependentJointNames();
  std::vector<double> q_a(indep.size());
  for (std::size_t k = 0; k < indep.size(); ++k) {
    q_a[k] = q_by_name.at(indep[k]);
  }
  pinocchio::Data data(*model);
  auto energy = [&](const std::vector<double>& q) {
    const auto st = oracle.Update(q);
    EXPECT_TRUE(st.converged) << "oracle projection did not converge";
    return pinocchio::computePotentialEnergy(*model, data, oracle.GetFullConfiguration());
  };
  constexpr double h = 1e-5;
  std::map<std::string, double> grad;
  for (std::size_t k = 0; k < indep.size(); ++k) {
    std::vector<double> plus = q_a;
    std::vector<double> minus = q_a;
    plus[k] += h;
    minus[k] -= h;
    const double up = energy(plus);
    const double um = energy(minus);
    grad[indep[k]] = (up - um) / (2.0 * h);
  }
  return grad;
}

// Closed-chain inertia oracle G_fdᵀ·M_full·G_fd·a, by independent-joint name.
std::map<std::string, double> ReducedInertiaTimes(const Rig& rig,
                                                  const std::map<std::string, double>& q_by_name,
                                                  const std::map<std::string, double>& a_by_name) {
  const auto model = rig.builder->GetFullModel();
  rub::ClosedChainHandle oracle(model, rig.builder->GetConstraintModels(),
                                rig.builder->GetClosureActuatedJointIds(), {});
  const std::vector<std::string> indep = oracle.GetIndependentJointNames();
  const auto na = static_cast<Eigen::Index>(indep.size());
  std::vector<double> q_a(indep.size());
  Eigen::VectorXd a(na);
  for (std::size_t k = 0; k < indep.size(); ++k) {
    q_a[k] = q_by_name.at(indep[k]);
    a[static_cast<Eigen::Index>(k)] = a_by_name.at(indep[k]);
  }
  auto project = [&](const std::vector<double>& q) {
    const auto st = oracle.Update(q);
    EXPECT_TRUE(st.converged) << "oracle projection did not converge";
    return Eigen::VectorXd(oracle.GetFullConfiguration());
  };
  const Eigen::VectorXd q_full = project(q_a);
  // G_fd: column k = ∂q_full/∂q_a[k], central differences on the manifold.
  constexpr double h = 1e-5;
  Eigen::MatrixXd g_fd(model->nv, na);
  for (Eigen::Index k = 0; k < na; ++k) {
    std::vector<double> plus = q_a;
    std::vector<double> minus = q_a;
    plus[static_cast<std::size_t>(k)] += h;
    minus[static_cast<std::size_t>(k)] -= h;
    const Eigen::VectorXd qp = project(plus);
    const Eigen::VectorXd qm = project(minus);
    g_fd.col(k) = pinocchio::difference(*model, qm, qp) / (2.0 * h);
  }
  // M_full · x = RNEA(q, 0, x) − RNEA(q, 0, 0).
  pinocchio::Data data(*model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model->nv);
  const Eigen::VectorXd a_full = g_fd * a;
  const Eigen::VectorXd m_a_full = pinocchio::rnea(*model, data, q_full, zero, a_full);
  const Eigen::VectorXd g_full = pinocchio::rnea(*model, data, q_full, zero, zero);
  const Eigen::VectorXd tau_a = g_fd.transpose() * (m_a_full - g_full);
  std::map<std::string, double> out;
  for (std::size_t k = 0; k < indep.size(); ++k) {
    out[indep[k]] = tau_a[static_cast<Eigen::Index>(k)];
  }
  return out;
}

/// A goal off `q` by a different amount and sign per joint: a swapped joint or
/// dropped off-diagonal term changes the inertia torque.
std::vector<double> StaggeredGoal(const std::vector<double>& q) {
  std::vector<double> goal = q;
  for (std::size_t i = 0; i < goal.size(); ++i) {
    goal[i] += 0.1 * static_cast<double>(1 + i % 3) * (i % 2 == 0 ? 1.0 : -1.0);
  }
  return goal;
}

/// Three ticks into a goal: the middle one is judged, the outer two give the
/// reference's second difference.
struct MidMotion {
  std::vector<double> q_ref_prev, q_ref, q_ref_next;
  std::vector<double> qdd, tau_m, tau_ff, g;
  // The tick record of the judged tick.
  std::vector<double> log_qdd, log_tau_inertia;
  double log_inertia_gain{0.0};
};

MidMotion RunIntoAGoal(HandJointController& ctrl, const std::vector<double>& q, std::uint64_t t0,
                       int ticks_in = 15) {
  ctrl.SetDeviceTarget(0, StaggeredGoal(q));
  MidMotion m;
  const auto n = static_cast<std::size_t>(ctrl.Dof());
  auto refs = [&](const ControllerOutput& out) {
    std::vector<double> r(n);
    for (std::size_t i = 0; i < n; ++i) {
      r[i] = out.devices[0].commands[i];
    }
    return r;
  };
  for (int k = 0; k <= ticks_in + 1; ++k) {
    const ControllerOutput out =
        ctrl.Compute(MakeState(q, true, t0 + static_cast<std::uint64_t>(k)));
    EXPECT_TRUE(ctrl.LastTick().traj_active) << "the goal ended before tick " << k;
    if (k == ticks_in - 1) {
      m.q_ref_prev = refs(out);
    } else if (k == ticks_in) {
      m.q_ref = refs(out);
      const auto qdd = ctrl.LastReferenceAcceleration();
      const auto tm = ctrl.LastInertiaTerm();
      m.qdd.assign(qdd.begin(), qdd.end());
      m.tau_m.assign(tm.begin(), tm.end());
      const auto& tick = ctrl.LastTick();
      for (std::size_t i = 0; i < n; ++i) {
        m.tau_ff.push_back(tick.tau_ff[i]);
        m.g.push_back(tick.g[i]);
        m.log_qdd.push_back(tick.qdd_ref[i]);
        m.log_tau_inertia.push_back(tick.tau_inertia[i]);
      }
      m.log_inertia_gain = tick.inertia_gain;
    } else if (k == ticks_in + 1) {
      m.q_ref_next = refs(out);
    }
  }
  return m;
}

/// q̈_ref is the second difference of the wire reference (O(dt²) truncation).
void ExpectAccelerationIsTheReferences(const MidMotion& m) {
  double scale = 0.0;
  for (const double a : m.qdd) {
    scale = std::max(scale, std::abs(a));
  }
  ASSERT_GT(scale, 1.0) << "rad/s² — the judged tick is not inside the motion";
  for (std::size_t i = 0; i < m.qdd.size(); ++i) {
    const double fd = (m.q_ref_next[i] - 2.0 * m.q_ref[i] + m.q_ref_prev[i]) / (kDt * kDt);
    EXPECT_NEAR(m.qdd[i], fd, 1e-3 * scale) << i;
  }
}

TEST(HandJointConfigure, ClosedChainRigWires) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  EXPECT_EQ(ctrl->ConfigError(), "") << ctrl->ConfigError();
  EXPECT_TRUE(ctrl->ClosedChainActive());
  EXPECT_EQ(ctrl->Dof(), 10);
  EXPECT_EQ(ctrl->GetCommandType(), rtc::CommandType::kPdFeedforward);
  // The bound is min(YAML 10, device 3) on every joint.
  for (const double b : ctrl->TorqueBounds()) {
    EXPECT_DOUBLE_EQ(b, 3.0);
  }
}

TEST(HandJointConfigure, PlainTreeRigWires) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  EXPECT_EQ(ctrl->ConfigError(), "") << ctrl->ConfigError();
  EXPECT_FALSE(ctrl->ClosedChainActive());
  EXPECT_EQ(ctrl->Dof(), 10);
}

TEST(HandJointConfigure, AMissingIndependentJointIsRefused) {
  Rig rig = ClosedRig();
  std::vector<std::string> short_roster = kClosedJoints;
  short_roster.pop_back();  // ring_mcp_fe_joint drives a loop: the projection cannot be fed
  rig.devices[kGroup] = Device(short_roster, 3.0);
  auto ctrl = BringUp(rig);
  EXPECT_NE(ctrl->ConfigError().find("ring_mcp_fe_joint"), std::string::npos)
      << ctrl->ConfigError();
}

TEST(HandJointConfigure, APlainDeviceThatDoesNotCoverTheTreeIsRefused) {
  Rig rig = PlainRig();
  std::vector<std::string> short_roster = kPlainJoints;
  short_roster.pop_back();
  rig.devices[kGroup] = Device(short_roster, 3.0);
  auto ctrl = BringUp(rig);
  EXPECT_FALSE(ctrl->ConfigError().empty());
}

TEST(HandJointConfigure, TheYamlRefusesWhatItCannotRun) {
  const Rig rig = ClosedRig();
  auto make = [&](const std::string& yaml) {
    auto ctrl = std::make_unique<HandJointController>("");
    ctrl->SetSystemModelConfig(rig.model);
    ctrl->SetSharedModelBuilder(rig.builder);
    ctrl->SetControlRate(1.0 / kDt);
    ctrl->LoadConfig(YAML::Load(yaml));
  };
  EXPECT_THROW(make(Yaml(10.0, true, 1.0, "position")), std::runtime_error);
  // The inertia gain is bounded like the gravity gain.
  EXPECT_THROW(make(Yaml(10.0, true, 1.0, "pd_feedforward", 2.5)), std::runtime_error);
  EXPECT_NO_THROW(make(Yaml(10.0, true, 1.0, "pd_feedforward", 2.0)));
  EXPECT_THROW(make(Yaml(10.0, true, 1.0, "torque")), std::runtime_error);
  // No max_abs: the bound is required.
  std::string no_bound = Yaml();
  no_bound.erase(no_bound.find("  max_abs:"), std::string("  max_abs: 10.000000\n").size());
  EXPECT_THROW(make(no_bound), std::runtime_error);
  // Two groups: this controller speaks for one.
  std::string two =
      Yaml() +
      "  other:\n    subscribe:\n      - topic: \"other/joint_goal\"\n        role: \"target\"\n";
  EXPECT_THROW(make(two), std::runtime_error);
  EXPECT_NO_THROW(make(Yaml()));
}

// Old spellings (gravity_ff.gain → dynamics_feedforward.gravity_gain) must stop
// at configure: the old key would otherwise silently leave k_g at its seed.
TEST(HandJointConfigure, StaleFeedforwardSpellingsAreRefused) {
  const std::string good = Yaml();
  ASSERT_NO_THROW((void)ParseHandJointConfig(YAML::Load(good)));
  auto replaced = [&](const std::string& from, const std::string& to) {
    std::string y = good;
    const auto at = y.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    return at == std::string::npos ? y : y.replace(at, from.size(), to);
  };
  auto message = [](const std::string& yaml) {
    try {
      (void)ParseHandJointConfig(YAML::Load(yaml));
    } catch (const std::runtime_error& e) {
      return std::string(e.what());
    }
    return std::string("no throw");
  };
  const std::string old_block = message(replaced("dynamics_feedforward:", "gravity_ff:"));
  EXPECT_NE(old_block.find("dynamics_feedforward"), std::string::npos) << old_block;
  const std::string old_key = message(replaced("  gravity_gain:", "  gain:"));
  EXPECT_NE(old_key.find("dynamics_feedforward.gain is not a key"), std::string::npos) << old_key;
}

TEST(HandJointConfigure, TaskGoalsAreNotAccepted) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  EXPECT_TRUE(ctrl->AcceptedGoalKinds(0).joint);
  EXPECT_FALSE(ctrl->AcceptedGoalKinds(0).task);
}

TEST(HandJointFeedforward, ClosedChainTorqueIsThePotentialEnergyGradient) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  const ControllerOutput out = TickUntilFresh(*ctrl, rig.q);
  const auto& tick = ctrl->LastTick();
  ASSERT_TRUE(tick.model_fresh && !tick.held && !tick.singular)
      << "held_ticks=" << tick.held_ticks << " closure_error=" << tick.closure_error;
  ASSERT_TRUE(tick.ff_finite);
  EXPECT_EQ(out.command_type, rtc::CommandType::kPdFeedforward);

  const auto q_by_name = ByName(rig.joints, rig.q);
  const auto grad = PotentialGradient(rig, q_by_name);
  double largest = 0.0;
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const double want = grad.at(rig.joints[i]);
    EXPECT_NEAR(out.devices[0].feedforward[i], want, kTauTol) << rig.joints[i];
    EXPECT_NEAR(tick.tau_ff[i], want, kTauTol) << rig.joints[i];
    EXPECT_DOUBLE_EQ(tick.g[i], tick.tau_ff[i]) << "gain 1, no clamp: g == tau";
    largest = std::max(largest, std::abs(want));
  }
  // Non-vacuity: the pose actually loads the hand.
  EXPECT_GT(largest, 10.0 * kTauTol);
}

TEST(HandJointFeedforward, TheLoopsChangeTheTorque) {
  // Tree-only gravity (no constraint forces) must differ from the reduced g_a, or
  // the closed-chain path is a detour. Oracle side only.
  const Rig rig = ClosedRig();
  const auto model = rig.builder->GetFullModel();
  rub::ClosedChainHandle oracle(model, rig.builder->GetConstraintModels(),
                                rig.builder->GetClosureActuatedJointIds(), {});
  const std::vector<std::string> indep = oracle.GetIndependentJointNames();
  std::vector<double> q_a(indep.size(), kClosedQ);
  ASSERT_TRUE(oracle.Update(q_a).converged);
  pinocchio::Data data(*model);
  const Eigen::VectorXd g_full =
      pinocchio::computeGeneralizedGravity(*model, data, oracle.GetFullConfiguration());
  const auto grad = PotentialGradient(rig, ByName(indep, q_a));
  double max_gap = 0.0;
  for (const auto& name : indep) {
    const auto jid = model->getJointId(name);
    const double tree_term = g_full[static_cast<Eigen::Index>(model->joints[jid].idx_v())];
    max_gap = std::max(max_gap, std::abs(tree_term - grad.at(name)));
  }
  EXPECT_GT(max_gap, 10.0 * kTauTol) << "the loops carry no weight on this fixture";
}

TEST(HandJointFeedforward, PlainTreeTorqueIsPinocchioGravityInDeviceOrder) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  const ControllerOutput out = TickUntilFresh(*ctrl, rig.q, 5);
  ASSERT_TRUE(ctrl->LastTick().model_fresh);

  const auto model = rig.builder->GetTreeModel(kGroup);
  Eigen::VectorXd q = pinocchio::neutral(*model);
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    q[static_cast<Eigen::Index>(model->joints[model->getJointId(rig.joints[i])].idx_q())] =
        rig.q[i];
  }
  pinocchio::Data data(*model);
  const Eigen::VectorXd g = pinocchio::computeGeneralizedGravity(*model, data, q);
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const auto vi =
        static_cast<Eigen::Index>(model->joints[model->getJointId(rig.joints[i])].idx_v());
    EXPECT_NEAR(out.devices[0].feedforward[i], g[vi], 1e-9) << rig.joints[i];
  }
  // Fingertip poses: valid and root-relative on the plain path too.
  for (std::size_t f = 0; f < kPlainTips.size(); ++f) {
    EXPECT_TRUE(out.task_link_pose_valid[f]) << f;
  }
}

TEST(HandJointInertia, ClosedChainTermIsTheReducedInertiaTimesTheReferenceAcceleration) {
  const Rig rig = ClosedRig(Yaml(10.0, true, 1.0, "pd_feedforward", 1.0));
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  ASSERT_DOUBLE_EQ(ctrl->GetGains().inertia_gain, 1.0) << "the YAML key reaches the tick";
  (void)TickUntilFresh(*ctrl, rig.q);
  // Let the projection settle (it refines by a Newton step per tick).
  for (std::uint64_t t = 3000; t < 3100; ++t) {
    (void)Step(*ctrl, rig.q, t);
  }
  // At rest the term is 0 and the torque is gravity alone.
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(ctrl->LastInertiaTerm()[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(ctrl->LastTick().tau_ff[ui], ctrl->LastTick().g[ui]) << ui;
  }
  // The measurement stays at rig.q, so M is the one at rig.q throughout.
  const MidMotion m = RunIntoAGoal(*ctrl, rig.q, 3100);
  ExpectAccelerationIsTheReferences(m);
  const auto want = ReducedInertiaTimes(rig, ByName(rig.joints, rig.q), ByName(rig.joints, m.qdd));
  double scale = 0.0;
  for (const auto& [name, v] : want) {
    scale = std::max(scale, std::abs(v));
  }
  ASSERT_GT(scale, 1e-6) << "N·m — the fixture's inertia term is too small to judge";
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    EXPECT_NEAR(m.tau_m[i], want.at(rig.joints[i]), 1e-3 * scale) << rig.joints[i];
    // Gains 1, no clamp: the wire is the sum of the two terms.
    EXPECT_DOUBLE_EQ(m.tau_ff[i], m.g[i] + m.tau_m[i]) << rig.joints[i];
    // And the tick record says so: tau_ff = k_g · g + tau_inertia off one row.
    EXPECT_DOUBLE_EQ(m.log_qdd[i], m.qdd[i]) << rig.joints[i];
    EXPECT_DOUBLE_EQ(m.log_tau_inertia[i], m.tau_m[i]) << rig.joints[i];
  }
  EXPECT_DOUBLE_EQ(m.log_inertia_gain, 1.0);
}

TEST(HandJointInertia, PlainTreeTermIsPinocchioInertiaInDeviceOrder) {
  const Rig rig = PlainRig(Yaml(10.0, true, 1.0, "pd_feedforward", 1.0));
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  const MidMotion m = RunIntoAGoal(*ctrl, rig.q, 100);
  ExpectAccelerationIsTheReferences(m);
  const auto model = rig.builder->GetTreeModel(kGroup);
  Eigen::VectorXd q = pinocchio::neutral(*model);
  Eigen::VectorXd a = Eigen::VectorXd::Zero(model->nv);
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const auto& joint = model->joints[model->getJointId(rig.joints[i])];
    q[static_cast<Eigen::Index>(joint.idx_q())] = rig.q[i];
    a[static_cast<Eigen::Index>(joint.idx_v())] = m.qdd[i];
  }
  pinocchio::Data data(*model);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(model->nv);
  const Eigen::VectorXd ma = pinocchio::rnea(*model, data, q, zero, a);
  const Eigen::VectorXd g = pinocchio::rnea(*model, data, q, zero, zero);
  double scale = 0.0;
  for (std::size_t i = 0; i < rig.joints.size(); ++i) {
    const auto vi =
        static_cast<Eigen::Index>(model->joints[model->getJointId(rig.joints[i])].idx_v());
    const double want = ma[vi] - g[vi];
    scale = std::max(scale, std::abs(want));
    EXPECT_NEAR(m.tau_m[i], want, 1e-9) << rig.joints[i];
    EXPECT_DOUBLE_EQ(m.tau_ff[i], m.g[i] + m.tau_m[i]) << rig.joints[i];
  }
  EXPECT_GT(scale, 1e-6) << "N·m — the fixture's inertia term is too small to judge";
}

TEST(HandJointInertia, GainZeroIsGravityAloneThroughAMotion) {
  // The shipped default: through a goal the wire is k_g·g bit for bit.
  for (const bool closed : {true, false}) {
    const Rig rig = closed ? ClosedRig() : PlainRig();
    auto ctrl = BringUp(rig);
    ASSERT_DOUBLE_EQ(ctrl->GetGains().inertia_gain, 0.0) << "absent key → 0";
    (void)TickUntilFresh(*ctrl, rig.q);
    const MidMotion m = RunIntoAGoal(*ctrl, rig.q, 3000);
    ASSERT_FALSE(m.tau_ff.empty());
    EXPECT_DOUBLE_EQ(m.log_inertia_gain, 0.0) << closed;
    for (std::size_t i = 0; i < m.tau_ff.size(); ++i) {
      EXPECT_DOUBLE_EQ(m.tau_m[i], 0.0) << closed << " " << i;
      EXPECT_DOUBLE_EQ(m.tau_ff[i], m.g[i]) << closed << " " << i;
      EXPECT_DOUBLE_EQ(m.log_tau_inertia[i], 0.0) << closed << " " << i;
    }
  }
}

TEST(HandJointInertia, AnUnreadableTickFreezesTheReferenceAtRest) {
  // Unreadable mid-motion: the frozen reference is at rest (q̈_ref and inertia
  // term 0), the gravity term is held; both resume when the device is back.
  for (const bool closed : {true, false}) {
    const std::string yaml = Yaml(10.0, true, 1.0, "pd_feedforward", 1.0);
    const Rig rig = closed ? ClosedRig(yaml) : PlainRig(yaml);
    auto ctrl = BringUp(rig);
    (void)TickUntilFresh(*ctrl, rig.q);
    (void)RunIntoAGoal(*ctrl, rig.q, 3000);
    for (std::uint64_t t = 3100; t < 3110; ++t) {
      const ControllerOutput frozen = Step(*ctrl, rig.q, t, false);
      ASSERT_FALSE(ctrl->LastTick().readable);
      ASSERT_TRUE(ctrl->LastTick().traj_active) << "the trajectory is paused, not dropped";
      for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
        EXPECT_DOUBLE_EQ(ctrl->LastReferenceAcceleration()[ui], 0.0) << closed << " " << ui;
        EXPECT_DOUBLE_EQ(ctrl->LastInertiaTerm()[ui], 0.0) << closed << " " << ui;
        // Gain 1, no clamp, no inertia: the wire is the held gravity term.
        EXPECT_DOUBLE_EQ(frozen.devices[0].feedforward[ui], ctrl->LastTick().g[ui])
            << closed << " " << ui;
      }
    }
    (void)Step(*ctrl, rig.q, 3110);
    ASSERT_TRUE(ctrl->LastTick().traj_active);
    EXPECT_GT(PeakInertiaTerm(*ctrl), 0.0) << closed;
  }
}

TEST(HandJointInertia, HoldPolicy) {
  const Rig rig = ClosedRig(Yaml(10.0, true, 1.0, "pd_feedforward", 1.0));
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q);
  (void)RunIntoAGoal(*ctrl, rig.q, 3000);
  // Non-finite measurement mid-motion: the projection holds the model terms;
  // q̈_ref is still the running reference's.
  std::vector<double> bad = rig.q;
  bad[3] = std::numeric_limits<double>::quiet_NaN();
  (void)Step(*ctrl, bad, 3100);
  ASSERT_TRUE(ctrl->LastTick().held);
  ASSERT_TRUE(ctrl->LastTick().traj_active);
  EXPECT_GT(PeakInertiaTerm(*ctrl), 0.0)
      << "the term follows the reference through a held projection";
  // damping_feedforward: no trajectory, so no inertia term — gravity alone.
  SetMode(*ctrl, HandJointMode::kDampingFeedforward);
  (void)TickUntilFresh(*ctrl, rig.q);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(ctrl->LastInertiaTerm()[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(ctrl->LastReferenceAcceleration()[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(ctrl->LastTick().tau_ff[ui], ctrl->LastTick().g[ui]) << ui;
  }
  // Back to tracking (re-seeded at rest), into a goal, then E-STOP: every term 0.
  SetMode(*ctrl, HandJointMode::kTracking);
  (void)Step(*ctrl, rig.q, 3103);
  (void)RunIntoAGoal(*ctrl, rig.q, 3200);
  ctrl->TriggerEstop();
  const ControllerOutput stop = Step(*ctrl, rig.q, 3300);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(stop.devices[0].feedforward[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(ctrl->LastInertiaTerm()[ui], 0.0) << ui;
  }
}

TEST(HandJointInertia, TheGainTakesEffectOnTheTickItIsSet) {
  // Gain 0 → 1 → 0 mid-motion acts on that very tick: EvaluateModel and the law
  // read the same tick's gains.
  for (const bool closed : {true, false}) {
    const Rig rig = closed ? ClosedRig() : PlainRig();
    auto ctrl = BringUp(rig);
    (void)TickUntilFresh(*ctrl, rig.q);
    (void)RunIntoAGoal(*ctrl, rig.q, 3000);
    auto gains = ctrl->GetGains();
    gains.inertia_gain = 1.0;
    ctrl->SetGains(gains);
    (void)Step(*ctrl, rig.q, 3100);
    ASSERT_TRUE(ctrl->LastTick().traj_active);
    EXPECT_GT(PeakInertiaTerm(*ctrl), 0.0) << closed;
    gains.inertia_gain = 0.0;
    ctrl->SetGains(gains);
    (void)Step(*ctrl, rig.q, 3101);
    for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
      EXPECT_DOUBLE_EQ(ctrl->LastInertiaTerm()[ui], 0.0) << closed << " " << ui;
      EXPECT_DOUBLE_EQ(ctrl->LastTick().tau_ff[ui], ctrl->LastTick().g[ui]) << closed << " " << ui;
    }
  }
}

TEST(HandJointHold, ZeroBeforeTheFirstValidTermThenTheLastValueThroughAHeldTick) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  // Tick 1: the projection walks in from its seed (held): torque 0, not finite.
  ControllerOutput out = Step(*ctrl, rig.q, 1);
  EXPECT_TRUE(ctrl->LastTick().held) << "the fixture's first tick is expected to walk in";
  EXPECT_FALSE(ctrl->LastTick().ff_finite);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(out.devices[0].feedforward[ui], 0.0);
  }
  // Converge.
  out = TickUntilFresh(*ctrl, rig.q);
  ASSERT_TRUE(ctrl->LastTick().model_fresh);
  std::vector<double> held_tau(static_cast<std::size_t>(ctrl->Dof()));
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    held_tau[ui] = out.devices[0].feedforward[ui];
  }
  // An unreadable tick: the last torque and the last reference stay.
  const ControllerOutput held = Step(*ctrl, rig.q, 900, false);
  EXPECT_FALSE(ctrl->LastTick().readable);
  EXPECT_FALSE(ctrl->LastTick().model_fresh);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(held.devices[0].feedforward[ui], held_tau[ui]);
    EXPECT_DOUBLE_EQ(held.devices[0].commands[ui], out.devices[0].commands[ui]);
  }
  // A non-finite measurement: the projection holds, the torque stays.
  std::vector<double> bad = rig.q;
  bad[3] = std::numeric_limits<double>::quiet_NaN();
  const ControllerOutput nan_tick = Step(*ctrl, bad, 901);
  EXPECT_TRUE(ctrl->LastTick().held);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(nan_tick.devices[0].feedforward[ui], held_tau[ui]);
  }
}

TEST(HandJointHold, TheEnableSwitchZeroesTheTorqueAndKeepsTheLane) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q);
  auto gains = ctrl->GetGains();
  gains.ff_enabled = false;
  ctrl->SetGains(gains);
  const ControllerOutput off = Step(*ctrl, rig.q, 1000);
  EXPECT_EQ(off.command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_FALSE(ctrl->LastTick().ff_enabled);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(off.devices[0].feedforward[ui], 0.0);
  }
  gains.ff_enabled = true;
  gains.gravity_gain = 0.5;
  ctrl->SetGains(gains);
  const ControllerOutput half = Step(*ctrl, rig.q, 1001);
  const auto& tick = ctrl->LastTick();
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_NEAR(half.devices[0].feedforward[ui], 0.5 * tick.g[ui], 1e-12);
  }
}

TEST(HandJointHold, TheBoundClampsAndIsVisibleInTheRecord) {
  // A bound far below the gravity term: every loaded joint is clamped to it.
  const Rig rig = ClosedRig(Yaml(/*max_abs=*/1e-4));
  auto ctrl = BringUp(rig);
  const ControllerOutput out = TickUntilFresh(*ctrl, rig.q);
  const auto& tick = ctrl->LastTick();
  ASSERT_TRUE(tick.ff_finite);
  EXPECT_NE(tick.clamped_mask, 0u);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_LE(std::abs(out.devices[0].feedforward[ui]), 1e-4 + 1e-15);
    if (std::abs(tick.g[ui]) > 1e-4) {
      EXPECT_TRUE((tick.clamped_mask >> ui) & 1u) << ui;
    }
  }
}

TEST(HandJointHold, EstopHoldsTheMeasurementZeroesTheTorqueAndReseedsOnRelease) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q);
  // A goal under way, then E-STOP.
  std::vector<double> goal = rig.q;
  for (double& v : goal) {
    v += 0.1;
  }
  ctrl->SetDeviceTarget(0, goal);
  (void)Step(*ctrl, rig.q, 2000);
  ASSERT_TRUE(ctrl->LastTick().traj_active);
  ctrl->TriggerEstop();
  std::vector<double> moved = rig.q;
  moved[0] += 0.02;
  const ControllerOutput stop = Step(*ctrl, moved, 2001);
  EXPECT_TRUE(ctrl->LastTick().estop);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(stop.devices[0].commands[ui], moved[ui]);
    EXPECT_DOUBLE_EQ(stop.devices[0].feedforward[ui], 0.0);
  }
  // A goal sent during the E-STOP is dropped, not applied on release.
  ctrl->SetDeviceTarget(0, goal);
  (void)Step(*ctrl, moved, 2002);
  ctrl->ClearEstop();
  const ControllerOutput released = Step(*ctrl, moved, 2003);
  EXPECT_FALSE(ctrl->LastTick().estop);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(released.devices[0].commands[ui], moved[ui]);
  }
  // The torque comes back on its own once the projection is fresh again.
  (void)TickUntilFresh(*ctrl, moved);
  EXPECT_TRUE(ctrl->LastTick().ff_finite);
}

TEST(HandJointGoals, AGoalIsFollowedToTheClampedTargetAndAShortOneIsRefused) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  // A short goal: refused and counted.
  const std::vector<double> short_goal(5, 0.1);
  ctrl->SetDeviceTarget(0, short_goal);
  (void)Step(*ctrl, rig.q, 10);
  EXPECT_EQ(ctrl->GoalRejectCount(), 1u);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  // A full goal, one entry beyond the device limit (+3): reached, clamped.
  std::vector<double> goal = rig.q;
  for (double& v : goal) {
    v += 0.5;
  }
  goal[2] = 5.0;
  ctrl->SetDeviceTarget(0, goal);
  ControllerOutput out{};
  for (std::uint64_t t = 11; t < 11 + 5000; ++t) {
    out = Step(*ctrl, rig.q, t);
    if (!ctrl->LastTick().traj_active && t > 12) {
      break;
    }
  }
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    const double want = std::min(goal[ui], 3.0);
    EXPECT_DOUBLE_EQ(out.devices[0].commands[ui], want) << ui;
    EXPECT_DOUBLE_EQ(out.devices[0].goal_positions[ui], want) << ui;
  }
}

TEST(HandJointGoals, TheReferenceSpeedIsBoundedByTheCap) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  // SetGains is the raw path (the parameter callback would refuse): the tick
  // clamps a speed above the cap.
  auto gains = ctrl->GetGains();
  gains.trajectory_speed = 50.0;
  ctrl->SetGains(gains);
  std::vector<double> goal = rig.q;
  goal[0] += 2.0;  // 2 rad; peak 15/8 × 2 / T must stay ≤ 4 (the rig's device rating)
  ctrl->SetDeviceTarget(0, goal);
  double prev = rig.q[0];
  double max_step = 0.0;
  for (std::uint64_t t = 1; t < 2000; ++t) {
    const ControllerOutput out = Step(*ctrl, rig.q, t);
    max_step = std::max(max_step, std::abs(out.devices[0].commands[0] - prev));
    prev = out.devices[0].commands[0];
    if (!ctrl->LastTick().traj_active && t > 2) {
      break;
    }
  }
  EXPECT_LE(max_step / kDt, 4.0 + 1e-6);
  EXPECT_GT(max_step / kDt, 1.0);  // and it did move
}

TEST(HandJointGoals, APerJointDeviceRatingBelowTheYamlCapBoundsThatJoint) {
  Rig rig = PlainRig();
  // Joint 0 rated at 0.5 rad/s, the others at the rig's 4.
  rig.devices[kGroup].joint_limits->max_velocity[0] = 0.5;
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  std::vector<double> goal = rig.q;
  goal[0] += 1.0;
  goal[1] += 1.0;
  ctrl->SetDeviceTarget(0, goal);
  double prev0 = rig.q[0];
  double prev1 = rig.q[1];
  double step0 = 0.0;
  double step1 = 0.0;
  for (std::uint64_t t = 1; t < 5000; ++t) {
    const ControllerOutput out = Step(*ctrl, rig.q, t);
    step0 = std::max(step0, std::abs(out.devices[0].commands[0] - prev0));
    step1 = std::max(step1, std::abs(out.devices[0].commands[1] - prev1));
    prev0 = out.devices[0].commands[0];
    prev1 = out.devices[0].commands[1];
    if (!ctrl->LastTick().traj_active && t > 2) {
      break;
    }
  }
  // One duration for every joint: the slow joint's cap stretches joint 1 too.
  EXPECT_LE(step0 / kDt, 0.5 + 1e-6);
  EXPECT_LE(step1 / kDt, 0.5 + 1e-6);
  EXPECT_GT(step0 / kDt, 0.1);
}

TEST(HandJointGoals, AGoalJustAheadAtPeakSpeedIsReachedWithinTheCap) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  std::vector<double> goal = rig.q;
  goal[0] += 2.0;
  ctrl->SetDeviceTarget(0, goal);
  // Run to roughly the peak of the first quintic, then retarget close by.
  double prev = rig.q[0];
  for (std::uint64_t t = 1; t < 260; ++t) {
    prev = Step(*ctrl, rig.q, t).devices[0].commands[0];
  }
  std::vector<double> near = rig.q;
  near[0] = prev + 0.01;
  ctrl->SetDeviceTarget(0, near);
  double max_step = 0.0;
  for (std::uint64_t t = 260; t < 3000; ++t) {
    const ControllerOutput out = Step(*ctrl, rig.q, t);
    max_step = std::max(max_step, std::abs(out.devices[0].commands[0] - prev));
    prev = out.devices[0].commands[0];
    if (!ctrl->LastTick().traj_active && t > 262) {
      break;
    }
  }
  EXPECT_LE(max_step / kDt, 4.0 + 1e-6);
  EXPECT_NEAR(prev, near[0], 1e-9);
}

/// The controller's rest-to-rest duration on the plain rig (speed 2, cap
/// 4 rad/s, one tick at least).
double RestToRestDuration(const std::vector<double>& from, const std::vector<double>& to,
                          double speed = 2.0, double cap = 4.0) {
  double max_dist = 0.0;
  double duration = 0.0;
  for (std::size_t i = 0; i < from.size(); ++i) {
    const double dist = std::abs(to[i] - from[i]);
    max_dist = std::max(max_dist, dist);
    duration = std::max(duration, 15.0 / 8.0 * dist / cap);
  }
  duration = std::max(duration, max_dist / speed);
  return std::max(duration, kDt);
}

std::vector<double> Commands(const ControllerOutput& out, int dof) {
  return {out.devices[0].commands.begin(), out.devices[0].commands.begin() + dof};
}

/// `ref` (commands from the first tick on the goal) is the rest-to-rest quintic
/// sample for sample: clock summed as the controller does, limits clamped.
void ExpectTheRestToRestQuintic(const std::vector<std::vector<double>>& ref,
                                const std::vector<double>& from, const std::vector<double>& to,
                                double duration, const char* what) {
  using Trajectory = rtc::trajectory::JointSpaceTrajectory<integrated_bringup::kHandJointMaxDof>;
  Trajectory old;
  Trajectory::State a{}, b{};
  for (std::size_t i = 0; i < to.size(); ++i) {
    a.positions[i] = from[i];
    b.positions[i] = to[i];
  }
  old.initialize(a, b, duration);
  double clock = 0.0;
  for (std::size_t k = 0; k < ref.size(); ++k) {
    clock += kDt;
    const auto s = old.compute(clock);
    for (std::size_t i = 0; i < to.size(); ++i) {
      ASSERT_DOUBLE_EQ(ref[k][i], std::clamp(s.positions[i], -3.0, 3.0)) << what << " tick " << k;
    }
  }
}

/// Goal 1 moves every joint 0.8 rad (signs alternating); at `switch_tick` goal 2
/// sends the even joints back to the start (reversal) and the odd ones on to
/// 1.6 rad. The reference is recorded every tick.
struct Switch {
  std::vector<std::vector<double>> ref;  // commands per tick; ref[0] = before goal 1
  std::size_t at{0};                     // index of the first tick on goal 2
  std::vector<double> goal2;
  rtc::trajectory::ContinuousRetargetPlan plan{};
  double base{0.0};  // goal 2's rest-to-rest duration from the reference at the switch
};

Switch RunASwitch(HandJointController& ctrl, const std::vector<double>& q, int switch_tick) {
  const auto n = static_cast<std::size_t>(ctrl.Dof());
  std::vector<double> goal1 = q;
  Switch sw;
  sw.goal2 = q;
  for (std::size_t i = 0; i < n; ++i) {
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;
    goal1[i] += 0.8 * sign;
    sw.goal2[i] += (i % 2 == 0) ? 0.0 : 1.6 * sign;
  }
  std::uint64_t t = 100;
  sw.ref.push_back(Commands(Step(ctrl, q, t++), ctrl.Dof()));
  ctrl.SetDeviceTarget(0, goal1);
  for (int k = 0; k < switch_tick; ++k) {
    sw.ref.push_back(Commands(Step(ctrl, q, t++), ctrl.Dof()));
  }
  EXPECT_TRUE(ctrl.LastTick().traj_active) << "goal 1 ended before the switch";
  sw.base = RestToRestDuration(sw.ref.back(), sw.goal2);
  ctrl.SetDeviceTarget(0, sw.goal2);
  sw.at = sw.ref.size();
  for (int k = 0; k < 5000; ++k) {
    sw.ref.push_back(Commands(Step(ctrl, q, t++), ctrl.Dof()));
    if (k == 0) {
      sw.plan = ctrl.LastRetarget();
    }
    if (!ctrl.LastTick().traj_active) {
      break;
    }
  }
  return sw;
}

double Velocity(const Switch& sw, std::size_t tick, std::size_t joint) {
  return (sw.ref[tick][joint] - sw.ref[tick - 1][joint]) / kDt;
}

void ExpectWithinCapAndLimitsAndReached(const Switch& sw) {
  for (std::size_t t = 1; t < sw.ref.size(); ++t) {
    for (std::size_t i = 0; i < sw.ref[t].size(); ++i) {
      ASSERT_LE(std::abs(Velocity(sw, t, i)), 4.0 + 1e-6) << "tick " << t << " joint " << i;
      ASSERT_LE(std::abs(sw.ref[t][i]), 3.0) << "tick " << t << " joint " << i;
    }
  }
  for (std::size_t i = 0; i < sw.goal2.size(); ++i) {
    EXPECT_DOUBLE_EQ(sw.ref.back()[i], sw.goal2[i]) << i;
  }
}

// Switch at 40 % of goal 1, joints fast and accelerating. On: the reference
// velocity carries over, continuing joints do not pass goal 2, cap and limits hold.
TEST(HandJointRetarget, AMidMotionGoalKeepsTheReferenceVelocity) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  ASSERT_TRUE(ctrl->GetGains().continuous_retarget) << "on unless the YAML says otherwise";
  const Switch sw = RunASwitch(*ctrl, rig.q, 80);
  ASSERT_GT(sw.ref.size(), sw.at + 2);
  EXPECT_EQ(sw.plan.kept, ctrl->Dof());
  EXPECT_GE(sw.plan.duration, sw.base);
  for (std::size_t i = 0; i < sw.goal2.size(); ++i) {
    const double before = Velocity(sw, sw.at - 1, i);
    const double after = Velocity(sw, sw.at, i);
    ASSERT_GE(std::abs(before), 2.0) << "the switch must come while the joint moves fast";
    EXPECT_LE(std::abs(after - before), 0.1 * std::abs(before)) << "joint " << i;
  }
  ExpectWithinCapAndLimitsAndReached(sw);
  // The continuing (odd) joints never pass goal 2.
  for (std::size_t i = 1; i < sw.goal2.size(); i += 2) {
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;
    for (std::size_t t = sw.at; t < sw.ref.size(); ++t) {
      ASSERT_LE((sw.ref[t][i] - sw.goal2[i]) * sign, 1e-12) << "tick " << t << " joint " << i;
    }
  }
}

// Off: rest-to-rest restart sample for sample, velocity drops to ~0.
TEST(HandJointRetarget, OffAMidMotionGoalRestartsFromRestAsBefore) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  auto gains = ctrl->GetGains();
  gains.continuous_retarget = false;
  ctrl->SetGains(gains);
  const Switch sw = RunASwitch(*ctrl, rig.q, 80);
  EXPECT_EQ(sw.plan.kept, 0);
  EXPECT_EQ(sw.plan.duration, sw.base);
  const std::vector<std::vector<double>> after(
      sw.ref.begin() + static_cast<std::ptrdiff_t>(sw.at),
      sw.ref.begin() + static_cast<std::ptrdiff_t>(std::min(sw.ref.size(), sw.at + 50)));
  ExpectTheRestToRestQuintic(after, sw.ref[sw.at - 1], sw.goal2, sw.base, "off");
  for (std::size_t i = 0; i < sw.goal2.size(); ++i) {
    EXPECT_GE(std::abs(Velocity(sw, sw.at - 1, i) - Velocity(sw, sw.at, i)),
              0.9 * std::abs(Velocity(sw, sw.at - 1, i)));
  }
  ExpectWithinCapAndLimitsAndReached(sw);
}

// A goal from rest is the rest-to-rest quintic with the switch on or off.
TEST(HandJointRetarget, AGoalFromRestIsUnchanged) {
  const Rig rig = PlainRig();
  for (const bool on : {true, false}) {
    auto ctrl = BringUp(rig);
    (void)TickUntilFresh(*ctrl, rig.q, 5);
    auto gains = ctrl->GetGains();
    gains.continuous_retarget = on;
    ctrl->SetGains(gains);
    const std::vector<double> goal = StaggeredGoal(rig.q);
    ctrl->SetDeviceTarget(0, goal);
    std::vector<std::vector<double>> ref;
    for (std::uint64_t t = 10; t < 40; ++t) {
      ref.push_back(Commands(Step(*ctrl, rig.q, t), ctrl->Dof()));
    }
    EXPECT_EQ(ctrl->LastRetarget().kept, 0);
    const double base = RestToRestDuration(rig.q, goal);
    EXPECT_EQ(ctrl->LastRetarget().duration, base);
    ExpectTheRestToRestQuintic(ref, rig.q, goal, base, on ? "on" : "off");
  }
}

// A goal after an unreadable (frozen) tick starts at rest, not with the velocity
// from before the outage.
TEST(HandJointRetarget, AGoalAfterAFrozenTickStartsAtRest) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  ctrl->SetDeviceTarget(0, StaggeredGoal(rig.q));
  std::uint64_t t = 10;
  for (int k = 0; k < 20; ++k) {
    (void)Step(*ctrl, rig.q, t++);
  }
  (void)Step(*ctrl, rig.q, t++, false);  // unreadable
  ctrl->SetDeviceTarget(0, rig.q);
  (void)Step(*ctrl, rig.q, t++);
  EXPECT_EQ(ctrl->LastRetarget().kept, 0);
  // One readable tick later the same goal mid-motion keeps the velocity.
  for (int k = 0; k < 5; ++k) {
    (void)Step(*ctrl, rig.q, t++);
  }
  ctrl->SetDeviceTarget(0, StaggeredGoal(rig.q));
  (void)Step(*ctrl, rig.q, t++);
  EXPECT_GT(ctrl->LastRetarget().kept, 0);
}

// A reversal next to a limit would overshoot it before turning: that joint
// starts at rest and the reference stays in [−3, 3].
TEST(HandJointRetarget, AReversalNextToALimitStartsThatJointAtRest) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  std::vector<double> up = rig.q;
  up[0] = 3.0;  // to the limit, fast
  ctrl->SetDeviceTarget(0, up);
  std::uint64_t t = 10;
  double ref0 = rig.q[0];
  while (ref0 < 2.9) {
    ref0 = Step(*ctrl, rig.q, t++).devices[0].commands[0];
    ASSERT_LT(t, 5000u);
  }
  ASSERT_TRUE(ctrl->LastTick().traj_active);
  std::vector<double> down = rig.q;
  down[0] = 0.0;
  ctrl->SetDeviceTarget(0, down);
  double highest = ref0;
  for (int k = 0; k < 5000; ++k) {
    const double r = Step(*ctrl, rig.q, t++).devices[0].commands[0];
    if (k == 0) {
      EXPECT_EQ(ctrl->LastRetarget().dropped, 1);
    }
    highest = std::max(highest, r);
    if (!ctrl->LastTick().traj_active) {
      break;
    }
  }
  EXPECT_LE(highest, 3.0);
  EXPECT_LE(highest, ref0 + 1e-12) << "started at rest: monotone down from the switch";
}

// Two goals on one tick: the last wins and still carries the velocity.
TEST(HandJointRetarget, TwoGoalsOnOneTickTheLastWins) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  ctrl->SetDeviceTarget(0, StaggeredGoal(rig.q));
  std::uint64_t t = 10;
  for (int k = 0; k < 20; ++k) {
    (void)Step(*ctrl, rig.q, t++);
  }
  std::vector<double> last = rig.q;
  last[3] += 0.4;
  ctrl->SetDeviceTarget(0, rig.q);
  ctrl->SetDeviceTarget(0, last);
  const ControllerOutput out = Step(*ctrl, rig.q, t++);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(out.devices[0].goal_positions[ui], last[ui]);
  }
  EXPECT_GT(ctrl->LastRetarget().kept, 0);
}

TEST(HandJointRetarget, TheYamlKeyIsABooleanDefaultingToOn) {
  EXPECT_TRUE(ParseHandJointConfig(YAML::Load(Yaml())).continuous_retarget);
  EXPECT_FALSE(ParseHandJointConfig(YAML::Load(Yaml() + "continuous_retarget: false\n"))
                   .continuous_retarget);
  EXPECT_TRUE(
      ParseHandJointConfig(YAML::Load(Yaml() + "continuous_retarget: true\n")).continuous_retarget);
  for (const char* bad : {"continuous_retarget: maybe\n", "continuous_retarget: 2\n",
                          "continuous_retarget: [true]\n", "continuous_retarget:\n"}) {
    try {
      (void)ParseHandJointConfig(YAML::Load(Yaml() + bad));
      ADD_FAILURE() << "accepted: " << bad;
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find("continuous_retarget"), std::string::npos) << e.what();
    }
  }
  // The YAML value reaches the tick's gains.
  Rig rig = PlainRig(Yaml() + "continuous_retarget: false\n");
  EXPECT_FALSE(BringUp(rig)->GetGains().continuous_retarget);
}

TEST(HandJointModes, DampingCommandsTheMeasurementZeroesTheTorqueAndRefusesGoals) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q);
  ASSERT_TRUE(ctrl->LastTick().ff_finite);
  SetMode(*ctrl, HandJointMode::kDamping);
  // The hand is moved by hand: the command follows, nothing pulls it back.
  std::vector<double> moved = rig.q;
  moved[1] += 0.05;
  moved[7] -= 0.03;
  const ControllerOutput out = Step(*ctrl, moved, 3000);
  EXPECT_TRUE(out.valid);
  EXPECT_EQ(out.command_type, rtc::CommandType::kPdFeedforward);
  EXPECT_EQ(ctrl->LastTick().mode, 1u);
  EXPECT_FALSE(ctrl->LastTick().estop);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  EXPECT_FALSE(ctrl->LastTick().ff_finite);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(out.devices[0].commands[ui], moved[ui]) << ui;
    EXPECT_DOUBLE_EQ(out.devices[0].trajectory_velocities[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(out.devices[0].goal_positions[ui], moved[ui]) << ui;
    EXPECT_DOUBLE_EQ(out.devices[0].feedforward[ui], 0.0) << ui;
  }
  // A goal is drained, refused and counted (unlike E-STOP's silent discard).
  const auto rejects = ctrl->GoalRejectCount();
  ctrl->SetDeviceTarget(0, rig.q);
  const ControllerOutput next = Step(*ctrl, moved, 3001);
  EXPECT_EQ(ctrl->GoalRejectCount(), rejects + 1);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  EXPECT_DOUBLE_EQ(next.devices[0].commands[1], moved[1]);
}

TEST(HandJointModes, DampingFeedforwardCommandsTheMeasurementAndKeepsTrackingsTorque) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q);
  // Let the projection settle (a Newton step per tick) so the two outputs
  // compared below differ by the mode alone.
  ControllerOutput tracking{};
  for (std::uint64_t t = 3000; t < 3100; ++t) {
    tracking = Step(*ctrl, rig.q, t);
  }
  ASSERT_TRUE(ctrl->LastTick().ff_finite);
  SetMode(*ctrl, HandJointMode::kDampingFeedforward);
  const ControllerOutput ff = Step(*ctrl, rig.q, 3100);
  EXPECT_TRUE(ff.valid);
  EXPECT_EQ(ctrl->LastTick().mode, 2u);
  EXPECT_TRUE(ctrl->LastTick().ff_finite);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(ff.devices[0].commands[ui], rig.q[ui]) << ui;
    // Exact against this tick's term (gain 1, no clamp); against the settled
    // tracking tick, the lane — not the mode — decides the torque.
    EXPECT_DOUBLE_EQ(ff.devices[0].feedforward[ui], ctrl->LastTick().g[ui]) << ui;
    EXPECT_NEAR(ff.devices[0].feedforward[ui], tracking.devices[0].feedforward[ui], 1e-9) << ui;
  }
  // The lane's own switch still rules it.
  auto gains = ctrl->GetGains();
  gains.ff_enabled = false;
  ctrl->SetGains(gains);
  const ControllerOutput off = Step(*ctrl, rig.q, 3101);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(off.devices[0].feedforward[ui], 0.0);
  }
  gains.ff_enabled = true;
  ctrl->SetGains(gains);
  // E-STOP dominates the mode: every joint 0.
  ctrl->TriggerEstop();
  const ControllerOutput stop = Step(*ctrl, rig.q, 3102);
  EXPECT_TRUE(ctrl->LastTick().estop);
  EXPECT_EQ(ctrl->LastTick().mode, 2u);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(stop.devices[0].feedforward[ui], 0.0) << ui;
    EXPECT_DOUBLE_EQ(stop.devices[0].commands[ui], rig.q[ui]) << ui;
  }
  ctrl->ClearEstop();
  (void)TickUntilFresh(*ctrl, rig.q);
  EXPECT_TRUE(ctrl->LastTick().ff_finite) << "the lane comes back after release";
}

TEST(HandJointModes, ActivatedInDampingTheOutputIsValidFromTheFirstReadableTick) {
  // The hold counts as a seed: 0.1 s of invalid output is a global E-STOP.
  const Rig rig = PlainRig(Yaml() + "mode: damping\n");
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  EXPECT_EQ(ctrl->GetGains().mode, HandJointMode::kDamping);
  const ControllerOutput first = Step(*ctrl, rig.q, 1);
  EXPECT_TRUE(first.valid);
  EXPECT_TRUE(ctrl->LastTick().seeded);
  EXPECT_EQ(ctrl->LastTick().mode, 1u);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(first.devices[0].commands[ui], rig.q[ui]) << ui;
    EXPECT_DOUBLE_EQ(first.devices[0].feedforward[ui], 0.0) << ui;
  }
  // An unreadable tick holds the last command, as in tracking.
  const ControllerOutput held = Step(*ctrl, rig.q, 2, false);
  EXPECT_TRUE(held.valid);
  EXPECT_DOUBLE_EQ(held.devices[0].commands[0], rig.q[0]);
}

TEST(HandJointModes, ReturningToTrackingReseedsFromTheMeasurementAndAcceptsGoals) {
  const Rig rig = PlainRig();
  auto ctrl = BringUp(rig);
  (void)TickUntilFresh(*ctrl, rig.q, 5);
  // A goal under way, then the mode leaves tracking: the trajectory is dropped.
  std::vector<double> goal = rig.q;
  goal[0] += 1.0;
  ctrl->SetDeviceTarget(0, goal);
  (void)Step(*ctrl, rig.q, 10);
  ASSERT_TRUE(ctrl->LastTick().traj_active);
  SetMode(*ctrl, HandJointMode::kDamping);
  std::vector<double> moved = rig.q;
  moved[0] += 0.2;
  (void)Step(*ctrl, moved, 11);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  // Back to tracking: re-seed at the measurement, then the next goal is taken.
  SetMode(*ctrl, HandJointMode::kTracking);
  const ControllerOutput back = Step(*ctrl, moved, 12);
  EXPECT_EQ(ctrl->LastTick().mode, 0u);
  EXPECT_FALSE(ctrl->LastTick().traj_active);
  for (std::size_t ui = 0; ui < NDof(*ctrl); ++ui) {
    EXPECT_DOUBLE_EQ(back.devices[0].commands[ui], moved[ui]) << ui;
    EXPECT_DOUBLE_EQ(back.devices[0].goal_positions[ui], moved[ui]) << ui;
  }
  const auto rejects = ctrl->GoalRejectCount();
  ctrl->SetDeviceTarget(0, goal);
  (void)Step(*ctrl, moved, 13);
  EXPECT_EQ(ctrl->GoalRejectCount(), rejects);
  EXPECT_TRUE(ctrl->LastTick().traj_active);
}

TEST(HandJointModes, TheModeParsesFromTheYamlAndATypoIsRefused) {
  EXPECT_EQ(ParseHandJointMode("tracking"), HandJointMode::kTracking);
  EXPECT_EQ(ParseHandJointMode("damping"), HandJointMode::kDamping);
  EXPECT_EQ(ParseHandJointMode("damping_feedforward"), HandJointMode::kDampingFeedforward);
  EXPECT_THROW((void)ParseHandJointMode("dampng"), std::runtime_error);
  EXPECT_THROW((void)ParseHandJointMode(""), std::runtime_error);
  for (const auto m :
       {HandJointMode::kTracking, HandJointMode::kDamping, HandJointMode::kDampingFeedforward}) {
    EXPECT_EQ(ParseHandJointMode(HandJointModeName(m)), m);
  }
  // Omitted → tracking; spelled → that mode; a typo throws at load.
  EXPECT_EQ(ParseHandJointConfig(YAML::Load(Yaml())).mode, HandJointMode::kTracking);
  EXPECT_EQ(ParseHandJointConfig(YAML::Load(Yaml() + "mode: damping_feedforward\n")).mode,
            HandJointMode::kDampingFeedforward);
  EXPECT_THROW((void)ParseHandJointConfig(YAML::Load(Yaml() + "mode: hold\n")), std::runtime_error);
}

// One hand per profile. Tuned values change per rig, so hold what the controller
// needs of them, not the values.
class HandJointShipped : public ::testing::TestWithParam<std::pair<const char*, const char*>> {};

TEST_P(HandJointShipped, TheYamlParsesAndNamesOneGroup) {
  const auto [profile, group] = GetParam();
  const std::filesystem::path path = std::filesystem::path(RTC_DEMO_SHARED_CONFIG_DIR) / profile /
                                     "controllers" / "hand_joint_controller.yaml";
  ASSERT_TRUE(std::filesystem::exists(path)) << path;
  const YAML::Node root = YAML::LoadFile(path.string());
  const YAML::Node cfg = root["hand_joint_controller"];
  ASSERT_TRUE(cfg);
  const auto parsed = ParseHandJointConfig(cfg);
  // The mode parsed into one of the enumerators (a bad spelling throws above).
  EXPECT_LE(static_cast<std::size_t>(parsed.mode),
            integrated_bringup::kHandJointModeNames.size() - 1)
      << "the shipped mode names a valid HandJointMode";
  EXPECT_TRUE(parsed.ff.enabled);
  // Gravity gain > 0 (0 lets the hand sag) and in the runtime parameter's range.
  EXPECT_TRUE(std::isfinite(parsed.ff.gravity_gain));
  EXPECT_GT(parsed.ff.gravity_gain, 0.0);
  EXPECT_LE(parsed.ff.gravity_gain, rtc::params::kDynamicsFeedforwardGainMax);
  EXPECT_TRUE(std::isfinite(parsed.ff.inertia_gain));
  EXPECT_GE(parsed.ff.inertia_gain, 0.0);
  EXPECT_LE(parsed.ff.inertia_gain, rtc::params::kDynamicsFeedforwardGainMax);
  EXPECT_TRUE(cfg["dynamics_feedforward"]["inertia_gain"]) << "spelled out, not defaulted";
  // A behaviour every goal depends on: spelled out (a parse proves it boolean).
  EXPECT_TRUE(cfg["continuous_retarget"]) << "spelled out, not defaulted";
  // The bound covers the sum of the gravity and the inertia term.
  EXPECT_TRUE(std::isfinite(parsed.ff.max_abs));
  EXPECT_GT(parsed.ff.max_abs, 0.0);
  // Well under the device's placeholder rating (1.0 N·m in _base.yaml): the
  // YAML, not the rating, bounds the wire.
  EXPECT_LT(parsed.ff.max_abs, 1.0);
  ASSERT_TRUE(cfg["topics"]);
  EXPECT_EQ(cfg["topics"].size(), 1u);
  EXPECT_TRUE(cfg["topics"][group]);
  // Log instances the judge/plotter read, plus the required <group>_state.
  bool has_joint_ff = false;
  bool has_state = false;
  for (const auto& e : cfg["logs"]) {
    if (e["instance"] && e["instance"].as<std::string>() == "joint_ff") {
      has_joint_ff = true;
    }
    if (e["instance"] && e["instance"].as<std::string>() == std::string(group) + "_state") {
      has_state = true;
    }
  }
  EXPECT_TRUE(has_joint_ff);
  EXPECT_TRUE(has_state);
}

INSTANTIATE_TEST_SUITE_P(Profiles, HandJointShipped,
                         ::testing::Values(std::make_pair("p2", "p2_right"),
                                           std::make_pair("p2_left", "p2_left")));

TEST(HandJointLifecycle, ConfiguresDeclaresParametersAndCleansUp) {
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("hand_joint_controller");
  const rclcpp_lifecycle::State unconfigured;
  ASSERT_EQ(ctrl->on_configure(unconfigured, node, YAML::Load(rig.yaml)), LifecycleReturn::SUCCESS);
  EXPECT_TRUE(node->has_parameter("dynamics_feedforward.enabled"));
  EXPECT_TRUE(node->has_parameter("dynamics_feedforward.gravity_gain"));
  EXPECT_TRUE(node->has_parameter("dynamics_feedforward.inertia_gain"));
  EXPECT_TRUE(node->has_parameter("trajectory_speed"));
  EXPECT_TRUE(node->has_parameter("mode"));
  EXPECT_EQ(node->get_parameter("mode").as_string(), "tracking");
  // continuous_retarget: a boolean that reaches the tick; another type is refused.
  ASSERT_TRUE(node->has_parameter("continuous_retarget"));
  EXPECT_TRUE(node->get_parameter("continuous_retarget").as_bool());
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("continuous_retarget", false)).successful);
  EXPECT_FALSE(ctrl->GetGains().continuous_retarget);
  const auto not_bool = node->set_parameter(rclcpp::Parameter("continuous_retarget", 1.0));
  EXPECT_FALSE(not_bool.successful);
  EXPECT_FALSE(ctrl->GetGains().continuous_retarget);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("continuous_retarget", true)).successful);
  EXPECT_TRUE(ctrl->GetGains().continuous_retarget);
  // The mode reaches the tick's gains; a typo is refused with the whitelist
  // in the reason and the mode kept.
  const auto damp = node->set_parameter(rclcpp::Parameter("mode", "damping_feedforward"));
  EXPECT_TRUE(damp.successful) << damp.reason;
  EXPECT_EQ(ctrl->GetGains().mode, HandJointMode::kDampingFeedforward);
  const auto typo = node->set_parameter(rclcpp::Parameter("mode", "dampng"));
  EXPECT_FALSE(typo.successful);
  EXPECT_NE(typo.reason.find("damping_feedforward"), std::string::npos) << typo.reason;
  EXPECT_EQ(ctrl->GetGains().mode, HandJointMode::kDampingFeedforward);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("mode", "tracking")).successful);
  EXPECT_EQ(ctrl->GetGains().mode, HandJointMode::kTracking);
  // The runtime switch reaches the tick's gains.
  const auto res = node->set_parameter(rclcpp::Parameter("dynamics_feedforward.enabled", false));
  EXPECT_TRUE(res.successful) << res.reason;
  EXPECT_FALSE(ctrl->GetGains().ff_enabled);
  // An out-of-range gain is refused and the old one kept.
  const auto bad = node->set_parameter(rclcpp::Parameter("dynamics_feedforward.gravity_gain", 5.0));
  EXPECT_FALSE(bad.successful);
  EXPECT_NE(bad.reason.find("gravity_gain"), std::string::npos) << bad.reason;
  EXPECT_DOUBLE_EQ(ctrl->GetGains().gravity_gain, 1.0);
  // The inertia gain: in range reaches the tick, out of range is refused.
  EXPECT_TRUE(
      node->set_parameter(rclcpp::Parameter("dynamics_feedforward.inertia_gain", 0.5)).successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().inertia_gain, 0.5);
  const auto bad_m =
      node->set_parameter(rclcpp::Parameter("dynamics_feedforward.inertia_gain", 2.5));
  EXPECT_FALSE(bad_m.successful);
  EXPECT_NE(bad_m.reason.find("inertia_gain"), std::string::npos) << bad_m.reason;
  EXPECT_DOUBLE_EQ(ctrl->GetGains().inertia_gain, 0.5);
  // A speed above the read-only cap (4 rad/s in the rig) is refused too.
  const auto fast = node->set_parameter(rclcpp::Parameter("trajectory_speed", 5.0));
  EXPECT_FALSE(fast.successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().trajectory_speed, 2.0);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("trajectory_speed", 3.0)).successful);
  EXPECT_DOUBLE_EQ(ctrl->GetGains().trajectory_speed, 3.0);
  ASSERT_EQ(ctrl->on_activate(unconfigured), LifecycleReturn::SUCCESS);
  ASSERT_EQ(ctrl->on_deactivate(unconfigured), LifecycleReturn::SUCCESS);
  ASSERT_EQ(ctrl->on_cleanup(unconfigured), LifecycleReturn::SUCCESS);
}

TEST(HandJointLifecycle, AWrongTypedInertiaGainOverrideCostsThatParameterAlone) {
  // An integer override of a double throws in declare_parameter; it must not
  // abort later declares, and the YAML inertia gain stays in force.
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("dynamics_feedforward.inertia_gain", 1)});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("hand_joint_controller", opts);
  const rclcpp_lifecycle::State unconfigured;
  ASSERT_EQ(ctrl->on_configure(unconfigured, node, YAML::Load(rig.yaml)), LifecycleReturn::SUCCESS);
  EXPECT_FALSE(node->has_parameter("dynamics_feedforward.inertia_gain"));
  EXPECT_DOUBLE_EQ(ctrl->GetGains().inertia_gain, 0.0);
  ASSERT_TRUE(node->has_parameter("mode"));
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("mode", "damping")).successful);
  EXPECT_EQ(ctrl->GetGains().mode, HandJointMode::kDamping);
  ASSERT_EQ(ctrl->on_cleanup(unconfigured), LifecycleReturn::SUCCESS);
}

TEST(HandJointLifecycle, AConfigErrorRefusesConfigure) {
  Rig rig = ClosedRig();
  std::vector<std::string> short_roster = kClosedJoints;
  short_roster.pop_back();
  rig.devices[kGroup] = Device(short_roster, 3.0);
  auto ctrl = BringUp(rig);
  ASSERT_FALSE(ctrl->ConfigError().empty());
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("hand_joint_controller_refused");
  const rclcpp_lifecycle::State unconfigured;
  EXPECT_EQ(ctrl->on_configure(unconfigured, node, YAML::Load(rig.yaml)), LifecycleReturn::FAILURE);
}

// Every regular file under `dir`, relative — empty when the session is clean.
std::vector<std::string> FilesUnder(const std::filesystem::path& dir) {
  std::vector<std::string> out;
  for (const auto& e : std::filesystem::recursive_directory_iterator(dir)) {
    if (e.is_regular_file()) {
      out.push_back(std::filesystem::relative(e.path(), dir).string());
    }
  }
  return out;
}

// configure → activate → deactivate → cleanup, twice: the second configure is
// the re-configure a controller sees when the manager cycles it.
void CycleTwice(HandJointController& ctrl, const Rig& rig, const char* node_name) {
  const rclcpp_lifecycle::State unconfigured;
  for (int cycle = 0; cycle < 2; ++cycle) {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(node_name);
    ASSERT_EQ(ctrl.on_configure(unconfigured, node, YAML::Load(rig.yaml)), LifecycleReturn::SUCCESS)
        << "cycle " << cycle;
    ASSERT_EQ(ctrl.on_activate(unconfigured), LifecycleReturn::SUCCESS) << "cycle " << cycle;
    ASSERT_EQ(ctrl.on_deactivate(unconfigured), LifecycleReturn::SUCCESS) << "cycle " << cycle;
    ASSERT_EQ(ctrl.on_cleanup(unconfigured), LifecycleReturn::SUCCESS) << "cycle " << cycle;
  }
}

TEST(HandJointSessionLogging, OffOpensNothingUnderTheSessionAcrossReconfigure) {
  const rtc::testing::ScopedSessionDir session{"hj_log_off"};
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  ctrl->SetSessionLoggingEnabled(false);
  CycleTwice(*ctrl, rig, "hand_joint_controller_log_off");
  EXPECT_FALSE(std::filesystem::exists(session.Dir() / "controllers"));
  EXPECT_EQ(FilesUnder(session.Dir()), std::vector<std::string>{});
}

// Control for the test above: switch on does reach the session.
TEST(HandJointSessionLogging, OnRegistersTheShippedChannels) {
  const rtc::testing::ScopedSessionDir session{"hj_log_on"};
  const Rig rig = ClosedRig();
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  ASSERT_TRUE(ctrl->SessionLoggingEnabled()) << "the default is on";
  CycleTwice(*ctrl, rig, "hand_joint_controller_log_on");
  EXPECT_TRUE(
      std::filesystem::is_directory(session.Dir() / "controllers" / "hand_joint_controller"));
}

// A null `logs:` is no logs; a scalar is still refused with the reason.
TEST(HandJointSessionLogging, ANullLogsSectionConfiguresWithNoChannel) {
  const rtc::testing::ScopedSessionDir session{"hj_logs_null"};
  std::string yaml = Yaml();
  const auto at = yaml.find("logs:");
  ASSERT_NE(at, std::string::npos);
  yaml = yaml.substr(0, at) + "logs:\n";
  const Rig rig = ClosedRig(yaml);
  auto ctrl = BringUp(rig);
  ASSERT_EQ(ctrl->ConfigError(), "");
  CycleTwice(*ctrl, rig, "hand_joint_controller_logs_null");
  EXPECT_FALSE(std::filesystem::exists(session.Dir() / "controllers"));

  // LoadConfig throws; the manager's PreConfigure turns that into a refusal.
  const Rig scalar = ClosedRig(Yaml().substr(0, at) + "logs: 5\n");
  try {
    BringUp(scalar);
    ADD_FAILURE() << "a scalar `logs:` was accepted";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("'logs' must be a sequence"), std::string::npos)
        << e.what();
  }
}

struct LogEntry {
  std::string msg_type;
  std::string instance;
};

std::string Parse(const std::string& yaml, std::vector<LogEntry>& out) {
  return integrated_bringup::ParseLogEntries(YAML::Load(yaml), {"a/One", "b/Two"}, out);
}

TEST(ParseLogEntries, AbsentNullAndEmptyAreNoEntries) {
  std::vector<LogEntry> out{{"stale", "x"}};
  EXPECT_EQ(Parse("other: 1", out), "");
  EXPECT_TRUE(out.empty()) << "out is cleared first";
  EXPECT_EQ(Parse("logs:", out), "");
  EXPECT_TRUE(out.empty());
  EXPECT_EQ(Parse("logs: ~", out), "");
  EXPECT_EQ(Parse("logs: []", out), "");
  EXPECT_TRUE(out.empty());
}

TEST(ParseLogEntries, ReadsTypesAndInstancesInOrder) {
  std::vector<LogEntry> out;
  EXPECT_EQ(Parse("logs:\n  - {msg_type: b/Two, instance: t}\n  - {msg_type: a/One}", out), "");
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].msg_type, "b/Two");
  EXPECT_EQ(out[0].instance, "t");
  EXPECT_EQ(out[1].msg_type, "a/One");
  EXPECT_EQ(out[1].instance, "") << "a missing instance is the registration's refusal";
}

TEST(ParseLogEntries, RefusesWhatIsNotTheSchemaAndKeepsNothing) {
  std::vector<LogEntry> out;
  EXPECT_EQ(Parse("logs: 5", out), "'logs' must be a sequence");
  EXPECT_EQ(Parse("logs: {msg_type: a/One}", out), "'logs' must be a sequence");
  EXPECT_EQ(Parse("logs:\n  - {msg_type: a/One}\n  - {instance: x}", out),
            "each `logs` entry needs `msg_type`");
  EXPECT_TRUE(out.empty()) << "a refused section leaves no half-parsed entries";
  EXPECT_EQ(Parse("logs:\n  - plain", out), "each `logs` entry needs `msg_type`");
  EXPECT_EQ(Parse("logs:\n  - {msg_type: a/One, instance: [x]}", out),
            "`msg_type` and `instance` of a `logs` entry must be strings");
  EXPECT_EQ(Parse("logs:\n  - {msg_type: {a: 1}}", out),
            "`msg_type` and `instance` of a `logs` entry must be strings");
  const auto unknown = Parse("logs:\n  - {msg_type: a/One}\n  - {msg_type: c/Three}", out);
  EXPECT_NE(unknown.find("unknown msg_type in `logs`: c/Three"), std::string::npos) << unknown;
  EXPECT_NE(unknown.find("a/One b/Two"), std::string::npos) << "names the accepted set";
  EXPECT_TRUE(out.empty());
}

// Off registers nothing and warns about nothing, but a YAML error stays one.
TEST(RegisterControllerLogs, OffBindsNoChannelAndStillRefusesAMissingInstance) {
  const rtc::testing::ScopedSessionDir session{"reg_off"};
  rtc::ControllerLogSet log_set{"reg_off_test"};
  integrated_bringup::LogRegistrationContext ctx{
      .logger = rclcpp::get_logger("reg_off_test"),
      .log_set = log_set,
      .state_logs = {{"hand_state", {{"j0"}, {}}}},
      .joint_ff_enabled = true,
      .joint_ff_joint_names = {"j0"},
  };
  ctx.session_logging_enabled = false;
  const std::vector<LogEntry> entries{{"rtc_msgs/DeviceStateLog", "hand_state"},
                                      {"integrated_bringup/JointFeedforwardLog", "joint_ff"}};
  auto reg = integrated_bringup::RegisterControllerLogs(entries, ctx);
  EXPECT_EQ(reg.status, integrated_bringup::LogRegistrationStatus::kSuccess);
  EXPECT_TRUE(reg.handles.state.empty());
  EXPECT_FALSE(static_cast<bool>(reg.handles.joint_ff));
  EXPECT_FALSE(reg.handles.joint_ff.Push(JointFeedforwardLogPod{})) << "an unbound Push is a no-op";
  EXPECT_TRUE(log_set.empty());
  EXPECT_EQ(FilesUnder(session.Dir()), std::vector<std::string>{});

  const std::vector<LogEntry> broken{{"rtc_msgs/DeviceStateLog", ""}};
  EXPECT_EQ(integrated_bringup::RegisterControllerLogs(broken, ctx).status,
            integrated_bringup::LogRegistrationStatus::kMissingInstance);
}

}  // namespace

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
