/// @file test_policy_sampler.cpp
/// @brief The manager's sampler (`SampleReference` / `ComputeReference`,
///        one kernel) on a fixed and a floating base.
///
/// - Time axis: node k of a plan sits at `observation − horizon_offset + k·dt`
///   in the consumer clock, integer nanoseconds — node times land on the
///   node bit for bit, random times on the floor interval, an observation
///   stamp below the offset does not wrap; policy age = receive − observation;
///   `max_policy_age_s`.
/// - Floating kernel: quaternion slerp against an independent formula, unit
///   norm; base position on a constant world velocity; joint q bit equal
///   to the fixed-base path, joint v the line between its nodes and joint
///   accelerations the step's input held over the interval, for a
///   semi-implicit Euler and an RK2 plan alike; wrench and mask held per
///   interval and masked by the node mode, the last interval at the full
///   horizon read from row H − 1.
/// - Riccati on a floating base (public G1): the feedback against `K·Δx` with
///   an independently built log map, the gain of the sampled interval and its
///   clamp, gain · feedforward · mask switching on one tick, the
///   per-block caps one block at a time, the fade before a rotation error of
///   π, the accel-row product against the full one; the wrench part of the
///   feedback, the plans that get none of it and the base's share of a
///   joint; config refusals.
/// - A non-finite sample or state short-circuits; the two public paths share
///   one plan; 1000 ticks (installs included) allocate nothing.

#include "rtc_base/testing/malloc_gate.hpp"
#include "rtc_mpc/feedback/riccati_feedback.hpp"
#include "rtc_mpc/manager/mpc_solution_manager.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/model/wb_layout.hpp"
#include "rtc_mpc/types/wbc_reference.hpp"
#include "test_utils/g1_fixture.hpp"

#include <gtest/gtest.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/spatial/explog.hpp>
#pragma GCC diagnostic pop

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace rtc::mpc {
namespace {

constexpr double kEps = std::numeric_limits<double>::epsilon();
constexpr double kPi = std::numbers::pi;
constexpr int kH = 8;
constexpr double kDt = 0.035;
constexpr int64_t kDtNs = 35'000'000;
constexpr int kNj = 3;  // joints of the synthetic floating layout
constexpr uint64_t kObs = 5'000'000'000ULL;
constexpr int64_t kOffset = 12'345'678;
constexpr int64_t kOrigin = static_cast<int64_t>(kObs) - kOffset;

/// A floating layout without a model: free-flyer + kNj joints, two 6-D
/// contacts, kinodynamic input.
WbLayout FloatingLayout() {
  WbLayout l;
  l.nq = kFreeFlyerNq + kNj;
  l.nv = kFreeFlyerNv + kNj;
  l.ndx = 2 * l.nv;
  l.n_base_q = kFreeFlyerNq;
  l.n_base_v = kFreeFlyerNv;
  l.n_contacts = 2;
  l.contact_dim[0] = 6;
  l.contact_dim[1] = 6;
  l.contact_u_offset[0] = 0;
  l.contact_u_offset[1] = 6;
  l.n_contact_vars = 12;
  l.n_wrench_u = 12;
  l.acc_u_offset = 12;
  l.n_acc = kNj;
  l.nu = 12 + kNj;
  return l;
}

const Eigen::Vector3d kWorldVel(0.4, -0.1, 0.05);
const Eigen::Vector3d kAxis = Eigen::Vector3d(1.0, 2.0, -0.5).normalized();
constexpr double kTurnPerNode = 0.05;  // rad

Eigen::Quaterniond NodeOrientation(int k) {
  const Eigen::Quaterniond r0 = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()) *
                                Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
                                Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX());
  return (r0 * Eigen::AngleAxisd(kTurnPerNode * k, kAxis)).normalized();
}

/// A floating plan: the base turns about a body axis at a constant rate and
/// moves at a constant world velocity; joints, wrenches, modes and the
/// interval accelerations are distinct per node. No gain.
MPCSolution FloatingPlan(int horizon = kH) {
  const WbLayout l = FloatingLayout();
  MPCSolution s{};
  s.horizon_length = horizon;
  s.dt_node = kDt;
  MarkSolved(s, true);
  s.nq = l.nq;
  s.nv = l.nv;
  s.nu = l.nu;
  s.nx = l.nq + l.nv;
  s.ndx = l.ndx;
  s.n_contact_vars = l.n_contact_vars;
  s.observation_stamp_ns = kObs;
  s.horizon_offset_ns = kOffset;
  for (int k = 0; k <= horizon; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    const Eigen::Quaterniond r = NodeOrientation(k);
    const Eigen::Vector3d p = Eigen::Vector3d(0.1, 0.2, 0.75) + kWorldVel * (kDt * k);
    const Eigen::Vector3d v_lin = r.toRotationMatrix().transpose() * kWorldVel;
    const Eigen::Vector3d w = kAxis * (kTurnPerNode / kDt);
    for (int j = 0; j < 3; ++j) {
      s.q_traj[kk][static_cast<std::size_t>(j)] = p[j];
      s.v_traj[kk][static_cast<std::size_t>(j)] = v_lin[j];
      s.v_traj[kk][static_cast<std::size_t>(3 + j)] = w[j];
    }
    s.q_traj[kk][3] = r.x();
    s.q_traj[kk][4] = r.y();
    s.q_traj[kk][5] = r.z();
    s.q_traj[kk][6] = r.w();
    for (int i = 0; i < kNj; ++i) {
      s.q_traj[kk][static_cast<std::size_t>(7 + i)] = std::sin(0.3 * k + i);
      s.v_traj[kk][static_cast<std::size_t>(6 + i)] = std::cos(0.2 * k - i);
    }
    s.node_mode[kk] = static_cast<uint32_t>(k % 3 + 1);  // 0b01, 0b10, 0b11
  }
  for (int k = 0; k < horizon; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    for (int i = 0; i < l.n_contact_vars; ++i) {
      s.lambda_traj[kk][static_cast<std::size_t>(i)] = 100.0 + 10.0 * k + i;
    }
    for (int i = 0; i < l.nv; ++i) {
      s.a_ff_traj[kk][static_cast<std::size_t>(i)] = 0.01 * (k + 1) + i;
    }
  }
  return s;
}

/// The joint rows of @p f as a fixed-base plan (same values, offsets 0).
MPCSolution FixedFromFloating(const MPCSolution& f) {
  MPCSolution s = f;
  s.nq = kNj;
  s.nv = kNj;
  s.nu = kNj;
  s.nx = 2 * kNj;
  s.ndx = 2 * kNj;
  s.n_contact_vars = 0;
  for (int k = 0; k <= f.horizon_length; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    for (int i = 0; i < kNj; ++i) {
      s.q_traj[kk][static_cast<std::size_t>(i)] = f.q_traj[kk][static_cast<std::size_t>(7 + i)];
      s.v_traj[kk][static_cast<std::size_t>(i)] = f.v_traj[kk][static_cast<std::size_t>(6 + i)];
    }
  }
  return s;
}

YAML::Node Config(double max_age_s = 0.0) {
  YAML::Node cfg;
  cfg["enabled"] = true;
  cfg["max_stale_solutions"] = 1 << 30;
  if (max_age_s > 0.0) {
    cfg["max_policy_age_s"] = max_age_s;
  }
  return cfg;
}

uint64_t At(int64_t t) {
  return static_cast<uint64_t>(t);
}

class SamplerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    layout_ = FloatingLayout();
    mgr_.Init(Config(), layout_);
    q_.setZero(layout_.nq);
    q_[6] = 1.0;
    v_.setZero(layout_.nv);
  }

  bool Sample(int64_t now) { return mgr_.SampleReference(q_, v_, At(now), ref_); }

  WbLayout layout_;
  MPCSolutionManager mgr_;
  Eigen::VectorXd q_, v_;
  WbcReference ref_{};
};

// ── Time axis ──────────────────────────────────────────────────────────────

TEST_F(SamplerTest, NodeTimesLandOnTheNodesBitForBit) {
  const MPCSolution plan = FloatingPlan();
  mgr_.PublishSolution(plan);
  for (int k = 0; k <= kH; ++k) {
    ASSERT_TRUE(Sample(kOrigin + k * kDtNs)) << "node " << k;
    const auto kk = static_cast<std::size_t>(k);
    for (int i = 0; i < layout_.nq; ++i) {
      EXPECT_EQ(ref_.q_ref[static_cast<std::size_t>(i)],
                plan.q_traj[kk][static_cast<std::size_t>(i)])
          << "node " << k << " q " << i;
    }
    for (int i = 0; i < layout_.nv; ++i) {
      EXPECT_EQ(ref_.v_ref[static_cast<std::size_t>(i)],
                plan.v_traj[kk][static_cast<std::size_t>(i)])
          << "node " << k << " v " << i;
    }
    EXPECT_EQ(ref_.beyond_horizon, k == kH);
  }
  for (int i = 0; i < layout_.nv; ++i) {
    EXPECT_EQ(ref_.a_ref[static_cast<std::size_t>(i)], 0.0) << "held on the last node";
  }
  EXPECT_EQ(ref_.progress, 1.0);
}

// node_mode[k] = k % 3 + 1 names the interval; 1000 seeded times plus the
// boundaries either side of every node land on ⌊(now − origin) / dt⌋.
TEST_F(SamplerTest, AnyTimeLandsOnTheFloorInterval) {
  MPCSolution plan = FloatingPlan();
  for (int k = 0; k <= kH; ++k) {
    plan.node_mode[static_cast<std::size_t>(k)] = static_cast<uint32_t>(k + 1) << 2;
  }
  mgr_.PublishSolution(plan);
  std::vector<int64_t> taus;
  std::mt19937_64 rng(20261114);
  std::uniform_int_distribution<int64_t> pick(-kDtNs, (kH + 1) * kDtNs - kOffset);
  for (int i = 0; i < 1000; ++i) {
    taus.push_back(pick(rng));
  }
  for (int k = 0; k <= kH; ++k) {
    for (const int64_t d : {int64_t{-1}, int64_t{0}, int64_t{1}}) {
      taus.push_back(k * kDtNs + d);
    }
  }
  for (const int64_t tau : taus) {
    ASSERT_TRUE(Sample(kOrigin + tau)) << "tau " << tau;
    const int64_t clamped = std::max<int64_t>(0, tau);
    const bool beyond = clamped >= kH * kDtNs;
    const int k = beyond ? kH - 1 : static_cast<int>(clamped / kDtNs);
    EXPECT_EQ(ref_.contact_mask, static_cast<uint32_t>(k + 1) << 2) << "tau " << tau;
    EXPECT_EQ(ref_.beyond_horizon, beyond) << "tau " << tau;
  }
}

// An observation stamp below the offset puts node 0 before the clock's zero:
// signed arithmetic, node 0's interval, no wrap.
TEST_F(SamplerTest, AnObservationBelowTheOffsetDoesNotWrap) {
  MPCSolution plan = FloatingPlan();
  plan.observation_stamp_ns = 55;
  plan.horizon_offset_ns = 1'000'000;
  plan.node_mode[0] = 0x40;
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(Sample(60));
  EXPECT_EQ(ref_.contact_mask, 0x40u);
  EXPECT_FALSE(ref_.beyond_horizon);
}

TEST_F(SamplerTest, PolicyAgeIsTheReceiveStampMinusTheObservation) {
  mgr_.PublishSolution(FloatingPlan());
  ASSERT_TRUE(Sample(static_cast<int64_t>(kObs) + 3'141'592));
  EXPECT_EQ(ref_.receive_stamp_ns - ref_.observation_stamp_ns, 3'141'592u);
  EXPECT_EQ(mgr_.ActivePolicyAgeNs(), 3'141'592);
  ASSERT_TRUE(Sample(static_cast<int64_t>(kObs) + 9'000'000));
  EXPECT_EQ(mgr_.ActivePolicyAgeNs(), 3'141'592) << "the receive stamp is the acceptance's";
}

TEST_F(SamplerTest, AMaxPolicyAgeDropsAnOlderPlan) {
  mgr_.Init(Config(0.05), layout_);
  ASSERT_TRUE(mgr_.ConfigValid());
  mgr_.PublishSolution(FloatingPlan());
  EXPECT_TRUE(Sample(static_cast<int64_t>(kObs) + 50'000'000));
  EXPECT_FALSE(Sample(static_cast<int64_t>(kObs) + 50'000'001));
  EXPECT_EQ(mgr_.PolicyAgeRejections(), 1u);

  // Pass control: off (0), the same age samples.
  mgr_.Init(Config(), layout_);
  mgr_.PublishSolution(FloatingPlan());
  EXPECT_TRUE(Sample(static_cast<int64_t>(kObs) + 50'000'001));
  EXPECT_EQ(mgr_.PolicyAgeRejections(), 0u);
}

// ── Floating kernel ────────────────────────────────────────────────────────

/// The slerp of two unit quaternions written out (no acos): Ω from the
/// chord lengths, the two sine weights.
Eigen::Vector4d ReferenceSlerp(const Eigen::Vector4d& a, const Eigen::Vector4d& b, double t) {
  const double omega = 2.0 * std::atan2((a - b).norm(), (a + b).norm());
  const double s = std::sin(omega);
  return (std::sin((1.0 - t) * omega) / s) * a + (std::sin(t * omega) / s) * b;
}

TEST_F(SamplerTest, TheBaseQuaternionIsTheSlerpOfItsNodes) {
  const MPCSolution plan = FloatingPlan();
  mgr_.PublishSolution(plan);
  std::mt19937_64 rng(20261114);
  std::uniform_int_distribution<int64_t> pick(1, kH * kDtNs - 1);
  for (int i = 0; i < 200; ++i) {
    const int64_t tau = pick(rng);
    if (tau % kDtNs == 0) {
      continue;
    }
    ASSERT_TRUE(Sample(kOrigin + tau));
    const int k = static_cast<int>(tau / kDtNs);
    const double alpha = static_cast<double>(tau % kDtNs) / static_cast<double>(kDtNs);
    const auto kk = static_cast<std::size_t>(k);
    const Eigen::Vector4d a(plan.q_traj[kk][3], plan.q_traj[kk][4], plan.q_traj[kk][5],
                            plan.q_traj[kk][6]);
    const Eigen::Vector4d b(plan.q_traj[kk + 1][3], plan.q_traj[kk + 1][4], plan.q_traj[kk + 1][5],
                            plan.q_traj[kk + 1][6]);
    const Eigen::Vector4d want = ReferenceSlerp(a, b, alpha);
    const Eigen::Vector4d got(ref_.q_ref[3], ref_.q_ref[4], ref_.q_ref[5], ref_.q_ref[6]);
    EXPECT_LE((got - want).norm(), 1e-12) << "tau " << tau;
    EXPECT_LE(std::abs(got.norm() - 1.0), 1e-12) << "tau " << tau;
    EXPECT_GE(got.dot(a), 0.0) << "the short way";
  }
}

// The base moves at a constant world velocity while it turns: the node LOCAL
// linear velocities rotated to world are that velocity, so the Hermite
// position is the straight line.
TEST_F(SamplerTest, TheBasePositionFollowsAConstantWorldVelocity) {
  const MPCSolution plan = FloatingPlan();
  mgr_.PublishSolution(plan);
  for (int64_t tau = 0; tau < kH * kDtNs; tau += 1'234'567) {
    ASSERT_TRUE(Sample(kOrigin + tau));
    const double t = static_cast<double>(tau) * 1e-9;
    const Eigen::Vector3d want = Eigen::Vector3d(0.1, 0.2, 0.75) + kWorldVel * t;
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(ref_.q_ref[static_cast<std::size_t>(j)], want[j], 1e-12) << "tau " << tau;
    }
  }
}

// A base whose LOCAL linear velocity and angular rate change node to node:
// the position is the cubic Hermite of the node positions with the world
// slopes R_k · v_lin_k, written out here.
TEST_F(SamplerTest, TheBasePositionIsTheHermiteOfTheWorldSlopes) {
  MPCSolution plan = FloatingPlan();
  for (int k = 0; k <= kH; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    for (int j = 0; j < 6; ++j) {
      plan.v_traj[kk][static_cast<std::size_t>(j)] += 0.1 * std::sin(0.7 * k + j);
    }
  }
  mgr_.PublishSolution(plan);
  for (int64_t tau = 1; tau < kH * kDtNs; tau += 2'345'671) {
    ASSERT_TRUE(Sample(kOrigin + tau));
    const int k = static_cast<int>(tau / kDtNs);
    const double s = static_cast<double>(tau % kDtNs) / static_cast<double>(kDtNs);
    const auto kk = static_cast<std::size_t>(k);
    const auto slope = [&](std::size_t n) {
      const Eigen::Quaterniond r(plan.q_traj[n][6], plan.q_traj[n][3], plan.q_traj[n][4],
                                 plan.q_traj[n][5]);
      return Eigen::Vector3d(r.toRotationMatrix() * Eigen::Vector3d(plan.v_traj[n][0],
                                                                    plan.v_traj[n][1],
                                                                    plan.v_traj[n][2]));
    };
    const Eigen::Vector3d m0 = slope(kk);
    const Eigen::Vector3d m1 = slope(kk + 1);
    for (int j = 0; j < 3; ++j) {
      const auto jj = static_cast<std::size_t>(j);
      const double want = (2 * s * s * s - 3 * s * s + 1) * plan.q_traj[kk][jj] +
                          (s * s * s - 2 * s * s + s) * kDt * m0[j] +
                          (-2 * s * s * s + 3 * s * s) * plan.q_traj[kk + 1][jj] +
                          (s * s * s - s * s) * kDt * m1[j];
      EXPECT_NEAR(ref_.q_ref[jj], want, 1e-12) << "tau " << tau;
    }
  }
}

// Consecutive node quaternions on opposite hemispheres (a producer that did
// not canonicalise): the slerp still takes the short way and stays unit.
TEST_F(SamplerTest, AnOppositeHemispherePairStillTakesTheShortWay) {
  MPCSolution plan = FloatingPlan();
  for (std::size_t j = 3; j < 7; ++j) {
    plan.q_traj[3][j] = -plan.q_traj[3][j];
  }
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(Sample(kOrigin + 2 * kDtNs + kDtNs / 2));
  const Eigen::Vector4d a(plan.q_traj[2][3], plan.q_traj[2][4], plan.q_traj[2][5],
                          plan.q_traj[2][6]);
  const Eigen::Vector4d b(-plan.q_traj[3][3], -plan.q_traj[3][4], -plan.q_traj[3][5],
                          -plan.q_traj[3][6]);  // the stored node, back on a's hemisphere
  const Eigen::Vector4d want = ReferenceSlerp(a, b, 0.5);
  const Eigen::Vector4d got(ref_.q_ref[3], ref_.q_ref[4], ref_.q_ref[5], ref_.q_ref[6]);
  EXPECT_LE(std::abs(got.norm() - 1.0), 1e-12);
  EXPECT_LE(std::min((got - want).norm(), (got + want).norm()), 1e-12) << "the short-way rotation";
  EXPECT_GE(got.dot(a), 0.0);
}

// A floating layout whose joints have more configuration than tangent
// entries (a continuous joint) cannot be paired row by row: refused.
TEST(SamplerLayout, AFloatingLayoutWithUnpairedJointsIsRefused) {
  WbLayout l = FloatingLayout();
  l.nq += 1;
  MPCSolutionManager mgr;
  mgr.Init(Config(), l);
  MPCSolution plan = FloatingPlan();
  plan.nq = l.nq;
  plan.nx = l.nq + l.nv;
  mgr.PublishSolution(plan);
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(l.nq), v = Eigen::VectorXd::Zero(l.nv);
  WbcReference ref{};
  EXPECT_FALSE(mgr.SampleReference(q, v, At(kOrigin), ref));
  EXPECT_TRUE(mgr.HasEverReceivedSolution()) << "taken, but not sampled";
}

// A node spacing whose horizon would not fit an int64 of nanoseconds is
// refused, not sampled with an overflowed horizon.
TEST_F(SamplerTest, ANodeSpacingTooLargeForTheClockIsRefused) {
  MPCSolution plan = FloatingPlan();
  plan.dt_node = 2e8;  // s
  mgr_.PublishSolution(plan);
  EXPECT_FALSE(Sample(kOrigin));
}

// The joint positions of a floating plan come out of the same arithmetic as a
// fixed-base plan with the same joint values; its joint velocities and
// accelerations are the step's (the line from v_k to v_{k+1}, a_ff_traj[k]
// held), where the fixed-base path's are the Hermite derivatives
// (test_trajectory_interpolator).
TEST_F(SamplerTest, JointPositionsAreBitEqualToTheFixedBasePath) {
  const MPCSolution floating = FloatingPlan();
  MPCSolutionManager fixed;
  fixed.Init(Config(), WbLayout::FixedBase(kNj, kNj, 0));
  mgr_.PublishSolution(floating);
  fixed.PublishSolution(FixedFromFloating(floating));
  const Eigen::VectorXd qf = Eigen::VectorXd::Zero(kNj);
  const Eigen::VectorXd vf = Eigen::VectorXd::Zero(kNj);
  WbcReference rf{};
  for (int64_t tau = -kDtNs / 2; tau < (kH + 1) * kDtNs - kOffset; tau += 3'333'333) {
    ASSERT_TRUE(Sample(kOrigin + tau));
    ASSERT_TRUE(fixed.SampleReference(qf, vf, At(kOrigin + tau), rf));
    const int64_t t = std::max<int64_t>(0, tau);
    const int k = static_cast<int>(t / kDtNs);
    const double alpha = static_cast<double>(t - k * kDtNs) / static_cast<double>(kDtNs);
    for (int i = 0; i < kNj; ++i) {
      const auto iq = static_cast<std::size_t>(7 + i);
      const auto iv = static_cast<std::size_t>(6 + i);
      const auto f = static_cast<std::size_t>(i);
      EXPECT_EQ(ref_.q_ref[iq], rf.q_ref[f]) << "tau " << tau;
      if (t >= kH * kDtNs) {
        EXPECT_EQ(ref_.v_ref[iv], floating.v_traj[static_cast<std::size_t>(kH)][iv]);
        EXPECT_EQ(ref_.a_ref[iv], 0.0) << "tau " << tau;
        continue;
      }
      const auto kk = static_cast<std::size_t>(k);
      EXPECT_EQ(ref_.v_ref[iv],
                (1.0 - alpha) * floating.v_traj[kk][iv] + alpha * floating.v_traj[kk + 1][iv])
          << "tau " << tau;
      EXPECT_EQ(ref_.a_ref[iv], floating.a_ff_traj[kk][iv]) << "tau " << tau;
    }
  }
}

// ── Joint accelerations ────────────────────────────────────────────────────

/// The joint input of interval k, distinct per interval and joint.
double JointInput(int k, int i) {
  return 1.5 * std::sin(0.7 * k + i) - 0.4 * i;
}

/// FloatingPlan() with its joint rows rolled out by semi-implicit Euler
/// (v⁺ = v + dt·u, q⁺ = q + dt·v⁺) from `JointInput`, and their `a_ff_traj`
/// rows the interval means `(v_{k+1} − v_k) / dt` the kinodynamic handler
/// ships.
MPCSolution SemiImplicitEulerFloatingPlan() {
  MPCSolution s = FloatingPlan();
  for (int i = 0; i < kNj; ++i) {
    const auto iq = static_cast<std::size_t>(7 + i);
    const auto iv = static_cast<std::size_t>(6 + i);
    double q = 0.1 * i - 0.2;
    double v = 0.3 - 0.25 * i;
    s.q_traj[0][iq] = q;
    s.v_traj[0][iv] = v;
    for (int k = 0; k < kH; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      v += kDt * JointInput(k, i);
      q += kDt * v;
      s.q_traj[kk + 1][iq] = q;
      s.v_traj[kk + 1][iv] = v;
      s.a_ff_traj[kk][iv] = (s.v_traj[kk + 1][iv] - s.v_traj[kk][iv]) / kDt;
    }
  }
  return s;
}

// The joint rows of a floating (kinodynamic, semi-implicit Euler) plan move
// at the step's own velocity: inside interval k the sampled velocity's rate is
// the acceleration sampled with it, a_ff_traj[k] = (v_{k+1} − v_k)/Δt, held
// over the interval (row H − 1 through the last interval, zero past the
// horizon); at a node time it is v_k bit for bit; it is continuous across the
// nodes and at the horizon's end; and the base rows of the same sample read the
// same interval. The Hermite velocity's rate, (4 − 6α)·u_k, would not be the
// sampled acceleration: up to four times it right after a node (#1282).
TEST_F(SamplerTest, JointVelocitiesAndAccelerationsAreTheStepsOwn) {
  const MPCSolution plan = SemiImplicitEulerFloatingPlan();
  MPCSolutionManager mgr;
  mgr.Init(Config(), layout_);
  mgr.PublishSolution(plan);
  WbcReference ref{};
  WbcReference lo{};
  WbcReference hi{};
  constexpr int64_t kHalf = kDtNs / 2;
  constexpr int64_t kStep = 100'000;  // central-difference half step [ns]
  for (int k = 0; k < kH; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    for (const int64_t d : {int64_t{0}, kDtNs / 5, kHalf - 1, kHalf, 4 * kDtNs / 5, kDtNs - 1}) {
      const int64_t t = kOrigin + k * kDtNs + d;
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t), ref));
      for (int i = 0; i < kNj; ++i) {
        const auto iv = static_cast<std::size_t>(6 + i);
        EXPECT_EQ(ref.a_ref[iv], plan.a_ff_traj[kk][iv])
            << "node " << k << " +" << d << " ns joint " << i;
        EXPECT_NEAR(ref.a_ref[iv], JointInput(k, i), 1e-9)
            << "node " << k << " +" << d << " ns joint " << i;
        if (d == 0) {
          EXPECT_EQ(ref.v_ref[iv], plan.v_traj[kk][iv]) << "node " << k << " joint " << i;
        }
      }
      for (int j = 0; j < kFreeFlyerNv; ++j) {  // the base rows: the same interval
        const auto jj = static_cast<std::size_t>(j);
        EXPECT_EQ(ref.a_ref[jj], plan.a_ff_traj[kk][jj]) << "node " << k << " +" << d << " ns";
      }
      if (d < kStep || d + kStep >= kDtNs) {
        continue;  // the difference would straddle a node
      }
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t - kStep), lo));
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t + kStep), hi));
      for (int i = 0; i < kNj; ++i) {
        const auto iv = static_cast<std::size_t>(6 + i);
        const double rate =
            (hi.v_ref[iv] - lo.v_ref[iv]) / (2.0 * static_cast<double>(kStep) * 1e-9);
        EXPECT_NEAR(rate, ref.a_ref[iv], 1e-6) << "node " << k << " +" << d << " ns joint " << i;
      }
    }
    // Continuous across node k + 1 (and at the horizon's end): the last
    // nanosecond of interval k is within |a|·1 ns of v_{k+1}.
    ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + (k + 1) * kDtNs - 1), lo));
    ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + (k + 1) * kDtNs), hi));
    for (int i = 0; i < kNj; ++i) {
      const auto iv = static_cast<std::size_t>(6 + i);
      EXPECT_EQ(hi.v_ref[iv], plan.v_traj[kk + 1][iv]) << "node " << k + 1 << " joint " << i;
      EXPECT_NEAR(lo.v_ref[iv], hi.v_ref[iv], std::abs(plan.a_ff_traj[kk][iv]) * 2e-9 + 1e-12)
          << "node " << k + 1 << " joint " << i;
    }
  }
  ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + kH * kDtNs), ref));
  for (int i = 0; i < kNj; ++i) {
    EXPECT_EQ(ref.a_ref[static_cast<std::size_t>(6 + i)], 0.0) << "joint " << i;
  }
}

// The Hermite position the joint rows keep meets the nodes and stays within
// Δt²·|u_k|/2 of the integral of the sampled velocity from its node.
TEST_F(SamplerTest, TheJointPositionStaysNearTheIntegralOfTheVelocity) {
  const MPCSolution plan = SemiImplicitEulerFloatingPlan();
  MPCSolutionManager mgr;
  mgr.Init(Config(), layout_);
  mgr.PublishSolution(plan);
  WbcReference ref{};
  for (int k = 0; k < kH; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    for (const int64_t d : {int64_t{0}, kDtNs / 7, 2 * kDtNs / 7, 3 * kDtNs / 7, 4 * kDtNs / 7,
                            5 * kDtNs / 7, 6 * kDtNs / 7, kDtNs - 1}) {
      const double s = static_cast<double>(d) * 1e-9;
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + k * kDtNs + d), ref));
      for (int i = 0; i < kNj; ++i) {
        const auto iq = static_cast<std::size_t>(7 + i);
        const auto iv = static_cast<std::size_t>(6 + i);
        const double integral =
            plan.q_traj[kk][iq] + s * plan.v_traj[kk][iv] + 0.5 * s * s * plan.a_ff_traj[kk][iv];
        EXPECT_LE(std::abs(ref.q_ref[iq] - integral),
                  0.5 * kDt * kDt * std::abs(plan.a_ff_traj[kk][iv]) + 1e-12)
            << "node " << k << " +" << d << " ns joint " << i;
      }
    }
  }
}

// A new plan is sampled from its own first node: right at its origin the
// joint velocity is its v_0 bit for bit, whatever the previous plan was
// moving at there.
TEST_F(SamplerTest, ANewPlanStartsFromItsOwnFirstVelocity) {
  MPCSolution first = SemiImplicitEulerFloatingPlan();
  MPCSolutionManager mgr;
  mgr.Init(Config(), layout_);
  mgr.PublishSolution(first);
  WbcReference ref{};
  ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + 2 * kDtNs + kDtNs / 3), ref));
  MPCSolution next = first;
  next.observation_stamp_ns = first.observation_stamp_ns + 2 * kDtNs + kDtNs / 3;
  for (int i = 0; i < kNj; ++i) {
    next.v_traj[0][static_cast<std::size_t>(6 + i)] += 0.5 + 0.1 * i;
  }
  for (int i = 0; i < kNj; ++i) {  // keep a_ff_traj[0] the step's difference
    const auto iv = static_cast<std::size_t>(6 + i);
    next.a_ff_traj[0][iv] = (next.v_traj[1][iv] - next.v_traj[0][iv]) / kDt;
  }
  mgr.PublishSolution(next);
  const int64_t origin = static_cast<int64_t>(next.observation_stamp_ns) - kOffset;
  ASSERT_TRUE(mgr.SampleReference(q_, v_, At(origin), ref));
  for (int i = 0; i < kNj; ++i) {
    const auto iv = static_cast<std::size_t>(6 + i);
    EXPECT_EQ(ref.v_ref[iv], next.v_traj[0][iv]) << "joint " << i;
    EXPECT_EQ(ref.a_ref[iv], next.a_ff_traj[0][iv]) << "joint " << i;
  }
}

/// SemiImplicitEulerFloatingPlan() with its joint rows rolled out by RK2
/// instead (q⁺ = q + dt·v + dt²/2·u, v⁺ = v + dt·u), a step whose input is
/// held over its interval.
MPCSolution Rk2FloatingPlan() {
  MPCSolution s = FloatingPlan();
  for (int i = 0; i < kNj; ++i) {
    const auto iq = static_cast<std::size_t>(7 + i);
    const auto iv = static_cast<std::size_t>(6 + i);
    double q = 0.1 * i - 0.2;
    double v = 0.3 - 0.25 * i;
    s.q_traj[0][iq] = q;
    s.v_traj[0][iv] = v;
    for (int k = 0; k < kH; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      const double u = JointInput(k, i);
      q += kDt * v + 0.5 * kDt * kDt * u;
      v += kDt * u;
      s.q_traj[kk + 1][iq] = q;
      s.v_traj[kk + 1][iv] = v;
      s.a_ff_traj[kk][iv] = (s.v_traj[kk + 1][iv] - s.v_traj[kk][iv]) / kDt;
    }
  }
  return s;
}

// The joint rows of a plan whose step holds its input over the interval
// (RK2) accelerate at row k throughout interval k, and the held input is the
// rate of the sampled velocity — the same rule as for semi-implicit Euler
// (the sampler does not know the plan's integrator).
TEST_F(SamplerTest, JointAccelerationsOfAnIntervalStepAreHeld) {
  const MPCSolution plan = Rk2FloatingPlan();
  MPCSolutionManager mgr;
  mgr.Init(Config(), layout_);
  mgr.PublishSolution(plan);
  WbcReference ref{};
  WbcReference lo{};
  WbcReference hi{};
  constexpr int64_t kHalf = kDtNs / 2;
  constexpr int64_t kStep = 100'000;  // central-difference half step [ns]
  for (int k = 0; k < kH; ++k) {
    for (const int64_t d : {int64_t{0}, kDtNs / 5, kHalf - 1, kHalf, 4 * kDtNs / 5, kDtNs - 1}) {
      const int64_t t = kOrigin + k * kDtNs + d;
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t), ref));
      for (int i = 0; i < kNj; ++i) {
        const auto iv = static_cast<std::size_t>(6 + i);
        EXPECT_EQ(ref.a_ref[iv], plan.a_ff_traj[static_cast<std::size_t>(k)][iv])
            << "node " << k << " +" << d << " ns joint " << i;
        EXPECT_NEAR(ref.a_ref[iv], JointInput(k, i), 1e-9)
            << "node " << k << " +" << d << " ns joint " << i;
      }
      if (d < kStep || d + kStep >= kDtNs) {
        continue;  // the difference would straddle a node
      }
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t - kStep), lo));
      ASSERT_TRUE(mgr.SampleReference(q_, v_, At(t + kStep), hi));
      for (int i = 0; i < kNj; ++i) {
        const auto iv = static_cast<std::size_t>(6 + i);
        const double rate =
            (hi.v_ref[iv] - lo.v_ref[iv]) / (2.0 * static_cast<double>(kStep) * 1e-9);
        EXPECT_NEAR(ref.a_ref[iv], rate, 1e-6) << "node " << k << " +" << d << " ns joint " << i;
      }
    }
  }
  ASSERT_TRUE(mgr.SampleReference(q_, v_, At(kOrigin + kH * kDtNs), ref));
  for (int i = 0; i < kNj; ++i) {
    EXPECT_EQ(ref.a_ref[static_cast<std::size_t>(6 + i)], 0.0) << "joint " << i;
  }
}

// Base rate consistency (report): the central difference of the sampled
// base position against R · v_lin of the sample — they differ by O(dt · a)
// (the twist is interpolated linearly, the position by Hermite).
TEST_F(SamplerTest, ReportsTheBaseRateConsistency) {
  mgr_.PublishSolution(FloatingPlan());
  constexpr int64_t kH_ns = 100'000;
  double worst = 0.0;
  for (int64_t tau = kDtNs / 3; tau < (kH - 1) * kDtNs; tau += 7'777'777) {
    ASSERT_TRUE(Sample(kOrigin + tau + kH_ns));
    const Eigen::Vector3d p1(ref_.q_ref[0], ref_.q_ref[1], ref_.q_ref[2]);
    ASSERT_TRUE(Sample(kOrigin + tau - kH_ns));
    const Eigen::Vector3d p0(ref_.q_ref[0], ref_.q_ref[1], ref_.q_ref[2]);
    ASSERT_TRUE(Sample(kOrigin + tau));
    const Eigen::Quaterniond r(ref_.q_ref[6], ref_.q_ref[3], ref_.q_ref[4], ref_.q_ref[5]);
    const Eigen::Vector3d rv = r * Eigen::Vector3d(ref_.v_ref[0], ref_.v_ref[1], ref_.v_ref[2]);
    worst = std::max(worst, ((p1 - p0) / (2e-9 * kH_ns) - rv).norm());
  }
  RecordProperty("base_rate_mismatch_mps", std::to_string(worst));
  std::printf("[sampler] base rate: max |dp/dt - R v_lin| = %.3e m/s\n", worst);
  EXPECT_LT(worst, 1e-3);
}

// ── Wrench and contact mask ────────────────────────────────────────────────

TEST_F(SamplerTest, TheWrenchIsHeldAndMaskedByTheIntervalsMode) {
  const MPCSolution plan = FloatingPlan();
  mgr_.PublishSolution(plan);
  for (int k = 0; k <= kH; ++k) {
    for (const int64_t d : {int64_t{0}, kDtNs / 2, kDtNs - 1}) {
      if (k == kH && d != 0) {
        continue;
      }
      ASSERT_TRUE(Sample(kOrigin + k * kDtNs + d));
      const int kw = std::min(k, kH - 1);
      const auto kk = static_cast<std::size_t>(kw);
      EXPECT_EQ(ref_.contact_mask, plan.node_mode[kk]) << "node " << k;
      for (int c = 0; c < 2; ++c) {
        const bool active = ((plan.node_mode[kk] >> c) & 1U) != 0U;
        for (int i = 6 * c; i < 6 * c + 6; ++i) {
          const auto ii = static_cast<std::size_t>(i);
          EXPECT_EQ(ref_.wrench_ref[ii], active ? plan.lambda_traj[kk][ii] : 0.0)
              << "node " << k << " slot " << i;
        }
      }
      // The base acceleration is the interval's mean, held.
      for (int i = 0; i < 6; ++i) {
        const auto ii = static_cast<std::size_t>(i);
        EXPECT_EQ(ref_.a_ref[ii], k == kH ? 0.0 : plan.a_ff_traj[kk][ii]) << "node " << k;
      }
    }
  }
}

// Contact 0 swings over nodes 0–2 and 5–6, contact 1 over 3–8 and is not back
// within the horizon: each open contact is given its own next touch-down, one
// that is held none, at every phase of an interval.
TEST_F(SamplerTest, TheTouchDownIsTheTimeToTheNodeThatClosesTheContact) {
  MPCSolution plan = FloatingPlan();
  constexpr std::array<uint32_t, kH + 1> kModes = {0b10, 0b10, 0b10, 0b01, 0b01,
                                                   0b00, 0b00, 0b01, 0b01};
  std::copy(kModes.begin(), kModes.end(), plan.node_mode.begin());
  mgr_.PublishSolution(plan);
  for (int k = 0; k < kH; ++k) {
    for (const int64_t d : {int64_t{0}, kDtNs / 2, kDtNs - 1}) {
      SCOPED_TRACE(::testing::Message() << "node " << k << " + " << d);
      ASSERT_TRUE(Sample(kOrigin + k * kDtNs + d));
      const int down = k < 3 ? 3 : (k == 5 || k == 6) ? 7 : -1;
      const double want = down < 0 ? 0.0 : static_cast<double>((down - k) * kDtNs - d) * 1e-9;
      EXPECT_NEAR(ref_.touch_down_in_s[0], want, 1e-15);
      EXPECT_EQ(ref_.touch_down_in_s[1], 0.0);
    }
  }
  ASSERT_TRUE(Sample(kOrigin + kH * kDtNs));
  EXPECT_EQ(ref_.touch_down_in_s[0], 0.0) << "nothing is ahead beyond the horizon";
  // Down on the last node only: still the plan's.
  plan.node_mode.fill(0b10U);
  plan.node_mode[static_cast<std::size_t>(kH)] = 0b11U;
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(Sample(kOrigin));
  EXPECT_NEAR(ref_.touch_down_in_s[0], kH * kDt, 1e-12);
}

// At the full horizon the last interval reads row H − 1 of the H-row arrays
// (the old kernel read row H, past the end); the fixed-base Interpolate path
// too.
TEST_F(SamplerTest, TheLastIntervalAtTheFullHorizonReadsRowHMinusOne) {
  MPCSolution plan = FloatingPlan(kMaxHorizon);
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(Sample(kOrigin + (kMaxHorizon - 1) * kDtNs + kDtNs / 2));
  const auto last = static_cast<std::size_t>(kMaxHorizon - 1);
  const uint32_t mode = plan.node_mode[last];
  EXPECT_EQ(ref_.contact_mask, mode);
  for (int i = 0; i < 12; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    const bool active = ((mode >> (i / 6)) & 1U) != 0U;
    EXPECT_EQ(ref_.wrench_ref[ii], active ? plan.lambda_traj[last][ii] : 0.0) << "slot " << i;
  }

  TrajectoryInterpolator interp;
  interp.Init(kNj, kNj, 12);
  MPCSolution fixed = FixedFromFloating(plan);
  fixed.n_contact_vars = 12;
  ASSERT_TRUE(interp.SetSolution(fixed, 0));
  Eigen::VectorXd q(kNj), v(kNj), a(kNj), lambda(12);
  InterpMeta meta{};
  interp.Interpolate(At((kMaxHorizon - 1) * kDtNs + kDtNs / 2), q, v, a, lambda, meta);
  ASSERT_TRUE(meta.valid);
  for (int i = 0; i < 12; ++i) {
    EXPECT_EQ(lambda[i], plan.lambda_traj[last][static_cast<std::size_t>(i)]) << "slot " << i;
  }
}

// ── Short circuits and the two public paths ───────────────────────────────

TEST_F(SamplerTest, ANonFiniteSampleIsRefusedAndTheRestStillSamples) {
  MPCSolution plan = FloatingPlan();
  // In the base quaternion: only the configuration reference turns NaN.
  plan.q_traj[3][4] = std::numeric_limits<double>::quiet_NaN();
  mgr_.PublishSolution(plan);
  EXPECT_FALSE(Sample(kOrigin + 2 * kDtNs + kDtNs / 2)) << "interval 2 reads node 3";
  EXPECT_FALSE(ref_.valid);
  EXPECT_TRUE(Sample(kOrigin + 5 * kDtNs + kDtNs / 2)) << "pass control: interval 5";
}

TEST_F(SamplerTest, BothPublicPathsSampleTheOnePlan) {
  MPCSolution plan = FloatingPlan();
  mgr_.PublishSolution(plan);
  Eigen::VectorXd q_ref(layout_.nq), v_ref(layout_.nv), a_ff(layout_.nv), lambda(12),
      u_fb(layout_.nv);
  InterpMeta meta{};
  ASSERT_TRUE(
      mgr_.ComputeReference(q_, v_, At(kOrigin + kDtNs), q_ref, v_ref, a_ff, lambda, u_fb, meta));
  ASSERT_TRUE(Sample(kOrigin + kDtNs)) << "the plan ComputeReference took is held for both";
  EXPECT_EQ(ref_.plan_id, mgr_.ActivePlanId());
  for (int i = 0; i < layout_.nq; ++i) {
    EXPECT_EQ(ref_.q_ref[static_cast<std::size_t>(i)], q_ref[i]);
  }
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(Sample(kOrigin + 2 * kDtNs));
  const uint64_t taken = ref_.plan_id;
  ASSERT_TRUE(mgr_.ComputeReference(q_, v_, At(kOrigin + 2 * kDtNs), q_ref, v_ref, a_ff, lambda,
                                    u_fb, meta));
  EXPECT_EQ(mgr_.ActivePlanId(), taken) << "a plan taken by one path is the other's";
}

// A plan that claims more gain nodes, or a larger gain, than the payload
// holds is refused as a dimension mismatch.
TEST_F(SamplerTest, APlanBeyondTheGainCapacityIsRefused) {
  MPCSolution plan = FloatingPlan();
  plan.gain_nodes = kMaxGainNodes + 1;
  mgr_.PublishSolution(plan);
  EXPECT_FALSE(Sample(kOrigin));
  EXPECT_EQ(mgr_.DimensionRejections(), 1u);
  plan.gain_nodes = 0;  // pass control
  mgr_.PublishSolution(plan);
  EXPECT_TRUE(Sample(kOrigin));
}

// A configuration Init refused stays off: SetEnabled(true) does not turn it on.
TEST(SamplerConfig, ARefusedConfigCannotBeReEnabled) {
  MPCSolutionManager mgr;
  mgr.Init(YAML::Load("{enabled: true, max_policy_age_s: -1.0}"), FloatingLayout());
  ASSERT_FALSE(mgr.ConfigValid());
  mgr.SetEnabled(true);
  EXPECT_FALSE(mgr.Enabled());
  mgr.Init(YAML::Load("{enabled: false}"), FloatingLayout());  // pass control
  mgr.SetEnabled(true);
  EXPECT_TRUE(mgr.Enabled());
}

// A re-Init clears what the earlier one set: the block caps of a floating
// layout do not stay on the Riccati of a fixed one, and an interpolator
// whose re-Init was refused samples nothing.
TEST(SamplerReInit, ReInitClearsTheBlockCapsAndARefusedInterpolatorSamplesNothing) {
  RiccatiFeedback fb;
  fb.Init(9, 15, 18);
  RiccatiBlockCaps caps{};
  caps.fill(1e-3);
  ASSERT_TRUE(fb.SetBlockCaps(caps, 9, true));
  fb.Init(9, 9, 18);
  fb.SetMaxDeltaXNorm(10.0);
  std::vector<double> K(9 * 18, 1.0);
  fb.SetGain(K.data(), 9, 18);
  Eigen::VectorXd dx = Eigen::VectorXd::Constant(18, 0.01);
  Eigen::VectorXd u(9);
  ASSERT_TRUE(fb.ComputeFromDelta(dx, u));
  EXPECT_EQ(fb.LastScale(), 1.0) << "the single norm cap of the new Init, not the old block caps";

  TrajectoryInterpolator interp;
  interp.Init(kNj, kNj, 0);
  interp.Init(kMaxNq + 1, kNj, 0);
  (void)interp.SetSolution(FixedFromFloating(FloatingPlan()), 0);
  double q[kNj] = {7.0, 7.0, 7.0};
  double v[kNj] = {};
  double a[kNj] = {};
  uint32_t mask = 0;
  EXPECT_FALSE(interp.Sample(0, WbLayout::FixedBase(kNj, kNj, 0), q, v, a, nullptr, mask).valid);
  EXPECT_EQ(q[0], 7.0) << "nothing written";
}

TEST(SamplerProvenance, TheReferenceCarriesThePlansProvenance) {
  MPCSolutionManager mgr;
  const WbLayout l = FloatingLayout();
  mgr.Init(Config(), l);
  MPCSolution plan = FloatingPlan();
  plan.observation_sequence = 41;
  plan.observation_source_sequence = 0xABCDEF0123ULL;
  plan.model_epoch = 0;
  plan.state_epoch = 0;
  plan.schedule_id = 0x5555AAAA5555AAAAULL;
  plan.schedule_epoch = 9;
  plan.schedule_revision = 11;
  plan.landing_support_s = 0.105;
  plan.solve_duration_ns = 12345;
  plan.converged = true;
  mgr.PublishSolution(plan);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(l.nq), v = Eigen::VectorXd::Zero(l.nv);
  WbcReference ref{};
  ASSERT_TRUE(mgr.SampleReference(q, v, At(kOrigin), ref));
  EXPECT_EQ(ref.observation_stamp_ns, kObs);
  EXPECT_EQ(ref.observation_sequence, 41u);
  EXPECT_EQ(ref.observation_source_sequence, 0xABCDEF0123ULL);
  EXPECT_EQ(ref.schedule_id, 0x5555AAAA5555AAAAULL);
  EXPECT_EQ(ref.schedule_epoch, 9u);
  EXPECT_EQ(ref.schedule_revision, 11u);
  EXPECT_EQ(ref.landing_support_s, 0.105);
  EXPECT_EQ(ref.solve_duration_ns, 12345u);
  EXPECT_TRUE(ref.converged);
  EXPECT_EQ(ref.plan_id, 1u);
  EXPECT_EQ(ref.receive_stamp_ns, At(kOrigin));
  EXPECT_EQ(ref.nq, l.nq);
  EXPECT_EQ(ref.nv, l.nv);
  EXPECT_EQ(ref.n_contact_vars, 12);
  EXPECT_TRUE(ref.valid);
}

// ── Riccati on a floating base (public G1) ─────────────────────────────────

class FloatingRiccatiTest : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!std::filesystem::exists(test_utils::kG1Urdf)) {
      GTEST_SKIP() << "G1 URDF not found at " << test_utils::kG1Urdf;
    }
    model_ = test_utils::BuildG1Floating();
    ASSERT_EQ(handler_.Init(model_, YAML::Load(test_utils::kG1SolesYaml)),
              RobotModelInitError::kNoError);
    layout_ = WbLayout::FromHandler(handler_);
    q_ref_ = pinocchio::neutral(model_);
    q_ref_[2] = 0.75;
    const Eigen::Quaterniond r = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX());
    q_ref_.segment<4>(3) = r.coeffs();  // xyzw
    v_ref_ = Eigen::VectorXd::Zero(model_.nv);
    std::mt19937_64 rng(20261114);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    for (int g = 0; g < kMaxGainNodes; ++g) {
      K_[static_cast<std::size_t>(g)] = Eigen::MatrixXd(layout_.nu, layout_.ndx);
      for (int i = 0; i < layout_.nu; ++i) {
        for (int j = 0; j < layout_.ndx; ++j) {
          K_[static_cast<std::size_t>(g)](i, j) = u(rng);
        }
      }
      K_base_[static_cast<std::size_t>(g)] = Eigen::MatrixXd(layout_.n_base_v, layout_.ndx);
      for (int i = 0; i < layout_.n_base_v; ++i) {
        for (int j = 0; j < layout_.ndx; ++j) {
          K_base_[static_cast<std::size_t>(g)](i, j) = u(rng);
        }
      }
    }
  }

  /// A plan at rest at q_ref_ with kMaxGainNodes distinct gains.
  MPCSolution Plan() const {
    MPCSolution s{};
    s.horizon_length = kH;
    s.dt_node = kDt;
    MarkSolved(s, true);
    s.nq = layout_.nq;
    s.nv = layout_.nv;
    s.nu = layout_.nu;
    s.nx = layout_.nq + layout_.nv;
    s.ndx = layout_.ndx;
    s.n_contact_vars = layout_.n_contact_vars;
    s.observation_stamp_ns = kObs;
    s.gain_nodes = kMaxGainNodes;
    for (int k = 0; k <= kH; ++k) {
      for (int i = 0; i < layout_.nq; ++i) {
        s.q_traj[static_cast<std::size_t>(k)][static_cast<std::size_t>(i)] = q_ref_[i];
      }
    }
    for (int g = 0; g < kMaxGainNodes; ++g) {
      EXPECT_TRUE(PackRiccatiGainRowMajor(K_[static_cast<std::size_t>(g)],
                                          s.K_riccati[static_cast<std::size_t>(g)].data(),
                                          s.K_riccati[static_cast<std::size_t>(g)].size()));
      EXPECT_TRUE(PackRiccatiGainRowMajor(K_base_[static_cast<std::size_t>(g)],
                                          s.K_base[static_cast<std::size_t>(g)].data(),
                                          s.K_base[static_cast<std::size_t>(g)].size()));
    }
    s.base_gain = true;
    return s;
  }

  void Init(const std::string& riccati_yaml = "") {
    YAML::Node cfg = Config();
    cfg["riccati"] =
        riccati_yaml.empty() ? YAML::Load("{max_delta_x_norm: 1.0e6}") : YAML::Load(riccati_yaml);
    mgr_.Init(cfg, layout_, &model_);
    ASSERT_TRUE(mgr_.ConfigValid());
    mgr_.PublishSolution(Plan());
  }

  /// `Δx` built by hand: the free-flyer block from the SE(3) log of
  /// M_ref⁻¹·M_cur (pinocchio's log6 on placements built here), the joints
  /// and velocities by subtraction.
  Eigen::VectorXd OracleDx(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    const auto placement = [](const Eigen::VectorXd& x) {
      const Eigen::Quaterniond r(x[6], x[3], x[4], x[5]);
      return pinocchio::SE3(r.normalized().toRotationMatrix(), x.head<3>());
    };
    const int nv = model_.nv;
    Eigen::VectorXd dx(2 * nv);
    dx.head<6>() = pinocchio::log6(placement(q_ref_).actInv(placement(q))).toVector();
    dx.segment(6, nv - 6) = q.tail(model_.nq - 7) - q_ref_.tail(model_.nq - 7);
    dx.tail(nv) = v - v_ref_;
    return dx;
  }

  /// @p got against K.row(row) · Δx · scale, within its rounding.
  void ExpectRow(const Eigen::MatrixXd& K, int row, const Eigen::VectorXd& dx, double scale,
                 double got, const char* what) const {
    double want = 0.0;
    double mag = 0.0;
    for (int j = 0; j < layout_.ndx; ++j) {
      want += K(row, j) * dx[j];
      mag += std::abs(K(row, j) * dx[j]);
    }
    want *= scale;
    EXPECT_LE(std::abs(got - want), 1e-12 * std::max(1.0, mag) + 4.0 * layout_.ndx * kEps * mag)
        << what << " row " << row;
  }

  /// The acceleration feedback: the base rows are K_base_g · Δx · scale, the
  /// joint rows the accel rows of K_g · Δx · scale.
  void Expect(int g, const Eigen::VectorXd& dx, double scale, const WbcReference& ref,
              const char* what) const {
    for (int i = 0; i < layout_.n_acc; ++i) {
      ExpectRow(K_[static_cast<std::size_t>(g)], layout_.acc_u_offset + i, dx, scale,
                ref.u_fb_acc[static_cast<std::size_t>(layout_.n_base_v + i)], what);
    }
    for (int i = 0; i < layout_.n_base_v; ++i) {
      ExpectRow(K_base_[static_cast<std::size_t>(g)], i, dx, scale,
                ref.u_fb_acc[static_cast<std::size_t>(i)], what);
    }
  }

  /// No part of the feedback, and @p skips samples counted without one.
  void ExpectNoFeedback(const WbcReference& ref, std::uint64_t skips, const char* what) const {
    for (const double x : ref.u_fb_acc) {
      EXPECT_EQ(x, 0.0) << what;
    }
    for (const double x : ref.wrench_fb) {
      EXPECT_EQ(x, 0.0) << what;
    }
    EXPECT_EQ(mgr_.FeedbackSkips(), skips) << what;
  }

  pinocchio::Model model_;
  RobotModelHandler handler_;
  WbLayout layout_;
  Eigen::VectorXd q_ref_, v_ref_;
  std::array<Eigen::MatrixXd, kMaxGainNodes> K_;
  std::array<Eigen::MatrixXd, kMaxGainNodes> K_base_;
  MPCSolutionManager mgr_;
  WbcReference ref_{};
};

/// @p q_ref_ perturbed in every block.
Eigen::VectorXd Perturbed(const Eigen::VectorXd& q_ref, const pinocchio::Model& model) {
  Eigen::VectorXd dq = Eigen::VectorXd::Zero(model.nv);
  for (int i = 0; i < model.nv; ++i) {
    dq[i] = 0.01 * std::sin(1.0 + i);
  }
  Eigen::VectorXd q(model.nq);
  pinocchio::integrate(model, q_ref, dq, q);
  return q;
}

TEST_F(FloatingRiccatiTest, TheFeedbackIsTheGainTimesTheTangentDifference) {
  Init();
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  Eigen::VectorXd v(model_.nv);
  for (int i = 0; i < model_.nv; ++i) {
    v[i] = 0.02 * std::cos(2.0 * i);
  }
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  Expect(0, OracleDx(q, v), 1.0, ref_, "node 0");
}

// The gain of the interval the sample reads, ⌊τ / dt⌋: node k's from node
// k's time up to a nanosecond before node k + 1's, through the half node
// where the nearest node would already be k + 1; past the last shipped gain
// node the last one, counted — and only there.
TEST_F(FloatingRiccatiTest, TheGainOfTheSampledIntervalIsUsedAndAClampIsCounted) {
  Init();
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd dx = OracleDx(q, v);
  const std::array<std::pair<int64_t, int>, 9> cases = {{{0, 0},
                                                         {kDtNs / 2 - 1, 0},
                                                         {kDtNs / 2, 0},
                                                         {kDtNs - 1, 0},
                                                         {kDtNs, 1},
                                                         {2 * kDtNs - 1, 1},
                                                         {2 * kDtNs + kDtNs / 2, 2},
                                                         {3 * kDtNs, 3},
                                                         {4 * kDtNs - 1, 3}}};
  for (const auto& [tau, node] : cases) {
    ASSERT_TRUE(mgr_.SampleReference(q, v, At(static_cast<int64_t>(kObs) + tau), ref_));
    const std::string what = "tau " + std::to_string(tau);
    Expect(node, dx, 1.0, ref_, what.c_str());
  }
  EXPECT_EQ(mgr_.GainNodeClamps(), 0u) << "a plan within its gain nodes clamps nothing";
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(static_cast<int64_t>(kObs) + 4 * kDtNs), ref_));
  Expect(kMaxGainNodes - 1, dx, 1.0, ref_, "clamped");
  EXPECT_EQ(mgr_.GainNodeClamps(), 1u);
}

// Gain, feedforward and contact mask read one interval: a nanosecond before
// node k all three are node k − 1's, at node k all three are node k's — for
// a plan whose origin is its observation and for one moved back off it.
TEST_F(FloatingRiccatiTest, GainFeedforwardAndMaskSwitchOnTheSameTick) {
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd dx = OracleDx(q, v);
  const int nb = layout_.n_base_v;
  for (const int64_t offset : {int64_t{0}, int64_t{7'654'321}}) {
    MPCSolution plan = Plan();
    plan.horizon_offset_ns = offset;
    for (int k = 0; k < kH; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      plan.node_mode[kk] = static_cast<uint32_t>(k + 1);
      for (int i = 0; i < layout_.n_acc; ++i) {
        plan.a_ff_traj[kk][static_cast<std::size_t>(nb + i)] = 0.1 * (k + 1) + 0.01 * i;
      }
    }
    YAML::Node cfg = Config();
    cfg["riccati"] = YAML::Load("{max_delta_x_norm: 1.0e6}");
    MPCSolutionManager mgr;
    mgr.Init(cfg, layout_, &model_);
    ASSERT_TRUE(mgr.ConfigValid());
    mgr.PublishSolution(plan);
    WbcReference ref{};
    const int64_t origin = static_cast<int64_t>(kObs) - offset;
    for (int k = 1; k < kMaxGainNodes; ++k) {
      for (const int64_t d : {int64_t{-1}, int64_t{0}}) {
        const int node = d < 0 ? k - 1 : k;
        const auto nn = static_cast<std::size_t>(node);
        ASSERT_TRUE(mgr.SampleReference(q, v, At(origin + k * kDtNs + d), ref));
        const std::string what = "offset " + std::to_string(offset) + " node " + std::to_string(k) +
                                 (d < 0 ? " − 1 ns" : "");
        EXPECT_EQ(ref.contact_mask, plan.node_mode[nn]) << what;
        for (int i = 0; i < layout_.n_acc; ++i) {
          const auto ii = static_cast<std::size_t>(nb + i);
          EXPECT_EQ(ref.a_ref[ii], plan.a_ff_traj[nn][ii]) << what << " joint " << i;
        }
        Expect(node, dx, 1.0, ref, what.c_str());
      }
    }
    EXPECT_EQ(mgr.GainNodeClamps(), 0u) << "offset " << offset;
  }
}

// One block perturbed at a time, its cap set below the perturbation: the
// whole feedback scales by cap / ‖Δx_b‖; with the cap above it, by 1. A
// regression that reported the wrong block, or a stale factor, would make the
// log blame a cap that did not bind.
TEST_F(FloatingRiccatiTest, EachBlockCapScalesTheWholeFeedback) {
  const auto& names = kRiccatiBlockNames;
  const int nv = model_.nv;
  for (int b = 0; b < 6; ++b) {
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(nv);
    Eigen::VectorXd v = Eigen::VectorXd::Zero(nv);
    const int entry = b == 0 ? 1 : b == 1 ? 4 : b == 2 ? 9 : b == 3 ? 0 : b == 4 ? 5 : 12;
    (b < 3 ? dq : v)[entry] = 0.02;
    Eigen::VectorXd q(model_.nq);
    pinocchio::integrate(model_, q_ref_, dq, q);
    const Eigen::VectorXd dx = OracleDx(q, v);
    const auto block = [&](int bb) {
      const int s[] = {0, 3, 6, nv, nv + 3, nv + 6, 2 * nv};
      return dx.segment(s[bb], s[bb + 1] - s[bb]).norm();
    };
    for (const double cap : {0.005, 1.0}) {
      const std::string yaml = std::string("{max_delta_x_norm: 1.0e6, max_delta_blocks: {") +
                               names[static_cast<std::size_t>(b)] + ": " + std::to_string(cap) +
                               "}}";
      Init(yaml);
      ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
      const double nb = block(b);
      const double scale = nb > cap ? cap / nb : 1.0;
      Expect(0, dx, scale, ref_, names[static_cast<std::size_t>(b)]);
      // The diagnostic pair names the cap that did it, and none when none did.
      EXPECT_DOUBLE_EQ(mgr_.FeedbackCapScale(), scale) << names[static_cast<std::size_t>(b)];
      EXPECT_EQ(mgr_.FeedbackCapBlock(), nb > cap ? b : -1) << names[static_cast<std::size_t>(b)];
    }
  }
}

// A base rotation error close to π: the feedback fades to 0 over the last
// 0.2 rad, so the log map's axis flip at π cannot chatter.
TEST_F(FloatingRiccatiTest, ARotationErrorNearPiFadesTheFeedbackOut) {
  Init();
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::Vector3d axis = Eigen::Vector3d(0.3, -1.0, 0.4).normalized();
  const auto rotated = [&](double theta) {
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(model_.nv);
    dq.segment<3>(3) = theta * axis;
    Eigen::VectorXd q(model_.nq);
    pinocchio::integrate(model_, q_ref_, dq, q);
    return q;
  };
  for (const double theta : {kPi - 0.1, kPi - 1e-3}) {
    const Eigen::VectorXd q = rotated(theta);
    const Eigen::VectorXd dx = OracleDx(q, v);
    const double th = dx.segment<3>(3).norm();
    ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
    Expect(0, dx, std::max(0.0, (kPi - th) / kRotationFadeRad), ref_, "near pi");
  }
  // Either side of π the log flips its axis; each side is faded by its own
  // factor, so the jump across π is bounded by the two faded magnitudes.
  const Eigen::VectorXd q_below = rotated(kPi - 1e-3);
  const Eigen::VectorXd q_above = rotated(kPi + 1e-3);
  const Eigen::VectorXd dx_below = OracleDx(q_below, v);
  const Eigen::VectorXd dx_above = OracleDx(q_above, v);
  const double f_below = (kPi - dx_below.segment<3>(3).norm()) / kRotationFadeRad;
  const double f_above = (kPi - dx_above.segment<3>(3).norm()) / kRotationFadeRad;
  ASSERT_TRUE(mgr_.SampleReference(q_below, v, At(kObs), ref_));
  Expect(0, dx_below, f_below, ref_, "below pi");
  const WbcReference below = ref_;
  ASSERT_TRUE(mgr_.SampleReference(q_above, v, At(kObs), ref_));
  Expect(0, dx_above, f_above, ref_, "above pi");
  for (int i = 0; i < layout_.n_acc; ++i) {
    const auto ii = static_cast<std::size_t>(layout_.n_base_v + i);
    const int row = layout_.acc_u_offset + i;
    const double bound = f_below * std::abs((K_[0].row(row) * dx_below)(0)) +
                         f_above * std::abs((K_[0].row(row) * dx_above)(0));
    EXPECT_LE(std::abs(below.u_fb_acc[ii] - ref_.u_fb_acc[ii]), bound + 1e-12) << "row " << i;
  }
}

// Two blocks over their caps: the smaller of the two ratios wins.
TEST_F(FloatingRiccatiTest, TwoBlocksOverTheirCapsTakeTheSmallerRatio) {
  Eigen::VectorXd dq = Eigen::VectorXd::Zero(model_.nv);
  dq[1] = 0.02;   // base position
  dq[10] = 0.05;  // a joint
  Eigen::VectorXd q(model_.nq);
  pinocchio::integrate(model_, q_ref_, dq, q);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const Eigen::VectorXd dx = OracleDx(q, v);
  Init("{max_delta_x_norm: 1.0e6, max_delta_blocks: {base_position: 0.01, joint_position: 0.01}}");
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  const double s_pos = 0.01 / dx.segment<3>(0).norm();
  const double s_joint = 0.01 / dx.segment(6, model_.nv - 6).norm();
  ASSERT_LT(s_joint, s_pos);
  Expect(0, dx, s_joint, ref_, "two blocks");
}

// The floating ComputeReference puts the joint feedback at the joints'
// tangent entries, as SampleReference does — not on the base rows.
TEST_F(FloatingRiccatiTest, ComputeReferencePutsTheJointFeedbackOnTheJointRows) {
  Init();
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  Eigen::VectorXd q_ref(model_.nq), v_ref(model_.nv), a(model_.nv), lambda(12), u_fb(model_.nv);
  InterpMeta meta{};
  ASSERT_TRUE(mgr_.ComputeReference(q, v, At(kObs), q_ref, v_ref, a, lambda, u_fb, meta));
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  for (int i = 0; i < model_.nv; ++i) {
    EXPECT_EQ(u_fb[i], ref_.u_fb_acc[static_cast<std::size_t>(i)]) << "row " << i;
  }
}

// The wrench part of the feedback: the gain's wrench rows, scaled like the
// acceleration rows, of the contacts the interval holds — K_base leaves the
// others out of the momentum balance, so a force on one of them would break it
// — next to the unchanged feedforward; ComputeReference's lambda_ref is their
// sum.
TEST_F(FloatingRiccatiTest, TheWrenchFeedbackIsTheGainsOnTheHeldContactsOnly) {
  Init("{max_delta_x_norm: 1.0e6, gain_scale: 0.5}");
  MPCSolution plan = Plan();
  plan.node_mode.fill(0b10U);
  for (int i = 0; i < layout_.n_contact_vars; ++i) {
    plan.lambda_traj[0][static_cast<std::size_t>(i)] = 100.0 + i;
  }
  mgr_.PublishSolution(plan);
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  const Eigen::VectorXd dx = OracleDx(q, v);
  for (int i = 0; i < 6; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    EXPECT_EQ(ref_.wrench_fb[ii], 0.0) << "the open contact, row " << i;
    EXPECT_EQ(ref_.wrench_ref[6 + ii], 106.0 + i) << "without the feedback";
    ExpectRow(K_[0], 6 + i, dx, 0.5, ref_.wrench_fb[6 + ii], "the held contact");
  }

  Eigen::VectorXd q_ref(model_.nq), v_ref(model_.nv), a(model_.nv), lambda(12), u_fb(model_.nv);
  InterpMeta meta{};
  ASSERT_TRUE(mgr_.ComputeReference(q, v, At(kObs), q_ref, v_ref, a, lambda, u_fb, meta));
  for (int i = 0; i < 12; ++i) {
    const auto ii = static_cast<std::size_t>(i);
    EXPECT_EQ(lambda[i], ref_.wrench_ref[ii] + ref_.wrench_fb[ii]) << "row " << i;
  }
}

// A plan whose base rows could not be computed gets no feedback at all, not
// the joint rows alone: those ask for a contact force of the wrong sign.
TEST_F(FloatingRiccatiTest, APlanWithoutItsBaseRowsGetsNoFeedbackCounted) {
  Init();
  MPCSolution plan = Plan();
  plan.base_gain = false;
  mgr_.PublishSolution(plan);
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  ExpectNoFeedback(ref_, 1, "no base rows");
}

// Past the last gain node the last one is used — unless the contacts changed
// since: its base rows balance the forces of other contacts than the ones held.
TEST_F(FloatingRiccatiTest, AClampOntoAnotherContactModeGetsNoFeedbackCounted) {
  Init();
  MPCSolution plan = Plan();
  plan.node_mode.fill(0b11U);
  for (std::size_t k = kMaxGainNodes + 1; k < plan.node_mode.size(); ++k) {
    plan.node_mode[k] = 0b01U;
  }
  mgr_.PublishSolution(plan);
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  ASSERT_TRUE(
      mgr_.SampleReference(q, v, At(static_cast<int64_t>(kObs) + kMaxGainNodes * kDtNs), ref_));
  Expect(kMaxGainNodes - 1, OracleDx(q, v), 1.0, ref_, "clamped, the same contacts");
  EXPECT_EQ(mgr_.FeedbackSkips(), 0u);
  ASSERT_TRUE(mgr_.SampleReference(
      q, v, At(static_cast<int64_t>(kObs) + (kMaxGainNodes + 1) * kDtNs), ref_));
  ExpectNoFeedback(ref_, 1, "clamped, other contacts");
}

// Past the horizon the sample holds the last interval's wrench and contacts
// (node H has neither): those are the contacts the clamped gain has to fit.
TEST_F(FloatingRiccatiTest, PastTheHorizonTheClampIsJudgedByTheHeldContacts) {
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  const uint64_t past = At(static_cast<int64_t>(kObs) + kH * kDtNs);
  Init();
  MPCSolution plan = Plan();
  plan.node_mode.fill(0b11U);
  plan.node_mode[static_cast<std::size_t>(kH)] = 0b01U;
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(mgr_.SampleReference(q, v, past, ref_));
  ASSERT_TRUE(ref_.beyond_horizon);
  Expect(kMaxGainNodes - 1, OracleDx(q, v), 1.0, ref_, "the held contacts are the gain's");
  EXPECT_EQ(mgr_.FeedbackSkips(), 0u);

  Init();
  plan.node_mode[static_cast<std::size_t>(kH)] = 0b11U;
  plan.node_mode[static_cast<std::size_t>(kH) - 1] = 0b01U;
  mgr_.PublishSolution(plan);
  ASSERT_TRUE(mgr_.SampleReference(q, v, past, ref_));
  ASSERT_TRUE(ref_.beyond_horizon);
  ExpectNoFeedback(ref_, 1, "only node H has the gain's contacts");
}

// base_of_joint_acc is the sampled interval's (clamped like the gain), with the
// feedback off as well; a plan without base rows gives zeros.
TEST_F(FloatingRiccatiTest, TheBaseShareOfAJointIsTheSampledIntervals) {
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  MPCSolution plan = Plan();
  for (int g = 0; g < kMaxGainNodes; ++g) {
    for (std::size_t j = 0; j < plan.base_of_joint_acc[0].size(); ++j) {
      plan.base_of_joint_acc[static_cast<std::size_t>(g)][j].fill(100.0 * (g + 1) +
                                                                  static_cast<double>(j));
    }
  }
  for (const char* riccati : {"{}", "{enabled: false}"}) {
    Init(riccati);
    plan.base_gain = true;
    mgr_.PublishSolution(plan);
    for (const int node : {0, 2, kMaxGainNodes + 1}) {
      ASSERT_TRUE(mgr_.SampleReference(q, v, At(static_cast<int64_t>(kObs) + node * kDtNs), ref_));
      const auto g = static_cast<std::size_t>(std::min(node, kMaxGainNodes - 1));
      EXPECT_EQ(ref_.base_of_joint_acc, plan.base_of_joint_acc[g]) << riccati << " node " << node;
    }
    plan.base_gain = false;
    mgr_.PublishSolution(plan);
    ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
    EXPECT_EQ(ref_.base_of_joint_acc, BaseOfJointAcc{}) << riccati << " no base rows";
  }
}

// A node quaternion off unit length (beyond the layout's tolerance): the
// reference samples, the feedback is skipped and counted.
TEST_F(FloatingRiccatiTest, ANonUnitNodeQuaternionSkipsTheFeedbackCounted) {
  Init();
  MPCSolution plan = Plan();
  for (std::size_t j = 3; j < 7; ++j) {
    plan.q_traj[0][j] *= 1.001;
  }
  mgr_.PublishSolution(plan);
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  EXPECT_EQ(mgr_.FeedbackSkips(), 1u);
  for (double u : ref_.u_fb_acc) {
    EXPECT_EQ(u, 0.0);
  }
  mgr_.PublishSolution(Plan());  // pass control
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));
  EXPECT_EQ(mgr_.FeedbackSkips(), 1u);
}

TEST_F(FloatingRiccatiTest, AZeroGainScaleGivesNoFeedback) {
  Init();
  mgr_.SetRiccatiGainScale(0.0);
  ASSERT_TRUE(mgr_.SampleReference(Perturbed(q_ref_, model_), Eigen::VectorXd::Zero(model_.nv),
                                   At(kObs), ref_));
  for (double u : ref_.u_fb_acc) {
    EXPECT_EQ(u, 0.0);
  }
}

// A non-finite current state: the reference still samples, the feedback is 0.
TEST_F(FloatingRiccatiTest, ANonFiniteStateGivesNoFeedbackButAReference) {
  Init();
  Eigen::VectorXd q = Perturbed(q_ref_, model_);
  q[10] = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(mgr_.SampleReference(q, Eigen::VectorXd::Zero(model_.nv), At(kObs), ref_));
  EXPECT_TRUE(ref_.valid);
  for (double u : ref_.u_fb_acc) {
    EXPECT_EQ(u, 0.0);
  }
  // Pass control: the same state without the NaN feeds back.
  q[10] = q_ref_[10] + 0.01;
  ASSERT_TRUE(mgr_.SampleReference(q, Eigen::VectorXd::Zero(model_.nv), At(kObs), ref_));
  double n = 0.0;
  for (double u : ref_.u_fb_acc) {
    n += std::abs(u);
  }
  EXPECT_GT(n, 0.0);
}

// 1000 ticks with a fresh plan every 10th: no heap allocation anywhere in
// the binary while they run (pinocchio's difference included).
TEST_F(FloatingRiccatiTest, AThousandTicksAllocateNothing) {
  Init();
  const MPCSolution plan = Plan();
  const Eigen::VectorXd q = Perturbed(q_ref_, model_);
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(model_.nv);
  ASSERT_TRUE(mgr_.SampleReference(q, v, At(kObs), ref_));  // warm
  std::size_t seen = 0;
  int valid = 0;
  {
    const rtc::testing::ScopedMallocGate gate;
    for (int t = 0; t < 1000; ++t) {
      if (t % 10 == 0) {
        mgr_.PublishSolution(plan);
      }
      valid +=
          mgr_.SampleReference(q, v, At(static_cast<int64_t>(kObs) + t * 100'000), ref_) ? 1 : 0;
    }
    seen = gate.count();
  }
  EXPECT_EQ(seen, 0u);
  EXPECT_EQ(valid, 1000);
}

// ── Configuration refusals ────────────────────────────────────────────────

class SamplerConfigRefusal : public ::testing::TestWithParam<const char*> {};

TEST_P(SamplerConfigRefusal, LeavesTheManagerDisabled) {
  YAML::Node cfg = YAML::Load(GetParam());
  cfg["enabled"] = true;
  MPCSolutionManager mgr;
  const bool fixed_case = cfg["fixed"] && cfg["fixed"].as<bool>();
  mgr.Init(cfg, fixed_case ? WbLayout::FixedBase(kNj, kNj, 0) : FloatingLayout());
  EXPECT_FALSE(mgr.ConfigValid()) << GetParam();
  EXPECT_FALSE(mgr.Enabled()) << GetParam();
}

INSTANTIATE_TEST_SUITE_P(
    Values, SamplerConfigRefusal,
    ::testing::Values("{max_policy_age_s: -0.1}", "{max_policy_age_s: .nan}",
                      "{max_policy_age_s: .inf}",
                      "{riccati: {max_delta_blocks: {joint_position: 0.0}}}",
                      "{riccati: {max_delta_blocks: {joint_position: -1.0}}}",
                      "{riccati: {max_delta_blocks: {joint_position: .nan}}}",
                      "{riccati: {max_delta_blocks: {elbow: 1.0}}}",
                      "{riccati: {max_delta_blocks: [1.0]}}", "{riccati: {accel_only: true}}",
                      "{fixed: true, riccati: {max_delta_blocks: {base_position: 1.0}}}"));

TEST(SamplerConfig, AValidConfigIsTaken) {
  MPCSolutionManager mgr;
  mgr.Init(YAML::Load("{enabled: true, max_policy_age_s: 0.1, riccati: {max_delta_blocks: "
                      "{base_position: 0.1, joint_velocity: 2.0}}}"),
           FloatingLayout());
  EXPECT_TRUE(mgr.ConfigValid());
  EXPECT_TRUE(mgr.Enabled());
  MPCSolutionManager fixed;
  fixed.Init(YAML::Load("{enabled: true, riccati: {max_delta_blocks: {joint_position: 0.1}}}"),
             WbLayout::FixedBase(kNj, kNj, 0));
  EXPECT_TRUE(fixed.ConfigValid());
}

// ── The accel-row product ─────────────────────────────────────────────────

// The accel rows alone against the same rows of the full product: equal up
// to the rounding of a sum of ndx terms.
TEST(RiccatiRows, TheAccelRowProductMatchesTheFullOnesRows) {
  constexpr int kNu = 20;
  constexpr int kNdx = 30;
  constexpr int kRow0 = 8;
  constexpr int kRows = 12;
  std::mt19937_64 rng(20261114);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  Eigen::MatrixXd K(kNu, kNdx);
  Eigen::VectorXd dx(kNdx);
  for (int i = 0; i < kNu; ++i) {
    for (int j = 0; j < kNdx; ++j) {
      K(i, j) = u(rng);
    }
  }
  for (int j = 0; j < kNdx; ++j) {
    dx[j] = 0.1 * u(rng);
  }
  std::vector<double> flat(static_cast<std::size_t>(kNu * kNdx));
  ASSERT_TRUE(PackRiccatiGainRowMajor(K, flat.data(), flat.size()));
  RiccatiFeedback rows;
  rows.Init(kNdx / 2, kNu, kNdx);
  ASSERT_TRUE(rows.SetAccelRows(kRow0, kRows));
  rows.SetAccelOnly(true);
  rows.UseGain(flat.data(), kNu, kNdx);
  RiccatiFeedback full;
  full.Init(kNdx / 2, kNu, kNdx);
  full.SetAccelOnly(false);
  full.SetGain(flat.data(), kNu, kNdx);
  Eigen::VectorXd a(kRows), f(kNu);
  ASSERT_TRUE(rows.ComputeFromDelta(dx, a));
  ASSERT_TRUE(full.ComputeFromDelta(dx, f));
  for (int i = 0; i < kRows; ++i) {
    double mag = 0.0;
    for (int j = 0; j < kNdx; ++j) {
      mag += std::abs(K(kRow0 + i, j) * dx[j]);
    }
    EXPECT_LE(std::abs(a[i] - f[kRow0 + i]), 4.0 * kNdx * kEps * mag) << "row " << i;
  }
}

}  // namespace
}  // namespace rtc::mpc
