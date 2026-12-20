// ── test_capsule_workspace — Bind 거부 · ∇_q d 의 FD 대조 · lever arm 상한 · 배치 경로 ──
//
// 기울기는 유한하고 매끄럽게 틀릴 수 있는 양이라 (부호 뒤집힘, J_v 와 J_ω 의 행 교환, 점
// Jacobian 의 [r]× 누락) 자코비안을 전혀 쓰지 않는 oracle — 거리의 중앙차분 — 로 대조한다.
// 분리 구간과 **침범 구간** 둘 다 본다: slack 행은 침범 상태에서 선형화되는데 coal 의 normal
// 은 침범에서 부호를 바꾸므로 (#642 검토 §1) 그 구간의 기울기가 따로 검사돼야 한다.
//
// 제외 (기록): |d| < 1e-3 (최근접점이 반지름 경계를 지나는 점 — 미분 불연속) 과 두 축이
// 서로 교차하는 자세 (축 사이 거리 < 1e-3 — 최근접점 비유일). 제외 수는 출력에 남긴다.
#include "capsule_fd_gate.hpp"
#include "rtc_urdf_bridge/collision/capsule_workspace.hpp"
#include "test_urdf_path.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace rub = rtc_urdf_bridge;
using rtc::test::TestUrdfPath;

namespace {

constexpr int kSamples = 200;
constexpr double kQRange = 1.2;

struct Capsule {
  const char* name;
  const char* link;
  double p1x, p1y, p1z;
  double radius;
};

// 몸통 하나, 팔마다 셋 (상완 · 전완 · 손). 손은 fixed 로 묶인 링크 (hand_base) 에 둬 그 placement
// 경로도 지나간다.
const std::vector<Capsule> kCapsules = {
    {"torso", "torso_link", 0.0, 0.0, 0.25, 0.08},
    {"l_upper", "left_shoulder_yaw_link", 0.012, 0.0, -0.12, 0.04},
    {"l_fore", "left_elbow_link", 0.1, 0.0, 0.0, 0.035},
    {"l_hand", "left_wrist_yaw_link", 0.05, 0.0, 0.0, 0.03},
    {"r_upper", "right_shoulder_yaw_link", 0.012, 0.0, -0.13, 0.04},
    {"r_fore", "right_elbow_link", 0.11, 0.0, 0.0, 0.035},
    {"r_hand", "hand_base", 0.06, 0.0, 0.0, 0.03},
};

const std::vector<std::pair<const char*, const char*>> kPairs = {
    {"l_upper", "r_upper"}, {"l_fore", "r_fore"},  {"l_hand", "r_hand"},  {"l_fore", "torso"},
    {"r_fore", "torso"},    {"l_hand", "torso"},   {"r_hand", "torso"},   {"l_hand", "r_fore"},
    {"r_hand", "l_fore"},   {"l_upper", "r_fore"}, {"l_fore", "r_upper"},
};

std::string SpecYaml(double radius_scale, bool sphere_left_hand,
                     const std::vector<std::pair<const char*, const char*>>& pairs,
                     const std::vector<const char*>& balls) {
  std::string y = "collision_capsules:\n  capsules:\n";
  for (const Capsule& c : kCapsules) {
    const bool sphere = sphere_left_hand && std::string(c.name) == "l_hand";
    y += "    - {name: " + std::string(c.name) + ", link: " + c.link + ", p0: [0, 0, 0], p1: [" +
         std::to_string(sphere ? 0.0 : c.p1x) + ", " + std::to_string(sphere ? 0.0 : c.p1y) + ", " +
         std::to_string(sphere ? 0.0 : c.p1z) +
         "], radius: " + std::to_string(c.radius * radius_scale) + "}\n";
  }
  y += "  pairs:\n";
  for (const auto& [a, b] : pairs) {
    y += std::string("    - [") + a + ", " + b + "]\n";
  }
  if (!balls.empty()) {
    y += "  ball_capsules: [";
    for (std::size_t i = 0; i < balls.size(); ++i) {
      y += std::string(i ? ", " : "") + balls[i];
    }
    y += "]\n";
  }
  return y;
}

pinocchio::Model LoadModel() {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(TestUrdfPath("dual_arm_trunk_hand.urdf"), model);
  return model;
}

// 고정 공 (world): 왼팔 쪽, 팔 길이 안.
const Eigen::Vector3d kBallP0(0.25, 0.25, 0.95);
const Eigen::Vector3d kBallP1(0.15, 0.35, 0.85);
constexpr double kBallRadius = 0.035;

struct Fixture {
  pinocchio::Model model = LoadModel();
  pinocchio::Data data{model};
  std::shared_ptr<const rub::CapsuleModel> spec;
  rub::CapsuleWorkspace ws;

  void Bind(const std::string& yaml, bool with_ball) {
    spec = rub::CapsuleModel::ParseYaml(yaml, "fixture");
    rub::CapsuleWorkspace::BindOptions opt;
    opt.with_ball = with_ball;
    opt.catch_frame = model.getFrameId("catch_frame", pinocchio::BODY);
    const rub::CapsuleBindStatus st = ws.Bind(spec, model, opt);
    ASSERT_EQ(st, rub::CapsuleBindStatus::kOk) << ws.BindError();
  }

  // FK (oMi · oMf) → 배치 → 공 → 거리. 기울기는 호출자가 computeJointJacobians 뒤에 따로.
  void Distances(const Eigen::VectorXd& q) {
    pinocchio::forwardKinematics(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    ASSERT_TRUE(ws.UpdatePlacements(model, data));
    ws.SetBall(kBallP0, kBallP1, kBallRadius);
    EXPECT_EQ(ws.EvaluateDistances(), 0U);
  }

  void DistancesAndGradients(const Eigen::VectorXd& q) {
    pinocchio::computeJointJacobians(model, data, q);  // FK + data.J
    pinocchio::updateFramePlacements(model, data);
    ASSERT_TRUE(ws.UpdatePlacements(model, data));
    ws.SetBall(kBallP0, kBallP1, kBallRadius);
    EXPECT_EQ(ws.EvaluateDistances(), 0U);
    ASSERT_TRUE(ws.EvaluateGradients(model, data));
  }

  // spec capsule i 의 world 끝점 (BODY frame 경유 — workspace 와 독립인 경로).
  void WorldEndpoints(std::size_t i, Eigen::Vector3d& p0, Eigen::Vector3d& p1) const {
    const rub::CapsuleSpec& c = spec->Spec().capsules[i];
    const pinocchio::SE3& oMf = data.oMf[model.getFrameId(c.link, pinocchio::BODY)];
    p0 = oMf.act(c.p0);
    p1 = oMf.act(c.p1);
  }

  void PairEndpoints(std::size_t p, Eigen::Vector3d& a0, Eigen::Vector3d& a1, Eigen::Vector3d& b0,
                     Eigen::Vector3d& b1, double& ra, double& rb) const {
    const rub::CapsulePairInfo& info = ws.Pair(p);
    if (info.is_ball) {
      a0 = kBallP0;
      a1 = kBallP1;
      ra = kBallRadius;
    } else {
      WorldEndpoints(info.capsule_a, a0, a1);
      ra = spec->Spec().capsules[info.capsule_a].radius;
    }
    WorldEndpoints(info.capsule_b, b0, b1);
    rb = spec->Spec().capsules[info.capsule_b].radius;
  }
};

Eigen::VectorXd RandomQ(const pinocchio::Model& model, std::mt19937& rng) {
  std::uniform_real_distribution<double> u(-kQRange, kQRange);
  Eigen::VectorXd q(model.nq);
  for (Eigen::Index i = 0; i < q.size(); ++i) {
    q[i] = u(rng);
  }
  return q;
}

// 공유 게이트의 옵션: 이 fixture 의 공과 표본 상자.
rtc::test::CapsuleFdOptions FdOptions(bool penetrating, unsigned seed) {
  rtc::test::CapsuleFdOptions opt;
  opt.samples = kSamples;
  opt.penetrating = penetrating;
  opt.seed = seed;
  opt.with_ball = true;
  opt.ball_p0 = kBallP0;
  opt.ball_p1 = kBallP1;
  opt.ball_radius = kBallRadius;
  return opt;
}

}  // namespace

// ── Bind ────────────────────────────────────────────────────────────────────

TEST(CapsuleWorkspace, BindsAndReportsPairs) {
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  EXPECT_EQ(fx.ws.NumSelfPairs(), kPairs.size());
  EXPECT_EQ(fx.ws.NumBallPairs(), 3U);
  EXPECT_EQ(fx.ws.NumPairs(), kPairs.size() + 3);
  EXPECT_TRUE(fx.ws.HasBall());
  EXPECT_EQ(fx.ws.Nv(), fx.model.nv);
  for (std::size_t p = 0; p < fx.ws.NumPairs(); ++p) {
    const rub::CapsulePairInfo& info = fx.ws.Pair(p);
    EXPECT_GT(info.lever_arm_bound, 0.0);
    EXPECT_NE(info.joint_b, 0U);
    if (info.is_ball) {
      EXPECT_EQ(info.joint_a, 0U);
    } else {
      EXPECT_NE(info.joint_a, info.joint_b);
    }
  }
  // 손 capsule 은 fixed 로 묶인 hand_base 에 있어도 부모 관절이 right_wrist_yaw_joint 다.
  const rub::CapsulePairInfo& hands = fx.ws.Pair(2);
  EXPECT_EQ(fx.model.names[hands.joint_b], "right_wrist_yaw_joint");
}

TEST(CapsuleWorkspace, BindRejectsByName) {
  const pinocchio::Model model = LoadModel();
  const auto bind = [&](const std::string& yaml, bool with_ball, bool with_catch) {
    rub::CapsuleWorkspace ws;
    rub::CapsuleWorkspace::BindOptions opt;
    opt.with_ball = with_ball;
    opt.catch_frame = with_catch ? model.getFrameId("catch_frame", pinocchio::BODY) : 0;
    const rub::CapsuleBindStatus st =
        ws.Bind(rub::CapsuleModel::ParseYaml(yaml, "reject"), model, opt);
    EXPECT_EQ(ws.IsBound(), st == rub::CapsuleBindStatus::kOk);
    return std::make_pair(st, ws.BindError());
  };

  {
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: ghost_cap, link: no_such_link, p0: [0, 0, 0], p1: [0, 0, 1], radius: 0.1}
    - {name: torso, link: torso_link, p0: [0, 0, 0], p1: [0, 0, 1], radius: 0.1}
  pairs: [[ghost_cap, torso]])",
                                false, false);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kLinkMissing);
    EXPECT_NE(msg.find("no_such_link"), std::string::npos) << msg;
    EXPECT_NE(msg.find("ghost_cap"), std::string::npos) << msg;
  }
  {
    // hand_base 는 right_wrist_yaw_link 에 fixed — 같은 관절, 기울기 0.
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: r_hand, link: hand_base, p0: [0, 0, 0], p1: [0.06, 0, 0], radius: 0.03}
    - {name: r_wrist, link: right_wrist_yaw_link, p0: [0, 0, 0], p1: [0.03, 0, 0], radius: 0.02}
  pairs: [[r_hand, r_wrist]])",
                                false, false);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kSameParentJoint);
    EXPECT_NE(msg.find("right_wrist_yaw_joint"), std::string::npos) << msg;
    EXPECT_NE(msg.find("r_hand"), std::string::npos) << msg;
  }
  {
    // 포구 손 (catch_frame 의 support) 에 ball capsule — 손이 공을 피하게 된다.
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: r_hand, link: hand_base, p0: [0, 0, 0], p1: [0.06, 0, 0], radius: 0.03}
  ball_capsules: [r_hand])",
                                true, true);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kBallInSubtree);
    EXPECT_NE(msg.find("r_hand"), std::string::npos) << msg;
    EXPECT_NE(msg.find("catch_frame"), std::string::npos) << msg;
  }
  {
    // 포구 손의 조상 (전완) 도 support 다.
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: r_fore, link: right_elbow_link, p0: [0, 0, 0], p1: [0.11, 0, 0], radius: 0.035}
  ball_capsules: [r_fore])",
                                true, true);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kBallInSubtree);
    EXPECT_NE(msg.find("r_fore"), std::string::npos) << msg;
  }
  {
    // catch frame 의 subtree (손가락).
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: finger, link: finger_a_distal_link, p0: [0, 0, 0], p1: [0.01, 0, 0], radius: 0.005}
  ball_capsules: [finger])",
                                true, true);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kBallInSubtree);
    EXPECT_NE(msg.find("finger"), std::string::npos) << msg;
  }
  {
    // catch frame 을 주지 않으면 같은 spec 이 통과한다 — 검사는 옵션이다.
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: r_hand, link: hand_base, p0: [0, 0, 0], p1: [0.06, 0, 0], radius: 0.03}
  ball_capsules: [r_hand])",
                                true, false);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kOk) << msg;
  }
  {
    const auto [st, msg] = bind(R"(
collision_capsules:
  capsules:
    - {name: torso, link: torso_link, p0: [0, 0, 0], p1: [0, 0, 1], radius: 0.1})",
                                true, false);
    EXPECT_EQ(st, rub::CapsuleBindStatus::kBallWithoutSpec);
    EXPECT_NE(msg.find("ball_capsules"), std::string::npos) << msg;
  }
}

TEST(CapsuleWorkspace, BindRejectsBothOnUniverseAndRebind) {
  // 손으로 지은 모델: 관절 하나, universe 에 BODY frame 둘.
  pinocchio::Model model;
  const pinocchio::JointIndex j1 =
      model.addJoint(0, pinocchio::JointModelRX(), pinocchio::SE3::Identity(), "j1");
  model.addJointFrame(j1);
  model.appendBodyToJoint(j1, pinocchio::Inertia::Identity(), pinocchio::SE3::Identity());
  model.addBodyFrame("link1", j1);
  model.addBodyFrame("base_a", 0,
                     pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.0, 0.0)));
  model.addBodyFrame("base_b", 0,
                     pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.5, 0.0, 0.0)));
  const char* yaml = R"(
collision_capsules:
  capsules:
    - {name: ca, link: base_a, p0: [0, 0, 0], p1: [0, 0, 0.1], radius: 0.05}
    - {name: cb, link: base_b, p0: [0, 0, 0], p1: [0, 0, 0.1], radius: 0.05}
    - {name: c1, link: link1, p0: [0, 0, 0], p1: [0.2, 0, 0], radius: 0.05}
  pairs: [[ca, cb]])";
  rub::CapsuleWorkspace ws;
  const rub::CapsuleBindStatus st =
      ws.Bind(rub::CapsuleModel::ParseYaml(yaml, "universe"), model, {});
  EXPECT_EQ(st, rub::CapsuleBindStatus::kBothOnUniverse);
  EXPECT_NE(ws.BindError().find("ca"), std::string::npos) << ws.BindError();
  EXPECT_FALSE(ws.IsBound());

  // 실패한 workspace 는 다시 Bind 할 수 있다; universe–관절 쌍은 허용 (한쪽 기울기만 0).
  const char* ok = R"(
collision_capsules:
  capsules:
    - {name: ca, link: base_a, p0: [0, 0, 0], p1: [0, 0, 0.1], radius: 0.05}
    - {name: c1, link: link1, p0: [0, 0, 0], p1: [0.2, 0, 0], radius: 0.05}
  pairs: [[ca, c1]])";
  ASSERT_EQ(ws.Bind(rub::CapsuleModel::ParseYaml(ok, "ok"), model, {}), rub::CapsuleBindStatus::kOk)
      << ws.BindError();
  EXPECT_TRUE(ws.IsBound());
  EXPECT_EQ(ws.Bind(rub::CapsuleModel::ParseYaml(ok, "ok"), model, {}),
            rub::CapsuleBindStatus::kAlreadyBound);
  rub::CapsuleWorkspace fresh;
  EXPECT_EQ(fresh.Bind(nullptr, model, {}), rub::CapsuleBindStatus::kNoSpec);
}

// ── 배치 경로 · 지문 ────────────────────────────────────────────────────────

TEST(CapsuleWorkspace, PlacementPathMatchesIndependentSegmentDistance) {
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  std::mt19937 rng(642);
  for (int s = 0; s < 50; ++s) {
    fx.Distances(RandomQ(fx.model, rng));
    for (std::size_t p = 0; p < fx.ws.NumPairs(); ++p) {
      Eigen::Vector3d a0, a1, b0, b1;
      double ra = 0.0;
      double rb = 0.0;
      fx.PairEndpoints(p, a0, a1, b0, b1, ra, rb);
      const double expected = rtc::test::SegmentDistance(a0, a1, b0, b1) - ra - rb;
      ASSERT_TRUE(fx.ws.PairValid(p));
      EXPECT_NEAR(fx.ws.Distance(p), expected, 1e-12) << "pair " << p;
      // 최근접점은 각 형상 위에 있고 normal 은 o1 → o2, d = n · (p2 − p1).
      const Eigen::Vector3d diff = fx.ws.NearestPoint(p, 1) - fx.ws.NearestPoint(p, 0);
      EXPECT_NEAR(fx.ws.Normal(p).norm(), 1.0, 1e-12);
      EXPECT_NEAR(fx.ws.Normal(p).dot(diff), fx.ws.Distance(p), 1e-9) << "pair " << p;
    }
    EXPECT_LE(fx.ws.MinDistance(), fx.ws.Distance(0));
  }
}

TEST(CapsuleWorkspace, FingerprintMismatchRejected) {
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {}), false);
  pinocchio::Model other;
  pinocchio::urdf::buildModel(TestUrdfPath("serial_6dof.urdf"), other);
  pinocchio::Data other_data(other);
  pinocchio::computeJointJacobians(other, other_data, pinocchio::neutral(other));
  EXPECT_FALSE(fx.ws.UpdatePlacements(other, other_data));
  EXPECT_FALSE(fx.ws.EvaluateGradients(other, other_data));
  // 공 없는 workspace 의 SetBall 은 무시된다 (쌍 수 그대로).
  fx.ws.SetBall(kBallP0, kBallP1, kBallRadius);
  EXPECT_FALSE(fx.ws.HasBall());
  EXPECT_EQ(fx.ws.NumBallPairs(), 0U);
  rub::CapsuleWorkspace unbound;
  EXPECT_FALSE(unbound.UpdatePlacements(fx.model, fx.data));
  EXPECT_EQ(unbound.EvaluateDistances(), 0U);
  EXPECT_EQ(unbound.NumPairs(), 0U);
}

// ── FD 게이트 ───────────────────────────────────────────────────────────────

TEST(CapsuleWorkspace, GradientMatchesFiniteDifferenceSeparated) {
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  const rtc::test::CapsuleFdStats st = rtc::test::CheckCapsuleGradientsAgainstFd(
      fx.model, fx.data, *fx.spec, fx.ws, FdOptions(false, 1));
  rtc::test::PrintCapsuleFdStats("separated", st);
  EXPECT_GE(st.separated, 1500) << "분리 구간 표본이 너무 적다 — fixture 를 확인";
}

TEST(CapsuleWorkspace, GradientMatchesFiniteDifferencePenetrating) {
  // 반지름 ×3 — 이웃 쌍이 침범 구간 [−(r1+r2)+1e-3, −1e-3] 에 자주 든다.
  Fixture fx;
  fx.Bind(SpecYaml(3.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  const rtc::test::CapsuleFdStats st = rtc::test::CheckCapsuleGradientsAgainstFd(
      fx.model, fx.data, *fx.spec, fx.ws, FdOptions(true, 2));
  rtc::test::PrintCapsuleFdStats("penetrating", st);
  EXPECT_GE(st.penetrating, 100) << "침범 구간 표본이 너무 적다 — fixture 를 확인";
}

TEST(CapsuleWorkspace, DegenerateCapsuleBothOrders) {
  // 왼손을 길이 0 capsule (구) 로 — (구, capsule) 과 (capsule, 구) 두 순서에서 거리 · 기울기가
  // 같고 FD 를 통과한다.
  Fixture fwd;
  fwd.Bind(SpecYaml(1.0, true, {{"l_hand", "r_fore"}, {"l_hand", "torso"}}, {"l_hand"}), true);
  Fixture rev;
  rev.Bind(SpecYaml(1.0, true, {{"r_fore", "l_hand"}, {"torso", "l_hand"}}, {"l_hand"}), true);
  std::mt19937 rng(3);
  for (int s = 0; s < 50; ++s) {
    const Eigen::VectorXd q = RandomQ(fwd.model, rng);
    fwd.DistancesAndGradients(q);
    rev.DistancesAndGradients(q);
    for (std::size_t p = 0; p < 3; ++p) {
      EXPECT_NEAR(fwd.ws.Distance(p), rev.ws.Distance(p), 1e-12) << "pair " << p;
      EXPECT_LE((fwd.ws.Gradient(p) - rev.ws.Gradient(p)).cwiseAbs().maxCoeff(), 1e-9)
          << "pair " << p;
    }
  }
  const rtc::test::CapsuleFdStats st = rtc::test::CheckCapsuleGradientsAgainstFd(
      rev.model, rev.data, *rev.spec, rev.ws, FdOptions(false, 4));
  rtc::test::PrintCapsuleFdStats("degenerate", st);
  EXPECT_GE(st.separated, 300);
}

// ── lever arm 상한 ──────────────────────────────────────────────────────────

TEST(CapsuleWorkspace, LeverArmBoundBoundsDistanceChange) {
  // |d(q + Δ) − d(q)| ≤ c_j ‖Δ‖∞ — c_j 가 정말 상한인지 (formulation §1.3 노드 사이 여유의 전제).
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  constexpr double kStep = 0.02;
  double worst = 0.0;
  for (int s = 0; s < kSamples; ++s) {
    const Eigen::VectorXd q = RandomQ(fx.model, rng);
    Eigen::VectorXd dq(fx.model.nv);
    for (Eigen::Index i = 0; i < dq.size(); ++i) {
      dq[i] = kStep * u(rng);
    }
    fx.Distances(q);
    std::vector<double> d0(fx.ws.NumPairs());
    for (std::size_t p = 0; p < d0.size(); ++p) {
      d0[p] = fx.ws.Distance(p);
    }
    fx.Distances(q + dq);
    const double inf = dq.cwiseAbs().maxCoeff();
    for (std::size_t p = 0; p < d0.size(); ++p) {
      const double change = std::abs(fx.ws.Distance(p) - d0[p]);
      const rub::CapsulePairInfo& info = fx.ws.Pair(p);
      // 관절별 벡터 (소비자가 쓰는 것) 와 그 합의 스칼라 — 둘 다 상한이다.
      ASSERT_EQ(info.lever_arm.size(), fx.model.nv);
      const double bound_v = info.lever_arm.dot(dq.cwiseAbs());
      const double bound = info.lever_arm_bound * inf;
      EXPECT_NEAR(info.lever_arm.sum(), info.lever_arm_bound, 1e-12);
      worst = std::max(worst, change / bound_v);
      EXPECT_LE(change, bound_v + 1e-12) << "pair " << p;
      EXPECT_LE(bound_v, bound + 1e-12);
    }
  }
  std::cout << "[lever arm] worst |Δd| / (Σ_i c_ij |Δq_i|) = " << worst << "\n";
  EXPECT_GT(worst, 0.05) << "상한이 너무 느슨하면 여유가 과보수가 된다 — 기록";
}

// ── 퇴화 · 소유권 ────────────────────────────────────────────────────────────

TEST(CapsuleWorkspace, DeepPenetrationIsInvalidNotAZeroGradient) {
  // 두 축이 한 점을 공유하는 깊은 침범 (최근접점 일치 — 이웃 링크의 capsule 끝점처럼): coal 은
  // d = −(r_a + r_b) 와 함께 0 normal 을 돌려준다. 그 쌍은 '유효 · 기울기 0' 이 아니라 invalid
  // 다 — 행은 inert 가 되고 소비자 (RecheckCollision · damper 진단) 가 invalid 수로 그것을 본다.
  // (축 위의 점 — 길이 0 공 — 이나 일반 위치의 교차는 coal 이 방향을 골라 유효하다.)
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_fore"}), true);
  pinocchio::computeJointJacobians(fx.model, fx.data, pinocchio::neutral(fx.model));
  pinocchio::updateFramePlacements(fx.model, fx.data);
  ASSERT_TRUE(fx.ws.UpdatePlacements(fx.model, fx.data));
  const std::size_t ball_pair = fx.ws.NumSelfPairs();
  const rub::CapsulePairInfo& info = fx.ws.Pair(ball_pair);
  ASSERT_TRUE(info.is_ball);
  const double r_fore = fx.spec->Spec().capsules[info.capsule_b].radius;
  Eigen::Vector3d a0;
  Eigen::Vector3d a1;
  fx.WorldEndpoints(info.capsule_b, a0, a1);
  const Eigen::Vector3d axis = (a1 - a0).normalized();
  Eigen::Vector3d t = axis.cross(Eigen::Vector3d::UnitZ());
  if (t.norm() < 0.1) {
    t = axis.cross(Eigen::Vector3d::UnitX());
  }
  t.normalize();
  const Eigen::Vector3d n = axis.cross(t).normalized();
  // The ball's swept segment starts at the capsule's endpoint: invalid, and
  // the invalid count says so.
  fx.ws.SetBall(a0, a0 + 0.05 * t, 0.01);
  EXPECT_EQ(fx.ws.EvaluateDistances(), 1U);
  EXPECT_FALSE(fx.ws.PairValid(ball_pair));
  ASSERT_TRUE(fx.ws.EvaluateGradients(fx.model, fx.data));
  EXPECT_EQ(fx.ws.Gradient(ball_pair).norm(), 0.0);
  // Shifted off the endpoint by a millimetre, still deep inside: valid, with
  // the distance −(r_a + r_b) + 1 mm and a gradient.
  fx.ws.SetBall(a0 + 1e-3 * n, a0 + 0.05 * t + 1e-3 * n, 0.01);
  EXPECT_EQ(fx.ws.EvaluateDistances(), 0U);
  EXPECT_TRUE(fx.ws.PairValid(ball_pair));
  EXPECT_NEAR(fx.ws.Distance(ball_pair), -(r_fore + 0.01) + 1e-3, 1e-9);
  ASSERT_TRUE(fx.ws.EvaluateGradients(fx.model, fx.data));
  EXPECT_GT(fx.ws.Gradient(ball_pair).norm(), 0.0);
  // A ball radius that is not a radius: the pair is invalid, not wrong.
  fx.ws.SetBall(kBallP0, kBallP1, -0.01);
  EXPECT_EQ(fx.ws.EvaluateDistances(), 1U);
  fx.ws.SetBall(kBallP0, kBallP1, std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(fx.ws.EvaluateDistances(), 1U);
  fx.ws.SetBall(kBallP0, kBallP1, kBallRadius);
  EXPECT_EQ(fx.ws.EvaluateDistances(), 0U);
}

TEST(CapsuleWorkspace, AMovedFromWorkspaceIsAFreshOne) {
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {}), false);
  const std::size_t n = fx.ws.NumPairs();
  rub::CapsuleWorkspace moved(std::move(fx.ws));
  EXPECT_TRUE(moved.IsBound());
  EXPECT_EQ(moved.NumPairs(), n);
  EXPECT_FALSE(fx.ws.IsBound());
  EXPECT_EQ(fx.ws.NumPairs(), 0U);
  EXPECT_EQ(fx.ws.NumBallPairs(), 0U);
  EXPECT_FALSE(fx.ws.UpdatePlacements(fx.model, fx.data));
  // ... and binds again.
  EXPECT_EQ(fx.ws.Bind(fx.spec, fx.model, {}), rub::CapsuleBindStatus::kOk) << fx.ws.BindError();
  EXPECT_EQ(fx.ws.NumPairs(), n);
  // Move assignment: the target takes the binding, the source is fresh.
  rub::CapsuleWorkspace target;
  target = std::move(moved);
  EXPECT_TRUE(target.IsBound());
  EXPECT_FALSE(moved.IsBound());
  EXPECT_EQ(moved.Bind(fx.spec, fx.model, {}), rub::CapsuleBindStatus::kOk) << moved.BindError();
  // A failed Bind leaves the counters at zero (no underflowing NumBallPairs).
  rub::CapsuleWorkspace bad;
  rub::CapsuleWorkspace::BindOptions opt;
  opt.with_ball = true;  // the spec has no ball capsule
  EXPECT_EQ(bad.Bind(fx.spec, fx.model, opt), rub::CapsuleBindStatus::kBallWithoutSpec);
  EXPECT_EQ(bad.NumSelfPairs(), 0U);
  EXPECT_EQ(bad.NumBallPairs(), 0U);
  EXPECT_FALSE(bad.HasBall());
  opt.catch_frame = static_cast<pinocchio::FrameIndex>(fx.model.nframes);  // out of range
  EXPECT_EQ(bad.Bind(fx.spec, fx.model, opt), rub::CapsuleBindStatus::kLinkMissing);
  EXPECT_NE(bad.BindError().find("catch_frame"), std::string::npos) << bad.BindError();
}

// ── pair_groups · 부분 Bind ─────────────────────────────────────────────────

namespace {

// Neutral fixture for the group tests: names say nothing about the robot; links come from the
// shared test URDF. `cap_unused` sits on a link the model does not have.
const char* const kGroupYaml = R"(
collision_capsules:
  capsules:
    - {name: cap_root,  link: pelvis,                p0: [0, 0, 0], p1: [0, 0, 0.2],   radius: 0.06}
    - {name: cap_a,     link: torso_link,            p0: [0, 0, 0], p1: [0, 0, 0.25],  radius: 0.08}
    - {name: cap_b,     link: left_elbow_link,       p0: [0, 0, 0], p1: [0.1, 0, 0],   radius: 0.035}
    - {name: cap_c,     link: right_elbow_link,      p0: [0, 0, 0], p1: [0.11, 0, 0],  radius: 0.035}
    - {name: cap_d,     link: left_wrist_yaw_link,   p0: [0, 0, 0], p1: [0.05, 0, 0],  radius: 0.03}
    - {name: cap_e,     link: hand_base,             p0: [0, 0, 0], p1: [0.06, 0, 0],  radius: 0.03}
    - {name: cap_unused, link: no_such_link,         p0: [0, 0, 0], p1: [0, 0, 0.1],   radius: 0.03}
  pairs:
    - [cap_b, cap_c]
  pair_groups:
    group_a:
      - [cap_d, cap_c]
      - [cap_e, cap_b]
    group_b:
      - [cap_root, cap_d]
      - [cap_a, cap_e]
    group_unused:
      - [cap_unused, cap_a]
  ball_capsules: [cap_d]
)";

// The same capsules and pairs with no groups: the old schema.
const char* const kGroupYamlNoGroups = R"(
collision_capsules:
  capsules:
    - {name: cap_b,     link: left_elbow_link,       p0: [0, 0, 0], p1: [0.1, 0, 0],   radius: 0.035}
    - {name: cap_c,     link: right_elbow_link,      p0: [0, 0, 0], p1: [0.11, 0, 0],  radius: 0.035}
  pairs:
    - [cap_b, cap_c])";

pinocchio::Model LoadFloatingModel() {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(TestUrdfPath("dual_arm_trunk_hand.urdf"),
                              pinocchio::JointModelFreeFlyer(), model);
  return model;
}

struct GroupBind {
  rub::CapsuleBindStatus status{};
  std::string error;
  std::vector<std::pair<std::size_t, std::size_t>> pair_caps;  // (capsule_a, capsule_b) per pair
};

rub::CapsuleBindStatus BindGroups(rub::CapsuleWorkspace& ws, const pinocchio::Model& model,
                                  const char* yaml, bool base, std::vector<std::string> groups,
                                  bool with_ball = false) {
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = base;
  opt.pair_groups = std::move(groups);
  opt.with_ball = with_ball;
  return ws.Bind(rub::CapsuleModel::ParseYaml(yaml, "groups"), model, opt);
}

std::vector<std::pair<std::size_t, std::size_t>> PairCaps(const rub::CapsuleWorkspace& ws) {
  std::vector<std::pair<std::size_t, std::size_t>> v;
  for (std::size_t p = 0; p < ws.NumPairs(); ++p) {
    v.emplace_back(ws.Pair(p).capsule_a, ws.Pair(p).capsule_b);
  }
  return v;
}

void Place(const pinocchio::Model& model, pinocchio::Data& data, rub::CapsuleWorkspace& ws,
           const Eigen::VectorXd& q) {
  pinocchio::computeJointJacobians(model, data, q);
  pinocchio::updateFramePlacements(model, data);
  ASSERT_TRUE(ws.UpdatePlacements(model, data));
  static_cast<void>(ws.EvaluateDistances());
  ASSERT_TRUE(ws.EvaluateGradients(model, data));
}

}  // namespace

TEST(CapsuleWorkspaceGroups, DefaultOptionsReproduceTheOldLayout) {
  // A spec with groups, bound with default options, is the spec without them.
  const pinocchio::Model model = LoadModel();
  pinocchio::Data data(model);
  rub::CapsuleWorkspace with_groups;
  rub::CapsuleWorkspace plain;
  ASSERT_EQ(BindGroups(with_groups, model, kGroupYaml, true, {}), rub::CapsuleBindStatus::kOk)
      << with_groups.BindError();
  ASSERT_EQ(BindGroups(plain, model, kGroupYamlNoGroups, true, {}), rub::CapsuleBindStatus::kOk);
  ASSERT_EQ(with_groups.NumPairs(), plain.NumPairs());
  EXPECT_EQ(with_groups.NumSelfPairs(), 1U);
  EXPECT_EQ(with_groups.NumBasePairs(), 1U);
  EXPECT_EQ(with_groups.NumBallPairs(), 0U);
  EXPECT_EQ(with_groups.GroupRange(0).begin, with_groups.GroupRange(0).end);
  std::mt19937 rng(11);
  const Eigen::VectorXd q = RandomQ(model, rng);
  Place(model, data, with_groups, q);
  Place(model, data, plain, q);
  EXPECT_DOUBLE_EQ(with_groups.Distance(0), plain.Distance(0));
  EXPECT_EQ(with_groups.Pair(0).group, -1);

  // And on the existing fixture: pairs in spec order, group −1, distances from the independent
  // segment distance — what the pre-group Bind produced.
  Fixture fx;
  fx.Bind(SpecYaml(1.0, false, kPairs, {"l_upper", "l_fore", "l_hand"}), true);
  ASSERT_EQ(fx.ws.NumSelfPairs(), kPairs.size());
  EXPECT_EQ(fx.ws.NumBasePairs(), kPairs.size());
  EXPECT_EQ(fx.ws.NumBoundCapsules(), 7U);
  fx.Distances(RandomQ(fx.model, rng));
  for (std::size_t p = 0; p < fx.ws.NumPairs(); ++p) {
    const rub::CapsulePairInfo& info = fx.ws.Pair(p);
    EXPECT_EQ(info.group, -1);
    if (p < kPairs.size()) {
      EXPECT_EQ(std::make_pair(info.capsule_a, info.capsule_b), fx.spec->PairIndices(p));
    }
    Eigen::Vector3d a0, a1, b0, b1;
    double ra = 0.0;
    double rb = 0.0;
    fx.PairEndpoints(p, a0, a1, b0, b1, ra, rb);
    EXPECT_NEAR(fx.ws.Distance(p), rtc::test::SegmentDistance(a0, a1, b0, b1) - ra - rb, 1e-12);
  }
}

TEST(CapsuleWorkspaceGroups, BaseOffPlusGroupsFollowSpecOrderNotOptionOrder) {
  const pinocchio::Model model = LoadModel();
  pinocchio::Data data(model);
  rub::CapsuleWorkspace ws_ab;
  rub::CapsuleWorkspace ws_ba;
  ASSERT_EQ(BindGroups(ws_ab, model, kGroupYaml, false, {"group_a", "group_b"}),
            rub::CapsuleBindStatus::kOk)
      << ws_ab.BindError();
  ASSERT_EQ(BindGroups(ws_ba, model, kGroupYaml, false, {"group_b", "group_a"}),
            rub::CapsuleBindStatus::kOk);
  EXPECT_EQ(PairCaps(ws_ab), PairCaps(ws_ba));
  EXPECT_EQ(ws_ab.NumSelfPairs(), 4U);
  EXPECT_EQ(ws_ab.NumBasePairs(), 0U);
  EXPECT_EQ(ws_ab.GroupRange(0).begin, 0U);
  EXPECT_EQ(ws_ab.GroupRange(0).end, 2U);
  EXPECT_EQ(ws_ab.GroupRange(1).begin, 2U);
  EXPECT_EQ(ws_ab.GroupRange(1).end, 4U);
  EXPECT_EQ(ws_ba.GroupRange(1).begin, 2U);
  EXPECT_EQ(ws_ab.GroupRange(5).end, 0U);  // out of range → empty
  const auto spec = ws_ab.Spec();
  EXPECT_EQ(ws_ab.Pair(0).capsule_a, *spec->FindCapsule("cap_d"));
  EXPECT_EQ(ws_ab.Pair(2).capsule_a, *spec->FindCapsule("cap_root"));
  for (std::size_t p = 0; p < 4; ++p) {
    EXPECT_EQ(ws_ab.Pair(p).group, p < 2 ? 0 : 1);
  }
  std::mt19937 rng(12);
  const Eigen::VectorXd q = RandomQ(model, rng);
  Place(model, data, ws_ab, q);
  Place(model, data, ws_ba, q);
  for (std::size_t p = 0; p < 4; ++p) {
    EXPECT_DOUBLE_EQ(ws_ab.Distance(p), ws_ba.Distance(p));
  }

  // base + one group, then the ball pair after both.
  rub::CapsuleWorkspace mixed;
  ASSERT_EQ(BindGroups(mixed, model, kGroupYaml, true, {"group_b"}, true),
            rub::CapsuleBindStatus::kOk)
      << mixed.BindError();
  EXPECT_EQ(mixed.NumBasePairs(), 1U);
  EXPECT_EQ(mixed.NumSelfPairs(), 3U);
  EXPECT_EQ(mixed.NumBallPairs(), 1U);
  EXPECT_EQ(mixed.GroupRange(0).end, mixed.GroupRange(0).begin);  // group_a not selected
  EXPECT_EQ(mixed.GroupRange(1).begin, 1U);
  EXPECT_EQ(mixed.GroupRange(1).end, 3U);
  EXPECT_EQ(mixed.Pair(0).group, -1);
  EXPECT_EQ(mixed.Pair(1).group, 1);
  EXPECT_TRUE(mixed.Pair(3).is_ball);
  EXPECT_EQ(mixed.Pair(3).group, -1);
}

TEST(CapsuleWorkspaceGroups, UnknownOrRepeatedGroupNameIsRejected) {
  const pinocchio::Model model = LoadModel();
  rub::CapsuleWorkspace ok;
  EXPECT_EQ(BindGroups(ok, model, kGroupYaml, true, {"group_a"}), rub::CapsuleBindStatus::kOk);
  rub::CapsuleWorkspace unknown;
  EXPECT_EQ(BindGroups(unknown, model, kGroupYaml, true, {"group_a", "no_group"}),
            rub::CapsuleBindStatus::kUnknownPairGroup);
  EXPECT_NE(unknown.BindError().find("no_group"), std::string::npos) << unknown.BindError();
  EXPECT_FALSE(unknown.IsBound());
  rub::CapsuleWorkspace twice;
  EXPECT_EQ(BindGroups(twice, model, kGroupYaml, true, {"group_a", "group_a"}),
            rub::CapsuleBindStatus::kUnknownPairGroup);
  EXPECT_NE(twice.BindError().find("group_a"), std::string::npos) << twice.BindError();
  // The enumerator was appended: the existing values keep their numbers.
  EXPECT_EQ(static_cast<int>(rub::CapsuleBindStatus::kBallWithoutSpec), 7);
  EXPECT_EQ(static_cast<int>(rub::CapsuleBindStatus::kUnknownPairGroup), 8);
}

TEST(CapsuleWorkspaceGroups, OnlyReferencedCapsulesAreBound) {
  const pinocchio::Model model = LoadModel();
  pinocchio::Data data(model);
  // Default: base pairs touch cap_b and cap_c only; cap_unused's link is absent from the model.
  rub::CapsuleWorkspace base_only;
  ASSERT_EQ(BindGroups(base_only, model, kGroupYaml, true, {}), rub::CapsuleBindStatus::kOk)
      << base_only.BindError();
  EXPECT_EQ(base_only.NumBoundCapsules(), 2U);
  // With a ball, ball_capsules joins the referenced set (cap_d).
  rub::CapsuleWorkspace ball;
  ASSERT_EQ(BindGroups(ball, model, kGroupYaml, true, {}, true), rub::CapsuleBindStatus::kOk);
  EXPECT_EQ(ball.NumBoundCapsules(), 3U);
  rub::CapsuleWorkspace group_a;
  ASSERT_EQ(BindGroups(group_a, model, kGroupYaml, false, {"group_a"}),
            rub::CapsuleBindStatus::kOk);
  EXPECT_EQ(group_a.NumBoundCapsules(), 4U);  // cap_b, cap_c, cap_d, cap_e
  // Selecting the group that uses the absent link fails by name.
  rub::CapsuleWorkspace bad;
  EXPECT_EQ(BindGroups(bad, model, kGroupYaml, true, {"group_unused"}),
            rub::CapsuleBindStatus::kLinkMissing);
  EXPECT_NE(bad.BindError().find("no_such_link"), std::string::npos) << bad.BindError();
  // Placements still evaluate for the partial bind (and agree with a full-fat bind of the pair).
  std::mt19937 rng(13);
  Place(model, data, base_only, RandomQ(model, rng));
  EXPECT_TRUE(base_only.PairValid(0));
}

TEST(CapsuleWorkspaceGroups, FloatingBaseGradientMatchesFiniteDifferenceSeparated) {
  const pinocchio::Model model = LoadFloatingModel();
  pinocchio::Data data(model);
  rub::CapsuleWorkspace ws;
  // Base pairs off, groups on: exercises the new layout together with the root joint
  // (cap_root sits on the root link, joint == the free-flyer).
  ASSERT_EQ(BindGroups(ws, model, kGroupYaml, false, {"group_a", "group_b"}),
            rub::CapsuleBindStatus::kOk)
      << ws.BindError();
  const auto spec = ws.Spec();
  ASSERT_EQ(ws.Pair(2).joint_a, 1U) << "cap_root 가 루트 관절에 붙어야 한다";
  rtc::test::FloatingFdOptions fopt;
  fopt.fd.samples = kSamples;
  fopt.fd.seed = 21;
  const rtc::test::CapsuleFdStats st =
      rtc::test::CheckFloatingBaseGradientsAgainstFd(model, data, *spec, ws, fopt);
  rtc::test::PrintCapsuleFdStats("floating separated", st);
  EXPECT_GE(st.separated, 400) << "분리 구간 표본이 너무 적다 — fixture 를 확인";
}

TEST(CapsuleWorkspaceGroups, FloatingBaseGradientMatchesFiniteDifferencePenetrating) {
  const pinocchio::Model model = LoadFloatingModel();
  pinocchio::Data data(model);
  // Radii ×3 as in the fixed-base penetrating gate.
  std::string yaml = kGroupYaml;
  const auto scaled = rub::CapsuleModel::ParseYaml(yaml, "scale");
  rub::CapsuleModelSpec big = scaled->Spec();
  for (rub::CapsuleSpec& c : big.capsules) {
    c.radius *= 3.0;
  }
  rub::CapsuleWorkspace ws;
  rub::CapsuleWorkspace::BindOptions opt;
  opt.base_pairs = true;
  opt.pair_groups = {"group_a", "group_b"};
  const auto spec = std::make_shared<const rub::CapsuleModel>(std::move(big));
  ASSERT_EQ(ws.Bind(spec, model, opt), rub::CapsuleBindStatus::kOk) << ws.BindError();
  rtc::test::FloatingFdOptions fopt;
  fopt.fd.samples = kSamples;
  fopt.fd.seed = 22;
  fopt.fd.penetrating = true;
  const rtc::test::CapsuleFdStats st =
      rtc::test::CheckFloatingBaseGradientsAgainstFd(model, data, *spec, ws, fopt);
  rtc::test::PrintCapsuleFdStats("floating penetrating", st);
  EXPECT_GE(st.penetrating, 100) << "침범 구간 표본이 너무 적다 — fixture 를 확인";
}

TEST(CapsuleWorkspaceGroups, FloatingBaseMatchesFixedBaseAndIgnoresBasePose) {
  const pinocchio::Model ff = LoadFloatingModel();
  const pinocchio::Model fixed = LoadModel();
  pinocchio::Data ff_data(ff);
  pinocchio::Data fixed_data(fixed);
  rub::CapsuleWorkspace ws_ff;
  rub::CapsuleWorkspace ws_fixed;
  const std::vector<std::string> groups = {"group_a", "group_b"};
  ASSERT_EQ(BindGroups(ws_ff, ff, kGroupYaml, true, groups), rub::CapsuleBindStatus::kOk)
      << ws_ff.BindError();
  ASSERT_EQ(BindGroups(ws_fixed, fixed, kGroupYaml, true, groups), rub::CapsuleBindStatus::kOk)
      << ws_fixed.BindError();
  ASSERT_EQ(ws_ff.NumPairs(), ws_fixed.NumPairs());
  const Eigen::Index nj = fixed.nv;
  ASSERT_EQ(ff.nv, nj + 6);

  rtc::test::CapsuleFdOptions sample_opt;
  std::mt19937 rng(31);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  int compared = 0;
  for (int s = 0; s < 100; ++s) {
    Eigen::VectorXd q_fixed(nj);
    for (Eigen::Index i = 0; i < nj; ++i) {
      q_fixed[i] = 1.2 * u(rng);
    }
    Place(fixed, fixed_data, ws_fixed, q_fixed);
    // Two different base poses with the same joints: same distances, same joint gradient.
    for (int pose = 0; pose < 2; ++pose) {
      Eigen::VectorXd q = rtc::test::SampleFloatingConfiguration(ff, sample_opt, 0.8, rng);
      q.tail(nj) = q_fixed;
      Place(ff, ff_data, ws_ff, q);
      for (std::size_t p = 0; p < ws_ff.NumPairs(); ++p) {
        ASSERT_EQ(ws_ff.PairValid(p), ws_fixed.PairValid(p));
        if (!ws_ff.PairValid(p)) {
          continue;
        }
        EXPECT_NEAR(ws_ff.Distance(p), ws_fixed.Distance(p), 1e-9) << "pair " << p;
        const Eigen::VectorXd g_ff = ws_ff.Gradient(p);
        const Eigen::VectorXd g_fixed = ws_fixed.Gradient(p);
        EXPECT_LE((g_ff.tail(nj) - g_fixed).cwiseAbs().maxCoeff(), 1e-8) << "pair " << p;
        EXPECT_LE(g_ff.head(6).norm(), 1e-9) << "pair " << p;
        ++compared;
      }
    }
  }
  EXPECT_GE(compared, 600);
  // lever_arm: the base is a common ancestor of both capsules of a self pair → no contribution.
  for (std::size_t p = 0; p < ws_ff.NumSelfPairs(); ++p) {
    EXPECT_EQ(ws_ff.Pair(p).lever_arm.head(6).cwiseAbs().maxCoeff(), 0.0) << "pair " << p;
    EXPECT_GT(ws_ff.Pair(p).lever_arm_bound, 0.0);
  }
}
