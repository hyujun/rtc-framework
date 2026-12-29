// The DCM step planner against the pendulum it is derived from.
//
// The reference is a small-step integration of ξ̇ = ω(ξ − p) with the CoP laid
// out as the header describes (held through a single support, ramped through a
// double support), not the closed form the planner folds. If the planner's
// landing is the right one, walking on at the nominal steps from there leaves
// the DCM midway between the feet of the window's last landing.

#include "rtc_mpc/reference/dcm_step_planner.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace {

using rtc::mpc::ContactSchedule;
using rtc::mpc::DcmStepPlanner;
using rtc::mpc::LoadStepPlannerConfig;
using rtc::mpc::StepDecision;
using rtc::mpc::StepDecisionReason;
using rtc::mpc::StepPlannerConfig;
using rtc::mpc::StepPlannerError;
using rtc::mpc::StepPlannerInput;

constexpr double kDt = 0.035;
constexpr double kSwing = 13 * kDt;
constexpr double kDouble = 3 * kDt;
constexpr double kHeight = 0.65;
const double kOmega = std::sqrt(9.81 / kHeight);

constexpr const char* kYaml = R"(
enabled: true
adjust_timing: false
max_cut_nodes: 5
handover_nodes: 2
min_remaining_nodes: 4
min_swing_nodes: 8
weight_dcm: 25.0
weight_position: 1.0
weight_time: 0.24
cut_threshold: 0.02
step_width: 0.14
forward_reach: 0.45
lateral_reach: [0.13, 0.45]
cop_limit: [0.07, 0.02]
relative_foot_speed_max: 3.0
)";

StepPlannerConfig Config() {
  StepPlannerConfig c;
  EXPECT_EQ(LoadStepPlannerConfig(YAML::Load(kYaml), c), StepPlannerError::kNoError);
  return c;
}

/// Contact 0 swings, lands at `t_td`, then the contacts take turns: `landings`
/// in all, the last one followed by a stand.
ContactSchedule Walk(double t0, double t_td, int landings) {
  ContactSchedule s;
  s.t0 = t0;
  s.schedule_id = 7;
  s.n_contacts = 2;
  s.mode[0] = 0b10;
  double t = t_td;
  std::uint32_t standing = 0b10;
  for (int j = 0; j < landings; ++j) {
    s.event_time[s.n_events++] = t;
    s.mode[s.n_events] = 0b11;
    if (j + 1 == landings) {
      break;
    }
    standing ^= 0b11U;
    s.event_time[s.n_events++] = t + kDouble;
    s.mode[s.n_events] = standing;
    t += kDouble + kSwing;
  }
  s.t_end = t + 1.0;
  return s;
}

/// Contact 1 stands at the origin; contact 0 is the left one, in the air.
StepPlannerInput Input(double t, double lift_off, const Eigen::Vector2d& dcm) {
  StepPlannerInput in;
  in.t = t;
  in.node_time = t;
  in.lift_off = lift_off;
  in.com << 0.0, 0.04, kHeight;
  in.com_velocity = kOmega * (dcm - in.com.head<2>());
  in.contact[0] << 0.0, 0.14, 0.05;
  in.contact[1].setZero();
  in.contact0_side = 1.0;
  return in;
}

/// ξ̇ = ω(ξ − p), p from `a` to `b` over `duration`.
Eigen::Vector2d Integrate(Eigen::Vector2d xi, const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                          double duration) {
  constexpr int kSteps = 4000;
  const double h = duration / kSteps;
  for (int i = 0; i < kSteps; ++i) {
    const Eigen::Vector2d p = a + (b - a) * ((i + 0.5) / kSteps);
    const Eigen::Vector2d mid = xi + 0.5 * h * kOmega * (xi - p);
    xi += h * kOmega * (mid - p);
  }
  return xi;
}

/// Lands where the DCM asks: no pull to the nominal, no box, no shorter swing.
StepPlannerConfig Free() {
  StepPlannerConfig c = Config();
  c.weight_position = 1e-9;
  c.forward_reach = 100.0;
  c.lateral_reach = {1e-6, 100.0};
  c.max_cut_nodes = 0;
  return c;
}

/// The DCM at `t` whose landing is the nominal one: the ask is affine in the
/// DCM, axis by axis.
Eigen::Vector2d NominalDcm(double t, double t_td, double v_x) {
  DcmStepPlanner planner;
  EXPECT_TRUE(planner.Init(Free(), kDt));
  const auto ask = [&](const Eigen::Vector2d& dcm) -> Eigen::Vector2d {
    StepPlannerInput in = Input(t, t_td - kSwing, dcm);
    in.v_x = v_x;
    const StepDecision d = planner.Plan(Walk(t, t_td, 3), in);
    return {d.dx, d.dy};
  };
  const Eigen::Vector2d a(0.05, 0.06);
  const Eigen::Vector2d step(0.01, 0.01);
  const Eigen::Vector2d at_a = ask(a);
  const Eigen::Vector2d slope = (ask(a + step) - at_a).cwiseQuotient(step);
  return a - at_a.cwiseQuotient(slope);
}

TEST(DcmStepPlanner, TheLandingLeavesTheWalkOnItsNominalSteps) {
  for (const int landings : {1, 2, 3}) {
    DcmStepPlanner planner;
    const StepPlannerConfig cfg = Free();
    ASSERT_TRUE(planner.Init(cfg, kDt));
    const double t = 10.0;
    const double t_td = t + 6 * kDt;
    const Eigen::Vector2d dcm(0.05, 0.03);
    StepPlannerInput in = Input(t, t_td - kSwing, dcm);
    in.node_time = t - 0.3 * kDt;  // the state is past its node
    in.v_x = 0.4;
    // Off the sole's centre, inside its limits; it moves on a node.
    const Eigen::Vector2d early(-0.05, 0.015);
    const Eigen::Vector2d late(0.03, -0.01);
    in.cop.fill(late);
    in.cop[0] = in.cop[1] = early;
    in.n_cop = in.cop.size();
    const StepDecision d = planner.Plan(Walk(t, t_td, landings), in);
    ASSERT_NE(d.cut_nodes, -1) << landings;

    const double period = kSwing + kDouble;
    const double length = in.v_x * (landings == 1 ? kSwing : period);
    Eigen::Vector2d foot(length + d.dx, cfg.step_width + d.dy);  // contact 0, on the left
    const double t_move = in.node_time + 2 * kDt;
    Eigen::Vector2d xi = Integrate(dcm, early, early, t_move - t);
    xi = Integrate(xi, late, late, t_td - t_move);
    Eigen::Vector2d before = late;
    double side = -1.0;
    for (int j = 1; j < landings; ++j) {
      xi = Integrate(xi, before, foot, kDouble);
      xi = Integrate(xi, foot, foot, kSwing);
      before = foot;
      foot += Eigen::Vector2d(in.v_x * period, side * cfg.step_width);
      side = -side;
    }
    const Eigen::Vector2d middle = 0.5 * (before + foot);
    EXPECT_NEAR(xi.x(), middle.x(), 2e-5) << landings;
    EXPECT_NEAR(xi.y(), middle.y(), 2e-5) << landings;
  }
}

TEST(DcmStepPlanner, ANominalWalkKeepsItsSchedule) {
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(Config(), kDt));
  const double t_td = 3.0;
  const double t = t_td - 10 * kDt;
  StepPlannerInput in = Input(t, t_td - kSwing, NominalDcm(t, t_td, 0.4));
  in.v_x = 0.4;
  const StepDecision d = planner.Plan(Walk(t, t_td, 3), in);
  EXPECT_EQ(d.why, StepDecisionReason::kProposed);
  EXPECT_EQ(d.cut_nodes, 0);
  EXPECT_NEAR(d.cost_now, 0.0, 1e-9);
  EXPECT_NEAR(d.dx, 0.0, 1e-6);
  EXPECT_NEAR(d.dy, 0.0, 1e-6);
  EXPECT_NEAR(d.remaining_s, 10 * kDt, 1e-12);
  EXPECT_EQ(d.schedule_id, 7U);
}

TEST(DcmStepPlanner, ADivergingWalkLandsSoonerWithinItsLimits) {
  StepPlannerConfig cfg = Config();
  DcmStepPlanner planner;
  const double t_td = 3.0;
  const double t = t_td - 10 * kDt;
  StepPlannerInput in = Input(t, t_td - kSwing, NominalDcm(t, t_td, 0.0));
  // Pushed past the stance foot: every node waited lets the DCM run away.
  in.com_velocity.x() += 0.6;

  ASSERT_TRUE(planner.Init(cfg, kDt));
  const StepDecision d = planner.Plan(Walk(t, t_td, 3), in);
  EXPECT_EQ(d.why, StepDecisionReason::kProposed);
  EXPECT_GT(d.cut_nodes, 0);
  EXPECT_LT(d.cost_best, d.cost_now);
  EXPECT_GT(d.dx, 0.0);

  // The same state with a threshold above the saving: the schedule stands.
  cfg.cut_threshold = d.cost_now;
  ASSERT_TRUE(planner.Init(cfg, kDt));
  const StepDecision held = planner.Plan(Walk(t, t_td, 3), in);
  EXPECT_EQ(held.cut_nodes, 0);
  EXPECT_EQ(held.least_cost_cut, d.least_cost_cut);

  // A foot that cannot get there sooner.
  cfg = Config();
  cfg.relative_foot_speed_max = 1e-3;
  ASSERT_TRUE(planner.Init(cfg, kDt));
  const StepDecision slow = planner.Plan(Walk(t, t_td, 3), in);
  EXPECT_EQ(slow.cut_nodes, 0);
  EXPECT_EQ(slow.candidates, 1);
}

// The bound is on the foot's speed relative to the body: with the same DCM, foot
// and landing, a body moving the foot's way leaves more cuts than one at rest,
// and one moving against it fewer.
TEST(DcmStepPlanner, TheFootSpeedBoundIsRelativeToTheBody) {
  StepPlannerConfig cfg = Config();
  cfg.weight_position = 1e9;  // every candidate lands on the nominal
  cfg.relative_foot_speed_max = 1.8;
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(cfg, kDt));
  const double t_td = 3.0;
  const double t = t_td - 11 * kDt;
  constexpr double kWalkSpeed = 0.7;
  const double travel = kWalkSpeed * (kSwing + kDouble);  // the foot is beside the stance one

  const auto count = [&](double body, double heading) {
    StepPlannerInput in = Input(t, t_td - kSwing, {0.0, 0.05});
    in.v_x = kWalkSpeed;
    in.heading = heading;
    // The CoM's place goes with its velocity, so that the DCM stays.
    const Eigen::Rotation2Dd turn(heading);
    const Eigen::Vector2d velocity = turn * Eigen::Vector2d(body, 0.0);
    in.com.head<2>() = turn * Eigen::Vector2d(0.0, 0.05) - velocity / kOmega;
    in.com_velocity = velocity;
    in.contact[0].head<2>() = turn * Eigen::Vector2d(0.0, 0.14);
    return planner.Plan(Walk(t, t_td, 3), in).candidates;
  };
  const auto expected = [&](double body) {
    int n = 1;  // the schedule's own landing is never refused
    for (int a = 1; a <= 5; ++a) {
      n += std::fabs(1.5 * travel / ((11 - a) * kDt) - body) <= 1.8 ? 1 : 0;
    }
    return n;
  };
  ASSERT_LT(expected(-0.5), expected(0.0));
  ASSERT_LT(expected(0.0), expected(0.5));
  for (const double body : {-0.5, 0.0, 0.5}) {
    EXPECT_EQ(count(body, 0.0), expected(body)) << body;
    EXPECT_EQ(count(body, 2.0), expected(body)) << body << ", turned";
  }
}

TEST(DcmStepPlanner, NoShorterSwingWithoutTheNodesForIt) {
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(Config(), kDt));
  const double t_td = 3.0;
  for (int left = 1; left <= 13; ++left) {
    const double t = t_td - left * kDt;
    const StepDecision d = planner.Plan(Walk(t, t_td, 3), Input(t, t_td - kSwing, {0.4, 0.05}));
    // left − a ≥ 2 + 4 and 13 − a ≥ 8.
    const int most = std::clamp(left - 6, 0, 5);
    EXPECT_LE(d.cut_nodes, most) << left;
    EXPECT_LE(d.candidates, most + 1) << left;
    if (most == 0) {
      EXPECT_EQ(d.why, StepDecisionReason::kTooLate) << left;
    }
  }
}

TEST(DcmStepPlanner, TheReachBoxCutsTheLandingNotTheReportOfIt) {
  const StepPlannerConfig cfg = Config();
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(cfg, kDt));
  const double t = 1.0;
  const double t_td = t + 5 * kDt;
  // Falling to the stance side: the DCM asks to cross over it.
  const StepDecision d = planner.Plan(Walk(t, t_td, 3), Input(t, t_td - kSwing, {0.9, -0.3}));
  EXPECT_NEAR(d.dx, cfg.forward_reach, 1e-12);
  EXPECT_NEAR(d.dy, cfg.lateral_reach[0] - cfg.step_width, 1e-12);
  EXPECT_GT(d.dx_free, d.dx);
  EXPECT_LT(d.dy_free, d.dy);
}

// Every candidate past the schedule's own is allowed or refused by a limit that
// says so, and turning one limit off clears its bits alone.
TEST(DcmStepPlanner, TheDecisionSaysWhatHeldEachCandidate) {
  const double t_td = 3.0;
  const auto plan = [&](const StepPlannerConfig& cfg, int left, const Eigen::Vector2d& dcm) {
    DcmStepPlanner planner;
    EXPECT_TRUE(planner.Init(cfg, kDt));
    const double t = t_td - left * kDt;
    return planner.Plan(Walk(t, t_td, 3), Input(t, t_td - kSwing, dcm));
  };
  constexpr std::int32_t kCuts = 0b111110;

  StepPlannerConfig cfg = Config();
  cfg.relative_foot_speed_max = 1e3;
  // 9 nodes left: 9 − a ≥ 2 + 4 allows a ≤ 3; 13 − a ≥ 8 allows all five.
  StepDecision d = plan(cfg, 9, {0.0, 0.05});
  EXPECT_EQ(d.refused_time, 0b110000);
  EXPECT_EQ(d.refused_swing, 0);
  EXPECT_EQ(d.refused_speed, 0);
  EXPECT_EQ(d.candidates, 4);
  // 13 left and a least swing of 11 nodes: a ≤ 2.
  cfg.min_swing_nodes = 11;
  d = plan(cfg, 13, {0.0, 0.05});
  EXPECT_EQ(d.refused_time, 0);
  EXPECT_EQ(d.refused_swing, 0b111000);
  EXPECT_EQ(d.candidates, 3);

  cfg = Config();
  cfg.relative_foot_speed_max = 1e-3;
  d = plan(cfg, 11, {0.2, 0.05});
  EXPECT_EQ(d.refused_speed, kCuts) << "never the schedule's own";
  EXPECT_EQ(d.why, StepDecisionReason::kTooLate);

  // The box: every target asked past it, on one axis each.
  cfg.relative_foot_speed_max = 1e3;
  d = plan(cfg, 11, {0.9, 0.09});
  EXPECT_EQ(d.reach_x, kCuts | 1);
  cfg.forward_reach = 100.0;
  EXPECT_EQ(plan(cfg, 11, {0.9, 0.09}).reach_x, 0);
  EXPECT_EQ(plan(cfg, 11, {0.0, -0.9}).reach_y, kCuts | 1);
  EXPECT_EQ(plan(cfg, 11, {0.0, -0.9}).reach_x, 0);

  // No proposal, no value.
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(Config(), kDt));
  ContactSchedule standing = Walk(1.0, 1.3, 3);
  standing.mode[0] = 0b11;
  EXPECT_EQ(planner.Plan(standing, Input(1.0, 0.9, {0.0, 0.05})).refused_time, -1);
}

TEST(DcmStepPlanner, HeadingAndSideOnlyChangeTheAxes) {
  DcmStepPlanner planner;
  ASSERT_TRUE(planner.Init(Config(), kDt));
  const double t_td = 3.0;
  const double t = t_td - 10 * kDt;
  StepPlannerInput in = Input(t, t_td - kSwing, {0.2, 0.09});
  in.v_x = 0.3;
  in.v_y = 0.1;
  in.omega_z = 0.2;
  in.cop.fill({0.02, 0.01});
  in.n_cop = 6;
  const ContactSchedule s = Walk(t, t_td, 3);
  const StepDecision d = planner.Plan(s, in);

  // Turned, moved and raised as a whole.
  StepPlannerInput turned = in;
  const Eigen::Rotation2Dd R(2.1);
  const Eigen::Vector2d shift(3.0, -4.0);
  turned.heading = 2.1;
  turned.com.head<2>() = R * in.com.head<2>() + shift;
  turned.com_velocity = R * in.com_velocity;
  turned.com.z() += 5.0;
  for (std::size_t c = 0; c < 2; ++c) {
    turned.contact[c].head<2>() = R * in.contact[c].head<2>() + shift;
    turned.contact[c].z() += 5.0;
  }
  for (std::size_t k = 0; k < in.cop.size(); ++k) {
    turned.cop[k] = R * in.cop[k];
  }
  const StepDecision e = planner.Plan(s, turned);
  EXPECT_EQ(e.cut_nodes, d.cut_nodes);
  EXPECT_NEAR(e.cost_now, d.cost_now, 1e-9);
  EXPECT_NEAR(e.dx, d.dx, 1e-9);
  EXPECT_NEAR(e.dy, d.dy, 1e-9);

  // Mirrored: contact 0 on the right.
  StepPlannerInput mirrored = in;
  mirrored.contact0_side = -1.0;
  mirrored.v_y = -in.v_y;
  mirrored.omega_z = -in.omega_z;
  mirrored.com.y() = -in.com.y();
  mirrored.com_velocity.y() = -in.com_velocity.y();
  mirrored.contact[0].y() = -in.contact[0].y();
  for (Eigen::Vector2d& p : mirrored.cop) {
    p.y() = -p.y();
  }
  const StepDecision m = planner.Plan(s, mirrored);
  EXPECT_EQ(m.cut_nodes, d.cut_nodes);
  EXPECT_NEAR(m.cost_now, d.cost_now, 1e-9);
  EXPECT_NEAR(m.dx, d.dx, 1e-9);
  EXPECT_NEAR(m.dy, d.dy, 1e-9);
}

TEST(DcmStepPlanner, NoProposalOutsideASwing) {
  DcmStepPlanner planner;
  const StepPlannerInput in = Input(1.0, 0.9, {0.0, 0.05});
  EXPECT_EQ(planner.Plan(Walk(1.0, 1.3, 3), in).why, StepDecisionReason::kOff) << "no Init";
  StepPlannerConfig cfg = Config();
  EXPECT_FALSE(planner.Init(cfg, 0.0));
  EXPECT_FALSE(planner.Init(cfg, std::numeric_limits<double>::quiet_NaN()));
  ASSERT_TRUE(planner.Init(cfg, kDt));

  ContactSchedule s = Walk(1.0, 1.3, 3);
  s.mode[0] = 0b11;
  EXPECT_EQ(planner.Plan(s, in).why, StepDecisionReason::kNoSwing);
  s.mode[0] = 0b00;
  EXPECT_EQ(planner.Plan(s, in).why, StepDecisionReason::kNoSwing);
  s = Walk(1.0, 1.3, 3);
  s.n_contacts = 4;
  EXPECT_EQ(planner.Plan(s, in).why, StepDecisionReason::kNoSwing);
  s = Walk(1.0, 1.3, 3);
  s.n_events = 0;  // the landing is past the window
  EXPECT_EQ(planner.Plan(s, in).why, StepDecisionReason::kNoSwing);

  StepPlannerInput bad = in;
  bad.com_velocity.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(planner.Plan(Walk(1.0, 1.3, 3), bad).why, StepDecisionReason::kInvalidState);
  bad = in;
  bad.com_velocity.x() = 1e300;
  const StepDecision huge = planner.Plan(Walk(1.0, 1.3, 3), bad);
  EXPECT_EQ(huge.why, StepDecisionReason::kInvalidState);
  EXPECT_EQ(huge.cut_nodes, -1);
  bad = in;
  bad.com.z() = bad.contact[1].z();
  EXPECT_EQ(planner.Plan(Walk(1.0, 1.3, 3), bad).why, StepDecisionReason::kInvalidState);

  // A CoP entry that is no number reads as the sole's centre.
  StepPlannerInput gap = in;
  gap.cop.fill(Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN()));
  gap.n_cop = gap.cop.size();
  EXPECT_EQ(planner.Plan(Walk(1.0, 1.3, 3), gap).cost_now,
            planner.Plan(Walk(1.0, 1.3, 3), in).cost_now);

  cfg.enabled = false;
  ASSERT_TRUE(planner.Init(cfg, kDt));
  EXPECT_EQ(planner.Plan(Walk(1.0, 1.3, 3), in).why, StepDecisionReason::kOff);
}

TEST(DcmStepPlannerConfig, EveryKeyIsRequiredAndNoOtherIsRead) {
  const YAML::Node good = YAML::Load(kYaml);
  std::vector<std::string> keys;
  for (const auto& kv : good) {
    keys.push_back(kv.first.as<std::string>());
  }
  StepPlannerConfig out;
  for (const std::string& key : keys) {
    YAML::Node n = YAML::Clone(good);
    n.remove(key);
    EXPECT_EQ(LoadStepPlannerConfig(n, out), StepPlannerError::kMissingKey) << key;
    n = YAML::Clone(good);
    n[key] = "word";
    EXPECT_EQ(LoadStepPlannerConfig(n, out), StepPlannerError::kWrongType) << key;
  }
  YAML::Node n = YAML::Clone(good);
  n["extra"] = 1;
  EXPECT_EQ(LoadStepPlannerConfig(n, out), StepPlannerError::kUnknownKey);
  EXPECT_EQ(LoadStepPlannerConfig(YAML::Load("[1]"), out), StepPlannerError::kNotAMap);
  EXPECT_EQ(LoadStepPlannerConfig(YAML::Node(), out), StepPlannerError::kNotAMap);

  struct Bad {
    const char* key;
    const char* value;
    StepPlannerError error;
  };

  n = YAML::Clone(good);
  n["adjust_timing"] = true;
  ASSERT_EQ(LoadStepPlannerConfig(n, out), StepPlannerError::kNoError);
  EXPECT_TRUE(out.adjust_timing);
  n["enabled"] = false;
  EXPECT_EQ(LoadStepPlannerConfig(n, out), StepPlannerError::kOutOfRange) << "nothing to follow";

  for (const Bad& b : {Bad{"weight_dcm", ".nan", StepPlannerError::kNonFinite},
                       Bad{"weight_dcm", "0", StepPlannerError::kOutOfRange},
                       Bad{"weight_position", "-1", StepPlannerError::kOutOfRange},
                       Bad{"weight_time", "-0.1", StepPlannerError::kOutOfRange},
                       Bad{"cut_threshold", "-0.1", StepPlannerError::kOutOfRange},
                       Bad{"max_cut_nodes", "17", StepPlannerError::kOutOfRange},
                       Bad{"max_cut_nodes", "1.5", StepPlannerError::kWrongType},
                       Bad{"max_cut_nodes", "1e300", StepPlannerError::kOutOfRange},
                       Bad{"min_swing_nodes", "0", StepPlannerError::kOutOfRange},
                       Bad{"lateral_reach", "[0.45, 0.13]", StepPlannerError::kOutOfRange},
                       Bad{"lateral_reach", "[0.0, 0.13]", StepPlannerError::kOutOfRange},
                       Bad{"cop_limit", "[-0.01, 0.02]", StepPlannerError::kOutOfRange},
                       Bad{"relative_foot_speed_max", "0", StepPlannerError::kOutOfRange}}) {
    n = YAML::Clone(good);
    n[b.key] = YAML::Load(b.value);
    out.weight_dcm = -5.0;
    EXPECT_EQ(LoadStepPlannerConfig(n, out), b.error) << b.key << ": " << b.value;
    EXPECT_EQ(out.weight_dcm, -5.0) << "written on an error";
  }
}

}  // namespace
