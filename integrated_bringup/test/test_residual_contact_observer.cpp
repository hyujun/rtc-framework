// ResidualContactObserver on a synthetic free-flyer biped: the loads it reads
// back from equilibrium torques, the touch, the warm-up and every reason the
// estimate starts anew; and what the gate is given (ObservationForGate).
#include "integrated_bringup/controllers/locomotion/contact_gate.hpp"
#include "integrated_bringup/controllers/locomotion/residual_contact_observer.hpp"
#include "rtc_urdf_bridge/pinocchio_cache.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/joint/joints.hpp>
#pragma GCC diagnostic pop

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace loco = integrated_bringup::locomotion;
using loco::ContactObservation;
using loco::ResidualContactObserver;

constexpr double kDt = 0.002;
constexpr int kLegJoints = 6;
constexpr int kJoints = 2 * kLegJoints;

// A free-flyer pelvis and two six-joint legs (yaw, roll, pitch, knee pitch,
// ankle pitch, ankle roll), a sole frame under each ankle.
std::shared_ptr<pinocchio::Model> Biped() {
  auto m = std::make_shared<pinocchio::Model>();
  const pinocchio::JointIndex root =
      m->addJoint(0, pinocchio::JointModelFreeFlyer(), pinocchio::SE3::Identity(), "root");
  m->appendBodyToJoint(
      root,
      pinocchio::Inertia(10.0, Eigen::Vector3d(0.0, 0.0, 0.1), Eigen::Matrix3d::Identity() * 0.2),
      pinocchio::SE3::Identity());
  for (const double side : {1.0, -1.0}) {
    const std::string s = side > 0.0 ? "l" : "r";
    const Eigen::Vector3d offsets[kLegJoints] = {{0.0, 0.1 * side, -0.05}, {0.0, 0.0, 0.0},
                                                 {0.0, 0.0, 0.0},          {0.0, 0.0, -0.3},
                                                 {0.0, 0.0, -0.3},         {0.0, 0.0, 0.0}};
    pinocchio::JointIndex parent = root;
    for (int k = 0; k < kLegJoints; ++k) {
      const pinocchio::SE3 place(Eigen::Matrix3d::Identity(), offsets[k]);
      const std::string name = s + std::to_string(k);
      pinocchio::JointIndex j = 0;
      if (k == 0) {
        j = m->addJoint(parent, pinocchio::JointModelRZ(), place, name);
      } else if (k == 1 || k == 5) {
        j = m->addJoint(parent, pinocchio::JointModelRX(), place, name);
      } else {
        j = m->addJoint(parent, pinocchio::JointModelRY(), place, name);
      }
      m->appendBodyToJoint(j,
                           pinocchio::Inertia(1.0, Eigen::Vector3d(0.0, 0.0, -0.1),
                                              Eigen::Matrix3d::Identity() * 0.01),
                           pinocchio::SE3::Identity());
      parent = j;
    }
    m->addFrame(pinocchio::Frame(
        s + "_sole", parent,
        pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.0, -0.05)),
        pinocchio::OP_FRAME));
  }
  return m;
}

double TotalMass(const pinocchio::Model& m) {
  double total = 0.0;
  for (const auto& in : m.inertias) {
    total += in.mass();
  }
  return total;
}

ResidualContactObserver::Config Cfg() {
  ResidualContactObserver::Config c;
  c.dt = kDt;
  c.observer_gain = 200.0;
  c.base_row_weight = 10.0;
  c.damping = 1e-3;
  c.threshold_n = 20.0;
  c.confirm_ticks = 3;
  c.kin_speed_mps = 0.20;
  c.kin_descent_mps = 0.10;
  c.kin_rise_mps = 0.10;
  c.kin_window_ticks = 10;
  c.kin_hold_ticks = 10;
  for (int j = 0; j < kJoints; ++j) {
    c.joint_channel.push_back(j);
  }
  c.body_channels = kJoints;
  return c;
}

class ResidualObserverTest : public ::testing::Test {
 protected:
  void SetUp() override {
    model_ = Biped();
    frames_ = {model_->getFrameId("l_sole"), model_->getFrameId("r_sole")};
    cache_.Init(model_, frames_);
    q_ = pinocchio::neutral(*model_);
    // Knees bent, soles flat.
    for (const int leg : {0, 1}) {
      q_(7 + leg * kLegJoints + 2) = -0.3;
      q_(7 + leg * kLegJoints + 3) = 0.6;
      q_(7 + leg * kLegJoints + 4) = -0.3;
    }
    v_ = Eigen::VectorXd::Zero(model_->nv);
    body_.valid = true;
    body_.num_channels = kJoints;
    observer_ = std::make_unique<ResidualContactObserver>(model_, frames_, Cfg());
    Stand(0.5);
  }

  // The joint torques that hold the robot still on its soles, `left` of the
  // weight on the left sole (each sole's wrench the least-norm one that does).
  void Stand(double left) {
    cache_.Update(q_, v_);
    const Eigen::VectorXd& g = cache_.g;
    const double mg = TotalMass(*model_) * model_->gravity.linear().norm();
    // Each sole carries its share of the weight and the moment that keeps the
    // base still: solve the base rows for the two wrenches, least norm, with
    // the vertical forces fixed.
    Eigen::MatrixXd b(6, 12);
    for (std::size_t c = 0; c < 2; ++c) {
      b.block(0, static_cast<Eigen::Index>(6 * c), 6, 6) =
          cache_.contact_frames[c].J.leftCols(6).transpose();
    }
    Eigen::VectorXd fixed = Eigen::VectorXd::Zero(12);
    fixed(2) = left * mg;
    fixed(8) = (1.0 - left) * mg;
    std::vector<Eigen::Index> free_cols;
    for (Eigen::Index i = 0; i < 12; ++i) {
      if (i != 2 && i != 8) {
        free_cols.push_back(i);
      }
    }
    Eigen::MatrixXd bf(6, static_cast<Eigen::Index>(free_cols.size()));
    for (std::size_t k = 0; k < free_cols.size(); ++k) {
      bf.col(static_cast<Eigen::Index>(k)) = b.col(free_cols[k]);
    }
    const Eigen::VectorXd rest = g.head(6) - b * fixed;
    const Eigen::VectorXd x = bf.completeOrthogonalDecomposition().solve(rest);
    w_ = fixed;
    for (std::size_t k = 0; k < free_cols.size(); ++k) {
      w_(free_cols[k]) = x(static_cast<Eigen::Index>(k));
    }
    ASSERT_LE((b * w_ - g.head(6)).norm(), 1e-9) << "the base is held still";
    Eigen::VectorXd ext = Eigen::VectorXd::Zero(model_->nv);
    for (std::size_t c = 0; c < 2; ++c) {
      ext +=
          cache_.contact_frames[c].J.transpose() * w_.segment(static_cast<Eigen::Index>(6 * c), 6);
    }
    for (int j = 0; j < kJoints; ++j) {
      body_.efforts[static_cast<std::size_t>(j)] = g(6 + j) - ext(6 + j);
    }
  }

  ContactObservation Tick() {
    cache_.Update(q_, v_);
    loco::ContactObserverInput in;
    in.body = &body_;
    in.model = &cache_;
    in.sequence = ++sequence_;
    in.state_epoch = epoch_;
    return observer_->Update(in);
  }

  ContactObservation Ticks(int n) {
    ContactObservation o;
    for (int k = 0; k < n; ++k) {
      o = Tick();
    }
    return o;
  }

  double Fz(std::size_t c) const {
    return w_(static_cast<Eigen::Index>(6 * c + 2));  // soles flat: the world z
  }

  std::shared_ptr<pinocchio::Model> model_;
  std::vector<pinocchio::FrameIndex> frames_;
  rtc_urdf_bridge::PinocchioCache cache_;
  Eigen::VectorXd q_;
  Eigen::VectorXd v_;
  Eigen::VectorXd w_;
  rtc::DeviceState body_;
  std::unique_ptr<ResidualContactObserver> observer_;
  std::uint64_t sequence_{0};
  std::uint32_t epoch_{0};
};

TEST_F(ResidualObserverTest, AStandingRobotsSoleLoadsAreReadBack) {
  const ContactObservation o = Ticks(100);
  const double mg = TotalMass(*model_) * model_->gravity.linear().norm();
  EXPECT_NEAR(observer_->NormalForce(0) + observer_->NormalForce(1), mg, 1e-3 * mg);
  EXPECT_NEAR(observer_->NormalForce(0), Fz(0), 1e-3 * mg);
  EXPECT_NEAR(observer_->NormalForce(1), Fz(1), 1e-3 * mg);
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.loaded, 0b11U);
  EXPECT_EQ(o.touch, 0b11U) << "at rest";
  EXPECT_EQ(o.warming, 0U);
}

TEST_F(ResidualObserverTest, AFootInTheAirReadsNoLoad) {
  Stand(1.0);
  const ContactObservation o = Ticks(100);
  const double mg = TotalMass(*model_) * model_->gravity.linear().norm();
  EXPECT_NEAR(observer_->NormalForce(0), mg, 1e-3 * mg);
  EXPECT_NEAR(observer_->NormalForce(1), 0.0, 1e-3 * mg);
  EXPECT_EQ(o.loaded, 0b01U);
  EXPECT_EQ(o.valid, 0b11U);
}

// The load verdict changes only after confirm_ticks ticks in a row.
TEST_F(ResidualObserverTest, TheLoadVerdictIsDebounced) {
  ASSERT_EQ(Ticks(100).loaded, 0b11U);
  Stand(1.0);
  // The residual follows within a few ticks; the verdict confirm_ticks after.
  int ticks = 0;
  while (Tick().loaded != 0b01U && ticks < 100) {
    ++ticks;
  }
  EXPECT_LT(ticks, 100);
  EXPECT_GE(ticks, Cfg().confirm_ticks - 1);
}

// After a seed the residual rises from zero: no verdict for the warm-up, the
// contacts flagged warming, then a verdict.
TEST_F(ResidualObserverTest, AFreshEstimateWarmsUpWithoutAVerdict) {
  EXPECT_EQ(observer_->WarmupTicks(), 8) << "ceil(3 / (200 · 0.002))";
  for (int k = 0; k < observer_->WarmupTicks(); ++k) {
    const ContactObservation o = Tick();
    EXPECT_EQ(o.valid, 0U) << k;
    EXPECT_EQ(o.loaded, 0U) << k;
    EXPECT_EQ(o.warming, 0b11U) << k;
    EXPECT_TRUE(std::isnan(observer_->NormalForce(0))) << k;
  }
  const ContactObservation o = Tick();
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.warming, 0U);
  EXPECT_TRUE(std::isfinite(observer_->NormalForce(0)));
}

TEST_F(ResidualObserverTest, EveryBreakInTheStateStreamStartsTheEstimateAnew) {
  const auto settled = [this] {
    Ticks(50);
    ASSERT_GE(observer_->SeedTicks(), 50);
  };
  const auto fresh = [this](const char* why) {
    EXPECT_EQ(observer_->SeedTicks(), 1) << why;
    EXPECT_EQ(Tick().warming, 0b11U) << why;
  };
  settled();
  // The state source's epoch.
  ++epoch_;
  Tick();
  fresh("epoch");
  settled();
  // The sequence going back.
  sequence_ -= 10;
  Tick();
  fresh("sequence back");
  settled();
  // A skip longer than kMaxSequenceGap.
  sequence_ += ResidualContactObserver::kMaxSequenceGap;
  Tick();
  fresh("long skip");
  settled();
  // A tick without the model, the effort lane, a started estimator: no verdict
  // on it, and a fresh estimate after it.
  {
    loco::ContactObserverInput in;
    in.body = &body_;
    in.sequence = ++sequence_;
    in.state_epoch = epoch_;
    EXPECT_EQ(observer_->Update(in).valid, 0U);
    EXPECT_EQ(observer_->SeedTicks(), -1);
    Tick();
    fresh("no model");
  }
  settled();
  body_.effort_hole_mask = 1U;  // a hole in the effort lane
  EXPECT_EQ(Tick().valid, 0U);
  EXPECT_EQ(observer_->SeedTicks(), -1);
  body_.effort_hole_mask = 0U;
  Tick();
  fresh("effort lane");
  settled();
  {
    cache_.Update(q_, v_);
    loco::ContactObserverInput in;
    in.body = &body_;
    in.model = &cache_;
    in.sequence = ++sequence_;
    in.state_epoch = epoch_;
    in.estimator_ready = false;
    EXPECT_EQ(observer_->Update(in).valid, 0U);
    Tick();
    fresh("estimator");
  }
  settled();
  body_.efforts[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(Tick().valid, 0U);
  Stand(0.5);
  Tick();
  fresh("non-finite effort");
}

TEST_F(ResidualObserverTest, ASkipWithinTheGapIsIntegratedAndARepeatIsNotStepped) {
  Ticks(50);
  const std::int32_t seeded = observer_->SeedTicks();
  sequence_ += ResidualContactObserver::kMaxSequenceGap - 1;
  const ContactObservation o = Tick();
  EXPECT_EQ(observer_->SeedTicks(), seeded + 1) << "one step, not a reseed";
  EXPECT_EQ(o.valid, 0b11U);
  // The same sample again: the last verdict, nothing stepped.
  cache_.Update(q_, v_);
  loco::ContactObserverInput in;
  in.body = &body_;
  in.model = &cache_;
  in.sequence = sequence_;
  in.state_epoch = epoch_;
  const ContactObservation again = observer_->Update(in);
  EXPECT_EQ(observer_->SeedTicks(), seeded + 1);
  EXPECT_EQ(again.valid, o.valid);
  EXPECT_EQ(again.loaded, o.loaded);
  // Sequence 0 is a source without one: every tick a new sample.
  in.sequence = 0;
  static_cast<void>(observer_->Update(in));
  static_cast<void>(observer_->Update(in));
  EXPECT_EQ(observer_->SeedTicks(), seeded + 3);
}

// A solve that fails (here: a contact frame's placement not finite) gives no
// verdict on its tick, and the estimate goes on; one tick of it is waited out.
TEST_F(ResidualObserverTest, AFailedSolveGivesNoVerdictAndKeepsTheEstimate) {
  ASSERT_EQ(Ticks(50).loaded, 0b11U);
  const std::int32_t seeded = observer_->SeedTicks();
  cache_.Update(q_, v_);
  pinocchio::SE3 bad = cache_.contact_frames[0].oMf;
  bad.rotation()(2, 2) = std::numeric_limits<double>::quiet_NaN();
  cache_.contact_frames[0].oMf = bad;
  loco::ContactObserverInput in;
  in.body = &body_;
  in.model = &cache_;
  in.sequence = ++sequence_;
  in.state_epoch = epoch_;
  const ContactObservation o = observer_->Update(in);
  EXPECT_EQ(o.valid, 0U);
  EXPECT_EQ(o.warming, 0b11U) << "a hole shorter than the warm-up";
  EXPECT_EQ(observer_->SeedTicks(), seeded + 1) << "the estimate went on";
  EXPECT_TRUE(std::isnan(observer_->NormalForce(0)));
  const ContactObservation next = Tick();
  EXPECT_EQ(next.valid, 0b11U);
  EXPECT_EQ(next.loaded, 0U) << "the debounce starts over";
  EXPECT_EQ(Ticks(Cfg().confirm_ticks).loaded, 0b11U);
}

// Reset (a restarted stream, a lost plan) clears the debounce, not the estimate.
TEST_F(ResidualObserverTest, ResetKeepsTheEstimate) {
  ASSERT_EQ(Ticks(50).loaded, 0b11U);
  const std::int32_t seeded = observer_->SeedTicks();
  observer_->Reset();
  const ContactObservation o = Tick();
  EXPECT_EQ(observer_->SeedTicks(), seeded + 1);
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.warming, 0U);
  EXPECT_EQ(o.loaded, 0U) << "the debounce counts anew";
  EXPECT_EQ(Ticks(Cfg().confirm_ticks).loaded, 0b11U);
}

// The touch: slow, or slowing a descent along gravity; held for kin_hold.
TEST_F(ResidualObserverTest, TheTouchIsASlowFootOrASlowedDescent) {
  Ticks(20);
  // The whole robot falling: both feet faster than kin_speed_mps.
  v_(2) = -0.5;
  for (int k = 0; k < 10; ++k) {
    EXPECT_EQ(Tick().touch, 0U) << k;
  }
  // Slowed by more than kin_rise_mps, still faster than kin_speed_mps.
  v_(2) = -0.3;
  ContactObservation o = Tick();
  EXPECT_EQ(o.touch, 0b11U) << "the slowed descent";
  // Held for kin_hold ticks (the one that saw it included), then gone: the
  // foot falls as fast as before, no slower than the window's lowest.
  v_(2) = -0.5;
  for (int k = 1; k < Cfg().kin_hold_ticks; ++k) {
    EXPECT_EQ(Tick().touch, 0b11U) << k;
  }
  EXPECT_EQ(Tick().touch, 0U);
  // A rise after the descent is a slowed descent too (a bounce).
  v_(2) = 0.5;
  EXPECT_EQ(Tick().touch, 0b11U);
  // Sideways at 0.15 m/s: slow enough.
  v_.setZero();
  Ticks(2 * Cfg().kin_window_ticks);  // at rest: the window forgets the descent
  v_(0) = 0.15;
  EXPECT_EQ(Tick().touch, 0b11U);
  // Fast sideways, a descent too slow to count, then a rise: no touch.
  v_(0) = 1.0;
  v_(2) = -0.05;
  for (int k = 0; k < Cfg().kin_window_ticks; ++k) {
    EXPECT_EQ(Tick().touch, 0U) << k;
  }
  v_(2) = 0.2;
  EXPECT_EQ(Tick().touch, 0U);
}

// Ticks without a verdict in a row are `warming` as long as the warm-up is: a
// hole of a few ticks is waited out, not taken as the observer gone (a waiting
// contact would take its anchor on it, in the air or not); a longer one is.
TEST_F(ResidualObserverTest, AHoleIsWaitedOutNoLongerThanTheWarmUp) {
  ASSERT_EQ(Ticks(50).valid, 0b11U);
  body_.effort_hole_mask = 1U;
  for (int k = 0; k < observer_->WarmupTicks(); ++k) {
    const ContactObservation o = Tick();
    EXPECT_EQ(o.valid, 0U) << k;
    EXPECT_EQ(o.warming, 0b11U) << k;
  }
  EXPECT_EQ(Tick().warming, 0U) << "longer than the warm-up: the observer is gone";
  body_.effort_hole_mask = 0U;
  EXPECT_EQ(Tick().warming, 0b11U) << "back: the warm-up";
  ASSERT_EQ(Ticks(observer_->WarmupTicks()).valid, 0b11U);
  // The run counts anew after a verdict.
  body_.effort_hole_mask = 1U;
  EXPECT_EQ(Tick().warming, 0b11U);
}

// A start anew (an epoch, a sequence jump) forgets the touch history with the
// estimate: the window would span the jump.
TEST_F(ResidualObserverTest, EveryStartAnewForgetsTheTouchHistory) {
  const auto descending = [this] {
    v_.setZero();
    Ticks(20);
    v_(2) = -0.5;
    Ticks(10);
    v_(2) = -0.3;  // slowed: a touch, had the window seen the descent
  };
  descending();
  ++epoch_;
  EXPECT_EQ(Tick().touch, 0U) << "epoch";
  descending();
  sequence_ += ResidualContactObserver::kMaxSequenceGap;
  EXPECT_EQ(Tick().touch, 0U) << "long skip";
  descending();
  EXPECT_EQ(Tick().touch, 0b11U) << "no start anew: the slowed descent";
}

TEST_F(ResidualObserverTest, ResetForgetsTheTouchHistory) {
  Ticks(20);
  v_(2) = -0.5;
  Ticks(10);
  observer_->Reset();
  v_(2) = -0.3;
  EXPECT_EQ(Tick().touch, 0U) << "no window of history after the reset";
}

TEST(ResidualObserverConfig, ConstructionRefusesWhatItCannotRun) {
  const auto model = Biped();
  const std::vector<pinocchio::FrameIndex> frames = {model->getFrameId("l_sole"),
                                                     model->getFrameId("r_sole")};
  EXPECT_NO_THROW(ResidualContactObserver(model, frames, Cfg()));
  const auto refused = [&](const std::function<void(ResidualContactObserver::Config&)>& spoil,
                           const char* what) {
    ResidualContactObserver::Config c = Cfg();
    spoil(c);
    EXPECT_THROW(ResidualContactObserver(model, frames, c), std::invalid_argument) << what;
  };
  refused([](auto& c) { c.dt = 0.0; }, "dt");
  refused([](auto& c) { c.observer_gain = -1.0; }, "gain");
  refused([](auto& c) { c.base_row_weight = 0.0; }, "weight");
  refused([](auto& c) { c.damping = std::numeric_limits<double>::quiet_NaN(); }, "damping");
  refused([](auto& c) { c.threshold_n = 0.0; }, "threshold");
  refused([](auto& c) { c.confirm_ticks = 0; }, "confirm");
  refused([](auto& c) { c.kin_speed_mps = 0.0; }, "speed");
  refused([](auto& c) { c.kin_window_ticks = ResidualContactObserver::kMaxKinTicks + 1; },
          "window");
  refused([](auto& c) { c.kin_hold_ticks = 0; }, "hold");
  refused([](auto& c) { c.joint_channel.pop_back(); }, "a joint without a channel");
  refused([](auto& c) { c.joint_channel[0] = kJoints; }, "a channel off the device");
  refused([](auto& c) { c.body_channels = rtc::kMaxDeviceChannels + 1; }, "a roster past the lane");
  refused([](auto& c) { c.observer_gain = 1e-9; }, "a warm-up past any run");
  // Contacts on the pelvis: no leg rows, fewer rows than unknowns.
  {
    auto pelvis = Biped();
    pelvis->addFrame(pinocchio::Frame("a", 1, pinocchio::SE3::Identity(), pinocchio::OP_FRAME));
    pelvis->addFrame(pinocchio::Frame(
        "b", 1, pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.2, 0.0)),
        pinocchio::OP_FRAME));
    EXPECT_THROW(
        ResidualContactObserver(pelvis, {pelvis->getFrameId("a"), pelvis->getFrameId("b")}, Cfg()),
        std::invalid_argument);
  }
  EXPECT_THROW(ResidualContactObserver(model, {}, Cfg()), std::invalid_argument) << "no contact";
  EXPECT_THROW(ResidualContactObserver(nullptr, frames, Cfg()), std::invalid_argument);
  // A fixed-base model.
  auto fixed = std::make_shared<pinocchio::Model>();
  const auto j = fixed->addJoint(0, pinocchio::JointModelRZ(), pinocchio::SE3::Identity(), "j");
  fixed->addFrame(pinocchio::Frame("f", j, pinocchio::SE3::Identity(), pinocchio::OP_FRAME));
  ResidualContactObserver::Config one = Cfg();
  one.joint_channel = {0};
  EXPECT_THROW(ResidualContactObserver(fixed, {fixed->getFrameId("f")}, one),
               std::invalid_argument);
}

// ── What the gate is given ───────────────────────────────────────────────────

TEST(ObservationForGate, ALoadOnASwingFootCountsOnlyWithATouch) {
  loco::ContactGate gate;
  loco::ContactGateConfig gc;
  gc.late = true;
  gc.late_timeout_ticks = 100;
  gate.Configure(gc, 2);
  ContactObservation obs;
  obs.valid = 0b11U;
  obs.loaded = 0b11U;
  obs.touch = 0b00U;
  // Planned: as it is. Swinging: only with the touch.
  EXPECT_EQ(loco::ObservationForGate(obs, 0b11U, gate, 2).loaded, 0b11U);
  EXPECT_EQ(loco::ObservationForGate(obs, 0b01U, gate, 2).loaded, 0b01U);
  obs.touch = 0b10U;
  EXPECT_EQ(loco::ObservationForGate(obs, 0b01U, gate, 2).loaded, 0b11U);
  EXPECT_EQ(loco::ObservationForGate(obs, 0b00U, gate, 2).loaded, 0b10U);
  // The force lane's observation (every touch bit) passes as it is.
  ContactObservation lane;
  lane.valid = 0b11U;
  lane.loaded = 0b10U;
  const ContactObservation same = loco::ObservationForGate(lane, 0b01U, gate, 2);
  EXPECT_EQ(same.loaded, lane.loaded);
  EXPECT_EQ(same.valid, lane.valid);
}

// Warming up, a contact the gate waits on keeps waiting (valid, no load); any
// other contact has no verdict and follows the plan.
TEST(ObservationForGate, AWaitingContactKeepsWaitingWhileTheObserverWarmsUp) {
  loco::ContactGate gate;
  loco::ContactGateConfig gc;
  gc.late = true;
  gc.late_timeout_ticks = 100;
  gate.Configure(gc, 2);
  ContactObservation seen;
  seen.valid = 0b11U;
  seen.loaded = 0b01U;
  static_cast<void>(gate.Step(0b01U, seen));  // sole 1 swings
  static_cast<void>(gate.Step(0b11U, seen));  // planned down, no load: the wait
  ASSERT_EQ(gate.Phase(1), loco::ContactGatePhase::kWaiting);
  ContactObservation warming;
  warming.warming = 0b11U;
  const ContactObservation given = loco::ObservationForGate(warming, 0b11U, gate, 2);
  EXPECT_EQ(given.valid, 0b10U) << "sole 1 waits; sole 0 has no verdict";
  EXPECT_EQ(given.loaded, 0U);
  const loco::ContactGateOutput out = gate.Step(0b11U, given);
  EXPECT_EQ(gate.Phase(1), loco::ContactGatePhase::kWaiting);
  EXPECT_EQ(out.relatch, 0U) << "no relatch in the air";
  EXPECT_EQ(gate.TimeoutCount(), 0);
  // Without the override "no verdict" would have taken the anchor at once.
  loco::ContactGate bare;
  bare.Configure(gc, 2);
  static_cast<void>(bare.Step(0b01U, seen));
  static_cast<void>(bare.Step(0b11U, seen));
  EXPECT_NE(bare.Step(0b11U, warming).relatch & 0b10U, 0U);
}

}  // namespace
