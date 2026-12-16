// ── Sequencer: the level start ───────────────────────────────────────────────
//
//   off          no level, a disabled one, and an enabled one nobody armed —
//                normals supplied on a slope: FSM + counters + core bit-equal
//                over a stand and a gait (a level start runs only when asked)
//   window       armed on a level stand: nothing until every slot has stood for
//                settle_s in a row (a tick without normals is skipped: it moves
//                neither that wait nor the window),
//                then window ticks · slots updates, kDone, and nothing after
//   effect       the standing tilt and its covariance against an unarmed run
//   closes       armed before a gait: kEnded on the first tick the plan lifts a
//                slot, and the later double supports add no update
//   Arm / Reset  refused when off or before Initialize; Reset() returns to idle
//   Init         every refused level field; a disabled level is not checked
#include "contact_fsm_testing.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace rtc::estimation::testing {
namespace {

using Access = ContactFsmTestAccess;
constexpr double kWindow = 0.5;    // [s]
constexpr int kWindowTicks = 250;  // ⌈kWindow / kPeriod⌉
constexpr double kSettle = 0.1;    // [s]
constexpr int kSettleTicks = 50;   // ⌈kSettle / kPeriod⌉

ContactInekfSequencer::LevelConfig Level(double sigma = 1e-4) {
  ContactInekfSequencer::LevelConfig l;
  l.enabled = true;
  l.sigma = sigma;
  l.settle_s = kSettle;
  l.window_s = kWindow;
  l.gate_chi2 = 13.82;
  return l;
}

/// A sample stream of `sc`, the contact planes' normal in I per tick, and the
/// stationary start every run shares.
struct Stream {
  std::vector<Sample> samples;  // index k − 1
  std::vector<Vec3> normal;     // in I, the same for every slot
  StationaryImuAccumulator acc;
  std::array<Vec3, 2> pts;
};

Stream MakeStream(const Scenario& sc, std::uint64_t seed) {
  Stream s;
  SyntheticWorld w(sc, seed);
  const int n = static_cast<int>(sc.seconds / kPeriod);
  for (int k = 1; k < n; ++k) {
    s.samples.push_back(w.At(k));
    s.normal.push_back(ImuRot(k * kPeriod, sc).transpose() * (Tilt(sc) * Vec3::UnitZ()));
  }
  for (int k = 0; k < kInitTicks; ++k) {
    (void)s.acc.Add(s.samples[static_cast<std::size_t>(k)].gyro,
                    s.samples[static_cast<std::size_t>(k)].accel);
  }
  s.pts = {s.samples[kInitTicks - 1].kin[0].position, s.samples[kInitTicks - 1].kin[1].position};
  return s;
}

void Start(ContactInekfSequencer& seq, const Stream& s) {
  ASSERT_EQ(seq.Initialize(s.acc.MeanGyro(), s.acc.MeanAccel(), kInitTicks * kPeriod, 0.0, s.pts),
            InekfStatus::kOk);
}

ContactFsmStatus Step(ContactInekfSequencer& seq, const Stream& s, std::size_t k,
                      bool normals = true) {
  const Sample& x = s.samples[k];
  const std::array<Vec3, 2> nrm{s.normal[k], s.normal[k]};
  ContactStepInput in;
  in.gyro = x.gyro;
  in.accel = x.accel;
  in.kinematics = std::span<const ContactKinematics>(x.kin.data(), 2);
  in.joint_velocity = std::span<const Vec3>(x.rdot.data(), 2);
  in.planned_mask = x.planned;
  if (normals) {
    in.contact_normals = std::span<const Vec3>(nrm.data(), 2);
  }
  return seq.Step(in);
}

std::vector<double> State(const ContactInekfSequencer& s) {
  std::vector<double> v = Access::SequencerState(s);
  const Snapshot c = Capture(s.core());
  v.insert(v.end(), c.values.begin(), c.values.end());
  return v;
}

/// ‖tilt error‖ [rad] of the estimate against the world's IMU attitude at tick k.
double TiltError(const ContactInekfSequencer& seq, const Scenario& sc, std::size_t k) {
  const Mat3 Rt = ImuRot(static_cast<double>(k + 1) * kPeriod, sc);
  const Vec3 e = rtc::math::se3::log3(Rt * seq.core().rotation().transpose());
  return e.head<2>().norm();
}

// ── off ──────────────────────────────────────────────────────────────────────

TEST(ContactFsmLevel, ALevelStartNobodyArmedChangesNothingEvenOnASlope) {
  for (const World world : {World::kStatic, World::kGait}) {
    Scenario sc{world, Shift::kNone, 6.0};
    sc.tilt = 0.05;  // the stance stands on a 50 mrad slope
    const Stream s = MakeStream(sc, kSeed + 31);
    ContactInekfSequencer plain;
    ContactInekfSequencer disabled;
    ContactInekfSequencer unarmed;
    plain.Init(CoreFixture(), FsmFixture(), 2);
    ContactInekfSequencer::LevelConfig off = Level();
    off.enabled = false;
    disabled.Init(CoreFixture(), FsmFixture(), 2, {}, off);
    unarmed.Init(CoreFixture(), FsmFixture(), 2, {}, Level());
    Start(plain, s);
    Start(disabled, s);
    Start(unarmed, s);
    EXPECT_FALSE(disabled.ArmLevelStart());  // asked, and still off
    for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
      ASSERT_EQ(Step(plain, s, k, false), ContactFsmStatus::kOk);
      ASSERT_EQ(Step(disabled, s, k), ContactFsmStatus::kOk);
      ASSERT_EQ(Step(unarmed, s, k), ContactFsmStatus::kOk);
      ASSERT_TRUE(SameBits(State(plain), State(disabled))) << k;
      ASSERT_TRUE(SameBits(State(plain), State(unarmed))) << k;
    }
    EXPECT_EQ(unarmed.level_state(), LevelStartState::kIdle);
    EXPECT_EQ(unarmed.level_updates_used() + unarmed.level_updates_gated(), 0);
    if (world == World::kStatic) {
      // The estimate keeps the slope: its vertical is gravity's, not the sole's.
      const Vec3 up = unarmed.core().rotation() * s.normal.back();
      EXPECT_NEAR(std::asin(up.head<2>().norm()), sc.tilt, 0.01);
    }
  }
}

// ── window ───────────────────────────────────────────────────────────────────

TEST(ContactFsmLevel, TheWindowWaitsForASettledStanceThenRunsOnce) {
  const Scenario sc{World::kStatic, Shift::kNone, 4.0};
  const Stream s = MakeStream(sc, kSeed + 32);
  ContactInekfSequencer seq;
  seq.Init(CoreFixture(), FsmFixture(), 2, {}, Level());
  EXPECT_FALSE(seq.ArmLevelStart());  // before Initialize
  Start(seq, s);
  ASSERT_TRUE(seq.ArmLevelStart());
  EXPECT_EQ(seq.level_state(), LevelStartState::kArmed);
  int stance_ticks = 0;  // window ticks used
  int settled = 0;       // standing ticks in a row, as the sequencer counts them
  int dropped = 0;       // ticks without normals: one mid-settle, one mid-window
  bool window_drop_due = true;
  const std::size_t settle_drop = kInitTicks + 30;
  for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
    const int before = seq.level_updates_used() + seq.level_updates_gated();
    const bool armed = seq.level_state() == LevelStartState::kArmed;
    const bool drop = armed && (k == settle_drop || (window_drop_due && stance_ticks == 10));
    window_drop_due = window_drop_due && stance_ticks != 10;
    ASSERT_EQ(Step(seq, s, k, !drop), ContactFsmStatus::kOk);
    const int ran = seq.level_updates_used() + seq.level_updates_gated() - before;
    const bool standing =
        seq.fsm().mode(0) == ContactMode::kStance && seq.fsm().mode(1) == ContactMode::kStance;
    if (drop) {
      // Nothing measured: no update, and neither the wait nor the window moves.
      ASSERT_EQ(ran, 0) << k;
      ++dropped;
      settled = standing ? settled : 0;
    } else if (armed && standing && settled >= kSettleTicks) {
      ASSERT_EQ(ran, 2) << k;
      ++stance_ticks;
    } else {
      ASSERT_EQ(ran, 0) << k;
      settled = standing ? settled + 1 : 0;
    }
    ASSERT_EQ(seq.level_state(),
              stance_ticks < kWindowTicks ? LevelStartState::kArmed : LevelStartState::kDone)
        << k;
  }
  EXPECT_EQ(dropped, 2);
  EXPECT_EQ(stance_ticks, kWindowTicks);
  EXPECT_EQ(seq.level_updates_used(), 2 * kWindowTicks);
  EXPECT_EQ(seq.level_updates_gated(), 0);
  // Reset() closes it; the owner arms again after the next Initialize.
  seq.Reset();
  EXPECT_EQ(seq.level_state(), LevelStartState::kIdle);
  EXPECT_EQ(seq.level_updates_used(), 0);
}

TEST(ContactFsmLevel, AWindowWithoutNormalsWaits) {
  const Scenario sc{World::kStatic, Shift::kNone, 2.0};
  const Stream s = MakeStream(sc, kSeed + 33);
  ContactInekfSequencer seq;
  ContactInekfSequencer plain;
  seq.Init(CoreFixture(), FsmFixture(), 2, {}, Level());
  plain.Init(CoreFixture(), FsmFixture(), 2);
  Start(seq, s);
  Start(plain, s);
  ASSERT_TRUE(seq.ArmLevelStart());
  for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
    ASSERT_EQ(Step(seq, s, k, false), ContactFsmStatus::kOk);
    ASSERT_EQ(Step(plain, s, k, false), ContactFsmStatus::kOk);
  }
  EXPECT_EQ(seq.level_state(), LevelStartState::kArmed);
  EXPECT_EQ(seq.level_updates_used(), 0);
  const Snapshot a = Capture(seq.core());
  const Snapshot b = Capture(plain.core());
  EXPECT_TRUE(BitEqual(a, b));
}

TEST(ContactFsmLevel, AWindowOfNormalsIntoTheGroundRunsOutWithNothingApplied) {
  const Scenario sc{World::kStatic, Shift::kNone, 2.0};
  Stream s = MakeStream(sc, kSeed + 34);
  for (Vec3& n : s.normal) {
    n = -n;  // a contact frame whose z points down
  }
  ContactInekfSequencer seq;
  ContactInekfSequencer plain;
  seq.Init(CoreFixture(), FsmFixture(), 2, {}, Level());
  plain.Init(CoreFixture(), FsmFixture(), 2);
  Start(seq, s);
  Start(plain, s);
  ASSERT_TRUE(seq.ArmLevelStart());
  bool refused = false;
  for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
    ASSERT_EQ(Step(seq, s, k), ContactFsmStatus::kOk);
    ASSERT_EQ(Step(plain, s, k, false), ContactFsmStatus::kOk);
    refused = refused || seq.core_status() == InekfStatus::kBadVerticalModel;
  }
  // The window counts its ticks, not what they applied: the counts tell.
  EXPECT_EQ(seq.level_state(), LevelStartState::kDone);
  EXPECT_TRUE(refused);
  EXPECT_EQ(seq.level_updates_used(), 0);
  EXPECT_EQ(seq.level_updates_gated(), 0);
  EXPECT_TRUE(BitEqual(Capture(seq.core()), Capture(plain.core())));
}

// ── effect ───────────────────────────────────────────────────────────────────

TEST(ContactFsmLevel, ALevelStandSeparatesTheTiltFromTheAccelerometerBias) {
  const Scenario sc{World::kStatic, Shift::kNone, 4.0};
  double worst_level = 0.0;
  double sum_plain = 0.0;
  constexpr int kSeeds = 8;
  for (int seed = 0; seed < kSeeds; ++seed) {
    const Stream s = MakeStream(sc, kSeed + 40 + static_cast<std::uint64_t>(seed));
    ContactInekfSequencer level;
    ContactInekfSequencer plain;
    level.Init(CoreFixture(), FsmFixture(), 2, {}, Level());
    plain.Init(CoreFixture(), FsmFixture(), 2);
    Start(level, s);
    Start(plain, s);
    ASSERT_TRUE(level.ArmLevelStart());
    bool closed = false;
    for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
      ASSERT_EQ(Step(level, s, k), ContactFsmStatus::kOk);
      ASSERT_EQ(Step(plain, s, k), ContactFsmStatus::kOk);
      if (!closed && level.level_state() == LevelStartState::kDone) {
        closed = true;  // the tilt as the window leaves it
        worst_level = std::max(worst_level, TiltError(level, sc, k));
        sum_plain += TiltError(plain, sc, k);
      }
    }
    ASSERT_TRUE(closed);
    // The accelerometer bias' horizontal covariance has closed with the tilt's
    // (as far as this fixture's accelerometer noise lets 4 s of standing tell:
    // long after the window the tilt is known as well as the bias is, over g).
    const int ba = level.core().BiasOffset() + 3;
    for (int j = 0; j < 2; ++j) {
      EXPECT_LT(level.core().covariance()(j, j), 0.25 * plain.core().covariance()(j, j));
      EXPECT_LT(level.core().covariance()(ba + j, ba + j),
                0.25 * plain.core().covariance()(ba + j, ba + j));
    }
  }
  // The world's bias is 50 mm/s² · N(0, 1) per axis: about 5 mrad of tilt unarmed.
  EXPECT_LT(worst_level, 5e-4);
  EXPECT_GT(sum_plain / kSeeds, 2e-3);
}

// ── closes ───────────────────────────────────────────────────────────────────

TEST(ContactFsmLevel, TheFirstLiftedSlotClosesTheWindowForGood) {
  const Scenario sc{World::kGait, Shift::kNone, 8.0};
  const Stream s = MakeStream(sc, kSeed + 34);
  ContactInekfSequencer seq;
  ContactInekfSequencer::LevelConfig long_window = Level();
  long_window.window_s = 5.0;  // longer than the stand before the gait
  seq.Init(CoreFixture(), FsmFixture(), 2, {}, long_window);
  Start(seq, s);
  ASSERT_TRUE(seq.ArmLevelStart());
  int used_at_end = -1;
  int double_supports_after = 0;
  for (std::size_t k = kInitTicks; k < s.samples.size(); ++k) {
    const bool lifted = (s.samples[k].planned & 3U) != 3U;
    ASSERT_EQ(Step(seq, s, k), ContactFsmStatus::kOk);
    if (used_at_end < 0 && lifted) {
      ASSERT_EQ(seq.level_state(), LevelStartState::kEnded) << k;
      used_at_end = seq.level_updates_used();
    }
    if (used_at_end >= 0) {
      ASSERT_EQ(seq.level_state(), LevelStartState::kEnded) << k;
      ASSERT_EQ(seq.level_updates_used(), used_at_end) << k;
      const bool both =
          seq.fsm().mode(0) == ContactMode::kStance && seq.fsm().mode(1) == ContactMode::kStance;
      double_supports_after += !lifted && both ? 1 : 0;
    } else {
      ASSERT_EQ(seq.level_state(), LevelStartState::kArmed) << k;
    }
  }
  EXPECT_GT(used_at_end, 0);              // it ran while standing
  EXPECT_LT(used_at_end, 2 * 2500);       // and did not use its window up
  EXPECT_GT(double_supports_after, 100);  // double supports it could have used
}

// ── Init ─────────────────────────────────────────────────────────────────────

TEST(ContactFsmLevel, InitRefusesABadLevelAndChecksNoDisabledOne) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto refused = [](const ContactInekfSequencer::LevelConfig& l) {
    ContactInekfSequencer seq;
    try {
      seq.Init(CoreFixture(), FsmFixture(), 2, {}, l);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  EXPECT_FALSE(refused(Level()));
  for (double sigma : {0.0, -1e-4, nan, inf, 1e-170, 1e160}) {
    EXPECT_TRUE(refused(Level(sigma))) << sigma;
  }
  for (double gate : {0.0, -1.0, nan}) {
    ContactInekfSequencer::LevelConfig l = Level();
    l.gate_chi2 = gate;
    EXPECT_TRUE(refused(l)) << gate;
  }
  for (double window : {0.0, -0.5, nan, inf, 1e6}) {
    ContactInekfSequencer::LevelConfig l = Level();
    l.window_s = window;
    EXPECT_TRUE(refused(l)) << window;
    l = Level();
    l.settle_s = window;
    EXPECT_TRUE(refused(l)) << window;
  }
  ContactInekfSequencer::LevelConfig off;
  off.sigma = nan;
  off.window_s = -1.0;
  off.settle_s = 0.0;
  EXPECT_FALSE(refused(off));
}

}  // namespace
}  // namespace rtc::estimation::testing
