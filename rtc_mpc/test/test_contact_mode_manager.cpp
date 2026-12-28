// ContactModeManager's readers beside the window (reference/): SwingStart and
// View. The swing-start oracle is the phase-start list of the running gait.
#include "rtc_mpc/reference/contact_mode_manager.hpp"
#include "rtc_mpc/reference/gait_table.hpp"
#include "test_utils/loco_reference_fixture.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace {

using rtc::mpc::ContactModeError;
using rtc::mpc::ContactModeManager;
using rtc::mpc::FilteredCommand;
using rtc::mpc::GaitTable;
using rtc::mpc::PlanarVelocity;
using rtc::mpc::test_utils::LocoGaitTable;
using rtc::mpc::test_utils::RegisteredCommand;

constexpr double kInf = std::numeric_limits<double>::infinity();

void Walking(double t_anchor, GaitTable& table, ContactModeManager& s) {
  table = LocoGaitTable();
  EXPECT_EQ(s.Init(table, 1.0), ContactModeError::kNoError);
  rtc::mpc::test_utils::WalkFrom(s, t_anchor);  // the walk runs since t_anchor − 1.27
}

TEST(SwingStart, ReportsTheLiftOffOfASwingUnderWay) {
  ContactModeManager s;
  ASSERT_EQ(s.Init(LocoGaitTable(), 1.0), ContactModeError::kNoError);
  s.SetPolicyEnabled(false);
  double t_lo = -1.0;
  bool clamped = true;
  EXPECT_FALSE(s.SwingStart(0, 0.0, t_lo, clamped));  // nothing started yet
  ASSERT_EQ(s.Advance(8.0, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
  s.RequestGait(1);
  ASSERT_EQ(s.Advance(8.1, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
  const double t_s = s.switch_time();
  // walk: b (bit 1) swings [0, 0.13), a (bit 0) swings [0.37, 0.52) of each
  // tile. It is entered at phase 1 (full support), 0.13 into its tile 0.
  const double a = t_s - 0.13;
  const auto advance = [&](double t) {
    ASSERT_EQ(s.Advance(t, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
  };
  // The b-swing the walk's tiling puts before it took over is fiction: at
  // the first instant after the switch b is in stance (phase 1).
  advance(t_s);
  EXPECT_FALSE(s.SwingStart(1, t_s, t_lo, clamped));
  EXPECT_FALSE(s.SwingStart(1, std::nextafter(t_s, kInf), t_lo, clamped));
  // In stance: false, outputs untouched.
  advance(a + 0.2);
  EXPECT_FALSE(s.SwingStart(0, a + 0.2, t_lo, clamped));
  EXPECT_FALSE(s.SwingStart(1, a + 0.2, t_lo, clamped));
  EXPECT_FALSE(s.SwingStart(2, a + 0.4, t_lo, clamped));  // out of range
  EXPECT_FALSE(s.SwingStart(0, std::numeric_limits<double>::quiet_NaN(), t_lo, clamped));
  EXPECT_FALSE(s.SwingStart(1, a + 0.1, t_lo, clamped));  // before the last Advance
  EXPECT_FALSE(s.SwingStart(0, s.schedule().t_end + 0.1, t_lo, clamped));
  EXPECT_EQ(t_lo, -1.0);
  // The first swing after the switch, seen ahead and then under way.
  for (const double t : {a + 0.2, a + 0.40}) {
    advance(t);
    ASSERT_TRUE(s.SwingStart(0, a + 0.40, t_lo, clamped));
    EXPECT_NEAR(t_lo, a + 0.37, 1e-12);
    EXPECT_FALSE(clamped);
  }
  advance(a + 0.95);
  ASSERT_TRUE(s.SwingStart(1, a + 0.95, t_lo, clamped));
  EXPECT_NEAR(t_lo, a + 0.90, 1e-12);
  EXPECT_FALSE(clamped);
  advance(a + 0.90 + 0.51);
  ASSERT_TRUE(s.SwingStart(0, a + 0.90 + 0.51, t_lo, clamped));
  EXPECT_NEAR(t_lo, a + 0.90 + 0.37, 1e-12);
}

TEST(SwingStart, RightAfterASwitchAndAfterAResetItClampsAtTheTakeOver) {
  // A switch into hop (no full support): the gait starts with a's single
  // support, so b is in swing from t_s on, clamped there.
  GaitTable table;
  ContactModeManager s;
  Walking(20.0, table, s);
  s.RequestGait(2);
  ASSERT_EQ(s.Advance(20.01, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
  const double t_s = s.switch_time();
  ASSERT_EQ(s.Advance(t_s + 0.1, RegisteredCommand(), PlanarVelocity{}),
            ContactModeError::kNoError);
  ASSERT_EQ(s.current_gait(), 2U);
  double t_lo = 0.0;
  bool clamped = false;
  ASSERT_TRUE(s.SwingStart(1, t_s + 0.1, t_lo, clamped));
  EXPECT_NEAR(t_lo, t_s, 1e-12);
  EXPECT_TRUE(clamped);
  // After the flight phase at +0.15 the b-swing is still the one from t_s
  // (no on → off edge); a lifts at the flight start.
  ASSERT_TRUE(s.SwingStart(1, t_s + 0.2, t_lo, clamped));
  EXPECT_NEAR(t_lo, t_s, 1e-12);
  EXPECT_TRUE(clamped);
  ASSERT_TRUE(s.SwingStart(0, t_s + 0.2, t_lo, clamped));
  EXPECT_NEAR(t_lo, t_s + 0.15, 1e-12);
  EXPECT_FALSE(clamped);
  // Next tile: b lands at +0.25, lifts again at +0.40 — a real lift-off.
  ASSERT_TRUE(s.SwingStart(1, t_s + 0.42, t_lo, clamped));
  EXPECT_NEAR(t_lo, t_s + 0.40, 1e-12);
  EXPECT_FALSE(clamped);

  // A reset re-anchors gait 0 — in a table whose gait 0 is hop that is a
  // swing phase for b at once: clamped at the reset time.
  GaitTable hop_first;
  {
    YAML::Node y = YAML::Load(rtc::mpc::test_utils::kLocoGaitYaml);
    y["sequence"] = YAML::Load("[hop, walk]");
    y["gaits"]["hop"]["slower_below"] = YAML::Load("[0.0, 0.0]");
    y["gaits"]["hop"]["faster_above"] = YAML::Load("[0.1, 0.1]");
    y["gaits"]["walk"]["slower_below"] = YAML::Load("[0.05, 0.05]");
    y["gaits"]["walk"]["faster_above"] = YAML::Load("[0.5, 0.5]");
    y["gaits"].remove("stance");
    ASSERT_EQ(rtc::mpc::LoadGaitTable(y, rtc::mpc::test_utils::LocoContactNames(), hop_first),
              rtc::mpc::GaitTableError::kNoError);
  }
  ContactModeManager r;
  ASSERT_EQ(r.Init(hop_first, 1.0), ContactModeError::kNoError);
  ASSERT_EQ(r.Advance(30.0, FilteredCommand{}, PlanarVelocity{}), ContactModeError::kNoError);
  ASSERT_EQ(r.Advance(30.3, FilteredCommand{}, PlanarVelocity{}), ContactModeError::kNoError);
  r.RequestReset();
  ASSERT_EQ(r.Advance(30.4, FilteredCommand{}, PlanarVelocity{}), ContactModeError::kNoError);
  ASSERT_TRUE(r.SwingStart(1, 30.41, t_lo, clamped));
  EXPECT_NEAR(t_lo, 30.4, 1e-12);
  EXPECT_TRUE(clamped);
  EXPECT_NEAR(r.schedule().event_time[0], 30.4 + 0.15, 1e-12);  // from phase 0 on
}

// The view's two ends, over two strides of the walk: the lift-off of a contact
// in swing at t0, and the table's stance (a: 0.75 s, b: 0.77 s) of one whose last
// stretch in the window ends in a landing.
TEST(ScheduleView, CompletesTheWindowsTwoEnds) {
  GaitTable table;
  ContactModeManager s;
  Walking(10.0, table, s);
  constexpr std::array<double, 2> kStance{0.75, 0.77};
  int swinging = 0;
  int landed = 0;
  for (double t = 11.0; t < 12.8; t += 0.017) {
    ASSERT_EQ(s.Advance(t, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
    const rtc::mpc::ScheduleView view = s.View();
    EXPECT_EQ(&view.window, &s.schedule());
    EXPECT_EQ(view.current_gait, s.current_gait());
    EXPECT_EQ(view.target_gait, s.target_gait());
    for (std::size_t c = 0; c < 2; ++c) {
      std::array<rtc::mpc::SwingInterval, 8> swings{};
      const std::size_t n = SwingIntervals(view.window, c, swings);
      ASSERT_GT(n, 0U);
      EXPECT_EQ(view.lift_off_known[c], swings[0].open_start);
      if (swings[0].open_start) {
        const double swing = c == 0 ? 0.15 : 0.13;
        EXPECT_NEAR(view.lift_off[c], swings[0].touch_down - swing, 1e-9) << t;
        ++swinging;
      }
      const bool lands = !swings[n - 1].open_end;
      EXPECT_NEAR(view.last_stance[c], lands ? kStance[c] : 0.0, 1e-9) << t << ", " << c;
      landed += lands ? 1 : 0;
    }
  }
  EXPECT_GT(swinging, 0);
  EXPECT_GT(landed, 0);
}

// The support a late touch-down is made up for: the gait's own length, a stretch
// or not; and the revision, one up per edit and per start, never per tick.
TEST(ScheduleView, NamesTheLandingsSupportAndCountsTheEdits) {
  const GaitTable table = LocoGaitTable();
  const double support = rtc::mpc::SupportAfterTouchDown(table.gaits[1]);
  ASSERT_GT(support, 0.0);
  ContactModeManager s;
  ASSERT_EQ(s.Init(table, 1.0), ContactModeError::kNoError);
  const auto at = [&s](double t) {
    EXPECT_EQ(s.Advance(t, FilteredCommand{}, PlanarVelocity{}), ContactModeError::kNoError);
    return s.View();
  };
  EXPECT_EQ(at(0.0).landing_support, 0.0) << "standing";
  EXPECT_EQ(at(0.1).revision, 1U) << "the start";
  s.RequestGait(1);
  EXPECT_EQ(at(0.2).revision, 2U) << "the switch";
  const double t_s = s.switch_time();
  EXPECT_EQ(at(t_s - 0.01).landing_support, support) << "the walk's first landing";
  for (int k = 0; k < 200; ++k) {
    const double t = t_s + 0.017 * k;
    EXPECT_EQ(at(t).landing_support, support) << t;
    EXPECT_EQ(s.View().revision, 2U) << t;
  }
  const double t = t_s + 0.017 * 200;
  ASSERT_GT(s.StretchSupport(t, 0.05), 0.0);
  EXPECT_EQ(at(t).revision, 3U) << "the stretch";
  EXPECT_EQ(s.View().landing_support, support);
  EXPECT_EQ(s.StretchSupport(t, 0.05), 0.0);
  EXPECT_EQ(at(t).revision, 3U) << "nothing added";
  // A stop: the walk's support up to the landing that ends it, none after.
  s.RequestGait(0);
  EXPECT_EQ(at(t + 0.01).revision, 4U) << "the stop";
  const double t_stop = s.switch_time();
  for (double u = t + 0.02; u < t_stop; u += 0.017) {
    EXPECT_EQ(at(u).landing_support, support) << u;
  }
  EXPECT_EQ(at(t_stop + 0.01).landing_support, 0.0);
  s.RequestReset();
  EXPECT_EQ(at(t_stop + 0.1).revision, 5U);
}

// The touch-down of the swing under way moves with everything after it, a
// pending switch included; the lift-off and the modes' order stay. Back by as
// much, the window is the one that was never moved.
TEST(ShiftLanding, MovesTheTouchDownUnderWayAndWhatFollows) {
  constexpr double kBy = 0.04;
  for (const bool stopping : {false, true}) {
    SCOPED_TRACE(stopping);
    GaitTable table;
    ContactModeManager plain;
    ContactModeManager s;
    Walking(10.0, table, plain);
    Walking(10.0, table, s);
    if (stopping) {
      plain.RequestGait(0);
      s.RequestGait(0);
    }
    const auto at = [](ContactModeManager& m, double t) {
      EXPECT_EQ(m.Advance(t, RegisteredCommand(), PlanarVelocity{}), ContactModeError::kNoError);
    };
    double t = 10.0;
    double lift = 0.0;
    double landed = 0.0;
    bool clamped = false;
    for (;; t += 0.01) {  // to the first swing, just begun
      ASSERT_LT(t, 12.0);
      at(plain, t);
      at(s, t);
      if (s.SwingStart(0, t, lift, clamped) && t - lift < 0.02) {
        break;
      }
    }
    const std::uint64_t revision = s.View().revision;
    EXPECT_FALSE(s.LandedAt(t, landed));
    EXPECT_FALSE(s.ShiftLanding(t, 0.0));
    EXPECT_FALSE(s.ShiftLanding(t, std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(s.ShiftLanding(t - 0.01, -kBy));
    EXPECT_FALSE(s.ShiftLanding(t, t - plain.schedule().event_time[0])) << "a landing now";
    EXPECT_EQ(s.View().revision, revision);
    ASSERT_TRUE(s.ShiftLanding(t, -kBy));
    EXPECT_EQ(s.View().revision, revision + 1);
    const auto same = [&](double by) {
      const auto& a = plain.schedule();
      const auto& b = s.schedule();
      EXPECT_EQ(b.mode[0], a.mode[0]);
      ASSERT_GE(b.n_events, a.n_events);
      for (std::uint32_t k = 0; k < a.n_events; ++k) {
        EXPECT_NEAR(b.event_time[k], a.event_time[k] - by, 1e-9) << k;
        EXPECT_EQ(b.mode[k + 1], a.mode[k + 1]) << k;
      }
    };
    same(kBy);
    EXPECT_NEAR(s.switch_time(), plain.switch_time() - (stopping ? kBy : 0.0), 1e-9);
    double lift_now = 0.0;
    ASSERT_TRUE(s.SwingStart(0, t, lift_now, clamped));
    EXPECT_EQ(lift_now, lift);
    ASSERT_TRUE(s.ShiftLanding(t, kBy));
    EXPECT_EQ(s.View().revision, revision + 2);
    same(0.0);
    ASSERT_TRUE(s.ShiftLanding(t, -kBy));
    // Down: no swing under way, and the support is the gait's own length.
    const double t_td = s.schedule().event_time[0];
    at(s, t_td + 0.01);
    EXPECT_EQ(s.LandedAt(t_td + 0.01, landed), !stopping) << "a stand is no support to lengthen";
    EXPECT_EQ(landed, stopping ? 0.0 : t_td);
    EXPECT_FALSE(s.ShiftLanding(t_td + 0.01, -0.001));
    // Over the walk after it the two stay as far apart.
    at(plain, t_td + kBy + 1.0);
    at(s, t_td + 1.0);
    same(kBy);
  }
}

// A day at a time, a thousand times over: the timing stays the walk's own and a
// day costs what a tick does (whole tiles are skipped, not walked through).
TEST(SwingStart, ADayLaterCostsNoMoreThanATick) {
  GaitTable table;
  ContactModeManager s;
  Walking(10.0, table, s);
  const double a = s.switch_time() - 0.13;
  double t_lo = 0.0;
  bool clamped = true;
  const auto t0 = std::chrono::steady_clock::now();
  for (int day = 1; day <= 1000; ++day) {
    const double tile = a + 86400.0 * day;  // 96000 strides of 0.9 s a day
    ASSERT_EQ(s.Advance(tile + 0.40, RegisteredCommand(), PlanarVelocity{}),
              ContactModeError::kNoError);
    ASSERT_TRUE(s.SwingStart(0, tile + 0.40, t_lo, clamped)) << day;
    EXPECT_NEAR(t_lo, tile + 0.37, 1e-6) << day;
    EXPECT_FALSE(clamped);
    ASSERT_GE(s.schedule().n_events, 1U);
    EXPECT_NEAR(s.schedule().event_time[0], tile + 0.52, 1e-6) << day;
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(secs, 2.0);
}

}  // namespace
