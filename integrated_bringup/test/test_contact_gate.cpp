// The observed contact's two pieces (contact_gate.hpp), without a controller:
// the force lane's observer (threshold, debounce, freshness) and the gate
// (early contact, the wait for a late one, the settle time, the reset).

#include "integrated_bringup/controllers/locomotion/contact_gate.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>

namespace {

using integrated_bringup::locomotion::ContactGate;
using integrated_bringup::locomotion::ContactGateConfig;
using integrated_bringup::locomotion::ContactGateOutput;
using integrated_bringup::locomotion::ContactGatePhase;
using integrated_bringup::locomotion::ContactObservation;
using integrated_bringup::locomotion::ForceLaneContactObserver;

constexpr std::uint32_t kA = 0b01U;
constexpr std::uint32_t kB = 0b10U;
constexpr std::uint32_t kBoth = 0b11U;

ContactObservation Seen(std::uint32_t loaded, std::uint32_t valid = kBoth) {
  ContactObservation o;
  o.loaded = loaded;
  o.valid = valid;
  return o;
}

ContactGateConfig Config(bool early, bool late, int settle = 0) {
  ContactGateConfig c;
  c.early = early;
  c.late = late;
  c.early_window_ticks = 5;
  c.late_timeout_ticks = 4;
  c.settle_ticks = settle;
  return c;
}

// `ticks` steps of one plan and one observed load, the outputs unread.
void HoldFor(ContactGate& gate, int ticks, std::uint32_t plan, std::uint32_t loaded) {
  for (int k = 0; k < ticks; ++k) {
    static_cast<void>(gate.Step(plan, Seen(loaded)));
  }
}

// One swing of contact B, `ticks` long, the foot in the air and seen so; then
// the planned touch-down tick with the load there (nothing to wait for).
void SwingB(ContactGate& gate, int ticks) {
  HoldFor(gate, ticks, kA, kA);
  HoldFor(gate, 1, kBoth, kBoth);
}

// The gate asks nothing: the plan's mask, nothing freed, relatched or settling.
void ExpectThePlanAlone(const ContactGateOutput& out, std::uint32_t planned) {
  EXPECT_EQ(out.mask, planned);
  EXPECT_EQ(out.relatch, 0U);
  EXPECT_EQ(out.free, 0U);
  EXPECT_EQ(out.settle, 0U);
}

TEST(ContactGate, WithBothOffTheMaskIsThePlansAndNothingElseIsAsked) {
  ContactGate gate;
  gate.Configure(Config(false, false, /*settle=*/3), 2);
  const std::uint32_t plan[] = {kBoth, kA, kA, kA, kBoth, kBoth, kB, kB, kBoth};
  // The observation disagreeing with the plan on every tick.
  for (const std::uint32_t planned : plan) {
    SCOPED_TRACE(planned);
    ExpectThePlanAlone(gate.Step(planned, Seen(~planned & kBoth)), planned);
  }
  EXPECT_EQ(gate.EarlyCount(), 0U);
  EXPECT_EQ(gate.LateCount(), 0U);
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

// One tick of B's swing, the plan closing B `in` ticks from it (0: not shown).
ContactGateOutput SwingTickB(ContactGate& gate, int in, const ContactObservation& obs) {
  gate.SetPlannedTouchDowns({0, in});
  return gate.Step(kA, obs);
}

TEST(ContactGate, AnEarlyTouchDownInsideTheWindowClosesTheContactOnThatTick) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  // A walk's first swing, 20 ticks: the foot lifts, its load is back 10 ticks
  // before the planned touch-down and is taken 5 before it, the window's edge.
  for (int in = 20; in > 5; --in) {
    EXPECT_EQ(SwingTickB(gate, in, Seen(in > 10 ? kA : kBoth)).mask, kA) << in;
  }
  const ContactGateOutput out = SwingTickB(gate, 5, Seen(kBoth));
  EXPECT_EQ(out.mask, kBoth);
  EXPECT_EQ(out.relatch, 0U) << "the activation itself latches the anchor";
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kEarly);
  EXPECT_EQ(gate.EarlyCount(), 1U);
  // Held until the plan closes it, whatever the load does and wherever the
  // plan's touch-down goes.
  EXPECT_EQ(SwingTickB(gate, 4, Seen(kA)).mask, kBoth);
  EXPECT_EQ(SwingTickB(gate, 9, Seen(kBoth)).mask, kBoth);
  EXPECT_EQ(SwingTickB(gate, 0, Seen(kBoth)).mask, kBoth);
  const ContactGateOutput down = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(down.mask, kBoth);
  EXPECT_EQ(down.relatch, 0U);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  EXPECT_EQ(gate.EarlyCount(), 1U);
}

// The window is the followed plan's on every tick: a touch-down the MPC brings
// forward opens it at once, and the swing after a shortened one is judged by
// its own touch-down, not by the short one's length.
TEST(ContactGate, TheWindowFollowsATouchDownThePlanMoves) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  EXPECT_EQ(SwingTickB(gate, 20, Seen(kA)).mask, kA);
  EXPECT_EQ(SwingTickB(gate, 19, Seen(kBoth)).mask, kA);
  EXPECT_EQ(SwingTickB(gate, 3, Seen(kBoth)).mask, kBoth) << "brought forward by 15 ticks";
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  for (int in = 20; in > 5; --in) {
    EXPECT_EQ(SwingTickB(gate, in, Seen(in == 20 ? kA : kBoth)).mask, kA) << in;
  }
  EXPECT_EQ(SwingTickB(gate, 5, Seen(kBoth)).mask, kBoth);
  EXPECT_EQ(gate.EarlyCount(), 2U);
}

TEST(ContactGate, WithoutAPlannedTouchDownOrALiftOffALoadIsNotATouchDown) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  // The plan does not show B's touch-down; A's own is not B's.
  gate.SetPlannedTouchDowns({1, 0});
  for (int k = 0; k < 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(k < 3 ? kA : kBoth)).mask, kA) << k;
  }
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  // A load that never went away: it did not lift off, so no tick takes it.
  for (int in = 20; in > 0; --in) {
    EXPECT_EQ(SwingTickB(gate, in, Seen(kBoth)).mask, kA) << "never seen unloaded, " << in;
  }
  EXPECT_EQ(gate.EarlyCount(), 0U);
}

TEST(ContactGate, AnObservationThatIsNotValidTakesNoEarlyContact) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  EXPECT_EQ(SwingTickB(gate, 20, Seen(kA)).mask, kA);
  for (int in = 19; in > 0; --in) {
    // B's verdict is not this tick's: its loaded bit says nothing.
    EXPECT_EQ(SwingTickB(gate, in, Seen(kBoth, /*valid=*/kA)).mask, kA) << in;
  }
  EXPECT_EQ(gate.EarlyCount(), 0U);
}

TEST(ContactGate, APlannedContactWithoutLoadDoesNotPullUntilTheLoadIsSeen) {
  ContactGate gate;
  gate.Configure(Config(false, true), 2);
  SwingB(gate, 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  HoldFor(gate, 20, kA, kA);
  // The planned touch-down with the foot still in the air.
  for (int k = 0; k < 2; ++k) {
    const ContactGateOutput out = gate.Step(kBoth, Seen(kA));
    EXPECT_EQ(out.mask, kBoth) << "the contact closes as planned";
    EXPECT_EQ(out.free, kB);
    EXPECT_EQ(out.relatch, 0U);
    EXPECT_EQ(gate.Phase(1), ContactGatePhase::kWaiting);
  }
  // The load: the anchor is taken anew, once, and pulls again.
  const ContactGateOutput seen = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(seen.mask, kBoth);
  EXPECT_EQ(seen.relatch, kB);
  EXPECT_EQ(seen.free, 0U);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  const ContactGateOutput after = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(after.relatch, 0U);
  EXPECT_EQ(after.free, 0U);
  EXPECT_EQ(gate.LateCount(), 1U);
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

TEST(ContactGate, TheWaitEndsAtTheTimeoutOrWhenTheObservationGoesAway) {
  for (const bool stale : {false, true}) {
    ContactGate gate;
    gate.Configure(Config(false, true), 2);  // timeout: 4 ticks
    SwingB(gate, 20);
    static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
    HoldFor(gate, 20, kA, kA);
    int free_ticks = 0;
    ContactGateOutput out;
    for (int k = 0; k < 10; ++k) {
      const bool gone = stale && k == 2;
      out = gate.Step(kBoth, Seen(kA, gone ? kA : kBoth));
      if (out.free == 0U) {
        break;
      }
      ++free_ticks;
    }
    EXPECT_EQ(free_ticks, stale ? 2 : 3) << stale;
    EXPECT_EQ(out.mask, kBoth);
    EXPECT_EQ(out.relatch, kB) << "the anchor is taken where the foot is";
    EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
    EXPECT_EQ(gate.TimeoutCount(), 1U);
    EXPECT_EQ(gate.Step(kBoth, Seen(kA)).free, 0U) << "not waited on twice";
  }
}

// The support hold (hold_support).

constexpr int kSupport = 10;  // the plan's double support [ticks]
constexpr double kTickS = 0.002;

ContactGateConfig HoldConfig(bool hold, int hold_max = 30) {
  ContactGateConfig c = Config(false, true);
  c.late_timeout_ticks = 40;
  c.hold_support = hold;
  c.hold_max_ticks = hold_max;
  return c;
}

// A step on time (A swings 20 ticks, loaded on its planned touch-down, the
// support runs kSupport ticks), then B swings 20 ticks; the next Step is B's
// planned touch-down. The planned support is given first.
void OnTimeStepThenSwingB(ContactGate& gate) {
  gate.SetPlannedSupport(kSupport);
  HoldFor(gate, 5, kBoth, kBoth);
  HoldFor(gate, 20, kB, kB);
  HoldFor(gate, kSupport, kBoth, kBoth);
  const ContactGateOutput open = gate.Step(kA, Seen(kA));
  ASSERT_EQ(open.mask, kA) << "an on-time support is not held";
  ASSERT_EQ(open.support_hold, 0U);
  for (int k = 1; k < 20; ++k) {
    static_cast<void>(gate.Step(kA, Seen(kA)));
  }
}

// B lands `late` ticks after its planned touch-down (B waits from that tick):
// tick k counts from the planned touch-down, the plan opening A at kSupport.
// Returns A's mask bit on tick k.
std::uint32_t LateLanding(ContactGate& gate, int late, int k) {
  const std::uint32_t plan = k < kSupport ? kBoth : kB;
  const std::uint32_t loaded = k < late ? kA : kBoth;
  return gate.Step(plan, Seen(loaded)).mask & kA;
}

// A touch-down `d` ticks late: A — opened by
// the plan kSupport ticks after the planned touch-down — stays down until
// kSupport ticks after the real one, then swings.
TEST(ContactGate, ALateTouchDownKeepsTheOtherFootDownForThePlannedSupport) {
  constexpr int kLate = 6;
  ContactGate gate;
  gate.Configure(HoldConfig(true), 2);
  OnTimeStepThenSwingB(gate);
  EXPECT_EQ(gate.SupportTicks(), kSupport);
  for (int k = 0; k < kLate + kSupport; ++k) {
    EXPECT_EQ(LateLanding(gate, kLate, k), kA) << "tick " << k;
    if (k >= kSupport) {
      EXPECT_EQ(gate.Phase(0), ContactGatePhase::kSupportHold) << "tick " << k;
    }
  }
  EXPECT_EQ(LateLanding(gate, kLate, kLate + kSupport), 0U) << "the support has run";
  EXPECT_EQ(gate.Phase(0), ContactGatePhase::kSwing);
  EXPECT_EQ(gate.SupportHoldCount(), 1U);
  EXPECT_EQ(gate.HoldCapCount(), 0U);
  // A reset forgets the support.
  gate.Reset();
  EXPECT_EQ(gate.SupportTicks(), 0);
}

// A wait longer than the support: A, opened by the plan while B still waits,
// stays down through the wait and the support after the landing.
TEST(ContactGate, AContactThePlanOpensWhileAnotherWaitsStaysDown) {
  constexpr int kLate = 15;
  ContactGate gate;
  gate.Configure(HoldConfig(true), 2);
  OnTimeStepThenSwingB(gate);
  for (int k = 0; k < kLate + kSupport; ++k) {
    EXPECT_EQ(LateLanding(gate, kLate, k), kA) << "tick " << k;
  }
  EXPECT_EQ(LateLanding(gate, kLate, kLate + kSupport), 0U);
  EXPECT_EQ(gate.SupportHoldCount(), 1U);
}

// A plan that already lengthened the support opens A when it has run: nothing
// to hold. One that closes A again while it is held (lengthened
// since) takes it back as planned, and its later opening is not held again.
TEST(ContactGate, APlanThatCarriesTheHoldIsNotHeldAgain) {
  constexpr int kLate = 6;
  {
    ContactGate gate;
    gate.Configure(HoldConfig(true), 2);
    OnTimeStepThenSwingB(gate);
    for (int k = 0; k <= kLate + kSupport; ++k) {
      const std::uint32_t plan = k < kLate + kSupport ? kBoth : kB;
      const ContactGateOutput out = gate.Step(plan, Seen(k < kLate ? kA : kBoth));
      EXPECT_EQ(out.support_hold, 0U) << "tick " << k;
      EXPECT_EQ(out.mask & kA, k < kLate + kSupport ? kA : 0U) << "tick " << k;
    }
    EXPECT_EQ(gate.SupportHoldCount(), 0U);
  }
  {
    ContactGate gate;
    gate.Configure(HoldConfig(true), 2);
    OnTimeStepThenSwingB(gate);
    for (int k = 0; k <= kLate + kSupport; ++k) {
      // Opened at kSupport, closed again two ticks later, opened at the held time.
      const bool open = (k >= kSupport && k < kSupport + 2) || k >= kLate + kSupport;
      const ContactGateOutput out = gate.Step(open ? kB : kBoth, Seen(k < kLate ? kA : kBoth));
      EXPECT_EQ(out.mask & kA, k < kLate + kSupport ? kA : 0U) << "tick " << k;
      if (k == kSupport + 2) {
        EXPECT_EQ(gate.Phase(0), ContactGatePhase::kHeld) << "the plan holds it again";
      }
    }
    EXPECT_EQ(gate.SupportHoldCount(), 1U);
  }
}

// A wait past hold_max_ticks (counted once) holds nothing: A opens on the plan.
TEST(ContactGate, AWaitPastTheBoundStopsTheHold) {
  constexpr int kLate = 15;
  ContactGate gate;
  gate.Configure(HoldConfig(true, /*hold_max=*/8), 2);
  OnTimeStepThenSwingB(gate);
  for (int k = 0; k <= kLate + kSupport; ++k) {
    EXPECT_EQ(LateLanding(gate, kLate, k), k < kSupport ? kA : 0U) << "tick " << k;
  }
  EXPECT_EQ(gate.HoldCapCount(), 1U);
  EXPECT_EQ(gate.SupportHoldCount(), 0U);
}

// Off: the plan's schedule, no hold counted.
TEST(ContactGate, WithoutTheSupportHoldTheOtherFootLiftsOnThePlan) {
  constexpr int kLate = 6;
  ContactGate gate;
  gate.Configure(HoldConfig(false), 2);
  OnTimeStepThenSwingB(gate);
  for (int k = 0; k <= kLate + kSupport; ++k) {
    EXPECT_EQ(LateLanding(gate, kLate, k), k < kSupport ? kA : 0U) << "tick " << k;
  }
  EXPECT_EQ(gate.SupportTicks(), 0);
  EXPECT_EQ(gate.SupportHoldCount(), 0U);
}

// The support is asked longer by the wait under way or the
// longest of the last two, whichever is more; within the grace time none, at
// most hold_max_ticks; a reset forgets it.
TEST(ContactGate, TheExtensionIsTheLongestOfTheWaitUnderWayAndTheLastTwo) {
  ContactGateConfig cfg = HoldConfig(true, /*hold_max=*/12);
  cfg.late_grace_ticks = 3;
  ContactGate gate;
  gate.Configure(cfg, 2);
  // The MPC's rule on the gate's facts, in ticks.
  rtc::mpc::SupportStretch rule{.grace_s = 3 * kTickS, .max_s = 12 * kTickS};
  const auto extend = [&gate, &rule] {
    return static_cast<int>(
        std::lround(rtc::mpc::SupportExtension(gate.Facts(kTickS), rule) / kTickS));
  };
  // A step: `foot` swings 20 ticks, then is loaded on its `wait`-th waiting
  // tick (0: on the planned touch-down). Returns the extension after it.
  bool on = true;
  const auto step = [&gate, &on, &extend](std::uint32_t foot, int wait) {
    const std::uint32_t other = kBoth & ~foot;
    const int before = extend();
    for (int k = 0; k < 20; ++k) {
      gate.SetPlannedSupport(kSupport);
      static_cast<void>(gate.Step(other, Seen(other)));
    }
    EXPECT_EQ(extend(), before) << "kept through the swing";
    for (int k = 1; k < wait; ++k) {
      static_cast<void>(gate.Step(kBoth, Seen(other)));
      EXPECT_EQ(extend(), std::max(before, on && k > 3 ? std::min(k, 12) : 0)) << k;
    }
    static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
    const int now = extend();
    HoldFor(gate, 2 * kSupport, kBoth, kBoth);
    return now;
  };
  EXPECT_EQ(extend(), 0);
  EXPECT_EQ(step(kA, 0), 0);
  EXPECT_EQ(step(kB, 3), 0) << "within the grace time";
  EXPECT_EQ(step(kA, 8), 8);
  EXPECT_EQ(step(kB, 5), 8) << "the longer of the last two";
  EXPECT_EQ(step(kA, 0), 5);
  EXPECT_EQ(step(kB, 0), 0);
  EXPECT_EQ(step(kA, 20), 12) << "bounded";
  gate.Reset();
  EXPECT_EQ(extend(), 0);
  // Without the support hold: never.
  on = false;
  ContactGateConfig off = cfg;
  off.hold_support = false;
  gate.Configure(off, 2);
  rule = {};
  EXPECT_EQ(step(kA, 8), 0);
}

// The planned support is the one given, whatever the lengthened
// plan's was; the hold covers only what the plan does not.
TEST(ContactGate, AStretchedPlanIsNotHeldAndAShortOneIsForTheGivenSupport) {
  constexpr int kLate = 6;
  ContactGateConfig cfg = HoldConfig(true);
  for (const int lift : {kLate + kSupport, kSupport}) {
    ContactGate gate;
    gate.Configure(cfg, 2);
    gate.SetPlannedSupport(kSupport);
    OnTimeStepThenSwingB(gate);
    int held = 0;
    for (int k = 0; k <= kLate + kSupport; ++k) {
      gate.SetPlannedSupport(kSupport);
      const ContactGateOutput out = gate.Step(k < lift ? kBoth : kB, Seen(k < kLate ? kA : kBoth));
      EXPECT_EQ(out.mask & kA, k < kLate + kSupport ? kA : 0U) << "tick " << k;
      held += out.support_hold != 0 ? 1 : 0;
    }
    EXPECT_EQ(held, kLate + kSupport - lift);
    EXPECT_EQ(gate.SupportTicks(), kSupport);
  }
}

// What the gate tells the MPC: who waits and how long, and how each of the last
// two touch-downs ended, newest first.
TEST(ContactGate, TheFactsNameTheFootTheWaitAndItsEnd) {
  using rtc::mpc::LandingEnd;
  ContactGateConfig cfg = HoldConfig(true);
  cfg.early = true;
  cfg.early_window_ticks = 5;
  cfg.late_timeout_ticks = 8;
  ContactGate gate;
  gate.Configure(cfg, 2);
  const auto newest = [&gate] { return gate.Facts(kTickS).landings[0]; };
  EXPECT_EQ(newest().end, LandingEnd::kNone);
  HoldFor(gate, 20, kB, kB);
  for (int k = 1; k <= 4; ++k) {
    static_cast<void>(gate.Step(kBoth, Seen(kB)));
    EXPECT_EQ(gate.Facts(kTickS).waiting, kA);
    EXPECT_DOUBLE_EQ(gate.Facts(kTickS).waiting_s, k * kTickS);
  }
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  EXPECT_EQ(gate.Facts(kTickS).waiting, 0U);
  EXPECT_EQ(gate.Facts(kTickS).waiting_s, 0.0);
  EXPECT_EQ(newest().contact, 0U);
  EXPECT_DOUBLE_EQ(newest().wait_s, 5 * kTickS);
  EXPECT_EQ(newest().end, LandingEnd::kLoaded);
  EXPECT_DOUBLE_EQ(newest().since_s, 4 * kTickS) << "from the first tick waited on";
  // B never comes down.
  HoldFor(gate, 20, kBoth, kBoth);
  HoldFor(gate, 20, kA, kA);
  HoldFor(gate, 9, kBoth, kA);
  EXPECT_EQ(newest().contact, 1U);
  EXPECT_DOUBLE_EQ(newest().wait_s, 8 * kTickS);
  EXPECT_EQ(newest().end, LandingEnd::kTimeout);
  EXPECT_EQ(gate.Facts(kTickS).landings[1].end, LandingEnd::kLoaded);
  EXPECT_DOUBLE_EQ(newest().since_s, 8 * kTickS);
  EXPECT_DOUBLE_EQ(gate.Facts(kTickS).landings[1].since_s, 53 * kTickS);
  // A lands before the plan's touch-down.
  HoldFor(gate, 20, kBoth, kBoth);
  HoldFor(gate, 17, kB, kB);
  gate.SetPlannedTouchDowns({3, 0});
  static_cast<void>(gate.Step(kB, Seen(kBoth)));
  EXPECT_EQ(newest().end, LandingEnd::kEarly);
  EXPECT_EQ(newest().wait_s, 0.0);
  gate.Reset();
  EXPECT_EQ(newest().end, LandingEnd::kNone);
}

// A touch-down keeps the support planned on its tick: a later plan's is the
// next touch-down's, of another gait maybe.
TEST(ContactGate, TheHoldRunsForTheSupportPlannedAtTheTouchDown) {
  constexpr int kLate = 6;
  for (const int next : {0, 2, 3 * kSupport}) {
    ContactGate gate;
    gate.Configure(HoldConfig(true), 2);
    OnTimeStepThenSwingB(gate);
    for (int k = 0; k <= kLate + kSupport; ++k) {
      gate.SetPlannedSupport(k > kLate ? next : kSupport);
      EXPECT_EQ(LateLanding(gate, kLate, k), k < kLate + kSupport ? kA : 0U)
          << "tick " << k << ", then " << next;
    }
  }
}

TEST(ContactGate, AContactNotSeenAtAllFollowsThePlan) {
  ContactGate gate;
  gate.Configure(Config(true, true, /*settle=*/3), 2);
  const std::uint32_t plan[] = {kBoth, kA, kA, kBoth, kBoth, kA, kA, kBoth, kBoth};
  for (const std::uint32_t planned : plan) {
    SCOPED_TRACE(planned);
    ExpectThePlanAlone(gate.Step(planned, Seen(0U, /*valid=*/0U)), planned);
  }
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

TEST(ContactGate, TheSettleTimeFreesRollAndPitchThenTakesTheAnchorAnew) {
  ContactGate gate;
  gate.Configure(Config(false, true, /*settle=*/3), 2);
  SwingB(gate, 20);
  HoldFor(gate, 5, kBoth, kBoth);  // the first touch-down's own settle time runs out
  HoldFor(gate, 20, kA, kA);
  EXPECT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  const ContactGateOutput seen = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(seen.relatch, kB);
  EXPECT_EQ(seen.settle, kB);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kSettling);
  for (int k = 0; k < 2; ++k) {
    const ContactGateOutput out = gate.Step(kBoth, Seen(kBoth));
    EXPECT_EQ(out.settle, kB) << k;
    EXPECT_EQ(out.relatch, 0U) << k;
  }
  const ContactGateOutput done = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(done.settle, 0U);
  EXPECT_EQ(done.relatch, kB);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  const ContactGateOutput after = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(after.settle, 0U);
  EXPECT_EQ(after.relatch, 0U);
  // Contact A was never touched by any of it.
  EXPECT_EQ(gate.Phase(0), ContactGatePhase::kHeld);
}

// A load within the grace time is the planned touch-down: the anchor the
// activation latched stays, then settles like every seen touch-down (#1300).
// Only a later one is anchored anew on the load.
TEST(ContactGate, ALoadWithinTheGraceTimeIsAnOnTimeTouchDown) {
  ContactGateConfig config = Config(false, true, /*settle=*/3);
  config.late_grace_ticks = 2;
  config.late_timeout_ticks = 10;
  ContactGate gate;
  gate.Configure(config, 2);
  SwingB(gate, 20);
  const auto swing = [&gate] { HoldFor(gate, 20, kA, kA); };
  // The anchor the touch-down kept frees roll / pitch for the settle time (3
  // ticks with the load's), then is taken anew once.
  const auto settles = [&gate](const ContactGateOutput& first) {
    EXPECT_EQ(first.mask, kBoth);
    EXPECT_EQ(first.relatch | first.free, 0U) << "the activation's anchor stays";
    EXPECT_EQ(first.settle, kB);
    EXPECT_EQ(gate.Phase(1), ContactGatePhase::kSettling);
    const ContactGateOutput mid = gate.Step(kBoth, Seen(kBoth));
    EXPECT_EQ(mid.settle, kB);
    EXPECT_EQ(mid.relatch, 0U);
    const ContactGateOutput done = gate.Step(kBoth, Seen(kBoth));
    EXPECT_EQ(done.settle, 0U);
    EXPECT_EQ(done.relatch, kB);
    EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  };
  // Loaded on the planned tick: nothing to wait for; it settles.
  swing();
  ContactGateOutput out = gate.Step(kBoth, Seen(kBoth));
  settles(out);
  // Loaded on the second tick (inside the grace time): the wait ends, the
  // anchor stays and settles.
  swing();
  EXPECT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  out = gate.Step(kBoth, Seen(kBoth));
  settles(out);
  EXPECT_EQ(gate.LateCount(), 0U);
  // Loaded on the third tick: late.
  swing();
  EXPECT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  EXPECT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  out = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(out.relatch, kB);
  EXPECT_EQ(out.settle, kB);
  EXPECT_EQ(out.free, 0U);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kSettling);
  EXPECT_EQ(gate.LateCount(), 1U);
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

TEST(ContactGate, ResetHoldsEveryContactAsPlannedAndForgetsThePlannedTouchDowns) {
  ContactGate gate;
  gate.Configure(Config(true, true, /*settle=*/3), 2);
  SwingB(gate, 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  HoldFor(gate, 20, kA, kA);
  ASSERT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  ASSERT_EQ(gate.Phase(1), ContactGatePhase::kWaiting);
  gate.SetPlannedTouchDowns({0, 1});
  gate.Reset();
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  // A new configuration starts its counts over; a reset does not.
  ASSERT_EQ(gate.Step(kBoth, Seen(kBoth)).mask, kBoth);
  gate.Configure(Config(true, true, /*settle=*/3), 2);
  EXPECT_EQ(gate.EarlyCount(), 0U);
  EXPECT_EQ(gate.LateCount(), 0U);
  EXPECT_EQ(gate.TimeoutCount(), 0U);
  // Both planned and not loaded: nothing is waited on (no swing came before).
  const ContactGateOutput out = gate.Step(kBoth, Seen(kA));
  EXPECT_EQ(out.mask, kBoth);
  EXPECT_EQ(out.free, 0U);
  EXPECT_EQ(out.relatch, 0U);
  EXPECT_EQ(out.settle, 0U);
  // And the next swing takes no early contact: no touch-down was given since.
  for (int k = 0; k < 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(k < 3 ? kA : kBoth)).mask, kA) << k;
  }
}

// The observer.

class ForceLaneObserver : public ::testing::Test {
 protected:
  static constexpr int kStride = 7;
  static constexpr std::int64_t kMaxAgeNs = 10'000'000;

  ForceLaneObserver() : body_(std::make_unique<rtc::DeviceState>()) {
    ForceLaneContactObserver::Config c;
    c.contacts = 2;
    c.stride = kStride;
    c.threshold_n = 20.0;
    c.confirm_ticks = 3;
    c.max_age_ns = kMaxAgeNs;
    observer_ = std::make_unique<ForceLaneContactObserver>(c);
    body_->num_inference_groups = 2;
  }

  // The floor pushing the foot up with `fz` [N]: the lane holds foot-on-floor.
  ContactObservation Update(double fz_a, double fz_b) {
    now_ += 2'000'000;
    const double fz[] = {fz_a, fz_b};
    for (std::size_t c = 0; c < 2; ++c) {
      body_->inference_data[c * kStride + 3] = static_cast<float>(-fz[c]);
      body_->inference_enable[c] = true;
      body_->inference_recv_steady_ns[c] = now_;
    }
    return Observe(now_);
  }

  // The observer on the lane as it stands, at `now_ns`.
  ContactObservation Observe(std::int64_t now_ns) {
    return observer_->Update({.body = body_.get(), .now_steady_ns = now_ns});
  }

  std::unique_ptr<rtc::DeviceState> body_;
  std::unique_ptr<ForceLaneContactObserver> observer_;
  std::int64_t now_{1'000'000'000};
};

TEST_F(ForceLaneObserver, AVerdictChangesAfterTheConfirmTicksInARow) {
  EXPECT_EQ(Update(100.0, 0.0).loaded, 0U);
  EXPECT_EQ(Update(100.0, 0.0).loaded, 0U);
  const ContactObservation on = Update(100.0, 0.0);
  EXPECT_EQ(on.loaded, 0b01U);
  EXPECT_EQ(on.valid, 0b11U);
  // A dip shorter than the confirm time changes nothing, in either direction.
  EXPECT_EQ(Update(5.0, 100.0).loaded, 0b01U);
  EXPECT_EQ(Update(5.0, 100.0).loaded, 0b01U);
  EXPECT_EQ(Update(100.0, 0.0).loaded, 0b01U);
  EXPECT_EQ(Update(5.0, 100.0).loaded, 0b01U);
  EXPECT_EQ(Update(5.0, 100.0).loaded, 0b01U);
  EXPECT_EQ(Update(5.0, 100.0).loaded, 0b10U);
  // At the threshold is not above it.
  for (int k = 0; k < 5; ++k) {
    EXPECT_EQ(Update(20.0, 100.0).loaded, 0b10U);
  }
}

TEST_F(ForceLaneObserver, AStaleOrDisabledGroupHasNoVerdictAndStartsOver) {
  for (int k = 0; k < 3; ++k) {
    static_cast<void>(Update(100.0, 100.0));
  }
  ASSERT_EQ(Update(100.0, 100.0).loaded, 0b11U);
  // Contact B's flag drops for a tick.
  now_ += 2'000'000;
  body_->inference_recv_steady_ns[0] = now_;
  body_->inference_recv_steady_ns[1] = now_;
  body_->inference_enable[1] = false;
  ContactObservation o = Observe(now_);
  EXPECT_EQ(o.valid, 0b01U);
  EXPECT_EQ(o.loaded, 0b01U);
  // Back: valid at once, loaded only after the confirm ticks again.
  o = Update(100.0, 100.0);
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.loaded, 0b01U);
  static_cast<void>(Update(100.0, 100.0));
  EXPECT_EQ(Update(100.0, 100.0).loaded, 0b11U);
  // Both samples older than the bound.
  o = Observe(now_ + kMaxAgeNs + 1);
  EXPECT_EQ(o.valid, 0U);
  EXPECT_EQ(o.loaded, 0U);
}

TEST_F(ForceLaneObserver, ALaneThatIsNotTheContactsOrANaNForceIsNoLoad) {
  for (int k = 0; k < 4; ++k) {
    static_cast<void>(Update(100.0, 100.0));
  }
  body_->num_inference_groups = 3;  // not the model's two contacts
  ContactObservation o = Observe(now_);
  EXPECT_EQ(o.valid, 0U);
  EXPECT_EQ(o.loaded, 0U);
  body_->num_inference_groups = 2;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int k = 0; k < 4; ++k) {
    o = Update(nan, 100.0);
  }
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.loaded, 0b10U);
  observer_->Reset();
  EXPECT_EQ(Update(100.0, 100.0).loaded, 0U);
}

}  // namespace
