// The observed contact's two pieces (contact_gate.hpp), without a controller:
// the force lane's observer (threshold, debounce, freshness) and the gate
// (early contact, the wait for a late one, the settle time, the reset).

#include "integrated_bringup/controllers/locomotion/contact_gate.hpp"

#include <gtest/gtest.h>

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

// One swing of contact B, `ticks` long, the foot in the air and seen so; then
// the planned touch-down tick with the load there (nothing to wait for).
void SwingB(ContactGate& gate, int ticks) {
  for (int k = 0; k < ticks; ++k) {
    static_cast<void>(gate.Step(kA, Seen(kA)));
  }
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
}

// ── The gate ─────────────────────────────────────────────────────────────────

TEST(ContactGate, WithBothOffTheMaskIsThePlansAndNothingElseIsAsked) {
  ContactGate gate;
  gate.Configure(Config(false, false, /*settle=*/3), 2);
  const std::uint32_t plan[] = {kBoth, kA, kA, kA, kBoth, kBoth, kB, kB, kBoth};
  // The observation disagreeing with the plan on every tick.
  for (const std::uint32_t planned : plan) {
    const ContactGateOutput out = gate.Step(planned, Seen(~planned & kBoth));
    EXPECT_EQ(out.mask, planned);
    EXPECT_EQ(out.relatch, 0U);
    EXPECT_EQ(out.free, 0U);
    EXPECT_EQ(out.settle, 0U);
  }
  EXPECT_EQ(gate.EarlyCount(), 0U);
  EXPECT_EQ(gate.LateCount(), 0U);
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

TEST(ContactGate, AnEarlyTouchDownInsideTheWindowClosesTheContactOnThatTick) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  SwingB(gate, 20);
  ASSERT_EQ(gate.ExpectedSwingTicks(), 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  // The next swing: the load comes back on tick 15 = 20 − 5, the window's edge.
  for (int k = 1; k < 15; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(kA)).mask, kA) << k;
  }
  const ContactGateOutput out = gate.Step(kA, Seen(kBoth));
  EXPECT_EQ(out.mask, kBoth);
  EXPECT_EQ(out.relatch, 0U) << "the activation itself latches the anchor";
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kEarly);
  EXPECT_EQ(gate.EarlyCount(), 1U);
  // Held until the plan closes it, whatever the load does; the plan's
  // touch-down then counts the swing's planned length, not the shortened one.
  EXPECT_EQ(gate.Step(kA, Seen(kA)).mask, kBoth);
  for (int k = 17; k <= 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(kBoth)).mask, kBoth);
  }
  const ContactGateOutput down = gate.Step(kBoth, Seen(kBoth));
  EXPECT_EQ(down.mask, kBoth);
  EXPECT_EQ(down.relatch, 0U);
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  EXPECT_EQ(gate.ExpectedSwingTicks(), 20);
  EXPECT_EQ(gate.EarlyCount(), 1U);
}

TEST(ContactGate, ALoadBeforeTheWindowOrWithoutALiftOffIsNotATouchDown) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  // The first swing of a walk: no swing length known yet, no early contact.
  for (int k = 0; k < 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(k < 3 ? kA : kBoth)).mask, kA) << k;
  }
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  ASSERT_EQ(gate.ExpectedSwingTicks(), 20);
  // Before the window (tick 14 of 20, window 5): not taken, and not later
  // either while the load never went away again… it did not lift off at all.
  for (int k = 1; k <= 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(kBoth)).mask, kA) << "never seen unloaded, tick " << k;
  }
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  // Lifted, back under load at tick 10 (outside), still loaded at tick 15: taken there.
  for (int k = 1; k <= 14; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(k < 10 ? kA : kBoth)).mask, kA) << k;
  }
  EXPECT_EQ(gate.Step(kA, Seen(kBoth)).mask, kBoth);
  EXPECT_EQ(gate.EarlyCount(), 1U);
}

TEST(ContactGate, AnObservationThatIsNotValidTakesNoEarlyContact) {
  ContactGate gate;
  gate.Configure(Config(true, false), 2);
  SwingB(gate, 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  for (int k = 1; k <= 20; ++k) {
    // B's verdict is not this tick's: its loaded bit says nothing.
    EXPECT_EQ(gate.Step(kA, Seen(kBoth, /*valid=*/kA)).mask, kA) << k;
  }
  EXPECT_EQ(gate.EarlyCount(), 0U);
}

TEST(ContactGate, APlannedContactWithoutLoadDoesNotPullUntilTheLoadIsSeen) {
  ContactGate gate;
  gate.Configure(Config(false, true), 2);
  SwingB(gate, 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  for (int k = 0; k < 20; ++k) {
    static_cast<void>(gate.Step(kA, Seen(kA)));
  }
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
    for (int k = 0; k < 20; ++k) {
      static_cast<void>(gate.Step(kA, Seen(kA)));
    }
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

TEST(ContactGate, AContactNotSeenAtAllFollowsThePlan) {
  ContactGate gate;
  gate.Configure(Config(true, true, /*settle=*/3), 2);
  const std::uint32_t plan[] = {kBoth, kA, kA, kBoth, kBoth, kA, kA, kBoth, kBoth};
  for (const std::uint32_t planned : plan) {
    const ContactGateOutput out = gate.Step(planned, Seen(0U, /*valid=*/0U));
    EXPECT_EQ(out.mask, planned);
    EXPECT_EQ(out.relatch, 0U);
    EXPECT_EQ(out.free, 0U);
    EXPECT_EQ(out.settle, 0U);
  }
  EXPECT_EQ(gate.TimeoutCount(), 0U);
}

TEST(ContactGate, TheSettleTimeFreesRollAndPitchThenTakesTheAnchorAnew) {
  ContactGate gate;
  gate.Configure(Config(false, true, /*settle=*/3), 2);
  SwingB(gate, 20);
  for (int k = 0; k < 5; ++k) {  // the first touch-down's own settle time runs out
    static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  }
  for (int k = 0; k < 20; ++k) {
    static_cast<void>(gate.Step(kA, Seen(kA)));
  }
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

// A load within the grace time is the planned touch-down: the gains come back
// and the anchor the activation latched stays, then settles like every seen
// touch-down (#1300). Only a later one is anchored anew on the load.
TEST(ContactGate, ALoadWithinTheGraceTimeIsAnOnTimeTouchDown) {
  ContactGateConfig config = Config(false, true, /*settle=*/3);
  config.late_grace_ticks = 2;
  config.late_timeout_ticks = 10;
  ContactGate gate;
  gate.Configure(config, 2);
  SwingB(gate, 20);
  const auto swing = [&gate] {
    for (int k = 0; k < 20; ++k) {
      static_cast<void>(gate.Step(kA, Seen(kA)));
    }
  };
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

TEST(ContactGate, ResetHoldsEveryContactAsPlannedAndForgetsTheSwingLength) {
  ContactGate gate;
  gate.Configure(Config(true, true, /*settle=*/3), 2);
  SwingB(gate, 20);
  static_cast<void>(gate.Step(kBoth, Seen(kBoth)));
  for (int k = 0; k < 20; ++k) {
    static_cast<void>(gate.Step(kA, Seen(kA)));
  }
  ASSERT_EQ(gate.Step(kBoth, Seen(kA)).free, kB);
  ASSERT_EQ(gate.Phase(1), ContactGatePhase::kWaiting);
  gate.Reset();
  EXPECT_EQ(gate.Phase(1), ContactGatePhase::kHeld);
  EXPECT_EQ(gate.ExpectedSwingTicks(), 0);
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
  // And the next swing takes no early contact: the length is not known again.
  for (int k = 0; k < 20; ++k) {
    EXPECT_EQ(gate.Step(kA, Seen(k < 3 ? kA : kBoth)).mask, kA) << k;
  }
}

// ── The observer ─────────────────────────────────────────────────────────────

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
    return observer_->Update({.body = body_.get(), .now_steady_ns = now_});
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
  ContactObservation o = observer_->Update({.body = body_.get(), .now_steady_ns = now_});
  EXPECT_EQ(o.valid, 0b01U);
  EXPECT_EQ(o.loaded, 0b01U);
  // Back: valid at once, loaded only after the confirm ticks again.
  o = Update(100.0, 100.0);
  EXPECT_EQ(o.valid, 0b11U);
  EXPECT_EQ(o.loaded, 0b01U);
  static_cast<void>(Update(100.0, 100.0));
  EXPECT_EQ(Update(100.0, 100.0).loaded, 0b11U);
  // Both samples older than the bound.
  o = observer_->Update({.body = body_.get(), .now_steady_ns = now_ + kMaxAgeNs + 1});
  EXPECT_EQ(o.valid, 0U);
  EXPECT_EQ(o.loaded, 0U);
}

TEST_F(ForceLaneObserver, ALaneThatIsNotTheContactsOrANaNForceIsNoLoad) {
  for (int k = 0; k < 4; ++k) {
    static_cast<void>(Update(100.0, 100.0));
  }
  body_->num_inference_groups = 3;  // not the model's two contacts
  ContactObservation o = observer_->Update({.body = body_.get(), .now_steady_ns = now_});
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
