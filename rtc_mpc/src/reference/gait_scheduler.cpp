#include "rtc_mpc/reference/gait_scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace rtc::mpc {
namespace {

// [s] How far after its touch-down a stretched support's pause starts: past
// the rounding of the touch-down's own time, short of any phase.
constexpr double kPauseAfter = kEventSnap;

// [s] Two touch-down times this close are one touch-down (the tiling's
// rounding over its shifts, far under any phase).
constexpr double kSameLanding = 1e-6;

// The gait's own time at `t` with a pause of `pause` that ends at `end`: it
// stands at `end` through the pause, and before it runs `pause` ahead (the
// tiling is kept where it is after the pause).
[[nodiscard]] double PausedTime(double t, double pause, double end) noexcept {
  return pause > 0.0 && t < end ? std::min(t + pause, end) : t;
}

// First tile index worth visiting for time x on a gait anchored at `anchor`:
// one tile early so every phase start ≤ x is seen, never before the anchor.
[[nodiscard]] std::int64_t FirstTile(double anchor, double period, double x) noexcept {
  const double k = std::floor((x - anchor) / period) - 1.0;
  return k > 0.0 ? static_cast<std::int64_t>(k) : 0;
}

// The phase a switched-to gait took over at, with its exact start (t_s): the
// anchor is t_s − switching_time[phase], and recomputing t_s from it rounds
// to either side.
//
// And a shortened swing: from phase `cut_phase` of tile `cut_tile` on, every
// start is `cut` earlier than the anchor gives (0 = none). By index, so a
// shift of the tiling leaves it where it is.
struct EntryStart {
  bool taken{false};
  std::size_t phase{0};
  double start{0.0};
  double cut{0.0};
  std::int64_t cut_tile{0};
  std::size_t cut_phase{0};
};

[[nodiscard]] double PhaseStart(const GaitTemplate& g, double anchor, std::int64_t k, std::size_t j,
                                const EntryStart* entry = nullptr) noexcept {
  if (entry != nullptr && entry->taken && k == 0 && j == entry->phase) {
    return entry->start;
  }
  const double start = anchor + static_cast<double>(k) * g.period + g.switching_time[j];
  if (entry != nullptr && entry->cut > 0.0 &&
      (k > entry->cut_tile || (k == entry->cut_tile && j >= entry->cut_phase))) {
    return start - entry->cut;
  }
  return start;
}

// Mode of gait `g` (anchored at `anchor`) at time `x ≥ anchor`.
[[nodiscard]] std::uint32_t GaitModeAt(const GaitTemplate& g, double anchor, double x,
                                       const EntryStart* entry = nullptr) noexcept {
  std::uint32_t mode = g.mode[0];
  for (std::int64_t k = FirstTile(anchor, g.period, x);; ++k) {
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      if (PhaseStart(g, anchor, k, j, entry) > x) {
        return mode;
      }
      mode = g.mode[j];
    }
  }
}

// Appends the mode changes of the window being built; merges equal modes.
struct EventWriter {
  ContactSchedule& out;
  bool overflow{false};

  void Push(double t, std::uint32_t mode) noexcept {
    if (mode == out.mode[out.n_events]) {
      return;
    }
    if (out.n_events >= kMaxScheduleEvents) {
      overflow = true;
      return;
    }
    out.event_time[out.n_events] = t;
    ++out.n_events;
    out.mode[out.n_events] = mode;
  }
};

// Phase starts of `g` strictly inside (from, to), pushed in order.
void TileEvents(const GaitTemplate& g, double anchor, double from, double to, EventWriter& w,
                const EntryStart* entry = nullptr) noexcept {
  for (std::int64_t k = FirstTile(anchor, g.period, from);; ++k) {
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor, k, j, entry);
      if (start >= to) {
        return;
      }
      if (start > from) {
        w.Push(start, g.mode[j]);
      }
    }
  }
}

// Phase starts of `g` after phase `entry` of tile 0 (by index, not by time),
// below `to`, pushed in order: the gait entered at that phase's start, whose
// time is the switch time only up to rounding.
void TileEventsAfterEntry(const GaitTemplate& g, double anchor, std::size_t entry, double to,
                          EventWriter& w) noexcept {
  for (std::int64_t k = 0;; ++k) {
    for (std::size_t j = k == 0 ? entry + 1 : 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor, k, j);
      if (start >= to) {
        return;
      }
      w.Push(start, g.mode[j]);
    }
  }
}

[[nodiscard]] bool SingleMode(const GaitTemplate& g) noexcept {
  for (std::size_t j = 1; j < g.n_phases; ++j) {
    if (g.mode[j] != g.mode[0]) {
      return false;
    }
  }
  return true;
}

[[nodiscard]] std::uint32_t ModeBefore(const GaitTemplate& g, std::size_t j) noexcept {
  return g.mode[j == 0 ? g.n_phases - 1 : j - 1];
}

// The phase of `next` that starts at the switch: a full-support phase entered
// from `before` (the stride carries on — the foot that was in swing lands, the
// other lifts next), else its first full-support phase entered from a
// non-full one, else phase 0 (a single-mode gait, or one without full support).
[[nodiscard]] std::size_t EntryPhase(const GaitTemplate& next, std::uint32_t before) noexcept {
  if (SingleMode(next)) {
    return 0;
  }
  const std::uint32_t u = ModeUnion(next);
  for (std::size_t j = 0; j < next.n_phases; ++j) {
    if (next.mode[j] == u && ModeBefore(next, j) != u && ModeBefore(next, j) == before) {
      return j;
    }
  }
  for (std::size_t j = 0; j < next.n_phases; ++j) {
    if (next.mode[j] == u && ModeBefore(next, j) != u) {
      return j;
    }
  }
  return 0;
}

}  // namespace

GaitSchedulerError GaitScheduler::Init(const GaitTable& table, double horizon_s) noexcept {
  if (ValidateGaitTable(table) != GaitTableError::kNoError) {
    return GaitSchedulerError::kInvalidTable;
  }
  if (!std::isfinite(horizon_s) || horizon_s <= 0.0) {
    return GaitSchedulerError::kInvalidHorizon;
  }
  const double window = horizon_s + table.switch_lead;
  // Interior intervals are ≥ MinPhase except the one a single-mode switch cuts,
  // plus the window's cut first interval: n_events ≤ window / min_phase + 2.
  const double bound = std::ceil(window / MinPhase(table) - 1e-9) + 2.0;
  if (bound > static_cast<double>(kMaxScheduleEvents)) {
    return GaitSchedulerError::kCapacity;
  }
  table_ = table;
  horizon_ = horizon_s;
  // schedule_id and epoch keep counting across Init: an id never names two contents.
  const std::uint64_t id = schedule_.schedule_id;
  schedule_ = ContactSchedule{};
  schedule_.schedule_id = id;
  schedule_.epoch = epoch_;
  current_ = target_ = 0;
  pending_ = anchored_ = entry_taken_ = entry_landing_ = false;
  step_ = false;
  ForgetStretch();
  last_t_ = 0.0;
  requested_gait_.store(-1, std::memory_order_release);
  reset_requested_.store(false, std::memory_order_release);
  policy_enabled_.store(true, std::memory_order_release);
  initialized_ = true;
  return GaitSchedulerError::kNoError;
}

void GaitScheduler::RequestGait(std::uint32_t index) noexcept {
  policy_enabled_.store(false, std::memory_order_release);
  requested_gait_.store(static_cast<std::int64_t>(index), std::memory_order_release);
}

void GaitScheduler::SetPolicyEnabled(bool enabled) noexcept {
  policy_enabled_.store(enabled, std::memory_order_release);
}

void GaitScheduler::RequestReset() noexcept {
  reset_requested_.store(true, std::memory_order_release);
}

double GaitScheduler::GaitTime(double t) const noexcept {
  return PausedTime(t, pause_, pause_end_);
}

double GaitScheduler::WallTime(double x) const noexcept {
  return pause_ > 0.0 && x <= pause_end_ ? x - pause_ : x;
}

void GaitScheduler::ForgetStretch() noexcept {
  pause_ = pause_end_ = 0.0;
  stretch_landing_ = stretch_total_ = 0.0;
  cut_ = 0.0;
  moved_ = false;
}

double GaitScheduler::SwitchTime(double t_r) const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const EntryStart* const entry = &taken;
  const GaitTemplate& g = table_.gaits[current_];
  const double earliest = GaitTime(t_r + table_.switch_lead);
  const double limit = GaitTime(WindowEnd(t_r));
  const std::uint32_t full = ModeUnion(g);
  if (SingleMode(g)) {
    return earliest;
  }
  for (std::int64_t k = FirstTile(anchor_, g.period, earliest);; ++k) {
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor_, k, j, entry);
      if (start >= limit) {
        return limit;
      }
      const std::uint32_t before = ModeBefore(g, j);
      if (start >= earliest && g.mode[j] == full && before != full) {
        return start;
      }
    }
  }
}

void GaitScheduler::Commit(std::uint32_t gait, double t) noexcept {
  if (!pending_) {
    if (gait == current_) {
      return;
    }
    t_switch_ = SwitchTime(t);
    target_ = gait;
    pending_ = true;
  } else {
    if (gait == target_) {
      return;
    }
    if (gait == current_) {
      pending_ = false;  // back to the running gait: cancel
    } else {
      target_ = gait;  // last request wins, t_s stays
    }
  }
  ++epoch_;
  last_commit_ = t;
  if (pending_) {
    entry_phase_ = EntryPhaseOfTarget();
    next_anchor_ = t_switch_ - table_.gaits[target_].switching_time[entry_phase_];
    CompleteIfDue(t);  // a single-mode gait with zero lead switches at once
  }
}

void GaitScheduler::ShiftClock(double delay_s) noexcept {
  if (!anchored_ || !std::isfinite(delay_s) || delay_s <= 0.0) {
    return;
  }
  if (last_t_ >= pause_end_) {
    pause_ = 0.0;  // it has run: nothing to come is before it
  }
  pause_end_ += delay_s;
  ShiftTiling(delay_s);
  if (step_) {
    if (step_lift_ > last_t_ + kEventSnap) {
      step_lift_ += delay_s;  // still to come
    }
    step_land_ += delay_s;
  }
}

double GaitScheduler::BeforeSwitch() const noexcept {
  return moved_ ? t_switch_ - kEventSnap
                : std::nextafter(t_switch_, -std::numeric_limits<double>::infinity());
}

void GaitScheduler::ShiftTiling(double delay_s) noexcept {
  moved_ = true;
  anchor_ += delay_s;
  since_ += delay_s;
  if (entry_taken_) {
    taken_start_ += delay_s;
  }
  if (pending_) {
    t_switch_ += delay_s;
    next_anchor_ += delay_s;
  }
  stretch_landing_ += delay_s;
}

bool GaitScheduler::LandingUnder(double x, double& landing) const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const EntryStart* const entry = &taken;
  const GaitTemplate& g = table_.gaits[current_];
  const std::uint32_t full = ModeUnion(g);
  if (SingleMode(g) || GaitModeAt(g, anchor_, x, entry) != full) {
    return false;
  }
  bool found = false;
  for (std::int64_t k = FirstTile(anchor_, g.period, x);; ++k) {
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor_, k, j, entry);
      if (start > x) {
        return found;
      }
      if (g.mode[j] != full || start < since_ - kEventSnap) {
        continue;
      }
      // The phase the gait took over in follows the previous gait's mode, or
      // nothing at all (the first anchoring); any other one the table's.
      const bool first = start <= since_ + kEventSnap;
      if (first ? entry_landing_ : ModeBefore(g, j) != full) {
        landing = start;
        found = true;
      } else if (first) {
        found = false;
      }
    }
  }
}

double GaitScheduler::StretchSupport(double t, double total_s) noexcept {
  if (!anchored_ || !std::isfinite(t) || !std::isfinite(total_s) || total_s <= 0.0 || t < last_t_ ||
      step_) {
    return 0.0;
  }
  FoldCutIfPassed(t);
  CompleteIfDue(t);
  const double now = GaitTime(t);
  double landing = 0.0;
  if (!LandingUnder(now + kEventSnap, landing)) {
    // The next touch-down into full support that a lift-off follows.
    if (!Build(t, scratch_)) {
      return 0.0;
    }
    bool found = false;
    for (std::uint32_t i = 0; i + 1 < scratch_.n_events && !found; ++i) {
      const double x = GaitTime(scratch_.event_time[i]);
      const bool next = pending_ && x >= t_switch_ - kEventSnap;
      const std::uint32_t full = ModeUnion(table_.gaits[next ? target_ : current_]);
      if (scratch_.mode[i + 1] == full && scratch_.mode[i] != full) {
        landing = x;
        found = true;
      }
    }
    if (!found) {
      return 0.0;
    }
  } else if (pending_ && t_switch_ <= now + kEventSnap) {
    return 0.0;  // the switch is due an ulp from now: the next Advance completes it
  }
  const bool same = stretch_total_ > 0.0 && std::fabs(landing - stretch_landing_) <= kSameLanding;
  const double add = same ? total_s - stretch_total_ : total_s;
  if (add <= kEventSnap) {
    return 0.0;
  }
  if (same && pause_ > 0.0 && t < pause_end_) {
    pause_ += add;  // still ahead, or under way: it runs on
    pause_end_ += add;
  } else {
    pause_ = add;
    pause_end_ = std::max(landing, now) + kPauseAfter + add;
  }
  stretch_landing_ = landing;
  stretch_total_ = total_s;
  ShiftTiling(add);
  return add;
}

void GaitScheduler::FoldCutIfPassed(double t) noexcept {
  if (!(cut_ > 0.0)) {
    return;
  }
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const double landing = PhaseStart(table_.gaits[current_], anchor_, cut_tile_, cut_phase_, &taken);
  // Strictly behind: until then the swing under way reads its lift-off from
  // the anchor as it is.
  if (GaitTime(t) > landing + kEventSnap) {
    // Every event still to come is at or after that touch-down: the same
    // times, written without the cut. (The switch, its target's anchor and
    // the pause are already in these times.)
    anchor_ -= cut_;
    since_ -= cut_;
    if (entry_taken_) {
      taken_start_ -= cut_;
    }
    cut_ = 0.0;
  }
}

bool GaitScheduler::NextSwingAfter(double x, NextSwing& out, std::int64_t& tile,
                                   std::size_t& phase) const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const GaitTemplate& g = table_.gaits[current_];
  const std::uint32_t full = ModeUnion(g);
  bool lifted = false;
  std::uint32_t bit = 0;
  // A lift-off and its touch-down are within two strides of x.
  const std::int64_t k0 = FirstTile(anchor_, g.period, x);
  for (std::int64_t k = k0; k <= k0 + 4; ++k) {
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor_, k, j, &taken);
      if (start <= x) {
        continue;
      }
      if (!lifted) {
        const std::uint32_t off = ModeBefore(g, j) & ~g.mode[j];
        if (off == 0) {
          continue;
        }
        if ((off & (off - 1U)) != 0) {
          return false;  // more than one contact lifts
        }
        bit = off;
        out.lift_off = start;
        lifted = true;
      } else if ((g.mode[j] & bit) != 0) {
        out.touch_down = start;
        out.contact = 0;
        while ((bit >> out.contact) != 1U) {
          ++out.contact;
        }
        out.full_support = GaitModeAt(g, anchor_, x, &taken) == full;
        tile = k;
        phase = j;
        return true;
      }
    }
  }
  return false;
}

bool GaitScheduler::FindNextSwing(double t, NextSwing& out) const noexcept {
  if (!anchored_ || !std::isfinite(t) || pending_ || SingleMode(table_.gaits[current_])) {
    return false;
  }
  NextSwing r;
  std::int64_t tile = 0;
  std::size_t phase = 0;
  if (!NextSwingAfter(GaitTime(t) + kEventSnap, r, tile, phase)) {
    return false;
  }
  r.lift_off = WallTime(r.lift_off);
  r.touch_down = WallTime(r.touch_down);
  out = r;
  return true;
}

double GaitScheduler::ShortenNextSwing(double t, double cut_s, double lead_s,
                                       double min_swing_s) noexcept {
  if (!anchored_ || !std::isfinite(t) || !std::isfinite(cut_s) || !std::isfinite(lead_s) ||
      !std::isfinite(min_swing_s) || cut_s <= 0.0 || t < last_t_) {
    return 0.0;
  }
  FoldCutIfPassed(t);
  CompleteIfDue(t);
  if (cut_ > 0.0 || pending_ || SingleMode(table_.gaits[current_])) {
    return 0.0;
  }
  const double now = GaitTime(t);
  NextSwing swing;
  std::int64_t tile = 0;
  std::size_t phase = 0;
  if (!NextSwingAfter(now + kEventSnap, swing, tile, phase)) {
    return 0.0;
  }
  if (pause_ > 0.0 && pause_end_ > swing.lift_off) {
    return 0.0;  // the stretched support's pause would end up inside the swing
  }
  {
    // The touch-down's phase must be the one right after the lift-off's: a
    // swing over several phases (a flight in it) would have an event of its
    // own passed over, or a phase cut under the table's shortest.
    const GaitTemplate& g = table_.gaits[current_];
    const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
    const std::int64_t k = phase > 0 ? tile : tile - 1;
    const std::size_t j = phase > 0 ? phase - 1 : g.n_phases - 1;
    if (std::abs(PhaseStart(g, anchor_, k, j, &taken) - swing.lift_off) > kEventSnap) {
      return 0.0;
    }
  }
  const double cut = std::min(cut_s, swing.touch_down - swing.lift_off - min_swing_s);
  if (cut <= kEventSnap || WallTime(swing.lift_off) - t < lead_s - kEventSnap) {
    return 0.0;
  }
  cut_ = cut;
  cut_tile_ = tile;
  cut_phase_ = phase;
  moved_ = true;  // a switch set on a shortened event is rounded apart from it
  return cut;
}

bool GaitScheduler::RequestStep(double t, std::uint32_t contact, double lead_s,
                                double swing_s) noexcept {
  if (!anchored_ || !std::isfinite(t) || !std::isfinite(lead_s) || !std::isfinite(swing_s) ||
      lead_s < 0.0 || !(swing_s > kEventSnap) || t < last_t_ || contact >= table_.n_contacts) {
    return false;
  }
  FoldCutIfPassed(t);
  CompleteIfDue(t);
  if (step_ || pending_ || requested_gait_.load(std::memory_order_acquire) >= 0) {
    return false;
  }
  const GaitTemplate& g = table_.gaits[current_];
  const std::uint32_t bit = 1U << contact;
  if (!SingleMode(g) || (g.mode[0] & bit) == 0 || (g.mode[0] & ~bit) == 0) {
    return false;
  }
  step_ = true;
  step_bit_ = bit;
  step_lift_ = t + lead_s;
  step_land_ = step_lift_ + swing_s;
  ++epoch_;
  return true;
}

void GaitScheduler::DropStep() noexcept {
  if (step_) {
    step_ = false;
    ++epoch_;
  }
}

bool GaitScheduler::PendingStep(StepInfo& out) const noexcept {
  if (!step_) {
    return false;
  }
  out.contact = 0;
  while ((step_bit_ >> out.contact) != 1U) {
    ++out.contact;
  }
  out.lift_off = step_lift_;
  out.touch_down = step_land_;
  return true;
}

void GaitScheduler::CompleteIfDue(double t) noexcept {
  if (pending_ && t_switch_ <= GaitTime(t)) {
    const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
    entry_landing_ = GaitModeAt(table_.gaits[current_], anchor_, BeforeSwitch(), &taken) !=
                     ModeUnion(table_.gaits[target_]);
    cut_ = 0.0;  // the target's tiling has no such phase
    anchor_ = next_anchor_;
    since_ = t_switch_;
    current_ = target_;
    pending_ = false;
    entry_taken_ = true;  // the running gait's entry phase starts at t_s exactly
    taken_phase_ = entry_phase_;
    taken_start_ = t_switch_;
  }
}

bool GaitScheduler::PhaseInfo(GaitPhaseInfo& out) const noexcept {
  if (!anchored_) {
    return false;
  }
  const GaitTemplate& run = table_.gaits[current_];
  out.anchor = anchor_;
  out.period = run.period;
  out.pending = pending_;
  out.single_mode = SingleMode(run);
  out.t_switch = pending_ ? WallTime(t_switch_) : 0.0;
  out.next_anchor = pending_ ? next_anchor_ : 0.0;
  out.next_period = pending_ ? table_.gaits[target_].period : 0.0;
  out.next_single_mode = pending_ && SingleMode(table_.gaits[target_]);
  out.pause = pause_;
  out.pause_end = pause_ > 0.0 ? pause_end_ : 0.0;
  out.cut = cut_;
  if (cut_ > 0.0) {
    const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
    out.cut_start = PhaseStart(run, anchor_, cut_tile_, cut_phase_, &taken);
  } else {
    out.cut_start = 0.0;
  }
  return true;
}

bool SingleModeAt(const GaitPhaseInfo& info, double t) noexcept {
  return (info.pending && t >= info.t_switch) ? info.next_single_mode : info.single_mode;
}

double GaitPhase(const GaitPhaseInfo& info, double t) noexcept {
  const bool next = info.pending && t >= info.t_switch;
  const double anchor = next ? info.next_anchor : info.anchor;
  const double period = next ? info.next_period : info.period;
  if (!(period > 0.0) || !std::isfinite(t)) {
    return 0.0;
  }
  t = PausedTime(t, info.pause, info.pause_end);
  if (!next && info.cut > 0.0 && t >= info.cut_start - kEventSnap) {
    t += info.cut;  // on the anchor's own tiling
  }
  const double k = std::floor((t - anchor) / period);
  double r = t - anchor - k * period;  // the tile's residue, no accumulated sums
  if (r < 0.0) {
    r += period;
  } else if (r >= period) {
    r -= period;
  }
  const double phi = r / period;
  return (phi >= 0.0 && phi < 1.0) ? phi : 0.0;
}

bool GaitScheduler::SwingStart(std::size_t contact, double t, double& t_lo,
                               bool& clamped) const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const EntryStart* const entry = &taken;
  if (!anchored_ || !std::isfinite(t) || contact >= table_.n_contacts) {
    return false;
  }
  const std::uint32_t bit = 1U << contact;
  if (step_ && bit == step_bit_ && step_lift_ <= t + kEventSnap) {
    t_lo = step_lift_;
    clamped = false;
    return true;
  }
  t = GaitTime(t);
  const GaitTemplate& g = table_.gaits[current_];
  if ((GaitModeAt(g, anchor_, t, entry) & bit) != 0) {
    return false;
  }
  double start_of_swing = since_;
  bool at_floor = true;  // off at `since` and never on → off after it
  // The swing under way began at the last on → off edge of this bit, which
  // lies within one stride of t when the template has one: start one tile
  // before t (never before the take-over) — O(1), not O(time since it).
  const std::int64_t k_t = FirstTile(anchor_, g.period, t);
  const std::int64_t k_since = FirstTile(anchor_, g.period, since_);
  for (std::int64_t k = k_t > k_since ? k_t : k_since;; ++k) {
    bool past = false;
    for (std::size_t j = 0; j < g.n_phases; ++j) {
      const double start = PhaseStart(g, anchor_, k, j, entry);
      if (start > t) {
        past = true;
        break;
      }
      if (start <= since_) {
        continue;  // the running gait's tiling before it took over is fiction
      }
      if ((g.mode[j] & bit) == 0 && (ModeBefore(g, j) & bit) != 0) {
        start_of_swing = start;
        at_floor = false;
      }
    }
    if (past) {
      break;
    }
  }
  t_lo = WallTime(start_of_swing);
  clamped = at_floor;
  return true;
}

std::size_t GaitScheduler::EntryPhaseOfTarget() const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const EntryStart* const entry = &taken;
  const GaitTemplate& run = table_.gaits[current_];
  const std::uint32_t before = GaitModeAt(run, anchor_, BeforeSwitch(), entry);
  return EntryPhase(table_.gaits[target_], before);
}

bool GaitScheduler::Build(double t, ContactSchedule& out) const noexcept {
  const EntryStart taken{entry_taken_, taken_phase_, taken_start_, cut_, cut_tile_, cut_phase_};
  const EntryStart* const entry = &taken;
  out = ContactSchedule{};
  out.t0 = t;
  out.t_end = WindowEnd(t);
  out.n_contacts = table_.n_contacts;
  out.epoch = epoch_;
  const GaitTemplate& run = table_.gaits[current_];
  const double from = GaitTime(t);
  const double to = GaitTime(out.t_end);
  out.mode[0] = GaitModeAt(run, anchor_, from, entry);
  EventWriter w{out};
  const bool switching = pending_ && t_switch_ < to;
  // Moved, the switch and the event it was set to are rounded apart: that
  // event is the switch's, not one of its own an ulp before it.
  TileEvents(run, anchor_, from, switching ? t_switch_ - (moved_ ? kEventSnap : 0.0) : to, w,
             entry);
  if (switching) {
    // The entry phase starts at t_s: its mode, then the phases after it by
    // index — by time, their starts computed from the anchor can round to
    // either side of t_s and leave an interval of a few ulp around it.
    const GaitTemplate& next = table_.gaits[target_];
    w.Push(t_switch_, next.mode[entry_phase_]);
    TileEventsAfterEntry(next, next_anchor_, entry_phase_, to, w);
  }
  if (pause_ > 0.0) {
    for (std::uint32_t i = 0; i < out.n_events; ++i) {
      out.event_time[i] = WallTime(out.event_time[i]);
    }
  }
  // The step under way: the gait has one mode and no switch is pending, so
  // the window above is that mode with no event.
  if (step_ && out.n_events == 0) {
    const std::uint32_t all = out.mode[0];
    const std::uint32_t swing = all & ~step_bit_;
    if (step_lift_ <= t + kEventSnap) {
      out.mode[0] = swing;
    } else if (step_lift_ < out.t_end) {
      w.Push(step_lift_, swing);
    }
    if (step_land_ < out.t_end) {
      w.Push(step_land_, all);
    }
  }
  return !w.overflow;
}

GaitSchedulerError GaitScheduler::Advance(double t, const FilteredCommand& cmd,
                                          const PlanarVelocity& measured) noexcept {
  if (!initialized_) {
    return GaitSchedulerError::kNotInitialised;
  }
  if (!std::isfinite(t)) {
    return GaitSchedulerError::kNonFiniteTime;
  }
  if (anchored_ && t < last_t_) {
    return GaitSchedulerError::kTimeWentBack;
  }
  const bool reset = reset_requested_.exchange(false, std::memory_order_acq_rel);
  if (!anchored_ || reset) {
    anchor_ = t;
    since_ = t;
    current_ = target_ = 0;
    pending_ = false;
    entry_taken_ = false;
    entry_landing_ = false;
    ForgetStretch();
    last_commit_ = t;
    ++epoch_;
    step_ = false;
    anchored_ = true;
  }
  if (step_ && step_land_ <= t + kEventSnap) {
    step_ = false;  // landed
  }
  FoldCutIfPassed(t);
  CompleteIfDue(t);

  // A step under way holds every commit: a request stays latched.
  const std::int64_t req = step_ ? -1 : requested_gait_.exchange(-1, std::memory_order_acq_rel);
  if (step_) {
    // nothing commits
  } else if (req >= 0) {
    if (req < static_cast<std::int64_t>(table_.n_gaits)) {
      Commit(static_cast<std::uint32_t>(req), t);
    }
  } else if (policy_enabled_.load(std::memory_order_acquire) &&
             t >= last_commit_ + table_.min_dwell) {
    const GaitTemplate& g = table_.gaits[target_gait()];
    const double cx = cmd.valid ? std::abs(cmd.v_x) : 0.0;
    const double cy = cmd.valid ? std::abs(cmd.v_y) : 0.0;
    const double cw = cmd.valid ? std::abs(cmd.omega_z) : 0.0;
    const double mx = std::abs(measured.v_x);
    const double my = std::abs(measured.v_y);
    const double mw = std::abs(measured.omega_z);
    const double f_lin = g.faster_above[kLinearAxis];
    const double f_ang = g.faster_above[kAngularAxis];
    const double s_lin = g.slower_below[kLinearAxis];
    const double s_ang = g.slower_below[kAngularAxis];
    const double tol_lin = g.measured_tolerance[kLinearAxis];
    const double tol_ang = g.measured_tolerance[kAngularAxis];
    const bool faster = (cx > f_lin || cy > f_lin || cw > f_ang) &&
                        (mx > f_lin - tol_lin || my > f_lin - tol_lin || mw > f_ang - tol_ang);
    const bool slower = cx < s_lin && cy < s_lin && cw < s_ang && mx < s_lin + tol_lin &&
                        my < s_lin + tol_lin && mw < s_ang + tol_ang;
    const std::uint32_t idx = target_gait();
    if (faster && idx + 1 < table_.n_gaits) {
      Commit(idx + 1, t);
    } else if (slower && idx > 0) {
      Commit(idx - 1, t);
    }
  }

  if (!Build(t, scratch_)) {
    return GaitSchedulerError::kCapacity;
  }
  scratch_.schedule_id = schedule_.schedule_id;
  if (std::memcmp(&scratch_, &schedule_, sizeof(ContactSchedule)) != 0) {
    scratch_.schedule_id = schedule_.schedule_id + 1;
    schedule_ = scratch_;
  }
  last_t_ = t;
  return GaitSchedulerError::kNoError;
}

}  // namespace rtc::mpc
