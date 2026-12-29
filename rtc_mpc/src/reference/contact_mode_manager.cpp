#include "rtc_mpc/reference/contact_mode_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rtc::mpc {
namespace {

// [s] Two times this close are one event (the rounding of a tiling over its
// delays, far under any phase).
constexpr double kSameEvent = 1e-6;

}  // namespace

ContactModeError ContactModeManager::Init(const GaitTable& table, double horizon_s) noexcept {
  if (ValidateGaitTable(table) != GaitTableError::kNoError) {
    return ContactModeError::kInvalidTable;
  }
  if (!std::isfinite(horizon_s) || horizon_s <= 0.0) {
    return ContactModeError::kInvalidHorizon;
  }
  const double window = horizon_s + table.switch_lead;
  // Interior intervals are ≥ MinPhase except the one a single-mode switch cuts,
  // plus the window's cut first interval: n_events ≤ window / min_phase + 2.
  const double bound = std::ceil(window / MinPhase(table) - 1e-9) + 2.0;
  if (bound > static_cast<double>(kMaxScheduleEvents)) {
    return ContactModeError::kCapacity;
  }
  table_ = table;
  horizon_ = horizon_s;
  // schedule_id and epoch keep counting across Init: an id never names two contents.
  const std::uint64_t id = schedule_.schedule_id;
  schedule_ = ContactSchedule{};
  schedule_.schedule_id = id;
  schedule_.epoch = epoch_;
  phases_[0] = Phase{};
  n_phases_ = switch_ = 0;
  t_switch_ = last_t_ = 0.0;
  requested_gait_.store(-1, std::memory_order_release);
  reset_requested_.store(false, std::memory_order_release);
  policy_enabled_.store(true, std::memory_order_release);
  initialized_ = true;
  return ContactModeError::kNoError;
}

void ContactModeManager::RequestGait(std::uint32_t index) noexcept {
  policy_enabled_.store(false, std::memory_order_release);
  requested_gait_.store(static_cast<std::int64_t>(index), std::memory_order_release);
}

void ContactModeManager::SetPolicyEnabled(bool enabled) noexcept {
  policy_enabled_.store(enabled, std::memory_order_release);
}

void ContactModeManager::RequestReset() noexcept {
  reset_requested_.store(true, std::memory_order_release);
}

// ── The list ──────────────────────────────────────────────────────────────────

void ContactModeManager::Track(const Phase& phase, std::uint32_t before, std::uint32_t bit,
                               Lift& lift) noexcept {
  if ((phase.mode & bit) == 0 && (phase.entry || (before & bit) != 0)) {
    lift = Lift{.start = phase.start, .clamped = phase.entry};
  }
}

void ContactModeManager::Enter(std::uint32_t before, const Phase& phase) noexcept {
  before_ = before;
  for (std::uint32_t c = 0; c < table_.n_contacts; ++c) {
    Track(phase, before, 1U << c, lift_[c]);
  }
}

void ContactModeManager::Start(double t) noexcept {
  const std::uint32_t mode = table_.gaits[0].mode[0];
  phases_[0] = Phase{.start = t, .mode = mode, .entry = true};
  n_phases_ = 1;
  switch_ = 0;
  running_ = Tiling{.anchor = t};
  Enter(mode, phases_[0]);
}

void ContactModeManager::DropFirst() noexcept {
  Enter(phases_[0].mode, phases_[1]);
  std::copy(phases_.begin() + 1, phases_.begin() + static_cast<std::ptrdiff_t>(n_phases_),
            phases_.begin());
  --n_phases_;
  if (switch_ > 0 && --switch_ == 0) {
    running_ = next_;
  }
}

bool ContactModeManager::Next(const Tiling& tiling, Phase& out) const noexcept {
  const GaitTemplate& g = table_.gaits[tiling.gait];
  for (std::uint32_t m = 1; m < g.n_phases; ++m) {
    const std::uint32_t j = (tiling.index + m) % g.n_phases;
    if (g.mode[j] != g.mode[tiling.index]) {
      const std::int64_t tile = tiling.tile + (j <= tiling.index ? 1 : 0);
      out =
          Phase{.start = tiling.anchor + static_cast<double>(tile) * g.period + g.switching_time[j],
                .tile = tile,
                .mode = g.mode[j],
                .gait = tiling.gait,
                .index = j,
                .landing = g.mode[j] == ModeUnion(g)};
      return true;
    }
  }
  return false;
}

bool ContactModeManager::Append(const Phase& phase) noexcept {
  if (n_phases_ >= kMaxPhases) {
    return false;
  }
  phases_[n_phases_++] = phase;
  return true;
}

bool ContactModeManager::Extend(double end) noexcept {
  Tiling& tiling = switch_ > 0 ? next_ : running_;
  Phase phase;
  while (Next(tiling, phase) && phase.start < end) {
    if (!Append(phase)) {
      return false;
    }
    tiling.tile = phase.tile;
    tiling.index = phase.index;
  }
  return true;
}

void ContactModeManager::SkipTiles(double t) noexcept {
  const GaitTemplate& g = table_.gaits[running_.gait];
  Phase& p = phases_[0];
  const double tiles = std::floor((t - p.start) / g.period) - 1.0;
  if (tiles < 2.0 || HasSingleMode(g)) {
    return;
  }
  // The tile that is left is walked through: it sets every lift-off anew.
  running_.tile += static_cast<std::int64_t>(tiles);
  p.start =
      running_.anchor + static_cast<double>(running_.tile) * g.period + g.switching_time[p.index];
  p.tile = running_.tile;
  p.stretch = 0.0;
  p.entry = false;
  p.landing = p.mode == ModeUnion(g);
}

bool ContactModeManager::MoveTo(double t, double end) noexcept {
  for (;;) {
    while (n_phases_ > 1 && phases_[1].start <= t) {
      DropFirst();
    }
    if (n_phases_ > 1) {
      break;
    }
    SkipTiles(t);
    Phase phase;
    if (!Next(running_, phase) || phase.start > t) {
      break;
    }
    static_cast<void>(Append(phase));  // one phase in the list: there is room
    running_.tile = phase.tile;
    running_.index = phase.index;
  }
  return Extend(end);
}

std::size_t ContactModeManager::PhaseAt(double t) const noexcept {
  std::size_t i = 0;
  while (i + 1 < n_phases_ && phases_[i + 1].start <= t) {
    ++i;
  }
  return i;
}

// ── Edits ─────────────────────────────────────────────────────────────────────

void ContactModeManager::Delay(std::size_t i, double delay_s) noexcept {
  for (std::size_t k = i + 1; k < n_phases_; ++k) {
    phases_[k].start += delay_s;
  }
  if (switch_ == 0 || i < switch_) {
    running_.anchor += delay_s;
  }
  if (switch_ > 0) {
    next_.anchor += delay_s;
    t_switch_ = phases_[switch_].start;
  }
}

std::size_t ContactModeManager::LandingAt(double t, double end) const noexcept {
  std::size_t i = PhaseAt(t + kEventSnap);
  if (phases_[i].landing) {
    return i;
  }
  // The next touch-down into full support that a lift-off follows.
  std::size_t last = 0;  // the last phase in the window that changes the mode
  for (std::size_t k = 1; k < n_phases_ && phases_[k].start < end; ++k) {
    last = phases_[k].mode != phases_[k - 1].mode ? k : last;
  }
  do {
    ++i;
  } while (i < last && !phases_[i].landing);
  return i < last ? i : n_phases_;
}

double ContactModeManager::StretchSupport(double t, double total_s) noexcept {
  if (n_phases_ == 0 || !std::isfinite(t) || !std::isfinite(total_s) || total_s <= 0.0 ||
      t < last_t_) {
    return 0.0;
  }
  const double end = WindowEnd(t);
  if (!MoveTo(t, end)) {
    return 0.0;
  }
  const std::size_t i = LandingAt(t, end);
  if (i >= n_phases_) {
    return 0.0;
  }
  const double add = total_s - phases_[i].stretch;
  if (add <= kEventSnap) {
    return 0.0;
  }
  ++revision_;
  phases_[i].stretch = total_s;
  Delay(i, add);
  return add;
}

bool ContactModeManager::ShiftLanding(double t, double by_s) noexcept {
  if (n_phases_ == 0 || t != last_t_ || !std::isfinite(by_s) || by_s == 0.0) {
    return false;
  }
  std::size_t k = PhaseAt(t + kEventSnap) + 1;
  while (k < n_phases_ && phases_[k].mode == phases_[k - 1].mode) {
    ++k;  // a switch inside one mode
  }
  // The landing a stop ends in too, which starts no support a lift-off ends.
  if (k >= n_phases_ || phases_[k].mode != ModeUnion(table_.gaits[phases_[k].gait]) ||
      !(phases_[k].start + by_s > std::max(t, phases_[k - 1].start) + kEventSnap)) {
    return false;
  }
  Delay(k - 1, by_s);
  if (!MoveTo(t, WindowEnd(t)) || !Refresh(t)) {
    Delay(k - 1, -by_s);  // no room: the window stays the one it was
    return false;
  }
  ++revision_;
  return true;
}

bool ContactModeManager::LandedAt(double t, double& touch_down) const noexcept {
  if (n_phases_ == 0 || !(t >= last_t_)) {
    return false;
  }
  const Phase& p = phases_[PhaseAt(t + kEventSnap)];
  if (p.landing) {
    touch_down = p.start;
  }
  return p.landing;
}

double ContactModeManager::SwitchTime(double t_r) const noexcept {
  const GaitTemplate& g = table_.gaits[running_.gait];
  const double earliest = t_r + table_.switch_lead;
  if (HasSingleMode(g)) {
    return earliest;
  }
  const double limit = WindowEnd(t_r);
  const std::uint32_t full = ModeUnion(g);
  for (std::size_t i = 0; i < n_phases_ && phases_[i].start < limit; ++i) {
    const Phase& p = phases_[i];
    if (p.start >= earliest && p.mode == full && ModeBefore(g, p.index) != full) {
      return p.start;
    }
  }
  return limit;
}

bool ContactModeManager::Commit(std::uint32_t gait, double t) noexcept {
  if (gait == target_gait()) {
    return true;
  }
  ++epoch_;
  ++revision_;
  last_commit_ = t;
  // Cut the list at t_s. A stretch of the support that starts there stays.
  std::size_t cut = switch_;
  if (cut == 0) {
    t_switch_ = SwitchTime(t);
    while (cut < n_phases_ && phases_[cut].start < t_switch_ - kEventSnap) {
      ++cut;
    }
    for (std::size_t k = cut; k < n_phases_; ++k) {
      running_.anchor -= phases_[k].stretch;
    }
    if (cut > 0) {
      running_.tile = phases_[cut - 1].tile;
      running_.index = phases_[cut - 1].index;
    }
  }
  const double stretch = cut < n_phases_ && std::fabs(phases_[cut].start - t_switch_) <= kSameEvent
                             ? phases_[cut].stretch
                             : 0.0;
  const std::uint32_t before = cut > 0 ? phases_[cut - 1].mode : before_;
  n_phases_ = cut;
  if (switch_ > 0 && gait == running_.gait) {  // back to the running gait: cancel
    switch_ = 0;
    Phase phase;
    if (stretch > 0.0 && Next(running_, phase) && phase.landing &&
        std::fabs(phase.start - t_switch_) <= kSameEvent) {
      phase.start = t_switch_;
      phase.stretch = stretch;
      static_cast<void>(Append(phase));  // in place of the one cut
      running_.tile = phase.tile;
      running_.index = phase.index;
      running_.anchor += stretch;
    }
  } else {
    const GaitTemplate& g = table_.gaits[gait];
    const std::uint32_t j = EntryPhase(g, before);
    const std::uint32_t full = ModeUnion(g);
    const bool landing = g.mode[j] == full && before != full && !HasSingleMode(g);
    const double longer = landing ? stretch : 0.0;
    next_ = Tiling{.anchor = t_switch_ - g.switching_time[j] + longer, .index = j, .gait = gait};
    if (!Append(Phase{.start = t_switch_,
                      .stretch = longer,
                      .mode = g.mode[j],
                      .gait = gait,
                      .index = j,
                      .entry = true,
                      .landing = landing})) {
      return false;
    }
    switch_ = cut;
    if (cut == 0) {  // it takes over where the phase under way started
      running_ = next_;
      Enter(before, phases_[0]);
    }
  }
  return MoveTo(t, WindowEnd(t));
}

// ── Readers ───────────────────────────────────────────────────────────────────

bool ContactModeManager::Read(double t, ContactSchedule& out) const noexcept {
  out = ContactSchedule{};
  out.t0 = t;
  out.t_end = WindowEnd(t);
  out.n_contacts = table_.n_contacts;
  out.epoch = epoch_;
  out.mode[0] = phases_[0].mode;
  for (std::size_t k = 1; k < n_phases_ && phases_[k].start < out.t_end; ++k) {
    if (phases_[k].mode == out.mode[out.n_events]) {
      continue;  // a switch inside one mode
    }
    if (out.n_events >= kMaxScheduleEvents) {
      return false;
    }
    out.event_time[out.n_events] = phases_[k].start;
    ++out.n_events;
    out.mode[out.n_events] = phases_[k].mode;
  }
  return true;
}

bool ContactModeManager::Refresh(double t) noexcept {
  if (!Read(t, scratch_)) {
    return false;
  }
  scratch_.schedule_id = schedule_.schedule_id;
  if (std::memcmp(&scratch_, &schedule_, sizeof(ContactSchedule)) != 0) {
    scratch_.schedule_id = schedule_.schedule_id + 1;
    schedule_ = scratch_;
  }
  return true;
}

ScheduleView ContactModeManager::View() const noexcept {
  ScheduleView view{.window = schedule_};
  view.current_gait = current_gait();
  view.target_gait = target_gait();
  view.revision = revision_;
  if (n_phases_ > 0) {
    const std::size_t i = LandingAt(schedule_.t0, schedule_.t_end);
    const std::uint32_t gait = i < n_phases_ ? phases_[i].gait : view.current_gait;
    view.landing_support = SupportAfterTouchDown(table_.gaits[gait]);
  }
  std::size_t end = n_phases_;
  while (end > 1 && phases_[end - 1].start >= schedule_.t_end) {
    --end;
  }
  const std::size_t n = std::min<std::size_t>(schedule_.n_contacts, kMaxContacts);
  for (std::size_t c = 0; c < n && end > 0; ++c) {
    const std::uint32_t bit = 1U << c;
    if ((phases_[0].mode & bit) == 0 && !lift_[c].clamped) {
      view.lift_off[c] = lift_[c].start;
      view.lift_off_known[c] = true;
    }
    for (std::size_t k = end - 1; k > 0 && (phases_[k].mode & bit) != 0; --k) {
      if ((phases_[k - 1].mode & bit) == 0) {
        view.last_stance[c] = StanceFrom(table_.gaits[phases_[k].gait], phases_[k].index, c);
        break;
      }
    }
  }
  return view;
}

bool ContactModeManager::SwingStart(std::size_t contact, double t, double& t_lo,
                                    bool& clamped) const noexcept {
  if (n_phases_ == 0 || contact >= table_.n_contacts || !(t >= last_t_) ||
      !(t <= schedule_.t_end)) {
    return false;
  }
  const std::uint32_t bit = 1U << contact;
  const std::size_t i = PhaseAt(t);
  if ((phases_[i].mode & bit) != 0) {
    return false;
  }
  Lift lift = lift_[contact];
  for (std::size_t k = 1; k <= i; ++k) {
    Track(phases_[k], phases_[k - 1].mode, bit, lift);
  }
  t_lo = lift.start;
  clamped = lift.clamped;
  return true;
}

ContactModeError ContactModeManager::Advance(double t, const FilteredCommand& cmd,
                                             const PlanarVelocity& measured) noexcept {
  if (!initialized_) {
    return ContactModeError::kNotInitialised;
  }
  if (!std::isfinite(t)) {
    return ContactModeError::kNonFiniteTime;
  }
  if (n_phases_ > 0 && t < last_t_) {
    return ContactModeError::kTimeWentBack;
  }
  const bool reset = reset_requested_.exchange(false, std::memory_order_acq_rel);
  if (n_phases_ == 0 || reset) {
    Start(t);
    last_commit_ = t;
    ++epoch_;
    ++revision_;
  }
  bool room = MoveTo(t, WindowEnd(t));

  const std::int64_t req = requested_gait_.exchange(-1, std::memory_order_acq_rel);
  if (req >= 0) {
    if (req < static_cast<std::int64_t>(table_.n_gaits)) {
      room = room && Commit(static_cast<std::uint32_t>(req), t);
    }
  } else if (policy_enabled_.load(std::memory_order_acquire) &&
             t >= last_commit_ + table_.min_dwell) {
    room = room && Commit(NextGait(table_, target_gait(), cmd, measured), t);
  }

  if (!room || !Refresh(t)) {
    return ContactModeError::kCapacity;
  }
  last_t_ = t;
  return ContactModeError::kNoError;
}

}  // namespace rtc::mpc
