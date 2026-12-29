#ifndef INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_

// The observed contact of the locomotion controller: who says a foot carries
// load (ContactObserver), and what the whole-body QP's contact set does with
// it next to the plan's schedule (ContactGate). Opt-in (`contact_observation`
// in the controller's YAML); without it the QP's contacts are the plan's mask
// and none of this runs. Two observers: the simulator's sole force
// (ForceLaneContactObserver, below — an evaluation input) and the joint-torque
// residual (residual_contact_observer.hpp — no force sensor).
//
// The plan's schedule stays what it is — the gate changes only when the QP
// holds a foot and where its anchor is:
//   early  a foot the plan still swings touches down inside the window before
//          its expected touch-down: the contact closes on that tick (the
//          activation latches the anchor where the foot is).
//   late   the plan closes a contact that carries no load yet: the contact is
//          closed as planned, but its anchor does not pull (position gain 0)
//          until the load is seen. Seen within the grace time, the touch-down
//          was on time: the gains come back and the anchor stays the one the
//          activation latched (it settles, below). Seen later, the anchor is
//          taken anew (counted). No load within the timeout: the anchor is
//          taken where the foot is and the contact goes on as planned
//          (counted).
//   settle every touch-down seen under load — early, on time (within the
//          grace time, or loaded on the planned tick) or late — has its
//          anchor's roll / pitch not pull for a while, then the anchor is
//          taken anew: the first load comes while the sole is still rolling
//          flat, and an anchor from that tick holds the foot off the pose it
//          rests in for the whole stance. On a slope that offset reached
//          0.05 rad, and the servo working against it pushed the standing
//          body forward by about 1 % of its weight (#1300). A touch-down
//          not seen (no valid observation, or the timeout) does not settle.
//   support hold (`hold_support`, #1300) a touch-down that came late does not
//          shorten the support after it. The plan makes up for the wait: the
//          MPC is told the waits (Facts) and lengthens the support itself
//          (rtc::mpc::SupportExtension), at most by `hold_max_ticks`.
//          What the plan does not cover, the gate holds: a contact the plan
//          opens while another waits stays closed, and after the touch-down
//          (the load seen, or the wait ended any other way) until the support
//          planned at that touch-down (SetPlannedSupport) has run from it. A
//          wait past `hold_max_ticks` ends every support hold until the next
//          wait (counted): a foot that never comes down cannot hold the gait.
// The expected touch-down of a swing is the planned length of the last swing
// that ended (any foot): no look-ahead into the plan is needed, and the first
// swing of a walk takes no early contact.
//
// Plain data and integer counters: RT-safe, no allocation.

#include "rtc_base/types/types.hpp"
#include "rtc_mpc/types/contact_facts.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace rtc_urdf_bridge {
struct PinocchioCache;
}  // namespace rtc_urdf_bridge

namespace integrated_bringup::locomotion {

inline constexpr std::size_t kMaxGateContacts = 4;

/// What an observer saw on this tick: bit c of `loaded` = contact c carries
/// load, bit c of `valid` = that verdict is this tick's (a stale or missing
/// signal clears it, and the gate then follows the plan for that contact).
///
/// `touch` and `warming` are read where the observation meets the plan, before
/// the gate (LocomotionController::ApplyPlannedContacts), never by the gate:
///   touch    bit c = a load seen on contact c may close it before the plan
///            does. The gate is given `loaded & (planned | touch)`: a contact
///            the plan swings takes its load only with the touch, one the plan
///            holds takes it as it is. Every bit for an observer whose load
///            verdict needs nothing more (the force lane).
///   warming  bit c = no verdict only because the observer's estimate is
///            starting anew, or is out for no longer than it takes to start
///            anew (`valid` is clear). A contact the gate is waiting
///            on is then given "valid, no load" — it goes on waiting, bounded
///            by the timeout — instead of "no verdict", which takes its anchor
///            at once where the foot is, in the air or not.
struct ContactObservation {
  std::uint32_t loaded{0};
  std::uint32_t valid{0};
  std::uint32_t touch{~0U};
  std::uint32_t warming{0};
};

/// One tick's inputs to an observer. `model` is the controller's dynamics model
/// at this tick's measured state (q, v, M, g, the contact frames' placement and
/// Jacobian) — null on a tick without a usable state, which an observer that
/// reads it takes as "no verdict".
struct ContactObserverInput {
  const rtc::DeviceState* body{nullptr};  ///< the body device's state; null = none
  std::int64_t now_steady_ns{0};
  const rtc_urdf_bridge::PinocchioCache* model{nullptr};
  std::uint64_t sequence{0};     ///< the state's body joint sample sequence
  std::uint32_t state_epoch{0};  ///< the state source's epoch (bumped by its resets)
  bool estimator_ready{true};    ///< false while an estimating source has not started
};

/// Who says a contact carries load: the simulator's sole force (below) or the
/// joint-torque residual (residual_contact_observer.hpp).
class ContactObserver {
 public:
  ContactObserver() = default;
  ContactObserver(const ContactObserver&) = delete;
  ContactObserver& operator=(const ContactObserver&) = delete;
  ContactObserver(ContactObserver&&) = delete;
  ContactObserver& operator=(ContactObserver&&) = delete;
  virtual ~ContactObserver() = default;

  /// Forget the debounce history (activation, a restarted reference). An
  /// estimate that runs on the state stream itself (the residual's) is not
  /// restarted by this — only by a break in that stream.
  virtual void Reset() noexcept = 0;
  /// This tick's verdict. RT-safe; called on every tick, with a state or not.
  [[nodiscard]] virtual ContactObservation Update(const ContactObserverInput& in) noexcept = 0;

  /// The observer's own reading of contact c's normal force on the last tick
  /// [N, floor-on-foot]; NaN when it has none (the log's obs_fz_<c>).
  [[nodiscard]] virtual double NormalForce(std::size_t c) const noexcept {
    static_cast<void>(c);
    return std::numeric_limits<double>::quiet_NaN();
  }

  /// Ticks since the observer last started its estimate anew; −1 = it has none.
  [[nodiscard]] virtual std::int32_t SeedTicks() const noexcept { return -1; }
};

/// The body group's contact force lane (group c = contact c, value 3 = the
/// normal force, foot-on-floor): loaded once the floor-on-foot normal force
/// has been above the threshold for `confirm_ticks` ticks in a row, unloaded
/// once it has been at or below it as long. A simulator's truth on the shipped
/// profiles — an evaluation input, never a robot's.
class ForceLaneContactObserver final : public ContactObserver {
 public:
  struct Config {
    std::size_t contacts{0};
    int stride{0};               ///< inference values per group (≥ 4)
    double threshold_n{0.0};     ///< > 0
    int confirm_ticks{1};        ///< ≥ 1
    std::int64_t max_age_ns{0};  ///< the lane's freshness bound
  };

  explicit ForceLaneContactObserver(const Config& config) noexcept : cfg_(config) {
    cfg_.contacts = std::min(cfg_.contacts, kMaxGateContacts);
    cfg_.confirm_ticks = std::max(cfg_.confirm_ticks, 1);
  }

  void Reset() noexcept override {
    run_.fill(0);
    loaded_ = 0;
  }

  [[nodiscard]] ContactObservation Update(const ContactObserverInput& in) noexcept override {
    ContactObservation out;
    if (in.body == nullptr) {
      Reset();
      return out;
    }
    const rtc::DeviceState& body = *in.body;
    const std::int64_t now_steady_ns = in.now_steady_ns;
    const auto stride = static_cast<std::size_t>(std::max(cfg_.stride, 0));
    const bool lane = stride >= 4 && body.num_inference_groups == static_cast<int>(cfg_.contacts) &&
                      cfg_.contacts * stride <= body.inference_data.size();
    for (std::size_t c = 0; c < cfg_.contacts; ++c) {
      const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
      const bool fresh = lane && rtc::IsSensorGroupFresh(body, static_cast<int>(c), now_steady_ns,
                                                         cfg_.max_age_ns);
      if (!fresh) {
        // No verdict: the history is not this contact's any more either.
        run_[c] = 0;
        loaded_ &= ~bit;
        continue;
      }
      // The lane is foot-on-floor; a NaN compares false and reads as no load.
      const double fz = -static_cast<double>(body.inference_data[c * stride + 3]);
      const bool above = fz > cfg_.threshold_n;
      const bool was = (loaded_ & bit) != 0;
      run_[c] = above == was ? 0 : run_[c] + 1;
      if (run_[c] >= cfg_.confirm_ticks) {
        loaded_ ^= bit;
        run_[c] = 0;
      }
      out.valid |= bit;
    }
    out.loaded = loaded_ & out.valid;
    return out;
  }

 private:
  Config cfg_;
  std::array<int, kMaxGateContacts> run_{};  ///< ticks in a row against the held verdict
  std::uint32_t loaded_{0};
};

/// A contact's state in the gate (the log's contact_phase_<c>).
enum class ContactGatePhase : std::uint8_t {
  kHeld = 0,         ///< closed, as planned or after the gate's work on it ended
  kSwing = 1,        ///< open, as planned
  kEarly = 2,        ///< closed by the observation before the plan closed it
  kWaiting = 3,      ///< closed by the plan, no load seen yet: the anchor does not pull
  kSettling = 4,     ///< closed and seen, the anchor's roll / pitch do not pull yet
  kSupportHold = 5,  ///< opened by the plan, closed until the support has run (header)
};

struct ContactGateConfig {
  bool early{false};          ///< take early contacts
  bool late{false};           ///< wait for the load on a planned contact
  int early_window_ticks{0};  ///< how long before the expected touch-down an early one counts
  int late_grace_ticks{0};    ///< a load seen within this of the planned touch-down is on time
  int late_timeout_ticks{0};  ///< how long a planned contact waits for its load
  int settle_ticks{0};        ///< 0 = no settle time
  bool hold_support{false};   ///< the support hold (header)
  int hold_max_ticks{0};      ///< the longest wait made up for (hold_support)
};

/// What the QP's contact set is to be on this tick.
struct ContactGateOutput {
  std::uint32_t mask{0};          ///< the contacts to hold
  std::uint32_t relatch{0};       ///< take these anchors anew on this tick
  std::uint32_t free{0};          ///< these anchors do not pull at all (position gain 0)
  std::uint32_t settle{0};        ///< these anchors do not pull in roll / pitch
  std::uint32_t support_hold{0};  ///< held, though the plan opened them (hold_support)
};

class ContactGate {
 public:
  void Configure(const ContactGateConfig& config, std::size_t contacts) noexcept {
    cfg_ = config;
    contacts_ = std::min(contacts, kMaxGateContacts);
    early_count_ = 0;
    late_count_ = 0;
    timeout_count_ = 0;
    hold_caps_ = 0;
    support_holds_ = 0;
    Reset();
  }

  /// Every contact held as planned, no history (the swing length included):
  /// a restarted stream, a lost plan, a fault.
  void Reset() noexcept {
    for (Foot& f : feet_) {
      f = Foot{};
    }
    expected_swing_ticks_ = 0;
    support_ticks_ = 0;
    land_support_ticks_ = 0;
    land_known_ = false;
    wait_run_ = 0;
    capped_ = false;
    landings_ = {};
  }

  /// hold_support: the support the followed plan has after the touch-down under
  /// way, or the next one [ticks], without what it added for a wait; 0 = none.
  /// Before the tick's Step. A touch-down keeps the one given on its tick (a
  /// later plan speaks of the next). A Reset forgets it.
  void SetPlannedSupport(int ticks) noexcept {
    if (cfg_.hold_support) {
      support_ticks_ = std::max(ticks, 0);
    }
  }

  /// One tick. `planned`: the plan's mask; `obs`: this tick's observation.
  [[nodiscard]] ContactGateOutput Step(std::uint32_t planned,
                                       const ContactObservation& obs) noexcept {
    ContactGateOutput out;
    ++tick_;
    std::uint32_t waiting_before = 0;
    for (std::size_t c = 0; c < contacts_; ++c) {
      if (feet_[c].phase == ContactGatePhase::kWaiting) {
        waiting_before |= 1U << static_cast<std::uint32_t>(c);
      }
    }
    for (std::size_t c = 0; c < contacts_; ++c) {
      const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
      const bool plan_on = (planned & bit) != 0;
      const bool valid = (obs.valid & bit) != 0;
      const bool loaded = valid && (obs.loaded & bit) != 0;
      Foot& f = feet_[c];
      if (!plan_on) {
        bool hold = false;
        int carried = 0;  // ticks the plan has had it open while it was held
        if (cfg_.hold_support &&
            (f.phase == ContactGatePhase::kHeld || f.phase == ContactGatePhase::kSupportHold)) {
          hold = HoldsSupport(waiting_before & ~bit);
          carried = f.phase == ContactGatePhase::kSupportHold ? f.hold_ticks : 0;
        }
        if (hold) {
          if (f.phase != ContactGatePhase::kSupportHold) {
            f.phase = ContactGatePhase::kSupportHold;
            f.hold_ticks = 0;
            ++support_holds_;
          }
          ++f.hold_ticks;
          out.support_hold |= bit;
        } else {
          if (f.phase != ContactGatePhase::kSwing && f.phase != ContactGatePhase::kEarly) {
            f = Foot{};
            f.phase = ContactGatePhase::kSwing;
            f.swing_ticks = carried;
          }
          ++f.swing_ticks;
          if (f.phase == ContactGatePhase::kSwing) {
            f.unloaded = f.unloaded || (valid && !loaded);
            // Lifted, back under load, and inside the window: the touch-down.
            if (cfg_.early && loaded && f.unloaded && expected_swing_ticks_ > 0 &&
                f.swing_ticks + cfg_.early_window_ticks >= expected_swing_ticks_) {
              f.phase = ContactGatePhase::kEarly;
              f.settle_left = cfg_.settle_ticks;
              ++early_count_;
              NoteLanding(c, 0, LandingEnd::kEarly);
            }
          }
        }
      } else {
        if (f.phase == ContactGatePhase::kSwing) {
          // The planned touch-down.
          expected_swing_ticks_ = f.swing_ticks;
          if (cfg_.late && valid && !loaded) {
            f.phase = ContactGatePhase::kWaiting;
            f.wait_ticks = 0;
          } else {
            f.phase = ContactGatePhase::kHeld;
            f.settle_left = loaded ? cfg_.settle_ticks : 0;  // seen: it settles
            NoteLanding(c, 0, loaded ? LandingEnd::kLoaded : LandingEnd::kUnseen);
          }
        } else if (f.phase == ContactGatePhase::kEarly) {
          expected_swing_ticks_ = f.swing_ticks;
          f.phase = ContactGatePhase::kHeld;
        } else if (f.phase == ContactGatePhase::kSupportHold) {
          f.phase = ContactGatePhase::kHeld;  // the plan holds it again
        }
        if (f.phase == ContactGatePhase::kWaiting) {
          ++f.wait_ticks;
          if (loaded) {
            NoteLanding(c, f.wait_ticks, LandingEnd::kLoaded);
            f.phase = ContactGatePhase::kHeld;
            if (f.wait_ticks > cfg_.late_grace_ticks) {
              out.relatch |= bit;
              f.settle_left = cfg_.settle_ticks;
              ++late_count_;
            } else {
              f.settle_left = cfg_.settle_ticks;  // on time: the anchor stays, and settles
            }
          } else if (!valid || f.wait_ticks >= cfg_.late_timeout_ticks) {
            out.relatch |= bit;
            f.phase = ContactGatePhase::kHeld;
            ++timeout_count_;
            // Held from here on, seen or not.
            NoteLanding(c, f.wait_ticks, valid ? LandingEnd::kTimeout : LandingEnd::kUnseen);
          } else {
            out.free |= bit;
          }
        }
      }
      if (f.phase == ContactGatePhase::kSwing) {
        continue;
      }
      out.mask |= bit;
      // The settle time runs on a closed contact that was seen, early or not.
      if (f.settle_left > 0 && (out.relatch & bit) == 0) {
        if (--f.settle_left == 0) {
          out.relatch |= bit;
        } else {
          out.settle |= bit;
        }
      } else if (f.settle_left > 0) {
        out.settle |= bit;
      }
    }
    if (cfg_.hold_support) {
      BoundWait();
    }
    return out;
  }

  [[nodiscard]] ContactGatePhase Phase(std::size_t c) const noexcept {
    if (c >= contacts_) {
      return ContactGatePhase::kHeld;
    }
    const Foot& f = feet_[c];
    return f.phase == ContactGatePhase::kHeld && f.settle_left > 0 ? ContactGatePhase::kSettling
                                                                   : f.phase;
  }

  [[nodiscard]] std::uint32_t EarlyCount() const noexcept { return early_count_; }

  /// Planned contacts whose load came after the grace time (anchored anew).
  [[nodiscard]] std::uint32_t LateCount() const noexcept { return late_count_; }

  [[nodiscard]] std::uint32_t TimeoutCount() const noexcept { return timeout_count_; }

  /// The planned length of the last swing that ended [ticks]; 0 = none yet.
  [[nodiscard]] int ExpectedSwingTicks() const noexcept { return expected_swing_ticks_; }

  /// What the MPC is told of the touch-downs, a tick `tick_s` long. The
  /// schedule's revision is the caller's to fill in.
  [[nodiscard]] rtc::mpc::ContactFacts Facts(double tick_s) const noexcept {
    rtc::mpc::ContactFacts facts;
    for (std::size_t i = 0; i < landings_.size(); ++i) {
      const Landing& l = landings_[i];
      facts.landings[i] = {.wait_s = static_cast<double>(l.wait_ticks) * tick_s,
                           .contact = l.contact,
                           .end = l.end,
                           .since_s = l.end == LandingEnd::kNone
                                          ? 0.0
                                          : static_cast<double>(tick_ - l.tick) * tick_s};
    }
    int wait = 0;
    for (std::size_t c = 0; c < contacts_; ++c) {
      if (feet_[c].phase == ContactGatePhase::kWaiting) {
        wait = std::max(wait, feet_[c].wait_ticks);
        facts.waiting |= 1U << static_cast<std::uint32_t>(c);
      }
    }
    facts.waiting_s = static_cast<double>(wait) * tick_s;
    return facts;
  }

  /// Waits past `hold_max_ticks` (hold_support), since Configure.
  [[nodiscard]] std::uint32_t HoldCapCount() const noexcept { return hold_caps_; }

  /// Contacts held after the plan opened them (hold_support), since Configure.
  [[nodiscard]] std::uint32_t SupportHoldCount() const noexcept { return support_holds_; }

  /// The planned support after a touch-down, as last given [ticks]; 0 = none.
  [[nodiscard]] int SupportTicks() const noexcept { return support_ticks_; }

 private:
  using LandingEnd = rtc::mpc::LandingEnd;

  // The touch-down the controller holds contact `c` from, `waited` ticks after
  // the plan's (0: on it, or before). A wait past its bound holds nothing
  // after it (header).
  void NoteLanding(std::size_t c, int waited, LandingEnd end) noexcept {
    // The plan's touch-down is the first tick waited on.
    landings_ = {
        Landing{waited, static_cast<std::uint32_t>(c), end, tick_ - std::max(waited - 1, 0)},
        landings_[0]};
    land_tick_ = tick_;
    land_support_ticks_ = support_ticks_;
    land_known_ = !capped_;
  }

  // Whether a contact the plan opens stays closed: another contact still
  // waits, or the planned support has not run since the touch-down.
  [[nodiscard]] bool HoldsSupport(std::uint32_t others_waiting) const noexcept {
    if (capped_) {
      return false;
    }
    return others_waiting != 0 || (land_known_ && tick_ < land_tick_ + land_support_ticks_);
  }

  // After the tick: whether the wait under way has passed its bound.
  void BoundWait() noexcept {
    bool waiting = false;
    for (std::size_t c = 0; c < contacts_; ++c) {
      waiting = waiting || feet_[c].phase == ContactGatePhase::kWaiting;
    }
    if (!waiting) {
      wait_run_ = 0;
      return;
    }
    if (wait_run_ == 0) {
      capped_ = false;  // a new wait
    }
    ++wait_run_;
    if (wait_run_ > cfg_.hold_max_ticks && !capped_) {
      capped_ = true;
      ++hold_caps_;
    }
  }

  struct Foot {
    ContactGatePhase phase{ContactGatePhase::kHeld};
    int swing_ticks{0};    ///< ticks the plan has had it open
    int wait_ticks{0};     ///< ticks waited for the load
    int settle_left{0};    ///< settle ticks still to run
    int hold_ticks{0};     ///< ticks held after the plan opened it (kSupportHold)
    bool unloaded{false};  ///< seen without load since the plan opened it
  };

  struct Landing {
    int wait_ticks{0};
    std::uint32_t contact{0};
    LandingEnd end{LandingEnd::kNone};
    std::int64_t tick{0};  ///< the plan's touch-down
  };

  ContactGateConfig cfg_{};
  std::size_t contacts_{0};
  std::array<Foot, kMaxGateContacts> feet_{};
  int expected_swing_ticks_{0};
  std::uint32_t early_count_{0};    ///< since Configure (not cleared by Reset)
  std::uint32_t late_count_{0};     ///< since Configure
  std::uint32_t timeout_count_{0};  ///< since Configure
  // The support hold (hold_support, header).
  std::int64_t tick_{0};               ///< ticks stepped since construction
  std::int64_t land_tick_{0};          ///< the last touch-down held from
  int support_ticks_{0};               ///< the planned support, as given; 0 = none
  int land_support_ticks_{0};          ///< the one given at `land_tick_`
  std::array<Landing, 2> landings_{};  ///< the last two, newest first (any contact)
  int wait_run_{0};                    ///< ticks of the wait under way (any contact)
  bool land_known_{false};
  bool capped_{false};              ///< the wait under way passed hold_max_ticks
  std::uint32_t hold_caps_{0};      ///< since Configure
  std::uint32_t support_holds_{0};  ///< since Configure
};

/// What the gate is given on this tick (ContactObservation): a load on a
/// contact the plan swings counts only with the touch, and a contact the gate
/// waits on reads "valid, no load" while the observer warms up.
[[nodiscard]] inline ContactObservation ObservationForGate(const ContactObservation& obs,
                                                           std::uint32_t planned,
                                                           const ContactGate& gate,
                                                           std::size_t contacts) noexcept {
  ContactObservation out = obs;
  out.loaded &= planned | obs.touch;
  for (std::size_t c = 0; c < contacts; ++c) {
    const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
    if ((obs.warming & bit) != 0 && gate.Phase(c) == ContactGatePhase::kWaiting) {
      out.valid |= bit;
      out.loaded &= ~bit;
    }
  }
  return out;
}

}  // namespace integrated_bringup::locomotion

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_
