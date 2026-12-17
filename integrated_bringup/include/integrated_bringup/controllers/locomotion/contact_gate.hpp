#ifndef INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_
#define INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_

// The observed contact of the locomotion controller: who says a foot carries
// load (ContactObserver), and what the whole-body QP's contact set does with
// it next to the plan's schedule (ContactGate). Opt-in (`contact_observation`
// in the controller's YAML); without it the QP's contacts are the plan's mask
// and none of this runs.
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
//          activation latched — nothing else changes, so a walk whose feet
//          land as planned is the walk without the gate. Seen later, the
//          anchor is taken anew (counted). No load within the timeout: the
//          anchor is taken where the foot is and the contact goes on as
//          planned (counted).
//   settle after an anchor is taken on a touch-down the plan did not time
//          (an early contact, a late one), its roll / pitch do not pull for a
//          while, then the anchor is taken anew: the first load comes while
//          the sole is still rolling flat, and an anchor from that tick holds
//          the foot off the pose it rests in for the whole stance.
// The expected touch-down of a swing is the planned length of the last swing
// that ended (any foot): no look-ahead into the plan is needed, and the first
// swing of a walk takes no early contact.
//
// Plain data and integer counters: RT-safe, no allocation.

#include "rtc_base/types/types.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace integrated_bringup::locomotion {

inline constexpr std::size_t kMaxGateContacts = 4;

/// What an observer saw on this tick: bit c of `loaded` = contact c carries
/// load, bit c of `valid` = that verdict is this tick's (a stale or missing
/// signal clears it, and the gate then follows the plan for that contact).
struct ContactObservation {
  std::uint32_t loaded{0};
  std::uint32_t valid{0};
};

/// Who says a contact carries load. One implementation today (the simulator's
/// sole force); a detector without a force sensor is the second.
class ContactObserver {
 public:
  ContactObserver() = default;
  ContactObserver(const ContactObserver&) = delete;
  ContactObserver& operator=(const ContactObserver&) = delete;
  ContactObserver(ContactObserver&&) = delete;
  ContactObserver& operator=(ContactObserver&&) = delete;
  virtual ~ContactObserver() = default;

  /// Forget the debounce history (activation, a restarted reference).
  virtual void Reset() noexcept = 0;
  /// This tick's verdict from the body device's state. RT-safe.
  [[nodiscard]] virtual ContactObservation Update(const rtc::DeviceState& body,
                                                  std::int64_t now_steady_ns) noexcept = 0;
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

  [[nodiscard]] ContactObservation Update(const rtc::DeviceState& body,
                                          std::int64_t now_steady_ns) noexcept override {
    ContactObservation out;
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
  kHeld = 0,      ///< closed, as planned or after the gate's work on it ended
  kSwing = 1,     ///< open, as planned
  kEarly = 2,     ///< closed by the observation before the plan closed it
  kWaiting = 3,   ///< closed by the plan, no load seen yet: the anchor does not pull
  kSettling = 4,  ///< closed and seen, the anchor's roll / pitch do not pull yet
};

struct ContactGateConfig {
  bool early{false};          ///< take early contacts
  bool late{false};           ///< wait for the load on a planned contact
  int early_window_ticks{0};  ///< how long before the expected touch-down an early one counts
  int late_grace_ticks{0};    ///< a load seen within this of the planned touch-down is on time
  int late_timeout_ticks{0};  ///< how long a planned contact waits for its load
  int settle_ticks{0};        ///< 0 = no settle time
};

/// What the QP's contact set is to be on this tick.
struct ContactGateOutput {
  std::uint32_t mask{0};     ///< the contacts to hold
  std::uint32_t relatch{0};  ///< take these anchors anew on this tick
  std::uint32_t free{0};     ///< these anchors do not pull at all (position gain 0)
  std::uint32_t settle{0};   ///< these anchors do not pull in roll / pitch
};

class ContactGate {
 public:
  void Configure(const ContactGateConfig& config, std::size_t contacts) noexcept {
    cfg_ = config;
    contacts_ = std::min(contacts, kMaxGateContacts);
    early_count_ = 0;
    late_count_ = 0;
    timeout_count_ = 0;
    Reset();
  }

  /// Every contact held as planned, no history (the swing length included):
  /// a restarted stream, a lost plan, a fault.
  void Reset() noexcept {
    for (Foot& f : feet_) {
      f = Foot{};
    }
    expected_swing_ticks_ = 0;
  }

  /// One tick. `planned`: the plan's mask; `obs`: this tick's observation.
  [[nodiscard]] ContactGateOutput Step(std::uint32_t planned,
                                       const ContactObservation& obs) noexcept {
    ContactGateOutput out;
    for (std::size_t c = 0; c < contacts_; ++c) {
      const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
      const bool plan_on = (planned & bit) != 0;
      const bool valid = (obs.valid & bit) != 0;
      const bool loaded = valid && (obs.loaded & bit) != 0;
      Foot& f = feet_[c];
      if (!plan_on) {
        if (f.phase != ContactGatePhase::kSwing && f.phase != ContactGatePhase::kEarly) {
          f = Foot{};
          f.phase = ContactGatePhase::kSwing;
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
            f.settle_left = 0;
          }
        } else if (f.phase == ContactGatePhase::kEarly) {
          expected_swing_ticks_ = f.swing_ticks;
          f.phase = ContactGatePhase::kHeld;
        }
        if (f.phase == ContactGatePhase::kWaiting) {
          ++f.wait_ticks;
          if (loaded) {
            f.phase = ContactGatePhase::kHeld;
            if (f.wait_ticks > cfg_.late_grace_ticks) {
              out.relatch |= bit;
              f.settle_left = cfg_.settle_ticks;
              ++late_count_;
            }
          } else if (!valid || f.wait_ticks >= cfg_.late_timeout_ticks) {
            out.relatch |= bit;
            f.phase = ContactGatePhase::kHeld;
            ++timeout_count_;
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

 private:
  struct Foot {
    ContactGatePhase phase{ContactGatePhase::kHeld};
    int swing_ticks{0};    ///< ticks the plan has had it open
    int wait_ticks{0};     ///< ticks waited for the load
    int settle_left{0};    ///< settle ticks still to run
    bool unloaded{false};  ///< seen without load since the plan opened it
  };

  ContactGateConfig cfg_{};
  std::size_t contacts_{0};
  std::array<Foot, kMaxGateContacts> feet_{};
  int expected_swing_ticks_{0};
  std::uint32_t early_count_{0};    ///< since Configure (not cleared by Reset)
  std::uint32_t late_count_{0};     ///< since Configure
  std::uint32_t timeout_count_{0};  ///< since Configure
};

}  // namespace integrated_bringup::locomotion

#endif  // INTEGRATED_BRINGUP_CONTROLLERS_LOCOMOTION_CONTACT_GATE_HPP_
