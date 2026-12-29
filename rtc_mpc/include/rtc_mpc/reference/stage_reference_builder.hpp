#ifndef RTC_MPC_REFERENCE_STAGE_REFERENCE_BUILDER_HPP_
#define RTC_MPC_REFERENCE_STAGE_REFERENCE_BUILDER_HPP_

/// @file stage_reference_builder.hpp
/// @brief Turns the contact timing's window, the measured state and the
///        filtered command into one @ref HorizonReference per MPC tick.
///
/// Owner: the MPC thread (SCHED_FIFO — RT path). `Init` is configure time
/// (it allocates its pinocchio Data and two horizon slots); `Build` and
/// `active` run on the owner thread, allocate nothing and throw nothing.
///
/// `Build` fills the back slot completely, then swaps the slot index, so
/// `active()` is always a whole horizon; a failed Build changes nothing
/// (`active()` · `reference_id` as they were). The reference `active()`
/// returns is valid until the next Build (it then names the other slot).
///
/// Per node `k` at `t_k = t0 + k·dt` (`t0` = the schedule's, `H = (n_nodes − 1)·dt`)
/// — or, built on a @ref NodeGrid, at `t_k = grid.Time(m + k)` with the window
/// starting at `grid.Time(m)`: every tick then gives a node its time from the
/// integer index, so an event on the grid falls on the same side of a node on
/// every tick (with `t0 + k·dt` the same instant rounds to either side from one
/// tick to the next, and the half-open mode lookup gives it either mode):
///  - **mode** = `SampleNodes` of the schedule (half-open at an event).
///  - **base** (three knots, linear between them): the measured planar pose
///    `(p, ψ)` from the snapshot's free-flyer, the measured world velocity
///    `v_m = (R·v_lin)_xy`, `ω_m = (R·ω)_z` (the full rotation, not yaw alone),
///    the commanded `v_c = R_z(ψ)·[v_x, v_y]`, `ω_c = ω_z` (0 when the command
///    is not valid); knot 1 at `f·H`: `p + f·H·(v_m + v_c)/2`,
///    `ψ + f·H·(ω_m + ω_c)/2`; knot 2 at `H`: `+ (1 − f)·H·v_c`, `+ (1 − f)·H·ω_c`
///    (`f` = `intermediate_fraction`). Height = the node's support level (below)
///    `+` the command's `base_height` — a height over the soles, never a world
///    height; roll · pitch 0, the yaw interpolated unwrapped and turned
///    into `(0, 0, sin ψ/2, cos ψ/2)`. Velocity reference in LOCAL:
///    `v_lin,k = R_z(ψ_0 − ψ_k)·[v_x, v_y, 0]`, `ω = [0, 0, ω_z]` — the
///    commanded world velocity seen from the node's own yaw, so the pose and
///    velocity references agree.
///  - **joints**: `q_default` (bitwise), velocity 0, on every node (no arm swing is
///    prescribed).
///  - **contacts**: x · y · yaw from forward kinematics of the snapshot (the
///    foot where it is), z from the swing plan (@ref BuildSwing on each swing
///    stretch of the window; a stretch already under way at `t0` is closed at
///    @ref ScheduleView::lift_off — without one the open-start plan stands) or the
///    contact's level (below) in stance; twist · acceleration carry only ż · z̈.
///    A stretch under way whose touch-down moved since the last successful Build
///    goes on, from then to its touch-down, from where that Build's curve is at
///    `t0` (@ref SwingTrajectory::ContinueFrom) — the plan from its lift-off
///    would have the foot elsewhere already.
///    With the foothold on (below) x · y · yaw are planned instead.
///  - **levels** (no terrain is known: every height is read off the soles).
///    A contact in stance at node 0 stands on its measured height (forward
///    kinematics of the snapshot, read anew every Build). One in the air at
///    node 0 lifted off from the height a successful Build last measured it
///    standing at (before any such Build: the mean of the contacts standing at
///    node 0, else its own height). A swing stretch runs from the level its
///    contact stood on to the level it is taken to land on —
///    `swing.touch_down_reference`: `stance` = the mean level of the other
///    contacts standing at its touch-down (none: `lift_off`), `lift_off` = the
///    level it left — and the contact stands on that level afterwards. Landings
///    are placed in time order, so a later one reads the earlier ones; contacts
///    landing at the same time are placed together, each from the contacts
///    outside that group (the result does not depend on the contacts' order).
///    A node's support level is @ref SupportLevel of its stance contacts'
///    levels (a flight node keeps the node before's). Shifting the snapshot's
///    height shifts every height of the horizon by the same amount and nothing
///    else — but for a contact in the air at node 0, whose kept lift-off
///    height is a world height of an earlier Build: it is only as good as the
///    state's height origin is steady over one swing, and @ref ForgetLevels
///    drops it where that cannot be assumed (a restart of the reference).
///  - **wrench**: every stance contact `F_z = m·|g| / n_stance`, else 0; a
///    flight node is all zero.
///
/// **Foothold** (`foothold.enabled`; off, the horizon is byte for byte the one
/// above). Each swing stretch `[t_lo, t_td)` of contact `c` in the horizon gets
/// a landing target from the base reference at touch-down:
/// `p_land = p_ref(t_td) + R_z(ψ_ref(t_td))·o_c + (T_st/2)·v_c`,
/// `ψ_land = ψ_ref(t_td) + ψ_c + (T_st/2)·ω_c` — `p_ref` · `ψ_ref` the base
/// knots above (continued past `H` at `v_c` · `ω_c`), `(o_c, ψ_c)` the planar
/// offset and yaw of the contact from the base at `q_default` (forward
/// kinematics at Init, base at the origin, level), `T_st` the stance after
/// touch-down: up to the contact's next lift-off in the window, else the gait's
/// (@ref ScheduleView::last_stance). x ·
/// y · yaw run one cubic Hermite each from the lift-off pose (the previous
/// landing target, else the measured one), at rest, to the landing target at
/// rest. A stretch under way at `t0` starts at `t0`: from where the last
/// successful Build's curve of the same stretch is at `t0` (pose and rate);
/// else from the measured pose and world velocity of the contact frame. The
/// same stretch is the contact's first in that Build's window (its start was
/// measured or continued, not a planned landing) with the same lift-off
/// (@ref ScheduleView::lift_off) or, where that is not known, the same
/// touch-down (a reset into a swing plans anew). Within `2·dt` of touch-down
/// (`t_td − t0 ≤ 2·dt`) a stretch under way no longer moves its target: it
/// keeps the last Build's target of the same stretch (a continued curve: the
/// same curve), and with no curve to continue it holds the target (twist 0) —
/// over so short a stretch any other start or target asks a rate ·
/// acceleration `∝ Δ/T` · `Δ/T²` of the node before a stance node. The curve
/// is the reference's own, so a foot off it does not move it. The yaw target is taken within π of
/// the start. `contact_pose` x · y · yaw, `contact_twist` ẋ · ẏ · ω_z and `contact_acceleration` ẍ
/// · ÿ · α_z come from those curves; z is the swing plan above. Stance nodes after a touch-down
/// hold its landing target, a contact in stance before its first lift-off the measured pose.
/// Fallbacks: a stretch whose touch-down is beyond the window (`open_end`) holds its lift-off pose
/// (twist 0); one too short to fit a curve
/// (`≤ kMinSwingDuration`) holds the landing target.
///
/// **Least lateral spacing** (`foothold.min_lateral_spacing` `d`; 0, and the
/// horizon is byte for byte the one above). The landing target follows the base,
/// so nothing in it keeps the feet apart: a side step's closing foot, or a base
/// swayed over the stance foot, puts it next to or across the other foot. With
/// `d` on, a landing at `t_td` is measured against the other contact `j` where
/// it stands then — its last landing target before `t_td`, else its measured
/// position: `s = σ·e_l·(p_land − p_j)`, `e_l` the lateral axis of
/// `ψ_ref(t_td)` and `σ = ±1` the side of `j` the contact is on at `q_default`.
/// `s < d` moves the target out along `σ·e_l` to `s = d`; a wider one, the
/// forward position and the yaw are unchanged. No limit against a contact in
/// the air at `t_td` or touching down with this one, and a target already held
/// near touch-down (above) is not moved. Two contacts only, `d` at most their
/// lateral spacing at `q_default` (Init refuses the rest, with the foothold on).
/// The limit is on the reference: the foot reaches it as far as its position
/// weight makes it.
///
/// **Heading hold** (`heading_hold.gain` `K`; 0, and the horizon is byte for
/// byte the one above). The yaw reference starts at the measured yaw every
/// Build, so nothing turns a heading the robot was pushed off back. With the
/// hold on, a target heading `ψ*` is taken at the measured yaw when walking
/// starts and integrated at the commanded `ω_z` from one Build's `t0` to the
/// next; the yaw reference's rate is `ω_z + clamp(K·e, ±rate_max)` for the
/// whole horizon (knots, the extension past `H`, the velocity reference's
/// `ω`), `e = ψ* − ψ` wrapped to (−π, π] and, past `leash`, `ψ*` pulled to
/// `ψ ± leash` (no wind-up). Walking = the command valid and a swing stretch
/// sampled in the window; anything else, a `t0` step outside
/// `[0, kHeadingMaxGap]` and @ref ForgetLevels drop `ψ*` (the next walking
/// Build takes it anew). The landings' yaw keeps `ω_z`.
///
/// **Stand anchor** (`stand_anchor.enabled`; off, the horizon is byte for byte
/// the one above). Knot 0 is the measured base, so in a stand the base xy
/// reference restarts from wherever the base is: nothing pulls it back, and a
/// base that creeps after a stop keeps its creep. With the anchor on, a stand —
/// the command still (`|v_x|`, `|v_y| < still_below[0]`, `|ω_z| <
/// still_below[1]`, an invalid command reading as 0; a filtered stop decays
/// and is never exactly 0) and every contact in stance at every node — puts
/// knots 0 and 1 at a target over the measured contacts instead:
/// `a = m + d·e_f + ((p − c)·e_l)·e_l`, with `m` the contacts' xy midpoint
/// (the forward kinematics above), `e_f = (cos ψ, sin ψ)` and `e_l = (−sin ψ,
/// cos ψ)` the measured base yaw's axes, `d` the base's forward offset from the
/// contacts' midpoint at `q_default` (forward kinematics at Init, base at the
/// origin, level), `p` the measured base xy and `c` the measured whole-body
/// centre of mass. Forward it is the `q_default` stance; laterally it is the
/// base that puts the CoM over the midpoint (`q_default`'s own lateral offset
/// would hold the CoM off it when the CoM is not on the base's sagittal
/// plane). Knot 2 is knot 1 plus `(1 − f)·H·v_c` as above. Yaw, height and
/// everything else are unchanged. The axes are the base's yaw alone: a tilted
/// base moves `c` against `p` (about the tilt times the CoM's depth below the
/// base), and the target does not follow the feet's own yaw.
///
/// YAML schema (`reference:`, every key required; `q_default` must name
/// exactly the joints the caller lists):
/// ```yaml
/// intermediate_fraction: 0.7   # in (0, 1) — where the averaged-velocity knot sits
/// q_default:                   # [rad or m] one entry per 1-DoF joint, inside its limits
///   <joint>: 0.0
/// foothold:
///   enabled: false             # plan swing x · y · yaw to a landing target (file comment)
///   min_lateral_spacing: 0.0   # [m] >= 0 — d (file comment); 0 = off
/// heading_hold:
///   gain: 0.0                  # [1/s] >= 0 — K (file comment); 0 = off; K·H < 1
///   rate_max: 0.25             # [rad/s] > 0 — the most it adds to the yaw rate
///   leash: 0.3                 # [rad] in (0, kMaxHeadingLeash) — the most ψ* stays off ψ
/// stand_anchor:
///   enabled: false             # in a stand, the base xy target over the contacts (file comment)
///   still_below: [1.0e-3, 1.0e-3]  # [m/s, rad/s] > 0 — |v_x| · |v_y|, |ω_z| a still command
/// ```

#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/reference/command_filter.hpp"
#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/reference_trace.hpp"
#include "rtc_mpc/reference/stage_reference.hpp"
#include "rtc_mpc/reference/swing_trajectory.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace rtc::mpc {

/// @brief Most swing stretches of one contact a window can hold.
inline constexpr std::size_t kMaxSwingsPerContact = (kMaxScheduleEvents + 2) / 2;

/// @brief Smallest node spacing @ref StageReferenceBuilder::Init accepts [s].
inline constexpr double kMinReferenceTimeStep = 1e-9;

/// @brief Failure modes of @ref LoadReferenceConfig, @ref StageReferenceBuilder::Init
///        and @ref StageReferenceBuilder::Build.
enum class ReferenceError {
  kNoError = 0,
  // loader
  kNotAMap,          ///< the section (or `q_default` or a sub-section) is not a map
  kUnknownKey,       ///< a key outside the schema
  kMissingKey,       ///< a schema key without a value
  kWrongType,        ///< a value of the wrong kind
  kNonFinite,        ///< a NaN / ±inf value
  kInvalidFraction,  ///< `intermediate_fraction ∉ (0, 1)`
  // 7 · 8 · 11 are not used: the codes are logged as numbers and keep theirs.
  kUnknownJoint = 9,  ///< a joint name not in the caller's list
  kMissingJoint,      ///< loader: a listed joint without a `q_default` entry; Init: a model joint
                      ///< without one
  kInvalidStillThreshold = 12,  ///< a `stand_anchor.still_below` entry `≤ 0`
  // Init
  kHandlerNotInitialised,
  kFixedBase,         ///< the model's root is not a free-flyer
  kUnsupportedJoint,  ///< a model joint that is not 1-DoF (after the root)
  kOutOfLimits,       ///< a `q_default` outside the model's position limits
  kCapacity,  ///< `n_nodes ∉ [2, kMaxHorizon + 1]`, `nq > kMaxNq`, `nv > kMaxNv`, or too many
              ///< contacts
  kInvalidTimeStep,     ///< `dt` not finite or < kMinReferenceTimeStep
  kInvalidSwingConfig,  ///< @ref ValidateSwingConfig refused
  kInvalidTerrain,      ///< @ref ValidateSurfaceFrame refused
  // Build
  kNotInitialised,
  kNoSchedule,        ///< no window has been built yet (`schedule_id == 0`)
  kScheduleMismatch,  ///< the window's contact count is not the model's, or a mode bit beyond it
  kSnapshotMismatch,  ///< `nq` / `nv` differ, or the free-flyer quaternion is not unit
  kNonFiniteInput,    ///< a NaN / ±inf in the snapshot or the command, or a knot (or a foothold
                      ///< curve, or with the foothold on a contact velocity) that overflowed
  kWindowTooShort,    ///< a node falls outside the window (@ref SampleNodes)
  kBaseBelowTerrain,  ///< `base_height ≤ 0`: it is a height over the soles
  kSwingCapacity,     ///< more swing stretches than @ref kMaxSwingsPerContact
  kSwingFailed,       ///< @ref BuildSwing refused a stretch
  kOffGrid,           ///< the grid's spacing is not the builder's, or the window does not
                      ///< start at the grid node (@ref NodeGrid)
  // loader (appended, so that the codes above keep their numbers)
  kInvalidHeadingHold,      ///< `heading_hold.gain < 0`, `rate_max ≤ 0`, `leash ∉ (0,
                            ///< kMaxHeadingLeash)`; Init: `gain·H ≥ 1`
  kInvalidFootholdSpacing,  ///< `foothold.min_lateral_spacing < 0`; Init: on with other than two
                            ///< contacts, or wider than they are apart at `q_default`
};

/// @brief A step between two Builds' `t0` beyond this [s] drops the heading
///        hold's target (the heading it holds is no longer the walk's).
inline constexpr double kHeadingMaxGap = 0.5;

/// @brief The heading hold's `leash` must stay below this [rad]: the yaw
///        reference is never pulled further than this off the measured yaw.
inline constexpr double kMaxHeadingLeash = 0.5;

/// @brief The `reference:` section (configure time — strings allowed).
struct ReferenceConfig {
  std::vector<std::pair<std::string, double>> q_default;  ///< in YAML order
  double intermediate_fraction{0.0};
  bool foothold_enabled{false};
  double foothold_min_lateral_spacing{0.0};  ///< [m] ≥ 0 (0 = off)
  double heading_hold_gain{0.0};             ///< [1/s] ≥ 0 (0 = off)
  double heading_hold_rate_max{0.25};        ///< [rad/s] > 0
  double heading_hold_leash{0.3};            ///< [rad] in (0, kMaxHeadingLeash)
  bool stand_anchor_enabled{false};
  std::array<double, 2> stand_anchor_still_below{1e-3, 1e-3};  ///< [m/s, rad/s]
};

/// @brief Parse the `reference:` map. `joint_names` are the joints `q_default`
///        must cover exactly; limits are the model's, checked at Init. `out` is written only on
///        `kNoError`, which also implies
///        @ref ValidateReferenceConfig passed.
[[nodiscard]] ReferenceError LoadReferenceConfig(const YAML::Node& node,
                                                 std::span<const std::string> joint_names,
                                                 ReferenceConfig& out) noexcept;

/// @brief The value checks of the schema (fraction in (0, 1), still thresholds
///        finite and > 0, the heading hold's gain ≥ 0, rate limit > 0 and leash in
///        (0, kMaxHeadingLeash), the landings' least spacing ≥ 0) — everything but names, limits
///        and what needs the horizon.
[[nodiscard]] ReferenceError ValidateReferenceConfig(const ReferenceConfig& cfg) noexcept;

/// @brief The builder (file comment). Not copyable: it owns its slots.
class StageReferenceBuilder {
 public:
  StageReferenceBuilder() = default;
  StageReferenceBuilder(const StageReferenceBuilder&) = delete;
  StageReferenceBuilder& operator=(const StageReferenceBuilder&) = delete;

  /// @brief Bind to `handler`'s model (floating base; every joint after the
  ///        root 1-DoF, each with a `q_default` inside its limits — `q_default`
  ///        entries the model lacks are ignored, the loader having checked
  ///        their names) and size the horizon: `n_nodes` stages
  ///        (`2 … kMaxHorizon + 1`) at `dt`. The window must
  ///        cover `(n_nodes − 1)·dt` (the caller's Init contract). Allocates;
  ///        on failure nothing changes. Both slots start zeroed.
  [[nodiscard]] ReferenceError Init(const RobotModelHandler& handler, const ReferenceConfig& cfg,
                                    const SwingConfig& swing, const SurfaceFrame& terrain,
                                    int n_nodes, double dt);

  /// @brief Build the next horizon from the contact timing (its window's
  ///        `t0`), the snapshot and the command (file comment). On error
  ///        `active()` and `reference_id` are unchanged.
  [[nodiscard]] ReferenceError Build(const ScheduleView& view, const MPCStateSnapshot& snapshot,
                                     const FilteredCommand& cmd) noexcept;

  /// @brief As above, with node `k` at `grid.Time(first_index + k)`. The
  ///        window must start at `grid.Time(first_index)` and
  ///        `grid.dt` must be the builder's (`kOffGrid` otherwise). The base
  ///        knots stay relative to node 0 (`k·dt`).
  [[nodiscard]] ReferenceError Build(const ScheduleView& view, const MPCStateSnapshot& snapshot,
                                     const FilteredCommand& cmd, const NodeGrid& grid,
                                     std::int64_t first_index) noexcept;

  /// @brief Whether `snapshot` is one Build takes for `handler`'s model: its sizes and
  ///        a unit base quaternion (`kSnapshotMismatch` otherwise). Not whether
  ///        it is finite.
  [[nodiscard]] static bool Fits(const RobotModelHandler& handler,
                                 const MPCStateSnapshot& snapshot) noexcept;

  /// @brief Drops the kept lift-off heights ("levels"): the next Build reads a
  ///        contact in the air at node 0 as lifted off from the level of the
  ///        contacts standing then. For a restart of the reference — the
  ///        heights kept are those of the run before it. The heading hold's
  ///        target is dropped too (file comment). Same thread as Build.
  void ForgetLevels() noexcept {
    lift_known_.fill(false);
    heading_known_ = false;
  }

  /// @brief For a touch-down moved on trial: Keep, before the Build that moves
  ///        it, holds on to the swings under way as the last Build planned them;
  ///        Restore, before the Build that moves it back, has them go on from
  ///        there and not from the plans made in between. One set is kept. Same
  ///        thread as Build; neither allocates.
  void KeepSwings() noexcept;
  void RestoreSwings() noexcept;

  /// @brief The last successfully built horizon (zeroed before the first).
  ///        Valid until the next Build.
  [[nodiscard]] const HorizonReference& active() const noexcept { return *slots_[active_]; }

  /// @brief What the last Build asked for at its first knots (diagnostic).
  ///        Default-constructed ("no value") before the first Build and after a
  ///        Build that failed or was cleared by @ref ClearTrace.
  [[nodiscard]] const ReferenceTrace& trace() const noexcept { return trace_; }

  /// @brief Back to "no value" — the manager calls it at the start of a tick so
  ///        a tick that never reaches Build does not report an older one's.
  void ClearTrace() noexcept { trace_ = ReferenceTrace{}; }

  [[nodiscard]] bool initialized() const noexcept { return initialized_; }

  [[nodiscard]] int n_nodes() const noexcept { return n_nodes_; }

  /// @return contact @p c's lateral position at `q_default`, base axes [m] (0
  ///         before Init and past the model's contacts).
  [[nodiscard]] double nominal_lateral(std::size_t c) const noexcept {
    return c < nominal_.size() ? nominal_[c].y : 0.0;
  }

 private:
  /// The body of both Builds; node times on @p grid when it is not null.
  [[nodiscard]] ReferenceError BuildImpl(const ScheduleView& view, const MPCStateSnapshot& snapshot,
                                         const FilteredCommand& cmd, const NodeGrid* grid,
                                         std::int64_t first_index) noexcept;

  /// One swing stretch's x · y · yaw (foothold on).
  struct Foothold {
    CubicSegment x{}, y{}, psi{};
    double land_x{0.0}, land_y{0.0}, land_psi{0.0};  ///< the target (or the held pose)
    bool curve{false};       ///< false: the stretch holds (land_x, land_y, land_psi)
    bool landing{false};     ///< it touches down in the window (stance after it holds the target)
    bool first{false};       ///< the contact's first stretch in the window (a measured start)
    double touch_down{0.0};  ///< [s] when `landing`
  };

  /// The z plan of a contact's first stretch in the last successful Build's window.
  struct CarriedSwing {
    SwingTrajectory z{};
    double lift_off{0.0};    ///< [s]
    double touch_down{0.0};  ///< [s]
    bool known{false};       ///< false: none, or its lift-off or touch-down is not known
    bool moved{false};       ///< its touch-down moved during the swing: `z` goes on from itself
  };

  /// The last successful Build's first stretch of `contact` when it is the one
  /// under way in `view` that lands at `touch_down` (file comment), or null.
  [[nodiscard]] const Foothold* CarriedStretch(const ScheduleView& view, std::size_t contact,
                                               double touch_down) const noexcept;

  /// Whether `contact`'s swing under way in `view` is the one `carried_z_` holds.
  [[nodiscard]] bool SameSwing(const ScheduleView& view, std::size_t contact) const noexcept;

  /// A contact's planar pose at `q_default` relative to the base (Init).
  struct Nominal {
    double x{0.0}, y{0.0}, psi{0.0};
  };

  const RobotModelHandler* handler_{nullptr};
  std::unique_ptr<pinocchio::Data> data_{};
  std::array<std::unique_ptr<HorizonReference>, 2> slots_{};
  std::size_t active_{0};
  std::vector<double> q_default_{};  ///< nq, joint entries (base zero)
  std::array<std::array<SwingTrajectory, kMaxSwingsPerContact>, kMaxContacts> swings_{};
  std::array<std::array<Foothold, kMaxSwingsPerContact>, kMaxContacts> footholds_{};
  /// The last successful Build's `footholds_` (a stretch under way continues its curve).
  std::array<std::array<Foothold, kMaxSwingsPerContact>, kMaxContacts> carried_{};
  std::array<std::size_t, kMaxContacts> n_carried_{};
  std::array<CarriedSwing, kMaxContacts> carried_z_{};

  /// A contact's first stretch, as KeepSwings found it.
  struct KeptSwing {
    Foothold foothold{};
    std::size_t n_carried{0};
    CarriedSwing z{};
  };

  std::array<KeptSwing, kMaxContacts> kept_{};
  /// The measured height of each contact when a successful Build last saw it in stance at node 0.
  std::array<double, kMaxContacts> lift_z_{};
  std::array<bool, kMaxContacts> lift_known_{};
  ReferenceTrace trace_{};
  std::array<Nominal, kMaxContacts> nominal_{};
  std::array<std::uint32_t, kMaxHorizon + 1> modes_{};
  SwingConfig swing_{};
  SurfaceFrame terrain_{};
  double dt_{0.0};
  double weight_{0.0};  ///< m·|g|
  double fraction_{0.0};
  int n_nodes_{0};
  bool foothold_{false};
  double min_lateral_spacing_{0.0};  ///< [m] foothold.min_lateral_spacing (0 = off)
  bool stand_anchor_{false};
  double still_linear_{0.0};      ///< [m/s] stand_anchor.still_below[0]
  double still_yaw_{0.0};         ///< [rad/s] stand_anchor.still_below[1]
  double anchor_forward_{0.0};    ///< [m] the base ahead of the contacts' midpoint at q_default
  double heading_gain_{0.0};      ///< [1/s] heading_hold.gain (0 = off)
  double heading_rate_max_{0.0};  ///< [rad/s] heading_hold.rate_max
  double heading_leash_{0.0};     ///< [rad] heading_hold.leash
  /// The last successful walking Build's target heading ψ* and its window's t0.
  double heading_target_{0.0};
  double heading_t0_{0.0};
  bool heading_known_{false};  ///< false: the next walking Build takes ψ* at the measured yaw
  bool initialized_{false};
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_STAGE_REFERENCE_BUILDER_HPP_
