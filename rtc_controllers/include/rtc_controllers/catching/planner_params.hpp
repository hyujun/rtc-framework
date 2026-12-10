// ── Planner parameters ───────────────────────────────────────────────────────
//
// The `catching.planner.*` keys the runtime planner reads. Sibling of
// `catching_params.hpp` (the cross-layer validator's subset) and
// `catch_pose_ik_params.hpp` (`planner.search.grid.ik.*` / `planner.search.grid.catchability.*`),
// not part of either: those two describe WHAT a catch pose is, this one describes how the planner
// searches for one and how it ranks what it finds. Non-RT
// (`on_configure`).
//
// A key is parsed only once code reads it (a parsed key nothing reads is a key
// nobody notices is wrong).
//
// WHOSE KEYS ARE READ. `planner.search.grid.*` is the grid search's
// and `planner.segment.mpc.*` the mpc segment planner's. A configuration runs
// one search and at most one segment planner (`planner.search.mode`,
// `planner.segment.mode`), and a function that does not run has no say in
// whether the configuration is valid: the caller names the functions it
// selected (PlannerKeySelection) and only their maps are opened. A map that is
// not opened leaves its fields here at the defaults, its unset decisions
// unset, and a malformed value in it unreported. What is read from `planner`
// itself (the thread keys, `wait_pose`, `sub_model`, `freeze`) is read under
// every selection.
//
// TWO KINDS OF "MISSING". A key with a default (the initialisers below) takes it when
// absent. A key whose value is a DECISION (`freeze.T_freeze`, `sub_model`,
// `search.grid.hand.*`) has no default: absent or `TBD` is
// recorded as unset, and the binding parks the controller rather than guess —
// the same rule as a consumed TBD elsewhere. A present but
// malformed value of either kind is refused (std::invalid_argument).
#pragma once

#include "rtc_controllers/catching/joint_groups.hpp"  // JointGroupSpec
#include "rtc_controllers/catching/trajectory.hpp"    // kMaxPlanNv, kMaxSegmentNodes

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace rtc::catching {

/// Peak speed of a rest-to-rest minimum-jerk reach over displacement d in time
/// T: 1.875·|d|/T (the quintic's 30 s²(1−s)² at s = ½). The first solve's
/// reference is cut against it (MpcSegmentPlanner::PlanFirst), and it bounds
/// `linearization.ref_speed_fraction`: at that value a reach is cut only when
/// the box could not make it in the span at any speed profile.
inline constexpr double kMinJerkPeakFactor = 1.875;

/// Range bounds. Exposed so the tests cite the same numbers the parser
/// enforces.
inline constexpr double kPlannerWakeTimeoutMinS = 0.005;
inline constexpr double kPlannerWakeTimeoutMaxS = 0.5;
/// `planner.poll_period_s`: above zero by a margin (a FIFO thread polling
/// faster than this is a busy loop), never above `wake_timeout_s`, and short
/// enough that a stop (seen between polls) does not hold the lifecycle long.
inline constexpr double kPlannerPollPeriodMinS = 0.0005;
inline constexpr double kPlannerPollPeriodMaxS = 0.05;
inline constexpr double kPlannerBudgetMinS = 0.001;
inline constexpr double kPlannerBudgetMaxS = 0.05;
/// Upper bound on IK candidates per cycle — the pre-score filter. The value is a
/// capacity (fixed-size scratch), not a tuning default; the default is 8.
inline constexpr int kPlannerMaxIkCapacity = 40;

inline constexpr std::size_t kPlannerMaxGammaGrid = 16;
inline constexpr std::size_t kPlannerMaxWindowGrid = 8;

/// Upper bound of `planner.search.grid.switch.samples`. `SwitchStep` evaluates the followed
/// ramp once per sample on the planner thread for every switch check, so the
/// count is a cost on the cycle budget, not only a resolution (default 9).
inline constexpr int kSwitchSamplesMax = 64;

/// Upper bound of `planner.segment.mpc.cost.w_perp` and `cost.w_path` [1/m²]: the largest
/// stop-path weight the cores are tested to solve with (a stop core alone in
/// test_catching_mpc_segment_core.cpp, the planner's catch and stop cores on both
/// test arms in test_catching_approach_planner.cpp). The weight raises the
/// QP's condition number, so a solve needs more outer steps as it grows: a
/// 6-joint arm's catch-core warm-up needs 121 – 150 at 1e4, solves at 3e3
/// within `solver.max_iter` 60 (the shipped cap) and fails there with 40
/// (measured, #880). The configure warm-up is no check on the weight — it
/// solves one synthetic line, not every line a replan may — so the parser
/// refuses anything above. The bound holds at max_iter 60; a profile that
/// lowers `solver.max_iter` is outside what it was tested with.
inline constexpr double kMpcSegmentStopPathWeightMax = 3e3;

/// Capacity of the MPC segment planner's replan window: instances k = 0..k_max, one
/// MpcSegmentCore each. A capacity, not a default (the default k_max is 4).
inline constexpr int kMaxMpcSegmentReplans = 8;

/// `planner.segment.mpc.*` — the segment MPC's settings the planner owns. Every
/// design field of the core's MpcSegmentCoreParams comes from YAML — the grid
/// (`horizon.*`, `approach.n_pre_max` / `dt_pre_s`), `eta_tau`, `m_q`, the
/// catch weights and the relative-velocity slack (`catch.*`), the cost scalars
/// (`cost.*`), the trust region and the rest tolerance (`linearization.*`) and
/// the solver tolerances (`solver.*`); the shipped values are the core's own
/// defaults. Two of them are numbers the grid search has a key of its own for
/// — `v_eps` here, and `eta_v` (ParseCatchingParams reads it, with `mode` and
/// `switch_margin`): a function keeps every value it is designed with under its
/// own map, so the two can be tuned apart.
/// What stays in code is not a design value: the solver's preconditioner and
/// KKT backend (the RT no-allocation and infeasibility verdict rely on them),
/// the test-only `reference_assembly`, and the capacities.
/// One joint group's keys under `planner.segment.mpc.groups.<name>`: `<name>` is a `planner.groups`
/// name, and the entry sits at that group's index. A group without an entry takes these defaults —
/// which are the block's own partition, so declaring groups alone changes nothing.
struct MpcSegmentGroupParams {
  /// `blocks.pre` — pre-catch nodes per block (≥ 1): a pre-catch grid of
  /// n_pre nodes is split into blocks of this many, the remainder joining the
  /// last; fewer nodes than this are one block. 1 = one block per node, the
  /// pattern the block has without groups.
  int pre_block{1};
  /// `blocks.stop` — the group's stop-part partition (Σ = horizon.n_nodes,
  /// three blocks or more for every replan instance k ≤ replan.k_max, the
  /// largest trailing block shrinking first as for `horizon.blocks`).
  /// n_stop_blocks 0 = `horizon.blocks`.
  std::array<int, kMaxSegmentNodes> stop_blocks{};
  int n_stop_blocks{0};
  /// `w_vel` [(rad/s)⁻²] — the group's joint velocities damped on every node
  /// (½ w Σ_k ‖q̇_g,k‖²); 0 = off. In [0, kWholeBodyWeightMax].
  double w_vel{0.0};
  /// `w_rest` [rad⁻²] — the group's joints held near `planner.wait_pose` on
  /// every node (½ w Σ_k ‖q_g,k − q_g^rest‖²); 0 = off. Needs `wait_pose`.
  double w_rest{0.0};
};

/// `planner.segment.mpc.collision.*` — the mpc segment planner's collision
/// rows (#642): a capsule spec file turns them on. Every core of the planner
/// carries the self-pair rows; the catch cores the ball rows too (when the
/// spec names ball capsules).
struct MpcSegmentCollisionPlannerParams {
  /// `capsules_file` — the robot-level capsule YAML (rtc_urdf_bridge
  /// CapsuleModel), as the loader opens it: the binding resolves the
  /// profile's spelling (`package://`, absolute, share `config/` relative)
  /// before handing it here.
  /// Empty (the default) = no collision rows: the QP is the one before them.
  std::string capsules_file;
  double d_safe{0.02};       ///< `d_safe` [m] — self-pair safe distance, [0, 1]
  double margin{0.01};       ///< `margin` [m] — m, covers the linearisation error, [0, 1]
  double rho_d{10.0};        ///< `rho_d` — slack penalty per node, > 0
  double ball_d_safe{0.02};  ///< `ball_d_safe` [m] — ball-pair safe distance, [0, 1]
  /// `ball_n_sigma` — m^ball_k = n_σ √λ_max(Σ_p(t_k)) from the prediction's
  /// position covariance at the node, [0, 10].
  double ball_n_sigma{2.0};
  /// `ball_margin_fallback` [m] — m^ball_k without a usable covariance
  /// (recorded as coll_fallback), [0, 1].
  double ball_margin_fallback{0.05};

  [[nodiscard]] bool On() const noexcept { return !capsules_file.empty(); }
};

struct MpcSegmentPlannerParams {
  // There is no `enabled`: the planner solves these segments exactly when
  // `planner.segment.mode` is mpc. That needs `planner.enabled` (the binding
  // parks the pair otherwise) and a pre-catch grid (`approach.n_pre_max` ≥ 1).
  /// `horizon.n_nodes` N_s and `horizon.dt_s` Δ_s: N_s·Δ_s IS the stopping
  /// time (the cost has no time term, so a solve uses the whole horizon). The
  /// default is 14 × 0.025 = 0.35 s; the shipped profiles set 7 × 0.05 s with
  /// the pre-catch grid below.
  /// Δ_s must be a whole number of nanoseconds (the grid is integer ns).
  int n_nodes{14};
  double dt_s{0.025};
  /// `horizon.blocks` — move blocking, Σ = n_nodes, B ≥ 3. Post-catch replan
  /// k uses MpcSegmentBlocksFor(k) (the largest trailing block shrinks first).
  std::array<int, kMaxSegmentNodes> blocks{1, 1, 2, 2, 4, 4};
  int n_blocks{6};
  /// `groups.<name>.*` at the index of `planner.groups`; n_groups is
  /// that list's length (0 = no groups — every joint follows `blocks`).
  std::array<MpcSegmentGroupParams, kMaxJointGroups> groups{};
  int n_groups{0};
  /// `replan.k_max` — post-catch replans only at grid points k ≤ k_max; the
  /// stop still ends at t_c + N_s·Δ_s.
  int k_max{4};
  /// `eta_tau` — torque row fraction of τ_max (core η'_τ).
  double eta_tau{0.7};
  /// `m_q` [rad] — position margin inside the joint limits.
  double m_q{0.05};
  /// `v_eps` [m/s] — the ball speed below which its direction of travel is
  /// undefined: a solve that needs the direction is withheld (> 0). The mpc
  /// segment planner's own floor; the search IK has `planner.search.grid.ik.v_eps`.
  double v_eps{1e-6};
  /// `publish.slack_max` / `publish.slack_terminal_max` — the largest torque
  /// slack (fraction of τ_max) a published segment may carry, over nodes 1..N
  /// and at node N. Both 0.1.
  double slack_max{0.1};
  double slack_terminal_max{0.1};

  // ── The pre-catch part ─────────────────────────────────────────────────────
  // All PROVISIONAL (not tuned yet).

  /// `approach.n_pre_max` — the most pre-catch intervals a segment may start
  /// with (the shipped value is per robot). One catch core per count
  /// 1..n_pre_max is built at configure time. 0 = no pre-catch grid: a
  /// plan is published only with a segment that starts before t_c, so the MPC
  /// segment planner refuses to configure and `planner.segment.mode: mpc`
  /// parks.
  int n_pre_max{0};
  /// `approach.dt_pre_s` [s] — the pre-catch spacing Δ_pre, a whole
  /// number of nanoseconds.
  double dt_pre_s{0.1};
  /// `approach.rest_tol` [rad/s] — the first solve assumes the arm rests at
  /// its wait pose; above this max |q̇_cmd| it withholds (kNotAtRest).
  double rest_tol{0.05};
  /// `budget.first_s` / `budget.replan_s` [s] — a solve's ceiling and the
  /// lead it is planned with: the first solve (with the search, one wake)
  /// and every later one.
  double budget_first_s{0.035};
  double budget_replan_s{0.025};
  /// `replan.same_point` — re-solve a pre-catch grid point the followed
  /// segment already starts at, with a newer prediction.
  bool replan_same_point{true};
  /// `publish.catch_pos_err_max` [m] — the largest catch-node position error
  /// (FK at the solution vs the predicted ball) a segment may carry.
  double catch_pos_err_max{0.02};
  /// `catch.*` — the core's catch terms (measured values): approach
  /// axis, relative velocity along / across the ball's travel, its target
  /// fraction γ_ref; the position weight W_p = κ(Σ_p + σ_floor² I)⁻¹ capped
  /// at w_max, or w_const·I without a usable Σ_p; w_Δ's schedule
  /// clamp(tr Σ_p / σ_ref², 0, 1). σ_ref is compared with a TRACE,
  /// so it is not a per-axis σ (tr ≈ 3σ²).
  double w_axis{100.0};
  double w_v_par{1.0};
  double w_v_perp{20.0};
  double gamma_ref{1.0};
  double kappa{1.0};
  double sigma_floor{0.01};
  double w_max{1e4};
  double w_const{2500.0};
  double sigma_ref{0.03};
  /// `catch.rho_v` / `catch.v_rel_allow` [m/s] — the relative-velocity slack
  /// row at the catch node: |v̂_b − v_C| ≤ v_rel_allow·(1 + s_v) per axis,
  /// penalised by rho_v·s_v. rho_v 0 (the default) builds no slack variable
  /// and no rows; rho_v > 0 needs v_rel_allow > 0 (the parser refuses the pair
  /// otherwise). s_v is RECORDED (SegmentRecord::slack_v), never a publish
  /// gate: no threshold is defined for it, and with γ_ref < 1 the cost's own
  /// optimum sits off the rows, so s_v > 0 is then structural.
  double rho_v{0.0};
  double v_rel_allow{0.0};
  /// `publish.collision_slack_max` [m] — the largest collision slack s_d,k a
  /// published segment may carry; NaN (the default) = `collision.margin`.
  double collision_slack_max{std::numeric_limits<double>::quiet_NaN()};
  /// `collision.*` (above); off unless `capsules_file` is given.
  MpcSegmentCollisionPlannerParams collision;

  // ── The core's own design values (YAML keys) ───────────────────────────────
  // Each default equals MpcSegmentCoreParams' (a test pins it), so a profile without
  // the keys solves what it always did.
  /// `cost.jerk_weight` — R_j per joint in ARM (device) order, each > 0; empty
  /// = all 1 (the core's default). A non-empty list must have one entry per
  /// arm joint — the planner's configure checks that (the parser has no DOF).
  std::vector<double> jerk_weight{};
  /// `cost.u_scale` [rad/s³]: the jerk cost is (u/u_scale)², so it re-weights
  /// jerk against w_Δ and ρ_τ — not a pure preconditioner.
  double u_scale{1e3};
  /// `cost.w_delta` [1/rad²] — pull toward the reference.
  double w_delta{1.0};
  /// `cost.rho_tau` — torque slack penalty; 0 = the torque rows are off, which
  /// makes the publish judgement's slack condition vacuous.
  double rho_tau{10.0};
  /// `cost.w_perp` [1/m²], in [0, kMpcSegmentStopPathWeightMax] — the stop-path
  /// term: on the nodes from the catch on, the catch frame's distance from a
  /// line is penalised; 0 (the default) = off, and no line is then built or
  /// required. The line is the BALL's:
  /// through its predicted catch position along its direction of travel at
  /// t_c, as the catch-core solve takes them. A stop-core replan keeps the
  /// line of the segment the RT follows (its source). A solve whose line
  /// cannot be built is withheld (MpcSegmentPlanner, mpc_segment_planner.hpp), never run
  /// on a default line.
  double w_perp{0.0};
  /// `cost.w_path` [1/m²], in [0, kMpcSegmentStopPathWeightMax] — the
  /// closing-window path term: on the pre-catch nodes inside the hand's
  /// closing window [t_cmd − h/2, t_cmd + T_close,tot], the catch frame's
  /// distance from the ball's predicted path near where the reference puts the
  /// hand there is penalised (MpcSegmentPlanner, mpc_segment_planner.hpp).
  /// 0 (the default) = off; above 0 the planner needs the hand's closing
  /// timing and refuses to configure without it.
  double w_path{0.0};
  /// `cost.angular_momentum.{w_pre, w_post, scale}`: the centroidal
  /// angular-momentum rate, ½ Σ_k W(k)/s² ‖k̇_G,k‖², with W = w_pre before
  /// the catch node and w_post from it on, s
  /// [N·m] > 0. Both weights 0 (the default) = off. It reads every joint of
  /// the segment model, so a group a plan may leave out needs a rest weight
  /// (the binding checks: MpcSegmentLeftFreeRefusal).
  double ang_w_pre{0.0};
  double ang_w_post{0.0};
  double ang_scale{1.0};
  /// `catch.axis_theta_max` [rad], in (0, π) — the largest axis error of the
  /// reference the approach-axis term is linearised at.
  double axis_theta_max{1.5707963267948966};
  /// `linearization.delta_tr` [rad] — trust-region half-width, finite > 0 (the
  /// core also takes +inf; a profile does not). `m_q` must stay below it.
  double delta_tr{0.1};
  /// `linearization.reference_rest_tol` — |q̇̄_N|, |q̈̄_N| bound of a supplied
  /// reference; above `solver.eps_abs`.
  double reference_rest_tol{1e-4};
  /// `linearization.ref_speed_fraction` ∈ (0, kMinJerkPeakFactor] — the first
  /// solve's reference (a rest-to-rest minimum-jerk reach per joint) is
  /// shortened where its peak speed would pass this fraction of the velocity
  /// box η_v·q̇_max. Above 1 the reference may run faster than the box: the
  /// trust region lets the QP bend it back, and a reference that stops short
  /// of the catch pose is what withholds a reachable catch (#819). At the
  /// upper bound the reach is never shortened while the box can make it at
  /// all (T_v ≤ t_span). How far above 1 still solves is bounded by
  /// `delta_tr`, not by this range: the bend-back needs the reference's area
  /// over the box within 2·delta_tr, which grows with the joint's box and the
  /// span — the parser cannot check it (it knows neither the span nor the
  /// joint). A value past it turns the long reaches into failed solves
  /// (#819, offline, δ 0.1 and a 0.6 s span: most first solves fail from 1.3
  /// on one shipped arm and from 1.6 on the other).
  double ref_speed_fraction{0.9};
  /// `solver.max_iter` · `max_iter_in` (≥ 1) · `eps_abs` (> 0) · `eps_rel`
  /// (≥ 0): the QP's tolerances. Preconditioner and backend stay in code.
  int solver_max_iter{60};
  int solver_max_iter_in{100};
  /// `solver.max_iter_warm` (≥ 0; 0 = none): the outer-iteration cap of a main
  /// QP that starts warm, after which it is run again cold under max_iter
  /// (MpcSegmentCoreParams::solver_max_iter_warm — the measurement is noted
  /// in the shipped profiles).
  int solver_max_iter_warm{0};
  double solver_eps_abs{1e-6};
  double solver_eps_rel{0.0};
  /// `solver.eps_primal_inf` (≥ 0): the threshold of ProxQP's approximate
  /// primal-infeasibility test (tsid::QPSolverConfig::eps_primal_inf). It
  /// decides both ways — a larger value reports feasible QPs whose
  /// multipliers grow fast as infeasible (#880: a degenerate rest solve at a
  /// gravity-free pose), a smaller one lets an infeasible QP run to max_iter.
  /// The default and the shipped profiles hold 0 with max_iter 60 (the core's
  /// own values, MpcSegmentCoreParams::solver — the measurement is noted there).
  double solver_eps_primal_inf{0.0};
  /// Whether the profile set `horizon` itself: the code default above is the
  /// stop-only horizon, not the shipped pre-catch grid's, and the configure
  /// warns when the MPC segment planner runs on it.
  bool horizon_explicit{false};

  [[nodiscard]] std::int64_t DtNs() const noexcept {
    return static_cast<std::int64_t>(std::llround(dt_s * 1e9));
  }

  [[nodiscard]] std::int64_t DtPreNs() const noexcept {
    return static_cast<std::int64_t>(std::llround(dt_pre_s * 1e9));
  }
};

/// Move-blocking pattern of replan instance k (N' = n_nodes − k): starting from
/// `p.blocks`, take one node off the LARGEST block k times (the last one among
/// equals), dropping a block that reaches zero. The early, fine blocks — where
/// the stop's jerk lives — keep their resolution. {1,1,2,2,4,4} gives
/// {1,1,2,2,4,3} {1,1,2,2,3,3} {1,1,2,2,3,2} {1,1,2,2,2,2} for k = 1..4.
/// @return false when k is outside [0, n_nodes) or the pattern would drop
///         below B = 3 (the core's freedom rule).
[[nodiscard]] bool MpcSegmentBlocksFor(const MpcSegmentPlannerParams& p, int k,
                                       std::array<int, kMaxSegmentNodes>& blocks,
                                       int& n_blocks) noexcept;

/// @brief The same rule from any stop-part partition `base` (its first
///        `n_base` entries, Σ = n_nodes) — a joint group's own.
[[nodiscard]] bool MpcSegmentBlocksFor(const std::array<int, kMaxSegmentNodes>& base, int n_base,
                                       int n_nodes, int k,
                                       std::array<int, kMaxSegmentNodes>& blocks,
                                       int& n_blocks) noexcept;

/// @brief The stop-part partition group `g` starts from: its `blocks.stop`,
///        else `horizon.blocks`.
void MpcSegmentGroupStopBase(const MpcSegmentPlannerParams& p, int g,
                             std::array<int, kMaxSegmentNodes>& base, int& n_base) noexcept;

struct ScoreWeights {
  double w_sigma{1.0};  ///< σ_max / r_cap
  double w_t{1.0};      ///< max t_min / (t_k − now − T_arm)
  double w_q{0.1};      ///< ‖q* − q_n‖²
  double w_late{0.0};   ///< (t_k,max − t_k): > 0 prefers a late catch
  double w_gamma{5.0};  ///< −γ_f: > 0 prefers a soft catch
  /// `planner.search.grid.score.penalty` — added once per failed RANK gate. It
  /// must dominate the continuous terms or a failed gate is a rounding error.
  double penalty{10.0};
};

struct PlannerParams {
  // ── Thread ─────────────────────────────────────────────────────────────────
  /// `planner.enabled` — spawn the planner thread at activation.
  bool enabled{false};
  /// `planner.wake_timeout_s` [s] — the re-plan interval: with no new
  /// trajectory, the planner plans again this long after its last plan
  /// started (against the RT state, which moves).
  double wake_timeout_s{0.05};
  /// `planner.poll_period_s` [s] — the thread's own timer: it wakes this often
  /// and plans only for a new trajectory or a lapsed re-plan interval.
  /// In [kPlannerPollPeriodMinS, min(kPlannerPollPeriodMaxS, wake_timeout_s)].
  double poll_period_s{0.002};
  /// `planner.search.grid.budget_s` [s] — one cycle's compute budget.
  double budget_s{0.020};
  /// `planner.wait_pose` [rad] — IK seed, ARM joint (device) order. 0 = absent.
  std::array<double, kMaxPlanNv> wait_pose{};
  std::int32_t wait_pose_n{0};
  /// `planner.wait_pose_source`: where the wait pose the trial
  /// homes to and seeds the IK from comes from. `kYaml` = `wait_pose` above.
  /// `kCurrent` = the arm's measured pose on the first readable tick of each
  /// activation ("the pose the arm was switched in at"); `wait_pose` stays the
  /// configure-time seed and the fallback when that pose is refused.
  enum class WaitPoseSource : std::uint8_t { kYaml = 0, kCurrent = 1 };
  WaitPoseSource wait_pose_source{WaitPoseSource::kYaml};
  /// `planner.groups` (joint_groups.hpp): the arm device's joint
  /// groups the segment blocks weight and block by name, as written. Empty =
  /// one group of every joint. Resolved against the device's joint names by
  /// the binding (ResolveJointGroups) — this parser does not know them.
  std::vector<JointGroupSpec> groups;
  /// `planner.provisional` (same shape as `reference.provisional`):
  /// the block as a whole is provisional — sim warns, a real arm is parked.
  bool provisional{true};

  // ── Search ─────────────────────────────────────────────────────────────────
  /// `planner.sub_model` — the model the SEGMENTS are planned and followed on:
  /// every joint of the arm device, with the catch frame in it. The robot
  /// config's `urdf.sub_models` entry of that name, else its `urdf.tree_models`
  /// entry (a device that is a tree, not a chain). Empty = unset.
  std::string sub_model;
  /// `planner.search.sub_model` — the model the SEARCH runs on, when that is
  /// not `sub_model`: a `urdf.sub_models` entry (a chain, root link → tip link)
  /// whose joints are some of the arm device's and whose tip link is the
  /// parent of the catch frame. The search then ranks candidates on that chain
  /// alone and a segment planner on `sub_model` widens what it chose. Empty
  /// (the key absent) = `sub_model`: one model for both.
  std::string search_sub_model;
  /// `planner.search.grid.max_ik` — IK candidates per cycle after the pre-filter.
  int max_ik{8};
  /// `planner.search.grid.slice.dt` [s] — candidate spacing; the vision grid is thinned to
  /// it (never interpolated).
  double slice_dt{0.05};
  /// `planner.search.grid.slice.t_lead_min` [s]; NaN = "equal to freeze.T_freeze".
  double slice_t_lead_min{std::numeric_limits<double>::quiet_NaN()};
  /// `planner.search.grid.slice.t_max` [s] — the latest candidate, from now.
  double slice_t_max{0.95};
  /// `planner.search.grid.time.margin` [s] — T_margin of ReachTimeFeasible.
  double time_margin{0.03};
  /// `planner.search.grid.n_settle` — snapshots to skip after a track change.
  int n_settle{3};
  /// `planner.search.grid.unc.kappa_sigma` — the uncertainty rank gate's κ_σ.
  double kappa_sigma{0.3};
  /// `planner.search.grid.gamma.margin` [m/s] (JudgeRankGates).
  double gamma_margin{0.1};
  /// `planner.search.grid.gamma.unit_speed_damping` — λ of the DLS unit-speed solve behind
  /// v_dir,max (DirectionalSpeedMax), in (0, 1]. The offline map reads the same key
  /// (catch_gate_map) so the two cannot differ.
  double unit_speed_damping{1e-3};
  /// The γ rollout (gamma_rollout.hpp): `planner.search.grid.gamma.grid` (γ_f
  /// candidates), `window_grid` [s] (T_w candidates), `eta_a`, `eps_term` [m],
  /// and the coarse screening step `planner.search.grid.rollout.dt_coarse` [s].
  std::array<double, kPlannerMaxGammaGrid> gamma_grid{0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  std::size_t gamma_grid_n{7};
  std::array<double, kPlannerMaxWindowGrid> window_grid{0.3, 0.45, 0.6};
  std::size_t window_grid_n{3};
  double eta_a{0.8};
  double eps_term{0.002};
  double rollout_dt_coarse{0.01};
  /// `planner.search.grid.budget.*` (CatchErrorSigma). σ_trk and δ are 0 until measured on
  /// hardware.
  double n_sigma{2.0};
  double sigma_trk{0.0};
  double clock_err{0.0};
  /// `planner.search.grid.hand.d_eff` / `r_cap` [m] — the γ window's and the budget's hand
  /// constants (first runtime consumer). NaN = unset.
  double d_eff{std::numeric_limits<double>::quiet_NaN()};
  double r_cap{std::numeric_limits<double>::quiet_NaN()};
  /// `planner.search.grid.switch.*` — the plan switching rule. `eta_jump`: the
  /// fraction of the reference's `a_max` a switch may step u_des by (the
  /// removed distance limits `e_jump_max` / `ed_jump_max` are refused).
  double switch_delta_j{0.1};
  double switch_eta_jump{0.25};
  /// `planner.search.grid.switch.samples` in [2, kSwitchSamplesMax] — instants of the followed ramp
  /// the switch step bound is taken the worst over (the code divides by samples − 1).
  int switch_samples{9};
  /// `planner.freeze.T_freeze` [s] — the replacement freeze. NaN = unset.
  double t_freeze{std::numeric_limits<double>::quiet_NaN()};
  /// `planner.freeze.t_stop_plan` [s], ≥ T_freeze: while the RT follows a plan
  /// on a segment planner's segments, the search goes on running until the
  /// followed plan's catch instant is this close — then only the segment is
  /// replanned. Absent from the YAML it is T_freeze (the parser fills it in).
  /// NaN = the search does not run at all while a plan is followed: the value
  /// of a PlannerParams no parser filled, and of an unset T_freeze.
  double t_stop_plan{std::numeric_limits<double>::quiet_NaN()};
  /// `prediction.dt_expected` [s] — the period predictions arrive at, filled
  /// by the binding (it is not a `planner.*` key and no parser here reads it).
  /// A wake that searches while a plan is followed runs the segment's replan
  /// behind the search, and the two have to fit one such period: the search
  /// is then capped at this minus the segment planner's replan budget. NaN (or
  /// not positive) = no cap.
  double dt_expected{std::numeric_limits<double>::quiet_NaN()};
  /// `planner.search.grid.score.*` (the score of grid_catch_search.hpp).
  ScoreWeights score{};

  // ── Segment MPC ────────────────────────────────────────────────────────────
  /// `planner.segment.mpc.*`. Absent = the defaults.
  MpcSegmentPlannerParams mpc_segment{};

  /// The candidate lead floor actually used: t_lead_min, or T_freeze.
  [[nodiscard]] double LeadMin() const noexcept {
    return slice_t_lead_min == slice_t_lead_min ? slice_t_lead_min : t_freeze;
  }
};

/// Which functions' maps ParsePlannerParams opens (the header's "WHOSE KEYS ARE
/// READ"). The default opens every one — what a caller with no configuration
/// to select from wants (a test of one map, a tool that lists the keys).
struct PlannerKeySelection {
  bool search_grid{true};  ///< `planner.search.grid.*`
  bool segment_mpc{true};  ///< `planner.segment.mpc.*`
};

/// Parse `planner.*` from the `catching:` tree root (the same node
/// ParseCatchingParams takes). An absent `planner:` section yields the
/// defaults, and so does a map `selection` leaves closed. Throws `std::invalid_argument` (and only
/// that) on a present but malformed key: a non-map section, a non-bool flag, a number outside its
/// range, a `wait_pose` that is empty / non-finite / longer than `kMaxPlanNv`, a `groups`
/// entry that is not {name, joints} with a unique token name and joints disjoint across groups, a
/// `segment.mpc` horizon whose blocks do not sum to n_nodes, a Δ_s or Δ_pre that is not whole ns, a
/// k_max whose replan patterns would drop below three blocks, or an n_pre_max whose pre-catch nodes
/// or blocks would not fit next to the stop's. The removed `search.grid.workspace` (the catch box)
/// is not read and not refused here: the binding parks on it (kRemovedCatchingKeys).
[[nodiscard]] PlannerParams ParsePlannerParams(const YAML::Node& catching,
                                               const PlannerKeySelection& selection = {});

/// @brief The left-free check of the mpc segment planner (non-RT): its
///        angular-momentum term reads every joint of the segment model, so a group with joints
///        a plan leaves out needs a rest weight (`groups.<name>.w_rest`), or
///        nothing brings those joints back between solves.
/// @param planner      the parsed parameters (the groups' names, the mpc keys)
/// @param groups       `planner.groups` resolved on the arm device
/// @param n_dev        the device's joint count
/// @param plan_joints  the joints a plan of the search model holds (device indices)
/// @return what a configure refuses, naming the group — empty when the term
///         is off or every left-out group has its weight
[[nodiscard]] std::string MpcSegmentLeftFreeRefusal(const PlannerParams& planner,
                                                    const JointGroups& groups, int n_dev,
                                                    JointSet plan_joints);

}  // namespace rtc::catching
