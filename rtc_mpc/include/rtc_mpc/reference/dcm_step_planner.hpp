#ifndef RTC_MPC_REFERENCE_DCM_STEP_PLANNER_HPP_
#define RTC_MPC_REFERENCE_DCM_STEP_PLANNER_HPP_

/// @file dcm_step_planner.hpp
/// @brief When and where the swing foot should land, from the divergent
///        component of motion (DCM) of a two-contact walk — a proposal.
///
/// Pure computation: it reads the contact schedule and the measured motion and
/// changes neither. The phase manager logs the proposal and, with
/// `adjust_timing`, moves the touch-down as it says (@ref LocomotionPhaseManager);
/// nothing follows the position yet. Allocates nothing, throws nothing.
///
/// Linear inverted pendulum with the CoM a height `h` over the stance contact:
/// `ω = √(g/h)`, `ξ = c + ċ/ω`, and while the CoP rests at `p` for `T`
/// `ξ(T) = p + e^{ωT}·(ξ − p)`.
///
/// **The landing.** The swing contact lands at `t_td`; the double support after
/// it lasts `T_d`, the CoP crossing it at a constant rate from `p` (where it is
/// at `t_td`) to the landing `u`. With `κ = (e^{ωT_d} − 1)/(ω·T_d)` the DCM then
/// leaves the double support at `u + e^{ωT_d}(ξ_td − p) − κ(u − p)`. Asking for
/// an offset `β` from `u` there gives
///
///     u = p + G·(ξ_td − p) − b,    G = e^{ωT_d}/κ,    b = β/κ.
///
/// **The offset** `β` is the one from which the steps the schedule holds after
/// this one run at their nominal length. It is folded back from the window's
/// last landing `J`: a landing `j` asks the DCM at its touch-down for the offset
/// `γ_j = (κ_j·d_j + β_{j+1})/e^{ωT_d,j}` from the foot standing then, and the
/// single support before it asks `β_j = e^{−ωT_s,j}·γ_j` of its start. The last
/// one ends midway between the feet, `γ_J = d_J/2` (exact for a stop; where the
/// window cuts a walk off, each step back shrinks the error by
/// `e^{−ω(T_s + T_d)}`, about a tenth). A stop, a turn and a gait change need no
/// case of their own. When this landing is itself the last, `G = 2`, `b = 0`.
///
/// `d_j` is the nominal step on the heading axes at that landing (the measured
/// yaw turned at the commanded rate): forward `v_x·T_j`, lateral
/// `v_y·T_j ± max(step_width, lateral_reach[0] + |v_y|·T_j)` — a side step's
/// closing foot has to stay `lateral_reach[0]` off the other, so its nominal
/// width grows with the speed — `T_j` the time from the landing before (this landing's: the time to
/// the next, or its swing's length when it is the last).
///
/// **The CoP** until the landing is the last plan's, node by node, as an offset
/// from the stance contact (the caller's; clamped to `cop_limit` on the heading
/// axes): a plan that already leans on the sole's edge brings the DCM back, and
/// at the sole's centre that correction would be asked of the step again.
///
/// **The choice.** Candidates bring the landing forward by `a = 0 … max_cut_nodes`
/// nodes, never back. One with `a > 0` needs `min_remaining_nodes` nodes left
/// after the plan that carries it is in force (`handover_nodes` from node 0), a
/// swing of `min_swing_nodes`, and a foot whose peak speed relative to the body
/// is at most `relative_foot_speed_max`: `|1.5·(z − foot)/T_left − v_com|`, the
/// peak of a cubic from rest to rest over the time left, less the CoM's velocity
/// now. The leg moves the foot from the body, so a body moving the foot's way
/// allows a faster foot in the world and one moving against it a slower one.
/// Each one's target is
/// `(w_d·u + w_p·n)/(w_d + w_p)`, `n = p₀ + d_0` the nominal landing, cut to the reach
/// box, at the cost
///
///     J = w_d·|z − u|² + w_p·|z − n|² + w_t·(a·dt)².
///
/// The least cost wins if it saves more than `cut_threshold` over `a = 0`; else,
/// and when no other candidate is allowed, the schedule stands. The decision
/// says which limit refused which candidate (`StepDecision::refused_*`) and whose
/// target the box cut (`reach_*`).
///
/// YAML schema (`step_planner:`, every key required):
/// ```yaml
/// enabled: false            # compute and log the proposal
/// adjust_timing: false      # and bring the touch-down forward by it; needs `enabled`
/// max_cut_nodes: 5          # [nodes] 0 … kMaxStepCutNodes, each time (min_swing_nodes bounds the
/// sum) handover_nodes: 2         # [nodes] ≥ 0 — from the state to the plan in force
/// min_remaining_nodes: 4    # [nodes] ≥ 1 — left of the swing after that
/// min_swing_nodes: 8        # [nodes] ≥ 1
/// weight_dcm: 25.0          # [1/m²] > 0
/// weight_position: 1.0      # [1/m²] > 0
/// weight_time: 0.24         # [1/s²] ≥ 0
/// cut_threshold: 0.1        # [-] ≥ 0
/// step_width: 0.14          # [m] > 0 — the walk's own, at no lateral speed
/// forward_reach: 0.45       # [m] > 0 — from the stance contact, either way
/// lateral_reach: [0.13, 0.45] # [m] 0 < least < most, to the swing's side
/// cop_limit: [0.07, 0.02]   # [m] ≥ 0 — forward, lateral
/// relative_foot_speed_max: 3.2 # [m/s] > 0 — horizontal, relative to the CoM
/// ```

#include "rtc_mpc/reference/contact_schedule.hpp"
#include "rtc_mpc/reference/step_decision.hpp"
#include "rtc_mpc/types/mpc_solution_types.hpp"

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace rtc::mpc {

/// @brief Most nodes a landing can be brought forward by.
inline constexpr int kMaxStepCutNodes = 16;

/// @brief The `step_planner:` section (file comment).
struct StepPlannerConfig {
  bool enabled{false};
  bool adjust_timing{false};
  int max_cut_nodes{0};
  int handover_nodes{0};
  int min_remaining_nodes{1};
  int min_swing_nodes{1};
  double weight_dcm{0.0};
  double weight_position{0.0};
  double weight_time{0.0};
  double cut_threshold{0.0};
  double step_width{0.0};
  double forward_reach{0.0};
  std::array<double, 2> lateral_reach{};
  std::array<double, 2> cop_limit{};
  double relative_foot_speed_max{0.0};
};

enum class StepPlannerError {
  kNoError = 0,
  kNotAMap,
  kUnknownKey,
  kMissingKey,
  kWrongType,  ///< a value of the wrong kind (a node count that is not whole too)
  kNonFinite,
  kOutOfRange,  ///< a value outside the schema's range
};

/// @brief Parse the section. `out` is written only on `kNoError`. Configure time.
[[nodiscard]] StepPlannerError LoadStepPlannerConfig(const YAML::Node& node,
                                                     StepPlannerConfig& out) noexcept;

/// @brief One tick's inputs. Positions and velocities on world axes.
struct StepPlannerInput {
  double t{0.0};         ///< [s] the state's time, on the schedule's clock
  double lift_off{0.0};  ///< [s] when the swing under way started
  double heading{0.0};   ///< [rad] the measured base yaw
  double v_x{0.0};       ///< [m/s] the command, heading axes
  double v_y{0.0};       ///< [m/s]
  double omega_z{0.0};   ///< [rad/s]
  Eigen::Vector3d com{Eigen::Vector3d::Zero()};
  Eigen::Vector2d com_velocity{Eigen::Vector2d::Zero()};
  std::array<Eigen::Vector3d, 2> contact{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  /// +1 when contact 0 stands on the left (+y) of contact 1, −1 on its right.
  double contact0_side{1.0};
  double node_time{0.0};  ///< [s] ≤ `t`: the horizon's node 0, where `cop` starts
  /// The CoP's offset from the stance contact over
  /// `[node_time + k·dt, node_time + (k + 1)·dt)`.
  std::array<Eigen::Vector2d, kMaxHorizon> cop{};
  std::size_t n_cop{0};  ///< entries given; past them 0
};

/// @brief The planner (file comment): a configuration and the node spacing.
class DcmStepPlanner {
 public:
  /// @brief `dt` [s] finite and > 0. false (nothing changes) otherwise.
  [[nodiscard]] bool Init(const StepPlannerConfig& cfg, double dt) noexcept;

  /// @brief The proposal for the swing under way at `in.t`. With `kTooLate` it
  ///        is the schedule's own landing (cut 0); with any other `why` but
  ///        `kProposed` there is none (every value "no value").
  [[nodiscard]] StepDecision Plan(const ContactSchedule& schedule,
                                  const StepPlannerInput& in) const noexcept;

  [[nodiscard]] const StepPlannerConfig& config() const noexcept { return cfg_; }

 private:
  StepPlannerConfig cfg_{};
  double dt_{0.0};
};

}  // namespace rtc::mpc

#endif  // RTC_MPC_REFERENCE_DCM_STEP_PLANNER_HPP_
