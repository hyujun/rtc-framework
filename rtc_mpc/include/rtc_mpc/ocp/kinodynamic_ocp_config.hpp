#ifndef RTC_MPC_OCP_KINODYNAMIC_OCP_CONFIG_HPP_
#define RTC_MPC_OCP_KINODYNAMIC_OCP_CONFIG_HPP_

/// @file kinodynamic_ocp_config.hpp
/// @brief The static configuration of @ref KinodynamicOCP — horizon, step,
///        integrator and every cost weight — and its YAML loader.
///
/// YAML schema (`mpc.kinodynamic:`; every key required, an unknown key
/// refused, every weight finite and `≥ 0`):
/// ```yaml
/// kinodynamic:
///   horizon_nodes: 32        # int in [1, kMaxHorizon]: stages; the horizon has
///                            # horizon_nodes + 1 state nodes
///   dt: 0.035                # [s] > 0: node spacing
///   integrator: semi_implicit_euler   # or rk2
///   terminal_scaling: 4.0    # ≥ 0: terminal weight = terminal_scaling · terminal_weights
///   state_weights:           # one stage's state weight, on the tangent [δq; δv]
///     base_position: [wx, wy, wz]          # free-flyer tangent (pinocchio difference,
///     base_orientation: [wr, wp, wy]       # LOCAL); roll, pitch, yaw (tangent order)
///     joints: {<joint>: w}                 # joint position
///     base_linear_velocity: [wx, wy, wz]   # base LOCAL
///     base_angular_velocity: [wx, wy, wz]  # base LOCAL
///     joint_velocities: {<joint>: w}
///   terminal_weights: {...}  # the state_weights schema
///   input_weights:
///     contact_force: [wx, wy, wz]          # every contact (world axes)
///     contact_moment: [wx, wy, wz]         # every 6-D contact (world axes)
///     joint_accelerations: {<joint>: w}
///   contact_tracking:        # every contact's 18 rows, by its phase
///     swing:                 # (ContactTrackingResidual: the z entries of position,
///       position: [wx, wy, wz]            # linear_velocity and linear_acceleration
///       orientation: [wx, wy, wz]         # act through the whole swing, the rest
///       linear_velocity: [wx, wy, wz]     # × the node's impact_proximity)
///       angular_velocity: [wx, wy, wz]
///       linear_acceleration: [wx, wy, wz]
///       angular_acceleration: [wx, wy, wz]
///     stance: {...}          # the swing schema; velocity and acceleration to zero
///   constraints:             # the soft limits (barrier costs; no hard constraint)
///     friction:              # every contact, world axes (ContactWrenchConeResidual)
///       mu: 0.4              # > 0
///       grip_force: 0.0      # [N] ≥ 0
///       regularization: 25.0 # ε [N²] > 0
///       barrier_mu: 0.2      # relaxed log barrier on the margin [N]; > 0
///       barrier_delta: 5.0   # [N] > 0
///     contact_rectangle:     # CoP bounds on each 6-D contact frame's x-y plane [m];
///       x_min: -0.09         # must contain the frame origin:
///       x_max: 0.09          # x_min < 0 < x_max, y_min < 0 < y_max
///       y_min: -0.03
///       y_max: 0.03
///       barrier_mu: 0.6      # relaxed log barrier on the margins [N·m]; > 0
///       barrier_delta: 0.03  # [N·m] > 0
///     joint_limits: {mu: 1200.0, delta: 0.1}   # barrier on the model's limits; δ > 0
///     collision:             # sphere-pair barrier, active outside full stance
///       enabled: false
///       mu: 1500.0
///       delta: 0.04          # > 0
///       pairs:               # frames of the model; offsets in the frame [m]
///         - {frame_a: <frame>, offset_a: [x, y, z], radius_a: r,
///            frame_b: <frame>, offset_b: [x, y, z], radius_b: r}
///     self_collision:        # OPTIONAL — absent: off. Capsule-pair barrier
///                            # (CapsuleBarrierCost, one per activation in use)
///       capsules_file: /abs/path/capsules.yaml  # absolute (the integration layer
///                            # resolves it); a rtc_urdf_bridge CapsuleModel spec
///       groups:              # spec `pair_groups` names; a group not listed is off
///         <group>: {enabled: true, mu: 1500.0, delta: 0.01, margin: 0.0}
///                            # mu > 0, delta > 0 [m], margin ≥ 0 [m] (optional,
///                            # default 0): the barrier acts on d − margin.
///                            # activation (optional, default always): `always`
///                            # — every node; `contact_released` — only a node
///                            # with a contact out of stance, as `collision`
/// ```
///
/// Joints are named (ARCH-1): every joint of the model after its free-flyer
/// root must have an entry in each of the three joint maps; a name the model
/// does not have is ignored (one file serves models that lock different
/// joints). The loader lays the weights onto the model's tangent and input
/// layout (`WbLayout`), so a config belongs to the model it was loaded for.
///
/// Every value of `constraints:` is finite; the ones marked `> 0` refuse 0
/// (a zero regularisation has no cone derivative at the apex, a zero `δ`
/// divides); the rest refuse negatives. The model's joint
/// limits are checked too: a limited one-entry joint with `lower ≥ upper` is
/// refused. Collision frames are model frame names; one the model lacks is
/// refused, whether or not `enabled`. Likewise every `self_collision` group,
/// enabled or not, must be in the spec and bind on the model (its capsules'
/// links present, exactly the spec's pairs); the spec file is read at load.
///
/// Configure time: the loader allocates and never throws.

#include "rtc_mpc/dynamics/kinodynamic_dynamics.hpp"
#include "rtc_mpc/model/robot_model_handler.hpp"
#include "rtc_mpc/ocp/barrier_costs.hpp"
#include "rtc_mpc/ocp/capsule_barrier_cost.hpp"
#include "rtc_mpc/ocp/contact_constraints.hpp"
#include "rtc_mpc/ocp/contact_tracking_residual.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <Eigen/Core>
#pragma GCC diagnostic pop

#include <yaml-cpp/yaml.h>

#include <memory>
#include <string>
#include <vector>

namespace rtc::mpc {

/// @brief Why @ref LoadKinodynamicOCPConfig refused a node.
enum class KinodynamicOCPConfigError {
  kNoError = 0,
  kModelNotInitialised,    ///< the handler has not been initialised
  kFixedBase,              ///< the model's root is not a free-flyer (6 base velocities)
  kNotAMap,                ///< the section, or one of its maps, is not a map
  kUnknownKey,             ///< a key the schema does not have
  kMissingKey,             ///< a required key is absent or null
  kWrongType,              ///< a value of the wrong kind or length
  kNonFinite,              ///< a NaN or infinite number
  kNegativeWeight,         ///< a weight, gain, barrier μ, radius or grip force (or
                           ///< `terminal_scaling`) below 0
  kInvalidHorizon,         ///< `horizon_nodes` outside `[1, kMaxHorizon]`
  kInvalidDt,              ///< `dt` not positive
  kUnknownIntegrator,      ///< an integrator name other than the two
  kMissingJoint,           ///< a model joint with no entry in a joint map
  kNonPositive,            ///< a `constraints:` value that must be > 0 is not
  kInvalidRectangle,       ///< a contact rectangle that does not contain its origin
  kUnknownFrame,           ///< a collision frame the model does not have
  kInvalidJointLimit,      ///< a limited one-entry model joint with lower ≥ upper
  kRelativeCapsulesPath,   ///< `self_collision.capsules_file` is not an absolute path
  kCapsuleSpecUnreadable,  ///< the capsule spec file is missing, unparsable or invalid
  kUnknownPairGroup,       ///< a `self_collision` group the spec's `pair_groups` lacks
  kCapsuleBindFailed,      ///< a `self_collision` group does not bind on the model
  kUnknownActivation,      ///< a `self_collision` group's `activation` is not one of the two
};

/// @brief One group of `constraints.self_collision.groups`.
struct SelfCollisionGroupConfig {
  std::string name;  ///< a `pair_groups` name of the spec
  bool enabled{false};
  PolynomialBarrier barrier{};  ///< μ > 0, δ > 0 [m]
  double margin{0.0};           ///< s ≥ 0 [m]
  CapsuleBarrierActivation activation{CapsuleBarrierActivation::kAlways};
};

/// @brief `constraints.self_collision` (absent: `any_enabled` false, no spec).
struct SelfCollisionConfig {
  std::string capsules_file{};                                      ///< absolute, as read
  std::shared_ptr<const rtc_urdf_bridge::CapsuleModel> capsules{};  ///< the spec read from it
  std::vector<SelfCollisionGroupConfig> groups{};                   ///< as listed, enabled or not
  bool any_enabled{false};  ///< a group is enabled: the OCP adds a cost

  /// @return the enabled groups of @p activation as the cost takes them
  ///         (listed order; empty: the OCP adds no cost for it). Allocates.
  [[nodiscard]] std::vector<CapsuleBarrierGroup> EnabledGroups(
      CapsuleBarrierActivation activation) const;

  /// @return one line saying what the section does: `self_collision: on`
  ///         then each enabled group's pair count, μ, δ and margin (and
  ///         `contact_released` for a group of that activation), or
  ///         `self_collision: off`. A consumer's evidence that a config
  ///         reached it. Allocates.
  [[nodiscard]] std::string Describe() const;
};

/// @brief The `constraints:` section, laid onto one model.
struct KinodynamicConstraintsConfig {
  FrictionCone friction{};
  RelaxedLogBarrier friction_barrier{};
  ContactRectangle contact_rectangle{};
  RelaxedLogBarrier cop_barrier{};
  PolynomialBarrier joint_limits{};
  bool collision_enabled{false};
  PolynomialBarrier collision{};
  std::vector<SpherePair> collision_pairs{};  ///< frames resolved in the model
  SelfCollisionConfig self_collision{};
};

/// @brief What @ref KinodynamicOCP is built with, laid onto one model.
struct KinodynamicOCPConfig {
  int horizon_nodes{0};  ///< stages; the horizon has `horizon_nodes + 1` state nodes
  double dt{0.0};        ///< [s] node spacing
  KinodynamicIntegrator integrator{KinodynamicIntegrator::kSemiImplicitEuler};
  double terminal_scaling{0.0};
  Eigen::VectorXd state_weights{};     ///< `2·nv` — the tangent `[δq; δv]`
  Eigen::VectorXd terminal_weights{};  ///< `2·nv` — before `terminal_scaling`
  Eigen::VectorXd input_weights{};     ///< `nu` — the `WbLayout` input
  /// One contact's rows `[p; e_R; v; ω; a; α]` by phase, the same for every
  /// contact.
  ContactTrackingWeights contact_tracking{ContactTrackingWeights::Rows::Zero(),
                                          ContactTrackingWeights::Rows::Zero()};
  KinodynamicConstraintsConfig constraints{};
};

/// @brief Read `mpc.kinodynamic:` (the file comment's schema) for @p model.
/// @param node   the `kinodynamic:` map itself
/// @param model  an initialised floating-base handler
/// @param out    written only on success
[[nodiscard]] KinodynamicOCPConfigError LoadKinodynamicOCPConfig(
    const YAML::Node& node, const RobotModelHandler& model, KinodynamicOCPConfig& out) noexcept;

}  // namespace rtc::mpc

#endif  // RTC_MPC_OCP_KINODYNAMIC_OCP_CONFIG_HPP_
