#ifndef INTEGRATED_BRINGUP_SUPPORT_MPC_SELF_COLLISION_HPP_
#define INTEGRATED_BRINGUP_SUPPORT_MPC_SELF_COLLISION_HPP_

// ── The walking MPC's `kinodynamic.constraints.self_collision`, wired ────────
//
// rtc_mpc takes the capsule spec path absolute (it knows no profile layout,
// ARCH-1); the profile writes it relative to this package's share `config/`
// (`g1_p1b/collision_capsules.yaml`). Configure-time (non-RT) helpers: the
// locomotion controller resolves the path before its MPC factory reads the
// node, and the tests that load the shipped fragment do the same.

#include <yaml-cpp/yaml.h>

#include <string>

namespace rtc::mpc {
struct SelfCollisionConfig;
}

namespace integrated_bringup {

/// A clone of an `mpc:` node whose `kinodynamic.constraints.self_collision
/// .capsules_file`, when present, is resolved by `ResolveShareConfigPath`. The
/// input is not modified; a node without the key comes back as a plain clone.
[[nodiscard]] YAML::Node WithResolvedSelfCollisionPath(const YAML::Node& mpc_node);

/// One line saying what the loaded section does: the enabled groups with
/// their pair count, mu, delta and margin, or `self_collision: off`. The
/// evidence that an overlay reached the controller. Allocates.
[[nodiscard]] std::string DescribeSelfCollision(const rtc::mpc::SelfCollisionConfig& sc);

}  // namespace integrated_bringup

#endif  // INTEGRATED_BRINGUP_SUPPORT_MPC_SELF_COLLISION_HPP_
