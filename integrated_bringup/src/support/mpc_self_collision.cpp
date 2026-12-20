#include "integrated_bringup/support/mpc_self_collision.hpp"

#include "integrated_bringup/support/demo_shared_config.hpp"

#include <string>

namespace integrated_bringup {

YAML::Node WithResolvedSelfCollisionPath(const YAML::Node& mpc_node) {
  const YAML::Node out = YAML::Clone(mpc_node);
  // Const subscripts only: a non-const one creates the key it looks for.
  const YAML::Node kino = out["kinodynamic"];
  if (!kino.IsDefined() || !kino.IsMap()) {
    return out;
  }
  const YAML::Node constraints = kino["constraints"];
  if (!constraints.IsDefined() || !constraints.IsMap()) {
    return out;
  }
  const YAML::Node section = constraints["self_collision"];
  if (!section.IsDefined() || !section.IsMap()) {
    return out;
  }
  YAML::Node file = section["capsules_file"];  // shares the clone's node
  if (file.IsDefined() && file.IsScalar()) {
    file = ResolveShareConfigPath(file.as<std::string>());
  }
  return out;
}

}  // namespace integrated_bringup
