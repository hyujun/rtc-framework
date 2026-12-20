#include "integrated_bringup/support/mpc_self_collision.hpp"

#include "integrated_bringup/support/demo_shared_config.hpp"
#include "rtc_mpc/ocp/kinodynamic_ocp_config.hpp"

#include <cstddef>
#include <cstdio>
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

std::string DescribeSelfCollision(const rtc::mpc::SelfCollisionConfig& sc) {
  if (!sc.any_enabled || !sc.capsules) {
    return "self_collision: off";
  }
  std::string line = "self_collision: on";
  for (const rtc::mpc::SelfCollisionGroupConfig& g : sc.groups) {
    if (!g.enabled) {
      continue;
    }
    const auto index = sc.capsules->FindPairGroup(g.name);
    const std::size_t pairs = index ? sc.capsules->NumGroupPairs(*index) : 0U;
    char buf[160];
    std::snprintf(buf, sizeof(buf), " | %s: %zu pairs, mu %.6g, delta %.6g m, margin %.6g m",
                  g.name.c_str(), pairs, g.barrier.mu, g.barrier.delta, g.margin);
    line += buf;
  }
  return line;
}

}  // namespace integrated_bringup
