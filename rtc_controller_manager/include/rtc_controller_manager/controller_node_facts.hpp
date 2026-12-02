#ifndef RTC_CONTROLLER_MANAGER_CONTROLLER_NODE_FACTS_HPP_
#define RTC_CONTROLLER_MANAGER_CONTROLLER_NODE_FACTS_HPP_

/// @file controller_node_facts.hpp
/// @brief Names of the read-only parameters the controller manager declares
///        on each per-controller LifecycleNode to hand it a fact of the
///        manager's own configuration.
///
/// A per-controller node is built without the process's global arguments, so
/// it cannot read the manager's `devices.*` parameters. What a controller has
/// to check against the device configuration is therefore forwarded by name;
/// the name lives here so the manager and its readers share one literal.

#include <string>

namespace rtc {

/// Prefix of the per-group IMU site list: `<prefix>.<group>` is a read-only
/// string array holding `devices.<group>.backend.imu_state.site_names`, in the
/// backend's order (index = IMU site of the group's device state). Declared
/// only for a group whose backend block gives a non-empty list.
inline constexpr const char* kCmImuSiteNamesParamPrefix = "cm_imu_site_names";

/// The parameter name of `group`'s IMU site list on a controller node.
[[nodiscard]] inline std::string CmImuSiteNamesParam(const std::string& group) {
  return std::string(kCmImuSiteNamesParamPrefix) + "." + group;
}

}  // namespace rtc

#endif  // RTC_CONTROLLER_MANAGER_CONTROLLER_NODE_FACTS_HPP_
