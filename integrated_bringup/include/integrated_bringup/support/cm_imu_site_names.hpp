#ifndef INTEGRATED_BRINGUP_SUPPORT_CM_IMU_SITE_NAMES_HPP_
#define INTEGRATED_BRINGUP_SUPPORT_CM_IMU_SITE_NAMES_HPP_

/// @file cm_imu_site_names.hpp
/// @brief The IMU site order of a device group as its backend was configured,
///        read from the fact the controller manager declares on a controller's
///        node, and the comparison a controller makes against its own list.
///
/// A controller indexes the IMU sites of a device state by position, and knows
/// them only by the labels of its own config. The backend's list
/// (`devices.<group>.backend.imu_state.site_names`) fixes what each position
/// holds; the two are one contract in two files. The manager forwards the
/// backend's list (rtc_controller_manager/controller_node_facts.hpp) so the
/// controller can refuse a mismatch at configure instead of reading another
/// site's IMU in silence.
///
/// The read is fail-open: a node without the parameter (no manager built it,
/// or the group's backend lists no IMU site) gives nothing to compare, and the
/// check passes. Nothing here declares the parameter.

#include "rtc_controller_manager/controller_node_facts.hpp"

#include <rclcpp/parameter.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace integrated_bringup {

/// `group`'s IMU site list as the manager declared it, or nothing when the
/// node carries no such string array. Non-RT (configure).
[[nodiscard]] inline std::optional<std::vector<std::string>> CmImuSiteNames(
    const rclcpp_lifecycle::LifecycleNode& node, const std::string& group) noexcept {
  try {
    const std::string name = rtc::CmImuSiteNamesParam(group);
    if (!node.has_parameter(name)) {
      return std::nullopt;
    }
    const rclcpp::Parameter p = node.get_parameter(name);
    if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
      return std::nullopt;
    }
    return p.as_string_array();
  } catch (...) {
    return std::nullopt;
  }
}

/// Why `sites` (the controller's list) is not the backend's list of `group`,
/// element by element — empty when they agree or the node gives nothing to
/// compare. `node` may be null (a controller configured without a node).
[[nodiscard]] inline std::string ImuSiteOrderError(const rclcpp_lifecycle::LifecycleNode* node,
                                                   const std::string& group,
                                                   const std::vector<std::string>& sites) {
  if (node == nullptr) {
    return {};
  }
  const auto backend = CmImuSiteNames(*node, group);
  if (!backend || *backend == sites) {
    return {};
  }
  const auto list = [](const std::vector<std::string>& v) {
    std::string s = "[";
    for (std::size_t i = 0; i < v.size(); ++i) {
      s += (i == 0 ? "" : ", ") + v[i];
    }
    return s + "]";
  };
  return "the IMU sites " + list(sites) + " are not the sites of devices." + group +
         ".backend.imu_state.site_names " + list(*backend) +
         " in that order (index = IMU site of the device state)";
}

}  // namespace integrated_bringup

#endif  // INTEGRATED_BRINGUP_SUPPORT_CM_IMU_SITE_NAMES_HPP_
