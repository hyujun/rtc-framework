#pragma once

// The parts the catching controller rigs share: the prediction publisher and
// the two-device measured state. What a rig does differently on purpose (clock,
// device configs, profile tweaks) stays in the suite.

#include "rtc_base/types/types.hpp"

#include <rclcpp/executors.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <string>

namespace integrated_bringup::testfx {

/// The fixtures' prediction publisher and the executor that delivers it.
inline void StartCloudPublisher(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                                const std::string& topic,
                                rclcpp::executors::SingleThreadedExecutor::SharedPtr& executor,
                                rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub) {
  executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node->get_node_base_interface());
  rclcpp::QoS qos{rclcpp::KeepLast(1)};
  qos.best_effort();
  pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(topic, qos);
}

/// Device 0 the arm at `arm`, device 1 the hand at zero; both valid and at rest.
template <std::size_t N>
inline rtc::ControllerState MakeArmHandState(const std::array<double, N>& arm, int hand_dof,
                                             double dt) {
  rtc::ControllerState state{};
  state.num_devices = 2;
  state.dt = dt;
  auto& a = state.devices[0];
  a.num_channels = static_cast<int>(N);
  a.valid = true;
  std::copy(arm.begin(), arm.end(), a.positions.begin());
  auto& h = state.devices[1];
  h.num_channels = hand_dof;
  h.valid = true;
  return state;
}

}  // namespace integrated_bringup::testfx
