#pragma once
// ROS 2: ROS 1 private sub-namespaces ("~node/lidar_topic") become dotted parameters ("node.lidar_topic").
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace ros2_params {
template <typename T>
T get(rclcpp::Node &node, const std::string &name, const T &default_value) {
  if (!node.has_parameter(name)) return node.declare_parameter<T>(name, default_value);
  return node.get_parameter(name).get_value<T>();
}
inline std::string get(rclcpp::Node &node, const std::string &name, const char *default_value) {
  return get<std::string>(node, name, std::string(default_value));
}
}  // namespace ros2_params
