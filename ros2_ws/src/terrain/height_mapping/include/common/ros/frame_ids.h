#pragma once

#include <string>
#include "common/ros/params.h"

namespace frame_ids {

inline std::string ROBOT_BASE;
inline std::string MAP;

namespace sensor {
inline std::string LIDAR;
inline std::string RGBD;
} // namespace sensor

// Initialize all frame IDs from ROS parameters (prefix "frame_id.")
inline void loadFromConfig(rclcpp::Node &node, const std::string &ns = "frame_id.") {
  ROBOT_BASE = ros2_params::get(node, ns + "robot", "base_link");
  MAP = ros2_params::get(node, ns + "map", "map");
  sensor::LIDAR = ros2_params::get(node, ns + "lidar_sensor", "");
  sensor::RGBD = ros2_params::get(node, ns + "rgbd_sensor", "");
}
} // namespace frame_ids
