#pragma once

#include <cstdlib>
#include "common/ros/params.h"
#include "height_mapping/core/core.h"

namespace height_mapping_ros {

namespace height_mapper {
// Parameters under "height_mapper." (ROS 1: ~height_mapper/...)
inline height_mapping::HeightMapper::Config loadConfig(rclcpp::Node &n, const std::string &ns = "height_mapper.") {
  height_mapping::HeightMapper::Config cfg;
  cfg.estimator_type = ros2_params::get(n, ns + "estimator_type", "KalmanFilter");
  cfg.frame_id = ros2_params::get(n, ns + "frame_id", "map");
  cfg.map_length_x = ros2_params::get(n, ns + "map_length_x", 10.0);
  cfg.map_length_y = ros2_params::get(n, ns + "map_length_y", 10.0);
  cfg.grid_resolution = ros2_params::get(n, ns + "grid_resolution", 0.1);
  cfg.min_height = ros2_params::get(n, ns + "min_height_threshold", -0.2);
  cfg.max_height = ros2_params::get(n, ns + "max_height_threshold", 1.5);
  return cfg;
}
} // namespace height_mapper

namespace global_mapper {
// Parameters under "global_mapper."
inline GlobalMapper::Config loadConfig(rclcpp::Node &n, const std::string &ns = "global_mapper.") {
  GlobalMapper::Config cfg;
  cfg.estimator_type = ros2_params::get(n, ns + "estimator_type", "KalmanFilter");
  cfg.frame_id = ros2_params::get(n, ns + "frame_id", "map");
  cfg.map_length_x = ros2_params::get(n, ns + "map_length_x", 200.0);
  cfg.map_length_y = ros2_params::get(n, ns + "map_length_y", 200.0);
  cfg.grid_resolution = ros2_params::get(n, ns + "grid_resolution", 0.1);
  cfg.min_height = ros2_params::get(n, ns + "min_height_threshold", -0.2);
  cfg.max_height = ros2_params::get(n, ns + "max_height_threshold", 1.5);
  const char *user_env = std::getenv("USER");
  std::string default_dir = std::string("/home/") + (user_env ? user_env : "unknown") + "/Downloads";
  cfg.map_save_dir = ros2_params::get(n, ns + "map_save_dir", default_dir);
  return cfg;
}
} // namespace global_mapper

} // namespace height_mapping_ros
