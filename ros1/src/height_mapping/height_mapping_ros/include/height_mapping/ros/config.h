#pragma once

#include <ros/node_handle.h>
#include "height_mapping/core/core.h"

namespace height_mapping_ros {

namespace height_mapper {
static height_mapping::HeightMapper::Config loadConfig(const ros::NodeHandle &nh) {

  height_mapping::HeightMapper::Config cfg;
  nh.param<std::string>("estimator_type", cfg.estimator_type, "KalmanFilter");
  nh.param<std::string>("frame_id", cfg.frame_id, "map");
  nh.param<double>("map_length_x", cfg.map_length_x, 10.0);
  nh.param<double>("map_length_y", cfg.map_length_y, 10.0);
  // nh.param<double>("map_length_x", cfg.map_length_x, 16.0);
  // nh.param<double>("map_length_y", cfg.map_length_y, 16.0); // edit miryeong
  nh.param<double>("grid_resolution", cfg.grid_resolution, 0.1);
  nh.param<double>("min_height_threshold", cfg.min_height, -0.2);
  nh.param<double>("max_height_threshold", cfg.max_height, 1.5);
  // nh.param<double>("min_height_threshold", cfg.min_height, -2);
  // nh.param<double>("max_height_threshold", cfg.max_height, 1); // edit miryeong
  return cfg;
}

} // namespace height_mapper

namespace global_mapper {
inline GlobalMapper::Config loadConfig(const ros::NodeHandle &nh) {

  // std::cout << "1\n";
  GlobalMapper::Config cfg;
  // std::cout << "2\n";
  nh.param<std::string>("estimator_type", cfg.estimator_type, "KalmanFilter");
  // std::cout << "3\n";
  nh.param<std::string>("frame_id", cfg.frame_id, "map");
  // std::cout << "4\n";
  nh.param<double>("map_length_x", cfg.map_length_x, 200.0);
  // std::cout << "5\n";
  nh.param<double>("map_length_y", cfg.map_length_y, 200.0);
  // std::cout << "6\n";
  nh.param<double>("grid_resolution", cfg.grid_resolution, 0.1);
  // std::cout << "7\n";
  nh.param<double>("min_height_threshold", cfg.min_height, -0.2);
  // std::cout << "8\n";
  nh.param<double>("max_height_threshold", cfg.max_height, 1.5);
  // std::cout << "9\n";
  
  // Docker에서 돌리면 USER가 없어서 segmentation fault 날 수 있음!!
  const char* user_env = std::getenv("USER");
  std::string default_dir = "/home/";
  if (user_env) {
    default_dir += user_env;
  } else {
    default_dir += "unknown";  // fallback
  }
  default_dir += "/Downloads";

  nh.param<std::string>(
    "map_save_dir",
    cfg.map_save_dir,
    default_dir
  );
  // std::cout << "10\n";
  return cfg;
}

} // namespace global_mapper

} // namespace height_mapping_ros