/*
 * confidence_accumulation_node.cpp  (ROS 2 port, CUTE-Planner)
 * Keeps the maximum local 'confidence' per cell in a global 100 m x 100 m map, publishes it and
 * writes it as an EXR image on shutdown.
 */
#include <array>
#include <grid_map_cv/GridMapCvConverter.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "common/ros/params.h"

class ConfidenceAccumulationNode : public rclcpp::Node {
public:
  ConfidenceAccumulationNode() : rclcpp::Node("confidence_accumulation_node") {
    local_map_topic_ = ros2_params::get(*this, "local_map_topic", "/height_mapping/local/map");
    global_frame_ = ros2_params::get(*this, "global_frame", "world");
    output_dir_ = ros2_params::get(*this, "output_dir", "/tmp");
    publish_map_ = ros2_params::get(*this, "publish_global_map", true);
    tf_buf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_ = std::make_unique<tf2_ros::TransformListener>(*tf_buf_);
    const double kLen = 100.0;  // [m] for moon1, moon2 world
    const double kRes = 0.20;   // [m]
    global_map_.setFrameId(global_frame_);
    global_map_.setGeometry(grid_map::Length(kLen, kLen), kRes);
    global_map_.add("confidence", std::numeric_limits<float>::quiet_NaN());
    sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
        local_map_topic_, 10, [this](grid_map_msgs::msg::GridMap::SharedPtr m) { localMapCallback(*m); });
    if (publish_map_) pub_ = create_publisher<grid_map_msgs::msg::GridMap>("/height_mapping/global/confidence_map", 1);
    RCLCPP_INFO_STREAM(get_logger(), "[ConfidenceAccumulationNode] Started. Listening on " << local_map_topic_);
  }
  ~ConfidenceAccumulationNode() override { saveImage(); }

private:
  static constexpr int kBins = 10;
  std::array<uint32_t, kBins> local_bins{};
  std::array<uint64_t, kBins> total_bins_{};
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buf_;
  std::unique_ptr<tf2_ros::TransformListener> tf_;
  std::string local_map_topic_, global_frame_, output_dir_;
  bool publish_map_;
  grid_map::GridMap global_map_;

  void localMapCallback(const grid_map_msgs::msg::GridMap &msg) {
    grid_map::GridMap local_map;
    grid_map::GridMapRosConverter::fromMessage(msg, local_map);
    if (!local_map.exists("confidence")) return;
    Eigen::Isometry3d T_l2g = Eigen::Isometry3d::Identity();
    if (local_map.getFrameId() != global_frame_) {
      try {
        auto tf = tf_buf_->lookupTransform(global_frame_, local_map.getFrameId(), rclcpp::Time(msg.header.stamp),
                                           rclcpp::Duration::from_seconds(0.1));
        T_l2g = tf2::transformToEigen(tf);
      } catch (tf2::TransformException &) {
        return;
      }
    }
    for (grid_map::GridMapIterator it(local_map); !it.isPastEnd(); ++it) {
      const grid_map::Index &l_idx = *it;
      float c_local = local_map.at("confidence", l_idx);
      if (!std::isfinite(c_local)) continue;
      if (0.0f <= c_local && c_local <= 1.0f) {
        int bin = std::min(static_cast<int>(c_local * 10.0f), 9);
        ++local_bins[bin];
        ++total_bins_[bin];
      }
      grid_map::Position p_local;
      local_map.getPosition(l_idx, p_local);
      Eigen::Vector3d p_g = T_l2g * Eigen::Vector3d(p_local.x(), p_local.y(), 0.0);
      grid_map::Index g_idx;
      if (!global_map_.getIndex(grid_map::Position(p_g.x(), p_g.y()), g_idx)) continue;
      float &c_global = global_map_.at("confidence", g_idx);
      c_global = std::isfinite(c_global) ? std::max(c_global, c_local) : c_local;
    }
    if (publish_map_) pub_->publish(*grid_map::GridMapRosConverter::toMessage(global_map_));
  }

  void saveImage() const {
    cv::Mat img32;
    grid_map::GridMapCvConverter::toImage<float, 1>(global_map_, "confidence", CV_32FC1, 0.0, 1.0, img32);
    std::ostringstream ss;
    ss << output_dir_ << "/confidence_bev_" << std::chrono::system_clock::now().time_since_epoch().count() << ".exr";
    cv::imwrite(ss.str(), img32);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConfidenceAccumulationNode>());
  rclcpp::shutdown();
  return 0;
}
