/*
 * height_mapping_node.cpp  (ROS 2 port of CUTE-Planner's height_mapping, Ikhyeon Cho / Korea Univ.)
 * Local height map around the robot from LiDAR (or RGB-D) clouds; publishes /height_mapping/local/map
 * with elevation, variance and the Kalman 'confidence' layer.
 */
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/ros/common.h"
#include "height_mapping/core/core.h"
#include "height_mapping/ros/config.h"

namespace height_mapping_ros {

class HeightMappingNode : public rclcpp::Node {
public:
  struct Config {
    std::string lidarcloud_topic;
    std::string rgbdcloud_topic;
    double pose_update_rate;
    double map_publish_rate;
    bool remove_backward_points;
    bool debug_mode;
    double pose_timeout;  // [s] how long a scan waits for the pose of its time
  } cfg;

  explicit HeightMappingNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : rclcpp::Node("height_mapping_local", options) {
    loadConfig();
    tf_.init(*this);
    initializePubSubs();
    initializeTimers();
    frame_ids::loadFromConfig(*this);
    mapper_ = std::make_unique<height_mapping::HeightMapper>(height_mapper::loadConfig(*this));
    std::cout << "\033[1;33m[height_mapping_ros::HeightMappingNode]: "
                 "Height mapping node initialized. Waiting for scan inputs...\033[0m\n";
  }

private:
  void loadConfig() {
    cfg.lidarcloud_topic = ros2_params::get(*this, "node.lidar_topic", "/velodyne_points");
    cfg.rgbdcloud_topic = ros2_params::get(*this, "node.rgbd_topic", "/camera/pointcloud/points");
    cfg.pose_update_rate = ros2_params::get(*this, "node.pose_update_rate", 15.0);
    cfg.map_publish_rate = ros2_params::get(*this, "node.map_publish_rate", 10.0);
    cfg.remove_backward_points = ros2_params::get(*this, "node.remove_backward_points", false);
    cfg.debug_mode = ros2_params::get(*this, "node.debug_mode", false);
    cfg.pose_timeout = ros2_params::get(*this, "node.pose_timeout", 0.3);
  }

  void initializePubSubs() {
    auto qos = rclcpp::QoS(1);
    sub_lidarscan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cfg.lidarcloud_topic, qos, [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { lidarScanCallback(m); });
    sub_rgbdscan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cfg.rgbdcloud_topic, qos, [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { rgbdScanCallback(m); });
    pub_lidarscan_rasterized_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/local/scan_rasterized_lidar", 1);
    pub_rgbdscan_rasterized_ =
        create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/local/scan_rasterized_rgbd", 1);
    pub_heightmap_ = create_publisher<grid_map_msgs::msg::GridMap>("/height_mapping/local/map", 1);
    if (cfg.debug_mode) {
      pub_debug_lidar_ = create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/local/debug_lidar", 1);
      pub_debug_rgbd_ = create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/local/debug_rgbd", 1);
    }
  }

  // ROS 1 timers were created stopped and started on the first scan; same here (ROS time).
  void initializeTimers() {
    pose_update_timer_ = create_timer(rclcpp::Duration::from_seconds(1.0 / cfg.pose_update_rate).to_chrono<std::chrono::nanoseconds>(),
                                      [this]() { updateMapOrigin(); });
    map_publish_timer_ = create_timer(rclcpp::Duration::from_seconds(1.0 / cfg.map_publish_rate).to_chrono<std::chrono::nanoseconds>(),
                                      [this]() { publishHeightMap(); });
    pose_update_timer_->cancel();
    map_publish_timer_->cancel();
  }

  void startTimers() {
    pose_update_timer_->reset();
    map_publish_timer_->reset();
  }

  void lidarScanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (!lidarscan_received_) {
      frame_ids::sensor::LIDAR = msg->header.frame_id;
      lidarscan_received_ = true;
      startTimers();
      std::cout << "\033[1;32m[height_mapping_ros::HeightMappingNode]: Pointcloud Received! "
                << "Use LiDAR scans for height mapping... \033[0m\n";
    }
    geometry_msgs::msg::TransformStamped lidar2base, base2map;
    // The pose of the scan's own time: an estimator that works on the scan first publishes it later than the scan comes,
    // so the latest one belongs to the scan before (a walking humanoid turns 2 deg in that time).
    if (!tf_.lookupTransform(frame_ids::ROBOT_BASE, frame_ids::sensor::LIDAR, lidar2base) ||
        !tf_.lookupTransformAt(frame_ids::MAP, frame_ids::ROBOT_BASE, msg->header.stamp, base2map, cfg.pose_timeout))
      return;

    auto scan_raw = std::make_shared<pcl::PointCloud<Laser>>();
    pcl::fromROSMsg(*msg, *scan_raw);
    auto scan_filtered = std::make_shared<pcl::PointCloud<Laser>>();
    for (const auto &pt : scan_raw->points) {
      float point_radius = std::sqrt(pt.x * pt.x + pt.y * pt.y);
      if (point_radius > 0.01) scan_filtered->points.push_back(pt);
    }
    scan_filtered->header = scan_raw->header;

    auto scan_preprocessed = processLidarScan(scan_filtered, lidar2base, base2map);
    if (!scan_preprocessed) return;
    auto scan_rasterized = mapper_->heightMapping(scan_preprocessed);
    publishCloud(pub_lidarscan_rasterized_, *scan_rasterized);

    auto sensor2map = TransformOps::multiplyTransforms(base2map, lidar2base);  // map <- base <- lidar
    Eigen::Vector3f sensorOrigin3D(sensor2map.transform.translation.x, sensor2map.transform.translation.y,
                                   sensor2map.transform.translation.z);
    mapper_->raycasting(sensorOrigin3D, scan_preprocessed);
    if (cfg.debug_mode) publishCloud(pub_debug_lidar_, *scan_preprocessed);
  }

  void rgbdScanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (!rgbdscan_received_) {
      rgbdscan_received_ = true;
      startTimers();
      std::cout << "\033[1;33m[height_mapping_ros::HeightMappingNode]: Colored cloud Received! "
                << "Use RGB-D sensors for height mapping... \033[0m\n";
    }
    frame_ids::sensor::RGBD = msg->header.frame_id;
    geometry_msgs::msg::TransformStamped camera2base, base2map;
    if (!tf_.lookupTransform(frame_ids::ROBOT_BASE, frame_ids::sensor::RGBD, camera2base) ||
        !tf_.lookupTransformAt(frame_ids::MAP, frame_ids::ROBOT_BASE, msg->header.stamp, base2map, cfg.pose_timeout))
      return;
    auto scan_raw = std::make_shared<pcl::PointCloud<Color>>();
    pcl::fromROSMsg(*msg, *scan_raw);
    auto scan_processed = processRGBDScan(scan_raw, camera2base, base2map);
    if (!scan_processed) return;
    auto cloud_mapped = mapper_->heightMapping<Color>(scan_processed);
    publishCloud(pub_rgbdscan_rasterized_, *cloud_mapped);
    if (cfg.debug_mode) publishCloud(pub_debug_rgbd_, *scan_processed);
  }

  pcl::PointCloud<Laser>::Ptr processLidarScan(const pcl::PointCloud<Laser>::Ptr &cloud,
                                               const geometry_msgs::msg::TransformStamped &lidar2base,
                                               const geometry_msgs::msg::TransformStamped &base2map) {
    auto cloud_base = PointCloudOps::applyTransform<Laser>(cloud, lidar2base);
    auto cloud_processed = std::make_shared<pcl::PointCloud<Laser>>();
    mapper_->fastHeightFilter(cloud_base, cloud_processed);
    auto range = mapper_->getHeightMap().getLength() / 2.0;
    cloud_processed = PointCloudOps::passThrough<Laser>(cloud_processed, "x", -range.x(), range.x());
    cloud_processed = PointCloudOps::passThrough<Laser>(cloud_processed, "y", -range.y(), range.y());
    // (CUTE leaves the backward-point filter disabled for LiDAR.)
    cloud_processed = PointCloudOps::applyTransform<Laser>(cloud_processed, base2map);
    if (cloud_processed->empty()) return nullptr;
    return cloud_processed;
  }

  pcl::PointCloud<Color>::Ptr processRGBDScan(const pcl::PointCloud<Color>::Ptr &cloud,
                                              const geometry_msgs::msg::TransformStamped &camera2base,
                                              const geometry_msgs::msg::TransformStamped &base2map) {
    auto cloud_base = PointCloudOps::applyTransform<Color>(cloud, camera2base);
    auto cloud_processed = std::make_shared<pcl::PointCloud<Color>>();
    mapper_->fastHeightFilter<Color>(cloud_base, cloud_processed);
    auto range = mapper_->getHeightMap().getLength() / 2.0;
    cloud_processed = PointCloudOps::passThrough<Color>(cloud_processed, "x", -range.x(), range.x());
    cloud_processed = PointCloudOps::passThrough<Color>(cloud_processed, "y", -range.y(), range.y());
    if (cfg.remove_backward_points)
      cloud_processed = PointCloudOps::filterAngle2D<Color>(cloud_processed, -135.0, 135.0);
    cloud_processed = PointCloudOps::applyTransform<Color>(cloud_processed, base2map);
    if (cloud_processed->empty()) return nullptr;
    return cloud_processed;
  }

  void updateMapOrigin() {
    geometry_msgs::msg::TransformStamped base2map;
    if (!tf_.lookupTransform(frame_ids::MAP, frame_ids::ROBOT_BASE, base2map)) return;
    mapper_->moveMapOrigin(grid_map::Position(base2map.transform.translation.x, base2map.transform.translation.y));
  }

  void publishHeightMap() {
    auto msg = grid_map::GridMapRosConverter::toMessage(mapper_->getHeightMap());
    pub_heightmap_->publish(*msg);
  }

  template <typename PointT>
  void publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub,
                    const pcl::PointCloud<PointT> &cloud) {
    if (!pub) return;
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    pub->publish(msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidarscan_, sub_rgbdscan_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lidarscan_rasterized_, pub_rgbdscan_rasterized_,
      pub_debug_lidar_, pub_debug_rgbd_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_heightmap_;
  rclcpp::TimerBase::SharedPtr pose_update_timer_, map_publish_timer_;
  std::unique_ptr<height_mapping::HeightMapper> mapper_;
  TransformOps tf_;
  bool lidarscan_received_{false};
  bool rgbdscan_received_{false};
};

}  // namespace height_mapping_ros

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<height_mapping_ros::HeightMappingNode>());
  rclcpp::shutdown();
  return 0;
}
