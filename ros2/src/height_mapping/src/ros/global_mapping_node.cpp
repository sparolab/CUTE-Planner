/*
 * global_mapping_node.cpp  (ROS 2 port of CUTE-Planner's height_mapping, Ikhyeon Cho / Korea Univ.)
 * Global height map; point-cloud visualisation, map region, save (pcd / rosbag2) and clear services.
 */
#include <chrono>
#include <iomanip>
#include <sstream>
#include <unordered_set>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/empty.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "common/ros/common.h"
#include "height_mapping/core/core.h"
#include "height_mapping/ros/config.h"
#include "height_mapping/srv/save_map.hpp"
#include "height_mapping/types/elevation_point.h"

namespace {
std::string determineSaveDirectory(const std::string &requested_directory);
std::string createFilename(const std::string &directory, const std::string &requested_filename);
}  // namespace

namespace height_mapping_ros {

class GlobalMappingNode : public rclcpp::Node {
public:
  struct Config {
    std::string lidarcloud_topic;
    std::string rgbdcloud_topic;
    double map_publish_rate;
    bool remove_backward_points;
    bool debug_mode;
    double pose_timeout;  // [s] how long a scan waits for the pose of its time
    std::string map_save_format;
  } cfg;

  explicit GlobalMappingNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : rclcpp::Node("height_mapping_global", options) {
    loadConfig();
    tf_.init(*this);
    initializeTimers();
    initializePubSubs();
    initializeServices();
    frame_ids::loadFromConfig(*this);
    mapper_ = std::make_unique<GlobalMapper>(global_mapper::loadConfig(*this));
    std::cout << "\033[1;33m[height_mapping_ros::GlobalMappingNode]: "
                 "Global mapping node initialized. Waiting for scan inputs...\033[0m\n";
  }

private:
  void loadConfig() {
    cfg.lidarcloud_topic = ros2_params::get(*this, "node.lidar_topic", "/velodyne_points");
    std::cout << "lidar_cloud_topic: " << cfg.lidarcloud_topic << "\n";
    cfg.rgbdcloud_topic = ros2_params::get(*this, "node.rgbd_topic", "/camera/pointcloud/points");
    cfg.map_publish_rate = ros2_params::get(*this, "node.map_publish_rate", 10.0);
    cfg.remove_backward_points = ros2_params::get(*this, "node.remove_backward_points", false);
    cfg.debug_mode = ros2_params::get(*this, "node.debug_mode", false);
    cfg.pose_timeout = ros2_params::get(*this, "node.pose_timeout", 0.5);
    cfg.map_save_format = ros2_params::get(*this, "node.map_save_format", "bag");
  }

  void initializeTimers() {
    map_publish_timer_ = create_timer(
        rclcpp::Duration::from_seconds(1.0 / cfg.map_publish_rate).to_chrono<std::chrono::nanoseconds>(),
        [this]() { publishPointCloudMap(); });
    map_publish_timer_->cancel();
  }

  void initializePubSubs() {
    sub_lidarscan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cfg.lidarcloud_topic, 1, [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { lidarScanCallback(m); });
    sub_rgbdscan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cfg.rgbdcloud_topic, 1, [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { rgbdScanCallback(m); });
    pub_scan_rasterized_ = create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/global/scan_rasterized", 1);
    pub_map_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("/height_mapping/global/map_cloud", 1);
    pub_map_region_ = create_publisher<visualization_msgs::msg::Marker>("/height_mapping/global/mapping_region", 1);
  }

  void initializeServices() {
    srv_save_map_ = create_service<height_mapping::srv::SaveMap>(
        "/height_mapping/global/save_map",
        [this](const std::shared_ptr<height_mapping::srv::SaveMap::Request> req,
               std::shared_ptr<height_mapping::srv::SaveMap::Response> res) { saveMap(*req, *res); });
    srv_clear_map_ = create_service<std_srvs::srv::Empty>(
        "/height_mapping/global/clear_map",
        [this](const std::shared_ptr<std_srvs::srv::Empty::Request>, std::shared_ptr<std_srvs::srv::Empty::Response>) {
          mapper_->clearMap();
        });
  }

  // ROS 1 used tf_buffer_.lookupTransform(..., ros::Time(0), 0.5 s) here.
  bool lookup(const std::string &target, const std::string &source, geometry_msgs::msg::TransformStamped &out) {
    return tf_.lookupTransform(target, source, out, 0.5);
  }

  void lidarScanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (!lidarscan_received_) {
      frame_ids::sensor::LIDAR = msg->header.frame_id;
      lidarscan_received_ = true;
      map_publish_timer_->reset();
      std::cout << "\033[1;32m[height_mapping_ros::GlobalMappingNode]: "
                   "Pointcloud Received! Use LiDAR scans for global mapping... \033[0m\n";
    }
    geometry_msgs::msg::TransformStamped lidar2base, base2map;
    if (!lookup(frame_ids::ROBOT_BASE, frame_ids::sensor::LIDAR, lidar2base) ||
        !tf_.lookupTransformAt(frame_ids::MAP, frame_ids::ROBOT_BASE, msg->header.stamp, base2map, cfg.pose_timeout))
      return;
    auto scan_raw = std::make_shared<pcl::PointCloud<Laser>>();
    pcl::fromROSMsg(*msg, *scan_raw);
    auto scan_processed = processScan<Laser>(scan_raw, lidar2base, base2map);
    if (!scan_processed) return;
    auto scan_rasterized = mapper_->heightMapping(scan_processed);
    auto sensor2map = TransformOps::multiplyTransforms(base2map, lidar2base);  // map <- base <- lidar
    Eigen::Vector3f origin(sensor2map.transform.translation.x, sensor2map.transform.translation.y,
                           sensor2map.transform.translation.z);
    mapper_->raycasting(origin, scan_processed);
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*scan_rasterized, out);
    pub_scan_rasterized_->publish(out);
  }

  void rgbdScanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (!rgbdscan_received_) {
      rgbdscan_received_ = true;
      frame_ids::sensor::RGBD = msg->header.frame_id;
      map_publish_timer_->reset();
      std::cout << "\033[1;32m[height_mapping_ros::GlobalMappingNode]: "
                   "Colored cloud received! Start global mapping... \033[0m\n";
    }
    geometry_msgs::msg::TransformStamped camera2base, base2map;
    if (!lookup(frame_ids::ROBOT_BASE, frame_ids::sensor::RGBD, camera2base) ||
        !tf_.lookupTransformAt(frame_ids::MAP, frame_ids::ROBOT_BASE, msg->header.stamp, base2map, cfg.pose_timeout))
      return;
    auto scan_raw = std::make_shared<pcl::PointCloud<Color>>();
    pcl::fromROSMsg(*msg, *scan_raw);
    auto scan_processed = processScan<Color>(scan_raw, camera2base, base2map);
    if (!scan_processed) return;
    auto scan_rasterized = mapper_->heightMapping(scan_processed);
    auto sensor2map = TransformOps::multiplyTransforms(base2map, camera2base);  // map <- base <- camera
    Eigen::Vector3f origin(sensor2map.transform.translation.x, sensor2map.transform.translation.y,
                           sensor2map.transform.translation.z);
    mapper_->raycasting(origin, scan_processed);
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*scan_rasterized, out);
    pub_scan_rasterized_->publish(out);
  }

  // Same filter chain for LiDAR and RGB-D in the original (+-10 m box, optional backward cut).
  template <typename T>
  typename pcl::PointCloud<T>::Ptr processScan(const typename pcl::PointCloud<T>::Ptr &cloud,
                                               const geometry_msgs::msg::TransformStamped &sensor2base,
                                               const geometry_msgs::msg::TransformStamped &base2map) {
    auto cloud_base = PointCloudOps::applyTransform<T>(cloud, sensor2base);
    auto cloud_processed = std::make_shared<pcl::PointCloud<T>>();
    mapper_->fastHeightFilter(cloud_base, cloud_processed);
    cloud_processed = PointCloudOps::passThrough<T>(cloud_processed, "x", -10.0, 10.0);
    cloud_processed = PointCloudOps::passThrough<T>(cloud_processed, "y", -10.0, 10.0);
    if (cfg.remove_backward_points)
      cloud_processed = PointCloudOps::filterAngle2D<T>(cloud_processed, -135.0, 135.0);
    cloud_processed = PointCloudOps::applyTransform<T>(cloud_processed, base2map);
    if (cloud_processed->empty()) return nullptr;
    return cloud_processed;
  }

  void publishPointCloudMap() {
    std::vector<std::string> layers = {
        height_mapping::layers::Height::ELEVATION, height_mapping::layers::Height::ELEVATION_MAX,
        height_mapping::layers::Height::ELEVATION_MIN, height_mapping::layers::Height::ELEVATION_VARIANCE,
        height_mapping::layers::Height::N_MEASUREMENTS};
    sensor_msgs::msg::PointCloud2 msg_map_cloud;
    toPointCloud2(mapper_->getHeightMap(), layers, mapper_->getMeasuredGridIndices(), msg_map_cloud);
    pub_map_cloud_->publish(msg_map_cloud);
    visualization_msgs::msg::Marker msg_map_region;
    toMapRegion(mapper_->getHeightMap(), msg_map_region);
    pub_map_region_->publish(msg_map_region);
  }

  void toPointCloud2(const HeightMap &map, const std::vector<std::string> &layers,
                     const std::unordered_set<grid_map::Index> &measuredIndices,
                     sensor_msgs::msg::PointCloud2 &cloud) {
    cloud.header.frame_id = map.getFrameId();
    cloud.header.stamp = rclcpp::Time(static_cast<int64_t>(map.getTimestamp()));
    cloud.is_dense = false;
    std::vector<std::string> fieldNames{"x", "y", "z"};
    for (const auto &layer : layers) fieldNames.push_back(layer == "color" ? "rgb" : layer);
    cloud.fields.clear();
    int offset = 0;
    for (const auto &name : fieldNames) {
      sensor_msgs::msg::PointField field;
      field.name = name;
      field.count = 1;
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.offset = offset;
      cloud.fields.push_back(field);
      offset += sizeof(float);
    }
    cloud.height = 1;
    cloud.width = measuredIndices.size();
    cloud.point_step = offset;
    cloud.row_step = cloud.width * cloud.point_step;
    cloud.data.resize(cloud.height * cloud.row_step);
    std::unordered_map<std::string, sensor_msgs::PointCloud2Iterator<float>> iterators;
    for (const auto &name : fieldNames) iterators.emplace(name, sensor_msgs::PointCloud2Iterator<float>(cloud, name));
    size_t validPoints = 0;
    for (const auto &index : measuredIndices) {
      grid_map::Position3 position;
      if (!map.getPosition3(height_mapping::layers::Height::ELEVATION, index, position)) continue;
      for (auto &[fieldName, iterator] : iterators) {
        if (fieldName == "x") *iterator = static_cast<float>(position.x());
        else if (fieldName == "y") *iterator = static_cast<float>(position.y());
        else if (fieldName == "z") *iterator = static_cast<float>(position.z());
        else if (fieldName == "rgb") *iterator = static_cast<float>(map.at("color", index));
        else *iterator = static_cast<float>(map.at(fieldName, index));
        ++iterator;
      }
      ++validPoints;
    }
    cloud.width = validPoints;
    cloud.row_step = cloud.width * cloud.point_step;
    cloud.data.resize(cloud.height * cloud.row_step);
  }

  void toMapRegion(const height_mapping::HeightMap &map, visualization_msgs::msg::Marker &marker) {
    marker.ns = "height_map";
    marker.lifetime = rclcpp::Duration(0, 0);
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.scale.x = 0.1;
    marker.color.a = 1.0;
    marker.color.g = 1.0;
    marker.header.frame_id = map.getFrameId();
    marker.header.stamp = now();
    float hx = (map.getLength().x() - 0.5 * map.getResolution()) / 2.0;
    marker.points.resize(5);
    const double sx[4] = {1, 1, -1, -1}, sy[4] = {1, -1, -1, 1};
    for (int i = 0; i < 4; ++i) {  // the original uses the x half-length for both axes
      marker.points[i].x = map.getPosition().x() + sx[i] * hx;
      marker.points[i].y = map.getPosition().y() + sy[i] * hx;
      marker.points[i].z = 0;
    }
    marker.points[4] = marker.points[0];
  }

  void saveMap(const height_mapping::srv::SaveMap::Request &req, height_mapping::srv::SaveMap::Response &res) {
    std::cout << "\033[1;33m[height_mapping_ros::GlobalMappingNode]: Saving map as " << cfg.map_save_format
              << " file...\033[0m\n";
    res.success = false;
    if (mapper_->getMeasuredGridIndices().empty()) {
      std::cerr << "\033[31m[height_mapping_ros::GlobalMappingNode]: Height map is empty. Failed to save map.\033[0m\n";
      return;
    }
    std::string filename = createFilename(determineSaveDirectory(req.directory), req.filename);
    auto &map = mapper_->getHeightMap();
    if (cfg.map_save_format == "pcd") {
      pcl::PointCloud<height_mapping_types::ElevationPoint> cloud;
      if (!toPclCloud(map, mapper_->getMeasuredGridIndices(), cloud)) return;
      res.success = savePointCloud(cloud, filename);
    } else if (cfg.map_save_format == "bag") {
      res.success = saveMapToBag(map, filename);
    } else {
      std::cerr << "\033[31m[height_mapping_ros::GlobalMappingNode]: Invalid map save format: "
                << cfg.map_save_format << "\033[0m\n";
    }
  }

  bool toPclCloud(const HeightMap &map, const std::unordered_set<grid_map::Index> &grid_indices,
                  pcl::PointCloud<height_mapping_types::ElevationPoint> &cloud) {
    cloud.header.frame_id = map.getFrameId();
    cloud.header.stamp = now().nanoseconds() / 1000;
    cloud.points.reserve(grid_indices.size());
    try {
      for (const auto &index : grid_indices) {
        grid_map::Position3 position;
        map.getPosition3(height_mapping::layers::Height::ELEVATION, index, position);
        height_mapping_types::ElevationPoint point;
        point.x = position.x();
        point.y = position.y();
        point.z = position.z();
        point.elevation = map.at(height_mapping::layers::Height::ELEVATION, index);
        point.elevation_min = map.at(height_mapping::layers::Height::ELEVATION_MIN, index);
        point.elevation_max = map.at(height_mapping::layers::Height::ELEVATION_MAX, index);
        point.elevation_variance = map.at(height_mapping::layers::Height::ELEVATION_VARIANCE, index);
        point.n_measurements = map.at(height_mapping::layers::Height::N_MEASUREMENTS, index);
        cloud.push_back(point);
      }
      cloud.width = cloud.points.size();
      cloud.height = 1;
      cloud.is_dense = false;
    } catch (const std::exception &e) {
      std::cerr << "Error converting height map to point cloud: " << e.what() << std::endl;
      return false;
    }
    return true;
  }

  bool savePointCloud(const pcl::PointCloud<height_mapping_types::ElevationPoint> &cloud, const std::string &filename) {
    std::string pcd_path = filename + ".pcd";
    if (pcl::io::savePCDFileASCII(pcd_path, cloud) == -1) {
      std::cerr << "\033[33m[height_mapping_ros::GlobalMappingNode]: Failed to save elevation cloud to " << pcd_path
                << "\033[0m\n";
      return false;
    }
    std::cout << "\033[1;32m[height_mapping_ros::GlobalMappingNode]: elevation cloud saved to " << pcd_path << "\033[0m\n";
    return true;
  }

  // ROS 1 wrote a .bag; ROS 2 writes a rosbag2 directory <filename>_bag with /height_map_global.
  bool saveMapToBag(const HeightMap &map, const std::string &filename) {
    try {
      rosbag2_cpp::Writer writer;
      std::string bag_path = filename + "_bag";
      writer.open(bag_path);
      auto msg = grid_map::GridMapRosConverter::toMessage(map);
      writer.write(*msg, "/height_map_global", now());
      std::cout << "\033[1;32m[height_mapping_ros::GlobalMappingNode]: Saved to " << bag_path << "\033[0m\n";
      return true;
    } catch (const std::exception &e) {
      std::cerr << "\033[33m[height_mapping_ros::GlobalMappingNode]: Failed to save height map to bag file: "
                << e.what() << "\033[0m\n";
      return false;
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidarscan_, sub_rgbdscan_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan_rasterized_, pub_map_cloud_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_map_region_;
  rclcpp::Service<height_mapping::srv::SaveMap>::SharedPtr srv_save_map_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr srv_clear_map_;
  rclcpp::TimerBase::SharedPtr map_publish_timer_;
  std::unique_ptr<height_mapping::GlobalMapper> mapper_;
  TransformOps tf_;
  bool lidarscan_received_{false};
  bool rgbdscan_received_{false};
};

}  // namespace height_mapping_ros

namespace {
std::string determineSaveDirectory(const std::string &requested_directory) {
  if (requested_directory.empty()) {
    // ROS 1: parent of the package path; ROS 2: parent of the package share directory.
    std::string package_path = ament_index_cpp::get_package_share_directory("height_mapping");
    size_t last_slash_pos = package_path.find_last_of('/');
    return (last_slash_pos != std::string::npos) ? package_path.substr(0, last_slash_pos + 1) : package_path + "/";
  }
  std::string directory = requested_directory;
  if (!directory.empty() && directory[0] == '~') {
    if (const char *home = std::getenv("HOME")) directory.replace(0, 1, home);
  }
  if (!directory.empty() && directory.back() != '/') directory += '/';
  return directory;
}

std::string createFilename(const std::string &directory, const std::string &requested_filename) {
  if (requested_filename.empty()) {
    auto now_c = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::stringstream localtime;
    localtime << std::put_time(std::localtime(&now_c), "%Y-%m-%d-%H-%M-%S");
    return directory + "elevation_" + localtime.str();
  }
  return directory + requested_filename;
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<height_mapping_ros::GlobalMappingNode>());
  rclcpp::shutdown();
  return 0;
}
