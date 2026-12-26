/*
 * global_mapping_node.h
 *
 *  Created on: Nov 24, 2024
 *      Author: Ikhyeon Cho
 *   Institute: Korea Univ. ISR (Intelligent Systems & Robotics) Lab
 *       Email: tre0430@korea.ac.kr
 */

 #ifndef HEIGHT_MAPPING_ROS_GLOBAL_MAPPING_NODE_H
 #define HEIGHT_MAPPING_ROS_GLOBAL_MAPPING_NODE_H
 
 #include <ros/ros.h>
 #include <std_srvs/Empty.h>
 #include <sensor_msgs/PointCloud2.h>
 #include <visualization_msgs/Marker.h>
 #include <tf2_ros/transform_listener.h>
 #include <tf2_ros/buffer.h>
 
 #include "common/ros/common.h"
 #include "height_mapping/core/core.h"
 #include "height_mapping/save_map.h" // custom service
 #include "height_mapping/types/elevation_point.h"
 
 namespace height_mapping_ros {
 
 class GlobalMappingNode {
 public:
   struct Config {
     std::string lidarcloud_topic;
     std::string rgbdcloud_topic;
     double map_publish_rate;
     bool remove_backward_points;
     bool debug_mode;
     double pose_timeout;  // [s] how long a scan waits for the pose of its time
     std::string map_save_dir;
     std::string map_save_format;
   } cfg;
 
   GlobalMappingNode();
   ~GlobalMappingNode() = default;
   void loadConfig(const ros::NodeHandle &nh);
 
 private:
   // init functions
   void initializeTimers();
   void initializePubSubs();
   void initializeServices();
 
   // callback functions
   void lidarScanCallback(const sensor_msgs::PointCloud2Ptr &msg);
   void rgbdScanCallback(const sensor_msgs::PointCloud2Ptr &msg);
 
   // Core logic
   pcl::PointCloud<Laser>::Ptr processLidarScan(
       const pcl::PointCloud<Laser>::Ptr &cloud,
       const geometry_msgs::TransformStamped &lidar2base,
       const geometry_msgs::TransformStamped &base2map);
 
   pcl::PointCloud<Color>::Ptr processRGBDScan(
       const pcl::PointCloud<Color>::Ptr &cloud,
       const geometry_msgs::TransformStamped &camera2base,
       const geometry_msgs::TransformStamped &base2map);
 
   void publishPointCloudMap(const ros::TimerEvent &event);
 
   // Service callbacks
   bool saveMap(height_mapping::save_map::Request &req,
                height_mapping::save_map::Response &res);
   bool clearMap(std_srvs::Empty::Request &req,
                 std_srvs::Empty::Response &res);
 
   // Helper functions
   bool toPclCloud(
       const HeightMap &map,
       const std::unordered_set<grid_map::Index> &grid_indices,
       pcl::PointCloud<height_mapping_types::ElevationPoint> &cloud);
   bool savePointCloud(
       const pcl::PointCloud<height_mapping_types::ElevationPoint> &cloud,
       const std::string &filename);
   bool saveMapToBag(const HeightMap &map, const std::string &filename);
   void toPointCloud2(const HeightMap &map,
                      const std::vector<std::string> &layers,
                      const std::unordered_set<grid_map::Index> &grid_indices,
                      sensor_msgs::PointCloud2 &cloud);
   void toMapRegion(const HeightMap &map,
                    visualization_msgs::Marker &region);
 
   // ROS handles
   ros::NodeHandle nh_;
 
   // Subscribers & Publishers
   ros::Subscriber sub_lidarscan_;
   ros::Subscriber sub_rgbdscan_;
   ros::Publisher pub_scan_rasterized_;
   ros::Publisher pub_map_cloud_;
   ros::Publisher pub_map_region_;
   ros::Publisher pub_global_gridmap_;
 
   // Services
   ros::ServiceServer srv_save_map_;
   ros::ServiceServer srv_clear_map_;
 
   // Timers
   ros::Timer map_publish_timer_;
 
   // Core mapping object
   std::unique_ptr<height_mapping::GlobalMapper> mapper_;
 
   // TF buffer and listener
   tf2_ros::Buffer tf_buffer_;
   tf2_ros::TransformListener tf_listener_;
     // Helper for transform operations (multiplyTransforms)
    TransformOps tf_ops_;
 
   // State variables
   bool lidarscan_received_{false};
   bool rgbdscan_received_{false};
 };
 
 } // namespace height_mapping_ros
 
 #endif // HEIGHT_MAPPING_ROS_GLOBAL_MAPPING_NODE_H
 