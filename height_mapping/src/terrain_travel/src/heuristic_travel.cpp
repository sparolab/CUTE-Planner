#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <grid_map_msgs/GridMap.h>
#include <grid_map_ros/grid_map_ros.hpp>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <grid_map_cv/GridMapCvConverter.hpp>
#include <grid_map_cv/InpaintFilter.hpp>
#include <Eigen/Dense>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>


class Heuristic_travel
{
public:
  Heuristic_travel()
  {
    // Subscribe to the global mapping topic instead of local map
    sub_ = nh_.subscribe("/height_mapping/local/map", 1, &Heuristic_travel::mapCallback, this); // local로 받으려면 local로 받으면 됨~
    travel_pub = nh_.advertise<grid_map_msgs::GridMap>("/travel_map", 1);
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  ros::Publisher travel_pub;

  void mapCallback(const grid_map_msgs::GridMap& msg)
  {
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(msg, map);

    if (!map.exists("elevation")) {
      ROS_WARN("Elevation layer not found.");
      return;
    }


    if (!map.exists("confidence")) {
      ROS_WARN("confidence layer not found.");
      return;
    }

    grid_map::GridMap travel_map = map;
    travel_map.add("slope", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("roughness", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("step_height", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("traversability", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("confidence", std::numeric_limits<float>::quiet_NaN());

    // for moon
    int s_crit = 20; //slope: degree => max값. 원래 30이었는데 20으로 낮춰줬음 30까지 주행 못하는 듯
  
    float r_crit = 0.15; //roughness
    float h_crit = 0.2; // step height: meter

    // for moon
    float s_weight = 0.5;
    float r_weight = 0.7; // 원래 0.25였는데 crater 환경이 rough하니까 바꿔주기..
    float h_weight = 0.25;

    // for mars
    // int s_crit = 60; //slope: degree => max값. 원래 30이었는데 20으로 낮춰줬음 30까지 주행 못하는 듯

    // float r_crit = 0.3; //roughness
    // float h_crit = 0.4; // step height: meter

    // // for moon
    // float s_weight = 0.25;
    // float r_weight = 0.5; // 원래 0.25였는데 crater 환경이 rough하니까 바꿔주기..
    // float h_weight = 0.25;

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const auto& index = *it;
      float elevation = map.at("elevation", index);
      
      // ADD confidence
      float confidence = map.at("confidence", index);

      if (std::isnan(elevation)) continue;
      if (std::isnan(confidence)) continue;

      std::vector<grid_map::Index> neighbors;
      for (int dx = -3; dx <= 3; ++dx) {
        for (int dy = -3; dy <= 3; ++dy) {
          if (dx == 0 && dy == 0) continue;
          grid_map::Index neighborIndex(index(0) + dx, index(1) + dy);
          // if (neighborIndex(0) > 79 || neighborIndex(1) > 79 || neighborIndex(0) < 0 || neighborIndex(1) < 0) continue;
          if (!map.isValid(neighborIndex, "elevation")) continue;
          if (!map.isValid(neighborIndex, "confidence")) continue;

          neighbors.push_back(neighborIndex);
        }
      }

      grid_map::Position currentPosition;
      map.getPosition(index, currentPosition);
      Eigen::Vector3f currentPoint(currentPosition.x(), currentPosition.y(), elevation);

      std::vector<Eigen::Vector3f> neighborPoints;
      for (const auto& neighborIndex : neighbors) {
        float neighborElevation = map.at("elevation", neighborIndex);
        grid_map::Position neighborPosition;
        map.getPosition(neighborIndex, neighborPosition);
        neighborPoints.emplace_back(neighborPosition.x(), neighborPosition.y(), neighborElevation);
      }
      Eigen::Vector3f meanPoint = Eigen::Vector3f::Zero();
      for (const auto& point : neighborPoints) meanPoint += point;
      meanPoint /= neighborPoints.size();

      Eigen::MatrixXf centered(neighborPoints.size(), 3);
      for (size_t i = 0; i < neighborPoints.size(); ++i) {
        centered.row(i) = neighborPoints[i] - meanPoint;
      }

      Eigen::Matrix3f covariance = (centered.transpose() * centered) / static_cast<float>(neighborPoints.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
      Eigen::Vector3f normalVector = solver.eigenvectors().col(0).normalized();

      float dotProduct = std::abs(normalVector.dot(Eigen::Vector3f(0, 0, 1)));
      float angleRad = acos(dotProduct);
      float angleDeg = angleRad * 180.0f / M_PI;
      float slope = std::min(1.0f, angleDeg / s_crit);

      float roughness_scalar = 0.0f;
      for (const auto& neighbor_point : neighborPoints) {
        roughness_scalar += std::abs(currentPoint[2] - neighbor_point[2]);
      }

      roughness_scalar /= neighborPoints.size();
      float roughness_grid = std::min(1.0f, roughness_scalar / r_crit);
      float roughness = roughness_grid;

      float height_diff = 0.0f;
      float max_neighbor_elevation = currentPoint[2];
      for (const auto& neighbor_point : neighborPoints) {
        max_neighbor_elevation = std::max(neighbor_point[2], max_neighbor_elevation);
      }
      height_diff = std::min(1.0f, (max_neighbor_elevation - currentPoint[2]) / h_crit);

      float traversability = s_weight * slope + r_weight * roughness + h_weight * height_diff;
      // traversability /= (s_weight + r_weight + h_weight); // for normalization

      travel_map.at("slope", index) = slope;
      travel_map.at("roughness", index) = roughness;
      travel_map.at("step_height", index) = height_diff;
      travel_map.at("traversability", index) = traversability;
      travel_map.at("confidence", index) = confidence;
    }
    
    
    grid_map_msgs::GridMap out_msg;
    grid_map::GridMapRosConverter::toMessage(travel_map, out_msg);
    travel_pub.publish(out_msg);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "heuristic_travel_node");
  Heuristic_travel node;
  ros::spin();
  return 0;
}
