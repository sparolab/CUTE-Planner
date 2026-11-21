// heuristic_travel (ROS 2 port of CUTE-Planner's terrain_travel).
// Local height map -> /travel_map with slope, roughness, step_height, traversability (weighted cost,
// lower is better) and the confidence layer copied through. Cost computation unchanged.
#include <cmath>
#include <Eigen/Dense>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <rclcpp/rclcpp.hpp>

class Heuristic_travel : public rclcpp::Node
{
public:
  Heuristic_travel() : rclcpp::Node("heuristic_travel")
  {
    // Cost thresholds and weights (defaults: CUTE's lunar values). cost = sum(weight * min(1, value / crit)).
    s_crit_ = declare_parameter("slope_crit_deg", 20.0);
    r_crit_ = declare_parameter("roughness_crit", 0.15);
    h_crit_ = declare_parameter("step_crit", 0.2);
    s_weight_ = declare_parameter("slope_weight", 0.5);
    r_weight_ = declare_parameter("roughness_weight", 0.7);
    h_weight_ = declare_parameter("step_weight", 0.25);
    // Subscribe to the local height map (CUTE: "/height_mapping/local/map").
    sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
        "/height_mapping/local/map", 1, [this](grid_map_msgs::msg::GridMap::SharedPtr m) { mapCallback(*m); });
    travel_pub = create_publisher<grid_map_msgs::msg::GridMap>("/travel_map", 1);
  }

private:
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr travel_pub;
  double s_crit_, r_crit_, h_crit_, s_weight_, r_weight_, h_weight_;

  void mapCallback(const grid_map_msgs::msg::GridMap& msg)
  {
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(msg, map);

    if (!map.exists("elevation")) {
      RCLCPP_WARN(get_logger(), "Elevation layer not found.");
      return;
    }

    if (!map.exists("confidence")) {
      RCLCPP_WARN(get_logger(), "confidence layer not found.");
      return;
    }

    grid_map::GridMap travel_map = map;
    travel_map.add("slope", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("roughness", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("step_height", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("traversability", std::numeric_limits<float>::quiet_NaN());
    travel_map.add("confidence", std::numeric_limits<float>::quiet_NaN());

    const float s_crit = s_crit_, r_crit = r_crit_, h_crit = h_crit_;
    const float s_weight = s_weight_, r_weight = r_weight_, h_weight = h_weight_;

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
    
    
    travel_pub->publish(*grid_map::GridMapRosConverter::toMessage(travel_map));
  }
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Heuristic_travel>());
  rclcpp::shutdown();
  return 0;
}
