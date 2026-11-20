/*
 * sensor_processor_node.cpp  (ROS 2 port of CUTE-Planner's height_mapping, Ikhyeon Cho / Korea Univ.)
 * Merge 2 or 3 time-synchronised RGB-D clouds in the robot base frame.
 */
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/ros/common.h"
#include "height_mapping/core/core.h"

namespace height_mapping_ros {

class SensorProcessorNode : public rclcpp::Node {
  using Cloud2 = sensor_msgs::msg::PointCloud2;
  using CloudSubscriber = message_filters::Subscriber<Cloud2>;
  using SyncPolicy2 = message_filters::sync_policies::ApproximateTime<Cloud2, Cloud2>;
  using SyncPolicy3 = message_filters::sync_policies::ApproximateTime<Cloud2, Cloud2, Cloud2>;

public:
  struct Config {
    std::vector<std::string> inputcloud_topics;
    std::string outputcloud_topic;
    double cloud_publish_rate;
    double downsample_resolution;
    double min_range_threshold;
    double max_range_threshold;
  } cfg;

  SensorProcessorNode() : rclcpp::Node("sensor_processor") {
    cfg.inputcloud_topics = ros2_params::get<std::vector<std::string>>(
        *this, "node.input_cloud_topics", {"/sensor1/points", "/sensor2/points", "/sensor3/points"});
    cfg.outputcloud_topic = ros2_params::get(*this, "node.outputcloud_topic", "/sensor_processor/points");
    cfg.cloud_publish_rate = ros2_params::get(*this, "node.cloud_publish_rate", 10.0);
    cfg.downsample_resolution = ros2_params::get(*this, "node.downsample_resolution", 0.1);
    cfg.min_range_threshold = ros2_params::get(*this, "node.min_range_threshold", 0.3);
    cfg.max_range_threshold = ros2_params::get(*this, "node.max_range_threshold", 5.0);
    tf_.init(*this);
    const int queue_size = 10;
    for (const auto &topic : cfg.inputcloud_topics) {
      auto s = std::make_shared<CloudSubscriber>();
      s->subscribe(this, topic, rclcpp::QoS(queue_size).get_rmw_qos_profile());
      sub_clouds_.push_back(s);
    }
    if (sub_clouds_.size() == 2) {
      sync2_ = std::make_shared<message_filters::Synchronizer<SyncPolicy2>>(SyncPolicy2(queue_size), *sub_clouds_[0],
                                                                            *sub_clouds_[1]);
      sync2_->registerCallback(std::bind(&SensorProcessorNode::syncCallback, this, std::placeholders::_1,
                                         std::placeholders::_2, Cloud2::ConstSharedPtr()));
    } else if (sub_clouds_.size() == 3) {
      sync3_ = std::make_shared<message_filters::Synchronizer<SyncPolicy3>>(SyncPolicy3(queue_size), *sub_clouds_[0],
                                                                            *sub_clouds_[1], *sub_clouds_[2]);
      sync3_->registerCallback(std::bind(&SensorProcessorNode::syncCallback, this, std::placeholders::_1,
                                         std::placeholders::_2, std::placeholders::_3));
    }
    pub_cloud_processed_ = create_publisher<Cloud2>(cfg.outputcloud_topic, 1);
    frame_ids::loadFromConfig(*this);
    std::cout << "\033[1;32m[height_mapping_ros::SensorProcessorNode]: Sensor processor node initialized. Waiting for "
              << cfg.inputcloud_topics.size() << " rgb clouds... \033[0m\n";
  }

private:
  // syncCallback2 / syncCallback3 of the original in one function (msg3 empty for two clouds).
  void syncCallback(const Cloud2::ConstSharedPtr &msg1, const Cloud2::ConstSharedPtr &msg2,
                    const Cloud2::ConstSharedPtr &msg3) {
    pcl::PointCloud<Color>::Ptr merged;
    for (const auto &m : {msg1, msg2, msg3}) {
      if (!m) continue;
      auto cloud = std::make_shared<pcl::PointCloud<Color>>();
      pcl::fromROSMsg(*m, *cloud);
      auto down = PointCloudOps::downsampleVoxel<Color>(cloud, cfg.downsample_resolution);
      pcl::PointCloud<Color>::Ptr transformed = std::make_shared<pcl::PointCloud<Color>>();
      transformToBaselink(down, transformed, m->header.frame_id);
      auto filtered = PointCloudOps::filterRange2D<Color>(transformed, cfg.min_range_threshold, cfg.max_range_threshold);
      if (!merged) merged = filtered;
      else *merged += *filtered;
    }
    Cloud2 msg;
    pcl::toROSMsg(*merged, msg);
    msg.header.frame_id = frame_ids::ROBOT_BASE;
    msg.header.stamp = msg1->header.stamp;
    pub_cloud_processed_->publish(msg);
  }

  void transformToBaselink(const pcl::PointCloud<Color>::Ptr &cloud, pcl::PointCloud<Color>::Ptr &cloud_transformed,
                           const std::string &sensor_frame) {
    geometry_msgs::msg::TransformStamped transform;
    if (!tf_.lookupTransform(frame_ids::ROBOT_BASE, sensor_frame, transform)) return;
    cloud_transformed = PointCloudOps::applyTransform<Color>(cloud, transform);
  }

  std::vector<std::shared_ptr<CloudSubscriber>> sub_clouds_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy2>> sync2_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy3>> sync3_;
  rclcpp::Publisher<Cloud2>::SharedPtr pub_cloud_processed_;
  TransformOps tf_;
};

}  // namespace height_mapping_ros

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<height_mapping_ros::SensorProcessorNode>());
  rclcpp::shutdown();
  return 0;
}
