#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

class TransformOps {
public:
  TransformOps() = default;
  void init(rclcpp::Node &node) {
    node_ = &node;
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node.get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  }

  // Latest transform (ROS 1: ros::Time(0)), waiting up to timeout.
  bool lookupTransform(const std::string &target_frame,
                       const std::string &source_frame,
                       geometry_msgs::msg::TransformStamped &transform,
                       double timeout = 0.1) {
    try {
      transform = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero,
                                              tf2::durationFromSec(timeout));
      return true;
    } catch (tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "TF lookup failed: %s", ex.what());
      return false;
    }
  }
  // Transform at the time of a measurement, waiting up to timeout for it. 1 ms earlier: an estimator's stamps can be a
  // rounding error before the scan's, and that pose would then only count together with the next one.
  bool lookupTransformAt(const std::string &target_frame,
                         const std::string &source_frame,
                         const builtin_interfaces::msg::Time &stamp,
                         geometry_msgs::msg::TransformStamped &transform,
                         double timeout = 0.5) {
    const auto t = tf2_ros::fromMsg(stamp).time_since_epoch();   // a cloud without a stamp gets the latest transform
    const std::chrono::nanoseconds margin(1000000);
    try {
      transform = tf_buffer_->lookupTransform(target_frame, source_frame,
                                              t > margin ? tf2::TimePoint(t - margin) : tf2::TimePointZero,
                                              tf2::durationFromSec(timeout));
      return true;
    } catch (tf2::TransformException &ex) {
      ++missed_;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "No pose for a scan (%zu dropped): %s", missed_, ex.what());
      return false;
    }
  }
  tf2_ros::Buffer &buffer() { return *tf_buffer_; }

  static geometry_msgs::msg::TransformStamped
  multiplyTransforms(const geometry_msgs::msg::TransformStamped &transform1,
                     const geometry_msgs::msg::TransformStamped &transform2) {
    tf2::Transform t1, t2;
    tf2::fromMsg(transform1.transform, t1);
    tf2::fromMsg(transform2.transform, t2);
    tf2::Transform t_multiplied = t1 * t2;
    geometry_msgs::msg::TransformStamped out;
    out.transform = tf2::toMsg(t_multiplied);
    out.header.frame_id = transform2.header.frame_id;
    out.header.stamp = transform2.header.stamp;
    out.child_frame_id = transform1.child_frame_id;
    return out;
  }

private:
  rclcpp::Node *node_{nullptr};
  size_t missed_{0};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};
