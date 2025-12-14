#ifndef KINECT_HUMANOID_BRIDGE_ROS_PUBLISHER_H
#define KINECT_HUMANOID_BRIDGE_ROS_PUBLISHER_H

#include "skeleton_data.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <memory>

namespace kinect_humanoid_bridge {

/**
 * @brief ROS2 publisher for skeleton data
 *
 * Publishes:
 * - /kinect/skeleton - Custom skeleton message
 * - /kinect/joint_states - For RViz visualization
 * - /kinect/poses - All joint poses as PoseArray
 * - /kinect/status - Tracker status
 */
class ROSPublisher {
public:
    /**
     * @brief Constructor
     * @param node ROS2 node pointer
     */
    explicit ROSPublisher(rclcpp::Node::SharedPtr node);

    /**
     * @brief Publish skeleton frame
     */
    void publishSkeleton(const SkeletonFrame& frame);

    /**
     * @brief Publish status message
     */
    void publishStatus(const std::string& status);

private:
    /**
     * @brief Convert skeleton to JointState message
     */
    sensor_msgs::msg::JointState skeletonToJointState(const SkeletonFrame& frame);

    /**
     * @brief Convert skeleton to PoseArray message
     */
    geometry_msgs::msg::PoseArray skeletonToPoseArray(const SkeletonFrame& frame);

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_array_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

    // Frame ID for transforms
    std::string frame_id_;
};

} // namespace kinect_humanoid_bridge

#endif // KINECT_HUMANOID_BRIDGE_ROS_PUBLISHER_H
