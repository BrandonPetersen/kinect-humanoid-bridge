#include "kinect_humanoid_bridge/ros_publisher.h"
#include <geometry_msgs/msg/pose.hpp>

namespace kinect_humanoid_bridge {

ROSPublisher::ROSPublisher(rclcpp::Node::SharedPtr node)
    : node_(node)
    , frame_id_("kinect2_link")
{
    // Create publishers
    joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
        "/kinect/joint_states", 10);
    pose_array_pub_ = node_->create_publisher<geometry_msgs::msg::PoseArray>(
        "/kinect/poses", 10);
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
        "/kinect/status", 10);

    RCLCPP_INFO(node_->get_logger(), "ROS publishers initialized");
}

void ROSPublisher::publishSkeleton(const SkeletonFrame& frame) {
    if (!frame.isValid()) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                            "Invalid skeleton frame, not publishing");
        return;
    }

    // Publish joint states
    auto joint_state_msg = skeletonToJointState(frame);
    joint_state_pub_->publish(joint_state_msg);

    // Publish pose array
    auto pose_array_msg = skeletonToPoseArray(frame);
    pose_array_pub_->publish(pose_array_msg);
}

void ROSPublisher::publishStatus(const std::string& status) {
    auto msg = std_msgs::msg::String();
    msg.data = status;
    status_pub_->publish(msg);
}

sensor_msgs::msg::JointState ROSPublisher::skeletonToJointState(const SkeletonFrame& frame) {
    sensor_msgs::msg::JointState msg;

    // Set timestamp
    msg.header.stamp = node_->get_clock()->now();
    msg.header.frame_id = frame_id_;

    // Reserve space
    msg.name.reserve(frame.joints.size());
    msg.position.reserve(frame.joints.size() * 3);

    // Convert each joint
    for (const auto& joint : frame.joints) {
        if (!joint.tracked) continue;

        std::string joint_name = SkeletonFrame::getJointName(joint.type);

        // Position as 3 separate "joints" (x, y, z)
        msg.name.push_back(joint_name + "_x");
        msg.position.push_back(joint.position.x / 1000.0); // Convert mm to meters

        msg.name.push_back(joint_name + "_y");
        msg.position.push_back(joint.position.y / 1000.0);

        msg.name.push_back(joint_name + "_z");
        msg.position.push_back(joint.position.z / 1000.0);
    }

    return msg;
}

geometry_msgs::msg::PoseArray ROSPublisher::skeletonToPoseArray(const SkeletonFrame& frame) {
    geometry_msgs::msg::PoseArray msg;

    msg.header.stamp = node_->get_clock()->now();
    msg.header.frame_id = frame_id_;

    // Reserve space
    msg.poses.reserve(frame.joints.size());

    // Convert each joint to a pose
    for (const auto& joint : frame.joints) {
        if (!joint.tracked) continue;

        geometry_msgs::msg::Pose pose;

        // Position (convert mm to meters)
        pose.position.x = joint.position.x / 1000.0;
        pose.position.y = joint.position.y / 1000.0;
        pose.position.z = joint.position.z / 1000.0;

        // Orientation
        pose.orientation.w = joint.orientation.w;
        pose.orientation.x = joint.orientation.x;
        pose.orientation.y = joint.orientation.y;
        pose.orientation.z = joint.orientation.z;

        msg.poses.push_back(pose);
    }

    return msg;
}

} // namespace kinect_humanoid_bridge
