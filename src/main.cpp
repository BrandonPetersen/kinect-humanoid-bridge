#include "kinect_humanoid_bridge/kinect_tracker.h"
#include "kinect_humanoid_bridge/ros_publisher.h"
#include <rclcpp/rclcpp.hpp>
#include <signal.h>

using namespace kinect_humanoid_bridge;

// Global flag for clean shutdown
volatile sig_atomic_t g_shutdown_requested = 0;

void signalHandler(int sig) {
    (void)sig;
    g_shutdown_requested = 1;
}

int main(int argc, char** argv) {
    // Initialize ROS2
    rclcpp::init(argc, argv);

    // Set up signal handler
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    // Create node
    auto node = rclcpp::Node::make_shared("kinect_tracker");

    RCLCPP_INFO(node->get_logger(), "=== Kinect Humanoid Bridge ===");
    RCLCPP_INFO(node->get_logger(), "Starting Kinect skeleton tracker...");

    // Get parameters
    node->declare_parameter("publish_rate", 30.0);
    double publish_rate = node->get_parameter("publish_rate").as_double();
    RCLCPP_INFO(node->get_logger(), "Publish rate: %.1f Hz", publish_rate);

    // Create tracker
    KinectTracker tracker;

    // Initialize tracker
    if (!tracker.initialize()) {
        RCLCPP_ERROR(node->get_logger(), "Failed to initialize Kinect tracker");
        rclcpp::shutdown();
        return 1;
    }

    // Start tracking
    if (!tracker.start()) {
        RCLCPP_ERROR(node->get_logger(), "Failed to start Kinect tracker");
        rclcpp::shutdown();
        return 1;
    }

    // Create ROS publisher
    ROSPublisher publisher(node);

    // Main loop
    rclcpp::Rate rate(publish_rate);
    int frame_count = 0;

    RCLCPP_INFO(node->get_logger(), "Tracker running. Stand in front of the Kinect to start tracking.");
    RCLCPP_INFO(node->get_logger(), "Press Ctrl+C to stop.");

    while (rclcpp::ok() && !g_shutdown_requested) {
        // Update tracker
        bool got_skeleton = tracker.update();

        if (got_skeleton) {
            // Get latest frame
            const SkeletonFrame& frame = tracker.getLatestFrame();

            // Publish to ROS
            publisher.publishSkeleton(frame);

            // Print status periodically
            if (frame_count % 30 == 0) { // Every 30 frames
                RCLCPP_INFO(node->get_logger(), "Tracking user %d (%.1f%% confidence)",
                           frame.user_id,
                           frame.getJoint(JointType::TORSO).confidence * 100.0f);
            }

            frame_count++;
        }

        // Publish status
        publisher.publishStatus(tracker.getStatus());

        // Process ROS callbacks
        rclcpp::spin_some(node);

        // Sleep to maintain rate
        rate.sleep();
    }

    // Clean shutdown
    RCLCPP_INFO(node->get_logger(), "Shutting down tracker...");
    tracker.stop();

    RCLCPP_INFO(node->get_logger(), "Total frames tracked: %d", frame_count);
    RCLCPP_INFO(node->get_logger(), "Shutdown complete.");

    rclcpp::shutdown();
    return 0;
}
