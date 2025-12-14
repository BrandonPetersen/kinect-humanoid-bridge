#ifndef KINECT_HUMANOID_BRIDGE_KINECT_TRACKER_H
#define KINECT_HUMANOID_BRIDGE_KINECT_TRACKER_H

#include "skeleton_data.h"
#include <NiTE.h>
#include <functional>
#include <memory>

namespace kinect_humanoid_bridge {

/**
 * @brief Callback function for skeleton data
 * Called for each new skeleton frame
 */
using SkeletonCallback = std::function<void(const SkeletonFrame&)>;

/**
 * @brief Main class for tracking skeletons using Kinect v2 + NiTE2
 */
class KinectTracker {
public:
    /**
     * @brief Constructor
     */
    KinectTracker();

    /**
     * @brief Destructor
     */
    ~KinectTracker();

    /**
     * @brief Initialize the tracker
     * @return true if successful
     */
    bool initialize();

    /**
     * @brief Start tracking
     * @return true if successful
     */
    bool start();

    /**
     * @brief Stop tracking
     */
    void stop();

    /**
     * @brief Check if tracker is running
     */
    bool isRunning() const { return is_running_; }

    /**
     * @brief Update tracker (call in main loop)
     * @return true if new frame available
     */
    bool update();

    /**
     * @brief Register callback for skeleton data
     */
    void setSkeletonCallback(SkeletonCallback callback) {
        skeleton_callback_ = callback;
    }

    /**
     * @brief Get latest skeleton frame
     */
    const SkeletonFrame& getLatestFrame() const {
        return latest_frame_;
    }

    /**
     * @brief Get number of users currently detected
     */
    int getNumUsers() const { return num_users_; }

    /**
     * @brief Get tracker status string
     */
    std::string getStatus() const;

private:
    /**
     * @brief Convert NiTE joint to our Joint struct
     */
    void convertJoint(const nite::SkeletonJoint& nite_joint,
                     Joint& joint, JointType type);

    /**
     * @brief Convert NiTE skeleton to SkeletonFrame
     */
    void convertSkeleton(const nite::UserData& user_data,
                        SkeletonFrame& frame);

    /**
     * @brief Get current timestamp in microseconds
     */
    uint64_t getCurrentTimestamp() const;

    // NiTE2 objects
    nite::UserTracker user_tracker_;
    nite::UserTrackerFrameRef user_tracker_frame_;

    // State
    bool is_initialized_;
    bool is_running_;
    int num_users_;
    SkeletonFrame latest_frame_;

    // Callback
    SkeletonCallback skeleton_callback_;

    // Mapping from NiTE joint IDs to our JointType
    static const nite::JointType NITE_JOINT_MAP[15];
};

} // namespace kinect_humanoid_bridge

#endif // KINECT_HUMANOID_BRIDGE_KINECT_TRACKER_H
