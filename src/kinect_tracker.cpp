#include "kinect_humanoid_bridge/kinect_tracker.h"
#include <iostream>
#include <chrono>

namespace kinect_humanoid_bridge {

// Mapping from our JointType to NiTE joint IDs
const nite::JointType KinectTracker::NITE_JOINT_MAP[15] = {
    nite::JOINT_HEAD,
    nite::JOINT_NECK,
    nite::JOINT_TORSO,
    nite::JOINT_LEFT_SHOULDER,
    nite::JOINT_LEFT_ELBOW,
    nite::JOINT_LEFT_HAND,
    nite::JOINT_RIGHT_SHOULDER,
    nite::JOINT_RIGHT_ELBOW,
    nite::JOINT_RIGHT_HAND,
    nite::JOINT_LEFT_HIP,
    nite::JOINT_LEFT_KNEE,
    nite::JOINT_LEFT_FOOT,
    nite::JOINT_RIGHT_HIP,
    nite::JOINT_RIGHT_KNEE,
    nite::JOINT_RIGHT_FOOT
};

KinectTracker::KinectTracker()
    : is_initialized_(false)
    , is_running_(false)
    , num_users_(0)
{
}

KinectTracker::~KinectTracker() {
    stop();
    if (is_initialized_) {
        user_tracker_.destroy();
        nite::NiTE::shutdown();
    }
}

bool KinectTracker::initialize() {
    if (is_initialized_) {
        std::cerr << "Tracker already initialized" << std::endl;
        return true;
    }

    // Initialize NiTE
    nite::Status status = nite::NiTE::initialize();
    if (status != nite::STATUS_OK) {
        std::cerr << "Failed to initialize NiTE: " << status << std::endl;
        return false;
    }

    // Create user tracker
    status = user_tracker_.create();
    if (status != nite::STATUS_OK) {
        std::cerr << "Failed to create user tracker: " << status << std::endl;
        nite::NiTE::shutdown();
        return false;
    }

    is_initialized_ = true;
    std::cout << "Kinect tracker initialized successfully" << std::endl;
    return true;
}

bool KinectTracker::start() {
    if (!is_initialized_) {
        std::cerr << "Tracker not initialized. Call initialize() first." << std::endl;
        return false;
    }

    if (is_running_) {
        std::cerr << "Tracker already running" << std::endl;
        return true;
    }

    is_running_ = true;
    std::cout << "Kinect tracker started" << std::endl;
    return true;
}

void KinectTracker::stop() {
    is_running_ = false;
    std::cout << "Kinect tracker stopped" << std::endl;
}

uint64_t KinectTracker::getCurrentTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto micros = std::chrono::duration_cast<std::chrono::microseconds>(
        now.time_since_epoch());
    return micros.count();
}

void KinectTracker::convertJoint(const nite::SkeletonJoint& nite_joint,
                                 Joint& joint, JointType type)
{
    joint.type = type;

    // Position (NiTE gives mm, we keep mm)
    const nite::Point3f& pos = nite_joint.getPosition();
    joint.position.x = pos.x;
    joint.position.y = pos.y;
    joint.position.z = pos.z;

    // Orientation (NiTE gives quaternion as w,x,y,z)
    const nite::Quaternion& orient = nite_joint.getOrientation();
    joint.orientation.w = orient.w;
    joint.orientation.x = orient.x;
    joint.orientation.y = orient.y;
    joint.orientation.z = orient.z;

    // Confidence
    joint.confidence = nite_joint.getPositionConfidence();

    // Tracked status
    joint.tracked = (nite_joint.getPositionConfidence() > 0.5f);
}

void KinectTracker::convertSkeleton(const nite::UserData& user_data,
                                   SkeletonFrame& frame)
{
    frame.timestamp_us = getCurrentTimestamp();
    frame.user_id = user_data.getId();
    frame.is_calibrated = (user_data.getSkeleton().getState() == nite::SKELETON_TRACKED);

    // Center of mass
    const nite::Point3f& com = user_data.getCenterOfMass();
    frame.center_of_mass.x = com.x;
    frame.center_of_mass.y = com.y;
    frame.center_of_mass.z = com.z;

    // Convert all joints
    const nite::Skeleton& skeleton = user_data.getSkeleton();
    for (int i = 0; i < 15; ++i) {
        const nite::SkeletonJoint& nite_joint = skeleton.getJoint(NITE_JOINT_MAP[i]);
        convertJoint(nite_joint, frame.joints[i], static_cast<JointType>(i));
    }
}

bool KinectTracker::update() {
    if (!is_running_) {
        return false;
    }

    // Read new frame
    nite::Status status = user_tracker_.readFrame(&user_tracker_frame_);
    if (status != nite::STATUS_OK) {
        std::cerr << "Failed to read frame: " << status << std::endl;
        return false;
    }

    // Get users
    const nite::Array<nite::UserData>& users = user_tracker_frame_.getUsers();
    num_users_ = users.getSize();

    // Find first tracked user
    bool found_skeleton = false;
    for (int i = 0; i < users.getSize(); ++i) {
        const nite::UserData& user = users[i];

        // Start skeleton tracking for new users
        if (user.isNew()) {
            user_tracker_.startSkeletonTracking(user.getId());
            std::cout << "New user detected: " << user.getId() << std::endl;
        }

        // If user has tracked skeleton, convert it
        if (user.getSkeleton().getState() == nite::SKELETON_TRACKED) {
            convertSkeleton(user, latest_frame_);
            found_skeleton = true;

            // Call callback if registered
            if (skeleton_callback_) {
                skeleton_callback_(latest_frame_);
            }

            break; // Only track first user for now
        } else if (user.getSkeleton().getState() == nite::SKELETON_CALIBRATING) {
            if (i == 0) { // Only print for first user to avoid spam
                static int last_print = 0;
                if (last_print++ % 30 == 0) { // Print every 30 frames
                    std::cout << "Calibrating user " << user.getId() << "..." << std::endl;
                }
            }
        }
    }

    return found_skeleton;
}

std::string KinectTracker::getStatus() const {
    if (!is_initialized_) {
        return "Not initialized";
    }
    if (!is_running_) {
        return "Initialized but not running";
    }
    if (num_users_ == 0) {
        return "Running - No users detected";
    }
    if (latest_frame_.is_calibrated) {
        return "Tracking user " + std::to_string(latest_frame_.user_id);
    }
    return "User detected - Calibrating...";
}

} // namespace kinect_humanoid_bridge
