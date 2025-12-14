#ifndef KINECT_HUMANOID_BRIDGE_SKELETON_DATA_H
#define KINECT_HUMANOID_BRIDGE_SKELETON_DATA_H

#include <vector>
#include <string>
#include <cstdint>
#include <cmath>

namespace kinect_humanoid_bridge {

/**
 * @brief Joint types corresponding to NiTE2 skeleton joints
 */
enum class JointType {
    HEAD = 0,
    NECK,
    TORSO,
    LEFT_SHOULDER,
    LEFT_ELBOW,
    LEFT_HAND,
    RIGHT_SHOULDER,
    RIGHT_ELBOW,
    RIGHT_HAND,
    LEFT_HIP,
    LEFT_KNEE,
    LEFT_FOOT,
    RIGHT_HIP,
    RIGHT_KNEE,
    RIGHT_FOOT,
    NUM_JOINTS = 15
};

/**
 * @brief 3D position vector
 */
struct Position {
    float x, y, z;

    Position() : x(0), y(0), z(0) {}
    Position(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float magnitude() const {
        return std::sqrt(x*x + y*y + z*z);
    }

    Position operator-(const Position& other) const {
        return Position(x - other.x, y - other.y, z - other.z);
    }

    Position operator+(const Position& other) const {
        return Position(x + other.x, y + other.y, z + other.z);
    }

    Position operator*(float scalar) const {
        return Position(x * scalar, y * scalar, z * scalar);
    }

    Position normalized() const {
        float mag = magnitude();
        if (mag > 0) {
            return Position(x/mag, y/mag, z/mag);
        }
        return Position(0, 0, 0);
    }
};

/**
 * @brief Quaternion for orientation (w, x, y, z)
 */
struct Quaternion {
    float w, x, y, z;

    Quaternion() : w(1), x(0), y(0), z(0) {}
    Quaternion(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    Quaternion normalized() const {
        float mag = std::sqrt(w*w + x*x + y*y + z*z);
        if (mag > 0) {
            return Quaternion(w/mag, x/mag, y/mag, z/mag);
        }
        return Quaternion(1, 0, 0, 0);
    }

    static Quaternion identity() {
        return Quaternion(1, 0, 0, 0);
    }
};

/**
 * @brief Single joint data from Kinect
 */
struct Joint {
    JointType type;
    Position position;        // Position in mm (Kinect coordinate system)
    Quaternion orientation;   // Orientation as quaternion
    float confidence;         // Tracking confidence [0, 1]
    bool tracked;            // Whether joint is currently tracked

    Joint() : type(JointType::HEAD), confidence(0.0f), tracked(false) {}
};

/**
 * @brief Complete skeleton frame from Kinect
 */
struct SkeletonFrame {
    uint64_t timestamp_us;                              // Timestamp in microseconds
    int32_t user_id;                                    // NiTE user ID
    std::vector<Joint> joints;                          // All 15 joints
    bool is_calibrated;                                 // Whether skeleton is calibrated
    Position center_of_mass;                            // Center of mass position

    SkeletonFrame() : timestamp_us(0), user_id(-1), is_calibrated(false) {
        joints.resize(static_cast<size_t>(JointType::NUM_JOINTS));
        for (size_t i = 0; i < joints.size(); ++i) {
            joints[i].type = static_cast<JointType>(i);
        }
    }

    /**
     * @brief Get joint by type
     */
    Joint& getJoint(JointType type) {
        return joints[static_cast<size_t>(type)];
    }

    const Joint& getJoint(JointType type) const {
        return joints[static_cast<size_t>(type)];
    }

    /**
     * @brief Check if skeleton is valid (enough joints tracked)
     */
    bool isValid() const {
        if (!is_calibrated) return false;

        int tracked_count = 0;
        for (const auto& joint : joints) {
            if (joint.tracked && joint.confidence > 0.5f) {
                tracked_count++;
            }
        }
        // Require at least 10 out of 15 joints tracked
        return tracked_count >= 10;
    }

    /**
     * @brief Get joint names as strings
     */
    static std::string getJointName(JointType type) {
        static const char* names[] = {
            "head", "neck", "torso",
            "left_shoulder", "left_elbow", "left_hand",
            "right_shoulder", "right_elbow", "right_hand",
            "left_hip", "left_knee", "left_foot",
            "right_hip", "right_knee", "right_foot"
        };
        return names[static_cast<int>(type)];
    }
};

/**
 * @brief Recording session containing multiple frames
 */
struct SkeletonRecording {
    std::vector<SkeletonFrame> frames;
    double fps;                      // Frames per second
    uint64_t start_time_us;          // Recording start time
    uint64_t end_time_us;            // Recording end time
    std::string session_name;        // Recording session name

    SkeletonRecording() : fps(30.0), start_time_us(0), end_time_us(0) {}

    /**
     * @brief Get recording duration in seconds
     */
    double getDuration() const {
        if (frames.empty()) return 0.0;
        return (end_time_us - start_time_us) / 1000000.0;
    }

    /**
     * @brief Get actual FPS based on timestamps
     */
    double getActualFPS() const {
        if (frames.size() < 2) return 0.0;
        double duration = getDuration();
        return duration > 0 ? frames.size() / duration : 0.0;
    }
};

} // namespace kinect_humanoid_bridge

#endif // KINECT_HUMANOID_BRIDGE_SKELETON_DATA_H
