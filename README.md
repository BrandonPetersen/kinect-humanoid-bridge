# Kinect Humanoid Bridge

**Open-source bridge from Xbox Kinect v2 skeleton tracking to Isaac Lab humanoid imitation learning**


## Overview

This project provides a complete pipeline to capture human motion using the Xbox Kinect v2 sensor and convert it into imitation learning data for humanoid robots in NVIDIA Isaac Lab. It enables affordable motion capture for robotics research using consumer hardware.

## Features

- **Real-time Kinect v2 skeleton tracking** using libfreenect2 and NiTE2
- **ROS integration** for data streaming and recording
- **ROSbag recording** for motion capture sessions
- **Automatic conversion** to Isaac Lab NPZ format
- **Human-to-robot retargeting** for Unitree G1 and other humanoid robots
- **Visualization tools** for data validation

## System Architecture

```
Xbox Kinect v2
    ↓ (libfreenect2 + NiTE2)
Skeleton Tracker (C++)
    ↓ (ROS topics)
ROS Publisher → ROSbag Recording
    ↓ (Python scripts)
Isaac Lab NPZ Format
    ↓
Humanoid Imitation Learning
```

## Requirements

### Hardware
- Xbox Kinect v2 sensor
- USB 3.0 port (Intel or NEC chipset recommended)

### Software
- Ubuntu 20.04 or later
- ROS Noetic (or ROS2 Humble)
- libfreenect2 (installed and working)
- NiTE2 (skeleton tracking middleware)
- Python 3.8+
- NumPy, SciPy, transforms3d

## Installation

### 1. Install Dependencies

```bash
# Install ROS (if not already installed)
sudo apt install ros-noetic-desktop-full

# Install Python dependencies
pip install numpy scipy transforms3d rosbag pyyaml

# Ensure libfreenect2 and NiTE2 are installed (see docs/KINECT_SETUP.md)
```

### 2. Build the Project

```bash
cd ~/kinect-humanoid-bridge
mkdir build && cd build
cmake ..
make -j$(nproc)
```

### 3. Install (Optional)

```bash
sudo make install
```

## Quick Start

### 1. Start the Kinect Tracker

```bash
# Terminal 1: Start roscore
roscore

# Terminal 2: Run the tracker
./build/kinect_tracker

# Or use the launch file
roslaunch kinect_humanoid_bridge kinect_tracker.launch
```

### 2. Record a Motion

```bash
# Terminal 3: Record to rosbag
rosbag record -O my_motion.bag /kinect/skeleton /kinect/joint_states
```

Perform your motion in front of the Kinect, then Ctrl+C to stop recording.

### 3. Convert to Isaac Lab Format

```bash
# Convert rosbag to Isaac Lab NPZ format
python scripts/rosbag_to_npz.py \
    --input my_motion.bag \
    --output data/my_motion.npz \
    --fps 50 \
    --robot g1
```

### 4. Visualize the Data

```bash
# Visualize the captured motion
python scripts/visualize_data.py --input data/my_motion.npz
```

## ROS Topics

- `/kinect/skeleton` - Full skeleton data (custom HumanoidSkeleton message)
- `/kinect/joint_states` - Joint states for visualization in RViz
- `/kinect/status` - Tracker status and user detection

## Data Format

### Input: Kinect Skeleton
NiTE2 provides 15 body joints:
- HEAD, NECK, TORSO
- LEFT/RIGHT_SHOULDER, LEFT/RIGHT_ELBOW, LEFT/RIGHT_HAND
- LEFT/RIGHT_HIP, LEFT/RIGHT_KNEE, LEFT/RIGHT_FOOT

### Output: Isaac Lab NPZ

The NPZ file contains:
- `fps` - Frame rate (50 Hz)
- `joint_pos` - Robot joint positions (time_steps, 29)
- `joint_vel` - Robot joint velocities (time_steps, 29)
- `body_pos_w` - Body positions in world frame (time_steps, num_bodies, 3)
- `body_quat_w` - Body quaternions (w,x,y,z) in world frame (time_steps, num_bodies, 4)
- `body_lin_vel_w` - Body linear velocities (time_steps, num_bodies, 3)
- `body_ang_vel_w` - Body angular velocities (time_steps, num_bodies, 3)

## Retargeting

The system uses inverse kinematics to map human skeleton poses to robot joint angles. Configuration files in `config/retargeting_config.yaml` define the mapping for different robot models:

- Unitree G1 (29 DOF)
- Unitree H1 (coming soon)
- Custom robots (define your own mapping)

## Project Structure

```
kinect-humanoid-bridge/
├── README.md                  # This file
├── CMakeLists.txt            # Build configuration
├── package.xml               # ROS package manifest
├── include/                  # C++ headers
│   └── kinect_humanoid_bridge/
│       ├── kinect_tracker.h  # Kinect interface
│       ├── skeleton_data.h   # Data structures
│       └── ros_publisher.h   # ROS integration
├── src/                      # C++ source code
│   ├── kinect_tracker.cpp    # Main tracker implementation
│   ├── ros_publisher.cpp     # ROS publisher
│   └── main.cpp              # Entry point
├── scripts/                  # Python utilities
│   ├── rosbag_to_npz.py     # ROSbag → NPZ converter
│   └── visualize_data.py    # Data visualization
├── msg/                      # ROS message definitions
│   └── HumanoidSkeleton.msg # Custom skeleton message
├── config/                   # Configuration files
│   ├── kinect_config.yaml   # Kinect parameters
│   └── retargeting_config.yaml  # Robot retargeting
├── launch/                   # ROS launch files
│   └── kinect_tracker.launch
├── docs/                     # Documentation
│   ├── KINECT_SETUP.md      # Kinect installation guide
│   └── USAGE.md             # Detailed usage guide
└── data/                     # Output data directory
```

## Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for details on our code of conduct and the process for submitting pull requests.

## Use Cases

- **Humanoid robot imitation learning** in Isaac Lab
- **Motion capture for robotics research**
- **Human-robot interaction studies**
- **Affordable MoCap alternative** for research labs


}


- Issues: [GitHub Issues](https://github.com/yourusername/kinect-humanoid-bridge/issues)
- Email: petersen.b@northeastern.edu

---

