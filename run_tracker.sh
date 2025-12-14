#!/bin/bash
# Kinect Tracker Launcher - handles conda environment conflicts and NiTE2 paths

# Force system libraries to take precedence over conda
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH

# Remove conda from PATH temporarily
if [[ ! -z "${CONDA_DEFAULT_ENV}" ]]; then
    echo "Detected conda environment: ${CONDA_DEFAULT_ENV}"
    echo "Using system libraries for ROS2 compatibility..."
    # Filter out conda paths from LD_LIBRARY_PATH
    export LD_LIBRARY_PATH=$(echo $LD_LIBRARY_PATH | tr ':' '\n' | grep -v conda | tr '\n' ':' | sed 's/:$//')
fi

# Set NiTE2 data path
export NITE2_REDIST=$HOME/src/NiTE-Linux-x64-2.2/Redist
export NITE2_INSTALL=$HOME/src/NiTE-Linux-x64-2.2/Redist
echo "NiTE2 data path: $NITE2_REDIST"

# Source ROS2
echo "Sourcing ROS2 Humble..."
source /opt/ros/humble/setup.bash

# Source workspace
echo "Sourcing workspace..."
source ~/kinect-humanoid-bridge/install/setup.bash

# Run tracker
echo "Starting Kinect tracker..."
ros2 run kinect_humanoid_bridge kinect_tracker_node
