#!/usr/bin/env python3
"""
Convert ROS2 bag skeleton data to Isaac Lab NPZ format

This script reads Kinect skeleton data from a ROS2 bag (SQLite format),
performs human-to-robot retargeting, and outputs an NPZ file compatible
with Isaac Lab imitation learning.
"""

import argparse
import numpy as np
from pathlib import Path
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation
from scipy.interpolate import interp1d
import sys

# Import the retargeting class from the original script
sys.path.append(str(Path(__file__).parent))
from rosbag_to_npz import HumanoidRetargeting, resample_trajectory, compute_velocities, create_isaac_lab_npz


def read_ros2bag_skeleton_data(bag_path: str):
    """
    Read skeleton data from ROS2 bag (SQLite format)

    Returns:
        positions: (T, 15, 3) array of joint positions in meters
        timestamps: (T,) array of timestamps in seconds
        avg_fps: average frame rate
    """
    print(f"Reading ROS2 bag: {bag_path}")

    positions_list = []
    timestamps_list = []

    # ROS2 bags are directories, not files
    bag_path = Path(bag_path)
    if not bag_path.exists():
        # Try adding _0 suffix (default ROS2 bag naming)
        bag_path = Path(str(bag_path) + "_0")
        if not bag_path.exists():
            raise ValueError(f"Bag path not found: {bag_path}")

    # Create typestore for message deserialization
    typestore = get_typestore(Stores.ROS2_HUMBLE)

    # Open ROS2 bag
    with Reader(bag_path) as reader:
        # Add message types from bag
        for conn in reader.connections:
            typestore.register(conn.msgtype)

        # Get connections for /kinect/poses topic
        connections = [x for x in reader.connections if x.topic == '/kinect/poses']

        if not connections:
            raise ValueError("No /kinect/poses topic found in bag!")

        print(f"  Found {len(connections)} connection(s) for /kinect/poses")

        # Read messages
        for connection, timestamp, rawdata in reader.messages(connections=connections):
            # Deserialize message
            msg = typestore.deserialize_cdr(rawdata, connection.msgtype)

            if len(msg.poses) != 15:
                continue  # Skip invalid frames

            # Extract positions (already in meters)
            positions = np.array([[p.position.x, p.position.y, p.position.z]
                                 for p in msg.poses])
            positions_list.append(positions)

            # Convert nanoseconds to seconds
            timestamp_sec = timestamp / 1e9
            timestamps_list.append(timestamp_sec)

    if len(positions_list) == 0:
        raise ValueError("No valid skeleton data found in ROS2 bag!")

    positions = np.array(positions_list)  # (T, 15, 3)
    timestamps = np.array(timestamps_list)

    # Compute average FPS
    if len(timestamps) > 1:
        dt = np.diff(timestamps)
        avg_fps = 1.0 / np.mean(dt)
    else:
        avg_fps = 30.0

    print(f"  Loaded {len(positions)} frames")
    print(f"  Duration: {timestamps[-1] - timestamps[0]:.2f} seconds")
    print(f"  Average FPS: {avg_fps:.1f}")

    return positions, timestamps, avg_fps


def main():
    parser = argparse.ArgumentParser(
        description="Convert ROS2 bag skeleton data to Isaac Lab NPZ format"
    )
    parser.add_argument('--input', '-i', required=True,
                       help='Input ROS2 bag directory (e.g., my_motion_0)')
    parser.add_argument('--output', '-o', required=True,
                       help='Output NPZ file')
    parser.add_argument('--fps', type=float, default=50.0,
                       help='Target FPS for output (default: 50)')
    parser.add_argument('--robot', default='g1',
                       help='Robot type (default: g1)')

    args = parser.parse_args()

    # Read ROS2 bag
    skeleton_positions, timestamps, input_fps = read_ros2bag_skeleton_data(args.input)

    # Resample to target FPS
    if abs(input_fps - args.fps) > 1.0:
        print(f"\nResampling from {input_fps:.1f} Hz to {args.fps:.1f} Hz...")
        skeleton_positions, num_frames = resample_trajectory(
            skeleton_positions, timestamps, args.fps
        )
        print(f"  Resampled to {num_frames} frames")

    # Create Isaac Lab NPZ
    create_isaac_lab_npz(skeleton_positions, args.fps, args.output, args.robot)

    print("\n=== Conversion Summary ===")
    print(f"Input:  {args.input}")
    print(f"Output: {args.output}")
    print(f"Robot:  {args.robot}")
    print(f"FPS:    {args.fps}")
    print("\nYou can now use this NPZ file with Isaac Lab for imitation learning!")


if __name__ == '__main__':
    main()
