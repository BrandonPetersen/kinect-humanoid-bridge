#!/usr/bin/env python3
"""
Convert ROSbag skeleton data to Isaac Lab NPZ format

This script reads Kinect skeleton data from a ROSbag, performs human-to-robot
retargeting, and outputs an NPZ file compatible with Isaac Lab imitation learning.
"""

import argparse
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation
from scipy.interpolate import interp1d
import yaml
import os
from typing import Dict, List, Tuple


class HumanoidRetargeting:
    """
    Retarget human skeleton to humanoid robot joints

    Maps 15 Kinect joints to 29-DOF humanoid robot (Unitree G1)
    """

    # Kinect joint indices
    KINECT_JOINTS = {
        'HEAD': 0, 'NECK': 1, 'TORSO': 2,
        'LEFT_SHOULDER': 3, 'LEFT_ELBOW': 4, 'LEFT_HAND': 5,
        'RIGHT_SHOULDER': 6, 'RIGHT_ELBOW': 7, 'RIGHT_HAND': 8,
        'LEFT_HIP': 9, 'LEFT_KNEE': 10, 'LEFT_FOOT': 11,
        'RIGHT_HIP': 12, 'RIGHT_KNEE': 13, 'RIGHT_FOOT': 14
    }

    # G1 robot joint order (29 DOF)
    G1_JOINT_NAMES = [
        # Legs (12)
        'left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint',
        'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint',
        'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint',
        'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint',
        # Waist (3)
        'waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint',
        # Arms (14)
        'left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint',
        'left_elbow_joint', 'left_wrist_roll_joint', 'left_wrist_pitch_joint', 'left_wrist_yaw_joint',
        'right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
        'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint'
    ]

    # Tracked body names (14 bodies for motion tracking)
    G1_BODY_NAMES = [
        "pelvis",
        "left_hip_roll_link", "left_knee_link", "left_ankle_roll_link",
        "right_hip_roll_link", "right_knee_link", "right_ankle_roll_link",
        "torso_link",  # Anchor body
        "left_shoulder_roll_link", "left_elbow_link", "left_wrist_yaw_link",
        "right_shoulder_roll_link", "right_elbow_link", "right_wrist_yaw_link",
    ]

    def __init__(self, robot_type='g1'):
        self.robot_type = robot_type
        if robot_type != 'g1':
            raise ValueError(f"Robot type '{robot_type}' not supported yet. Only 'g1' is implemented.")

    def skeleton_to_joint_angles(self, skeleton_positions: np.ndarray) -> np.ndarray:
        """
        Convert skeleton joint positions to robot joint angles

        Args:
            skeleton_positions: (15, 3) array of Kinect joint positions in meters

        Returns:
            (29,) array of robot joint angles in radians
        """
        num_joints = len(self.G1_JOINT_NAMES)
        joint_angles = np.zeros(num_joints)

        # Extract key points
        torso = skeleton_positions[self.KINECT_JOINTS['TORSO']]
        neck = skeleton_positions[self.KINECT_JOINTS['NECK']]

        # Left arm
        l_shoulder = skeleton_positions[self.KINECT_JOINTS['LEFT_SHOULDER']]
        l_elbow = skeleton_positions[self.KINECT_JOINTS['LEFT_ELBOW']]
        l_hand = skeleton_positions[self.KINECT_JOINTS['LEFT_HAND']]

        # Right arm
        r_shoulder = skeleton_positions[self.KINECT_JOINTS['RIGHT_SHOULDER']]
        r_elbow = skeleton_positions[self.KINECT_JOINTS['RIGHT_ELBOW']]
        r_hand = skeleton_positions[self.KINECT_JOINTS['RIGHT_HAND']]

        # Left leg
        l_hip = skeleton_positions[self.KINECT_JOINTS['LEFT_HIP']]
        l_knee = skeleton_positions[self.KINECT_JOINTS['LEFT_KNEE']]
        l_foot = skeleton_positions[self.KINECT_JOINTS['LEFT_FOOT']]

        # Right leg
        r_hip = skeleton_positions[self.KINECT_JOINTS['RIGHT_HIP']]
        r_knee = skeleton_positions[self.KINECT_JOINTS['RIGHT_KNEE']]
        r_foot = skeleton_positions[self.KINECT_JOINTS['RIGHT_FOOT']]

        # === LEG JOINTS ===
        # Left leg
        joint_angles[0] = self._compute_hip_pitch(torso, l_hip, l_knee)      # left_hip_pitch
        joint_angles[1] = self._compute_hip_roll(torso, l_hip, l_knee)       # left_hip_roll
        joint_angles[2] = 0.0                                                 # left_hip_yaw (simplified)
        joint_angles[3] = self._compute_knee_angle(l_hip, l_knee, l_foot)    # left_knee
        joint_angles[4] = self._compute_ankle_pitch(l_knee, l_foot)          # left_ankle_pitch
        joint_angles[5] = 0.0                                                 # left_ankle_roll (simplified)

        # Right leg
        joint_angles[6] = self._compute_hip_pitch(torso, r_hip, r_knee)      # right_hip_pitch
        joint_angles[7] = self._compute_hip_roll(torso, r_hip, r_knee)       # right_hip_roll
        joint_angles[8] = 0.0                                                 # right_hip_yaw (simplified)
        joint_angles[9] = self._compute_knee_angle(r_hip, r_knee, r_foot)    # right_knee
        joint_angles[10] = self._compute_ankle_pitch(r_knee, r_foot)         # right_ankle_pitch
        joint_angles[11] = 0.0                                                # right_ankle_roll (simplified)

        # === WAIST JOINTS ===
        joint_angles[12] = 0.0  # waist_yaw (simplified)
        joint_angles[13] = 0.0  # waist_roll (simplified)
        joint_angles[14] = 0.0  # waist_pitch (simplified)

        # === ARM JOINTS ===
        # Left arm
        joint_angles[15] = self._compute_shoulder_pitch(torso, l_shoulder, l_elbow)   # left_shoulder_pitch
        joint_angles[16] = self._compute_shoulder_roll(neck, l_shoulder, l_elbow)     # left_shoulder_roll
        joint_angles[17] = 0.0                                                         # left_shoulder_yaw (simplified)
        joint_angles[18] = self._compute_elbow_angle(l_shoulder, l_elbow, l_hand)     # left_elbow
        joint_angles[19] = 0.0                                                         # left_wrist_roll (simplified)
        joint_angles[20] = 0.0                                                         # left_wrist_pitch (simplified)
        joint_angles[21] = 0.0                                                         # left_wrist_yaw (simplified)

        # Right arm
        joint_angles[22] = self._compute_shoulder_pitch(torso, r_shoulder, r_elbow)   # right_shoulder_pitch
        joint_angles[23] = self._compute_shoulder_roll(neck, r_shoulder, r_elbow)     # right_shoulder_roll
        joint_angles[24] = 0.0                                                         # right_shoulder_yaw (simplified)
        joint_angles[25] = self._compute_elbow_angle(r_shoulder, r_elbow, r_hand)     # right_elbow
        joint_angles[26] = 0.0                                                         # right_wrist_roll (simplified)
        joint_angles[27] = 0.0                                                         # right_wrist_pitch (simplified)
        joint_angles[28] = 0.0                                                         # right_wrist_yaw (simplified)

        return joint_angles

    def _compute_angle_between_vectors(self, v1: np.ndarray, v2: np.ndarray) -> float:
        """Compute angle between two vectors"""
        v1_norm = v1 / (np.linalg.norm(v1) + 1e-8)
        v2_norm = v2 / (np.linalg.norm(v2) + 1e-8)
        cos_angle = np.clip(np.dot(v1_norm, v2_norm), -1.0, 1.0)
        return np.arccos(cos_angle)

    def _compute_hip_pitch(self, torso, hip, knee) -> float:
        """Compute hip pitch angle"""
        torso_to_hip = hip - torso
        hip_to_knee = knee - hip
        # Project to sagittal plane (YZ)
        v1 = np.array([0, torso_to_hip[1], torso_to_hip[2]])
        v2 = np.array([0, hip_to_knee[1], hip_to_knee[2]])
        angle = self._compute_angle_between_vectors(v1, v2)
        return angle - np.pi  # Offset to match robot convention

    def _compute_hip_roll(self, torso, hip, knee) -> float:
        """Compute hip roll angle"""
        torso_to_hip = hip - torso
        hip_to_knee = knee - hip
        # Project to frontal plane (XZ)
        v1 = np.array([torso_to_hip[0], 0, torso_to_hip[2]])
        v2 = np.array([hip_to_knee[0], 0, hip_to_knee[2]])
        angle = self._compute_angle_between_vectors(v1, v2)
        return angle - np.pi/2

    def _compute_knee_angle(self, hip, knee, foot) -> float:
        """Compute knee angle"""
        hip_to_knee = knee - hip
        knee_to_foot = foot - knee
        angle = self._compute_angle_between_vectors(hip_to_knee, knee_to_foot)
        return np.pi - angle  # Knee flexion

    def _compute_ankle_pitch(self, knee, foot) -> float:
        """Compute ankle pitch angle"""
        knee_to_foot = foot - knee
        # Assume foot should be level with ground
        vertical = np.array([0, 0, -1])
        angle = self._compute_angle_between_vectors(knee_to_foot, vertical)
        return angle - np.pi/2

    def _compute_shoulder_pitch(self, torso, shoulder, elbow) -> float:
        """Compute shoulder pitch angle"""
        shoulder_to_elbow = elbow - shoulder
        # Reference: arm hanging down
        down = np.array([0, 0, -1])
        angle = self._compute_angle_between_vectors(shoulder_to_elbow, down)
        return angle

    def _compute_shoulder_roll(self, neck, shoulder, elbow) -> float:
        """Compute shoulder roll (abduction/adduction)"""
        neck_to_shoulder = shoulder - neck
        shoulder_to_elbow = elbow - shoulder
        # Project to frontal plane
        v1 = np.array([neck_to_shoulder[0], 0, neck_to_shoulder[2]])
        v2 = np.array([shoulder_to_elbow[0], 0, shoulder_to_elbow[2]])
        angle = self._compute_angle_between_vectors(v1, v2)
        return angle - np.pi/2

    def _compute_elbow_angle(self, shoulder, elbow, hand) -> float:
        """Compute elbow flexion angle"""
        shoulder_to_elbow = elbow - shoulder
        elbow_to_hand = hand - elbow
        angle = self._compute_angle_between_vectors(shoulder_to_elbow, elbow_to_hand)
        return np.pi - angle  # Elbow flexion


def read_rosbag_skeleton_data(bag_path: str) -> Tuple[np.ndarray, np.ndarray, float]:
    """
    Read skeleton data from ROSbag

    Returns:
        positions: (T, 15, 3) array of joint positions in meters
        timestamps: (T,) array of timestamps in seconds
        avg_fps: average frame rate
    """
    print(f"Reading ROSbag: {bag_path}")

    positions_list = []
    timestamps_list = []

    bag = rosbag.Bag(bag_path)

    # Read skeleton poses
    for topic, msg, t in bag.read_messages(topics=['/kinect/poses']):
        if len(msg.poses) != 15:
            continue  # Skip invalid frames

        # Extract positions (already in meters from ROS publisher)
        positions = np.array([[p.position.x, p.position.y, p.position.z]
                             for p in msg.poses])
        positions_list.append(positions)
        timestamps_list.append(t.to_sec())

    bag.close()

    if len(positions_list) == 0:
        raise ValueError("No skeleton data found in ROSbag!")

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


def resample_trajectory(data: np.ndarray, timestamps: np.ndarray,
                        target_fps: float) -> Tuple[np.ndarray, int]:
    """
    Resample trajectory to target FPS using linear interpolation

    Args:
        data: (T, ...) array to resample
        timestamps: (T,) original timestamps
        target_fps: target frame rate

    Returns:
        resampled_data: resampled array
        num_frames: number of output frames
    """
    duration = timestamps[-1] - timestamps[0]
    num_frames = int(duration * target_fps) + 1

    # New uniform timestamps
    new_timestamps = np.linspace(timestamps[0], timestamps[-1], num_frames)

    # Interpolate
    original_shape = data.shape
    data_flat = data.reshape(len(data), -1)  # (T, D)

    interpolator = interp1d(timestamps, data_flat, axis=0, kind='linear',
                           fill_value='extrapolate')
    resampled_flat = interpolator(new_timestamps)

    # Reshape back
    new_shape = (num_frames,) + original_shape[1:]
    resampled_data = resampled_flat.reshape(new_shape)

    return resampled_data, num_frames


def compute_velocities(data: np.ndarray, fps: float) -> np.ndarray:
    """
    Compute velocities using numerical differentiation

    Args:
        data: (T, ...) array of positions/angles
        fps: frame rate

    Returns:
        velocities: (T, ...) array of velocities
    """
    dt = 1.0 / fps
    velocities = np.gradient(data, dt, axis=0)
    return velocities


def create_isaac_lab_npz(skeleton_positions: np.ndarray, fps: float,
                         output_path: str, robot_type: str = 'g1'):
    """
    Create Isaac Lab NPZ file from skeleton data

    Args:
        skeleton_positions: (T, 15, 3) skeleton joint positions in meters
        fps: frame rate
        output_path: output NPZ file path
        robot_type: robot model ('g1')
    """
    print(f"\nConverting to Isaac Lab format...")

    num_frames = len(skeleton_positions)
    retargeter = HumanoidRetargeting(robot_type)

    # Convert skeleton to joint angles for each frame
    print("  Retargeting human motion to robot joints...")
    joint_pos = np.zeros((num_frames, 29))
    for i in range(num_frames):
        joint_pos[i] = retargeter.skeleton_to_joint_angles(skeleton_positions[i])

    # Compute joint velocities
    print("  Computing joint velocities...")
    joint_vel = compute_velocities(joint_pos, fps)

    # For body poses, we create simplified estimates based on skeleton
    # In a full implementation, you would run forward kinematics through Isaac Lab
    print("  Estimating body poses...")
    num_bodies = 14

    # Use skeleton positions as proxies for body positions
    # Map skeleton joints to body links (simplified)
    body_pos_w = np.zeros((num_frames, num_bodies, 3))
    body_quat_w = np.zeros((num_frames, num_bodies, 4))
    body_quat_w[:, :, 0] = 1.0  # Identity quaternions (w=1)

    # Map approximate body positions from skeleton
    for i in range(num_frames):
        skel = skeleton_positions[i]
        # Pelvis
        body_pos_w[i, 0] = (skel[9] + skel[12]) / 2  # Average of hips
        # Left leg links
        body_pos_w[i, 1] = skel[9]   # left hip
        body_pos_w[i, 2] = skel[10]  # left knee
        body_pos_w[i, 3] = skel[11]  # left ankle
        # Right leg links
        body_pos_w[i, 4] = skel[12]  # right hip
        body_pos_w[i, 5] = skel[13]  # right knee
        body_pos_w[i, 6] = skel[14]  # right ankle
        # Torso (anchor)
        body_pos_w[i, 7] = skel[2]   # torso
        # Left arm links
        body_pos_w[i, 8] = skel[3]   # left shoulder
        body_pos_w[i, 9] = skel[4]   # left elbow
        body_pos_w[i, 10] = skel[5]  # left hand
        # Right arm links
        body_pos_w[i, 11] = skel[6]  # right shoulder
        body_pos_w[i, 12] = skel[7]  # right elbow
        body_pos_w[i, 13] = skel[8]  # right hand

    # Compute body velocities
    print("  Computing body velocities...")
    body_lin_vel_w = compute_velocities(body_pos_w, fps)
    body_ang_vel_w = np.zeros((num_frames, num_bodies, 3))  # Simplified: zero angular velocity

    # Save to NPZ
    print(f"  Saving to {output_path}...")
    np.savez(
        output_path,
        fps=np.array([fps]),
        joint_pos=joint_pos.astype(np.float32),
        joint_vel=joint_vel.astype(np.float32),
        body_pos_w=body_pos_w.astype(np.float32),
        body_quat_w=body_quat_w.astype(np.float32),
        body_lin_vel_w=body_lin_vel_w.astype(np.float32),
        body_ang_vel_w=body_ang_vel_w.astype(np.float32)
    )

    print(f"\n✓ Conversion complete!")
    print(f"  Output: {output_path}")
    print(f"  Frames: {num_frames}")
    print(f"  FPS: {fps}")
    print(f"  Duration: {num_frames/fps:.2f} seconds")
    print(f"  Joint positions shape: {joint_pos.shape}")
    print(f"  Body positions shape: {body_pos_w.shape}")


def main():
    parser = argparse.ArgumentParser(
        description="Convert ROSbag skeleton data to Isaac Lab NPZ format"
    )
    parser.add_argument('--input', '-i', required=True,
                       help='Input ROSbag file')
    parser.add_argument('--output', '-o', required=True,
                       help='Output NPZ file')
    parser.add_argument('--fps', type=float, default=50.0,
                       help='Target FPS for output (default: 50)')
    parser.add_argument('--robot', default='g1',
                       help='Robot type (default: g1)')

    args = parser.parse_args()

    # Read ROSbag
    skeleton_positions, timestamps, input_fps = read_rosbag_skeleton_data(args.input)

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
