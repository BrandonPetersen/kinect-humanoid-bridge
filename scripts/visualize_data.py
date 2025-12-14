#!/usr/bin/env python3
"""
Visualize Isaac Lab NPZ motion data

Displays joint positions and body poses over time
"""

import argparse
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D


def load_npz(file_path):
    """Load NPZ file and print info"""
    print(f"Loading: {file_path}")
    data = np.load(file_path)

    print("\n=== NPZ File Contents ===")
    for key in data.files:
        print(f"  {key}: {data[key].shape} {data[key].dtype}")

    return data


def plot_joint_trajectories(data):
    """Plot joint position trajectories"""
    joint_pos = data['joint_pos']
    fps = float(data['fps'])
    num_frames, num_joints = joint_pos.shape

    time = np.arange(num_frames) / fps

    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('Joint Position Trajectories')

    # Plot legs
    axes[0].set_title('Leg Joints (0-11)')
    for i in range(min(12, num_joints)):
        axes[0].plot(time, joint_pos[:, i], label=f'J{i}', alpha=0.7)
    axes[0].set_ylabel('Angle (rad)')
    axes[0].grid(True)
    axes[0].legend(ncol=4, fontsize=8)

    # Plot waist
    axes[1].set_title('Waist Joints (12-14)')
    for i in range(12, min(15, num_joints)):
        axes[1].plot(time, joint_pos[:, i], label=f'J{i}', linewidth=2)
    axes[1].set_ylabel('Angle (rad)')
    axes[1].grid(True)
    axes[1].legend()

    # Plot arms
    axes[2].set_title('Arm Joints (15-28)')
    for i in range(15, num_joints):
        axes[2].plot(time, joint_pos[:, i], label=f'J{i}', alpha=0.7)
    axes[2].set_xlabel('Time (s)')
    axes[2].set_ylabel('Angle (rad)')
    axes[2].grid(True)
    axes[2].legend(ncol=4, fontsize=8)

    plt.tight_layout()
    return fig


def plot_body_poses_3d(data, frame_idx=0):
    """Plot body poses in 3D at a specific frame"""
    body_pos = data['body_pos_w']
    num_bodies = body_pos.shape[1]

    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot(111, projection='3d')

    pos = body_pos[frame_idx]  # (num_bodies, 3)

    # Plot body positions
    ax.scatter(pos[:, 0], pos[:, 1], pos[:, 2], c='blue', marker='o', s=100)

    # Annotate bodies
    for i in range(num_bodies):
        ax.text(pos[i, 0], pos[i, 1], pos[i, 2], f'B{i}', fontsize=8)

    # Draw connections (simplified skeleton)
    # Pelvis to legs
    connections = [
        (0, 1), (0, 4),  # pelvis to hips
        (1, 2), (2, 3),  # left leg
        (4, 5), (5, 6),  # right leg
        (0, 7),          # pelvis to torso
        (7, 8), (8, 9), (9, 10),   # left arm
        (7, 11), (11, 12), (12, 13)  # right arm
    ]

    for i, j in connections:
        if i < num_bodies and j < num_bodies:
            ax.plot([pos[i, 0], pos[j, 0]],
                   [pos[i, 1], pos[j, 1]],
                   [pos[i, 2], pos[j, 2]], 'r-', alpha=0.6)

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title(f'Body Poses at Frame {frame_idx}')

    # Equal aspect ratio
    max_range = np.array([pos[:, 0].max()-pos[:, 0].min(),
                          pos[:, 1].max()-pos[:, 1].min(),
                          pos[:, 2].max()-pos[:, 2].min()]).max() / 2.0

    mid_x = (pos[:, 0].max()+pos[:, 0].min()) * 0.5
    mid_y = (pos[:, 1].max()+pos[:, 1].min()) * 0.5
    mid_z = (pos[:, 2].max()+pos[:, 2].min()) * 0.5
    ax.set_xlim(mid_x - max_range, mid_x + max_range)
    ax.set_ylim(mid_y - max_range, mid_y + max_range)
    ax.set_zlim(mid_z - max_range, mid_z + max_range)

    return fig


def plot_velocities(data):
    """Plot joint and body velocities"""
    joint_vel = data['joint_vel']
    body_lin_vel = data['body_lin_vel_w']
    fps = float(data['fps'])

    num_frames = len(joint_vel)
    time = np.arange(num_frames) / fps

    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    fig.suptitle('Velocities')

    # Joint velocities (show mean across all joints)
    joint_vel_mag = np.linalg.norm(joint_vel, axis=1)
    axes[0].plot(time, joint_vel_mag, label='Joint velocity magnitude')
    axes[0].set_ylabel('Velocity (rad/s)')
    axes[0].set_title('Joint Velocities')
    axes[0].grid(True)
    axes[0].legend()

    # Body linear velocities
    body_vel_mag = np.linalg.norm(body_lin_vel, axis=2)  # (T, num_bodies)
    for i in range(min(3, body_vel_mag.shape[1])):
        axes[1].plot(time, body_vel_mag[:, i], label=f'Body {i}', alpha=0.7)
    axes[1].set_xlabel('Time (s)')
    axes[1].set_ylabel('Velocity (m/s)')
    axes[1].set_title('Body Linear Velocities')
    axes[1].grid(True)
    axes[1].legend()

    plt.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(description='Visualize Isaac Lab NPZ data')
    parser.add_argument('--input', '-i', required=True,
                       help='Input NPZ file')
    parser.add_argument('--frame', type=int, default=0,
                       help='Frame to visualize for 3D plot (default: 0)')
    parser.add_argument('--save', help='Save plots to directory')

    args = parser.parse_args()

    # Load data
    data = load_npz(args.input)

    # Print statistics
    fps = float(data['fps'])
    num_frames = len(data['joint_pos'])
    duration = num_frames / fps

    print(f"\n=== Motion Statistics ===")
    print(f"  FPS: {fps}")
    print(f"  Frames: {num_frames}")
    print(f"  Duration: {duration:.2f} seconds")
    print(f"  Joints: {data['joint_pos'].shape[1]}")
    print(f"  Bodies: {data['body_pos_w'].shape[1]}")

    # Create plots
    print("\nGenerating plots...")
    fig1 = plot_joint_trajectories(data)
    fig2 = plot_body_poses_3d(data, args.frame)
    fig3 = plot_velocities(data)

    # Save if requested
    if args.save:
        import os
        os.makedirs(args.save, exist_ok=True)
        fig1.savefig(f"{args.save}/joint_trajectories.png", dpi=150)
        fig2.savefig(f"{args.save}/body_poses_3d.png", dpi=150)
        fig3.savefig(f"{args.save}/velocities.png", dpi=150)
        print(f"  Saved plots to {args.save}/")
    else:
        plt.show()


if __name__ == '__main__':
    main()
