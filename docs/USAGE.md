# Detailed Usage Guide

## Complete Workflow

### 1. Hardware Setup

1. Connect Xbox Kinect v2 to USB 3.0 port
2. Verify detection: `lsusb | grep "Microsoft Corp"`
3. Should see: `ID 045e:02c4 Microsoft Corp. Xbox NUI Sensor`

### 2. Start the Tracker

#### Method A: Using Launch File
```bash
roslaunch kinect_humanoid_bridge kinect_tracker.launch
```

#### Method B: Manual Start
```bash
# Terminal 1: roscore
roscore

# Terminal 2: Tracker
rosrun kinect_humanoid_bridge kinect_tracker_node
```

#### Method C: With Auto-Recording
```bash
roslaunch kinect_humanoid_bridge kinect_tracker.launch record:=true record_file:=~/my_motion.bag
```

### 3. Capture Motion

1. Stand approximately 1.5-3 meters from the Kinect
2. Face the sensor
3. Wait for calibration (raise arms briefly if needed)
4. Perform your motion
5. Watch the console for tracking status

**Tips for Good Tracking:**
- Good lighting (avoid direct sunlight)
- Wear contrasting clothes
- Avoid occlusions (one person at a time)
- Stay within sensor's field of view
- Smooth, deliberate movements work best

### 4. Record Data

```bash
# In another terminal
rosbag record -O my_motion.bag /kinect/skeleton /kinect/joint_states /kinect/poses

# Or record everything
rosbag record -O my_motion.bag /kinect/*
```

When done, press Ctrl+C to stop recording.

### 5. Convert to Isaac Lab Format

```bash
python scripts/rosbag_to_npz.py \
    --input my_motion.bag \
    --output data/my_motion.npz \
    --fps 50 \
    --robot g1
```

**Parameters:**
- `--input`: Input ROSbag file
- `--output`: Output NPZ file path
- `--fps`: Target frame rate (default: 50 Hz)
- `--robot`: Robot model (default: g1)

### 6. Visualize the Result

```bash
python scripts/visualize_data.py --input data/my_motion.npz
```

Or save plots:
```bash
python scripts/visualize_data.py --input data/my_motion.npz --save plots/
```

### 7. Use in Isaac Lab

Copy the NPZ file to your Isaac Lab project:

```bash
cp data/my_motion.npz ~/isaac-spinning-up/source/motion_tracking/data/motions/npz/
```

Then use it for training:

```bash
cd ~/isaac-spinning-up
python scripts/train.py \
    --motion_file source/motion_tracking/data/motions/npz/my_motion.npz \
    # ... other training parameters
```

## ROS Topics Reference

### Published Topics

#### `/kinect/skeleton` (custom message)
Full skeleton data with all joints, positions, orientations, and confidence values.

#### `/kinect/joint_states` (sensor_msgs/JointState)
Joint positions for RViz visualization. Each Kinect joint is represented as 3 separate joints (x, y, z).

#### `/kinect/poses` (geometry_msgs/PoseArray)
Array of poses for all tracked joints. Useful for visualization and debugging.

#### `/kinect/status` (std_msgs/String)
Current tracker status:
- "Not initialized"
- "Initialized but not running"
- "Running - No users detected"
- "User detected - Calibrating..."
- "Tracking user [ID]"

## Data Format Details

### Kinect Skeleton (15 joints)
```
0: HEAD
1: NECK
2: TORSO
3: LEFT_SHOULDER
4: LEFT_ELBOW
5: LEFT_HAND
6: RIGHT_SHOULDER
7: RIGHT_ELBOW
8: RIGHT_HAND
9: LEFT_HIP
10: LEFT_KNEE
11: LEFT_FOOT
12: RIGHT_HIP
13: RIGHT_KNEE
14: RIGHT_FOOT
```

### Isaac Lab NPZ Format (Unitree G1)

**Joint order (29 DOF):**
```python
# Legs (12)
left_hip_pitch, left_hip_roll, left_hip_yaw
left_knee, left_ankle_pitch, left_ankle_roll
right_hip_pitch, right_hip_roll, right_hip_yaw
right_knee, right_ankle_pitch, right_ankle_roll

# Waist (3)
waist_yaw, waist_roll, waist_pitch

# Arms (14)
left_shoulder_pitch, left_shoulder_roll, left_shoulder_yaw
left_elbow, left_wrist_roll, left_wrist_pitch, left_wrist_yaw
right_shoulder_pitch, right_shoulder_roll, right_shoulder_yaw
right_elbow, right_wrist_roll, right_wrist_pitch, right_wrist_yaw
```

**Body links (14 tracked bodies):**
```python
pelvis
left_hip_roll_link, left_knee_link, left_ankle_roll_link
right_hip_roll_link, right_knee_link, right_ankle_roll_link
torso_link  # Anchor body
left_shoulder_roll_link, left_elbow_link, left_wrist_yaw_link
right_shoulder_roll_link, right_elbow_link, right_wrist_yaw_link
```

## Troubleshooting

### Kinect Not Detected
```bash
# Check USB connection
lsusb | grep Microsoft

# Check permissions
ls -l /dev/bus/usb/*/002  # Replace with your device

# Reload udev rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# Replug the Kinect
```

### No Users Detected
- Ensure good lighting
- Stand 1.5-3m from sensor
- Face the sensor directly
- Try raising arms to trigger calibration

### Calibration Fails
- Clear the space around you
- Make sure entire body is visible
- Try the "Psi pose" (arms raised in Y-shape)
- Check sensor angle (tilt slightly down)

### Poor Tracking Quality
- Reduce motion speed
- Avoid rapid rotations
- Keep limbs visible (no occlusions)
- Wear fitted clothing
- Improve lighting conditions

### ROSbag Conversion Errors
```bash
# Check bag contents
rosbag info my_motion.bag

# Verify topics
rostopic list

# Check message types
rostopic type /kinect/poses
```

### NPZ Validation
```python
import numpy as np
data = np.load('data/my_motion.npz')
print(data.files)  # Should show: fps, joint_pos, joint_vel, body_pos_w, etc.
print(data['joint_pos'].shape)  # Should be (T, 29)
print(data['body_pos_w'].shape)  # Should be (T, 14, 3)
```

## Advanced Usage

### Custom Recording Script

```python
#!/usr/bin/env python3
import rospy
import rosbag
from geometry_msgs.msg import PoseArray

class MotionRecorder:
    def __init__(self, filename):
        self.bag = rosbag.Bag(filename, 'w')
        rospy.Subscriber('/kinect/poses', PoseArray, self.callback)

    def callback(self, msg):
        self.bag.write('/kinect/poses', msg)

    def close(self):
        self.bag.close()

if __name__ == '__main__':
    rospy.init_node('motion_recorder')
    recorder = MotionRecorder('my_motion.bag')
    rospy.spin()
    recorder.close()
```

### Batch Processing

```bash
#!/bin/bash
# Convert all ROSbags in a directory

for bag in *.bag; do
    name=$(basename "$bag" .bag)
    echo "Converting $bag..."
    python scripts/rosbag_to_npz.py \
        --input "$bag" \
        --output "data/${name}.npz" \
        --fps 50 \
        --robot g1
done
```

### Real-time Monitoring

```bash
# Monitor tracking status
rostopic echo /kinect/status

# Monitor frame rate
rostopic hz /kinect/poses

# Monitor joint data
rostopic echo /kinect/joint_states
```

## Performance Optimization

### Increasing Capture Rate
Edit `config/kinect_config.yaml`:
```yaml
publish_rate: 60.0  # Increase from 30 to 60 Hz
```

### Reducing Latency
- Use `release` build: `catkin_make -DCMAKE_BUILD_TYPE=Release`
- Close unnecessary applications
- Use dedicated USB 3.0 controller

### Improving Tracking
- Calibrate Kinect angle for your height
- Use consistent lighting
- Mark floor positions for repeatable captures

## Integration Examples

### With MoveIt
```python
# Use skeleton data to control robot in MoveIt
from moveit_commander import RobotCommander, MoveGroupCommander

robot = RobotCommander()
group = MoveGroupCommander("whole_body")

# Subscribe to joint states and command robot
```

### With Gazebo
```python
# Replay motion in Gazebo simulation
import rospy
from sensor_msgs.msg import JointState

joint_pub = rospy.Publisher('/robot/joint_states', JointState, queue_size=10)
# Publish recorded joint states to simulated robot
```

### With Custom Retargeting
Modify `scripts/rosbag_to_npz.py` to add your own retargeting algorithm:

```python
class CustomRetargeting(HumanoidRetargeting):
    def skeleton_to_joint_angles(self, skeleton_positions):
        # Your custom IK or mapping here
        return joint_angles
```

## Best Practices

1. **Calibration**: Always wait for full skeleton calibration before recording
2. **Duration**: Keep motions 3-10 seconds for best results
3. **Repeatability**: Mark floor positions for consistent captures
4. **Validation**: Always visualize NPZ files before using in training
5. **Naming**: Use descriptive names: `walk_forward.npz`, `wave_hand.npz`
6. **Backup**: Keep ROSbags as source data, NPZ files can be regenerated

## Next Steps

- Capture a library of motions
- Train imitation learning policy in Isaac Lab
- Deploy to real robot
- Contribute your motions to the community!
