# ROS 2 Lab 3
## Autonomous Pick-and-Place with Action Servers & Kinematics

## 1. Project Overview

This project implements an autonomous pick-and-place sequence for a simulated robotic arm using ROS 2 Jazzy.

The system uses a custom ROS 2 Action Server, Forward Kinematics (FK), Inverse Kinematics (IK), and a Joint Trajectory Controller to move the robotic arm between specified pick and drop positions.

## 2. Technologies Used

- ROS 2 Jazzy
- Ubuntu 24.04
- Python
- C++
- URDF (Unified Robot Description Format)
- Gazebo Simulation
- ROS 2 Actions
- Forward and Inverse Kinematics
- Joint Trajectory Controller

## 3. Project Structure

The workspace contains five ROS 2 packages:

| Package | Description |
|---|---|
| `arm_controller` | Robot control, kinematics, and action server |
| `arm_description` | Robot URDF model and description |
| `arm_gui` | Graphical user interface |
| `arm_simulation` | Robot simulation configuration |
| `pick_and_place_interfaces` | Custom action interface |

## 4. Custom Action Interface

**Action Name:** `/pick_and_place`

**Interface:** `PickAndPlace.action`

### Goal
- `geometry_msgs/Pose pick_pose`
- `geometry_msgs/Pose drop_pose`

### Result
- `bool success`

### Feedback
- `int32 distance`
- `int8 status`

### Execution Status

| Status | Description |
|---|---|
| 0 | Moving to pick position |
| 1 | Gripping |
| 2 | Moving to drop position |
| 3 | Dropping |

## 5. Kinematics

The project implements two main kinematics operations:

**Forward Kinematics (FK):**
Calculates the end-effector position based on the current robot joint angles.

**Inverse Kinematics (IK):**
Calculates the required joint angles to reach a specified target position.

The system also checks whether target positions are reachable within the robot's workspace.

## 6. Installation and Build

### Requirements
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo
- colcon
- rosdep

### Step 1: Source ROS 2

```bash
source /opt/ros/jazzy/setup.bash
```

### Step 2: Navigate to the Workspace

```bash
cd ~/lab3
```

### Step 3: Install Dependencies

```bash
rosdep install --from-paths src --ignore-src -r -y
```

### Step 4: Build the Workspace

```bash
colcon build
```

### Step 5: Source the Workspace

```bash
source install/setup.bash
```

## 7. Running the Project

First, launch the Gazebo simulation and activate the robot controllers using the launch files provided in `arm_simulation`.

Then, open another terminal and start the action server:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/lab3
source install/setup.bash

ros2 run arm_controller pick_and_place_server --ros-args -p use_sim_time:=true
```

## 8. Sending a Pick-and-Place Goal

Use the following command to send a pick-and-place goal:

```bash
ros2 action send_goal /pick_and_place \
pick_and_place_interfaces/action/PickAndPlace "
pick_pose:
  position:
    x: 0.29031
    y: 0.0
    z: 0.18547
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
drop_pose:
  position:
    x: 0.28488
    y: 0.07274
    z: 0.2
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
" --feedback
```

## 9. Important Notes

- The action server uses simulation time and should be launched with `use_sim_time:=true`.
- The current robot model does not include an actuated gripper.
- Therefore, gripping and dropping are software placeholders and do not physically operate a gripper.
- Target reachability depends on the robot dimensions and kinematic model.

## 10. Build Verification

After building, check the available packages:

```bash
ros2 pkg list | grep -E 'arm_|pick_and_place'
```

## 11. GitHub Repository

**Repository:** [ROS 2 Lab 3](https://github.com/bti5aa/lab3)

**Owner:** `bti5aa`

**Branch:** `main`

---

*ROS 2 Jazzy – Autonomous Pick-and-Place Robotic Arm Project*
