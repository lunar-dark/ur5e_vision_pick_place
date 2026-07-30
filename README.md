# UR5e Vision Pick & Place

[**简体中文**](README.zh-CN.md) | **English**

A complete vision-guided pick-and-place pipeline for UR5e robotic arm with Robotiq 2F-85 gripper in Gazebo Fortress simulation, powered by MoveIt Task Constructor (MTC) and a simulated depth camera.

![System Overview](docs/images/gazebo%26rviz.png)

## Deployment Environment

| Component | Specification |
|-----------|--------------|
| OS | Ubuntu 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Simulator | Gazebo Fortress (Ignition) |
| Motion Planning | MoveIt 2 + MoveIt Task Constructor |
| Vision | OpenCV 4.x, Depth Camera (Gazebo simulated) |
| Robot | UR5e + Robotiq 2F-85 |
| IK Solver | KDL Kinematics Plugin |

## Features

- **Real-time color detection** — HSV-based segmentation for Blue, Red, and Green cubes via overhead depth camera
- **3D localization** — Pixel-to-camera projection with TF-based coordinate transform
- **MTC task pipeline** — Approach → Grasp → Lift → Transport → Place → Retreat
- **Collision-aware planning** — OMPL RRTConnect with fine collision checking (`longest_valid_segment_fraction: 0.005`)
- **Multi-object handling** — Sequentially pick and place all three cubes in a single run
- **Physical grasping** — Realistic gripper-cube interaction via Gazebo physics

## System Requirements

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill
- Gazebo Fortress

## Installation

### 1. Install ROS 2 Humble

```bash
sudo apt update && sudo apt install curl gnupg2 lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo sh -c 'echo "deb http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list'
sudo apt update
sudo apt install ros-humble-desktop
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. Install MoveIt 2

```bash
sudo apt install ros-humble-moveit \
  ros-humble-moveit-task-constructor \
  ros-humble-moveit-configs-utils \
  ros-humble-moveit-setup-assistant
```

### 3. Install Gazebo Fortress

```bash
sudo apt install gz-fortress
sudo apt install ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
  ros-humble-gz-ros2-control
```

### 4. Install Robot Descriptions and Controllers

```bash
sudo apt install ros-humble-ur-description ros-humble-robotiq-description \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-xacro \
  ros-humble-controller-manager
```

### 5. Install Vision Dependencies

```bash
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge libopencv-dev
```

### 6. Build the Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone git@github.com:lunar-dark/ur5e_vision_pick_place.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --allow-overriding \
  ur5e_robotiq_camera ur5e_robotiq_description ur5e_robotiq_moveit_config \
  pick_and_place vision_pick \
  --packages-select ur5e_robotiq_camera ur5e_robotiq_description \
  ur5e_robotiq_moveit_config pick_and_place vision_pick
source install/setup.bash
```

## Run

```bash
ros2 launch pick_and_place pick_and_place.launch.py
```

The launch sequence:
1. Start Gazebo with the pick-and-place world (table + 3 cubes + drop targets)
2. Spawn UR5e robot arm and overhead camera
3. Start ROS-Gazebo bridges for camera topics
4. Launch MoveGroup with MTC execution capability
5. Start the object detector and pick-and-place node
6. Open RViz with MoveIt plugin for planning visualization

## Gallery

| Scene | Description |
|-------|-------------|
| ![Gazebo & RViz](docs/images/gazebo%26rviz.png) | System overview: Gazebo simulation (left) and RViz planning scene (right) |
| ![Picking](docs/images/picking.png) | Robot gripper approaching a cube during pick operation |
| ![MTC Pipeline](docs/images/mtc.png) | MoveIt Task Constructor pipeline visualization in RViz |
| ![Debug Image](docs/images/debug%20image.png) | Object detector output with bounding boxes and 3D coordinates |
| ![Task Complete](docs/images/work%20finish.png) | All three cubes successfully placed at their drop targets |

## System Architecture

### Package Layout

```
src/
├── pick_and_place/          # MTC task building, planning, and execution (C++)
├── vision_pick/             # HSV color detection and 3D localization (C++/OpenCV)
├── ur5e_robotiq_description/        # UR5e + Robotiq URDF, SDF worlds
├── ur5e_robotiq_camera/             # RGB-D camera URDF and Gazebo sensor
├── ur5e_robotiq_moveit_config/      # MoveIt SRDF, kinematics, OMPL config
└── ur5e_robotiq_gui_control/        # Optional manual slider control (C++)
```

### MTC Task Pipeline

```
CurrentState (current joint state)
    ↓ Open gripper (named pose "open")
    ↓ Move to pick (OMPL RRTConnect, 15s timeout)
    ↓ ┌── SerialContainer: "pick object"
    │   ├── Approach object (Cartesian, descending along tool0 Z+)
    │   ├── Generate grasp pose (4 candidates, 90° steps around object Z)
    │   ├── Grasp pose IK (up to 8 solutions)
    │   ├── Allow collision (hand ↔ object)
    │   ├── Close gripper (named pose "close")
    │   ├── Attach object to gripper
    │   └── Lift object (Cartesian, ascending along world Z+)
    ↓ Move to place (OMPL + gripper interpolation)
    ↓ ┌── SerialContainer: "place object"
    │   ├── Generate place pose (from drop target coordinates)
    │   ├── Place pose IK (up to 2 solutions)
    │   ├── Open gripper
    │   ├── Forbid collision (hand ↔ object)
    │   ├── Detach object
    │   └── Retreat (Cartesian, ascending along world Z+)
    ↓ Return home (OMPL, 20s timeout)
```

### Data Flow

```
Camera (Gazebo) → ros_gz_bridge → /standalone_depth_camera/{image,depth_image,camera_info}
                                              ↓
                                    object_detector (10Hz)
                                              ↓
                                    /detected_objects (Detection2DArray)
                                              ↓
                                    PickPlaceTask::doTask()
                                              ↓
                                    createTask() → task.plan(5) → task.execute()
```

## ROS 2 Communication

### Topics

| Topic | Type | Publisher | Description |
|-------|------|-----------|-------------|
| `/standalone_depth_camera/image` | sensor_msgs/Image | camera_bridge | RGB image (queue=1) |
| `/standalone_depth_camera/depth_image` | sensor_msgs/Image | camera_bridge | Depth image (queue=1) |
| `/standalone_depth_camera/camera_info` | sensor_msgs/CameraInfo | camera_bridge | Camera intrinsics (queue=1) |
| `/detected_objects` | Detection2DArray | object_detector | Detection results at 10Hz |
| `/detected_objects/debug_image` | sensor_msgs/Image | object_detector | Annotated debug image |

### TF Frames

| Frame | Parent | Description |
|-------|--------|-------------|
| `world` | — | Global reference frame |
| `standalone_rgbd_camera_frame` | world | Camera mounting link |
| `standalone_rgbd_camera_optical_frame` | camera_frame | Optical frame (Z forward) |
| `ur_robotiq_base_link` | world | Robot base |
| `ur_robotiq_tool0` | ... | Tool flange (gripper mount) |
| `cube1/cube2/cube3` | world | Detected cubes (sorted by X) |

## Key Design Decisions

| Decision | Approach | Rationale |
|----------|----------|-----------|
| Grasp candidates | `angleDelta = M_PI/2` (4 directions) | Only face-orthogonal grasps to avoid finger penetration through cube corners |
| IK solver | KDL (search_resolution=0.005) | Sufficient precision (0.005m) for 5cm cube grasping |
| Collision check | `longest_valid_segment_fraction=0.005` | Fine-grained collision detection for cluttered scenes |
| Parameter declaration | `automatically_declare_parameters_from_overrides(true)` | Avoids double-declaration exceptions with MoveIt configs |
| Robot model loading | Reloaded in `initTask()` | Prevents coredump when MTC robot model pointer changes |

## Acknowledgments

This project references and adapts code from:
- [Depth_Camera_Simulation](https://github.com/aaqibmahamood/Depth_Camera_Simulation/tree/main) — Depth camera simulation setup in Gazebo
- [MoveIt Task Constructor](https://github.com/moveit/moveit_task_constructor) — Task planning framework
- [UR ROS 2 Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) — UR5e URDF models
- [Robotiq ROS 2](https://github.com/ros-industrial/robotiq) — Robotiq 2F-85 gripper description

## Troubleshooting

See [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) for common issues and solutions.

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.
