# UR5e Vision Pick & Place

**简体中文** | [**English**](README.md)

基于 UR5e 机械臂 + Robotiq 2F-85 夹爪的视觉引导抓取流水线，运行于 Gazebo Fortress 仿真环境，集成 MoveIt Task Constructor (MTC) 运动规划与深度相机视觉感知。

![系统概览](docs/images/gazebo%26rviz.png)

## 运行环境

| 组件 | 规格 |
|-----------|--------------|
| 操作系统 | Ubuntu 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| 仿真器 | Gazebo Fortress (Ignition) |
| 运动规划 | MoveIt 2 + MoveIt Task Constructor |
| 视觉库 | OpenCV 4.x, 深度相机（Gazebo 仿真） |
| 机器人 | UR5e + Robotiq 2F-85 |
| 逆解求解器 | KDL Kinematics Plugin |

## 功能特性

- **实时颜色检测** — 基于 HSV 色彩空间分割，通过俯视深度相机识别蓝、红、绿三种立方体
- **三维定位** — 像素坐标到相机坐标投影，结合 TF 坐标系变换实现三维定位
- **MTC 任务流水线** — 接近 → 抓取 → 提升 → 搬运 → 放置 → 后退
- **碰撞感知规划** — OMPL RRTConnect 规划器，精细碰撞检测（`longest_valid_segment_fraction: 0.005`）
- **多目标处理** — 单次运行依次抓取三个立方体到指定位置
- **物理抓取** — 通过 Gazebo 物理引擎实现夹爪与立方体的真实交互

## 系统要求

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill
- Gazebo Fortress

## 安装

### 1. 安装 ROS 2 Humble

```bash
sudo apt update && sudo apt install curl gnupg2 lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo sh -c 'echo "deb http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list'
sudo apt update
sudo apt install ros-humble-desktop
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. 安装 MoveIt 2

```bash
sudo apt install ros-humble-moveit \
  ros-humble-moveit-task-constructor \
  ros-humble-moveit-configs-utils \
  ros-humble-moveit-setup-assistant
```

### 3. 安装 Gazebo Fortress

```bash
sudo apt install gz-fortress
sudo apt install ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
  ros-humble-gz-ros2-control
```

### 4. 安装机器人描述文件和控制器

```bash
sudo apt install ros-humble-ur-description ros-humble-robotiq-description \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-xacro \
  ros-humble-controller-manager
```

### 5. 安装视觉依赖

```bash
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge libopencv-dev
```

### 6. 编译工作空间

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

## 运行

```bash
ros2 launch pick_and_place pick_and_place.launch.py
```

启动流程：
1. 启动 Gazebo，加载抓取场景（桌面 + 3 个立方体 + 放置目标区域）
2. 生成 UR5e 机械臂和俯视相机
3. 启动 ROS-Gazebo 桥接，传输相机话题
4. 启动 MoveGroup 及 MTC 执行能力
5. 启动目标检测和抓取节点
6. 打开 RViz 并加载 MoveIt 插件显示规划可视化

## 截图展示

| 场景 | 说明 |
|-------|-------------|
| ![Gazebo 与 RViz](docs/images/gazebo%26rviz.png) | 系统整体概览：左侧 Gazebo 仿真、右侧 RViz 规划场景 |
| ![抓取中](docs/images/picking.png) | 机械臂夹爪接近立方体进行抓取 |
| ![MTC 流水线](docs/images/mtc.png) | RViz 中 MoveIt Task Constructor 流水线可视化 |
| ![调试图像](docs/images/debug%20image.png) | 目标检测器输出，显示边界框和三维坐标 |
| ![任务完成](docs/images/work%20finish.png) | 三个立方体全部成功放置到目标位置 |

## 系统架构

### 功能包布局

```
src/
├── pick_and_place/          # MTC 任务构建、规划和执行（C++）
├── vision_pick/             # HSV 颜色检测与三维定位（C++/OpenCV）
├── ur5e_robotiq_description/        # UR5e + Robotiq URDF 模型、SDF 世界
├── ur5e_robotiq_camera/             # RGB-D 相机 URDF 与 Gazebo 传感器
├── ur5e_robotiq_moveit_config/      # MoveIt SRDF、运动学、OMPL 配置
└── ur5e_robotiq_gui_control/        # 可选的手动滑条控制（C++）
```

### MTC 任务流水线

```
CurrentState（当前关节状态）
    ↓ 打开夹爪（命名位姿 "open"）
    ↓ 移动到抓取位置（OMPL RRTConnect，15s 超时）
    ↓ ┌── SerialContainer: "pick object"
    │   ├── 接近目标（笛卡尔直线，沿工具 Z+ 下降）
    │   ├── 生成抓取位姿（4 个候选，绕目标 Z 轴 90° 步进）
    │   ├── 抓取位姿 IK（最多 8 个解）
    │   ├── 允许碰撞（夹爪 ↔ 物体）
    │   ├── 闭合夹爪（命名位姿 "close"）
    │   ├── 附着物体到夹爪
    │   └── 提升物体（笛卡尔直线，沿世界 Z+ 上升）
    ↓ 移动到放置位置（OMPL + 夹爪插值）
    ↓ ┌── SerialContainer: "place object"
    │   ├── 生成放置位姿（从目标区域坐标读取）
    │   ├── 放置位姿 IK（最多 2 个解）
    │   ├── 打开夹爪
    │   ├── 禁用碰撞（夹爪 ↔ 物体）
    │   ├── 分离物体
    │   └── 后退（笛卡尔直线，沿世界 Z+ 上升）
    ↓ 返回初始位置（OMPL，20s 超时）
```

### 数据流

```
Camera (Gazebo) → ros_gz_bridge → /standalone_depth_camera/{image,depth_image,camera_info}
                                               ↓
                                     object_detector（10Hz）
                                               ↓
                                     /detected_objects (Detection2DArray)
                                               ↓
                                     PickPlaceTask::doTask()
                                               ↓
                                     createTask() → task.plan(5) → task.execute()
```

## ROS 2 通信

### 话题

| 话题 | 类型 | 发布者 | 说明 |
|-------|------|-----------|-------------|
| `/standalone_depth_camera/image` | sensor_msgs/Image | camera_bridge | RGB 图像（queue=1） |
| `/standalone_depth_camera/depth_image` | sensor_msgs/Image | camera_bridge | 深度图像（queue=1） |
| `/standalone_depth_camera/camera_info` | sensor_msgs/CameraInfo | camera_bridge | 相机内参（queue=1） |
| `/detected_objects` | Detection2DArray | object_detector | 检测结果，10Hz |
| `/detected_objects/debug_image` | sensor_msgs/Image | object_detector | 带标注的调试图像 |

### TF 坐标系

| 坐标系 | 父系 | 说明 |
|-------|--------|-------------|
| `world` | — | 全局参考系 |
| `standalone_rgbd_camera_frame` | world | 相机安装连杆 |
| `standalone_rgbd_camera_optical_frame` | camera_frame | 光学坐标系（Z 轴向前） |
| `ur_robotiq_base_link` | world | 机器人基座 |
| `ur_robotiq_tool0` | ... | 工具法兰（夹爪安装点） |
| `cube1/cube2/cube3` | world | 检测到的立方体（按 X 坐标排序） |

## 关键设计决策

| 决策 | 方案 | 原因 |
|----------|----------|-----------|
| 抓取候选方向 | `angleDelta = M_PI/2`（4 个方向） | 仅面正交抓取，避免夹爪从立方体角穿透 |
| IK 求解器 | KDL（search_resolution=0.005） | 0.005m 精度足以抓取 5cm 立方体 |
| 碰撞检查 | `longest_valid_segment_fraction=0.005` | 精细碰撞检查，适用于密集场景 |
| 参数声明 | `automatically_declare_parameters_from_overrides(true)` | 避免与 MoveIt 配置产生重复声明的异常 |
| 机器人模型加载 | 在 `initTask()` 中重新加载 | 防止 MTC 机器人模型指针变化时 segfault |

## 致谢

本项目参考并改编了以下开源项目：

- [Depth_Camera_Simulation](https://github.com/aaqibmahamood/Depth_Camera_Simulation/tree/main) — 深度相机在 Gazebo 中的仿真配置
- [MoveIt Task Constructor](https://github.com/moveit/moveit_task_constructor) — 任务规划框架
- [UR ROS 2 Description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) — UR5e URDF 模型
- [Robotiq ROS 2](https://github.com/ros-industrial/robotiq) — Robotiq 2F-85 夹爪描述

## 故障排查

详见 [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md)。

## 许可证

本项目基于 MIT 许可证开源。详见 [LICENSE](LICENSE) 文件。
