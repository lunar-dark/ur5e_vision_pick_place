import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node

# colcon build --packages-select ur5e_robotiq_camera vision_pick --allow-overriding ur5e_robotiq_camera && source install/setup.bash && ros2 launch vision_pick detection.launch.py

def generate_launch_description():
    prefix = "standalone_"
    camera_pkg = "ur5e_robotiq_camera"
    desc_pkg = "ur5e_robotiq_description"
    this_pkg = "vision_pick"

    camera_share = get_package_share_directory(camera_pkg)
    desc_share = get_package_share_directory(desc_pkg)
    this_share = get_package_share_directory(this_pkg)

    default_world = os.path.join(desc_share, "worlds", "pick_place.sdf")
    standalone_xacro = os.path.join(camera_share, "urdf", "standalone_camera.xacro")

    camera_x = LaunchConfiguration("camera_x")
    camera_y = LaunchConfiguration("camera_y")
    camera_z = LaunchConfiguration("camera_z")
    camera_roll = LaunchConfiguration("camera_roll")
    camera_pitch = LaunchConfiguration("camera_pitch")
    camera_yaw = LaunchConfiguration("camera_yaw")

    declare_camera_x = DeclareLaunchArgument("camera_x", default_value="0.5")
    declare_camera_y = DeclareLaunchArgument("camera_y", default_value="-0.8")
    declare_camera_z = DeclareLaunchArgument("camera_z", default_value="1.5")
    declare_camera_roll = DeclareLaunchArgument("camera_roll", default_value="0")
    declare_camera_pitch = DeclareLaunchArgument("camera_pitch", default_value="0.8")
    declare_camera_yaw = DeclareLaunchArgument("camera_yaw", default_value="1.5708")

    # GZ_SIM_RESOURCE_PATH must include all package paths for model URI resolution
    ign_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=
            os.environ.get("GZ_SIM_RESOURCE_PATH", "") + ":" +
            os.path.dirname(camera_share) + ":" +
            os.path.dirname(desc_share)
    )

    open_ign = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
        launch_arguments={"gz_args": [" -r -v 4 ", default_world]}.items(),
    )

    robot_description_content = Command([
        FindExecutable(name="xacro"), " ", standalone_xacro,
        " camera_x:=", camera_x,
        " camera_y:=", camera_y,
        " camera_z:=", camera_z,
        " camera_roll:=", camera_roll,
        " camera_pitch:=", camera_pitch,
        " camera_yaw:=", camera_yaw,
        " prefix:=", prefix,
        " sim_ignition:=true"
    ])

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_content}],
    )

    spawn_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_camera",
        arguments=["-string", robot_description_content, "-name", prefix],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/" + prefix + "depth_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/" + prefix + "depth_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/" + prefix + "depth_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked",
            "/" + prefix + "depth_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo",
        ],
    )

    detector_node = Node(
        package="vision_pick",
        executable="object_detector",
        name="object_detector",
        output="screen",
        parameters=[os.path.join(this_share, "config", "detector_params.yaml")],
        emulate_tty=True,
    )

    rviz_config_file = os.path.join(this_share, "rviz", "rgbd_camera.rviz")

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_detection",
        output="screen",
        arguments=["-d", rviz_config_file],
    )

    return LaunchDescription([
        declare_camera_x,
        declare_camera_y,
        declare_camera_z,
        declare_camera_roll,
        declare_camera_pitch,
        declare_camera_yaw,
        ign_resource_path,
        open_ign,
        rsp_node,
        spawn_node,
        bridge,
        detector_node,
        rviz_node,
    ])
