"""Camera launch: spawn camera, bridge topics, optionally start Gazebo."""

import os, xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    prefix = "standalone_"
    this_pkg = "ur5e_robotiq_camera"
    pkg_share = get_package_share_directory(this_pkg)
    default_world = os.path.join(pkg_share, "worlds", "warehouse.sdf")
    standalone_xacro = os.path.join(pkg_share, "urdf", "standalone_camera.xacro")

    camera_x = LaunchConfiguration("camera_x")
    camera_y = LaunchConfiguration("camera_y")
    camera_z = LaunchConfiguration("camera_z")
    camera_roll = LaunchConfiguration("camera_roll")
    camera_pitch = LaunchConfiguration("camera_pitch")
    camera_yaw = LaunchConfiguration("camera_yaw")
    world_file = LaunchConfiguration("world_file")
    start_gazebo = LaunchConfiguration("start_gazebo")
    launch_rviz = LaunchConfiguration("launch_rviz")

    declare_camera_x = DeclareLaunchArgument("camera_x", default_value="0.5")
    declare_camera_y = DeclareLaunchArgument("camera_y", default_value="0")
    declare_camera_z = DeclareLaunchArgument("camera_z", default_value="2")
    declare_camera_roll = DeclareLaunchArgument("camera_roll", default_value="0")
    declare_camera_pitch = DeclareLaunchArgument("camera_pitch", default_value="1.5708")
    declare_camera_yaw = DeclareLaunchArgument("camera_yaw", default_value="0")
    declare_world_file = DeclareLaunchArgument("world_file", default_value=default_world)
    declare_start_gazebo = DeclareLaunchArgument("start_gazebo", default_value="true")
    declare_launch_rviz = DeclareLaunchArgument("launch_rviz", default_value="true")

    ign_ip = SetEnvironmentVariable(
        name='IGN_IP', 
        value='127.0.0.1'
    )

    # Set ign sim resource path
    ign_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=
            os.environ.get('GZ_SIM_RESOURCE_PATH', '') + ':' +
            os.path.dirname(pkg_share)
    )

    open_ign = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
        launch_arguments={"gz_args": [" -r -v 4 ", world_file]}.items(),
        condition=IfCondition(start_gazebo),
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
        " sim_ignition:=", start_gazebo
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

    rviz_config_file = os.path.join(pkg_share, "rviz", "rgbd_camera.rviz")

    rviz_node = Node(
        package="rviz2", executable="rviz2",
        name="rviz2_camera",
        output="screen",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription([
        declare_camera_x, 
        declare_camera_y, 
        declare_camera_z,
        declare_camera_roll, 
        declare_camera_pitch, 
        declare_camera_yaw,
        declare_world_file, 
        declare_start_gazebo, 
        declare_launch_rviz,
        ign_ip,
        ign_resource_path,
        open_ign, 
        rsp_node, 
        spawn_node, 
        bridge, 
        rviz_node,
    ])
