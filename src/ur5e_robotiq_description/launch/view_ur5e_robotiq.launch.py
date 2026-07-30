import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# colcon build --packages-select ur5e_robotiq_camera ur5e_robotiq_description --allow-overriding ur5e_robotiq_camera ur5e_robotiq_description && source install/setup.bash && ros2 launch ur5e_robotiq_description view_ur5e_robotiq.launch.py

def launch_setup(context, *args, **kwargs):
    tf_prefix = "ur_robotiq_"
    ur_robotiq_desc_package = "ur5e_robotiq_description"
    rgbd_camera_package = "ur5e_robotiq_camera"
    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    world_file = LaunchConfiguration("world_file")
    controllers_file = LaunchConfiguration("controllers_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")

    initial_joint_controllers = PathJoinSubstitution([
        FindPackageShare(ur_robotiq_desc_package), "config", controllers_file
    ])

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([
            FindPackageShare(ur_robotiq_desc_package),
            "urdf", "ur5e_robotiq.urdf.xacro"
        ]),
        " ur_type:=", ur_type,
        " tf_prefix:=", tf_prefix,
        " use_fake_hardware:=false",
        " sim_ignition:=true",
        " simulation_controllers:=", initial_joint_controllers,
        " initial_positions_file:=", initial_positions_file,
    ])
    robot_description = {"robot_description": robot_description_content}

    ign_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.environ.get("GZ_SIM_RESOURCE_PATH", "") + ":"
              + os.path.dirname(get_package_share_directory(ur_robotiq_desc_package)) + ":"
              + os.path.dirname(get_package_share_directory(rgbd_camera_package))
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": [" -r -v 4 ", world_file]}.items(),
        condition=IfCondition(gazebo_gui),
    )

    gz_sim_nogui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": [" -s -r -v 4 ", world_file]}.items(),
        condition=UnlessCondition(gazebo_gui),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"use_sim_time": True}, robot_description],
    )

    rviz_config = PathJoinSubstitution([
        FindPackageShare(ur_robotiq_desc_package), "rviz", "view_robot.rviz"
    ])

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(launch_rviz),
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", "pick_place",
            "-string", robot_description_content,
            "-name", "ur_robotiq",
            "-allow_renaming", "true",
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
        parameters=[{"use_sim_time": True}],
    )

    ur_manipulator_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ur_manipulator_controller", "-c", "/controller_manager"],
        parameters=[{"use_sim_time": True}],
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "-c", "/controller_manager"],
        parameters=[{"use_sim_time": True}],
    )

    # Ensure controller spawners execute after gz_spawn_entity completes
    delay_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[
                joint_state_broadcaster_spawner,
                ur_manipulator_controller_spawner,
                gripper_controller_spawner,
            ],
        )
    )

    nodes_to_start = [
        ign_resource_path,
        gz_sim,
        gz_sim_nogui,
        clock_bridge,
        rsp_node,
        TimerAction(period=15.0, actions=[gz_spawn_entity]),
        delay_controllers,
        rviz_node,
    ]

    return nodes_to_start


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument("ur_type", default_value="ur5e",
            description="Type/series of used UR robot.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("launch_rviz", default_value="true",
            description="Launch RViz?")
    )
    declared_arguments.append(
        DeclareLaunchArgument("gazebo_gui", default_value="true",
            description="Start Gazebo with GUI?")
    )
    declared_arguments.append(
        DeclareLaunchArgument("controllers_file",
            default_value="ur5e_robotiq_controllers.yaml",
            description="YAML file with controllers configuration.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("world_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("ur5e_robotiq_description"),
                "worlds", "pick_place.sdf"
            ]),
            description="Gazebo world file.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("initial_positions_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("ur5e_robotiq_description"),
                "config", "initial_positions.yaml"
            ]),
            description="YAML file for UR arm initial joint positions.")
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])