import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# export ASAN_OPTIONS=new_delete_type_mismatch=0 && colcon build --packages-select ur5e_robotiq_camera ur5e_robotiq_description ur5e_robotiq_gui_control --allow-overriding ur5e_robotiq_camera ur5e_robotiq_description ur5e_robotiq_gui_control --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="-fsanitize=address" -DCMAKE_C_FLAGS="-fsanitize=address"
# source install/setup.bash && ros2 launch ur5e_robotiq_gui_control gui_control.launch.py

def launch_setup(context, *args, **kwargs):
    description_package = "ur5e_robotiq_description"
    gui_control_package = "ur5e_robotiq_gui_control"

    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    world_file = LaunchConfiguration("world_file")
    controllers_file = LaunchConfiguration("controllers_file")
    gui_bridge_params_file = LaunchConfiguration("gui_bridge_params_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")

    view_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare(description_package),
            "/launch/view_ur5e_robotiq.launch.py",
        ]),
        launch_arguments={
            "ur_type": ur_type,
            "launch_rviz": launch_rviz,
            "gazebo_gui": gazebo_gui,
            "world_file": world_file,
            "controllers_file": controllers_file,
            "initial_positions_file": initial_positions_file,
        }.items(),
    )

    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[{"use_sim_time": True,
            "zeros": {
                "ur_robotiq_shoulder_pan_joint": 0.0,
                "ur_robotiq_shoulder_lift_joint": -1.5708,
                "ur_robotiq_elbow_joint": 1.5708,
                "ur_robotiq_wrist_1_joint": -1.5708,
                "ur_robotiq_wrist_2_joint": 0.0,
                "ur_robotiq_wrist_3_joint": 0.0,
                "ur_robotiq_robotiq_85_left_knuckle_joint": 0.0,
            },
            "joints": [
                "ur_robotiq_shoulder_pan_joint",
                "ur_robotiq_shoulder_lift_joint",
                "ur_robotiq_elbow_joint",
                "ur_robotiq_wrist_1_joint",
                "ur_robotiq_wrist_2_joint",
                "ur_robotiq_wrist_3_joint",
                "ur_robotiq_robotiq_85_left_knuckle_joint",
            ],
        }],
        remappings=[("joint_states", "/joint_states_gui_raw")],
    )

    gui_bridge_node = Node(
        package=gui_control_package,
        executable="gui_bridge",
        name="gui_bridge",
        output="screen",
        parameters=[gui_bridge_params_file, {"use_sim_time": True}],
    )

    nodes_to_start = [
        view_launch,
        joint_state_publisher_gui_node,
        gui_bridge_node
    ]

    return nodes_to_start


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument("ur_type", default_value="ur5e",
            description="Type/series of used UR robot.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("controllers_file",
            default_value="ur5e_robotiq_controllers.yaml",
            description="YAML file with controllers configuration.")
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
        DeclareLaunchArgument("world_file",
             default_value=os.path.join(
                get_package_share_directory("ur5e_robotiq_description"),
                "worlds",
                "pick_place.sdf",
            ),
            description="Gazebo world file.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("gui_bridge_params_file",
            default_value=os.path.join(
                get_package_share_directory("ur5e_robotiq_gui_control"),
                "config",
                "gui_bridge_params.yaml",
            ),
            description="YAML file for gui_bridge parameters.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("initial_positions_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("ur5e_robotiq_description"),
                "config",
                "initial_positions.yaml",
            ]),
            description="YAML file for UR arm initial joint positions.")
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
