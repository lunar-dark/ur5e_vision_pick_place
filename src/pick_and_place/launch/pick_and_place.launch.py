import os
import xacro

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
from moveit_configs_utils import MoveItConfigsBuilder

# colcon build --executor sequential --allow-overriding ur5e_robotiq_camera ur5e_robotiq_description ur5e_robotiq_moveit_config pick_and_place vision_pick --packages-select ur5e_robotiq_camera ur5e_robotiq_description ur5e_robotiq_moveit_config pick_and_place vision_pick && source install/setup.bash && ros2 launch pick_and_place pick_and_place.launch.py

def launch_setup(context, *args, **kwargs):
    tf_prefix = "ur_robotiq_"
    camera_prefix = "standalone_"

    ur_robotiq_desc_package = "ur5e_robotiq_description"
    rgbd_camera_package = "ur5e_robotiq_camera"
    vision_package = "vision_pick"
    moveit_package = "ur5e_robotiq_moveit_config"
    ur_robotiq_desc_share = get_package_share_directory(ur_robotiq_desc_package)
    camera_share = get_package_share_directory(rgbd_camera_package)
    vision_share = get_package_share_directory(vision_package)
    moveit_share = get_package_share_directory(moveit_package)

    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    world_file = LaunchConfiguration("world_file")
    controllers_file = LaunchConfiguration("controllers_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")
    camera_x = LaunchConfiguration("camera_x")
    camera_y = LaunchConfiguration("camera_y")
    camera_z = LaunchConfiguration("camera_z")
    camera_roll = LaunchConfiguration("camera_roll")
    camera_pitch = LaunchConfiguration("camera_pitch")
    camera_yaw = LaunchConfiguration("camera_yaw")

    initial_joint_controllers = PathJoinSubstitution([
        ur_robotiq_desc_share, "config", controllers_file
    ])

    ur5e_robotiq_xacro = os.path.join(ur_robotiq_desc_share, "urdf", "ur5e_robotiq.urdf.xacro")
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ", ur5e_robotiq_xacro,
        " ur_type:=", ur_type,
        " tf_prefix:=", tf_prefix,
        " use_fake_hardware:=false",
        " sim_ignition:=true",
        " simulation_controllers:=", initial_joint_controllers,
        " initial_positions_file:=", initial_positions_file,
    ])

    standalone_xacro = os.path.join(camera_share, "urdf", "standalone_camera.xacro")
    camera_robot_description = Command([
        FindExecutable(name="xacro"), " ", standalone_xacro,
        " camera_x:=", camera_x,
        " camera_y:=", camera_y,
        " camera_z:=", camera_z,
        " camera_roll:=", camera_roll,
        " camera_pitch:=", camera_pitch,
        " camera_yaw:=", camera_yaw,
        " prefix:=", camera_prefix,
        " sim_ignition:=true"
    ])

    # GZ_SIM_RESOURCE_PATH
    ign_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.environ.get("GZ_SIM_RESOURCE_PATH", "") + ":"
              + os.path.dirname(ur_robotiq_desc_share) + ":"
              + os.path.dirname(camera_share)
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

    ur_rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[
            {"use_sim_time": True}, 
            {"robot_description": robot_description_content}
        ],
    )

    # Standalone camera RSP (for camera TF)
    camera_rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="standalone_camera_state_publisher",
        output="screen",
        parameters=[
            {"use_sim_time": True}, 
            {"robot_description": camera_robot_description}
        ],
    )

    ur_spawn_node = Node(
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

    # Spawn standalone camera in the same Gazebo world
    camera_spawn_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_standalone_camera",
        arguments=["-string", camera_robot_description, "-name", camera_prefix + "camera"],
        output="screen",
    )

    # Camera bridge
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/" + camera_prefix + "depth_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/" + camera_prefix + "depth_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/" + camera_prefix + "depth_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked",
            "/" + camera_prefix + "depth_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo",
        ],
        parameters=[{"use_sim_time": True}],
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

    # Object detector
    detector_node = Node(
        package="vision_pick",
        executable="object_detector",
        name="object_detector",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            os.path.join(vision_share, "config", "detector_params.yaml")
        ],
    )

    # Start camera bridge and detector after camera spawn completes
    delay_camera_nodes = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=camera_spawn_node,
            on_exit=[
                camera_bridge,
                detector_node,
            ],
        )
    )

    # MoveIt move_group
    # Load all MoveIt configs from the moveit_config package
    moveit_config = MoveItConfigsBuilder("ur5e_robotiq", package_name=moveit_package).to_dict()

    # Load MTC execution capability for move_group (provides /execute_task_solution action server)
    existing_capabilities = moveit_config.get("capabilities", "")
    moveit_config["capabilities"] = (
        existing_capabilities + " move_group/ExecuteTaskSolutionCapability"
    ).strip()

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        
        parameters=[
            moveit_config,
            {"use_sim_time": True},
        ],
    )

    # Pick and place node
    pick_and_place_params = os.path.join(
        get_package_share_directory("pick_and_place"),
        "config", "pick_and_place_params.yaml"
    )

    pick_and_place_node = Node(
        package="pick_and_place",
        executable="pick_and_place_node",
        output="screen",
        parameters=[
            moveit_config,
            pick_and_place_params,
            {"use_sim_time": True},
        ],
    )

    # RViz
    rviz_config = PathJoinSubstitution([
        moveit_share, "config", "moveit.rviz"
    ])

    # RViz MoveIt plugin requires robot_description_semantic (SRDF) from moveit_config to load group info
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config,
            {"use_sim_time": True}
        ],
        condition=IfCondition(launch_rviz)
    )

    # Start controllers after robot spawn completes
    delay_controllers_nodes = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=ur_spawn_node,
            on_exit=[
                joint_state_broadcaster_spawner,
                ur_manipulator_controller_spawner,
                gripper_controller_spawner,
            ],
        )
    )

    # Start move_group and pick_and_place after gripper controller spawn completes
    delay_pick_place_nodes = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gripper_controller_spawner,
            on_exit=[
                move_group_node,
                pick_and_place_node
            ],
        )
    )


    return [
        ign_resource_path,
        gz_sim,
        gz_sim_nogui,
        clock_bridge,
        ur_rsp_node,
        camera_rsp_node,
        TimerAction(period=10.0, actions=[camera_spawn_node]), # Delay spawn until Gazebo is ready in virtualized environments
        TimerAction(period=10.0, actions=[ur_spawn_node]),
        delay_camera_nodes,
        delay_controllers_nodes,
        delay_pick_place_nodes,
        rviz_node,
    ]


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument("ur_type", default_value="ur5e",
            description="Type/series of used UR robot.")
    )
    declared_arguments.append(
        DeclareLaunchArgument("launch_rviz", default_value="true",
            description="Launch RViz? ")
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

    declared_arguments.append(
        DeclareLaunchArgument("camera_x", default_value="0.5")
    )
    declared_arguments.append(
        DeclareLaunchArgument("camera_y", default_value="0")
    )
    declared_arguments.append(
        DeclareLaunchArgument("camera_z", default_value="2")
    )
    declared_arguments.append(
        DeclareLaunchArgument("camera_roll", default_value="0")
    )
    declared_arguments.append(
        DeclareLaunchArgument("camera_pitch", default_value="1.5708")
    )
    declared_arguments.append(
        DeclareLaunchArgument("camera_yaw", default_value="0")
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
