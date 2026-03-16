import os
import launch
import launch_ros
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

    description_pkg = FindPackageShare("quadruped_description")
    control_pkg = FindPackageShare("quadruped_control")

    xacro_path = os.path.join(
        description_pkg.find("quadruped_description"),
        "urdf",
        "quadruped.urdf.xacro"
    )

    rviz_config_path = os.path.join(
        description_pkg.find("quadruped_description"),
        "rviz",
        "urdf_config.rviz"
    )

    ros2_control_config = os.path.join(
        description_pkg.find("quadruped_description"),
        "config",
        "ros2_control.yaml"
    )

    robot_description = {
        "robot_description": Command(["xacro ", xacro_path])
    }

    # Launch argument
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Start Gazebo with GUI"
    )

    gui = LaunchConfiguration("gui")

    # Gazebo GUI
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim").find("ros_gz_sim"),
            "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": "-r 3 empty.sdf"}.items(),
        condition=IfCondition(gui)
    )

    # Gazebo headless
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim").find("ros_gz_sim"),
            "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": "--headless-rendering -s -r empty.sdf"}.items(),
        condition=UnlessCondition(gui)
    )

    # Bridge clock
    gazebo_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock]"],
        output="screen"
    )

    # Spawn robot
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "/robot_description",
            "-name", "quadruped",
            "-z", "0.4"
        ],
        output="screen"
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen"
    )

    # Controller Manager
    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2_control_config],
        output="screen",
    )

    # Spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["forward_position_controller"],
    )

    gazebo_loop_closure = Node(
        package="quadruped_control",
        executable="gazebo_loop_closure",
        output="screen"
    )

    # RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config_path],
        output="screen"
    )

    return LaunchDescription([
        gui_arg,
        gazebo,
        gazebo_headless,
        gazebo_bridge,
        gz_spawn_entity,
        robot_state_publisher_node,
        controller_manager_node,
        joint_state_broadcaster_spawner,
        robot_controller_spawner,
        gazebo_loop_closure,
        rviz_node
    ])