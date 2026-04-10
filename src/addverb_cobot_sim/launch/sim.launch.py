import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_ros.descriptions

def generate_launch_description():

    # ── Launch arguments ──────────────────────────────────────────────────────
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Start Gazebo with GUI. Set false for headless."
    )
    gui = LaunchConfiguration("gui")

    # ── Robot description ─────────────────────────────────────────────────────
    # heal_gazebo.urdf.xacro includes:
    #   heal.urdf.xacro                    → links, joints, meshes, inertials
    #   heal.ros2_control.gazebo.xacro     → ros2_control block (GazeboSimSystem)
    #   heal_gazebo_plugins.xacro          → <gazebo> plugin tag + friction
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([
                FindPackageShare("addverb_cobot_description"),
                "urdf",
                "heal_gazebo.urdf.xacro",
            ]),
        ]
    )
    robot_description = {
        "robot_description": launch_ros.descriptions.ParameterValue(
            robot_description_content, value_type=str
        )
    }

    # ── Controllers config ────────────────────────────────────────────────────
    sim_controllers = PathJoinSubstitution([
        FindPackageShare("addverb_cobot_sim"),
        "config",
        "gazebo_controllers.yaml",
    ])

    # ── Gazebo GUI ────────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim").find("ros_gz_sim"),
            "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
        condition=IfCondition(gui)
    )

    # ── Gazebo headless ───────────────────────────────────────────────────────
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim").find("ros_gz_sim"),
            "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={"gz_args": "--headless-rendering -s -r empty.sdf"}.items(),
        condition=UnlessCondition(gui)
    )

    # ── Clock bridge ──────────────────────────────────────────────────────────
    # Bridges /clock from Gazebo into ROS2 so timestamps are consistent
    gazebo_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock]"],
        output="screen"
    )

    # ── Robot state publisher ─────────────────────────────────────────────────
    # Publishes /robot_description and TF frames from URDF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ── Spawn robot into Gazebo ───────────────────────────────────────────────
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "/robot_description",
            "-name", "heal",
            "-z", "0.05",
            "-J", "joint2", "1.2",   # lift arm up
            "-J", "joint3", "0.5",
        ],
        output="screen"
    )

    # ── Controller spawners ───────────────────────────────────────────────────
    # joint_state_broadcaster always active — feeds /joint_states → TF → RViz
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--param-file", sim_controllers],
    )

    # sim_velocity_controller spawned inactive
    # Activate with: ros2 control set_controller_state sim_velocity_controller active
    # Command with:  ros2 topic pub /sim_velocity_controller/commands ...
    sim_velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["sim_velocity_controller", "--param-file", sim_controllers],
    )

    # sim_effort_controller spawned inactive
    # Command with: ros2 topic pub /sim_effort_controller/commands ...
    sim_effort_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["sim_effort_controller", "--param-file", sim_controllers, "--inactive"],
    )

    return LaunchDescription([
        gui_arg,
        gazebo,
        gazebo_headless,
        gazebo_bridge,
        robot_state_publisher,
        spawn_robot,
        joint_state_broadcaster_spawner,
        sim_velocity_controller_spawner,
        sim_effort_controller_spawner,
    ])
