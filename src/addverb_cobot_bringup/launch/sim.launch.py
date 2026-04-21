import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_description = get_package_share_directory('addverb_cobot_description')

    urdf_path = os.path.join(pkg_description, 'urdf', 'heal.urdf.xacro')

    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', urdf_path
    ]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    # Spawn entity into Gazebo
    gz_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'addverb_cobot'],
        output='screen'
    )

    # Gazebo
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # joint_state_broadcaster — always on
    joint_state_broadcaster_spawner = TimerAction(
        period=3.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen'
        )]
    )

    # forward_position_controller — spawned inactive, activate manually for position testing
    # ros2 control set_controller_state forward_position_controller active
    forward_position_controller_spawner = TimerAction(
        period=4.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'forward_position_controller',
                '--controller-manager', '/controller_manager',
                '--inactive',
            ],
            output='screen'
        )]
    )

    # velocity_controller — spawned inactive
    # Activate:  ros2 control set_controller_state velocity_controller active
    # Command:   ros2 topic pub /velocity_controller/commands std_msgs/msg/Float64MultiArray \
    #              "{data: [0.3, 0.0, 0.0, 0.0, 0.0, 0.0]}"
    velocity_controller_spawner = TimerAction(
        period=4.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'velocity_controller',
                '--controller-manager', '/controller_manager',
                '--inactive',
            ],
            output='screen'
        )]
    )

    # effort_controller — spawned inactive
    # Activate:  ros2 control set_controller_state effort_controller active
    # Command:   ros2 topic pub /effort_controller/commands std_msgs/msg/Float64MultiArray \
    #              "{data: [5.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
    effort_controller_spawner = TimerAction(
        period=4.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'effort_controller',
                '--controller-manager', '/controller_manager',
                '--inactive',
            ],
            output='screen'
        )]
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        gz_spawn,
        joint_state_broadcaster_spawner,
        forward_position_controller_spawner,
        velocity_controller_spawner,
        effort_controller_spawner,
    ])