"""
sim_effort.launch.py — effort_controller mode

Loads heal_effort.urdf.xacro  (position + effort command interfaces)
      ros2_control_effort.yaml (joint_state_broadcaster + effort_controller)

forward_position_controller is NOT spawned — avoids phantom 0-writes on
the position command interface while effort_controller is active.

Usage:
  ros2 launch addverb_cobot_bringup sim_effort.launch.py

Activate (controller spawns inactive by default, activate manually):
  ros2 control set_controller_state effort_controller active

Send commands:
  ros2 topic pub /effort_controller/commands std_msgs/msg/Float64MultiArray \
    "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_description = get_package_share_directory('addverb_cobot_description')

    urdf_path = os.path.join(pkg_description, 'urdf', 'heal_effort.urdf.xacro')
    params_file = os.path.join(pkg_description, 'config', 'ros2_control.yaml')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_path]),
        value_type=str
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }]
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    gz_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'addverb_cobot'],
        output='screen'
    )

    joint_state_broadcaster_spawner = TimerAction(
        period=3.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--param-file', params_file,
            ],
            output='screen'
        )]
    )

    # effort_controller spawns active — it guards against eError internally,
    # and in sim state_interfaces_ is empty so commands pass through immediately.
    effort_controller_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'effort_controller',
                '--controller-manager', '/controller_manager',
                '--param-file', params_file,
            ],
            output='screen'
        )]
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        gz_spawn,
        joint_state_broadcaster_spawner,
        effort_controller_spawner,
    ])
