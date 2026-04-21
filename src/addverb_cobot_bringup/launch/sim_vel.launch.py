"""
sim_vel.launch.py — velocity_controller mode

Loads heal_vel.urdf.xacro  (position + velocity command interfaces)
      ros2_control_vel.yaml (joint_state_broadcaster + velocity_controller)

forward_position_controller is NOT spawned — avoids phantom 0-writes on the
position command interface while velocity_controller is active.

IMPORTANT — gravity compensation:
  In Gazebo, velocity_controller sends joint velocity commands but provides no
  torque when the command is zero. The arm will fall under gravity whenever
  cmd = 0 and no publisher is connected (sanityChecks_ returns false → setZeroCmd_).
  Always ensure a publisher is live before activating. A gravity-compensation
  effort publisher on /effort_controller/commands can be run alongside this mode
  once the effort xacro is available — or use a separate GC node reading
  /joint_states and publishing counteracting efforts to a separate effort hw channel.

Usage:
  ros2 launch addverb_cobot_bringup sim_vel.launch.py

Send commands (must be connected BEFORE activating to pass sanityChecks_):
  ros2 topic pub /velocity_controller/commands std_msgs/msg/Float64MultiArray \
    "{data: [0.3, 0.0, 0.0, 0.0, 0.0, 0.0]}"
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

    urdf_path = os.path.join(pkg_description, 'urdf', 'heal_vel.urdf.xacro')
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

    # velocity_controller spawns inactive — connect a publisher first, THEN activate.
    # Activating with no publisher causes sanityChecks_ to zero all joints → free fall.
    velocity_controller_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'velocity_controller',
                '--controller-manager', '/controller_manager',
                '--param-file', params_file,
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
        velocity_controller_spawner,
    ])
