"""
sim_cartesian_jogging.launch.py — velocity-interface jogging controllers

Uses heal_vel.urdf.xacro (velocity command interfaces).
Both cartesian_jogging_controller and joint_jogging_controller are spawned
inactive — only one can be active at a time since they both claim the same
joint velocity interfaces.

To activate cartesian jogging:
  1. Connect a publisher first (sanityChecks_ requires n_pub > 0):
     ros2 topic pub /cartesian_jogging_controller/cartesian_jogging/command \
       geometry_msgs/msg/Twist '{}'
  2. ros2 control switch_controllers --activate cartesian_jogging_controller

To activate joint jogging:
  1. Connect a publisher first:
     ros2 topic pub /joint_jogging_controller/joint_jogging/command \
       addverb_cobot_msgs/msg/JointJoggingVelocity \
       '{jvel_scaling_factor: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}'
  2. ros2 control switch_controllers --activate joint_jogging_controller

To switch between them:
  ros2 control switch_controllers \
    --deactivate cartesian_jogging_controller \
    --activate joint_jogging_controller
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

    urdf_path   = os.path.join(pkg_description, 'urdf', 'heal_vel.urdf.xacro')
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

    # Both spawn inactive — connect a publisher FIRST, then activate one.
    # Only one can be active at a time (both claim joint velocity interfaces).
    cartesian_jogging_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'cartesian_jogging_controller',
                '--controller-manager', '/controller_manager',
                '--param-file', params_file,
                '--inactive',
            ],
            output='screen'
        )]
    )

    joint_jogging_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_jogging_controller',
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
        cartesian_jogging_spawner,
        joint_jogging_spawner,
    ])