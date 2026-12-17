"""
sim_ptp.launch.py — ptp_joint_controller + ptp_tcp_controller mode

Uses heal_pos.urdf.xacro (position command interfaces only).
Both PTP controllers write to position interfaces.

Usage:
  ros2 launch addverb_cobot_bringup sim_ptp.launch.py

Send PTP Joint goal (same action interface as real HW):
  ros2 action send_goal /ptp_joint_controller/follow_joint_trajectory \\
    control_msgs/action/FollowJointTrajectory "{
      trajectory: {
        joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6'],
        points: [
          { positions: [0.1,-0.2,0.3,-0.4,0.5,-0.6],
            time_from_start: {sec: 5, nanosec: 0} },
          { positions: [0.2,-0.1,0.4,-0.3,0.6,-0.5],
            time_from_start: {sec: 10, nanosec: 0} },
          { positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            time_from_start: {sec: 15, nanosec: 0} }
        ]
      },
      goal_time_tolerance: {sec: 2, nanosec: 0}
    }"

Send PTP TCP goal (minimum 3 points, same action interface as real HW):
  ros2 action send_goal /ptp_tcp_controller/follow_cartesian_trajectory \\
    addverb_cobot_msgs/action/FollowCartesianTrajectory '{
      trajectory: {
        points: [
          { point: {position: {x: 0.3, y: 0.0, z: 0.5},
                    orientation: {x: 0.0, y: 0.0, z: 0.0}},
            time_from_start: 3.0 },
          { point: {position: {x: 0.4, y: 0.1, z: 0.4},
                    orientation: {x: 0.0, y: 0.0, z: 0.0}},
            time_from_start: 6.0 },
          { point: {position: {x: 0.3, y: 0.0, z: 0.5},
                    orientation: {x: 0.0, y: 0.0, z: 0.0}},
            time_from_start: 9.0 }
        ]
      }
    }'

NOTE: In sim, ptp_tcp_controller writes Cartesian values (x,y,z,roll,pitch,yaw)
directly to the position command interfaces (joint positions) — this means the
numerical values of the Cartesian goal are written as joint angles. True Cartesian
execution requires the hardware backend's IK solver. The action interface and
topic names are identical to real HW.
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

    urdf_path   = os.path.join(pkg_description, 'urdf', 'heal_pos.urdf.xacro')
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

    ptp_joint_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'ptp_joint_controller',
                '--controller-manager', '/controller_manager',
                '--param-file', params_file,
            ],
            output='screen'
        )]
    )

    ptp_tcp_spawner = TimerAction(
        period=4.5,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'ptp_tcp_controller',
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
        ptp_joint_spawner,
        ptp_tcp_spawner,
    ])