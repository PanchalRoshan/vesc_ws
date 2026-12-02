# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Path to the tuned EKF parameters
    ekf_yaml = os.path.join(
        get_package_share_directory('robot_localization'), 'params', 'ekf.yaml')
    
    # Path to the RViz configuration
    rviz_config = os.path.join(
        get_package_share_directory('robot_assembly'), 'config', 'robot_2wd_rviz.rviz')

    return LaunchDescription([
        # ── TF & Robot State Publisher ──────────────────────────────────────
        # This launches the URDF and robot_state_publisher for base_link TFs
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('robot_assembly'), 'launch', 'tf.launch.xml'
                ])
            ])
        ),

        # ── EKF: fuses /odom + /bno055/imu → /odometry/filtered ─────────────
        # This publishes the odom -> base_link transform
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_yaml],
        ),

        # ── RViz2 for Visualization ──────────────────────────────────────────
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
