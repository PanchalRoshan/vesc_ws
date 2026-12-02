# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        # ── Include the master VESC launch file ──────────────────────────────
        # This file already perfectly orchestrates:
        # 1. Left & Right VESC drivers
        # 2. 2WD Robot URDF/TF
        # 3. RPM to Radian converters
        # 4. Wheel Odometry Estimator
        # 5. EKF Fusion Node
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('ros2_vesc_drv'),
                    'launch',
                    'vesc_driver_node.launch.py'
                ])
            ])
        ),
    ])

