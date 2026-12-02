# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        
        # ── Core 2WD Differential Wheel Odometry Estimator ───────────────────
        Node(
            package='odometry_estimator',
            executable='odometry_estimator',
            name='odometry_estimator',
            output='screen',
        ),

    ])