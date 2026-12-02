# Isolated test: slam_toolbox ONLY, nothing else running.
# Goal: see its startup/configure output with nothing else's logs mixed in,
# so if it fails to configure again, the real reason is easy to spot.
#
# Run with:  ros2 launch ros2_vesc_drv slam_only_test.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    slam_params_path = os.path.join(
        get_package_share_directory('sabby_robby'), 'config', 'real_mapper_params_online_async.yaml')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'
                ])
            ]),
            launch_arguments={
                'slam_params_file': slam_params_path,
                'use_sim_time': 'false',
            }.items()
        ),
    ])
