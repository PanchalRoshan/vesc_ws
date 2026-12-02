import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rtabmap_params = os.path.join(
        get_package_share_directory('ros2_vesc_drv'),
        'config',
        'rtabmap_params.yaml',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('rtabmap_launch'),
                    'launch',
                    'rtabmap.launch.py',
                ])
            ]),
            launch_arguments={
                # Camera topics (rectified image saves CPU)
                'rgb_topic': '/oak/rgb/image_rect',
                'depth_topic': '/oak/stereo/image_raw',
                'camera_info_topic': '/oak/rgb/camera_info',
                # Frame & Odometry bindings
                'frame_id': 'base_footprint',
                'odom_topic': '/odom',
                'visual_odometry': 'false',  # Enables camera visual guessing
                # Synchronization & QoS
                'approx_sync': 'true',
                'qos': '1',  # Matches DepthAI SensorData QoS
                # GUI Configuration
                'rtabmap_viz': 'true',
                # Parameters: pass arguments to BOTH SLAM node and GUI viewer node
                'rtabmap_args': (
                    '--delete_db_on_start --ros-args --params-file '
                    + rtabmap_params
                ),
                'rtabmap_viz_args': (
                    '--ros-args --params-file ' + rtabmap_params
                ),
                'subscribe_scan': 'false',
                'scan_topic': '/scan',
                # Radar point cloud — supplements camera depth for walls near-parallel to travel
                # 'subscribe_scan_cloud': 'true',
                # 'scan_cloud_topic': '/cloud_radar_rawtarget',
            }.items(),
        ),
    ])