"""Map + localisation for Sabby Robby.

Start AFTER your normal bringup (VESC, odometry, OAK-D, /scan).

  ros2 launch sabby_nav localization.launch.py                 # RTAB-Map localisation (default)
  ros2 launch sabby_nav localization.launch.py mode:=static    # fixed map->odom, no RTAB-Map (see init_x/init_y/init_yaw)
  ros2 launch sabby_nav localization.launch.py mode:=amcl      # AMCL: camera /scan against the clean map walls

mode:=amcl: no RTAB-Map. AMCL compares /scan with the walls of /clean_map and keeps correcting
map -> odom. It starts WITHOUT a pose: in RViz click "2D Pose Estimate" (topic /initialpose, the
RViz default) at the robot's real spot and drag in its facing direction. Check: /scan dots on the walls.

mode:=static says: "the robot stood at map pose (init_x, init_y, init_yaw) when the bringup was started".
Defaults = corridor centre line, 2 m from the near end, pointing along the corridor
(x 11.2, y 0.455, yaw 0.118 rad). NOTE: the map origin (0, 0) is NOT in the corridor, it is ~9 m
outside the clean map, so the old "identity" assumption cannot be used.

Provides:  /clean_map (clean corridor PGM)  and the map -> odom transform.
RTAB-Map runs in localisation mode on a COPY of the database, never with --delete_db_on_start.

IMPORTANT: RTAB-Map publishes map -> odom as IDENTITY from the first second, before it has found
its place in the database. So "tf2_echo map odom prints something" does NOT mean it is localised.
Check instead (namespace /rtabmap is the rtabmap_launch default):

  ros2 topic echo /rtabmap/localization_pose --once --field pose.covariance

First number 9999.0 = not localised yet; a small number (well below 1) = localised.

Extra RTAB-Map flags (same ones your mapping launch used, WITHOUT --delete_db_on_start), e.g.
  rtabmap_args:="--Reg/Force3DoF true"
RTAB-Map splits this string at spaces itself. Do NOT put '--ros-args --params-file ...' in it: ROS does
not see that inside one string, so the file would be silently ignored.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('sabby_nav')
    params = '/home/roshan/vesc_ws/direction_test/amcl_draft/nav2_params.yaml'
    default_map = os.path.join(share, 'maps', 'my_nav_map_corridor_res050.yaml')
    default_db = os.path.expanduser('~/maps/rtabmap_map2.db')

    mode = LaunchConfiguration('mode')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='rtabmap',
                              description="'rtabmap' = RTAB-Map, 'amcl' = AMCL on /scan, "
                                          "'static' = fixed map->odom at init_x/init_y/init_yaw"),
        DeclareLaunchArgument('map', default_value=default_map, description='Map YAML for Nav2'),
        DeclareLaunchArgument('database_path', default_value=default_db,
                              description='RTAB-Map database (use a copy!)'),
        DeclareLaunchArgument('rtabmap_viz', default_value='false'),
        DeclareLaunchArgument('init_x', default_value='11.2', description="mode:=static: robot x in the map [m]"),
        DeclareLaunchArgument('init_y', default_value='0.455', description="mode:=static: robot y in the map [m]"),
        DeclareLaunchArgument('init_yaw', default_value='0.118', description="mode:=static: robot heading in the map [rad]"),
        DeclareLaunchArgument('rtabmap_args', default_value='',
                              description='extra RTAB-Map flags, e.g. "--Reg/Force3DoF true" (no --delete_db_on_start!)'),

        # ---- clean map on /clean_map -------------------------------------------------
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map')}]),
        # named like the stock Nav2 one, so the RViz "Navigation 2" panel shows Localization: active
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}],
             condition=LaunchConfigurationNotEquals('mode', 'amcl')),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}],
             condition=LaunchConfigurationEquals('mode', 'amcl')),

        # ---- map -> odom: AMCL on the camera scan ------------------------------------
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params],
             condition=LaunchConfigurationEquals('mode', 'amcl')),

        # ---- map -> odom: RTAB-Map localisation --------------------------------------
        LogInfo(msg=['RTAB-Map localisation on database: ', LaunchConfiguration('database_path')],
                condition=LaunchConfigurationEquals('mode', 'rtabmap')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('rtabmap_launch'), 'launch', 'rtabmap.launch.py'])),
            launch_arguments={
                'localization': 'true',
                'database_path': LaunchConfiguration('database_path'),
                'rgb_topic': '/oak/rgb/image_rect',
                'depth_topic': '/oak/stereo/image_raw',
                'camera_info_topic': '/oak/rgb/camera_info',
                'frame_id': 'base_footprint',
                'odom_topic': '/odom',
                'visual_odometry': 'false',
                'approx_sync': 'true',
                'qos': '1',
                'subscribe_scan': 'false',
                'rtabmap_viz': LaunchConfiguration('rtabmap_viz'),
                'rtabmap_args': LaunchConfiguration('rtabmap_args'),
            }.items(),
            condition=LaunchConfigurationEquals('mode', 'rtabmap')),

        # ---- map -> odom: fixed (robot at the mapping start pose) -------------------
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='static_map_to_odom', output='screen',
             arguments=['--x', LaunchConfiguration('init_x'), '--y', LaunchConfiguration('init_y'), '--z', '0',
                        '--yaw', LaunchConfiguration('init_yaw'), '--pitch', '0', '--roll', '0',
                        '--frame-id', 'map', '--child-frame-id', 'odom'],
             condition=LaunchConfigurationEquals('mode', 'static')),
    ])
