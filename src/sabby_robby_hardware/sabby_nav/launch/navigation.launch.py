"""Nav2 for Sabby Robby (no AMCL, no map server: see localization.launch.py).

Start AFTER localization.launch.py, once  ros2 run tf2_ros tf2_echo map odom  prints a transform.

  ros2 launch sabby_nav navigation.launch.py             # no RViz: use the one the bringup opens
  ros2 launch sabby_nav navigation.launch.py rviz:=true  # extra RViz with the Nav2 default view

Goals: RViz /goal_pose -> goal_keeper (moves goals too close to a wall, 2026-12-13) -> /goal_pose_checked -> bt_navigator
Velocity chain:
  controller/behaviors -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
  -> collision_monitor (safety stop/slowdown zones, 2026-11-26) -> /cmd_vel_phys
  -> twist_to_duty -> /cmd_vel (duty fractions) -> cmdv_mapper (unchanged)

Camera scan:
  /scan -> collision_monitor (raw)
  /scan -> scan_cleaner -> /scan_costmap -> local + global costmaps (2026-11-28)
"""
import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _rviz_config():
    """nav2_default_view.rviz with the Map display pointed at /clean_map (best effort)."""
    src = os.path.join(get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')
    try:
        with open(src) as f:
            text = f.read()
        text = re.sub(r'(Value: )/map\s*$', r'\1/clean_map', text, flags=re.M)
        out = os.path.join(tempfile.gettempdir(), 'sabby_nav_view.rviz')
        with open(out, 'w') as f:
            f.write(text)
        return out
    except Exception:
        return src


def generate_launch_description():
    share = get_package_share_directory('sabby_nav')
    params = os.path.join(share, 'config', 'nav2_params.yaml')
    # our behavior tree: the Nav2 default WITHOUT the Spin recovery (no turning on the spot)
    bt_xml = os.path.join(share, 'behavior_trees', 'navigate_to_pose_no_spin.xml')
    nodes = ['controller_server', 'planner_server', 'behavior_server',
             'bt_navigator', 'velocity_smoother', 'collision_monitor']

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),   # the bringup already opens RViz

        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, {'default_nav_to_pose_bt_xml': bt_xml}],
             remappings=[('goal_pose', '/goal_pose_checked')]),   # 2026-12-13: RViz goals come via goal_keeper
        # RViz "2D Goal Pose" (/goal_pose) -> goal moved away from walls if needed -> /goal_pose_checked (2026-12-13)
        Node(package='sabby_nav', executable='goal_keeper', name='goal_keeper', output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),          # output: /cmd_vel_smoothed
        # SAFETY: stops / slows the robot when the camera scan sees something in front (2026-11-26)
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[params]),
        # costmaps read /scan_costmap: camera flicker removed, "nothing seen" -> free (2026-11-28)
        # (the collision monitor above keeps the raw /scan)
        Node(package='sabby_nav', executable='scan_cleaner', name='scan_cleaner', output='screen',
             parameters=[{'input_topic': '/scan', 'output_topic': '/scan_costmap',
                          'confirm_frames': 3, 'confirm_needed': 2, 'min_cluster': 8,
                          # right edge beyond -21 deg = plain white wall the camera mis-measures:
                          # "no information" for the costmaps only (2026-11-28)
                          'min_angle': -0.3665}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': nodes}]),

        # Twist in m/s, rad/s  ->  duty fractions for cmdv_mapper
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'twist_to_duty.launch.py'))),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', _rviz_config()], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
