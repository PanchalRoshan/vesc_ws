"""Nav2 for Sabby Robby (no AMCL, no map server: see localization.launch.py).

Start AFTER localization.launch.py, once  ros2 run tf2_ros tf2_echo map odom  prints a transform.

  ros2 launch sabby_nav navigation.launch.py             # no RViz: use the one the bringup opens
  ros2 launch sabby_nav navigation.launch.py rviz:=true  # extra RViz with the Nav2 default view

Velocity chain:
  controller/behaviors -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
  -> collision_monitor (safety stop/slowdown zones, 2026-11-26) -> /cmd_vel_phys
  -> twist_to_duty -> /cmd_vel (duty fractions) -> cmdv_mapper (unchanged)
"""
import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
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
    params = os.environ.get('SIM_PARAMS', os.path.join(share, 'config', 'nav2_params.yaml'))
    # our behavior tree: the Nav2 default WITHOUT the Spin recovery (no turning on the spot)
    bt_xml = os.environ['SIM_BT']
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
             remappings=[('goal_pose', '/goal_pose_checked')]),   # 2026-12-13 B: RViz goals go through goal_keeper
        ExecuteProcess(cmd=['python3', '-c', 'from sabby_nav.goal_keeper import main; main()'],
                       additional_env={'PYTHONPATH': '/tmp/claude-1000/s/622267480151/scratchpad/gk/sabby_nav:' + os.environ.get('PYTHONPATH', '')}, output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),          # output: /cmd_vel_smoothed
        # SAFETY: stops / slows the robot when the camera scan sees something in front (2026-11-26)
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': nodes}]),

        # Twist in m/s, rad/s  ->  duty fractions for cmdv_mapper
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'twist_to_duty.launch.py'))),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', _rviz_config()], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
