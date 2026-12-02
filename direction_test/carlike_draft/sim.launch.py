"""Nav2 with the DRAFT car-like settings on the clean corridor map and an ideal fake base."""
import os

from launch import LaunchDescription
from launch_ros.actions import Node

D = os.path.dirname(os.path.abspath(__file__))
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.yaml')
X0, Y0, YAW0 = '18.0', '1.25', '0.1187'   # start pose in the map (corridor centre, facing along it)


def generate_launch_description():
    params = os.path.join(D, 'nav2_params.yaml')
    bt = os.path.join(D, 'behavior_trees', 'navigate_to_pose_no_spin.xml')
    nodes = ['map_server', 'controller_server', 'planner_server', 'behavior_server',
             'bt_navigator', 'velocity_smoother']
    return LaunchDescription([
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', X0, '--y', Y0, '--yaw', YAW0,
                        '--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': MAP, 'topic_name': 'clean_map', 'frame_id': 'map'}]),
        Node(package='nav2_controller', executable='controller_server',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[params, {'default_nav_to_pose_bt_xml': bt}]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_phys')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation',
             parameters=[{'autostart': True, 'node_names': nodes}]),
    ])
