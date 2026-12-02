"""Nav2 (sabby_nav settings) on the clean corridor map; params/BT from env SIM_PARAMS / SIM_BT. No robot, no AMCL."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.yaml')
def generate_launch_description():
    params, bt = os.environ['SIM_PARAMS'], os.environ['SIM_BT']
    nodes = ['map_server', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': MAP, 'topic_name': 'clean_map', 'frame_id': 'map'}]),
        Node(package='nav2_controller', executable='controller_server', parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', parameters=[params], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', parameters=[params, {'default_nav_to_pose_bt_xml': bt}]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother', parameters=[params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_phys')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             parameters=[{'autostart': True, 'node_names': nodes}]),
    ])
