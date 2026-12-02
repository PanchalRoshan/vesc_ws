from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Path to your VESC config
    vesc_config = os.path.join(get_package_share_directory('vesc_driver'), 'params', 'vesc_config.yaml')

    return LaunchDescription([
        # 1. Left VESC Driver
        Node(package='vesc_driver', executable='vesc_driver_node', name='left_wheel_driver',
             namespace='left', parameters=[vesc_config]),

        # 2. Right VESC Driver (Assumes 2nd USB cable on ACM1)
        Node(package='vesc_driver', executable='vesc_driver_node', name='right_wheel_driver',
             namespace='right', parameters=[vesc_config, {'port': '/dev/ttyACM1', 'vesc_id': 2}]),

        # 3. Your New Diff-Drive Bridge
        Node(package='my_robot_controller', executable='diff_drive_bridge', name='diff_bridge'),

        # 4. Xbox Joy Node
        Node(package='joy', executable='joy_node', name='joy_node', 
             parameters=[{'device_id': 0, 'deadzone': 0.1}]),

        # 5. Teleop Twist Joy (Converts Joy to cmd_vel)
        # Note: Usually requires holding the 'LB' button (Enable button) to move
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_joy',
             parameters=[{
                 'require_enable_button': True,
                 'enable_button': 6, # LB Button
                 'axis_linear.x': 1, # Left Stick Up/Down
                 'axis_angular.z': 3, # Left Stick Left/Right
                 'scale_linear.x': 2.0, # Max Speed 0.5 m/s
                 'scale_angular.z': 2.0 # Max Turn 1.0 rad/s
             }])
    ])