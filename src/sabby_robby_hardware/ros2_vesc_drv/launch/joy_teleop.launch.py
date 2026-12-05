# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(package="joy", executable="joy_node", name="joy_node"),
            # 2026-12-05: joy_node reports full stick deflection right after the controller connects,
            # until each stick is moved once -> joy_guard sends those sticks as 0 (see joy_guard.py).
            Node(package="ros2_vesc_drv", executable="joy_guard", name="joy_guard"),
            Node(
                package="teleop_twist_joy",
                executable="teleop_node",
                name="teleop_node",
                remappings=[("joy", "joy_guarded")],
                parameters=[
                    {"axis_angular": {"yaw": 2}},    # right stick left/right turns (left = +)
                    {"axis_linear": {"x": 1}},       # left stick up/down drives (forward = +)
                    # deadman: drive only while this button is held, so an idle gamepad
                    # does not flood /cmd_vel with zeros while Nav2 is driving
                    {"require_enable_button": True},
                    {"enable_button": 6},            # TODO: set to the real button index (ros2 topic echo /joy --field buttons)
                    {"scale_linear": {"x": 0.05}},   # ← was 0 (robot would not move)
                    {"scale_angular": {"yaw": 0.15}},  # + = turn left (ROS convention)
                ],
            ),
        ]
    )
