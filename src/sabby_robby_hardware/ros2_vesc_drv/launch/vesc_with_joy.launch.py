from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="joy", executable="joy_node", name="joy_node"),

        #logitech joy config.
        # Node(
        #     package="teleop_twist_joy",
        #     executable="teleop_node",
        #     parameters=[
        #         {"axis_angular": 2},               #right joy button
        #         {"axis_linear": {"x": 3}},
        #         {"require_enable_button": True},   #RB button in joy
        #         {"scale_linear": {"x": 0.4}},
        #         {"scale_angular": {"yaw": 0.4}},
        #     ],
        # ),

        # Ps4 controller config.
        # Node(
        #     package="teleop_twist_joy",
        #     executable="teleop_node",
        #     parameters=[
        #         {"axis_angular": {"yaw": 0}},        # Left stick Left/Right
        #         {"axis_linear": {"x": 1}},           # Left stick Up/Down
        #         {"scale_linear": {"x": 0.25}},
        #         {"scale_angular": {"yaw": -0.25}},
        #         {"enable_button": 5},  # R1 Button in joy
        #     ],
        # ),

        # Xbox One controller config.
        Node(
            package="teleop_twist_joy",
                executable="teleop_node",
                name="teleop_twist_joy_node",
                parameters=[
                    # Use Left Stick Vertical for Fwd/Back
                    {"axis_linear": {"x": 1}},
                    {"scale_linear": {"x": 0.20}}, # Max speed 20%

                    # Use Right Stick Horizontal for Turning
                    {"axis_angular": {"yaw": 2}},
                    {"scale_angular": {"yaw": 0.15}}, # Max turn 15%
                    
                    # No "dead-man's switch". Set to true if you want one.
                    {"require_enable_button": False},
                ],
                remappings=[
                    # Re-route this node's output to the /cmd_vel topic
                    ("/cmd_vel", "/cmd_vel")
            ],
        ),

        Node(
            package="ros2_vesc_drv",
            executable="cmdv_mapper"
        ),

        ######## COMING BACK TO IT AS BUTTONS TO LAUNCH DIFFERENT NODES DEPENDING ON THE MODE OF OPERATION WOULD BE NICE. ########
        # Node(
        #     package="ros2_vesc_drv",
        #     executable="joystick_control_new"
        # )
    ])
