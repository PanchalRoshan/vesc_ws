# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot
# Trimmed: VESC + joystick teleop only — no camera, no radar, no FLC arms.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration


def generate_launch_description():

    # Clean paths to my VESC config files (YAMLs) to avoid cluttering the Node definitions below.
    vesc_config_left = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_left.yaml')
    vesc_config_right = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_right.yaml')

    ekf_yaml = os.path.join(
        get_package_share_directory('robot_localization'), 'params', 'ekf.yaml')

    oak_params_path = os.path.join(
    get_package_share_directory('sabby_robby'), 'config', 'oak_rgbd_params.yaml')

    return LaunchDescription([

        # ── VESC motor drivers: LEFT ───────────────────────────────────────────────
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_left',
            parameters=[vesc_config_left],
            remappings=[
                ("sensors/core",                     "sensors/core_left"),
                ("sensors/imu",                      "sensors/imu_left"),
                ("sensors/imu/raw",                  "sensors/imu_left/raw"),
                ("sensors/servo_position_command",   "sensors/left_servo_position_command"),
                ("commands/motor/duty_cycle",               "commands/motor/duty_cycle/left"),
                # ("commands/motor/duty_cycle/right",               "commands/motor/duty_cycle/left"),
                ('sensors/rotor_position',           'sensors/rotor_position_left'),
            ]
        ),

        # ── VESC motor drivers: RIGHT ──────────────────────────────────────────────
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_right',
            parameters=[vesc_config_right],
            remappings=[
                ("sensors/core",                     "sensors/core_right"),
                ("sensors/imu",                      "sensors/imu_right"),
                ("sensors/imu/raw",                  "sensors/imu_right/raw"),
                ("sensors/servo_position_command",   "sensors/right_servo_position_command"),
                ("commands/motor/duty_cycle",               "commands/motor/duty_cycle/right"),
                # ("commands/motor/duty_cycle/right",               "commands/motor/duty_cycle/right"),
                ('sensors/rotor_position',           'sensors/rotor_position_right'),
            ]
        ),

        # ── Robot model (URDF → TF joints) ──────────────────────────────────
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('sabby_robby'), 'launch', 'display.launch.xml'
                ])
            ])
        ),

        # ── RPM Converters (Rotor Position → Wheel RPM) ──────────────────────
        # Staggered startup to ensure VESC drivers are fully up and advertising topics.
        TimerAction(period=2.0, actions=[
            # LEFT wheel
            Node(
                package='odometry_estimator', executable='radian_to_rpm',
                name='radian_to_rpm_node_left',
                remappings=[
                    ("motor_rpm",             "/sensors/motor_rpm_left"),
                    ('sensors/rotor_position','sensors/rotor_position_left'),
                ]
            ),
            # RIGHT wheel
            Node(
                package='odometry_estimator', executable='radian_to_rpm',
                name='radian_to_rpm_node_right',
                remappings=[
                    ("motor_rpm",             "/sensors/motor_rpm_right"),
                    ('sensors/rotor_position','sensors/rotor_position_right'),
                ]
            ),
        ]),

        # ── JOYSTICK TELEOP INTEGRATION ──────────────────────────────
        # Automatically launches joy_node and teleop_node alongside the drivers
        TimerAction(period=3.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('ros2_vesc_drv'), 'launch', 'joy_teleop.launch.py'
                    ])
                ])
            ),
        ]),

        # ── Diff-Drive Wheel Odometry Estimation ─────────────────────────────
        TimerAction(period=4.0, actions=[
            Node(
                package='odometry_estimator', executable='odometry_estimator',
                name='odometry_estimator',
                output='screen'
            ),
        ]),

        # ── Robot Localization (EKF) ─────────────────────────────────────────
        # Fuses wheel odometry with your IMU data
        TimerAction(period=6.0, actions=[
            Node(
                package='robot_localization', executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_yaml],
            ),

       # ── Twist (cmd_vel) → Left/Right Duty Cycle Mapper ──────────────────
            Node(
                package='ros2_vesc_drv',
                executable='cmdv_mapper',
                name='cmd_vel_to_dutycycle',
                output='screen',
            ),
        ]),

        # ── OAK-D CAMERA TF BRIDGE ───────────────────────────────────────────
TimerAction(period=7.0, actions=[
    Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_tf_bridge',
        arguments=[
            '--x', '0.043', '--y', '0.0', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'camera_link',
            '--child-frame-id', 'oak-d-base-frame'
        ]
    ),
]),

# ── EXTERNAL OAK-D HARDWARE LAUNCH ───────────────────────────────────
TimerAction(period=8.0, actions=[
    IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('depthai_ros_driver'), 'launch', 'rgbd_pcl.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
            'rsp_pub': 'false',
            'publish_description': 'false',
            'camera_name': 'oak',
            'params_file': oak_params_path,
        }.items()
    ),
]),

# ── DEPTH IMAGE TO LASER SCAN CONVERTER ──────────────────────────────
TimerAction(period=10.0, actions=[
    Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan_node',
        output='screen',
        remappings=[
            ('depth',             '/oak/stereo/image_raw'),
            ('depth_camera_info', '/oak/stereo/camera_info'),
            ('scan',              '/scan_raw')   # was '/scan'; scan_edge_filter below publishes the clean /scan
        ],
        parameters=[{
            'output_frame': 'oak-d-base-frame',
            'scan_time': 0.033,
            'range_min': 0.3,
            'range_max': 4.0,
            'scan_height': 60   # was 5: +40% wall dots, fewer fake dots (live depth test 2026-11-22)
        }]
    ),
    # Cut the outer 3 deg on each side of the camera scan: the image edges give fake dots
    # (mostly the robot-right edge, 0.8-2.9 m, flickering; live depth test 2026-11-22).
    Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_edge_filter',
        output='screen',
        remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')],
        parameters=[{'filter1': {
            'name': 'edge_cut',
            'type': 'laser_filters/LaserScanAngularBoundsFilter',
            'params': {'lower_angle': -0.5096, 'upper_angle': 0.4957},   # -29.2 .. +28.4 deg
        }}],
    ),
]),
    ])
