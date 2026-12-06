# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot
"""PHASE-2 bringup: everything vesc_driver_node_edit.launch.py starts (VESC drivers, URDF + RViz,
joystick, wheel odometry, OAK-D camera + /scan) PLUS the SICK RMS2000 radar, the slip estimator
and the traction-controller arm, optionally with a slip-robust EKF.

  ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py                       # arm:=baseline
  ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py arm:=it2 flc_dry_run:=true
        # watch only: normal motor wiring, the FLC computes /flc/delta_d but never actuates
  ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py arm:=it2 reduction_mode:=proportional
  ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py use_ekf:=true
        # EKF (wheel vx + radar vx + OAK-D yaw rate) publishes odom -> base_footprint;
        # Nav2 / RTAB-Map should then read /odometry/filtered.
  ros2 launch ros2_vesc_drv vesc_driver_node_phase2.launch.py gui:=false
        # on the NUC (no screen, started over SSH): no RViz / slider window; RViz runs on the laptop

Wiring:
  arm:=baseline (or flc_dry_run:=true): cmdv_mapper -> /commands/motor/duty_cycle/{left,right}
  arm:=t1|it2:  cmdv_mapper -> .../{left,right}_target -> FLC -> .../{left,right}
The slip estimator always runs (radar twist for the EKF; /slip_ratio logged in every arm).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    vesc_config_left = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_left.yaml')
    vesc_config_right = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_right.yaml')
    ekf_example_yaml = os.path.join(
        get_package_share_directory('robot_localization'), 'params', 'ekf.yaml')
    ekf_phase2_yaml = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'ekf_phase2.yaml')
    oak_params_path = os.path.join(
        get_package_share_directory('sabby_robby'), 'config', 'oak_rgbd_params.yaml')
    radar_launch = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'custom_radar.launch')

    arm = LaunchConfiguration('arm')
    dry = LaunchConfiguration('flc_dry_run')
    # motor wiring: direct unless an FLC arm actually actuates
    direct_wiring = PythonExpression(["'", arm, "' == 'baseline' or '", dry, "' == 'true'"])
    flc_wiring = PythonExpression(["'", arm, "' != 'baseline' and '", dry, "' != 'true'"])
    use_t1 = PythonExpression(["'", arm, "' == 't1'"])
    use_it2 = PythonExpression(["'", arm, "' == 'it2'"])
    odom_publish_tf = PythonExpression(["'", LaunchConfiguration('use_ekf'), "' != 'true'"])

    flc_params = {
        'dry_run': dry,
        'max_wheel_speed': LaunchConfiguration('max_wheel_speed'),
        'dd_max': LaunchConfiguration('dd_max'),
        'reduction_mode': LaunchConfiguration('reduction_mode'),
        'd_ref': LaunchConfiguration('d_ref'),
    }

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────────────────────────
        DeclareLaunchArgument('arm', default_value='baseline',
                              description='traction controller: baseline | t1 | it2'),
        DeclareLaunchArgument('flc_dry_run', default_value='false',
                              description='true: FLC only computes /flc/delta_d, motors wired directly'),
        DeclareLaunchArgument('dd_max', default_value='0.05',
                              description='max FLC duty reduction (thesis runs: 0.15; start conservative)'),
        DeclareLaunchArgument('reduction_mode', default_value='absolute',
                              description="'absolute' (thesis) or 'proportional' (same % cut at every speed)"),
        DeclareLaunchArgument('d_ref', default_value='0.15',
                              description='proportional mode: duty at which both modes agree'),
        DeclareLaunchArgument('max_wheel_speed', default_value='6.9',
                              description='wheel angular velocity normaliser [rad/s] (thesis: 6.9)'),
        DeclareLaunchArgument('min_targets', default_value='4',
                              description='min radar targets per frame (1 = sparse bench, 4 = course)'),
        DeclareLaunchArgument('wheel_speed_scale', default_value='1.0',
                              description='slip estimator: wheel speed multiplier (keep 1.0: /odom uses the tape-calibrated radii since 2026-11-21)'),
        DeclareLaunchArgument('slip_gate_frames', default_value='5',
                              description='slip estimator: radar-lost gate frames (0 = off)'),
        DeclareLaunchArgument('oak_params', default_value=oak_params_path,
                              description='camera settings file (default: sabby_robby/config/oak_rgbd_params.yaml); '
                                          'for camera tests only (2026-11-28)'),
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='true: EKF owns odom->base_footprint (odometry publish_tf:=false)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false on the NUC (no screen): no RViz / slider window (2026-12-05)'),

        # ── VESC motor drivers: LEFT ────────────────────────────────────────────
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_left',
            parameters=[vesc_config_left],
            remappings=[
                ("sensors/core",                     "sensors/core_left"),
                ("sensors/imu",                      "sensors/imu_left"),
                ("sensors/imu/raw",                  "sensors/imu_left/raw"),
                ("sensors/servo_position_command",   "sensors/left_servo_position_command"),
                ("commands/motor/duty_cycle",        "commands/motor/duty_cycle/left"),
                ('sensors/rotor_position',           'sensors/rotor_position_left'),
            ]
        ),

        # ── VESC motor drivers: RIGHT ───────────────────────────────────────────
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_right',
            parameters=[vesc_config_right],
            remappings=[
                ("sensors/core",                     "sensors/core_right"),
                ("sensors/imu",                      "sensors/imu_right"),
                ("sensors/imu/raw",                  "sensors/imu_right/raw"),
                ("sensors/servo_position_command",   "sensors/right_servo_position_command"),
                ("commands/motor/duty_cycle",        "commands/motor/duty_cycle/right"),
                ('sensors/rotor_position',           'sensors/rotor_position_right'),
            ]
        ),

        # ── Robot model (URDF -> TF joints) + RViz ───────────────────────────────
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('sabby_robby'), 'launch', 'display.launch.xml'])
            ]),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),

        # ── RPM converters ───────────────────────────────────────────────────────
        TimerAction(period=2.0, actions=[
            Node(
                package='odometry_estimator', executable='radian_to_rpm',
                name='radian_to_rpm_node_left',
                remappings=[
                    ("motor_rpm",              "/sensors/motor_rpm_left"),
                    ('sensors/rotor_position', 'sensors/rotor_position_left'),
                ]
            ),
            Node(
                package='odometry_estimator', executable='radian_to_rpm',
                name='radian_to_rpm_node_right',
                remappings=[
                    ("motor_rpm",              "/sensors/motor_rpm_right"),
                    ('sensors/rotor_position', 'sensors/rotor_position_right'),
                ]
            ),
        ]),

        # ── Joystick teleop ──────────────────────────────────────────────────────
        TimerAction(period=3.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([FindPackageShare('ros2_vesc_drv'), 'launch', 'joy_teleop.launch.py'])
                ])
            ),
        ]),

        # ── Wheel odometry (TF odom->base_footprint unless the EKF owns it) ─────
        TimerAction(period=4.0, actions=[
            Node(
                package='odometry_estimator', executable='odometry_estimator',
                name='odometry_estimator',
                output='screen',
                parameters=[{'publish_tf': odom_publish_tf}],
            ),
        ]),

        TimerAction(period=6.0, actions=[
            # ── EKF ──────────────────────────────────────────────────────────────
            # use_ekf:=false -> the old example EKF exactly as before (fuses nothing)
            Node(
                package='robot_localization', executable='ekf_node',
                name='ekf_filter_node', output='screen',
                parameters=[ekf_example_yaml],
                condition=UnlessCondition(LaunchConfiguration('use_ekf')),
            ),
            # use_ekf:=true -> wheel vx + radar vx + OAK-D yaw rate, publishes odom->base_footprint
            Node(
                package='robot_localization', executable='ekf_node',
                name='ekf_filter_node', output='screen',
                parameters=[ekf_phase2_yaml],
                condition=IfCondition(LaunchConfiguration('use_ekf')),
            ),

            # ── cmd_vel -> duty: direct to the VESCs ─────────────────────────────
            Node(
                package='ros2_vesc_drv', executable='cmdv_mapper',
                name='cmd_vel_to_dutycycle', output='screen',
                condition=IfCondition(direct_wiring),
            ),
            # ── cmd_vel -> duty targets for the FLC ──────────────────────────────
            Node(
                package='ros2_vesc_drv', executable='cmdv_mapper',
                name='cmd_vel_to_dutycycle', output='screen',
                condition=IfCondition(flc_wiring),
                remappings=[
                    ('commands/motor/duty_cycle/left',  'commands/motor/duty_cycle/left_target'),
                    ('commands/motor/duty_cycle/right', 'commands/motor/duty_cycle/right_target'),
                ],
            ),
            # ── T1-FLC (arm:=t1) ─────────────────────────────────────────────────
            Node(
                package='ros2_vesc_drv', executable='t1_flc_node', name='t1_flc',
                output='screen', condition=IfCondition(use_t1), parameters=[flc_params],
            ),
            # ── IT2-FLC (arm:=it2) ───────────────────────────────────────────────
            Node(
                package='ros2_vesc_drv', executable='it2_flc_node', name='it2_flc',
                output='screen', condition=IfCondition(use_it2), parameters=[flc_params],
            ),
        ]),

        # ── OAK-D camera TF bridge ───────────────────────────────────────────────
        TimerAction(period=7.0, actions=[
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name='camera_tf_bridge',
                arguments=[
                    '--x', '0.043', '--y', '0.0', '--z', '0.0',
                    '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                    '--frame-id', 'camera_link',
                    '--child-frame-id', 'oak-d-base-frame'
                ]
            ),
        ]),

        # ── OAK-D camera driver ──────────────────────────────────────────────────
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([FindPackageShare('depthai_ros_driver'), 'launch', 'rgbd_pcl.launch.py'])
                ]),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
                    'rsp_pub': 'false',
                    'publish_description': 'false',
                    'camera_name': 'oak',
                    'params_file': LaunchConfiguration('oak_params'),   # was oak_params_path (2026-11-28)
                }.items()
            ),
        ]),

        # ── Depth image -> /scan ─────────────────────────────────────────────────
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
                parameters=[{
                    'filter1': {
                        'name': 'edge_cut',
                        'type': 'laser_filters/LaserScanAngularBoundsFilter',
                        'params': {'lower_angle': -0.5096, 'upper_angle': 0.4957},   # -29.2 .. +28.4 deg
                    },
                    # 2026-12-06: median over the last 9 scans per beam -> camera "ghosts" (a plain wall reported
                    # 0.7-1.3 m too close for 1-2 scans) no longer reach the safety monitor / maps.
                    # White wall 5 min: false STOP/SLOW 3/25 -> 0/0; box pushed in: STOP +0.06-0.20 s later (4 cm at
                    # 0.2 m/s). Per-beam, not motion-compensated: thin objects can vanish while turning (user: no thin
                    # obstacles in the test area). AMCL uses /scan_raw (unfiltered).
                    'filter2': {
                        'name': 'median_9',
                        'type': 'laser_filters/LaserArrayFilter',
                        'params': {
                            'range_filter_chain': {'filter1': {
                                'name': 'median', 'type': 'filters/MultiChannelMedianFilterFloat',
                                'params': {'number_of_observations': 9, 'unused': 10}}},
                            'intensity_filter_chain': {'filter1': {
                                'name': 'median', 'type': 'filters/MultiChannelMedianFilterFloat',
                                'params': {'number_of_observations': 9, 'unused': 10}}},
                        },
                    },
                }],
            ),
        ]),

        # ── SICK RMS2000 radar (as in vesc_driver_node.launch.py) ────────────────
        TimerAction(period=11.0, actions=[
            Node(
                package='sick_scan_xd', executable='sick_generic_caller',
                name='sick_rms_xxxx', output='screen',
                arguments=[radar_launch],
                parameters=[{
                    'scanner_type': 'sick_rms_xxxx',
                    'hostname': '192.168.0.1',
                    'port': '2112',
                    'frame_id': 'radar',
                    'use_binary_protocol': False,
                    'sopas_protocol_type': 0,
                    'publish_tf': False,
                    'tf_publish_rate': 0.0,
                    'transmit_raw_targets': True,
                    'transmit_objects': True,
                    'activate_lidoutputstate': True,
                    'tracking_mode': 0,
                    'cloud_topic': 'cloud',
                    'topic_cloud_radar_rawtarget': '/cloud_radar_rawtarget',
                    'topic_cloud_radar_track': '/cloud_radar_track',
                    'publish_pointcloud': True,
                    'add_transform_xyz_tdelay': True,
                    'scandataset': 1,
                }]
            ),
        ]),

        # ── Slip estimator (radar + wheel odometry) ──────────────────────────────
        # k / phi from the thesis calibration (k = 0.983, phi = 0.78 deg); amplitude gate 8
        # as in the thesis pipeline (Fig. 3.11) — the old launch had an uncommitted 0.0.
        TimerAction(period=12.0, actions=[
            Node(
                package='ros2_vesc_drv', executable='slip_estimator', name='slip_estimator',
                output='screen',
                parameters=[{
                    'k': 0.983,
                    'phi_deg': 0.78,
                    'min_targets': LaunchConfiguration('min_targets'),
                    'amp_min': 8.0,
                    'wheel_speed_scale': LaunchConfiguration('wheel_speed_scale'),
                    'gate_frames': LaunchConfiguration('slip_gate_frames'),
                }],
            ),
        ]),
    ])
