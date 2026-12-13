# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# Adapted for 2WD Differential Drive Mobile Robot

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource


def generate_launch_description():

    # Clean paths to my VESC config files (YAMLs) to avoid cluttering the Node definitions below.
    vesc_config_left = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_left.yaml')
    vesc_config_right = os.path.join(
        get_package_share_directory('ros2_vesc_drv'), 'config', 'vesc_config_right.yaml')

    ekf_yaml = os.path.join(
        get_package_share_directory('robot_localization'), 'params', 'ekf.yaml')

    # ── Experimental arm selection ───────────────────────────────────────
    # arm:=baseline  -> no FLC; cmdv_mapper drives the VESC directly
    # arm:=t1        -> T1-FLC inserted (slip estimator + t1_flc_node)
    # arm:=it2       -> IT2-FLC inserted (future; falls back to t1 wiring)
    # Conditions derived from the 'arm' argument:
    use_flc = PythonExpression(["'", LaunchConfiguration('arm'), "' != 'baseline'"])
    is_baseline = PythonExpression(["'", LaunchConfiguration('arm'), "' == 'baseline'"])
    use_t1 = PythonExpression(["'", LaunchConfiguration('arm'), "' == 't1'"])
    use_it2 = PythonExpression(["'", LaunchConfiguration('arm'), "' == 'it2'"])

    return LaunchDescription([

        DeclareLaunchArgument(
            name="arm", default_value="baseline",
            description="Experimental arm: baseline | t1 | it2"),
        DeclareLaunchArgument(
            name="dd_max", default_value="0.05",
            description="Max FLC duty reduction (start conservative, e.g. 0.05)."),
        DeclareLaunchArgument(
            name="max_wheel_speed", default_value="6.9",
            description="Wheel angular velocity normaliser (rad/s) at the test speed."),
        DeclareLaunchArgument(
            name="min_targets", default_value="4",
            description="Min radar targets per frame for slip fit. 1=sparse bench, 4=course (RANSAC robust)."),

        # ── VESC motor drivers: LEFT ───────────────────────────────────────────────
        DeclareLaunchArgument(
            name="config_left",
            default_value=vesc_config_left,
            description="VESC yaml config — LEFT motor."),
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_left',
            parameters=[LaunchConfiguration("config_left")],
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
        DeclareLaunchArgument(
            name="config_right",
            default_value=vesc_config_right,
            description="VESC yaml config — RIGHT motor."),
        Node(
            package='vesc_driver', executable='vesc_driver_node',
            name='vesc_driver_node_right',
            parameters=[LaunchConfiguration("config_right")],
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
       # BASELINE arm: mapper publishes the real duty topics directly (no FLC).
            Node(
                package='ros2_vesc_drv',
                executable='cmdv_mapper',
                name='cmd_vel_to_dutycycle',
                output='screen',
                condition=IfCondition(is_baseline),
            ),

       # FLC arms (t1/it2): mapper output is remapped to *_target so the FLC
       # intercepts it; the FLC then publishes the real duty topics.
            Node(
                package='ros2_vesc_drv',
                executable='cmdv_mapper',
                name='cmd_vel_to_dutycycle',
                output='screen',
                condition=IfCondition(use_flc),
                remappings=[
                    ('commands/motor/duty_cycle/left',  'commands/motor/duty_cycle/left_target'),
                    ('commands/motor/duty_cycle/right', 'commands/motor/duty_cycle/right_target'),
                ],
            ),

       # ── T1-FLC traction controller (arm:=t1) ─────────────────────────────
            Node(
                package='ros2_vesc_drv',
                executable='t1_flc_node',
                name='t1_flc',
                output='screen',
                condition=IfCondition(use_t1),
                parameters=[{
                    'dry_run': False,
                    'max_wheel_speed': LaunchConfiguration('max_wheel_speed'),
                    'dd_max': LaunchConfiguration('dd_max'),
                }],
            ),

       # ── IT2-FLC traction controller (arm:=it2) ───────────────────────────
       # Interval Type-2 controller (thesis central contribution). Same
       # *_target -> real-duty wiring as t1; adds FoU + Nie-Tan type-reduction.
            Node(
                package='ros2_vesc_drv',
                executable='it2_flc_node',
                name='it2_flc',
                output='screen',
                condition=IfCondition(use_it2),
                parameters=[{
                    'dry_run': False,
                    'max_wheel_speed': LaunchConfiguration('max_wheel_speed'),
                    'dd_max': LaunchConfiguration('dd_max'),
                }],
            ),
        ]),


        # ── OAK-D CAMERA TF BRIDGE ───────────────────────────────────────────
        # Binds the camera driver's tree root to the physical URDF link location.
        TimerAction(period=7.0, actions=[
            Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_tf_bridge',
            arguments=[
                '--x', '0.043',
                '--y', '0.0',
                '--z', '0.0',
                '--yaw', '0.0',
                '--pitch', '0.0',
                '--roll', '0.0',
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
                # Combine both parameters cleanly into a single argument list
                launch_arguments={
                    # Force the camera nodes to match the time paradigm of the rest of Sabby Robby
                    'use_sim_time': LaunchConfiguration('use_sim_time', default='false'),
                    # this launch argument to prevent the camera from fighting your robot model!
                    'rsp_pub': 'false',
                    'publish_description': 'false',
                    'camera_name': 'oak',
                    'params_file': os.path.join(
                        get_package_share_directory('sabby_robby'),
                        'config',
                        'oak_rgbd_params.yaml'
                    ),
                    # 'rsp_args': '---remap /robot_description:=/oak/robot_description',
                }.items()
            ),
        ]),

        # ── DEPTH IMAGE TO LASER SCAN CONVERTER ──────────────────────────────
        # Converts the 3D depth field into a 2D slice topic (/scan) for mapping nodes
        TimerAction(period=10.0, actions=[
            Node(
                package='depthimage_to_laserscan',
                executable='depthimage_to_laserscan_node',
                name='depthimage_to_laserscan_node',
                output='screen',
                remappings=[
                    ('depth',             '/oak/stereo/image_raw'),
                    ('depth_camera_info', '/oak/stereo/camera_info'),
                    ('scan',              '/scan')  # Outbound 2D virtual scan topic
                ],
                parameters=[{
                    'output_frame': 'oak-d-base-frame',
                    'scan_time': 0.033,       # Matches ~30 FPS tracking loops
                    'range_min': 0.3,         # Excludes chassis reflections
                    'range_max': 4.0,        # Tailor based on environment size
                    'scan_height': 5          # Number of pixel rows to sample vertically
                }]
            ),
        ]),


        # ── DELAY (11.0s): NATIVE SICK RMS2000 HARDWARE DRIVER ──────────────
        TimerAction(period=11.0, actions=[
            Node(
                package='sick_scan_xd',
                executable='sick_generic_caller',
                name='sick_rms_xxxx',
                output='screen',
                # Call the native package launch file directly to allocate all hidden C++ structs
                arguments=[os.path.join(get_package_share_directory('ros2_vesc_drv'), 'config', 'custom_radar.launch'),                        #    'transmit_raw_targets:=True',
                        #    'use_generation_timestamps:=False'
                ],
                
                # Pure ROS 2 overrides. 
                parameters=[{
                    'scanner_type': 'sick_rms_xxxx',
                    'hostname': '192.168.0.1',
                    'port': '2112',
                    'frame_id': 'radar',
                    
                    # CRITICAL: Must be True/1 for RMS target lists to prevent ASCII buffer overflows
                    'use_binary_protocol': False, 
                    'sopas_protocol_type': 0, 
                    
                    # Leave false to respect your URDF's fixed joint definitions
                    'publish_tf': False,
                    # Forces the internal TF thread to terminate
                    'tf_publish_rate': 0.0,        
                    
                    'transmit_raw_targets': True,
                    'transmit_objects': True,
                    'activate_lidoutputstate': True,


                    'tracking_mode': 0,
                    'cloud_topic': 'cloud',
                    'topic_cloud_radar_rawtarget': '/cloud_radar_rawtarget',
                    'topic_cloud_radar_track': '/cloud_radar_track',

                    # ── DOPPLER RADAR & AUTHORIZATION OVERRIDES ──
                    # 'client_authorization_level': 4,           # 4 corresponds to the "Service" user level
                    # 'client_authorization_pw': '81BE23AA',     # Standard SICK Service hash
                    'publish_pointcloud': True,                # Publishes raw measurements as sensor_msgs/PointCloud2
                    'add_transform_xyz_tdelay': True,          # Required for processing the extended Doppler fields
                    'scandataset': 1,
                }]
            ),
        ]),

        # ── SLIP ESTIMATOR (FLC arms only; after radar is up) ────────────────
        # Recovers ground speed from the radar cloud and publishes /slip_ratio.
        # Calibrated constants from the post-retilt fit (k=0.983, phi=0.78 deg).
        TimerAction(period=12.0, actions=[
            Node(
                package='ros2_vesc_drv',
                executable='slip_estimator',
                name='slip_estimator',
                output='screen',
                condition=IfCondition(use_flc),
                parameters=[{
                    'k': 0.983,
                    'phi_deg': 0.78,
                    # min_targets via launch arg: default 4 (RANSAC-robust on the
                    # course); pass min_targets:=1 only for sparse static bench.
                    'min_targets': LaunchConfiguration('min_targets'),
                    'amp_min': 0.0,
                }],
            ),
        ]),
    ])