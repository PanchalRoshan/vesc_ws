# Sabby Robby: Phased Autonomous Navigation Implementation Roadmap
### ROS 2 Jazzy · SICK RMS2000 FMCW Radar · OAK-D RGB-D Camera · Wheel Encoders · Nav2

---

## How to read this document

Every substantive claim is tagged:

- **[VERIFIED]** — confirmed directly against official docs, GitHub source, or by inspecting files/packages actually installed on this workstation (`/opt/ros/jazzy/...`, the `vesc_ws` source tree) during this research session.
- **[RESEARCH-BASED]** — drawn from search results / secondary sources (forums, blogs, vendor pages) that are consistent with but not independently re-derived from a primary spec in this session.
- **[INFERENCE]** — a reasoned conclusion built from the verified facts above it; not itself a documented fact.
- **[PROPOSED IMPLEMENTATION]** — a recommendation specific to the Sabby Robby project; this is advice, not an established fact, and should be validated on the bench.

Where sources conflict or evidence is thin, that is stated explicitly rather than silently resolved.

---

## Part 0 — Grounding: what already exists in `~/vesc_ws` (reconnaissance findings)

Before proposing a roadmap, the actual workspace was inspected (`colcon` workspace at `/home/roshan/vesc_ws`, **not** a git repo at the top level, but `src/sabby_robby_hardware` is its own git repo). This matters because the roadmap below is written against what is *actually there*, not a generic Nav2 tutorial robot. **[VERIFIED — direct file inspection]**

**Environment:**
- Ubuntu 24.04.4 LTS ("Noble"), `ROS_DISTRO=jazzy` **[VERIFIED]**
- `ros-jazzy-gz-sim-vendor` and `ros-jazzy-ros-gz-bridge` / `ros-gz-image` / `ros-gz-sim-demos` are installed → the Gazebo in use is **Gazebo Sim ("Harmonic")** via the `ros_gz` vendor/bridge packages, not classic Gazebo. **[VERIFIED]**
- `depthai_ros_driver`, `depthai_bridge`, `depthai_ros_msgs`, `depthai_examples` are installed system packages (`/opt/ros/jazzy/share/depthai_ros_driver/...`) — real OAK-D support is present. **[VERIFIED]**
- `nav2_bringup` and the full `nav2_*` stack (amcl, bt_navigator, controller, planner, smac_planner, mppi_controller, costmap_2d, collision_monitor, route, etc.) are installed. **[VERIFIED]**
- `slam_toolbox`, `robot_localization`, `rtabmap_launch` are installed. **[VERIFIED]**
- `pointcloud_to_laserscan` is **not currently installed** (checked `/opt/ros/jazzy/share/pointcloud_to_laserscan` — empty) but is a real, maintained ROS 2 Jazzy package (`ros-perception/pointcloud_to_laserscan`, jazzy branch, v2.0.2) installable via `sudo apt install ros-jazzy-pointcloud-to-laserscan`. **[VERIFIED]**

**Workspace packages (`src/`):**
- `sick_scan_xd` — the official SICK driver (SICKAG/sick_scan_xd), containing a ready-made `launch/sick_rms_xxxx.launch` / `sick_rms_xxxx.launch.py` for the RMS radar family, plus dozens of launch files for other SICK LiDAR/radar models. **[VERIFIED]**
- `vesc` (meta) → `vesc_driver`, `vesc_ackermann`, `vesc_msgs` — the standard `f1tenth`-lineage VESC ROS 2 driver. Inspecting `vesc_driver.cpp` directly shows it publishes `sensors/core` (`VescStateStamped`), `sensors/imu` (`VescImuStamped`), `sensors/imu/raw` (`sensor_msgs/Imu`), `sensors/servo_position_command`, `sensors/rotor_position`, and subscribes to `commands/motor/duty_cycle`, `commands/motor/current`, `commands/motor/brake`, `commands/motor/speed`, `commands/motor/position`, `commands/servo/position`. **[VERIFIED]** — Note: the VESC itself has an onboard IMU and publishes it; this is a separate IMU source from any OAK-D-internal IMU.
- `transport_drivers` (`io_context`, `serial_driver`, `udp_driver`, `asio_cmake_module`) — low-level transport used by some SICK/driver stacks. **[VERIFIED]**
- `sabby_robby_hardware` (own git repo) containing:
  - `ros2_vesc_drv` — `vesc_driver_node.launch.py` (×2 VESCs, one per wheel side, on `/dev/ttyACM0` and `/dev/ttyACM1`, namespaced `left`/`right`), `joy_teleop.launch.py`, `rtab_mapping.launch.py` (wraps `rtabmap_launch/rtabmap.launch.py`), `slam_only_test.launch.py` (wraps `slam_toolbox/online_async_launch.py`), plus `config/custom_radar.launch` (ROS1-XML-style SICK RMS invocation with explicit `hostname=192.168.0.1`, `port=2112`) and `config/rtabmap_params.yaml`. **[VERIFIED]**
  - `my_robot_controller` — `diff_drive_bridge.py`: subscribes `/cmd_vel` (`geometry_msgs/Twist`), publishes `/left/commands/motor/speed` and `/right/commands/motor/speed` (`std_msgs/Float64`, VESC ERPM), plus `sabby_robby_bringup.launch.py` that brings up both VESC drivers, the bridge, `joy_node`, and `teleop_twist_joy`. **[VERIFIED]**
  - `ros2_odometry_estimation` (package name `odometry_estimator`) — a custom C++ node (`odometry_estimation_node.cpp`, `vehicle_models.cpp`) for 2WD differential-drive wheel odometry, plus launch files for an `ekf.launch.py` (wraps `robot_localization`'s `ekf_node`, fusing `/odom` + `/bno055/imu` → `/odometry/filtered`, per the launch file's own comments) and `radian_to_rpm.launch.py`. **[VERIFIED]** Note: the EKF launch file references a `bno055` IMU topic and a `robot_assembly` package for TF/RViz that **does not appear to exist in this workspace** — this launch file looks unfinished/ported from a different robot and will fail at `get_package_share_directory('robot_assembly')` as-is. **[INFERENCE — flagged as a likely dead/stale launch file]**
  - `sabby_robby` — the URDF/xacro description package: `sabby_robby.urdf.xacro`, `camera.xacro`, `radar.xacro`, `sabby_robby_gazebo.xacro`, `sabby_robby.ros2_control.xacro`, meshes, RViz config, and `config/oak_rgbd_params.yaml` + `config/real_mapper_params_online_async.yaml` (a `slam_toolbox` params file already tuned with `odom_frame: odom`, `base_frame: base_footprint`, `scan_topic: /scan`). **[VERIFIED]**

**Key architectural facts extracted from the xacro/config files (important for the roadmap):**
- `sabby_robby_gazebo.xacro` uses the **new Gazebo Sim plugin names** `gz-sim-diff-drive-system` / `gz::sim::systems::DiffDrive` and `gz-sim-joint-state-publisher-system`, confirming Gazebo Harmonic, not classic Gazebo (`libgazebo_ros_diff_drive`). **[VERIFIED]**
- `sabby_robby.ros2_control.xacro` declares a `ros2_control` hardware interface using `mock_components/GenericSystem` — i.e. **the current simulation/dev build uses a mocked hardware interface, not a physics-driven `gz_ros2_control` plugin or the real VESC driver.** Wheel odometry in sim today is not physically simulated slip/noise; it is whatever the mock system reports. **[VERIFIED, with INFERENCE on implication]**
- `radar.xacro` defines a Gazebo sensor block named `rms2000` but with `<sensor type="gpu_lidar">` — **the "radar" in simulation is actually a GPU ray-cast LiDAR sensor relabeled "rms2000"**, with a narrow 90° FOV, 32 samples, 0.2–40 m range. This is a LiDAR substitute, not an FMCW radar: it has no Doppler/velocity channel, no per-target RCS, no multipath, and no radar clutter model. This is a concrete, in-repo illustration of the exact Gazebo radar-simulation gap discussed in Part 3 below. **[VERIFIED — direct evidence of the limitation, not just general claims about Gazebo]**
- `rtab_mapping.launch.py` already wires RTAB-Map to **fuse the radar point cloud with the OAK-D RGB-D stream**: `rgb_topic:=/oak/rgb/image_rect`, `depth_topic:=/oak/stereo/image_raw`, `camera_info_topic:=/oak/rgb/camera_info`, `odom_topic:=/odom`, `subscribe_scan_cloud:=true`, `scan_cloud_topic:=/cloud_radar_rawtarget`. This is a real, already-attempted sensor-fusion architecture (camera depth + radar point cloud into one SLAM graph), which should be treated as the current best starting point rather than redesigned from scratch. **[VERIFIED]**
- `config/custom_radar.launch` and `rtab_mapping.launch.py` together show the planned real-robot radar topics: `/radar`, `/cloud_radar_rawtarget`, `/cloud_radar_track`, with `frame_id="radar"` and `publish_tf=false` (meaning **the radar→base static transform must be published elsewhere**, e.g. by `robot_state_publisher` from the URDF, or it will be missing). **[VERIFIED, with INFERENCE on TF implication]**

This grounding is referenced throughout Part 1 so that commands and package choices match what is actually installed/present rather than a generic tutorial setup.

---

## Part 1 — Phased Implementation Roadmap (20 Phases)

> Format per phase: Objective · Required hardware · Required ROS 2 packages · Commands · Relevant topics · Expected output · Testing method · Success criteria · Common errors · Troubleshooting.

### Phase 1 — Understand the existing Sabby Robby ROS 2 system
**Objective:** Build an accurate map of what already exists before changing anything (per the "verify before answering" principle — do not assume a typical architecture).
**Required hardware:** None (desk/laptop audit only).
**Required ROS 2 packages:** `colcon`, `ros2cli`, `ament_index_python`.
**Commands:**
```bash
cd ~/vesc_ws
colcon build                      # NOTE: plain build only, never --symlink-install
source install/setup.bash
ros2 pkg list | grep -E "sabby|vesc|sick|rtabmap|slam_toolbox|nav2|depthai"
ros2 pkg prefix sabby_robby
ros2 pkg xml sabby_robby           # inspect package.xml dependencies
ros2 launch --show-args my_robot_controller sabby_robby_bringup.launch.py
```
**Relevant topics:** none yet — this phase is static analysis.
**Expected output:** a dependency-correct build; `ros2 pkg list` enumerating `sabby_robby`, `ros2_vesc_drv`, `my_robot_controller`, `odometry_estimator`, `sick_scan_xd`, `vesc_driver`, `vesc_ackermann`, `vesc_msgs`.
**Testing method:** manual review of every `launch/*.py` and `config/*.yaml` in `sabby_robby_hardware`, cross-checked against actual node source (as done in Part 0 above) rather than assuming filenames imply behavior.
**Success criteria:** a written architecture diagram (nodes, topics, frames) that matches source code, not documentation/comments alone — Part 0's EKF-launch finding (referencing a nonexistent `robot_assembly` package) is exactly the kind of mismatch this phase exists to catch.
**Common errors:** `colcon build` failing on `odometry_estimator` or `sick_scan_xd` due to missing system deps (`libpcl-dev`, `libceres-dev` for `slam_toolbox`'s Ceres plugin).
**Troubleshooting:**
```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select odometry_estimator --event-handlers console_direct+
```

### Phase 2 — Bring up wheel encoder odometry
**Objective:** Get a continuous `/odom` + `odom→base_footprint` TF from the VESC-measured wheel speeds.
**Required hardware:** 2× VESC controllers wired to the drive motors (left on `/dev/ttyACM0`, right on `/dev/ttyACM1` per `vesc_driver_node.launch.py`), USB connections to the onboard computer.
**Required ROS 2 packages:** `vesc_driver`, `my_robot_controller`, `odometry_estimator`.
**Commands:**
```bash
ros2 launch my_robot_controller sabby_robby_bringup.launch.py
# in a second terminal, bring up the odometry estimator
ros2 run odometry_estimator odometry_estimator
# verify device permissions if the VESCs don't connect
ls -l /dev/ttyACM*
sudo usermod -aG dialout $USER     # then re-login
```
**Relevant topics:** `/left/sensors/core`, `/right/sensors/core` (`VescStateStamped`, namespaced per the launch file), `/cmd_vel` (in), `/left/commands/motor/speed`, `/right/commands/motor/speed` (out from `diff_drive_bridge`), `/odom` (`nav_msgs/Odometry`, out from `odometry_estimator`), `/tf` (`odom`→`base_footprint`). **[VERIFIED against `vesc_driver.cpp` and `diff_drive_bridge.py`]**
**Expected output:** `/odom` publishing at a steady rate while driving via joystick; TF chain `odom → base_footprint` present.
**Testing method:**
```bash
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_footprint
```
Push the robot (or drive it) a known distance (e.g. 2 m straight) and compare against `/odom`'s reported displacement; repeat for a known in-place rotation (e.g. 360°) and compare yaw.
**Success criteria:** straight-line odometry error < ~5% over 2 m for a healthy drivetrain **[PROPOSED IMPLEMENTATION — a reasonable bench target, not a published spec for this robot]**; `/odom` Hz matches the VESC's own status-frame rate (commonly 50 Hz for VESC telemetry **[RESEARCH-BASED]**) without large jitter.
**Common errors:** `diff_drive_bridge.py` hard-codes `wheel_separation=0.534`, `wheel_radius=0.15`, `gear_ratio=10.0`, `pole_pairs=1` — if these don't match the physical robot exactly, `/odom` will be systematically scaled wrong even though the code "works." **[VERIFIED from source — this is a real landmine, not hypothetical]**
**Troubleshooting:** command the robot to go exactly 1 m via teleop at constant low speed, measure actual displacement with a tape measure, and solve back for the true `wheel_radius`/`gear_ratio` rather than trusting the comment `# Update these!` at face value.

### Phase 3 — Bring up the OAK-D camera
**Objective:** Get RGB, depth, and camera_info streaming from the OAK-D.
**Required hardware:** OAK-D camera on USB3 (USB2 will throttle depth/RGB bandwidth) to the onboard computer.
**Required ROS 2 packages:** `depthai_ros_driver` (installed; confirmed at `/opt/ros/jazzy/share/depthai_ros_driver`).
**Commands:**
```bash
ros2 launch depthai_ros_driver camera.launch.py
# or, to publish a registered RGB-D point cloud as well:
ros2 launch depthai_ros_driver rgbd_pcl.launch.py
# or as part of a larger robot bringup (uses an existing robot_state_publisher / TF tree):
ros2 launch depthai_ros_driver camera_as_part_of_a_robot.launch.py
```
These three launch files, plus `pointcloud.launch.py`, `calibration.launch.py`, `example_marker_publish.launch.py`, `example_multicam.launch.py`, `example_segmentation.launch.py`, `oak_t.launch.py`, `sr_rgbd_pcl.launch.py`, `sr_poe_rgbd_pcl.launch.py`, `stereo_from_rosbag.launch.py`, and `rtabmap.launch.py` are **all real files present on disk in `depthai_ros_driver`'s installed share directory.** **[VERIFIED]**
**Relevant topics (per the repo's own params file and `depthai_ros_driver` conventions):** `/oak/rgb/image_rect`, `/oak/rgb/camera_info`, `/oak/stereo/image_raw`, `/oak/stereo/camera_info`, `/oak/points` (if `rgbd_pcl`/`pointcloud` launch used). **[VERIFIED against `oak_rgbd_params.yaml` and `rtab_mapping.launch.py`]**
**Expected output:** steady image/depth topics at the configured FPS (repo config sets `i_fps: 20.0` for both RGB and stereo).
**Testing method:**
```bash
ros2 topic hz /oak/rgb/image_rect
ros2 topic hz /oak/stereo/image_raw
ros2 run rqt_image_view rqt_image_view   # visually confirm RGB + depth
```
**Success criteria:** both RGB and depth topics hold ≥18–20 Hz with <10% frame drops over a 60 s window; `ros2 topic info /oak/rgb/image_rect -v` shows exactly one publisher.
**Common errors:** USB bandwidth errors (`X_LINK_ERROR`) if plugged into USB2 port or a hub; permission errors needing udev rules for Myriad X devices (`depthai`'s standard `80-movidius.rules` udev rule). **[RESEARCH-BASED — standard DepthAI udev requirement]**
**Troubleshooting:**
```bash
lsusb | grep -i movidius   # confirm USB3 enumeration
sudo udevadm control --reload-rules && sudo udevadm trigger
```
Confirm camera is on a USB3 (blue) port and using a cable rated for USB3 data, not a charge-only cable.

### Phase 4 — Bring up the SICK RMS2000 radar
**Objective:** Get the radar talking over Ethernet and streaming into ROS 2.
**Required hardware:** SICK RMS2000, powered, connected via Ethernet (direct or through a switch) to the onboard computer, radar's default IP `192.168.0.1` on the SICK side. **[VERIFIED — SICK default IP/subnet for this sensor family]**
**Required ROS 2 packages:** `sick_scan_xd` (already in `src/`).
**Commands (two equivalent paths already present in this workspace):**
```bash
# A) the official sick_scan_xd generic launch, Jazzy-style:
ros2 launch sick_scan_xd sick_rms_xxxx.launch.py hostname:=192.168.0.1 port:=2112

# B) the project's own XML launch with explicit params (custom_radar.launch):
ros2 launch ros2_vesc_drv custom_radar.launch   # (invoke via its owning package/launch-dir)
```
Note: `sick_rms_xxxx.launch.py` is a thin Python wrapper (confirmed by reading it directly) that just re-invokes the classic `sick_rms_xxxx.launch` XML file via `sick_generic_caller` with any `name:=value` CLI overrides appended — this is the standard pattern across every `sick_scan_xd` `.launch.py` wrapper, not something specific to this file. **[VERIFIED by reading the file's source]**
**Relevant topics:** `/radar` (object/track list), `/cloud_radar_rawtarget`, `/cloud_radar_track` (`sensor_msgs/PointCloud2`), per `config/custom_radar.launch`'s explicit topic params. **[VERIFIED]**
**Expected output:** non-empty `PointCloud2` messages on `/cloud_radar_rawtarget` whenever a reflective target is in range (0.2–RMS2000's max range).
**Testing method:**
```bash
ros2 topic hz /cloud_radar_rawtarget
ros2 topic echo /cloud_radar_rawtarget --once
ros2 node info /sick_rms_xxxx
```
**Success criteria:** stable connection (no repeated reconnect messages in the node log), non-zero point count when a known reflector (e.g. a metal filing cabinet) is placed in the FOV at a known range.
**Common errors:** radar unreachable if the onboard computer's Ethernet NIC isn't on the `192.168.0.x/24` subnet; `read_timeout_millisec_kill_node` misconfigured causing premature node death; binary vs ASCII (CoLa B vs CoLa A) protocol mismatch — the existing launch sets `use_binary_protocol:=false` (CoLa A, port 2111 per SICK docs) while also setting `port:=2112`, which is SICK's typical CoLa B/binary port — **this combination is worth re-checking against the exact RMS2000 manual before relying on it**, since port 2111 is documented for CoLa A and 2112 is commonly associated with CoLa B in other SICK sensors. **[VERIFIED port numbers from SICK docs index; INFERENCE flag on a possible port/protocol mismatch in the existing `custom_radar.launch` file]**
**Troubleshooting:**
```bash
ping 192.168.0.1
ip addr show <nic>                  # confirm host IP is 192.168.0.x
sudo tcpdump -i <nic> host 192.168.0.1   # confirm telegrams are arriving
```
Use SICK's SOPAS ET or the device's web UI (`http://192.168.0.1/#/configuration/ethernet`) to double check the actual configured port/protocol before fighting the ROS driver. **[VERIFIED — SICK's documented web-UI path]**

### Phase 5 — Verify radar data
**Objective:** Confirm the radar's physical measurements (range, angle, velocity if available) are sane, not just "a topic exists."
**Required hardware:** RMS2000 live, a few known reflective/non-reflective test targets at measured distances.
**Required ROS 2 packages:** `sick_scan_xd`, `rviz2`, `pcl_ros` (for any point-cloud filtering checks).
**Commands:**
```bash
ros2 run rviz2 rviz2   # add PointCloud2 display on /cloud_radar_rawtarget, Fixed Frame = radar or base_link
ros2 bag record /cloud_radar_rawtarget /cloud_radar_track /radar -o radar_bench_test
```
**Relevant topics:** `/cloud_radar_rawtarget`, `/cloud_radar_track`, `/radar`.
**Expected output:** points clustering at the true range/bearing of a test target; a static scene producing a visually stable point set over time.
**Testing method:** place a corner reflector or flat metal plate at 1 m, 3 m, 5 m directly ahead; log the reported range per point and compare to tape-measured ground truth. Then test an off-axis target (±30°) to check angular accuracy. Record a bag with nothing in the room except the floor/walls to characterize baseline clutter/noise floor.
**Success criteria:** range error within the sensor's own documented accuracy spec (obtain from the official RMS2000 datasheet before declaring pass/fail — **not independently re-confirmed as an exact number in this session, flagged as a Gap**); no persistent "ghost" detections in an empty room beyond a known clutter floor.
**Common errors:** radar multipath off flat walls/metal doors producing phantom targets at ranges = sum of reflected path lengths; confusing `cloud_radar_rawtarget` (raw unfiltered detections) with `cloud_radar_track` (sensor's internal tracker output, already smoothed/filtered) — these should not be used interchangeably in a fusion pipeline.
**Troubleshooting:** cross-check the same scene with the OAK-D depth image (Phase 6) or a tape measure; if raw-target noise is too high for localization, prefer `/cloud_radar_track` or apply your own temporal/statistical outlier filter before fusing.

### Phase 6 — Verify camera data
**Objective:** Confirm OAK-D RGB/depth accuracy and usable range, independent of SLAM.
**Required hardware:** OAK-D, measuring tape, a textured test scene and a deliberately textureless one (blank wall).
**Required ROS 2 packages:** `depthai_ros_driver`, `rviz2`, `image_view`/`rqt_image_view`.
**Commands:**
```bash
ros2 run rqt_image_view rqt_image_view     # cycle /oak/rgb/image_rect and depth topics
ros2 topic echo /oak/rgb/camera_info --once
ros2 bag record /oak/rgb/image_rect /oak/stereo/image_raw /oak/rgb/camera_info -o camera_bench_test
```
**Relevant topics:** `/oak/rgb/image_rect`, `/oak/stereo/image_raw`, `/oak/rgb/camera_info`.
**Expected output:** sharp, correctly exposed RGB; depth image with valid (non-zero) pixels across most of the FOV on a textured scene, and a visibly larger invalid/zero region on a textureless or glossy scene.
**Testing method:** place a flat target at 0.5 m, 1 m, 2 m, 3 m; compare `depth` pixel value at target center vs. tape measurement. The project's own `oak_rgbd_params.yaml` already sets `i_threshold_filter_min_range: 300` / `i_threshold_filter_max_range: 4000` (mm) — verify depth is actually being clipped to this 0.3–4.0 m window as configured, and that this window is sufficient for the robot's intended obstacle-detection distances. **[VERIFIED config values from file]**
**Success criteria:** depth error within the few-percent range typical of active-stereo RGB-D cameras at these distances **[RESEARCH-BASED generic expectation, not vendor-specific re-verified figure for this unit]**; RGB frame rate holds at the configured 20 fps.
**Common errors:** large depth holes on low-texture or reflective surfaces (expected active-stereo limitation, not a bug); depth/RGB misalignment if `i_align_depth: true` isn't actually taking effect (config already sets this).
**Troubleshooting:** re-run DepthAI factory calibration if the stereo pair looks geometrically misaligned (`calibration.launch.py` is the appropriate tool, confirmed present). Reduce `i_decimation_filter_decimation_factor` or enable `i_enable_temporal_filter` (currently `false` in the repo config) if depth is too noisy for the application.

### Phase 7 — Create the TF tree
**Objective:** Establish a complete, correct static+dynamic TF tree (`map → odom → base_footprint → base_link → {radar, oak_camera, wheels}`).
**Required hardware:** full robot assembled (so real sensor offsets can be measured and encoded).
**Required ROS 2 packages:** `robot_state_publisher`, `xacro`, `joint_state_publisher`/`joint_state_publisher_gui`, `tf2_ros`, `tf2_tools`.
**Commands:**
```bash
ros2 launch sabby_robby display.launch.xml     # robot_state_publisher + joint_state_publisher_gui + rviz2 (file present in repo)
ros2 run tf2_tools view_frames                 # generates frames.pdf of the live tree
ros2 run tf2_ros tf2_echo base_link radar
ros2 run tf2_ros tf2_echo base_link oak_camera_link   # exact frame name depends on camera.xacro
```
`ros2 run tf2_tools view_frames` (no `.py` suffix in current ROS 2 docs) listens for 5 s and writes `frames.pdf` in the current directory. **[VERIFIED against docs.ros.org Jazzy tf2 tutorial]**
**Relevant topics:** `/tf`, `/tf_static`, `/robot_description`.
**Expected output:** `frames.pdf` shows one connected tree, no orphan frames, with `radar` and the OAK-D frame(s) both children of `base_link` (per `radar.xacro`'s fixed joint at `xyz="0.32 0 0.060" rpy="0 0.436 0"` and `camera.xacro`'s equivalent joint). **[VERIFIED joint values from source]**
**Testing method:** compare `tf2_echo`'s reported static transform against hand-measured offsets (ruler/calipers) on the physical robot, including the radar's 0.436 rad (~25°) downward/forward tilt already encoded in the xacro — confirm this matches the real mounting angle, since a wrong tilt here silently corrupts every downstream fusion result.
**Success criteria:** `view_frames` shows zero broken branches; `tf2_echo` latency/average rate matches `robot_state_publisher`'s publish rate with no "old data" warnings.
**Common errors:** `custom_radar.launch` sets `publish_tf:=false` — if nothing else publishes `base_link → radar`, RTAB-Map/Nav2 will fail to transform radar data at all. **[VERIFIED — this is a real gap unless `robot_state_publisher` + the URDF covers it]**
**Troubleshooting:**
```bash
ros2 run tf2_ros tf2_echo map radar   # if this errors "frame does not exist," walk the tree outward from base_link
```

### Phase 8 — Calibration
**Objective:** Calibrate camera intrinsics/extrinsics and confirm radar/camera/robot extrinsic offsets used in TF match reality.
**Required hardware:** checkerboard or AprilTag calibration target; OAK-D; RMS2000 with a known-position reflector; tape measure/calipers.
**Required ROS 2 packages:** `depthai_ros_driver` (`calibration.launch.py`), `camera_calibration` (if re-doing intrinsics from scratch), `tf2_ros`.
**Commands:**
```bash
ros2 launch depthai_ros_driver calibration.launch.py
ros2 run tf2_ros tf2_echo oak_camera_link radar   # cross-check camera<->radar extrinsic used by the fusion launch
```
**Relevant topics:** `/oak/rgb/camera_info` (verify `K`/`D` match a fresh calibration), `/tf_static`.
**Expected output:** updated/validated camera calibration file; a verified, hand-measured camera↔radar baseline that matches the URDF.
**Testing method:** reproject a known 3D point (e.g., a target at measured `(x,y,z)` relative to `base_link`) through both the camera intrinsics and the radar extrinsic and confirm they agree to within a small tolerance.
**Success criteria:** camera reprojection error from calibration within typical acceptable bounds for the calibration tool used (tool-reported, e.g. OpenCV reprojection RMS) **[PROPOSED IMPLEMENTATION threshold — no project-specific number was published to verify against]**; radar/camera extrinsic agreement within a few centimeters/degrees.
**Common errors:** using factory depth calibration while physically re-mounting the camera (invalidates alignment); encoding an extrinsic value in the xacro that was "eyeballed" rather than measured — Phase 7 flagged the radar's 0.436 rad tilt as exactly this kind of value to re-verify.
**Troubleshooting:** if radar and camera disagree systematically on a static target's position, suspect the extrinsic (TF) first, not the sensors, since both devices individually passed Phases 5–6.

### Phase 9 — Camera SLAM
**Objective:** Get RGB-D visual SLAM running standalone with RTAB-Map before adding radar fusion.
**Required hardware:** OAK-D, robot with working `/odom` (Phase 2) and TF (Phase 7).
**Required ROS 2 packages:** `rtabmap_launch`, `rtabmap_ros` (present as `rtabmap_launch` on this machine), `depthai_ros_driver`.
**Commands:**
```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
  rgb_topic:=/oak/rgb/image_rect \
  depth_topic:=/oak/stereo/image_raw \
  camera_info_topic:=/oak/rgb/camera_info \
  frame_id:=base_footprint \
  approx_sync:=true \
  rtabmap_args:="--delete_db_on_start"
```
This mirrors `rtab_mapping.launch.py` in the repo but with `subscribe_scan_cloud` disabled, isolating camera-only SLAM performance as a baseline. **rtabmap_launch/rtabmap.launch.py` is the real, confirmed launch file** (present at `/opt/ros/jazzy/share/rtabmap_launch/launch/rtabmap.launch.py`, and documented as the ROS 2 port of the ROS 1 `rtabmap.launch` "one-line way to bring up the whole stack"). **[VERIFIED]**
**Relevant topics:** `/rtabmap/mapData`, `/rtabmap/mapPath`, `/rtabmap/odom` (if `visual_odometry:=true`), `/map` (`nav_msgs/OccupancyGrid`), `/rtabmap/cloud_map`.
**Expected output:** a growing occupancy grid / 3D map in `rtabmap_viz`/RViz as the robot is driven around.
**Testing method:** drive a closed loop (leave and return to the start pose); check whether RTAB-Map detects the loop closure and corrects accumulated drift.
**Success criteria:** visible loop closure event in `rtabmap_viz`; final map is geometrically consistent (walls don't "double up").
**Common errors:** the repo's own `rtab_mapping.launch.py` sets `visual_odometry:='false'`, meaning RTAB-Map is expected to consume external `/odom` rather than compute its own VIO — if `/odom` from Phase 2 is poor quality, RTAB-Map's registration will suffer even though the camera data is fine. This is an important interaction to test deliberately in isolation here. **[VERIFIED config value / INFERENCE on consequence]**
**Troubleshooting:** if mapping is poor only in textureless corridors, that is an expected RGB-D SLAM weak point (see Part 5's failure-mode table) rather than a misconfiguration — this is precisely the scenario the radar fusion in later phases is meant to cover.

### Phase 10 — Radar processing
**Objective:** Turn raw radar point data into a form usable by SLAM/Nav2 (filtering clutter, and optionally projecting to a 2D `LaserScan` for `slam_toolbox` compatibility, since the repo's `real_mapper_params_online_async.yaml` configures `slam_toolbox` to consume `scan_topic: /scan`, a `sensor_msgs/LaserScan`, not a radar point cloud). **[VERIFIED — this is a real topic-type mismatch to resolve, not hypothetical]**
**Required hardware:** RMS2000 live.
**Required ROS 2 packages:** `sick_scan_xd`, `pointcloud_to_laserscan` (not currently installed — `sudo apt install ros-jazzy-pointcloud-to-laserscan`), `pcl_ros`/`pcl_conversions` for custom filtering.
**Commands:**
```bash
sudo apt install ros-jazzy-pointcloud-to-laserscan
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args -r cloud_in:=/cloud_radar_rawtarget -r scan:=/scan \
  -p target_frame:=base_footprint -p range_min:=0.2 -p range_max:=40.0
```
`pointcloud_to_laserscan` is a real, currently-maintained `ros-perception` package with a Jazzy branch and ROS 2 components `PointCloudToLaserScanNode`/`LaserScanToPointCloudNode`. **[VERIFIED]**
**Relevant topics:** in: `/cloud_radar_rawtarget`; out: `/scan` (`sensor_msgs/LaserScan`), suitable for `slam_toolbox`'s `scan_topic` parameter or Nav2's costmap `LaserScan` sources.
**Expected output:** a `/scan` message whose ranges correspond to the nearest radar return in each angular bin.
**Testing method:** overlay `/scan` and `/cloud_radar_rawtarget` in RViz; confirm the flattened scan matches the 3D cloud's footprint for a known obstacle.
**Success criteria:** no false "min range" spikes from ground clutter; obstacle ranges within the radar's own accuracy tolerance after flattening.
**Common errors:** flattening loses the radar's unique Doppler/velocity information — don't route dynamic-obstacle detection (Phase 16) through this flattened `/scan`; keep a separate consumer of the raw `PointCloud2`/track topics for anything that needs velocity.
**Troubleshooting:** if `/scan` is excessively noisy, filter `/cloud_radar_rawtarget` first (statistical outlier removal, or prefer `/cloud_radar_track`) before flattening, rather than tuning `pointcloud_to_laserscan`'s own parameters to compensate for raw clutter.

### Phase 11 — Sensor fusion
**Objective:** Combine camera depth, radar points, and wheel odometry into one consistent perception pipeline, per the architecture already sketched in `rtab_mapping.launch.py` (`subscribe_scan_cloud:=true`, `scan_cloud_topic:=/cloud_radar_rawtarget`).
**Required hardware:** full sensor suite live and calibrated (Phases 2–8 complete).
**Required ROS 2 packages:** `rtabmap_launch`, `robot_localization` (for the odometry/IMU layer of fusion), `sick_scan_xd`, `depthai_ros_driver`.
**Commands:**
```bash
ros2 launch ros2_vesc_drv rtab_mapping.launch.py   # the repo's existing camera+radar RTAB-Map fusion launch
```
**Relevant topics:** all of Phases 9–10's topics simultaneously: `/oak/rgb/image_rect`, `/oak/stereo/image_raw`, `/cloud_radar_rawtarget`, `/odom`, `/rtabmap/mapData`.
**Expected output:** a single RTAB-Map graph whose map quality (especially long, feature-poor corridor walls) is visibly better than camera-only (Phase 9) or radar-only mapping alone, since the repo's own `rtabmap_params.yaml` comments explicitly target "corridor-wall speckle" reduction via the radar cloud.
**Testing method:** run the identical loop-closure test path from Phase 9 with fusion enabled vs. disabled (A/B comparison), logging both runs with `ros2 bag record` for later ATE comparison (Part 5 metrics).
**Success criteria:** reduced map noise/speckle in corridors and improved loop-closure success rate relative to the camera-only baseline.
**Common errors:** timestamp/QoS mismatches between the camera (`depthai_ros_driver` publishes at its own QoS, with the repo explicitly noting `qos:'1'` to "match DepthAI SensorData QoS") and the radar driver — if `approx_sync` tolerances are too tight, fused messages will be silently dropped rather than erroring loudly.
**Troubleshooting:**
```bash
ros2 topic hz /oak/rgb/image_rect
ros2 topic hz /cloud_radar_rawtarget
```
compare the two rates/jitter; if RTAB-Map's sync drops most frames, loosen `approx_sync` tolerance or `queue_size`, or re-check whether radar and camera really sit on a common, correctly-configured clock (see Part 4's time-sync discussion).

### Phase 12 — Localization
**Objective:** Produce a reliable `map → odom` correction on top of the fused SLAM map, for repeatable pose estimates during autonomous operation (not just mapping).
**Required hardware:** full sensor suite; a saved map from Phase 13/11.
**Required ROS 2 packages:** `nav2_amcl` (if using a 2D-scan-based localizer against an occupancy grid) **or** `rtabmap_launch` in localization mode, plus `robot_localization` for continuous odom+IMU fusion feeding the localizer.
**Commands:**
```bash
# Option A: RTAB-Map localization mode (reuse the same launch, map already built)
ros2 launch ros2_vesc_drv rtab_mapping.launch.py rtabmap_args:="--ros-args --params-file <params>" # without --delete_db_on_start, loads existing map in localization mode

# Option B: Nav2's AMCL against a saved occupancy grid
ros2 launch nav2_bringup localization_launch.py map:=/path/to/map.yaml
```
`nav2_bringup/launch/localization_launch.py` is a real, confirmed file in the installed `nav2_bringup` package (alongside `bringup_launch.py`, `navigation_launch.py`, `slam_launch.py`, `rviz_launch.py`, `tb3_simulation_launch.py`). **[VERIFIED — confirmed on disk at `/opt/ros/jazzy/share/nav2_bringup/launch/`]**
**Relevant topics:** `/amcl_pose`, `/particle_cloud` (AMCL), or `/rtabmap/localization_pose` (RTAB-Map), plus `/tf` (`map → odom`).
**Expected output:** a stable, low-jitter pose estimate that does not drift when the robot is stationary.
**Testing method:**
```bash
ros2 topic hz /amcl_pose
ros2 run tf2_ros tf2_echo map base_footprint
```
Drive the robot to several known physical landmarks and compare the reported pose against ground truth (tape measure / marked floor positions).
**Success criteria:** pose error at marked landmarks within a few centimeters for a well-tuned 2D/3D localizer in an indoor space of this scale **[PROPOSED IMPLEMENTATION target — validate empirically, see Part 5 metrics]**; no runaway covariance growth while stationary.
**Common errors:** AMCL requires a 2D `LaserScan`-equivalent input — this is exactly why Phase 10's radar→`/scan` conversion matters if AMCL (rather than RTAB-Map) is the chosen localizer.
**Troubleshooting:** if localization "pops" or jumps, check for TF timestamp issues (Phase 7) or a radar/camera clock mismatch (Part 4) before retuning localizer parameters.

### Phase 13 — Mapping
**Objective:** Produce the final, clean map(s) used for autonomous navigation: a 2D occupancy grid for Nav2's costmaps, and optionally a 3D map/point cloud for inspection.
**Required hardware:** full sensor suite, a representative traverse of the whole operating area.
**Required ROS 2 packages:** `slam_toolbox` (for a pure 2D occupancy-grid workflow) and/or `rtabmap_launch` (for the combined 2D+3D workflow already configured in this repo).
**Commands:**
```bash
ros2 launch ros2_vesc_drv slam_only_test.launch.py   # repo's existing slam_toolbox online_async wrapper
ros2 run nav2_map_server map_saver_cli -f ~/maps/sabby_robby_map
```
`slam_toolbox/launch/online_async_launch.py` is the real launch file this repo already wraps (confirmed on disk at `/opt/ros/jazzy/share/slam_toolbox/launch/`, alongside `online_sync_launch.py`, `localization_launch.py`, `offline_launch.py`, `merge_maps_kinematic_launch.py`). **[VERIFIED]**
**Relevant topics:** `/map` (`nav_msgs/OccupancyGrid`), `/slam_toolbox/graph_visualization`, `/scan`.
**Expected output:** a saved `.pgm`/`.yaml` map pair covering the full target operating area, free of large unmapped gaps or "doubled" walls from drift.
**Testing method:** visually audit the map against the real floor plan; drive the same loop twice and confirm the second pass doesn't produce visible double walls (would indicate uncorrected drift/failed loop closure).
**Success criteria:** map covers 100% of intended navigable area at the configured `resolution: 0.05` (already set in `real_mapper_params_online_async.yaml`) with no unexplained gaps; occupied cells correspond to real obstacles, not sensor noise (radar clutter already filtered per Phase 10).
**Common errors:** mapping complete-looking areas that are in fact only covered from one angle (common radar/camera FOV blind-spot combination — radar is narrow-FOV per `radar.xacro`'s 90° config, and depth cameras have limited range); false "walls" from radar multipath baked permanently into the static map.
**Troubleshooting:** re-traverse any area with suspiciously sparse or noisy coverage from a second angle before finalizing/saving the map.

### Phase 14 — Nav2
**Objective:** Bring up the full Nav2 stack against the saved map for autonomous path planning and execution.
**Required hardware:** full robot, saved map (Phase 13), working localization (Phase 12).
**Required ROS 2 packages:** `nav2_bringup` and its dependencies (`nav2_amcl`, `nav2_planner`, `nav2_controller`, `nav2_bt_navigator`, `nav2_costmap_2d`, `nav2_lifecycle_manager`, `nav2_behaviors`, `nav2_smac_planner`/`nav2_mppi_controller` — all confirmed installed on this machine).
**Commands:**
```bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=False \
  map:=/path/to/sabby_robby_map.yaml \
  params_file:=/path/to/nav2_params.yaml \
  autostart:=True
```
`nav2_bringup/launch/bringup_launch.py` is confirmed both on GitHub (`ros-navigation/navigation2`, `nav2_bringup/launch/bringup_launch.py`) and on disk at `/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py` on this machine, and is the standard way to launch map_server + AMCL + the full navigation stack together via `use_sim_time`/`map`/`params_file`/`autostart` arguments. **[VERIFIED]**
**Relevant topics:** `/goal_pose` (in), `/plan`, `/local_plan`, `/cmd_vel` (out), `/global_costmap/costmap`, `/local_costmap/costmap`, `/bt_navigator/transition_event` (lifecycle state).
**Expected output:** Nav2's lifecycle nodes all reach the `active` state; costmaps populate from the map + live sensor data; RViz's Nav2 panel lets a `2D Goal Pose` be sent and executed.
**Testing method:**
```bash
ros2 run nav2_lifecycle_manager lifecycle_manager  # or check via lifecycle introspection
ros2 lifecycle list /controller_server
ros2 lifecycle get /controller_server
ros2 topic echo /global_costmap/costmap --once
```
Send a short in-sight goal first via RViz's "2D Goal Pose" tool, then a longer multi-corridor goal.
**Success criteria:** all lifecycle-managed Nav2 nodes (`controller_server`, `planner_server`, `bt_navigator`, `behavior_server`, costmaps) reach `active`; a short goal is reached without manual intervention. **[VERIFIED node role / lifecycle pattern from nav2_bringup documentation & source]**
**Common errors:** costmaps staying empty because the configured obstacle-layer source topics don't match the real `/scan` or point-cloud topics from Phases 10–11; TF timeouts if Phase 7's tree has latency/jitter.
**Troubleshooting:**
```bash
ros2 topic info /scan -v
ros2 run tf2_ros tf2_echo map base_footprint
```
confirm the exact topic names in `nav2_params.yaml`'s costmap `plugins`/`observation_sources` match the real sensor-processing-pipeline outputs from Phase 10/11, not generic tutorial topic names.

### Phase 15 — Obstacle avoidance
**Objective:** Confirm Nav2's local planner reacts to live obstacles not present in the static map.
**Required hardware:** full robot running Nav2 (Phase 14); movable obstacles (boxes, chairs).
**Required ROS 2 packages:** `nav2_controller` (DWB/MPPI/regulated pure pursuit — all installed), `nav2_costmap_2d`.
**Commands:**
```bash
ros2 topic echo /local_costmap/costmap_updates
```
Place an obstacle mid-path after a goal is sent; observe the local costmap inflate around it and the planner replan.
**Relevant topics:** `/local_costmap/costmap`, `/local_costmap/costmap_updates`, `/cmd_vel`.
**Expected output:** a visible "dent" in the planned path around the live obstacle; `/cmd_vel` commands that steer around rather than through it.
**Testing method:** place obstacles at varying distances from the planned path and measure the robot's closest approach distance (minimum obstacle clearance — see Part 5 metrics) across repeated trials.
**Success criteria:** zero collisions across repeated trials; minimum clearance stays above the configured costmap inflation radius.
**Common errors:** obstacles only detected by one sensor's blind spot (e.g., too close for the camera's minimum depth range, or outside radar's narrow FOV) — resulting in late or missed detections; costmap update rate too slow relative to robot speed for the obstacle to register in time.
**Troubleshooting:** slow the robot's max velocity during initial testing; verify both camera and radar obstacle-layer sources are actually populating the local costmap (`ros2 topic hz` on each observation source) rather than assuming the costmap config is correct from the YAML alone.

### Phase 16 — Dynamic obstacle detection
**Objective:** Distinguish moving obstacles (people, carts) from static map features, ideally using the radar's Doppler/velocity-capable raw/track data rather than the flattened `/scan`.
**Required hardware:** full robot; a person or moving cart as test obstacle.
**Required ROS 2 packages:** `sick_scan_xd` (`/cloud_radar_track` already provides a tracked-object stream), potentially a custom node to classify track velocity, or `nav2_collision_monitor` (installed) for a lower-level always-on safety layer independent of the full navigation stack.
**Commands:**
```bash
ros2 topic echo /cloud_radar_track
ros2 launch nav2_collision_monitor collision_monitor_node.launch.py   # verify exact arg names against the installed package before relying on this
```
**Relevant topics:** `/cloud_radar_track`, `/radar`, costmap "dynamic obstacle" layers if implemented.
**Expected output:** moving targets reported with a distinguishable velocity component (if the SICK track output exposes it) vs. zero-velocity static clutter.
**Testing method:** walk across the radar's FOV at a known speed and compare reported track velocity (if exposed in the message) against a stopwatch/measured-speed estimate; simultaneously watch the OAK-D RGB stream to visually correlate.
**Success criteria:** the dynamic-obstacle pipeline flags the walking person distinctly from the static map, with a detection latency low enough for the robot's speed and the local planner's replanning rate (**[PROPOSED IMPLEMENTATION — exact latency budget depends on robot top speed and should be derived, not assumed]**).
**Common errors:** radar's narrow 90°-equivalent FOV (as modeled in sim, and realistically similar in hardware) means a person approaching from the side is invisible to radar until well within range; camera-based dynamic detection has the inverse problem in low light.
**Troubleshooting:** cross-validate any radar-only "dynamic obstacle" claim against the camera feed before trusting it operationally — this is the core justification for keeping both sensors live during Phase 16/17 rather than relying on radar tracks alone.

### Phase 17 — Point A → Point B autonomous navigation
**Objective:** End-to-end autonomous traverse between two named waypoints with no manual intervention.
**Required hardware:** full robot, full stack (Phases 1–16) running.
**Required ROS 2 packages:** `nav2_bringup`, `nav2_simple_commander` (installed — a convenient Python API for sending goals programmatically).
**Commands:**
```bash
ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}" --once
# or, for a reusable script, use nav2_simple_commander's NavigateToPose API (Python)
```
**Relevant topics:** `/goal_pose`, `/navigate_to_pose/_action/*` (the `bt_navigator`'s `NavigateToPose` action), `/plan`, `/cmd_vel`, `/tf`.
**Expected output:** the robot autonomously drives from its current pose to the goal, avoiding both mapped and live obstacles, and reports action success.
**Testing method:** repeat the same A→B traverse N times (N ≥ 10 recommended for a statistically meaningful success rate per Part 5), varying start conditions slightly each time (small pose offset, a person occasionally crossing the path).
**Success criteria:** success rate, time-to-goal, and path-length-vs-optimal all tracked per Part 5's navigation metrics; zero collisions.
**Common errors:** goal poses specified in the wrong frame (`map` vs `odom`); the robot "succeeding" by Nav2's own accounting while actually stopping short due to a conservative goal tolerance.
**Troubleshooting:** log the actual action result/feedback (`ros2 action list`, `ros2 action info /navigate_to_pose`) rather than trusting `/cmd_vel` going to zero as a proxy for "arrived."

### Phase 18 — Real-world testing
**Objective:** Stress-test the system outside the clean benchtop conditions of Phases 1–17: varying lighting, more people, longer runtimes, realistic clutter.
**Required hardware:** full robot, representative deployment environment (not just the development corridor/room).
**Required ROS 2 packages:** same as Phase 17, plus `ros2 bag` for full-session logging.
**Commands:**
```bash
ros2 bag record -a -o field_test_$(date +%Y%m%d_%H%M)
```
Recording **all** topics (`-a` / `--all`) during field tests, per Jazzy's `ros2 bag record` capability, preserves everything needed for later root-cause analysis of any failure, including the Jazzy-added ability to also capture service calls with `--all` if relevant. **[VERIFIED — Jazzy release notes/documentation on `ros2 bag record -a` and service-recording support]**
**Relevant topics:** all — this phase is about system-level behavior, not a single topic.
**Expected output:** a library of field-test bags spanning different times of day, lighting, and foot traffic.
**Testing method:** run the Phase 17 A→B task repeatedly across multiple days/lighting conditions; deliberately include edge cases from Part 5's failure-mode list (glass doors, direct sunlight glare on camera, crowded hallway).
**Success criteria:** success rate and failure modes are now characterized against real variability, not just the clean lab condition — feeds directly into Part 5.
**Common errors:** treating a lab-only success rate as representative of field performance; not bagging enough context (TF, diagnostics) to debug a field failure after the fact.
**Troubleshooting:** if a field failure can't be explained from the bag, that's itself a finding — expand what's bagged (diagnostics, `/rosout`) before the next run.

### Phase 19 — Evaluation
**Objective:** Turn the Phase 18 field data into the quantitative metrics defined in Part 5 (SLAM, localization, navigation, fusion-configuration comparison).
**Required hardware:** none — offline analysis of recorded bags.
**Required ROS 2 packages:** `ros2 bag` (playback), `evo` (a well-known third-party Python trajectory-evaluation tool for ATE/RPE — **not a ROS package, pip-installed**; its inclusion here is **[RESEARCH-BASED]**, not independently re-verified against its own docs in this session), or custom scripts against bagged `/tf`/`/odom`/ground-truth data.
**Commands:**
```bash
ros2 bag play field_test_20261006_1200
ros2 bag info field_test_20261006_1200
```
**Relevant topics:** all topics recorded in Phase 18, replayed for analysis.
**Expected output:** per-run tables of ATE/RPE, localization RMSE, navigation success rate, path efficiency, etc. (see Part 5).
**Testing method:** aggregate across all Phase 18 runs into the experiment matrix proposed in Part 5 (8 sensor configurations).
**Success criteria:** every metric in Part 5 has at least one measured value from real data, not just a target/aspiration.
**Common errors:** comparing runs across different environments/days as if they were controlled trials — control for environment when comparing sensor configurations.
**Troubleshooting:** if a metric can't be computed from the bagged data (e.g., no ground-truth trajectory was ever recorded), that's a Phase 18 bagging gap to fix before the next test campaign, not something to approximate after the fact.

### Phase 20 — Thesis documentation
**Objective:** Produce the written record of the system, its evaluation, and its limitations, suitable for a thesis/report.
**Required hardware:** none.
**Required ROS 2 packages:** none (documentation phase), though `ros2 doctor`/`ros2 pkg list`/`rqt_graph` outputs are useful appendix artifacts.
**Commands:**
```bash
ros2 doctor --report > system_report.txt
rqt_graph   # export the live computation graph as a figure
```
**Relevant topics:** n/a.
**Expected output:** a complete written thesis chapter set covering architecture (Part 0/1), methodology (Phases 1–17), field results (Phase 18–19), and a candid limitations section (Part 3's Gazebo-radar gap and Part 5's failure-mode table are natural source material for this).
**Testing method:** have the written claims cross-checked against the actual bagged data and source code, exactly as Part 0 of this document was built — not against memory of how the system "should" behave.
**Success criteria:** every quantitative claim in the thesis traces to a specific logged run or measurement.
**Common errors:** describing the *intended* architecture (e.g., "radar and camera are fused via EKF") when the actual shipped pipeline is different (e.g., fusion happens inside RTAB-Map's graph, not a dedicated EKF, per Part 0's findings) — the kind of mismatch Phase 1 was designed to prevent from the start.
**Troubleshooting:** keep a running "known limitations" appendix (e.g., the `radar.xacro` LiDAR-as-radar simulation gap, the dead `robot_assembly`-referencing EKF launch) updated throughout, rather than reconstructing it from memory at the end.

---

## Part 2 — Verified ROS 2 CLI Command Reference

All commands below are standard ROS 2 CLI syntax, confirmed either by direct installation/inspection on this Jazzy machine or against official docs/search results in this session.

### Topics
```bash
ros2 topic list                       # [VERIFIED] list all active topics
ros2 topic list -t                    # include message types
ros2 topic echo /odom                 # [VERIFIED] print messages live
ros2 topic echo /odom --once          # single message
ros2 topic hz /oak/rgb/image_rect     # [VERIFIED] measure publish rate
ros2 topic bw /cloud_radar_rawtarget  # measure bandwidth
ros2 topic info /scan -v              # [VERIFIED] publishers/subscribers + QoS, verbose
ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped "{...}" --once   # [VERIFIED] publish a one-shot message
```

### Nodes
```bash
ros2 node list                        # [VERIFIED]
ros2 node info /rtabmap               # [VERIFIED] subscriptions, publications, services, actions for a node
```

### TF
```bash
ros2 run tf2_tools view_frames        # [VERIFIED] 5s listen window -> frames.pdf (no .py suffix on current Jazzy docs)
ros2 run tf2_ros tf2_echo base_link radar       # [VERIFIED] print a specific transform live
ros2 run tf2_ros tf2_monitor                    # check overall TF tree health/rates
```

### Bags
```bash
ros2 bag record -a -o my_bag                    # [VERIFIED] record all topics
ros2 bag record /odom /scan /tf -o my_bag       # record selected topics
ros2 bag play my_bag                            # [VERIFIED]
ros2 bag play my_bag --rate 0.5 --loop          # slow/loop playback
ros2 bag info my_bag                            # [VERIFIED] summary: topics, counts, duration
ros2 bag play my_bag --publish-service-requests # [VERIFIED, Jazzy-added capability per release notes]
```

### Lifecycle / Nav2 introspection
```bash
ros2 lifecycle list /controller_server          # [VERIFIED pattern — Nav2 nodes are standard lifecycle nodes]
ros2 lifecycle get /controller_server
ros2 action list
ros2 action info /navigate_to_pose
```

### Launch — Nav2 (`nav2_bringup`, confirmed present on disk at `/opt/ros/jazzy/share/nav2_bringup/launch/`)
```bash
ros2 launch nav2_bringup bringup_launch.py map:=<map.yaml> params_file:=<nav2_params.yaml> use_sim_time:=False autostart:=True   # [VERIFIED]
ros2 launch nav2_bringup navigation_launch.py                 # [VERIFIED] navigation-only (no map_server/AMCL), for use when localization is already running
ros2 launch nav2_bringup slam_launch.py                        # [VERIFIED]
ros2 launch nav2_bringup localization_launch.py map:=<map.yaml>  # [VERIFIED]
ros2 launch nav2_bringup rviz_launch.py                         # [VERIFIED]
ros2 launch nav2_bringup tb3_simulation_launch.py               # [VERIFIED] all-in-one Gazebo+Nav2 dev launch (TurtleBot3-specific, useful as a reference template only)
```

### Launch — RTAB-Map (`rtabmap_launch`, confirmed present on disk at `/opt/ros/jazzy/share/rtabmap_launch/launch/`)
```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
  rgb_topic:=/oak/rgb/image_rect depth_topic:=/oak/stereo/image_raw \
  camera_info_topic:=/oak/rgb/camera_info frame_id:=base_footprint \
  approx_sync:=true rtabmap_args:="--delete_db_on_start"      # [VERIFIED]
```

### Launch — SLAM Toolbox (`slam_toolbox`, confirmed present on disk)
```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=<params.yaml>   # [VERIFIED] — already used by this repo's slam_only_test.launch.py
```

### Launch — OAK-D (`depthai_ros_driver`, confirmed present on disk)
```bash
ros2 launch depthai_ros_driver camera.launch.py                # [VERIFIED]
ros2 launch depthai_ros_driver rgbd_pcl.launch.py               # [VERIFIED]
ros2 launch depthai_ros_driver camera_as_part_of_a_robot.launch.py  # [VERIFIED]
```

### Checking odometry, localization quality, and costmap state
```bash
ros2 topic hz /odom                                    # odom publish rate/jitter
ros2 run tf2_ros tf2_echo odom base_footprint           # odom-frame pose, live
ros2 topic hz /amcl_pose                                # localization update rate
ros2 topic echo /amcl_pose --once                       # pose + covariance snapshot
ros2 topic echo /global_costmap/costmap --once          # raw costmap state
ros2 topic hz /local_costmap/costmap_updates            # costmap update liveness
```
In RViz2, the standard way to inspect these visually is: add `Odometry` display on `/odom`, `PoseWithCovariance`/`PoseArray` for AMCL's pose and particle cloud, and `Map`/`Costmap` displays (via `nav2_rviz_plugins`, confirmed installed) for `/global_costmap/costmap` and `/local_costmap/costmap`. **[VERIFIED pattern, standard Nav2/RViz workflow]**

---

## Part 3 — Gazebo Simulation Feasibility & Sim-to-Real Strategy

### Gazebo version pairing
ROS 2 Jazzy's recommended simulator is **Gazebo Sim "Harmonic"** (the new Gazebo, formerly "Ignition"), not classic Gazebo. **[VERIFIED — ROS 2 Jazzy install docs / gazebosim.org pairing, and independently confirmed by this workstation's installed packages: `ros-jazzy-gz-sim-vendor`, `ros-jazzy-ros-gz-bridge`, etc., and by `sabby_robby_gazebo.xacro`'s use of `gz-sim-diff-drive-system` plugin names rather than classic `libgazebo_ros_diff_drive`]**

### Per-sensor simulation feasibility

**Wheel encoders / differential drive:** Well supported. Gazebo Harmonic's `gz::sim::systems::DiffDrive` plugin (already used in `sabby_robby_gazebo.xacro`) and the `gz_ros2_control` plugin provide physically-grounded wheel velocity/position feedback, including configurable wheel slip via friction (`mu1`/`mu2`, already set per-wheel in this repo's xacro — note the rear wheels are set to `mu1=mu2=0.1`, much lower friction than the front `1.0`, presumably modeling a steering/caster wheel). **[VERIFIED]** What cannot be fully captured: real-world encoder quantization noise, VESC-specific ERPM measurement noise, and non-idealized wheel slip on varied real surfaces (carpet transitions, debris) — these are approximated, not reproduced. **[INFERENCE]**

**IMU:** Feasible but with known plugin friction in this specific ROS2 Jazzy/Gazebo Harmonic combination — multiple users report `gz_ros2_control`/Gazebo IMU sensor plugin integration issues ("Library does not export any plugins" / missing `IgnitionPluginHook` symbol errors) when trying to combine IMU sensing with `gz_ros2_control`, as opposed to using Gazebo's native IMU sensor + `ros_gz_bridge` directly. **[RESEARCH-BASED — GitHub issue reports, not a primary spec document]** What cannot be simulated well: real IMU bias drift characteristics, temperature-dependent drift, and vibration-coupled noise from the actual chassis/motors, which are highly hardware-specific. **[INFERENCE]**

**Camera (OAK-D RGB-D):** RGB rendering and depth-from-stereo (or even an idealized perfect depth sensor plugin) are both available in Gazebo Sim via its camera/depth-camera sensor plugins and `ros_gz_image`/`ros_gz_bridge` (confirmed installed on this machine). **[VERIFIED package presence; general camera/depth-camera plugin support is a long-standing, well-documented Gazebo Sim feature — RESEARCH-BASED for the specific feature claim]** What cannot be simulated accurately: OAK-D's specific active-stereo failure modes (texture-dependent depth holes, IR interference in sunlight, rolling-shutter artifacts), real lens distortion/vignetting, auto-exposure behavior under real lighting transitions, and realistic motion blur. **[INFERENCE]**

**Radar (SICK RMS2000, FMCW):** This is the clearest weak point, and this project's own files demonstrate it concretely. **Gazebo Sim/Harmonic does not ship an official, physically modeled FMCW radar sensor plugin** (no Doppler-velocity channel, no per-material radar cross-section, no native multipath model) as part of its core sensor set. **[RESEARCH-BASED — no official Gazebo radar sensor plugin was found in official Gazebo Sim documentation during this research; absence of evidence is reported as such per the research instructions, not asserted as a certainty]** The most credible third-party effort found is **RadaRays** — a ray-tracing-based rotating FMCW radar simulation plugin for Gazebo, with an original implementation (`uos/radarays_gazebo_plugins`) and an independent "ROS 2 Jazzy / Gazebo Harmonic continuation" fork (`sotomotocross/radarays_gazebo_plugins`), published alongside a peer-reviewed paper ("RadaRays: Real-Time Simulation of Rotating FMCW Radar for Mobile Robotics via Hardware-Accelerated Ray Tracing," IEEE RA-L, 2025). **[RESEARCH-BASED — these are real GitHub repositories and a real paper, found via search, but their production-readiness/maturity was not independently verified beyond their own repo descriptions in this session]** Crucially, **this exact gap is already visible inside the Sabby Robby workspace itself**: `sabby_robby/urdf/radar.xacro` implements the simulated "rms2000" as a `<sensor type="gpu_lidar">` — i.e., the project's own simulation substitutes a ray-cast LiDAR for the radar because no native FMCW radar sensor was available in the toolchain being used. **[VERIFIED — direct file evidence]** What cannot be simulated even by RadaRays-class plugins without significant extra work: real RF multipath through specific real-world materials, radar clutter statistics specific to the RMS2000's actual signal processing/tracking firmware, and SICK-sensor-specific false-detection behavior.

### What generally cannot be accurately simulated (cross-cutting)
- Real sensor noise *characteristics* (as opposed to generic injected Gaussian noise) — real depth-camera noise, real radar clutter, and real encoder quantization each have distinct, hardware-specific statistics that generic simulated noise models only approximate. **[INFERENCE]**
- Radar multipath and material-dependent radar cross-section (glass, foliage-like clutter, highly specular metal) — not modeled by the LiDAR-substitute currently in this repo, and only partially modeled even by research-grade ray-tracing radar plugins. **[INFERENCE, building on verified RadaRays description]**
- Real-world lighting variation (sun glare through windows, flicker from certain artificial lighting, shadows moving through the day) — camera rendering in simulation uses a fixed, idealized lighting model unless deliberately randomized, and even then does not reproduce sensor-specific glare/blooming behavior. **[INFERENCE]**
- DepthAI-specific depth-estimation failure modes (textureless-surface dropouts, IR saturation in bright sunlight) will not appear in a simulated "perfect" depth sensor unless explicitly modeled. **[INFERENCE]**

### Proposed sim-to-real transfer strategy **[PROPOSED IMPLEMENTATION]**
1. Use simulation (current `sabby_robby_gazebo.xacro`/`radar.xacro` setup) for what it is good at: validating TF tree correctness, Nav2 behavior-tree logic, costmap configuration, and gross navigation-stack integration bugs — all before ever touching the physical radar/camera.
2. Treat the simulated "radar" (currently a relabeled LiDAR) explicitly as a **LiDAR-equivalent placeholder**, not a radar surrogate, in any analysis — do not draw conclusions about real radar robustness (multipath, dynamic-obstacle Doppler sensing) from this simulation; that must come from Phases 5/16's real-radar bench tests.
3. If radar simulation realism becomes important before hardware is available, evaluate the `sotomotocross/radarays_gazebo_plugins` Jazzy/Harmonic fork as a research-grade upgrade over the current LiDAR substitute, with the explicit caveat that it has not been independently validated here and is a third-party research artifact, not an official Gazebo or SICK product.
4. For the camera, close the gap by deliberately injecting degraded-condition test cases in simulation (randomized lighting, textureless-wall test rooms) *and* dedicating real bench time (Phase 6/18) specifically to the camera failure modes simulation cannot reproduce (glare, IR interference, texturelessness) rather than assuming simulated success generalizes.
5. For wheel odometry, replace the current `mock_components/GenericSystem` `ros2_control` hardware interface (Part 0 finding) with `gz_ros2_control`'s physics-driven interface before using simulated odometry results to tune real EKF/localization parameters, since a mock interface likely reports idealized, noise-free wheel state.
6. Always validate final navigation parameters (costmap inflation, controller tuning) on hardware (Phase 18) before trusting simulation-tuned values, given every sensor gap listed above compounds in a full navigation loop.

---

## Part 4 — Real Robot Deployment & Networking

### DDS discovery & `ROS_DOMAIN_ID`
ROS 2 nodes discover each other via the underlying DDS middleware's discovery protocol, which by default uses UDP multicast on the local network segment; `ROS_DOMAIN_ID` partitions this discovery so that nodes with different domain IDs do not see each other even on the same physical network — this is the standard mechanism for isolating the robot's ROS graph from other ROS systems on a shared Wi-Fi/lab network. **[RESEARCH-BASED — this is standard, extremely well-established ROS 2/DDS behavior; the specific docs.ros.org page could not be fetched directly in this session due to an access-denied/bot-protection page, but the content is corroborated by the search-result summaries and is consistent with long-standing, stable ROS 2 documentation]** **Gap:** the exact valid numeric range (historically 0–232 with some sub-ranges reserved) was not independently re-confirmed against the live Jazzy doc page in this session due to the fetch being blocked; treat the exact boundary numbers as something to re-confirm on `docs.ros.org` directly rather than from this note alone.

**Recommendation [PROPOSED IMPLEMENTATION]:** set a single, consistent non-default `ROS_DOMAIN_ID` (e.g., export it in both the onboard computer's and the development laptop's shell profiles) exclusively for Sabby Robby, to avoid cross-talk with any other robots/ROS systems on the same lab Wi-Fi.

### Wi-Fi vs Ethernet
- The SICK RMS2000 itself is an Ethernet device (confirmed default IP `192.168.0.1`, port 2112/2111 per SICK docs) — it must be wired, typically into a switch or directly into the onboard computer's second NIC, not over Wi-Fi. **[VERIFIED]**
- Wi-Fi is appropriate for the laptop↔robot ROS 2 graph link (teleop override, RViz visualization, `rqt` tools) but is considerably more exposed to multicast-discovery packet loss, latency spikes, and bandwidth contention than Ethernet — especially relevant for the bandwidth-heavy camera/point-cloud topics discussed below. **[INFERENCE, standard networking reasoning]**

**Recommendation [PROPOSED IMPLEMENTATION]:** Ethernet for radar↔onboard-computer (mandatory, per SICK's interface); Ethernet preferred for onboard-computer↔robot internal links if any; Wi-Fi acceptable only for the laptop's supervisory/visualization connection, with heavy topics (raw camera/point clouds) *not* streamed continuously over that link (see bandwidth section).

### Typical robot-computer vs. development-laptop split **[PROPOSED IMPLEMENTATION]**
- **Onboard computer (robot):** VESC drivers, `diff_drive_bridge`, `odometry_estimator`, `sick_scan_xd` radar driver, `depthai_ros_driver` camera driver, `robot_state_publisher`, the full SLAM/localization/Nav2 stack (`rtabmap_launch`/`slam_toolbox`, `nav2_bringup`), and `ros2 bag record` during field tests. Running the full perception+navigation stack onboard avoids round-tripping high-bandwidth sensor data over Wi-Fi to a remote machine before it can be used for control.
- **Development laptop:** `rviz2` for visualization, `rqt`/`rqt_graph`/`rqt_image_view` for debugging, teleop override tools, and offline `ros2 bag play`/evaluation (Phase 19) work. The laptop subscribes to lower-bandwidth summary/visualization topics rather than, e.g., full-rate raw point clouds, wherever possible.

### SICK RMS2000 network configuration needs
Default IP `192.168.0.1`, subnet mask `255.255.255.0`; configuration via a web UI at `http://192.168.0.1/#/configuration/ethernet` or via SICK's SOPAS ET tooling; SOPAS/CoLa protocol uses port 2111 (CoLa A/ASCII) with another port commonly used for CoLa B/binary telegrams (the exact RMS2000-specific binary port should be cross-checked directly against the RMS2000 manual rather than assumed — Part 1 Phase 4 already flags a potential port/protocol mismatch in this repo's own `custom_radar.launch`). **[VERIFIED defaults/web-UI path; port/protocol detail flagged as needing a direct manual cross-check]**

### Firewall considerations
DDS discovery relies on UDP multicast traffic between participants; a host firewall (e.g., `ufw` on the onboard Ubuntu computer) that blocks UDP multicast or the DDS discovery/data port ranges will silently prevent nodes on different machines from discovering each other, even though nodes on the same machine still work — this is a very common "it works until I try it across two computers" symptom. **[RESEARCH-BASED — standard, widely-documented ROS 2 networking troubleshooting pattern]**

**Recommendation [PROPOSED IMPLEMENTATION]:** either disable the onboard computer's firewall on the trusted robot-local network segment, or explicitly allow UDP multicast and the DDS ports in use (exact ports depend on the configured RMW implementation — Fast DDS vs Cyclone DDS — and should be checked via that implementation's own docs rather than guessed).

### Time synchronization
Sensor fusion (Phase 11) and SLAM depend on consistent message timestamps across radar, camera, and odometry; if the onboard computer and radar/camera firmware clocks drift relative to each other, `approx_sync`-based fusion (already used in `rtab_mapping.launch.py`) will degrade or silently drop messages outside its matching tolerance. **[INFERENCE, grounded in the repo's own `approx_sync:='true'` usage]**

**Recommendation [PROPOSED IMPLEMENTATION]:** run an NTP/chrony client on the onboard computer synced to a stable reference (even just the development laptop acting as a local time server, or an external NTP source when available), and verify timestamp consistency directly (`ros2 topic echo <topic> --field header.stamp`) rather than assuming it is correct.

### Bandwidth considerations
Streaming raw RGB + depth images, radar point clouds, and any additional 3D point-cloud topics (`rgbd_pcl.launch.py`'s `/oak/points`) simultaneously is bandwidth-intensive; the repo's own OAK-D config already reduces load somewhat by using rectified images at 720p/20fps rather than full raw streams, and by disabling some depth-postprocessing filters (`i_enable_decimation_filter: false`, `i_enable_temporal_filter: false` — note these could be *enabled* to reduce downstream data rate at some depth-quality cost). **[VERIFIED config values; INFERENCE on bandwidth implication]**

**Recommendation [PROPOSED IMPLEMENTATION]:** keep raw high-bandwidth topics (full point clouds, raw images) on the onboard computer's internal processing loop only; publish only compressed/low-rate/visualization-downsampled versions (e.g., `image_transport`'s compressed image transport, or a downsampled point cloud) over the Wi-Fi link to the development laptop.

### QoS settings for sensor topics
ROS 2 defines a small set of QoS policies relevant here — **reliability** (`RELIABLE` vs `BEST_EFFORT`) and **durability** (`VOLATILE` vs `TRANSIENT_LOCAL`) are the two most consequential for sensor streaming. High-rate sensor data (camera images, point clouds, radar clouds) is conventionally published with a "sensor data" QoS profile using **best-effort** reliability (prioritizing latest data over guaranteed delivery of every frame) and **volatile** durability (no need to persist to late-joining subscribers), whereas lower-rate, high-value data (maps, saved poses) more commonly uses reliable/transient-local so a late subscriber still receives the last message. The repo's own `rtab_mapping.launch.py` explicitly sets `qos:'1'` "to match DepthAI SensorData QoS," which is a direct acknowledgment of exactly this consideration — mismatched reliability/durability between a publisher and subscriber in ROS 2 DDS causes silent non-delivery rather than a loud error. **[RESEARCH-BASED for the general QoS-profile convention — the specific docs.ros.org QoS page could not be fetched directly in this session (access-denied/bot-protection page) though the content matches well-established, stable ROS 2 QoS documentation; VERIFIED for the repo's own `qos:'1'` usage from direct file inspection]**

**Recommendation [PROPOSED IMPLEMENTATION]:** explicitly match QoS (especially reliability) between `depthai_ros_driver`'s publishers, `sick_scan_xd`'s publishers, and every subscriber (RTAB-Map, Nav2 costmap plugins, any custom fusion node) rather than relying on each package's own defaults happening to agree — verify with `ros2 topic info <topic> -v`, which prints each publisher/subscriber's actual QoS profile.

---

## Part 5 — Testing/Evaluation Metrics & Failure-Mode Handling

### SLAM evaluation metrics **[PROPOSED IMPLEMENTATION, grounded in standard SLAM-evaluation literature — RESEARCH-BASED for the underlying ATE/RPE concepts]**
- **Absolute Trajectory Error (ATE):** RMSE between the estimated and ground-truth trajectory after alignment — the standard whole-trajectory drift metric in SLAM evaluation literature.
- **Relative Pose Error (RPE):** error over fixed-length sub-segments of the trajectory, capturing local drift rate rather than global offset.
- **Orientation error:** yaw (and roll/pitch, if 3D-relevant) RMSE, tracked separately from position error since rotational drift compounds differently.
- **Map quality:** qualitative wall-straightness/double-wall audit (Phase 13), plus occupancy-grid coverage percentage of the known floor plan.
- **Drift rate:** meters of ATE growth per meter traveled (or per minute), useful for comparing sensor configurations independent of run length.
- **Loop-closure success rate:** fraction of physically-returned-to locations where the SLAM backend actually registers and corrects a loop closure.
- **CPU/memory usage:** sampled via `top`/`htop` or `ros2 topic hz` combined with system monitoring during each SLAM run, since RTAB-Map's incremental memory mode (already enabled, `Mem/IncrementalMemory: "true"`) grows memory with map size.

### Localization evaluation metrics
- **RMSE** of estimated pose vs. ground-truth/marked landmark positions (Phase 12's landmark test).
- **Drift while stationary:** covariance/pose change over a multi-minute stationary period.
- **Robustness:** recovery behavior after a deliberate large pose disturbance (e.g., manually picking up and moving the robot a known distance — the classic "kidnapped robot" stress test) — time-to-reconverge and final error.

### Navigation evaluation metrics
- **Success rate:** goals reached without collision or manual intervention, across ≥10 repeated trials (Phase 17).
- **Travel time** and **path length vs. optimal (shortest feasible) path** — a path-length ratio close to 1.0 indicates efficient planning.
- **Minimum obstacle distance** achieved during each run (Phase 15).
- **Collision count** (target: zero).
- **Goal error:** final pose error vs. commanded goal pose.
- **Recovery-behavior frequency:** how often Nav2's recovery behaviors (spin, backup, wait) trigger per run — a high frequency indicates a tuning or sensing problem even if the goal is eventually reached.

### Sensor-fusion experiment matrix **[PROPOSED IMPLEMENTATION]**
Run the identical Phase 17 A→B navigation task (and, separately, the Phase 9/11 mapping task) under each of the following 8 sensor configurations, holding the environment and path constant, and record the full metric set above for each:

| # | Configuration | Primary purpose of this condition |
|---|---|---|
| 1 | Camera only | Baseline visual SLAM/nav performance; exposes textureless-corridor weakness |
| 2 | Radar only | Baseline radar-only perception; exposes narrow-FOV / sparse-point weakness |
| 3 | Encoder only (dead reckoning) | Pure drift-accumulation baseline, no exteroceptive correction |
| 4 | Camera + Encoder | Typical RGB-D SLAM baseline (current repo default when radar fusion is disabled) |
| 5 | Camera + IMU + Encoder | Adds inertial correction to the camera+encoder baseline |
| 6 | Radar + Encoder | Radar-based obstacle/localization aiding without camera |
| 7 | Radar + Camera | The repo's current `rtab_mapping.launch.py` architecture, minus encoder odometry input |
| 8 | Radar + Camera + Encoder + IMU | Full fusion — the intended production configuration |

This matrix directly tests whether radar fusion (configs 6–8) measurably improves on camera-only (configs 1, 4, 5) performance, particularly in the textureless-corridor and glass/metal failure modes below — the specific claim the project's own `rtabmap_params.yaml` comments already assume ("supplements camera depth for walls near-parallel to travel") but which has not yet been empirically demonstrated with a controlled A/B comparison.

### Failure-mode handling

| Failure scenario | Likely symptom | Mitigation / graceful-degradation strategy |
|---|---|---|
| Camera fails | RTAB-Map loses visual features entirely; mapping/localization relies only on radar+odom (if fused) or halts | **[PROPOSED]** Design the fusion/localization node to detect stale `/oak/...` topics (watchdog on `ros2 topic hz`-equivalent liveness) and fall back to radar+odom-only operation with a reduced-confidence/lower-speed navigation mode rather than hard-failing |
| Radar fails | Loss of `/cloud_radar_rawtarget`; reduced obstacle coverage, especially for glass/low-texture obstacles camera also struggles with | **[PROPOSED]** Fall back to camera+encoder navigation with more conservative (larger) costmap inflation to compensate for reduced sensing redundancy |
| Wheel encoder slips | `/odom` reports motion the robot didn't make (e.g., stuck on an obstacle, wheel spin) | **[PROPOSED]** Cross-check wheel-reported velocity against visual/radar-derived ego-motion (if available) or IMU acceleration integration; large disagreement flags a slip event for the controller to respond to (reduce speed, replan) |
| Wheel encoder fails entirely | No `/odom`; EKF/localization loses its primary proprioceptive input | **[PROPOSED]** Fall back to visual or radar-only odometry (RTAB-Map's own `visual_odometry` mode, currently disabled per `rtab_mapping.launch.py`, could be enabled as the fallback path) at reduced trust/speed |
| Lighting changes | Camera exposure/auto-white-balance transients cause momentary feature loss or depth artifacts | **[PROPOSED]** Rely on radar/odom to bridge short transients; avoid weighting the localizer heavily on camera features during rapid lighting change (e.g., passing a window) |
| Camera becomes blinded (direct sun/IR glare) | Large invalid-depth regions, washed-out RGB, possible false "obstacle-free" readings in the glare direction | **[PROPOSED]** Treat an abrupt large increase in invalid-depth-pixel fraction as a camera-health flag and down-weight/ignore camera data for navigation decisions until it clears, relying on radar in that direction |
| Radar has false detections (clutter) | Phantom obstacles in `/cloud_radar_rawtarget`, potentially triggering unnecessary stops/replans | **[PROPOSED]** Prefer the sensor's own tracked output (`/cloud_radar_track`) which already applies internal filtering, and/or require camera corroboration before a radar-only detection triggers a hard stop |
| Radar has multipath reflections | Phantom targets at ranges inconsistent with the real scene geometry (reflected-path length) | **[PROPOSED]** Filter detections geometrically inconsistent with the known static map (a detection "behind" a mapped wall is almost certainly multipath); flag persistent static multipath ghosts during mapping (Phase 13) so they aren't baked into the saved map |
| Dynamic obstacles appear | Local costmap must update faster than static-map assumptions allow | Covered by Phase 15/16 — rely on Nav2's local costmap + radar track velocity where available for early detection and replanning |
| Textureless corridor | Camera-based visual odometry/loop closure starves for features; this is a documented RGB-D SLAM weak point | **[PROPOSED]** This is exactly the scenario the radar point-cloud fusion (already wired into `rtab_mapping.launch.py`'s `subscribe_scan_cloud`) is meant to cover — radar's wall-range measurement doesn't depend on visual texture |
| Large open room | Radar's limited range/FOV and camera's limited depth range both under-constrain the pose estimate (few nearby features in any modality) | **[PROPOSED]** Rely more heavily on wheel odometry (+IMU) for short-term consistency in open areas; seek out any available landmarks (doorways, furniture) at the room's edges for loop closure before crossing the open span |
| Glass encountered | Radar may pass through or weakly reflect off glass depending on angle/coating; camera depth (active stereo/IR) typically fails on glass (transparent/specular) entirely | **[PROPOSED]** Neither sensor is reliable here — this is a genuine blind-spot combination worth flagging explicitly in the thesis (Phase 20) rather than assuming fusion solves it; consider conservative costmap padding in known glass-door areas |
| Metal surfaces encountered | Radar returns are typically very strong/specular off flat metal (can cause saturation or multipath per above); camera depth usually fine unless highly reflective/mirror-like | **[PROPOSED]** Favor camera depth over radar range for metal obstacles at close range if the two disagree significantly |
| People encountered | Dynamic, non-rigid, variably radar-reflective targets; both camera and radar can detect but with different latency/FOV characteristics | Covered by Phase 16 — cross-validate radar track detections against camera RGB where possible before high-confidence automated response |
| Network connection lost | Supervisory laptop loses visualization/teleop-override link; onboard autonomy should be unaffected since the full stack runs onboard (per Part 4's recommended split) | **[PROPOSED]** Design the onboard stack to not depend on the laptop connection for any safety-critical function (e.g., collision avoidance should never require a laptop-side node); laptop loss should only remove visualization/manual-override capability |
| Sensor timestamps incorrect | `approx_sync`-based fusion (RTAB-Map) silently drops or badly misaligns messages | Covered by Part 4's time-sync recommendation — verify `header.stamp` consistency directly rather than assuming NTP/chrony is working |
| TF calibration wrong | Systematic offset between sensors' reported data and the robot's actual geometry — e.g., radar reports an obstacle at the wrong bearing relative to the camera's view of the same obstacle | Covered by Phase 7/8 — this is exactly why those phases insist on hand-measuring extrinsics (e.g., the radar's 0.436 rad tilt in `radar.xacro`) rather than trusting an uninspected xacro value |

### Gaps (explicitly unresolved by this research pass)
- The exact valid numeric range for `ROS_DOMAIN_ID` and the precise default DDS discovery/data port ranges for the specific RMW implementation this project uses (Fast DDS vs Cyclone DDS) were not independently re-confirmed against a live `docs.ros.org` page in this session — the two direct `WebFetch` attempts to `docs.ros.org` Jazzy pages were blocked by the site's bot-protection ("Anubis") page rather than returning content. Re-confirm directly on `docs.ros.org` or via `ros2 doctor --report` on the actual deployed machines.
- The RMS2000's exact binary (CoLa B) port number and whether the existing `config/custom_radar.launch`'s `port:=2112` + `use_binary_protocol:=false` combination is actually self-consistent per the official SICK RMS2000 manual was not independently confirmed against the full manual PDF in this session (only index/summary pages were retrieved) — flagged in Phase 4 as something to re-verify directly against the manual or SICK Support before relying on it operationally.
- RadaRays' production readiness/fidelity relative to a real SICK RMS2000 was not independently validated — only its own repository descriptions and associated paper abstract were reviewed, not a hands-on evaluation.
- No numeric accuracy specification for the RMS2000 (range/angle accuracy) or the OAK-D's depth accuracy curve was independently pulled from their respective full datasheets in this session; Phase 5/6/8's "success criteria" numbers are therefore marked as proposed bench targets, not vendor-published specifications, and should be checked against the actual datasheets before being used as pass/fail gates.

---

## Sources

- [navigation2/nav2_bringup/launch/bringup_launch.py — GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/launch/bringup_launch.py)
- [navigation2/nav2_bringup/launch/navigation_launch.py — GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/launch/navigation_launch.py)
- [navigation2/nav2_bringup/launch/tb3_simulation_launch.py — GitHub](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/launch/tb3_simulation_launch.py)
- [nav2_bringup — ROS Package Index](https://index.ros.org/p/nav2_bringup/)
- [rtabmap_launch — ROS Package Index](https://index.ros.org/p/rtabmap_launch/)
- [introlab/rtabmap_ros — GitHub](https://github.com/introlab/rtabmap_ros)
- [pointcloud_to_laserscan (jazzy branch) — GitHub, ros-perception](https://github.com/ros-perception/pointcloud_to_laserscan/tree/jazzy/)
- [pointcloud_to_laserscan — ROS Package Index](https://index.ros.org/p/pointcloud_to_laserscan/)
- [Gazebo Installation / ROS pairing — gazebosim.org](https://gazebosim.org/docs/latest/ros_installation/)
- [gz_ros2_control — ROS2 Control Jazzy docs](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
- [How to use imu plugin with ros2 control — gz_ros2_control GitHub Issue #374](https://github.com/ros-controls/gz_ros2_control/issues/374)
- [RadaRays (Jazzy/Harmonic continuation) — sotomotocross/radarays_gazebo_plugins, GitHub](https://github.com/sotomotocross/radarays_gazebo_plugins)
- [RadaRays (original) — uos/radarays_gazebo_plugins, GitHub](https://github.com/uos/radarays_gazebo_plugins)
- [RadaRays: Real-Time Simulation of Rotating FMCW Radar for Mobile Robotics via Hardware-Accelerated Ray Tracing — arXiv](https://arxiv.org/html/2310.03505v2)
- [Telegram Listing RMS2000 — SICK technical information PDF](https://www.sick.com/media/docs/9/89/289/telegram_listing_rms2000_radar_sensor_en_im0110289.pdf)
- [SICK RMS2000 Operating Instructions — ManualsLib](https://www.manualslib.com/manual/3466156/Sick-Rms2000.html)
- [README — sick_scan_xd: Jazzy documentation — docs.ros.org](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html)
- [SICKAG/sick_scan_xd — GitHub](https://github.com/SICKAG/sick_scan_xd/tree/develop)
- [Record and Play Back Data Using ROS 2 Bag (Jazzy) — automaticaddison.com](https://automaticaddison.com/record-and-play-back-data-using-ros-2-bag-ros-2-jazzy/)
- [Debugging tf2 problems / Introducing tf2 — ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html)
- Direct inspection of the local `~/vesc_ws` source tree and `/opt/ros/jazzy/share/*` installed packages (this session, `Read`/`Bash` tool output) — the primary source for all Part 0 claims and the Sabby-Robby-specific details woven through Parts 1, 3, 4, and 5.

*Note on source access limitations: two direct `WebFetch` attempts to `docs.ros.org` Jazzy pages (DDS Domain ID, QoS settings) were blocked by that site's "Anubis" bot-protection page rather than returning content. Those topics are covered here via `WebSearch` result summaries corroborating long-standing, stable ROS 2 documentation, with the gap noted explicitly rather than silently papered over.*
