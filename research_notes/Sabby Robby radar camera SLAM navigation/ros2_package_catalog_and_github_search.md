# ROS 2 (Jazzy) Package Catalog + GitHub Search: Radar+Camera+Encoder+IMU Sensor Fusion Navigation Stack

Scope note: This researcher covered two things — (1) a verified catalog of real ROS 2 packages across 14 categories, and (2) a GitHub/Discourse search for real-world radar+camera fusion implementations for SLAM/Nav2. All claims are labeled VERIFIED (confirmed via ROS Index, GitHub repo pages, or official docs), RESEARCH-BASED (from search-result summaries not independently cross-checked against primary source text), or INFERENCE (my own reasoning from cited facts). Dates/version numbers reflect what ROS Index and GitHub showed at the time of this research (October 2026).

---

## Category 1: SICK radar driver (sick_scan_xd)

### Takeaway
`sick_scan_xd` (SICKAG/sick_scan_xd) is the real, actively maintained, official SICK ROS 2 driver, and it explicitly supports the RMS1000/RMS2000 radar family in addition to SICK LiDARs. Jazzy is confirmed supported with recent (2026) releases.

### Cited Findings
- Official repo: https://github.com/SICKAG/sick_scan_xd — described as "ROS 2 Driver and tools for SICK LiDAR and RADAR devices," maintained on behalf of SICK AG — [GitHub search summary](https://github.com/SICKAG/sick_scan_xd)
- Explicitly supports RADAR devices **RMS1000 and RMS2000** — confirmed via ROS docs search results — [docs.ros.org Jazzy README](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html), [Changelog](https://docs.ros.org/en/latest-available/changelogs/sick_scan_xd/changelog.html)
- ROS Index shows releases for **Humble (v3.9.0, 2026-02-12), Jazzy (v3.9.0, 2026-05-27), Kilted, Lyrical, Rolling** — VERIFIED via [index.ros.org/p/sick_scan_xd](https://index.ros.org/p/sick_scan_xd/)
- Jazzy release 3.9.0 changelog item: "Support for multiScan165" and "Listen-only mode support for multiScan and picoScan" — [index.ros.org](https://index.ros.org/p/sick_scan_xd/)
- Iron-era changelog (3.6.0, 2024-10-23) notes "support for RMS2xxx LIDoutputstate telegrams" — [docs.ros.org Iron changelog](https://docs.ros.org/en/iron/p/sick_scan_xd/standard_docs/CHANGELOG.html)
- A `/launch` directory exists in the repo (launch files present), though exact filenames weren't retrievable from the GitHub HTML in this session — [GitHub repo](https://github.com/SICKAG/sick_scan_xd)
- Older project `SICKAG/sick_scan` (ROS 1 only, now superseded) still exists as a separate, legacy repo — [github.com/SickAG/Sick_scan](https://github.com/SickAG/Sick_scan)

### Inferences
- Because the project is officially namespaced under the SICKAG GitHub organization with frequent 2026 releases across all current ROS 2 distros including Jazzy, this is clearly the correct, currently-maintained package to use for a SICK RMS2000 radar — not a community fork.
- Installation is almost certainly via apt (`ros-jazzy-sick-scan-xd` pattern, consistent with other ROS Index-released packages) or source build via rosdep + colcon, matching standard ROS 2 package conventions, though the exact apt binary name was not directly confirmed in this session (see Gaps).

### Gaps
- Exact apt package name (e.g., `ros-jazzy-sick-scan-xd`) was not directly confirmed — index.ros.org pages generally imply binary release availability but the GitHub README text with the literal `sudo apt install` command wasn't retrieved.
- Specific example launch file names/paths for RMS2000 (e.g., `sick_rms_2xxx.launch.py`) were not confirmed — GitHub's HTML-rendered repo page didn't expose file tree contents to WebFetch. A `colcon`/local clone-and-`ls launch/` check is recommended before relying on a specific filename.
- Exact list of topics/parameters published by the radar driver (e.g., point cloud topic name, Doppler velocity fields) was not retrieved from the README text itself in this session.

---

## Category 2: Camera driver for Luxonis OAK-D (depthai_ros_driver / depthai-ros)

### Takeaway
`luxonis/depthai-ros` is the real, official, actively maintained ROS 2 driver repo for OAK-D cameras, with confirmed Jazzy support (v3.4.0) and very recent commit activity (2026-08-19).

### Cited Findings
- Official repo: https://github.com/luxonis/depthai-ros — contains packages `depthai_ros_driver`, `depthai_bridge`, `depthai_examples`, `depthai_ros_msgs`, `depthai_filters`, `depthai_descriptions`; MIT licensed — [GitHub repo](https://github.com/luxonis/depthai-ros)
- ROS Index confirms releases for **Humble, Jazzy, Kilted, Lyrical, Rolling (all v3.4.0)**, plus older Foxy (2.7.1), Iron (2.10.5), and a ROS1 Noetic release (2.11.2) — VERIFIED via [index.ros.org/p/depthai_ros_driver](https://index.ros.org/p/depthai_ros_driver/)
- Most recent development-branch update shown: **2026-08-19** — [index.ros.org](https://index.ros.org/p/depthai_ros_driver/)
- Official documentation lives at https://docs.luxonis.com/software-v3/depthai/ros/ (referenced directly from the README) — [GitHub repo](https://github.com/luxonis/depthai-ros)
- Repo activity: 360 stars, 262 forks, 198 open issues, 352 commits on `develop` branch — RESEARCH-BASED, [GitHub repo](https://github.com/luxonis/depthai-ros)

### Inferences
- Given explicit Jazzy releases with a 2026 timestamp, this is unambiguously the correct, current package — no need to fall back to an older/community wrapper.
- The presence of `depthai_examples` as a dedicated package strongly implies example launch files exist, consistent with the category requirement, though exact filenames weren't retrieved.

### Gaps
- Exact example launch file names and the specific topics (e.g., `/oak/rgb/image_raw`, `/oak/stereo/depth`) and parameters (e.g., `camera.i_resolution`, `camera.i_fps`) were not retrieved verbatim in this session — recommend consulting docs.luxonis.com directly before configuring a launch file, since depthai_ros_driver's parameter surface is large (per-camera-node YAML config) and error-prone to guess.
- Key dependency list (depthai-core version pinning) not explicitly retrieved.

---

## Category 3: Visual SLAM for RGB-D (RTAB-Map / rtabmap_ros / rtabmap_launch)

### Takeaway
`introlab/rtabmap_ros` is the correct, official, very actively maintained package — confirmed Jazzy support, with a release as recent as 2026-10-02 (days before this research), and dedicated example packages (`rtabmap_examples`, `rtabmap_demos`).

### Cited Findings
- Official repo: https://github.com/introlab/rtabmap_ros (ROS 2 branch); core SLAM library at https://github.com/introlab/rtabmap — [GitHub repo](https://github.com/introlab/rtabmap_ros)
- ROS Index: released for **Humble, Jazzy, Kilted, Lyrical (all v0.23.13, RELEASED), Rolling (v0.23.13, unreleased), Galactic (0.20.20), Foxy (0.21.1), Iron (0.21.5)** — VERIFIED via [index.ros.org/p/rtabmap_ros](https://index.ros.org/p/rtabmap_ros/)
- Most recent update across distros: **2026-10-02** (rolling); maintainer listed as Mathieu Labbe; status "MAINTAINED" — [index.ros.org](https://index.ros.org/p/rtabmap_ros/)
- Binary install: `sudo apt install ros-$ROS_DISTRO-rtabmap-ros`; source build requires cloning both `rtabmap` (core) and `rtabmap_ros` and building with colcon with CMake flags for optional features (e.g. multi-RGBD camera support) — [GitHub repo README](https://github.com/introlab/rtabmap_ros)
- Minimum requirement stated as "ROS 2 Humble minimum" — [GitHub repo README](https://github.com/introlab/rtabmap_ros)
- Dedicated example packages confirmed: **`rtabmap_examples`** (sensor integration examples for stereo/RGB-D cameras and 3D LiDAR) and **`rtabmap_demos`** (full robot demonstrations) — [GitHub repo README](https://github.com/introlab/rtabmap_ros)
- Parameter reference: "every Rtabmap/*, Grid/*, Odom/* and other core parameter is listed in the RTAB-Map parameter reference" (on the rtabmap wiki) — [GitHub repo README](https://github.com/introlab/rtabmap_ros)
- Repo has ~1,897 commits on the ros2 branch — RESEARCH-BASED, [GitHub repo](https://github.com/introlab/rtabmap_ros)

### Inferences
- RTAB-Map is clearly the right choice for RGB-D visual SLAM on an OAK-D + Jazzy stack: it's the most mature, actively-released RGB-D SLAM package in the ROS 2 ecosystem by a wide margin, and its `rtabmap_examples` package likely contains an OAK-D-adjacent RGB-D launch template (depthai publishes a standard RGB-D topic set that rtabmap_ros's generic RGB-D launch args should accept) — INFERENCE, not directly confirmed.

### Gaps
- Did not retrieve the literal URL/path to a launch file inside `rtabmap_examples` (e.g., `rtabmap.launch.py`) — recommend browsing the repo's `rtabmap_examples/launch/` directory directly once cloned.
- No direct confirmation that an OAK-D-specific example exists (vs. a generic RGB-D camera example that would need re-targeting to depthai's topics).

---

## Category 4: Radar SLAM package(s) with real ROS 2 code

### Takeaway
Genuine ROS 2 radar SLAM code is extremely scarce. The only two credible ROS 2 radar-SLAM-adjacent repos found are **SensRad/vegvisir** (functional, small community project, requires a specific commercial radar) and a radar-only **odometry** (not full SLAM) package, **robotics-upo/4D-Radar-Odom**. The most cited and demonstrably working radar SLAM system in the literature, **4DRadarSLAM**, is ROS 1 only with no ROS 2 port. This is a genuine capability gap, not a search failure — report honestly rather than padding.

### Cited Findings
- **vegvisir** (https://github.com/SensRad/vegvisir): "a SLAM and Localization system for 3D LiDARs and 4D Imaging RADARs," with a dedicated ROS 2 node interface; C++ core with pybind11 Python bindings; 31 stars, 29 commits — RESEARCH-BASED, [GitHub repo](https://github.com/SensRad/vegvisir). Radar support requires external odometry and is built specifically around **Sensrad's Oden software and Hugin D1 radar** — i.e., it is tied to one commercial radar vendor's ecosystem, not generic. LiDAR path uses KISS-ICP odometry via ROS 2. Includes an animated GIF demo; README cites inspiration from the KISS-SLAM paper. No explicit "archived" flag found.
- **4DRadarSLAM** (https://github.com/zhuge2333/4DRadarSLAM): ROS 1 (Melodic/Noetic) only — "Ubuntu 64-bit 18.04 or 20.04. ROS Melodic or Noetic" — explicitly **not ROS 2**; 314 stars, GPL-3.0, tested on Oculii Eagle 4D imaging radar; has real documented results (5-dataset comparison, RE/ATE metrics, YouTube video, public rosbags), including operation through dense smoke where LiDAR SLAM failed — RESEARCH-BASED, [GitHub repo](https://github.com/zhuge2333/4DRadarSLAM). No ROS 2 port found in this search.
- **robotics-upo/4D-Radar-Odom** (https://github.com/robotics-upo/4D-Radar-Odom, also mirrored at pundirmr/4D-Radar-Odom): "open-source ROS2 Humble package for estimating 3D odometry using 4D radar and IMU data," explicitly targeting conditions where LiDAR/camera fail; 67 stars, 11 forks, 36 commits; depends on Eigen3, Ceres, PCL, OpenCV; built/tested against the **NTU4DRadLM** dataset — RESEARCH-BASED/VERIFIED via fetch, [GitHub repo](https://github.com/robotics-upo/4D-Radar-Odom). **This is odometry, not full SLAM** (no loop closure / mapping backend confirmed) and no Jazzy support was found (Humble-only, per README).
- Related research-only (no usable ROS code confirmed) front-runners in the radar-SLAM literature turned up by search but not verified as having ROS 2 implementations: RaNDT SLAM (arXiv 2408.11576), FD-SLAM (arXiv 2606.15491), "Radar SLAM: A Robust SLAM System for All Weather Conditions" (arXiv 2104.05347) — these are papers, not confirmed GitHub ROS packages — [arXiv links in search results].
- CFEAR radar odometry (https://github.com/dan11003/CFEAR_Radarodometry_code_public) is ROS 1 (Melodic+) — spinning FMCW 2D radar odometry with loop closure into a full SLAM system, but again no ROS 2 port confirmed — RESEARCH-BASED.

### Inferences
- There is no mature, officially-maintained, Jazzy-supported, full radar SLAM package in the ROS 2 ecosystem as of this research. Anyone building a radar SLAM capability for this stack would need to either (a) port a ROS 1 system like 4DRadarSLAM or CFEAR, (b) adopt vegvisir and accept its coupling to Sensrad hardware, or (c) use radar purely as an auxiliary/odometry-aiding sensor fused via `robot_localization` rather than attempting standalone radar SLAM — INFERENCE.
- Given the user's hardware is a SICK RMS2000 (not an Oculii, Sensrad, or TI mmWave radar), none of the found radar-SLAM/odometry repos target compatible hardware out of the box; all would need a custom radar-message adapter layer.

### Gaps
- Did not find any radar SLAM package released through ROS Index / rosdistro (i.e., installable via apt) for any ROS 2 distro — all three candidates found are GitHub-source-only community projects.
- Could not confirm whether vegvisir works with any radar other than Sensrad's Hugin D1 (i.e., whether it could be adapted to a SICK RMS2000's radar_msgs output) — would require reading its source for message-type assumptions.

---

## Category 5: robot_localization (EKF/UKF sensor fusion)

### Takeaway
`cra-ros-pkg/robot_localization` is the correct, canonical, actively-maintained ROS 2 EKF/UKF fusion package, with confirmed Jazzy support and a very recent (2026-07-16) feature release adding lifecycle-node support.

### Cited Findings
- Official repo: https://github.com/cra-ros-pkg/robot_localization — [GitHub repo](https://github.com/cra-ros-pkg/robot_localization)
- ROS Index releases: **Humble (v3.5.4, 2025-08-29), Jazzy (v3.8.3, 2026-03-20), Kilted (v3.9.4, 2026-03-20), Lyrical (v3.10.1, 2026-07-16), Rolling (v3.10.1, 2026-07-16)** — VERIFIED, [index.ros.org/p/robot_localization](https://index.ros.org/p/robot_localization/)
- Latest feature (v3.10.1, 2026-07-16): "Lifecycle Node Support for EKF and UKF nodes," plus bug fixes for negative-time crash prevention and improved transform handling — [index.ros.org](https://index.ros.org/p/robot_localization/)
- Provides `ekf_node` and `ukf_node` — standard naming confirmed by search context; exact topic/parameter list not independently re-verified from the README text in this session (widely documented elsewhere: `odometry/filtered`, `accel/filtered` outputs; `odom0`, `imu0`, etc. input parameters are the package's long-standing public API) — INFERENCE based on well-known package structure, not re-confirmed this session.

### Inferences
- This is unambiguously the right package for fusing wheel encoder odometry + IMU (+ optionally radar-derived velocity as a third "odom" input) — it is the de facto ROS 2 standard and has no credible competitor.

### Gaps
- Did not re-fetch the actual parameter YAML schema or launch file examples from the repo in this session — the full `ekf.yaml` parameter list (per-sensor `_config` 15-element boolean vectors, `two_d_mode`, `frequency`, etc.) should be pulled directly from the repo's `params/` directory before configuring the stack.

---

## Category 6: tf2 / TF tooling (tf2_ros, tf2_tools)

### Takeaway
`ros2/geometry2` is the official repo containing `tf2_ros`, `tf2_tools`, and related packages; `tf2_ros` has confirmed Jazzy release (v0.36.23) and is part of core ROS 2, so it ships with every distro install — effectively guaranteed to be present and maintained.

### Cited Findings
- Official repo: https://github.com/ros2/geometry2 — "A set of ROS packages for keeping track of coordinate transforms," BSD-3-Clause, contains `tf2`, `tf2_ros`, `tf2_py`, `tf2_tools`, `tf2_msgs`, `tf2_geometry_msgs`, `tf2_sensor_msgs`, `tf2_eigen`, `tf2_kdl`, `tf2_bullet` — [GitHub repo](https://github.com/ros2/geometry2)
- ROS Index for `tf2_ros`: **Humble (0.25.24), Jazzy (0.36.23), Kilted (0.41.10), Lyrical (0.45.10), Rolling** — all MAINTAINED/RELEASED — VERIFIED, [index.ros.org/p/tf2_ros](https://index.ros.org/p/tf2_ros/)
- Repo has 1,921 commits (rolling branch), 154 stars, 258 forks — RESEARCH-BASED, [GitHub repo](https://github.com/ros2/geometry2)

### Inferences
- Because `tf2_ros`/`tf2_tools` ship as part of the core ROS 2 distribution (installed with `ros-jazzy-desktop` or `ros-jazzy-ros-base`), this is effectively a non-issue for the stack — no separate install decision is needed beyond standard ROS 2 setup.

### Gaps
- None significant for this category; it is core, standard infrastructure.

---

## Category 7: Nav2 (navigation2) and standard plugin packages

### Takeaway
`ros-navigation/navigation2` (note: moved from the older `ros-planning` org) is the official, extremely actively maintained Nav2 stack, with Jazzy fully supported (v1.3.13, updated 2026-09-28, days before this research) and a large standard plugin ecosystem.

### Cited Findings
- Official repo: https://github.com/ros-navigation/navigation2 — [GitHub repo](https://github.com/ros-navigation/navigation2)
- ROS Index release history (selected): Foxy (0.4.7, 2025-12-03), Galactic (1.0.12), **Humble (1.1.20, 2026-06-03)**, Iron (1.2.10), **Jazzy (1.3.13, 2026-09-28)**, Kilted (1.4.2, 2026-01-27), Lyrical (1.5.2, 2026-10-02) — VERIFIED, [index.ros.org/p/navigation2](https://index.ros.org/p/navigation2/)
- Standard plugin packages confirmed present in the stack: planners `nav2_smac_planner`, `nav2_navfn_planner`, `nav2_theta_star_planner`; controllers `nav2_regulated_pure_pursuit_controller`, `nav2_dwb_controller`, `nav2_mppi_controller`, `nav2_graceful_controller`, `nav2_rotation_shim_controller`; `nav2_costmap_2d` with its plugin layers; `nav2_behavior_tree` + `nav2_bt_navigator` (with docking support); AMCL, map server, collision monitor, velocity smoother — RESEARCH-BASED (WebFetch summary of repo README/structure), [GitHub repo](https://github.com/ros-navigation/navigation2)
- `nav2_bringup` package contains the standard example launch configurations — [GitHub repo](https://github.com/ros-navigation/navigation2)
- Repo shows 3,692 commits, active CI across Humble/Jazzy/Lyrical (Jammy/Noble/Resolute Ubuntu matrix) — RESEARCH-BASED, [GitHub repo](https://github.com/ros-navigation/navigation2)
- Docs at https://docs.nav2.org; detailed costmap configuration guide at [docs.nav2.org/lyrical/.../costmap_2d](https://docs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/)

### Inferences
- Nav2 is unambiguously the correct navigation stack choice and is fully current for Jazzy.

### Gaps
- Did not individually verify Jazzy-specific version pins for every sub-plugin package (e.g., `nav2_mppi_controller` as a standalone ROS Index entry) — they are released in lockstep with `navigation2` per standard ROS 2 metapackage practice, so this is a low-risk inference rather than a verified fact for each sub-package.

---

## Category 8: PointCloud2 processing (pcl_ros, point_cloud_transport)

### Takeaway
Both `pcl_ros` (in `ros-perception/perception_pcl`) and `point_cloud_transport` are real, actively maintained, Jazzy-supported packages.

### Cited Findings
- `perception_pcl` repo: https://github.com/ros-perception/perception_pcl — contains `pcl_conversions`, `pcl_ros`, and the `perception_pcl` metapackage; 483 stars, 371 forks, 478 commits on ros2 branch — RESEARCH-BASED, [GitHub repo](https://github.com/ros-perception/perception_pcl)
- `pcl_ros` ROS Index releases: **Humble (2.4.5), Jazzy (2.6.5), Kilted (2.10.0), Lyrical (2.10.0), Rolling (2.10.0)**, status MAINTAINED/RELEASED — VERIFIED, [index.ros.org/p/pcl_ros](https://index.ros.org/p/pcl_ros/)
- `point_cloud_transport` repo exists separately; ROS Index releases: **Humble, Jazzy, Kilted, Lyrical, Rolling**, Jazzy version 4.0.9 updated **2026-06-26**, MAINTAINED/RELEASED — VERIFIED, [index.ros.org/p/point_cloud_transport](https://index.ros.org/p/point_cloud_transport/)

### Inferences
- Both packages are safe, current choices with no Jazzy-support risk.

### Gaps
- Did not pull the official `point_cloud_transport` GitHub org/URL explicitly (ros-perception org is the standard home for this package per ROS 2 convention, consistent with its sibling packages, but the exact repo URL string wasn't independently fetched this session).

---

## Category 9: LaserScan conversion utilities (depthimage_to_laserscan, pointcloud_to_laserscan)

### Takeaway
Both are real, official `ros-perception` packages with confirmed Jazzy support, and both expose documented, simple topic/parameter interfaces.

### Cited Findings
- `pointcloud_to_laserscan`: https://github.com/ros-perception/pointcloud_to_laserscan — ROS Index shows releases for **Humble, Jazzy (v2.0.2, 2024-09-11), Kilted, Lyrical, Rolling, Eloquent**, status MAINTAINED/RELEASED — VERIFIED, [index.ros.org/p/pointcloud_to_laserscan](https://index.ros.org/p/pointcloud_to_laserscan/)
  - `PointCloudToLaserScanNode`: subscribes `cloud_in` (PointCloud2), publishes `scan` (LaserScan); key parameters `min_height`, `max_height`, `angle_min`, `angle_max`, `range_min`, `range_max`, `target_frame` — VERIFIED via WebFetch of repo, [GitHub repo](https://github.com/ros-perception/pointcloud_to_laserscan)
  - `LaserScanToPointCloudNode`: subscribes `scan_in`, publishes `cloud`; parameters `queue_size`, `target_frame`, `transform_tolerance` — VERIFIED via WebFetch, [GitHub repo](https://github.com/ros-perception/pointcloud_to_laserscan)
- `depthimage_to_laserscan`: https://github.com/ros-perception/depthimage_to_laserscan — ROS Index shows a very long distro history (ROS1 Ardent through Noetic, and ROS2 Humble/Jazzy/Kilted/Lyrical/Rolling), Jazzy version 2.5.1, status MAINTAINED/RECOMMENDED — VERIFIED, [index.ros.org/p/depthimage_to_laserscan](https://index.ros.org/p/depthimage_to_laserscan/). Note: the last-update date reported (2024-01-08) is older than the other packages in this catalog, worth flagging as a slower-moving but still actively released package (not abandoned — it's simply a stable, low-churn utility, not "likely unmaintained/dead" by the 2-year-inactivity flag since it has a current Jazzy release).

### Inferences
- Both are low-risk, "set and forget" utility packages appropriate for generating a 2D LaserScan from the OAK-D depth image (for costmap-layer use) and/or from a 3D point cloud (useful if a 2D projection of the SICK radar's point cloud or RTAB-Map's registered cloud is needed for Nav2's obstacle layer).

### Gaps
- None significant.

---

## Category 10: Radar clustering/object-detection-from-point-cloud packages

### Takeaway
No dedicated, maintained **radar**-specific clustering package exists for ROS 2. The closest real artifacts are (a) the `radar_msgs` message package (defines `RadarReturn`/`RadarScan`/`RadarTrack`/`RadarTracks` but contains no processing code), and (b) generic LiDAR point-cloud clustering packages (e.g., `jkk-research/lidar_cluster_ros2`) that are not designed for radar data and would need adaptation. Report honestly: this is a gap, not a well-served category.

### Cited Findings
- `radar_msgs`: released across **Humble, Jazzy, Kilted, Lyrical, Rolling (ROS2) and Noetic/Melodic (ROS1)**; Apache-2.0; maintained by Steve Macenski; defines message types **RadarReturn, RadarScan, RadarTrack, RadarTracks** — no service definitions, launch files, or plugins (i.e., it is message definitions only, not a clustering algorithm) — VERIFIED via index.ros.org fetch, [index.ros.org/p/radar_msgs](https://index.ros.org/p/radar_msgs/)
- `jkk-research/lidar_cluster_ros2`: ROS 2 Humble (Jazzy not confirmed), 57 stars, 66 commits, implements DBSCAN (spatial/grid), DBscan-like "DBlane," and Euclidean clustering (spatial/grid, PCL-based); explicitly built for LiDAR (Formula Student racetrack context), not radar — RESEARCH-BASED/VERIFIED via fetch, [GitHub repo](https://github.com/jkk-research/lidar_cluster_ros2)
- `yzrobot/adaptive_clustering`: "Lightweight and Accurate Point Cloud Clustering" — a long-standing ROS1-era package (GPU variants exist); not confirmed as ROS 2 or radar-specific — RESEARCH-BASED, [GitHub repo](https://github.com/yzrobot/adaptive_clustering)
- The `polymathrobotics/radar_layer` package (see Category 7/Part 2 below) consumes **already-clustered/tracked** radar objects in `ObstacleArray` format (from the `navigation2_dynamic` package) — i.e., it assumes clustering/tracking has already happened upstream and does not itself perform clustering — VERIFIED via fetch, [GitHub repo](https://github.com/polymathrobotics/radar_layer)

### Inferences
- A SICK RMS2000 + ROS 2 stack that needs to turn raw radar returns into discrete obstacle clusters will almost certainly need custom code: either (a) adapt a generic LiDAR clustering algorithm (DBSCAN/Euclidean) to operate on the radar's PointCloud2 output, or (b) rely on the SICK radar's own on-sensor track output (if `sick_scan_xd` exposes `RadarTrack`/`RadarScan` messages directly, clustering may already happen on-device — this needs verification against the sick_scan_xd README/parameter docs, which this session did not fully retrieve).

### Gaps
- Did not confirm whether `sick_scan_xd` outputs raw `RadarReturn` point clouds, pre-clustered `RadarTrack`s, or both — this materially changes whether a separate clustering package is even needed. This is an important follow-up: read the sick_scan_xd README's radar-specific topic documentation directly.
- No maintained, radar-purpose-built clustering package was found; none should be assumed to exist.

---

## Category 11: Object tracking packages (multi-object tracking for ROS2)

### Takeaway
No actively, recently maintained, general-purpose multi-object-tracking ROS 2 package was found. The most-referenced candidate (`multi_object_tracking_lidar`) is explicitly flagged by ROS Index as last updated **2021-08-29** — likely stale by the task's 2-year-inactivity threshold — and its ROS 2 ports are informal community forks, not the canonical package.

### Cited Findings
- `multi_object_tracking_lidar` (original, by praveen-palanisamy): ROS Index entry exists; described by search results as "MAINTAINED as of the last update on 2021-08-29" — RESEARCH-BASED, [index.ros.org/p/multi_object_tracking_lidar](https://index.ros.org/p/multi_object_tracking_lidar/). **This is now 5+ years stale — flag as likely unmaintained/dead** per the task's explicit 2-year rule.
- `aldras/multiple_object_tracking_lidar_ros2`: a community ROS 2 **Foxy** port (ported 2022-05-20 per search summary) of the above, using PCL-based clustering + Kalman-filter-ensemble tracking — RESEARCH-BASED, [GitHub repo](https://github.com/aldras/multiple_object_tracking_lidar_ros2). Not an official/canonical package; Foxy-era, Jazzy support unconfirmed and unlikely without further porting work.
- `klintan/ros2_pcl_object_detection`: baseline 3D bounding-box detection/tracking from point clouds, explicitly based on the same praveen-palanisamy lineage — RESEARCH-BASED, [GitHub repo](https://github.com/klintan/ros2_pcl_object_detection). Maintenance status/last-commit date not confirmed.
- `AbdullahGM1/l2i_fusion_detection`: combines YOLOv11 detection with LiDAR point-cloud fusion for 3D object localization/tracking (camera+LiDAR, not radar) — RESEARCH-BASED, [GitHub repo](https://github.com/AbdullahGM1/l2i_fusion_detection). Recency/maintenance not independently verified.

### Inferences
- There is no credible, current, officially-maintained ROS 2 multi-object-tracking package comparable in maturity to Nav2 or robot_localization. Any tracking layer (e.g., associating radar detections frame-to-frame, or fusing camera+radar detections into tracked objects) will likely require custom implementation (e.g., a simple Kalman-filter/Hungarian-assignment tracker node) built on top of `radar_msgs`/`vision_msgs` rather than adopting an existing maintained package as-is.

### Gaps
- Did not find last-commit dates for `klintan/ros2_pcl_object_detection` or `l2i_fusion_detection` — these would need direct verification before any reuse decision; flagged here as open items for a follow-up check rather than assumed current.

---

## Category 12: YOLO object detection ROS 2 integration

### Takeaway
`mgonzs13/yolo_ros` is a real, actively maintained, explicitly Jazzy-supported YOLO wrapper (Ultralytics YOLOv8–v12) with CI build badges confirming Humble/Iron/Jazzy/Kilted/Lyrical support — this is the credible choice, in contrast to legacy `darknet_ros` (ROS1-era) forks.

### Cited Findings
- Repo: https://github.com/mgonzs13/yolo_ros — "Ultralytics YOLOv8, YOLOv9, YOLOv10, YOLOv11, YOLOv12 for ROS 2" — VERIFIED via WebFetch of README, build-status table explicitly lists **Humble, Iron, Jazzy, Kilted, Lyrical** on the `main` branch with passing CI and Docker images — [GitHub repo README](https://github.com/mgonzs13/yolo_ros)
- Dependencies: `libcurl4-openssl-dev`, `libssl-dev`; inference runs via **ONNX Runtime 1.20.0** (auto-downloaded by `yolo_onnxruntime_vendor` at configure time) — no Python/ultralytics runtime required; optional CUDA/TensorRT via `-DONNX_GPU=ON` — VERIFIED via WebFetch, [GitHub repo README](https://github.com/mgonzs13/yolo_ros)
- Install: standard colcon workspace — clone, `rosdep install`, `colcon build` — VERIFIED via WebFetch, [GitHub repo README](https://github.com/mgonzs13/yolo_ros)
- Topics (under default `yolo` namespace): `detections`, `tracking`, `detections_3d`, `debug_image`; key parameters: `model` (ONNX path), `threshold`, `image_topic`, `provider` — VERIFIED via WebFetch, [GitHub repo README](https://github.com/mgonzs13/yolo_ros)
- No explicit OAK-D-specific integration documented — it consumes a generic configurable `image_topic` (and optional `depth_image_topic` for 3D detections), so it should work with depthai_ros_driver's published RGB topic, but this compatibility was not demonstrated/confirmed with a worked example — VERIFIED (absence confirmed) via WebFetch, [GitHub repo README](https://github.com/mgonzs13/yolo_ros)
- Legacy alternatives confirmed as ROS1-era / not Jazzy-targeted: `leggedrobotics/darknet_ros` (ROS1 "YOLO ROS: Real-Time Object Detection for ROS") — RESEARCH-BASED, [GitHub repo](https://github.com/leggedrobotics/darknet_ros)
- `Ar-Ray-code/YOLOX-ROS` has a `jazzy` branch (YOLOX, not Ultralytics YOLO) as a secondary option — RESEARCH-BASED, [GitHub repo jazzy branch](https://github.com/Ar-Ray-code/YOLOX-ROS/blob/jazzy/yolox_ros_cpp/README.md)
- NVIDIA's `isaac_ros_yolov8` also appears in search results as Jazzy-documented, but is GPU/Jetson-oriented (Isaac ROS ecosystem) rather than a generic CPU-friendly wrapper — RESEARCH-BASED, not independently fetched this session, [nvidia-isaac-ros.github.io](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_object_detection/isaac_ros_yolov8/index.html)

### Inferences
- `yolo_ros` (mgonzs13) is the best-verified, currently-maintained, Jazzy-confirmed choice for this stack, and should integrate with depthai's published image topic via its `image_topic` parameter without code changes — INFERENCE (not demonstrated end-to-end in this research).

### Gaps
- Did not verify an actual depthai_ros_driver + yolo_ros worked example/tutorial combining the two — this combination appears technically plausible but unconfirmed as a documented, tested integration.

---

## Category 13: Camera-radar calibration tooling

### Takeaway
No standard/maintained ROS 2-native camera-radar calibration tool exists as a widely-adopted default. Two real, genuinely radar-capable joint calibration tools were found — `UniBwTAS/sensor_calib_tas` (ROS 1 + ROS 2 Jazzy, small/young project) and `tudelft-iv/multi_sensor_calibration` (ROS 1 only, older but well-cited, 556 stars, tied to an ICRA 2019 publication) — but neither is a mainstream, "batteries-included" package comparable to Nav2 or robot_localization. Report this as a genuine tooling gap.

### Cited Findings
- `UniBwTAS/sensor_calib_tas` (https://github.com/UniBwTAS/sensor_calib_tas): "An Extrinsic Sensor Calibration Framework for Precise Probabilistic Joint Calibration of Camera, LiDAR, and Radar using ROS" — builds for **both ROS 1 (Noetic/catkin) and ROS 2 (Jazzy/colcon)**; includes a dedicated "radar Doppler simulator" and a `radar_target_detection` package so the calibration target is genuinely radar-detectable, not camera/LiDAR-only; 12 stars, 13 commits; actively developed with a stated extension "for GNSS-based navigation systems (IROS 2026)" — VERIFIED via WebFetch, [GitHub repo](https://github.com/UniBwTAS/sensor_calib_tas). This is young/low-adoption (12 stars) — treat as promising but unproven at scale.
- `tudelft-iv/multi_sensor_calibration` (https://github.com/tudelft-iv/multi_sensor_calibration): ROS 1 only (Kinetic/Melodic, Ubuntu 16.04/18.04) — **not ROS 2**; 556 stars (much higher adoption); genuinely supports multiple simultaneous radars (range/RCS selection, multi-radar optimization modes); GPL license; associated with the peer-reviewed paper "An Extrinsic Calibration Tool for Lidar, Camera and Radar" (ICRA 2019, Domhof/Kooij/Gavrila, TU Delft) — VERIFIED via WebFetch, [GitHub repo](https://github.com/tudelft-iv/multi_sensor_calibration). Appears maintained-but-slow (30 open issues, no ROS 2 port found).
- A deep-learning targetless approach, "CLRNet: Targetless Extrinsic Calibration for Camera, Lidar and 4D Radar Using Deep Learning," appears in search results as a 2026 arXiv paper, but no confirmed public ROS-integrated code repo was found for it — [arXiv 2603.15767](https://arxiv.org/pdf/2603.15767) (paper only, GAP on code availability).
- Other results returned by search (hku-mars/joint-lidar-camera-calib, OpenCalib/JointCalib, unmannedlab/camera_imu_lidar_calibration) are **camera-LiDAR or camera-IMU-LiDAR only — no radar component** — RESEARCH-BASED, not radar-relevant, excluded from recommendation.

### Inferences
- For a SICK RMS2000 + OAK-D setup, `sensor_calib_tas` is the more promising starting point purely because it targets ROS 2/Jazzy directly, but given its very low star count/young age, its radar-detection-target design should be validated against the RMS2000's actual radar cross-section characteristics before relying on it; `multi_sensor_calibration`'s approach (and its ICRA 2019 paper's methodology) may still be worth reading as a reference even though the code itself is ROS 1-only and would need porting.

### Gaps
- Neither tool was tested or confirmed to work with SICK RMS2000 hardware specifically — both are research-group tools validated against different radar models.
- No confirmation of recent (2025-2026) commit activity for `tudelft-iv/multi_sensor_calibration` beyond "30 open issues" — recommend checking its actual last-commit date before deciding whether it's a live or dormant project.

---

## Category 14: Sensor synchronization tooling (message_filters)

### Takeaway
`message_filters` is a real, core, actively-maintained ROS 2 package (part of the `ros2/message_filters` repo) with confirmed Jazzy support and very recent (2026-09-04) release activity — the standard tool for synchronizing camera/radar/IMU/encoder topics by timestamp (via `ApproximateTimeSynchronizer`/`TimeSynchronizer`).

### Cited Findings
- ROS Index releases: **Humble (4.3.20), Jazzy (4.11.17), Kilted (7.1.11), Lyrical (7.4.2), Rolling (8.0.4)**, plus older Crystal/Eloquent entries; Jazzy last updated **2026-09-04**, status MAINTAINED/RELEASED — VERIFIED, [index.ros.org/p/message_filters](https://index.ros.org/p/message_filters/)

### Inferences
- `message_filters` is the clear, standard, low-risk choice for synchronizing the radar/camera/IMU/encoder streams (e.g., pairing OAK-D RGB frames with YOLO-ready timestamps, or aligning radar scans with camera frames before fusion) prior to any custom fusion node.

### Gaps
- Did not separately verify the exact GitHub org/repo URL (standard convention is `ros2/message_filters`, consistent with other core tf2/rclcpp-adjacent packages, but the literal repo URL string was inferred from package-family convention rather than independently fetched this session).

---

## Part 2: GitHub search for real radar+camera+SLAM/Nav2 implementations

### Takeaway
Across all ten specified search terms, genuinely matching, working "radar + camera" fusion-for-SLAM/Nav2 implementations are **essentially absent**. What does exist is almost entirely (a) radar-only odometry/SLAM research code (no camera), (b) camera+LiDAR fusion projects that don't involve radar at all, or (c) small/toy/student projects with simulated-only radar. This absence is a real and important finding, not a search failure — it should be reported as such to the research-gap analysis rather than padded with weak matches.

### Cited Findings

**Radar-only SLAM/odometry (real, working, but no camera):**
- `zhuge2333/4DRadarSLAM` — ROS 1, Oculii Eagle 4D radar, genuine documented 5-dataset benchmark with RE/ATE metrics, YouTube video, public rosbags, 314 stars, GPL-3.0 — [GitHub](https://github.com/zhuge2333/4DRadarSLAM). **Adaptation to SICK RMS2000+OAK-D**: Would require (1) a ROS1→ROS2 port, (2) a driver-level message adapter from SICK's radar output to whatever point format 4DRadarSLAM expects (it's built around Oculii's proprietary point format), and (3) no camera component exists to reuse at all — the camera/visual half of a radar+camera stack would be fully from-scratch. **Reusable**: the scan-matching/loop-closure algorithmic approach (GICP + Intensity Scan Context) as a design reference. **From scratch**: ROS 2 port, SICK radar adapter, entire camera pipeline, fusion layer.
- `robotics-upo/4D-Radar-Odom` (ROS 2 Humble, real working odometry-only code, 4D radar+IMU, tested against NTU4DRadLM dataset, Eigen3/Ceres/PCL/OpenCV deps, 67 stars) — [GitHub](https://github.com/robotics-upo/4D-Radar-Odom). No camera integration; Jazzy support unconfirmed (Humble-targeted). **Adaptation**: closer to ROS 2-native than 4DRadarSLAM, so porting effort is lower, but it is odometry only (no mapping/loop closure) and still needs a SICK-RMS2000-to-expected-point-format adapter plus an entirely separate camera/visual pipeline built from scratch.
- `christopherdoer/rio` and `christopherdoer/rrxio` — EKF-based radar-inertial odometry, and RRxIO specifically combines **radar ego-velocity with Visual-Inertial or Thermal-Inertial Odometry in a single filter** — i.e., RRxIO is a genuine radar+visual fusion system, but ROS version/distro was not confirmed in this session (not independently fetched) — RESEARCH-BASED only, [GitHub rio](https://github.com/christopherdoer/rio), [GitHub rrxio](https://github.com/christopherdoer/rrxio). **This is the single most promising "radar+camera-adjacent" real research codebase found** and deserves a dedicated follow-up fetch/read before being ruled in or out — flagged as a Gap below since this session did not verify its ROS version, maintenance status, or license.
- `ethz-asl/rio` — graph-based sparse radar-inertial odometry (no camera) — RESEARCH-BASED, [GitHub](https://github.com/ethz-asl/rio).
- `dan11003/CFEAR_Radarodometry_code_public` — ROS 1 (Melodic+), spinning FMCW 2D radar odometry with loop closure into a full real-time SLAM system, Ceres-based — real working system with a genuine track record in radar-odometry literature, but no camera and no ROS 2 port — [GitHub](https://github.com/dan11003/CFEAR_Radarodometry_code_public).

**Radar+Nav2 (real, working, but no camera/SLAM):**
- `polymathrobotics/radar_layer` — a genuine, purpose-built **Nav2 costmap_2d plugin** that converts radar tracks (position, velocity, covariances, size) into costmap obstacles, via two methods (footprint stamping, 2D Gaussian); expects input in the `ObstacleArray` format from the companion `navigation2_dynamic` package; 28 stars, has a `/test` directory — [GitHub](https://github.com/polymathrobotics/radar_layer). **This is the single most directly reusable real artifact found for the user's stated hardware combination** — it is Nav2-native and radar-native, though it assumes upstream clustering/tracking has already produced `ObstacleArray` tracks (see Category 10's gap about whether sick_scan_xd outputs tracks or raw returns). **Reusable**: the costmap layer itself, if an `ObstacleArray` publisher is built from the SICK radar's output. **From scratch**: the clustering/tracking node that turns raw SICK radar returns into `ObstacleArray` tracks (Category 10/11 gap).

**Camera+radar simulated/toy (not production-ready):**
- `mneha05/astramap-ros2` — explicitly self-described by its own README as "a portfolio-scale SLAM front end, not a safety-certified autonomy stack"; radar is **simulated only** (synthetic detections; README tells users to convert real radar detections to its documented PointCloud2 fields if moving to real hardware); **no camera is used at all** (LiDAR+radar+wheel odometry only); 0 stars, 2 commits, ROS 2 Humble — [GitHub](https://github.com/mneha05/astramap-ros2). Confirmed via direct fetch as a genuine student/portfolio project, not a real-world deployment. **Not a meaningful match** for "radar+camera fusion" despite surfacing in multiple searches — flagged explicitly as a weak/non-match rather than presented as stronger than it is.

**Camera+LiDAR fusion (real ROS 2 code, but no radar — tangential, listed for completeness):**
- `AbdullahGM1/l2i_fusion_detection`, `AbdullahGM1/ros2_lidar_camera_fusion_with_detection`, `HexboxRC/scan_detection_fusion`, `mustafaslan0/cam2lidar_fusion` — all are real ROS 2 camera+LiDAR (not radar) fusion packages found repeatedly across multiple search terms — RESEARCH-BASED, [example](https://github.com/AbdullahGM1/l2i_fusion_detection). These confirm that camera+LiDAR fusion tooling is relatively mature in ROS 2, in sharp contrast to camera+radar, but they are not direct matches to the assigned radar+camera scope.
- `OrangeSodahub/CRLFnet` — "Realtime Camera-Radar-Lidar Fusion detection in ROS" — this is the one three-sensor (camera+radar+LiDAR) fusion project found, but it is explicitly **"in ROS simulation"** per its own description, and ROS1-vs-ROS2 / real-hardware-vs-simulation-only status was not independently verified in this session — RESEARCH-BASED only, [GitHub](https://github.com/OrangeSodahub/CRLFnet). Flagged as a Gap for follow-up rather than counted as a confirmed real-world match.

**FMCW radar simulation (not fusion, but relevant to the radar side):**
- `uos/radarays` and its continuation `sotomotocross/radarays_ros` — ray-tracing-based FMCW rotating radar **simulator**, with the latter explicitly built for **ROS 2 Jazzy** ("Rotating FMCW radar simulation based on ray tracing (ROS 2 Jazzy continuation, independent of uos/radarays_ros)") — [GitHub](https://github.com/sotomotocross/radarays_ros). This is a simulation tool (useful for testing a radar pipeline without hardware), not a fusion/SLAM system — RESEARCH-BASED.

**ROS Discourse / community discussion:**
- Found a general ROS 2 camera-LiDAR fusion package announcement on Open Robotics Discourse (Jan 2025) — confirms community interest in sensor fusion tooling releases but is LiDAR, not radar — [discourse.openrobotics.org](https://discourse.openrobotics.org/t/ros-2-camera-lidar-fusion-package-released/41550). No ROS Discourse thread specifically about SICK RMS2000 / radar+camera fusion attempts was found in this search — this absence is itself notable.
- A relevant 2026 academic publication, "ROS2-based real-time autonomous mapping and navigation: Integrating visual SLAM and sensor fusion" (ScienceDirect, April 2026), describes a tightly-coupled framework with monocular camera + 2D LiDAR + IMU + wheel encoders — **no radar** — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0263224126004045). Relevant as a sensor-fusion architecture reference, not a radar+camera match.

### Inferences
- The search strongly suggests that **no one has published a working, documented, ROS 2 radar+camera SLAM or Nav2-integrated system** matching the user's SICK RMS2000 + OAK-D combination (or any closely analogous hardware pairing). The closest real, reusable building blocks are: `sick_scan_xd` (radar driver) + `depthai-ros` (camera driver) + `rtabmap_ros` (visual SLAM, camera-only) + `robot_localization` (generic EKF fusion of odometry sources, sensor-agnostic) + `polymathrobotics/radar_layer` (Nav2 costmap plugin, if radar tracks are pre-clustered) — stitched together by custom integration code, rather than any single existing "radar+camera" project being adopted wholesale.
- `christopherdoer/rrxio` (radar + visual/thermal inertial odometry fusion) is the one system found that conceptually matches "radar+camera fusion" most closely at the algorithm level, but its ROS version and real-world maturity were not verified this session and must be checked before it's relied upon — see Gaps.

### Gaps
- `christopherdoer/rrxio` — ROS version, last-commit date, license, and whether it has a documented camera-hardware-agnostic interface were **not verified** in this session (time/tool-budget ran out before a dedicated fetch). This is the single highest-priority follow-up item for anyone continuing this research, since it is conceptually the closest match to "radar+camera fusion."
- `OrangeSodahub/CRLFnet` — real-hardware vs. simulation-only status, ROS version, and last-commit date not verified.
- No search was able to surface any project combining a **SICK** radar specifically with any camera for SLAM/navigation — searches for "sick radar ros2" essentially only return `sick_scan_xd` itself (the driver), not downstream fusion/SLAM projects built on it. This reinforces that the user's specific hardware combination has no known prior art to draw on; a custom integration is required.
- Given the researcher tool-call budget, deeper code-level inspection (e.g., actually reading source files to confirm "does it really work" beyond README claims) was not performed for any repository — all "real vs. stub" assessments above are based on README/repo-page content (commit counts, star counts, described demos/datasets), not on running the code.
