# Nav2 Architecture, Radar-Costmap Feasibility, and Planner/Controller Selection for "Sabby Robby"

Robot context: ROS 2 Jazzy, differential drive, indoor corridors, SICK RMS2000 FMCW radar, OAK-D RGB-D camera, wheel odometry, VESC-based motor control, modest onboard compute.

Labels used: **VERIFIED** (confirmed against a primary/official source), **RESEARCH-BASED** (confirmed via secondary/community sources, papers, or multiple consistent search results but not a primary spec page), **INFERENCE** (my reasoning from verified facts, not itself independently sourced), **PROPOSED IMPLEMENTATION** (a design recommendation for this project, not a documented fact).

---

## Part 1 — Full Nav2 pipeline architecture (ROS 2 Jazzy)

### Nav2 / Jazzy version pairing
- Nav2 has a distro-specific documentation branch for Jazzy at `https://docs.nav2.org/jazzy/...`, confirming an official Jazzy release line. — **VERIFIED** [Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- For Jazzy (and newer), Nav2 is installed via `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, and `ros-jazzy-nav2-minimal-tb*` packages; Jazzy also moved to the new "Gazebo" (Harmonic) simulator rather than Gazebo Classic, which changes the bring-up/sim packages but not the core Nav2 architecture. — **VERIFIED** [Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- Nav2's migration guide documents an "Iron → Jazzy" transition, including BehaviorTree.CPP being upgraded to 4.5+, and general stability improvements. — **VERIFIED** [Iron to Jazzy migration](https://docs.nav2.org/migration/Iron.html)
- There is a historical GitHub issue noting Nav2 Jazzy binaries lagged behind source availability at points in the Jazzy lifecycle (worth checking current `apt` package status at implementation time rather than assuming binaries are current). — **RESEARCH-BASED** [nav2 still not available on jazzy (binaries) #4519](https://github.com/ros-navigation/navigation2/issues/4519)
- Nav2 publishes distro-tagged API docs (`https://api.nav2.org/jazzy/...`, `https://api.nav2.org/msgs/jazzy/`), confirming Jazzy is a first-class supported target, not an afterthought. — **VERIFIED** [Nav2 Action APIs - Jazzy](https://api.nav2.org/jazzy/actions/), [Nav2 Message APIs - Jazzy](https://api.nav2.org/msgs/jazzy/)

### End-to-end pipeline, stage by stage

**1. Sensors / Drivers**
- SICK RMS2000 FMCW radar: driven by SICK's own `sick_scan_xd` driver, which officially lists RMS2000 as a supported device for "ROS 2 Linux" and "ROS 2 Windows" (checkmark in its compatibility table), and the Jazzy-specific package page exists at `docs.ros.org/en/jazzy/p/sick_scan_xd/`. — **VERIFIED** [sick_scan_xd GitHub](https://github.com/SICKAG/sick_scan_xd/tree/develop), [sick_scan_xd Jazzy docs](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html)
- For radar devices (RMS1000/RMS2000), `sick_scan_xd` can transmit "radar raw targets," "radar objects," or both, toggled via `transmit_raw_targets` / `transmit_objects` launch parameters; tracked "objects" are the default behavior. — **VERIFIED** (fetched README content) [sick_scan_xd README](https://raw.githubusercontent.com/SICKAG/sick_scan_xd/develop/README.md)
- Radar raw targets for RMS-series devices are carried in a `PointCloud2` message with fields `x, y, z, vrad, amplitude` (i.e., Cartesian position plus radial velocity and signal amplitude per point); tracked "objects" use a custom message (`SickScanRadarObjectArray` / `RadarObject.msg`). — **RESEARCH-BASED** (secondary synthesis of sick_scan_xd API source references, not a single primary doc page) [sick_scan_xd Jazzy package page](https://docs.ros.org/en/ros2_packages/jazzy/api/sick_scan_xd/)
- OAK-D: driven by Luxonis `depthai-ros` (not directly verified in this pass — flagged as a gap below), publishing RGB image, depth image, and camera_info; used as the RGB-D input to RTAB-Map.
- Wheel odometry: produced by the VESC-based drivetrain. ROS 2 VESC integration is available via community packages (e.g., `vesc_driver`, `vesc_ackermann`/diff-drive variants, `ros2_vesc_drv`), which read VESC ERPM/tachometer and publish wheel odometry and accept `cmd_vel`/`TwistStamped`. — **RESEARCH-BASED** [vesc_driver ROS index](https://index.ros.org/p/vesc_driver/), [ros2_vesc_drv README](https://github.com/vik378/ros2_vesc_drv/blob/master/README.md), [vaul-ulaval/vesc](https://github.com/vaul-ulaval/vesc/blob/main/README.md)

**2. Preprocessing / Sensor Fusion**
- `robot_localization` (package of nonlinear state-estimation nodes) is the standard ROS 2 sensor-fusion package; its EKF node (`ekf_node`, default name) fuses wheel odometry (and optionally IMU) and publishes the `odom → base_link` transform plus `odometry/filtered`. Installable on Jazzy via `apt install ros-jazzy-robot-localization`. — **VERIFIED** [Nav2 docs: Smoothing Odometry using Robot Localization (Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_robot_localization/), [robot_localization ROS index](https://index.ros.org/p/robot_localization/)
- Accepted inputs: `nav_msgs/Odometry`, `sensor_msgs/Imu`, `geometry_msgs/PoseWithCovarianceStamped`, `geometry_msgs/TwistWithCovarianceStamped`. — **VERIFIED** (per Nav2/robot_localization docs as surfaced in search; recommend confirming exact message list against `docs.ros.org` package README at implementation time)

**3. Localization**
- AMCL (`nav2_amcl`) is Nav2's official probabilistic localization module — Adaptive Monte Carlo Localization — which estimates robot pose on a known map using a 2D laser scanner (in Sabby Robby's case, this would need a 2D-scan-equivalent input; see Part 2 on whether radar or a camera-derived scan can serve this role). — **VERIFIED** [AMCL — Nav2 docs](https://docs.nav2.org/configuration/packages/configuring-amcl.html), [nav2_amcl ROS index](https://index.ros.org/p/nav2_amcl/)
- `bt_navigator` depends on localization being active before it will proceed past wait/localization BT nodes (e.g., operators typically set an initial pose via RViz "2D Pose Estimate," or use Nav2's auto-initialization behaviors). — **RESEARCH-BASED**

**4. SLAM / Mapping**
- RTAB-Map (`rtabmap_ros`) is a graph-based RGB-D/stereo/LiDAR SLAM package with ROS 2 Jazzy builds (`docs.ros.org/en/jazzy/p/rtabmap/`). It builds and maintains a 3D map and exports a 2D occupancy grid, point cloud, or OctoMap usable by Nav2. — **VERIFIED** [rtabmap Jazzy docs](https://docs.ros.org/en/jazzy/p/rtabmap/), [rtabmap_ros GitHub](https://github.com/introlab/rtabmap_ros)
- RTAB-Map ships a costmap-plugin variant resembling Nav2's voxel layer, and is commonly used to generate the obstacle/voxel/inflation layers feeding Nav2's costmap from RGB-D data. — **RESEARCH-BASED**
- OAK-D → RTAB-Map integration (RGB-D + onboard IMU) has working community reference implementations, though most published examples target ROS 2 Humble rather than Jazzy specifically — **confirm Jazzy build of the specific depthai-ros / OAK integration repo before committing**, since the primary example found pins Humble. — **RESEARCH-BASED**, Jazzy-specific gap flagged [RGBD_OakCamera_RTABMap](https://github.com/M2219/RGBD_OakCamera_RTABMap)

**5. Map → Nav2 core**
- `bt_navigator`: implements the `NavigateToPose` / `NavigateThroughPoses` (and related) task interfaces via a Behavior-Tree-based orchestration layer, giving flexible recovery and complex-behavior composition. — **VERIFIED** [nav2_bt_navigator ROS index](https://index.ros.org/p/nav2_bt_navigator/), [BT Navigator config guide](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/)
- `planner_server`: hosts global-planner plugins (NavFn, Smac variants, etc.) — see Part 3.
- `controller_server`: hosts local-controller/trajectory-planner plugins (DWB, RPP, MPPI, etc.) — see Part 3.
- `behavior_server` (recovery behaviors: spin, backup, wait, etc.) and `smoother_server` round out the standard Nav2 server set. — **RESEARCH-BASED** (standard Nav2 architecture, consistent across all docs surfaced)
- Costmaps: `nav2_costmap_2d` provides the plugin-based layered costmap (static, obstacle, voxel, range, inflation layers) feeding both the global and local costmaps used by `planner_server` and `controller_server` respectively — detailed in Part 2. — **VERIFIED** [Costmap 2D — Nav2 docs](https://docs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/)

**6. Output → Motor control**
- `controller_server` outputs `cmd_vel` (Twist/TwistStamped), consumed by the VESC-based drive stack (e.g., `vesc_driver` + a diff-drive mixer node that converts `cmd_vel` into per-wheel ERPM commands) to close the loop to the physical motors. — **RESEARCH-BASED**

### Pipeline diagram (text)
```
SICK RMS2000 (sick_scan_xd) ──┐
                               ├─► (processing, Part 2) ─► costmap obstacle sources
OAK-D (depthai-ros) ──► RTAB-Map (RGB-D SLAM) ─┬─► map (occupancy grid)
                                                 └─► depth-derived obstacles ─► costmap
Wheel odometry (VESC) ──┐
IMU (if present) ───────┼─► robot_localization (ekf_node) ─► /odometry/filtered, odom→base_link TF
                         │
                         └─────────────────────────────────────────► AMCL (map→odom TF, localization)
                                                                              │
map + localization + costmaps ─► Nav2: bt_navigator ─► planner_server (global plan)
                                                     ─► controller_server (local control) ─► /cmd_vel
                                                     ─► behavior_server (recoveries)
/cmd_vel ─► VESC diff-drive mixer/driver ─► VESC motor controllers ─► wheels
```
— **INFERENCE** (standard Nav2 reference architecture applied to this robot's named components; individual node roles above are each separately verified).

---

## Part 2 — Radar-to-costmap feasibility (critical question)

### Nav2 costmap_2d layer plugins: what they actually accept
- **Obstacle layer**: marks obstacles from sensors publishing `sensor_msgs/LaserScan` and/or `sensor_msgs/PointCloud2`. — **VERIFIED** [Costmap 2D — Nav2 docs](https://docs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/)
- **Voxel layer**: same accepted input types (LaserScan and/or PointCloud2) as the obstacle layer, but tracks obstacles in a 3D voxel grid rather than a 2D grid before projecting down to 2D costs. — **VERIFIED** [Voxel Layer Parameters — Nav2 docs](https://navigation.ros.org/configuration/packages/costmap-plugins/voxel.html)
- **Range sensor layer**: designed specifically for sonar/IR/1-D range finders using `sensor_msgs/Range` messages. Each `Range` message is "a single range reading from an active ranger that emits energy and reports one range reading that is valid along an arc at the distance measured." Because these sensors are noisy, the layer tracks occupancy via a **probabilistic model**: only high-confidence cells get written to the costmap, based on the sensor's static properties (field of view, max reliable range, variance), the reading itself, and each cell's angle/distance relative to the sensor origin. — **VERIFIED** [Range Sensor Parameters — Nav2 docs](https://docs.nav2.org/configuration/packages/costmap-plugins/range.html) (content retrieved via search-engine cache after direct fetch was blocked)
- Mechanically, per the `range_sensor_layer` source: it reads `max_angle_ = range_message.field_of_view / 2` and projects a **triangular cone** on the costmap from the sensor origin out to `theta ± max_angle_`; a sigmoid "phi" weighting (`phi_v_`, default 1.2) modulates confidence by distance, and an `inflate_cone` parameter adjusts how much of that triangular cone is actually filled in, explicitly to avoid gaps when the FOV is narrow relative to the costmap cell size. The geometry model assumes: a point-like sensor origin, a **symmetric conical field of view**, a single radial distance measurement along the beam's centerline, and cell updates driven by angular/lateral offset from that centerline. — **VERIFIED** (read directly from `range_sensor_layer.cpp` source) [navigation2/nav2_costmap_2d range_sensor_layer.cpp](https://github.com/ros-navigation/navigation2/blob/main/nav2_costmap_2d/plugins/range_sensor_layer.cpp)

### Verdict: Can the RMS2000 feed these layers directly?

**No clean direct path, for two independent reasons — verdict is NO for `range_sensor_layer`, and CONDITIONAL/NOT RECOMMENDED AS-IS for `obstacle_layer`/`voxel_layer`.**

1. **`range_sensor_layer` does not fit radar physically or in message type.** It expects `sensor_msgs/Range` — one scalar range reading per message, modeled as a single narrow symmetric cone (sonar/IR style). The RMS2000 is a 2D-scanning FMCW radar producing **many simultaneous point detections per cycle, each with its own angle, range, and radial (Doppler) velocity** — it is a point-cloud/track sensor, not a single-beam ranger. Publishing radar data as a stream of single-beam `Range` messages would throw away the angular resolution and per-point velocity information radar actually provides, and would require inventing a fake "beam geometry" that doesn't match the real sensor. This is a sensor-model mismatch, not just a software-integration gap. — **INFERENCE**, grounded in the verified `range_sensor_layer` source/docs above and the verified radar output format below.

2. **`obstacle_layer`/`voxel_layer` *can* technically ingest radar data if it's packaged correctly, but raw radar is a poor direct fit.** `sick_scan_xd` can emit RMS2000 raw targets as a real, valid `PointCloud2` (`x, y, z, vrad, amplitude` fields) — **VERIFIED** [sick_scan_xd README](https://raw.githubusercontent.com/SICKAG/sick_scan_xd/develop/README.md) — so in principle this is a message type both `obstacle_layer` and `voxel_layer` accept. However:
   - FMCW radar point clouds are known to be **sparse and noisy**, with false positives/clutter and multipath returns (ground clutter, multi-path off walls in corridors) — a well-established characteristic of automotive/robotics radar in the literature (general radar-perception literature, not a single citable Nav2-specific source — flagged as research-based/general domain knowledge rather than a primary doc citation).
   - Feeding raw, unclustered, unfiltered radar points straight into `obstacle_layer`/`voxel_layer` risks populating the costmap with transient clutter/noise cells, causing spurious "phantom obstacles," planner replanning thrash, or blocked corridors from noise alone.
   - **Direct feed is possible but not advisable without preprocessing.** — **INFERENCE**

### Best realistic conversion/processing pipeline — PROPOSED IMPLEMENTATION
Given the sparsity/noise characteristics and the verified `sick_scan_xd` raw-target `PointCloud2` output (with per-point `vrad`), a practical radar→costmap pipeline for this robot:

1. **Raw target acquisition**: `sick_scan_xd` with `transmit_raw_targets=true` → `PointCloud2 {x, y, z, vrad, amplitude}` in the radar's sensor frame. (Alternatively use `transmit_objects=true` for SICK's own onboard tracked-object output, which already does some of steps 2–4 in firmware — worth evaluating both raw-target and onboard-object modes before building a custom pipeline.) — grounded in **VERIFIED** driver capability above.
2. **Amplitude/SNR gating**: drop low-amplitude returns likely to be noise/clutter, using the `amplitude` field already present in the message. — **PROPOSED IMPLEMENTATION**
3. **Static/dynamic split via Doppler**: use `vrad` (radial velocity) thresholding to separate near-zero-velocity returns (static structure: walls, furniture) from moving returns (people); this is a documented technique in radar point-cloud processing research (sliding-window + DBSCAN with radial-velocity thresholds to distinguish static/dynamic points before clustering). — **RESEARCH-BASED** [A Point-cloud Clustering & Tracking Algorithm for Radar Interferometry](https://arxiv.org/abs/2406.00962)
4. **Clustering**: apply density-based clustering (DBSCAN is the most commonly documented choice for radar point clouds in the literature) to group sparse points into obstacle-sized clusters and suppress single-point noise hits that don't form a persistent cluster. — **RESEARCH-BASED** (general radar-clustering literature, no Nav2-specific primary source)
5. **Coordinate transformation**: transform clustered detections from the radar optical/sensor frame into `base_link`/`odom` via TF2, using a statically published radar-mount transform (`static_transform_publisher` or URDF-defined joint) — standard ROS 2 TF practice. — **INFERENCE** (standard ROS 2 practice, not independently re-verified against a doc page in this pass)
6. **Publish as costmap input**: re-publish the filtered/clustered result either as a `sensor_msgs/PointCloud2` (feeding `obstacle_layer`/`voxel_layer` as an `observation_source`, listed under that layer's `observation_sources` parameter — Nav2 explicitly supports multiple named observation sources per layer, e.g. combining a laser scan source and a point-cloud source) — **VERIFIED, general capability** [setup_sensors.html via search](https://navigation.ros.org/setup_guides/sensors/setup_sensors.html) — **or** feed it into a **custom/dedicated dynamic-obstacle costmap plugin** that understands centroid+velocity+covariance per track (see Part 4's `radar_layer` finding, which is a real prior-art example of exactly this pattern). — mixed **VERIFIED/RESEARCH-BASED**, pipeline assembly itself is **PROPOSED IMPLEMENTATION**.

This is a realistic amount of engineering — it is **not** "plug sick_scan_xd straight into `obstacle_layer`", but it is well within reach using documented Nav2 observation-source mechanisms plus a custom clustering/filtering node, and there is at least one real prior-art Nav2 plugin (`radar_layer`, Part 4) built for exactly this kind of radar-track-to-costmap conversion.

### Should camera-derived obstacles be PRIMARY, radar supplementary?

**Yes — recommended architecture: RGB-D (OAK-D via RTAB-Map) as the primary static-obstacle costmap source, radar as a supplementary dynamic-obstacle/velocity-sensing source.** — **PROPOSED IMPLEMENTATION**, justified by verified facts:

- RTAB-Map/RGB-D-derived obstacle layers are already the **standard, well-documented** Nav2 input path (RTAB-Map explicitly provides a costmap-plugin variant resembling Nav2's voxel layer, and is routinely used to produce obstacle/voxel/inflation layers from depth data) — this is mature, directly-supported, dense (every pixel is a potential obstacle sample), and requires none of the clustering/filtering engineering radar needs. — **RESEARCH-BASED**
- Radar's unique value-add for this robot is exactly what cameras/depth sensors are weak at: **robustness to lighting, dust, glare, and occlusion, plus native Doppler velocity** per detection — useful specifically for **detecting and estimating the velocity of moving obstacles (people)** rather than as the primary static-map obstacle source. — **INFERENCE**, grounded in: (a) verified FMCW/Doppler capability of the RMS2000 via `sick_scan_xd`'s `vrad` field, and (b) general, well-established radar-vs-camera complementary-sensor reasoning in robotics/autonomy literature (not a single specific citation — domain-standard reasoning).
- Architecturally, this matches the common sensor-fusion pattern of "dense passive/depth sensor for static geometry, sparse active sensor for dynamic/velocity cues," which is consistent with (but not identical to) the real `radar_layer` plugin's design intent of converting radar **tracks** (not raw geometry) into costmap effects. — **RESEARCH-BASED**

**Honesty check on the core question**: Radar cannot cleanly and directly feed Nav2's costmap layers as currently designed — `range_sensor_layer`'s single-beam/cone model is a poor physical fit for a scanning FMCW radar, and while `obstacle_layer`/`voxel_layer` will technically accept a radar-derived `PointCloud2`, doing so without clustering/filtering the sparse, noisy raw radar returns first is not advisable. A real answer requires an intermediate processing pipeline (Part 2 pipeline above) or a purpose-built dynamic-obstacle costmap plugin (Part 4).

### Gaps
- Could not retrieve a primary-source spec for OAK-D's official `depthai-ros` Jazzy release status in this pass (time-boxed); recommend verifying directly against `github.com/luxonis/depthai-ros` release/branch tags before implementation.
- Could not independently verify the exact RMS2000 field-of-view/angular-resolution/point-count-per-scan specs from SICK's own data sheet in this pass; recommend pulling the official RMS2000 datasheet PDF for exact FOV/range/update-rate numbers before sizing the clustering pipeline.

---

## Part 3 — Global planner and local controller comparison (recommend exactly one each)

### Global planners

- **NavFn**: cost-aware A*/Dijkstra-style planner; per Nav2's own comparative framing, NavFn "supports circular differential-drive robots" and is the long-standing default/baseline Nav2 global planner. — **RESEARCH-BASED** (consistent across multiple sources, not independently re-fetched from a single primary benchmark page) [Smac Planner README](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md)
- **Smac Planner (2D A*)**: a 2D, cost-aware A*-based planner in the same plugin family, suited to grid-based planning similar to NavFn but with additional configurability. — **RESEARCH-BASED**
- **Smac Planner Hybrid-A***: a kinematically-feasible Hybrid-A* planner designed for **arbitrary-shaped, non-circular** differential-drive, omnidirectional, car-like, or ackermann robots requiring SE2 (x, y, heading) collision checking and support for reversing; it uses the full costmap gradient (not just binary obstacle/free) to bias the search away from obstacles via an admissible cost-aware heuristic. — **RESEARCH-BASED** [nav2_smac_planner README](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md)
- **Smac Planner State Lattice**: also kinematically feasible, supports reversing, used for more constrained/custom motion primitive sets. — **RESEARCH-BASED**
- Benchmark data point: for circular differential-drive robots, NavFn and Smac Hybrid-A* produced comparable path lengths (~52m vs ~51m) and comparable-order plan times (61ms vs 39ms in one cited benchmark), with Hybrid-A* slightly faster and slightly shorter in that specific test — not necessarily generalizable to all layouts. — **RESEARCH-BASED** [A Survey of Modern & Capable Mobile Robotics Algorithms in ROS2 (arXiv)](https://arxiv.org/pdf/2307.15236)
- Dijkstra and plain A* are available as underlying search strategies within the Smac family (configurable), rather than being separate top-level Nav2 planner plugins distinct from NavFn/Smac. — **INFERENCE**

**Recommendation: NavFn** for this robot's global planner. — **PROPOSED IMPLEMENTATION**
Justification:
- Sabby Robby is a differential-drive robot; if its footprint is reasonably approximated as (or configured as) circular/simple for global planning purposes, NavFn is the documented fit for "circular differential-drive robots" and is lighter-weight computationally than Hybrid-A*'s SE2 search, which matters on "modest onboard compute." — **INFERENCE** from verified/research-based facts above.
- Hybrid-A* is more valuable when reversing maneuvers or strict non-holonomic kinematic feasibility of the *global* path matters (e.g., car-like/ackermann robots, or a non-circular footprint that needs full-orientation collision checking in the global plan). A diff-drive robot with in-place rotation capability (confirmed relevant below under RPP) gets less marginal benefit from that extra complexity, and NavFn's lower compute cost is preferable given modest hardware. — **INFERENCE**
- If Sabby Robby's real footprint is notably non-circular (elongated chassis) and 65 cm width is tight relative to corridor widths such that orientation-aware global planning materially helps threading corners/doorways, **Smac Planner Hybrid-A*** is the documented fallback choice — flagged as a secondary option rather than the primary recommendation given the added compute cost. — **PROPOSED IMPLEMENTATION** (conditional alternative)

### Local controllers / trajectory planners

- **DWB**: critic-based controller; selects trajectories by minimizing a weighted sum of critics (progress, clearance, alignment, etc.). Documented behavior: "excels in fast navigation" with closer proximity to obstacles, and produces the fewest heading oscillations of the three compared (per one comparative study). — **RESEARCH-BASED** [Theoretical Analysis and Systematic Comparison of Local Navigation Control Strategies (Systems journal)](https://doi.org/10.3390/systems14030228)
- **Regulated Pure Pursuit (RPP)**: geometric pure-pursuit-derived controller; tracks the global path via a lookahead point, with curvature- and proximity-based speed regulation. Nav2's own RPP documentation explicitly supports a **`rotate_to_heading`** behavior — rotating in place to a rough starting/goal heading — explicitly recommended "for all robot types that can rotate in place" (differential-drive robots are the canonical example), addressing the mismatch between holonomic/omnidirectional global planners (like NavFn) and non-holonomic diff-drive execution. — **VERIFIED** [Regulated Pure Pursuit — Nav2 docs](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html), [nav2_regulated_pure_pursuit_controller README](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md)
  - RPP's cost functions reduce speed near obstacles and on high-curvature path segments, which is the documented mechanism for safer narrow-corridor behavior. — **RESEARCH-BASED**
  - Comparative study finding: RPP had the fastest time-to-goal of the three controllers compared, but "struggles in highly dynamic environments" relative to the others. — **RESEARCH-BASED** [Systems 14(3):228 comparison](https://doi.org/10.3390/systems14030228)
- **MPPI**: sampling-based model-predictive controller; ships a built-in differential-drive motion model (`mppi::DiffDriveMotionModel`), and supports SE2 footprint-based collision checking via its Cost Critic's `consider_footprint` parameter (default `False`; must be explicitly enabled for full footprint — not just point-cost — collision checking) and an Obstacles Critic with a configurable collision-margin distance. — **VERIFIED** (README/API-level details) [Nav2 MPPI README (Jazzy API docs)](https://api.nav2.org/nav2-jazzy/html/md_nav2_mppi_controller_README.html), [MPPI configuration docs](https://navigation.ros.org/configuration/packages/configuring-mppic.html)
  - Documented tradeoff: MPPI "achieves the lowest control effort via smooth trajectory generation" but is "significantly slower than DWB" in time-to-goal in the same comparative study, and is the most computationally expensive of the three due to its sampling-based rollout approach. — **RESEARCH-BASED**
  - Independent research note: MPPI as shipped with Nav2 is "prone to local-minima entrapment in narrow, crowded, dynamic spaces" and "enforces collision avoidance only through soft costs with no formal safety guarantee" — a caution specifically relevant to narrow-corridor, people-present environments like this robot's. — **RESEARCH-BASED** [EXACT-MPPI (arXiv)](https://arxiv.org/pdf/2605.29663) context, surfaced via search
- **TEB (Timed Elastic Band)**: **Verdict: NOT a currently/actively maintained official Nav2/ROS 2 Jazzy package.** The official ROS package index shows no Jazzy (or any ROS 2) release line for `teb_local_planner` from its original maintainers; the most recent official listing found was for the old ROS 1 "lunar" distro, with the upstream repo last updated years ago. A long-open Nav2 GitHub issue ("Support migrating TEB planner") confirms TEB was never natively ported into the Nav2 plugin ecosystem. Community forks claiming Jazzy/ROS 2 support exist (e.g., used in student/hobby "reactive navigation" benchmarking repos), but these are **unofficial, unverified forks**, not an actively maintained package. — **VERIFIED** (absence of official Jazzy release) [teb_local_planner ROS index](https://index.ros.org/r/teb_local_planner/), [Support migrating TEB planner · Issue #931](https://github.com/ros-navigation/navigation2/issues/931); fork existence — **RESEARCH-BASED** [reactive_autonomous_nav (community benchmark repo)](https://github.com/abdu7rahman/reactive_autonomous_nav)
  - **Conclusion: TEB should not be relied upon for this robot** given the lack of an actively maintained, official Jazzy port — using it would mean depending on an unofficial community fork for a safety-relevant control component. — **INFERENCE**

**Recommendation: Regulated Pure Pursuit (RPP)** as the primary local controller. — **PROPOSED IMPLEMENTATION**
Justification, grounded in verified/research-based facts above:
- RPP's `rotate_to_heading` capability is Nav2's own documented answer to exactly this robot's kinematic situation: a differential-drive robot being driven by a holonomic-style global plan (NavFn) that doesn't itself respect non-holonomic constraints — RPP bridges that gap at execution time. — **INFERENCE**
- RPP's curvature/obstacle-proximity speed regulation is a documented, purpose-built mechanism for exactly the "narrow corridor" requirement. — **RESEARCH-BASED**
- RPP has the lowest computational profile of the three controllers (geometric, not sampling-based like MPPI, and simpler than DWB's multi-critic trajectory rollout scoring in typical configurations), which matters directly for "modest onboard compute." — **INFERENCE**
- RPP's documented weakness — struggling in "highly dynamic environments" — is a real and relevant limitation given this robot will encounter people. **Mitigation, PROPOSED IMPLEMENTATION**: pair RPP with the dynamic-obstacle costmap/velocity-aware pipeline from Part 4 (radar/camera fused people-tracking feeding costmap inflation ahead of a moving person) so RPP's local collision/speed-regulation logic sees moving obstacles as already-inflated, slowed-for costmap regions rather than relying on RPP's own dynamics-handling, which research flags as a relative weak point. If dynamic-obstacle density turns out to be high in practice, **MPPI is the documented fallback** given its explicit SE2 footprint collision checking (`consider_footprint`) and smoother, lower-control-effort behavior around obstacles — at the cost of more onboard compute and the documented narrow-space local-minima risk. — **PROPOSED IMPLEMENTATION** (conditional alternative, clearly flagged)
- Footprint-based collision checking for a ~65 cm-wide robot: RPP's documentation and Nav2's general costmap-footprint mechanism (a configured robot footprint polygon or radius checked against the costmap) is how any Nav2 controller enforces width-aware collision avoidance — this is a costmap/footprint-configuration concern common to all three controllers, not unique to one; RPP does not have its own separate footprint flag analogous to MPPI's `consider_footprint`, but "it uses the full footprint outline for narrow corridor safety" needs direct confirmation against the source/parameter docs before relying on it. — **flagged as a GAP below.**

### Gaps
- Could not fully verify from primary Nav2 parameter docs whether RPP performs explicit polygon-footprint collision checking (vs. a simpler circular/inflation-radius check) in narrow corridors specifically — this matters for a 65 cm-wide robot in tight corridors and should be confirmed against `nav2_regulated_pure_pursuit_controller`'s parameter reference (`use_collision_detection`, footprint-related params) before final tuning.
- DWB's explicit differential-drive-kinematics support (vs. general holonomic assumption) was not independently re-verified against DWB's own primary docs in this pass; it is included in the comparison per secondary sources only.

---

## Part 4 — Dynamic obstacle detection pipeline (radar Doppler + camera YOLO fusion)

### Real prior art found
- **`radar_layer` (polymathrobotics)** is a real, existing **Nav2 costmap plugin** built specifically to convert radar tracks into costmap effects. It expects each radar track in an "ObstacleArray" format (from the `navigation2_dynamic` project) containing **centroid position, velocity, position covariance, velocity covariance, and planar size** per detected object, and renders obstacles two ways: (a) a rectangular lethal footprint stamp sized from the object's dimensions, or (b) a **2D Gaussian cost distribution** centered on the centroid, shaped by the position covariance, which can additionally be **projected forward using the object's velocity** for moving obstacles. This is third-party/community work (not part of core `navigation2`), and its target ROS 2 distro was not stated in the fetched README — **confirm Jazzy compatibility directly before adopting.** — **VERIFIED (plugin exists and does this)** / **GAP (Jazzy support unconfirmed)** [polymathrobotics/radar_layer](https://github.com/polymathrobotics/radar_layer)
- **`navigation2_dynamic`** is the referenced upstream project defining the ObstacleArray track format `radar_layer` consumes — relevant as a possible shared message schema for fusing radar and camera-derived tracks into one dynamic-obstacle pipeline. — **RESEARCH-BASED** (referenced but not independently fetched in this pass)
- A separate, independently found example — **`Sachin6120/predictive-dynamic-obstacle-navigation`** — implements a ROS 2 Jazzy/Nav2 pipeline that tracks moving obstacles (from 2D LiDAR, not radar), predicts short-horizon motion with Kalman prediction, and feeds that into a **custom `nav2_costmap_2d` plugin** so MPPI can react proactively; the author's own description frames the tracker as "a standalone C++ tracker node publishing tracked object arrays at scan rate," with the costmap layer and MPPI otherwise being "stock Nav2 machinery with one custom plugin." This confirms the overall **architecture pattern** (external tracker → custom costmap layer → MPPI) is real and has been built before for Jazzy, though with LiDAR rather than radar as the tracking sensor. — **RESEARCH-BASED** [predictive-dynamic-obstacle-navigation](https://github.com/Sachin6120/predictive-dynamic-obstacle-navigation)

### Object detection (camera side)
- **`ultralytics_ros`** is an actively referenced ROS/ROS 2 package wrapping Ultralytics YOLO (YOLOv8 and newer) for real-time object detection and segmentation on incoming ROS/ROS 2 image topics, via a `tracker_node`. It is described as supporting ROS 2 generally; explicit, dedicated Jazzy build/test confirmation was not independently verified from a primary CI/release page in this pass. — **RESEARCH-BASED**, Jazzy-specific confirmation is a **GAP** [Alpaca-zip/ultralytics_ros](https://github.com/Alpaca-zip/ultralytics_ros)
- Multiple community tutorials demonstrate YOLOv8 running against a camera feed inside a ROS 2 Jazzy environment (e.g., TurtleBot4 + ROS 2 Jazzy + YOLOv8 object detection walkthroughs), supporting that this class of integration is practically achievable on Jazzy today, even if the exact package pinning varies by project. — **RESEARCH-BASED** [Integrating YOLOv8 with TurtleBot4 Camera — ROS 2 Jazzy](https://medium.com/@aneja0512/integrating-yolov8-with-the-turtlebot4-camera-for-real-time-object-detection-using-ros-2-jazzy-d7082e2ba0a6)

### Radar clustering/tracking (radar side)
- No ROS 2 package was found that is purpose-built, maintained, and specifically documented for **radar** Doppler clustering/tracking (as distinct from generic point-cloud/LiDAR clustering packages, which do exist, e.g. generic "lidar_cluster"-style DBSCAN nodes). — **GAP, explicitly flagged** (searched directly; result: "the search results don't reveal a specific dedicated ROS2 package specifically designed for radar with Doppler processing")
- The clustering/tracking *algorithm* itself (DBSCAN with radial-velocity/Doppler pre-filtering to separate static vs. dynamic points before clustering, then per-cluster bounding-box/centroid extraction across frames) is well documented in the academic radar-processing literature, but implementing it as a ROS 2 node for the RMS2000's `vrad`-tagged `PointCloud2` output would be **custom engineering**, not a drop-in existing package. — **RESEARCH-BASED** (algorithm) + **PROPOSED IMPLEMENTATION** (ROS 2 node, custom)

### Proposed fused pipeline — PROPOSED IMPLEMENTATION
1. **Radar branch**: `sick_scan_xd` raw-target `PointCloud2` (`x,y,z,vrad,amplitude`) → amplitude gating → Doppler-based static/dynamic split → DBSCAN clustering of dynamic points → per-cluster centroid + mean radial velocity + rough covariance, published as custom "radar track" messages (ideally matching or adapting the `navigation2_dynamic` ObstacleArray schema already consumed by `radar_layer`, for reuse).
2. **Camera branch**: OAK-D RGB stream → `ultralytics_ros` (YOLO) for "person" class detection in image space → back-project detected person bounding boxes into 3D using the OAK-D's aligned depth map → person position (and class="person") in the camera/base frame.
3. **Fusion**: associate radar tracks and camera-derived person detections that are spatially close (simple nearest-neighbor / gated association in `base_link` frame, given both are already in a common frame via TF), to produce fused detections carrying **position + radar-derived velocity + camera-derived class label** — radar supplies velocity/robustness, camera supplies semantic classification (confirming "this is a person" rather than static radar clutter).
4. **Costmap/planner integration**: feed fused tracks into a dynamic-obstacle costmap plugin following the `radar_layer` pattern (Gaussian-inflated, velocity-projected cost around moving people) — either by adapting `radar_layer` itself (if its license/Jazzy-portability checks out) or writing an equivalent small custom `nav2_costmap_2d` plugin layer, as the `predictive-dynamic-obstacle-navigation` project did for LiDAR-based tracks. Pair with MPPI (or RPP as primary with MPPI as the dynamic-obstacle fallback per Part 3) so the controller reacts to the inflated/projected region ahead of a moving person rather than only the instantaneous point location.

### Honesty check on novelty
- The **overall architecture pattern** (external tracker/detector → custom Nav2 costmap plugin carrying position+velocity+class → MPPI consuming it) **has real prior implementations** in the Nav2 ecosystem — specifically `radar_layer` (radar-track-to-costmap, static example) and `predictive-dynamic-obstacle-navigation` (LiDAR-track-to-costmap-to-MPPI, full working pipeline on Jazzy). — **VERIFIED/RESEARCH-BASED** (prior art exists for the pattern)
- The **specific combination of this exact radar model's Doppler clustering fused with YOLO-based camera classification, feeding one combined position+velocity+class track into a Nav2 costmap**, was **not found as an existing, published, maintained implementation** in this research pass. Building this specific radar+camera fusion for Sabby Robby would be **novel integration/engineering work** on top of existing, separately-proven building blocks (SICK's radar driver, YOLO-ROS2 integration, and the `radar_layer`/dynamic-costmap-plugin pattern), not a from-scratch invention of the overall approach. — **INFERENCE**, explicitly flagged as requested.

### Gaps
- No dedicated, maintained ROS 2 radar-clustering/tracking package was found; this stage would need custom code.
- `radar_layer`'s ROS 2 distro support (specifically Jazzy) was not confirmed from its README; direct inspection of its `package.xml`/CI config is needed before relying on it as-is.
- `ultralytics_ros`'s explicit Jazzy CI/test status was not confirmed from a primary release page in this pass.
- No example was found of anyone fusing SICK RMS-series radar specifically with a YOLO camera pipeline for Nav2 dynamic obstacles — treat this as unverified/novel for this specific sensor combination.

---

## Summary verdicts (quick reference)

| Question | Verdict | Confidence |
|---|---|---|
| Nav2 version for ROS 2 Jazzy | Nav2 has an official Jazzy-tagged doc/API branch; install via `ros-jazzy-navigation2` et al. | VERIFIED |
| Can RMS2000 radar feed `range_sensor_layer` directly? | No — that layer models single-beam sonar/IR cones (`sensor_msgs/Range`), a physical mismatch for scanning FMCW radar | VERIFIED (layer design) + INFERENCE (mismatch conclusion) |
| Can RMS2000 radar feed `obstacle_layer`/`voxel_layer` directly? | Technically yes as a valid `PointCloud2`, but not advisable without clustering/filtering given radar sparsity/noise | VERIFIED (message compatibility) + INFERENCE (advisability) |
| Should camera (RTAB-Map/OAK-D) be primary obstacle source, radar supplementary? | Yes | PROPOSED IMPLEMENTATION, well-grounded |
| Recommended global planner | NavFn (Smac Hybrid-A* as conditional fallback if footprint is non-circular/orientation-sensitive) | PROPOSED IMPLEMENTATION |
| Recommended local controller | Regulated Pure Pursuit (MPPI as conditional fallback for dense dynamic-obstacle conditions) | PROPOSED IMPLEMENTATION |
| Is TEB a viable, maintained Jazzy option? | No — no official Jazzy/ROS 2 release; only unofficial forks exist | VERIFIED (absence of official support) |
| Does a real radar-to-Nav2-costmap plugin exist? | Yes — `radar_layer` (community, Jazzy status unconfirmed) | VERIFIED existence / GAP on Jazzy support |
| Is the specific radar+YOLO dynamic-obstacle fusion for this robot novel? | Yes, as a specific combination — the general pattern has prior art, this exact sensor pairing does not | INFERENCE |

## All sources cited

- [Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- [Iron to Jazzy migration guide](https://docs.nav2.org/migration/Iron.html)
- [Nav2 Jazzy Release - Discourse](https://discourse.openrobotics.org/t/nav2-jazzy-release/38321)
- [nav2 still not available on jazzy (binaries) #4519](https://github.com/ros-navigation/navigation2/issues/4519)
- [Nav2 Action APIs - Jazzy](https://api.nav2.org/jazzy/actions/)
- [Nav2 Message APIs - Jazzy](https://api.nav2.org/msgs/jazzy/)
- [Costmap 2D — Nav2 docs](https://docs.nav2.org/lyrical/configuration_and_development/configuration_guide/core_servers/costmap_2d/)
- [Voxel Layer Parameters — Nav2 docs](https://navigation.ros.org/configuration/packages/costmap-plugins/voxel.html)
- [Range Sensor Parameters — Nav2 docs](https://docs.nav2.org/configuration/packages/costmap-plugins/range.html)
- [navigation2 range_sensor_layer.cpp source](https://github.com/ros-navigation/navigation2/blob/main/nav2_costmap_2d/plugins/range_sensor_layer.cpp)
- [Setting Up Sensors — Nav2 docs](https://navigation.ros.org/setup_guides/sensors/setup_sensors.html)
- [sick_scan_xd GitHub](https://github.com/SICKAG/sick_scan_xd/tree/develop)
- [sick_scan_xd Jazzy package docs](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html)
- [sick_scan_xd README (raw)](https://raw.githubusercontent.com/SICKAG/sick_scan_xd/develop/README.md)
- [sick_scan_xd Jazzy API docs](https://docs.ros.org/en/ros2_packages/jazzy/api/sick_scan_xd/)
- [SICK ROS driver knowledgebase](https://support.sick.com/sick-knowledgebase/article/?code=KA-08648)
- [nav2_smac_planner README](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md)
- [A Survey of Modern & Capable Mobile Robotics Algorithms in ROS2 (arXiv 2307.15236)](https://arxiv.org/pdf/2307.15236)
- [Regulated Pure Pursuit — Nav2 docs](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html)
- [nav2_regulated_pure_pursuit_controller README](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md)
- [Theoretical Analysis and Systematic Comparison of Local Navigation Control Strategies (Systems 14(3):228)](https://doi.org/10.3390/systems14030228)
- [Nav2 MPPI README (Jazzy API docs)](https://api.nav2.org/nav2-jazzy/html/md_nav2_mppi_controller_README.html)
- [MPPI configuration docs](https://navigation.ros.org/configuration/packages/configuring-mppic.html)
- [EXACT-MPPI (arXiv 2605.29663)](https://arxiv.org/pdf/2605.29663)
- [teb_local_planner ROS index](https://index.ros.org/r/teb_local_planner/)
- [Support migrating TEB planner · Issue #931](https://github.com/ros-navigation/navigation2/issues/931)
- [reactive_autonomous_nav community repo](https://github.com/abdu7rahman/reactive_autonomous_nav)
- [robot_localization ROS index](https://index.ros.org/p/robot_localization/)
- [Nav2 docs: Smoothing Odometry using Robot Localization (Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/odom/setup_robot_localization/)
- [AMCL — Nav2 docs](https://docs.nav2.org/configuration/packages/configuring-amcl.html)
- [nav2_amcl ROS index](https://index.ros.org/p/nav2_amcl/)
- [nav2_bt_navigator ROS index](https://index.ros.org/p/nav2_bt_navigator/)
- [BT Navigator config guide](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/)
- [rtabmap Jazzy docs](https://docs.ros.org/en/jazzy/p/rtabmap/)
- [rtabmap_ros GitHub](https://github.com/introlab/rtabmap_ros)
- [RGBD_OakCamera_RTABMap](https://github.com/M2219/RGBD_OakCamera_RTABMap)
- [vesc_driver ROS index](https://index.ros.org/p/vesc_driver/)
- [ros2_vesc_drv README](https://github.com/vik378/ros2_vesc_drv/blob/master/README.md)
- [vaul-ulaval/vesc README](https://github.com/vaul-ulaval/vesc/blob/main/README.md)
- [polymathrobotics/radar_layer](https://github.com/polymathrobotics/radar_layer)
- [Sachin6120/predictive-dynamic-obstacle-navigation](https://github.com/Sachin6120/predictive-dynamic-obstacle-navigation)
- [Alpaca-zip/ultralytics_ros](https://github.com/Alpaca-zip/ultralytics_ros)
- [Integrating YOLOv8 with TurtleBot4 Camera — ROS 2 Jazzy](https://medium.com/@aneja0512/integrating-yolov8-with-the-turtlebot4-camera-for-real-time-object-detection-using-ros-2-jazzy-d7082e2ba0a6)
- [A Point-cloud Clustering & Tracking Algorithm for Radar Interferometry (arXiv 2406.00962)](https://arxiv.org/abs/2406.00962)
