# Radar Stays Supplementary: Sabby Robby's Navigation Architecture

**Label key used throughout this document, inherited unchanged from the underlying research notes:** **[VERIFIED]** — confirmed against an official/primary source (vendor datasheet, ROS package index, GitHub source actually read, or direct inspection of the `~/vesc_ws` workspace). **[RESEARCH-BASED]** — confirmed via secondary sources (papers, forums, vendor blogs, search-engine-summarized documentation) that are consistent with, but not independently re-derived from, a primary spec. **[INFERENCE]** — a reasoned conclusion built from the labeled facts above it, not itself an independently sourced fact. **[PROPOSED IMPLEMENTATION]** — a specific design recommendation for Sabby Robby; advice to validate on the bench, not an established fact. Every gap the underlying research flagged as unresolved is carried forward explicitly in this report rather than smoothed over — look for **GAP** markers throughout, and the consolidated list in "Research Gap" below.

---

## 1. Executive Summary

The right architecture for Sabby Robby is the boring one: **RGB-D visual SLAM on the OAK-D carries primary mapping and loop closure, wheel-encoder odometry (AS5047P via the VESC6) carries the continuous short-term pose estimate, and the SICK RMS2000 radar is kept out of the state estimator entirely**, contributing only to Nav2's costmap as a supplementary, lighting-independent, Doppler-capable dynamic-obstacle and corridor-wall sensor. This is Architecture E/A in the underlying fusion-architecture comparison, and it is the only one of six candidate architectures with zero unverified package dependencies — `sick_scan_xd`, `depthai_ros_driver_v3`, `rtabmap_ros`, `robot_localization`, and `nav2` are all actively maintained, Jazzy-released packages **[VERIFIED]** ([sick_scan_xd Jazzy docs](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html); [depthai-ros ROS Index](https://index.ros.org/p/depthai_ros_driver/); [rtabmap_ros ROS Index](https://index.ros.org/p/rtabmap_ros/); [robot_localization ROS Index](https://index.ros.org/p/robot_localization/); [navigation2 ROS Index](https://index.ros.org/p/navigation2/)). The justification is physical, not merely conservative: the RMS2000's **15° angular resolution across a ±60° aperture** yields roughly eight effective angular bins per sweep — two to three orders of magnitude coarser than a 2D LiDAR's 0.25°–1° resolution **[VERIFIED datasheet figures, INFERENCE on bin count]** ([SICK RMS2831C-636111 datasheet](https://www.sick.com/media/pdf/2/82/282/dataSheet_RMS2831C-636111_1129088_en.pdf)), which disqualifies it as a source of precise position or pose corrections but does not disqualify its direct, geometrically simple Doppler/radial-velocity measurement, which is exactly what every real radar-fusion paper found in this research treats as radar's legitimate contribution (ego-velocity or obstacle-velocity aiding, never position) **[RESEARCH-BASED]** ([RAVE, arXiv:2406.18850](https://arxiv.org/pdf/2406.18850); [Doppler-SLAM, arXiv:2504.11634](https://arxiv.org/html/2504.11634)).

This is not a retreat from an ambitious thesis — it is the honest starting point for one, because **no published work combines an industrial point-target FMCW radar (RMS2000-class) with any camera for SLAM or navigation on a ground mobile robot**, and no published work integrates any radar into Nav2's costmap architecture at all **[RESEARCH-BASED, confirmed absence across 15+ search variants]** (Literature Review, Gaps A and C). The recommended architecture formalizes and validates exactly what the existing `~/vesc_ws` codebase has already begun building — `rtab_mapping.launch.py` already wires RTAB-Map to fuse OAK-D RGB-D with the radar's `PointCloud2` output via `subscribe_scan_cloud:=true` **[VERIFIED, direct file inspection]** — while fixing concrete, already-identified defects (a dead EKF launch file referencing a nonexistent `robot_assembly` package and a `bno055` topic that doesn't exist on this robot's actual IMU hardware; a simulated "radar" in `radar.xacro` that is actually a relabeled LiDAR with no Doppler channel; a possible CoLa A/B port-protocol mismatch in `custom_radar.launch`). The thesis contribution is therefore not "invent a new fusion algorithm" but **"characterize, validate, and properly integrate this exact sensor combination end-to-end, honestly reporting where radar helps and where it does not"** — precisely Proposal 5 from the literature-gap analysis, the lowest-risk and most defensible of five ranked thesis options. The VESC6's onboard IMU (likely an MPU9250, mounted directly on a motor-controller PCB next to a spinning BLDC motor) is treated as **unconfirmed and untrustworthy until bench-validated**, consistent with the project's own standing rule to verify before relying on claimed sensor behavior; the architecture degrades gracefully to zero IMU input if validation fails.

---

## 2. My Sensor Configuration

Sabby Robby's as-given sensor suite, and what has actually been verified about each component from the workspace and from vendor/community sources, is summarized below. This report does not invent hardware facts; where a specification could not be independently confirmed, that is stated rather than assumed.

| Sensor | Interface | Key specs (sourced) | Status label |
|---|---|---|---|
| **SICK RMS2000** FMCW radar | Ethernet/TCP (SOPAS), default IP `192.168.0.1` | 61–61.5 GHz band, ≤100 mW e.i.r.p.; range 1.6–200 m (50 m @ 1 m² RCS, 200 m @ 10 m² RCS); **aperture ±60° horiz / ±4° vert; angular accuracy 1.5°; angular resolution 15°**; distance accuracy 0.16 m (≤20 m) degrading to 0.4 m (≤50 m); distance resolution 1.6 m; speed range ±60 m/s, speed resolution 0.625 m/s; IP67/IP69, 9–32 V DC, 4 W typ / 36 W max, 300 g | **[VERIFIED]** ([SICK RMS2831C-636111 datasheet](https://www.sick.com/media/pdf/2/82/282/dataSheet_RMS2831C-636111_1129088_en.pdf); [RMS2000 product page](https://www.sick.com/at/en/rms2000-2d-radar-sensor-reliably-detect-objects-and-movements-in-a-harsh-operating-environment/w/press-2024-rms2000)) |
| **Luxonis OAK-D** RGB-D camera | USB3 | Active/passive stereo pair, 75 mm baseline, central RGB sensor; depth accuracy <2% below 4 m, <4% at 4–7 m, <6% at 7–10 m (800P/75mm); MinZ ~0.2–0.7 m depending on mode/resolution; ideal range 0.7–12 m, effective max ~30 m; stereo matching fails on textureless surfaces without an IR-dot assist (confirmed as a **Pro**-variant feature; whether the base OAK-D on this robot has it is unconfirmed) | **[RESEARCH-BASED]** ([Luxonis depth-accuracy/hardware-comparison docs](https://docs.luxonis.com/hardware/platform/comparison/vs-stereolabs); [Luxonis Depth Perception docs](https://docs-old.luxonis.com/en/latest/pages/depth/)) |
| **AS5047P** magnetic wheel encoders | SPI/motor-shaft, read via VESC | 14-bit absolute (16,384 counts/rev), ~0.05° post-linearization, ±1.5° raw; VESC natively supports the AS5047 family; field reports show ~0.3° error when correctly configured, ~1° noise without VESC-tool tuning; magnet must sit within 3 mm of the chip | **[VERIFIED spec]** / **[RESEARCH-BASED field reports]** ([AS5047P listings](https://www.amazon.com/AS5047P-Encoder-Module-Arduino-Raspberry/dp/B0H15G7NPX); [VESC-project forum](https://www.vesc-project.com/node/3668); [ESK8 forum field report](https://electric-skateboard.builders/t/my-vesc-with-as5047-sensor-setup/6568)) |
| **VESC6** motor controller (×2, one per side) | USB (`/dev/ttyACM0`, `/dev/ttyACM1`) | Publishes `sensors/core` (`VescStateStamped`), `sensors/imu` (`VescImuStamped`), `sensors/imu/raw` (`sensor_msgs/Imu`), `sensors/rotor_position`; subscribes `commands/motor/{duty_cycle,current,brake,speed,position}`, `commands/servo/position` — **confirmed by direct inspection of `vesc_driver.cpp` in this workspace** | **[VERIFIED — direct source inspection]** |
| **VESC6 onboard IMU** (candidate, unconfirmed exact chip) | I2C/SPI on the VESC6 PCB | "VESC 6 Plus"/"VESC SIX" boards are documented to carry an **MPU9250** (accel+gyro+mag, DLPF for vibration rejection); VESC firmware exposes it mainly for internal balance/orientation control, not necessarily as a clean external ROS telemetry stream; mounted on a motor-controller board adjacent to a spinning BLDC motor and switching electronics — a known-difficult noise/vibration environment for this chip class | **[RESEARCH-BASED]**, exact chip on *this* board **[GAP — not verified against the physical silkscreen/datasheet]** ([esk8.news forum](https://forum.esk8.news/t/onewheel-vesc-6-plus-gyro-force-sensor/25324); [MPU-9250 datasheet](https://cdn.sparkfun.com/assets/learn_tutorials/5/5/0/MPU9250REV1.0.pdf)) |
| Compute | ROS 2 Jazzy on Ubuntu 24.04.4 LTS, single onboard computer (assumed) | `colcon` workspace at `~/vesc_ws`; Gazebo Sim "Harmonic" via `ros_gz`; `nav2_bringup`, `slam_toolbox`, `robot_localization`, `rtabmap_launch` all installed; `pointcloud_to_laserscan` is a real Jazzy package but **not yet installed** | **[VERIFIED — direct workspace inspection]**; single- vs multi-computer architecture is **[GAP — not confirmed]**, which matters for whether NTP/PTP time-sync setup (Section 15) is needed at all |

The workspace itself already contains a substantial head start that this report builds on rather than redesigns from scratch: `sick_scan_xd` (official SICK driver, with RMS-family launch files), the `vesc`/`vesc_driver`/`vesc_ackermann` meta-packages, a `sabby_robby_hardware` repo with `ros2_vesc_drv`, `my_robot_controller` (a `/cmd_vel` → per-wheel VESC-ERPM bridge), `ros2_odometry_estimation` (a custom differential-drive wheel-odometry node), and a `sabby_robby` URDF/xacro package with `radar.xacro` and `camera.xacro` **[VERIFIED — direct file inspection]**. Two concrete, already-identified defects in this existing code must be fixed before any of the pipeline below can run correctly: (1) the existing `ekf.launch.py` wraps `robot_localization`'s `ekf_node` to fuse `/odom` + `/bno055/imu`, but no BNO055 driver or topic exists anywhere in this workspace, and the launch file also references a `robot_assembly` package that is not present — this launch file is dead/stale and will fail at `get_package_share_directory('robot_assembly')` **[VERIFIED — direct file inspection; INFERENCE on failure mode]**; (2) `config/custom_radar.launch` sets `port:=2112` together with `use_binary_protocol:=false` (CoLa A), while port 2112 is more commonly associated with CoLa B/binary on other SICK sensors — this specific combination should be re-verified against the full RMS2000 manual before being trusted operationally **[VERIFIED port numbers generically; INFERENCE flag on a possible mismatch in this specific launch file]**.

---

## 3. What Each Sensor Should Do

No sensor on this robot should be asked to do a job its underlying physics cannot support. The table below states each sensor's designed role in the final architecture and explicitly what it must **not** be relied on for.

| Sensor | Designed role | Must NOT be used for |
|---|---|---|
| **OAK-D RGB-D** | **Primary** SLAM/mapping sensor: dense depth for loop closure, 3D/2D occupancy-grid generation via RTAB-Map, primary static-obstacle costmap source | Reliable depth on textureless/grazing-angle surfaces without a fallback; long-range (>10 m) precise ranging; operating as a standalone estimator without external odometry |
| **AS5047P + VESC6 wheel odometry** | High-rate, short-horizon dead-reckoning backbone: supplies `vx`/`vyaw` into the EKF and serves as RTAB-Map's external odometry source | Standalone long-horizon global pose/localization — wheel slip and wheel-separation calibration error cause unbounded, uncorrected drift that the encoder's own ~0.05–1° shaft precision cannot fix **[INFERENCE from VERIFIED encoder specs + standard differential-drive kinematics]** |
| **SICK RMS2000 radar** | **Secondary/supplementary** sensor: (a) a Nav2 dynamic-obstacle/velocity-aware costmap layer using its Doppler channel, (b) an optional supplementary `scan_cloud` input into RTAB-Map's occupancy grid specifically to reduce corridor-wall "speckle" where camera depth is weak at grazing angles — never the primary SLAM or localization sensor | Primary SLAM/loop-closure mapping; a direct `sensor_msgs/LaserScan` substitute (see Section 4); absolute-position (`pose0`) or position-enabled `odom0` input to the EKF (see Section 16) |
| **VESC6 onboard IMU** (if validated) | At most a coarse, heavily-gated `vyaw` (yaw-rate) correction to the EKF, accelerometer fields never enabled | Primary/sole navigation-grade orientation source; any use at all before bench-validating its actual noise floor on this specific board |

This division of labor is not arbitrary; it is the direct consequence of each sensor's own measurement physics, developed in full in Sections 4, 12, 13, and 16.

---

## 4. Radar+Camera SLAM Feasibility

**Verdict: radar+camera SLAM, in the sense of radar and camera jointly and primarily producing the pose/map estimate, is not currently feasible with this exact sensor class, and no one has published it.** Two independent lines of evidence converge on this conclusion.

First, the radar's own physics disqualify it as a primary mapping sensor. FMCW radar angular resolution is fundamentally limited by antenna aperture; automotive 77 GHz radars — which have *denser* angular sampling than an industrial 2D unit like the RMS2000 — are explicitly "not used as the primary sensor in autonomous driving systems due to limited angular resolution performance," and radar point clouds are "much sparser than the LiDAR point cloud" **[RESEARCH-BASED]** ([Exploring Radar Data Representations in Autonomous Driving, arXiv:2312.04861](https://arxiv.org/pdf/2312.04861)). The RMS2000's own datasheet-confirmed 15° angular resolution across a ±60° aperture resolves on the order of only **eight distinct angular bins** at any given range — categorically coarser than every radar used in the radar-SLAM literature surveyed, all of which are automotive scanning radars (Navtech, Oxford RobotCar) or 4D imaging radars (TI, Oculii) with far denser angular sampling **[VERIFIED datasheet + INFERENCE on bin count]**. Even state-of-the-art SLAM on those denser radars reports 1.7–3.7% translational error and documented, unsolved loop-closure difficulty in feature-sparse or reverse-viewpoint conditions **[RESEARCH-BASED]** ([CFEAR, summarized via Oxford RobotCar benchmark results](https://arxiv.org/html/2109.09994); [Modeling Point Uncertainty in Radar SLAM, arXiv:2402.16082](https://arxiv.org/html/2402.16082v1)); a large-scale benchmark found that even a radar-SLAM system tuned for one 4D radar's "enhanced accumulative point clouds" degraded when faced with a sparser radar unit's output from a different 4D sensor **[RESEARCH-BASED]** ([SNAIL Radar benchmark, arXiv:2407.11705](https://arxiv.org/html/2407.11705)) — strong evidence that a still-coarser 2D industrial radar would fare worse again. Converting RMS2000 output into `sensor_msgs/LaserScan` to make it look like a dense scanner would require fabricating "no return" values for the vast majority of angular bins and discarding the Doppler/intensity data the sensor actually provides; SICK's own driver, `sick_scan_xd`, confirms this by deliberately **not** publishing `LaserScan` for RMS-family radar devices, instead using a custom `RadarScan` message that embeds a `PointCloud2` of raw targets plus a `RadarObject[]` array of tracked objects — the manufacturer's own engineering judgment that this sensor's data model is target/object-centric, not scan-centric **[VERIFIED driver behavior]** ([sick_scan_xd README](https://raw.githubusercontent.com/SICKAG/sick_scan_xd/develop/README.md); [sick_scan RadarScan.msg](http://docs.ros.org/en/lunar/api/sick_scan/html/msg/RadarScan.html)).

Second, the published literature confirms this is unexplored territory, not a solved problem this report is choosing to ignore. Across more than fifteen varied search queries explicitly naming "SICK," "RMS2000," "radar," "camera," "Nav2," and "ROS 2" in combination, **no academic paper, thesis, or technical report was found that builds, tests, or evaluates a SICK RMS-series (or any comparable industrial FMCW point-target) radar fused with a camera inside a ROS 2 Nav2 stack** **[RESEARCH-BASED, confirmed absence]** (Literature Review, Section 3.3). The one 2025 systematic review that explicitly names "Radar/camera" as a hybrid sensor category (Ušinskis et al., *Sensors* 2025, 25(4), 1248, DOI: [10.3390/s25041248](https://doi.org/10.3390/s25041248)) could supply essentially no mobile-robot-navigation or SLAM examples for that category — its few radar+camera citations are automotive-perception or UAV papers, and its own worked local-navigation case study deliberately chose camera + laser-triangulation + pseudo-LiDAR over radar entirely **[RESEARCH-BASED, full paper read]**. The closest real analog found anywhere, RDynaSLAM (Zhu & Yang, 2025, DOI: [10.1007/s10846-024-02204-1](https://link.springer.com/article/10.1007/s10846-024-02204-1)), uses 4D mmWave radar Doppler to mask dynamic visual features inside ORB-SLAM3 — a genuinely adjacent technique, but built on denser 4D radar than the RMS2000 and never validated indoors on a wheeled robot with this exact sensor class **[RESEARCH-BASED]**.

The honest conclusion, carried through every downstream section of this report: **radar+camera SLAM as joint primary pose/map estimation is not feasible with the RMS2000, is not what the literature supports attempting, and this report does not recommend it.** What *is* feasible, well-supported, and already partially built in this workspace is camera-primary SLAM with radar contributing supplementary occupancy/obstacle/velocity information outside the core pose-estimation loop — detailed next.

---

## 5. Best SLAM Approach

**Recommendation: RTAB-Map (`rtabmap_ros`), consuming OAK-D RGB-D as the primary sensing modality and external wheel+IMU-fused odometry (not RTAB-Map's own internal VO) as its pose prior, with the radar's filtered point cloud as a secondary `scan_cloud` input.**

This recommendation follows directly from a six-system comparison against this robot's actual constraints. RTAB-Map is the only visual SLAM system surveyed with **full, officially released ROS 2 Jazzy support** (`sudo apt install ros-jazzy-rtabmap-ros`, version 0.23.7-1 as of June 2026, alongside Humble/Iron/Kilted/Lyrical/Rolling) **[VERIFIED]** ([ROS Index rtabmap_ros](https://index.ros.org/p/rtabmap_ros/)), native Nav2-ready occupancy-grid output, and — critically — it is **already confirmed working on this exact robot** with the OAK-D and wheel odometry via `rtab_mapping.launch.py` **[VERIFIED — direct workspace inspection]**. Its design paper explicitly targets large-scale, long-term indoor operation via appearance-based loop closure (Labbé & Michaud, *Journal of Field Robotics* 36(2), 2019, DOI: [10.1002/rob.21831](https://doi.org/10.1002/rob.21831); companion [arXiv:2403.06341](https://arxiv.org/pdf/2403.06341)), and its documented minimum requirement — "registered RGB-D or calibrated stereo images **with odometry**" — matches Sabby Robby's sensor set exactly **[VERIFIED, quoted from the paper]**.

Every alternative visual SLAM system surveyed fails at least one hard constraint for this robot. ORB-SLAM3 has no official ROS 2 package at all, only unofficial third-party Jazzy wrappers of varying quality, and produces a sparse feature map with no native occupancy grid for Nav2 **[VERIFIED repo structure / RESEARCH-BASED wrapper status]** ([UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)). VINS-Fusion and Kimera both hard-require a well-calibrated IMU — a prerequisite this robot does not confirmably have — and neither has official, Jazzy-confirmed ROS 2 support (Kimera's official ROS2 wrapper is explicitly work-in-progress) **[VERIFIED repo status]** ([HKUST-Aerial-Robotics/VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion); [MIT-SPARK/Kimera-VIO-ROS2](https://github.com/MIT-SPARK/Kimera-VIO-ROS2)). NVIDIA Isaac ROS Visual SLAM (cuVSLAM) has solid Jazzy support but hard-requires an Ampere-or-newer NVIDIA GPU — a non-starter unless this robot's onboard compute is confirmed to carry one, which was not stated **[VERIFIED GPU requirement]**. stella_vslam (OpenVSLAM's actively-maintained successor, since the original was pulled over code-similarity concerns in 2021) has no confirmed Jazzy build and no native occupancy-grid output **[VERIFIED archival event; GAP on Jazzy]** ([stella-cv/stella_vslam](https://github.com/stella-cv/stella_vslam)).

On the radar side, the survey of dedicated radar-SLAM and radar-odometry systems (RadarSLAM, CFEAR, TBV Radar SLAM, ORORA-SLAM, 4DRadarSLAM, 4D-Radar-Odom, RIO, DRO, Doppler-SLAM, RaNDT SLAM) found **zero systems with confirmed ROS 2 Jazzy support, and zero validated against a SICK RMS-class fixed-mount industrial radar** — every one targets spinning automotive scanning radar or denser 4D imaging radar **[RESEARCH-BASED, full table in SLAM survey note]**. Adopting any of them would mean porting ROS 1 research code to ROS 2, building a message adapter from `sick_scan_xd`'s output format, and accepting a real risk of underperformance given the sensing-regime mismatch — not a credible primary-SLAM path for a time-boxed thesis. This cements RTAB-Map, camera-primary, as the correct choice, with the radar question reframed as "how to feed it into RTAB-Map's secondary scan input and Nav2's costmap," addressed in Sections 12 and 17.

---

## 6. Best Sensor-Fusion Approach

**Recommendation: loosely-coupled fusion via `robot_localization`'s `ekf_node` for the odometry layer (wheel + optional IMU), combined with RTAB-Map's own graph-based loop-closure fusion of camera and (optionally) radar scan data — not a single joint state vector ingesting all four sensors, and not a tightly-coupled factor-graph backend.**

Six candidate fusion architectures were compared directly against this hardware (Fusion Architecture note, Part 1, Architectures A–F). Architecture E/A — RGB-D SLAM + wheel/IMU EKF + radar-as-costmap-only — is the only one with **zero unverified package dependencies**: every stage (`sick_scan_xd`, `depthai_ros_driver_v3`, RTAB-Map, `robot_localization`, Nav2) is a real, currently-maintained Jazzy package, confirmed above or in Section 9 **[VERIFIED]**. The alternatives each require solving an unverified problem before any fusion benefit materializes: Architecture B (radar as a velocity/motion constraint on VIO, following Doppler-SLAM/RAVE-style automotive techniques) requires extracting and validating an ego-velocity estimate from the RMS2000's sparse point cloud — real algorithm work, unverified at this sensor's resolution and at indoor walking speeds rather than vehicle speeds **[INFERENCE]**; Architecture C (a single EKF ingesting jointly-fused radar+camera perception) conflates two literature threads that are actually separate — camera+radar fusion for *object detection* is mature in automotive literature, and EKF fusion of odometry+exteroceptive sensors for *localization* is mature separately, but no source found genuinely combines them into one estimator **[RESEARCH-BASED/INFERENCE]**; Architecture D (radar-for-occupancy + camera-for-semantics in one SLAM backend) and Architecture F (a centralized factor-graph fusing all four raw sensor streams) are both real research directions but require building or adapting research-grade systems (RICH-SLAM-style radar occupancy mapping, or GTSAM-style factor-graph radar terms) from scratch for a sensor class none of the cited systems were built for — appropriate as a stretch goal, not a thesis-scope default **[INFERENCE]**.

A further, concrete reason to avoid pre-fusing everything into one filter before RTAB-Map ever sees it: this exact failure mode is already documented in RTAB-Map's own issue tracker. In GitHub issue `introlab/rtabmap_ros#913`, a user fed an EKF-fused combination of RGBD + lidar + IMU + wheel encoders into RTAB-Map and found the **fused odometry produced a worse map and more registration failures ("Not enough inliers") than RTAB-Map's own visual odometry alone** **[VERIFIED, direct issue text]**. The maintainer's own guidance (issue `#1261`) favors a two-step hand-off instead — one source computes a transform, a second (scan/ICP) step refines it — which is architecturally exactly what this report's recommendation already does: wheel+IMU EKF produces `odometry/filtered` as the pose prior, RTAB-Map's own appearance-based registration (optionally aided by the radar scan cloud) refines/corrects it, rather than asking one estimator to reconcile four raw, heterogeneous streams simultaneously **[VERIFIED mechanism; INFERENCE on architectural parallel]**.

---

## 7. Best Localization Approach

**Recommendation: a two-stage, REP-105-compliant localization architecture — `robot_localization`'s `ekf_node` owns the continuous `odom→base_link` transform (wheel + optional IMU), and RTAB-Map in localization mode (reusing a previously built map) owns the corrective, discontinuous `map→odom` transform, with Nav2's AMCL as a documented fallback if a pure 2D-scan-based localizer is ever preferred.**

REP-105 ("Coordinate Frames for Mobile Platforms") fixes this division of labor by specification: `odom→base_link` must come from an odometry source and is continuous but drift-prone, while `map→odom` must come from a separate localization component and corrects drift in discrete jumps **[VERIFIED]** ([REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)). `robot_localization`'s own `ekf.yaml` reference configuration encodes exactly this pattern (`world_frame: odom`, meaning the node owns `odom→base_link`, never `map→base_link` directly) **[VERIFIED, read directly from the package's `ros2`-branch `ekf.yaml`]** ([cra-ros-pkg/robot_localization ekf.yaml](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml)). On top of this, RTAB-Map can be re-launched without `--delete_db_on_start` against a previously built map database to operate in localization mode, publishing `/rtabmap/localization_pose` and the `map→odom` correction, using the same appearance-based loop-closure matching that built the map in the first place — this is a standard, documented `rtabmap_launch` pattern, not custom engineering **[VERIFIED — confirmed via direct workspace file and `rtabmap_launch` inspection]**. Nav2's AMCL is noted as the standard alternative (`nav2_bringup/launch/localization_launch.py`, confirmed present on disk) **[VERIFIED]**, but it requires a 2D-`LaserScan`-equivalent input — which on this robot only exists if the radar or camera depth is deliberately flattened into a synthetic scan (Section 12), making RTAB-Map's own localization mode the more natural default given the camera is already the primary sensing modality.

A localization filter-family comparison (EKF vs. UKF vs. particle filter vs. ESKF vs. factor-graph) independently confirms the EKF choice for the odometry layer specifically. EKF and UKF "perform comparably well" on real mobile-robot data because the nonlinearities in a differential-drive kinematic model at modest indoor speeds are not severe enough to make UKF's extra Jacobian-free precision worth its materially higher computational cost **[RESEARCH-BASED]** ([Mobile robot localization via EKF and UKF comparison, ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0921889015001517); [EKF/UKF/particle-filter evaluation, Wiley 2020](https://onlinelibrary.wiley.com/doi/10.1155/2020/8898672)). Particle filters are a better match for *global* relocalization (AMCL's actual job) than for the continuous odometry-fusion role `robot_localization` fills **[INFERENCE]**. ESKF's main advantage — tight, orientation-error-aware IMU coupling — is least useful here precisely because this robot's one IMU candidate is of unconfirmed, likely-degraded quality, so ESKF's strength does not offset Sabby Robby's actual weak point **[INFERENCE]**. `robot_localization`'s own package status for Jazzy is confirmed current (v3.8.3, "MAINTAINED"/"RELEASED") **[VERIFIED]** ([index.ros.org robot_localization](https://index.ros.org/p/robot_localization/)).

---

## 8. Best Nav2 Architecture

The full Nav2 pipeline, stage by stage, with each node's role and the package that implements it:

```
SICK RMS2000 (sick_scan_xd) ──► radar processing (Sec. 12) ──┬─► dynamic-obstacle costmap layer (velocity-aware)
                                                                └─► filtered scan_cloud (supplementary) ──► RTAB-Map
OAK-D (depthai_ros_driver_v3) ──► RTAB-Map (RGB-D SLAM, primary) ─┬─► map (occupancy grid) ──► Nav2 static layer
                                                                    └─► depth-derived obstacles ──► Nav2 obstacle/voxel layer
AS5047P + VESC6 wheel odometry ──┐
VESC6 IMU (gated, conditional) ──┼─► robot_localization ekf_node ──► /odometry/filtered, odom→base_link TF
                                  │
RTAB-Map (localization mode) ────┴──────────────────────────────► map→odom TF
                                                                            │
map + localization + costmaps ──► Nav2 bt_navigator ──► planner_server (NavFn, global plan)
                                                      ──► controller_server (Regulated Pure Pursuit, local control) ──► /cmd_vel
                                                      ──► behavior_server (recoveries: spin, backup, wait)
/cmd_vel ──► diff_drive_bridge ──► per-wheel VESC ERPM commands ──► VESC6 controllers ──► wheels
```
**[INFERENCE — standard Nav2 reference architecture applied to this robot's confirmed, named components; each individual node role is separately VERIFIED above and in Section 9.]**

Nav2 has an official, actively developed Jazzy documentation and API branch (`docs.nav2.org/jazzy/...`, `api.nav2.org/jazzy/...`), installed via `ros-jazzy-navigation2`/`ros-jazzy-nav2-bringup`, and `nav2_bringup`, `nav2_amcl`, `nav2_planner`, `nav2_controller`, `nav2_bt_navigator`, `nav2_costmap_2d`, `nav2_smac_planner`, `nav2_mppi_controller`, and `nav2_collision_monitor` are all confirmed installed in this workspace **[VERIFIED]** ([Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/); direct workspace inspection). A historical GitHub issue noted Nav2 Jazzy binaries once lagged source availability **[RESEARCH-BASED]** ([Issue #4519](https://github.com/ros-navigation/navigation2/issues/4519)) — worth a quick `apt`-status check at implementation time, but not a blocker given the direct confirmation that `nav2_bringup` is already installed on this machine.

The one Nav2-architecture question specific to this robot's hardware — whether the RMS2000 can feed Nav2's costmap layers directly — has a clear, specific answer developed fully in Section 20: **no, not directly and not advisably.** `range_sensor_layer` is a physical mismatch (it models a single-beam sonar/IR cone from `sensor_msgs/Range`, while the RMS2000 is a multi-point-per-cycle scanning radar) **[VERIFIED layer design + INFERENCE on mismatch]** ([range_sensor_layer.cpp source](https://github.com/ros-navigation/navigation2/blob/main/nav2_costmap_2d/plugins/range_sensor_layer.cpp)); `obstacle_layer`/`voxel_layer` will technically accept the radar's `PointCloud2` output but doing so without first clustering/filtering the sparse, noisy raw returns risks seeding the costmap with transient clutter **[VERIFIED message compatibility + INFERENCE on advisability]**. The correct path is the intermediate processing pipeline in Section 12, feeding a purpose-built dynamic-obstacle costmap layer in the pattern of the real, existing `polymathrobotics/radar_layer` Nav2 plugin (Jazzy compatibility unconfirmed — a direct dependency check is required before adoption) **[VERIFIED plugin exists; GAP on Jazzy support]** ([polymathrobotics/radar_layer](https://github.com/polymathrobotics/radar_layer)).

---

## 9. Recommended ROS2 Packages

| Role | Package | Jazzy status |
|---|---|---|
| Radar driver | `sick_scan_xd` (SICKAG) | **[VERIFIED]** Official Jazzy docs/release (v3.9.0, 2026-05-27); explicitly lists RMS2000 support ([docs.ros.org](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html); [ROS Index](https://index.ros.org/p/sick_scan_xd/)) — already present in `~/vesc_ws/src` |
| Camera driver | `depthai_ros_driver` / `depthai-ros` v3 (Luxonis) | **[VERIFIED]** Jazzy release v3.4.0, installed as `ros-jazzy-depthai-ros-v3`, confirmed present at `/opt/ros/jazzy/share/depthai_ros_driver` ([ROS Index](https://index.ros.org/p/depthai_ros_driver/)) |
| Wheel/motor driver | `vesc_driver`, `vesc_ackermann`, `vesc_msgs` (f1tenth lineage) + this repo's custom `ros2_vesc_drv`, `my_robot_controller`, `odometry_estimator` | **[VERIFIED]** — already present and functioning at the driver level per direct source inspection |
| Visual SLAM | `rtabmap_ros` / `rtabmap_launch` (introlab) | **[VERIFIED]** Official Jazzy binary (`ros-jazzy-rtabmap-ros`, v0.23.7-1, updated 2026-10-02); already partially wired in this workspace's `rtab_mapping.launch.py` ([ROS Index](https://index.ros.org/p/rtabmap_ros/)) |
| Sensor fusion (EKF) | `robot_localization` (cra-ros-pkg) | **[VERIFIED]** Jazzy v3.8.3, "MAINTAINED"/"RELEASED"; correct official repo is `cra-ros-pkg/robot_localization`, **not** `cra-ricsai/robot_localization` as sometimes guessed ([ROS Index](https://index.ros.org/p/robot_localization/); [GitHub jazzy-devel branch](https://github.com/cra-ros-pkg/robot_localization/tree/jazzy-devel)) |
| Navigation stack | `navigation2` / `nav2_bringup` | **[VERIFIED]** Jazzy v1.3.13, updated 2026-09-28; all standard planner/controller/costmap sub-packages confirmed installed ([ROS Index](https://index.ros.org/p/navigation2/)) |
| 2D occupancy alt. SLAM | `slam_toolbox` | **[VERIFIED]** installed in this workspace; already wrapped by `slam_only_test.launch.py` |
| TF | `tf2_ros`, `tf2_tools` (`ros2/geometry2`) | **[VERIFIED]** core, ships with every ROS 2 Jazzy install (v0.36.23) ([ROS Index](https://index.ros.org/p/tf2_ros/)) |
| Point-cloud processing | `pcl_ros` / `perception_pcl`, `point_cloud_transport` | **[VERIFIED]** Jazzy releases current (`pcl_ros` v2.6.5; `point_cloud_transport` v4.0.9) ([ROS Index pcl_ros](https://index.ros.org/p/pcl_ros/); [ROS Index point_cloud_transport](https://index.ros.org/p/point_cloud_transport/)) |
| Point cloud → LaserScan | `pointcloud_to_laserscan` (ros-perception) | **[VERIFIED]** real, maintained Jazzy package (v2.0.2) but **not currently installed** — `sudo apt install ros-jazzy-pointcloud-to-laserscan` required |
| Sensor time sync | `message_filters` (`ApproximateTimeSynchronizer`) | **[VERIFIED]** core, Jazzy v4.11.17, updated 2026-09-04 ([ROS Index](https://index.ros.org/p/message_filters/)) |
| Radar msg types | `radar_msgs` (defines `RadarReturn`/`RadarScan`/`RadarTrack`/`RadarTracks`) | **[VERIFIED]** released across Jazzy et al.; message definitions only, no processing code ([ROS Index](https://index.ros.org/p/radar_msgs/)) |
| Camera object detection | `mgonzs13/yolo_ros` (Ultralytics YOLOv8–v12) | **[VERIFIED]** explicit Jazzy CI badge, ONNX-runtime-based, no Python/ultralytics runtime dependency ([GitHub](https://github.com/mgonzs13/yolo_ros)) — recommended over `ultralytics_ros` (Jazzy CI unconfirmed) |
| Radar-to-costmap plugin | `polymathrobotics/radar_layer` | **[VERIFIED exists]**, consumes pre-clustered `ObstacleArray` tracks (from `navigation2_dynamic`); **[GAP]** Jazzy compatibility not confirmed from its README — verify `package.xml`/CI before adopting |
| Radar/camera-radar-LiDAR calibration (if attempted) | `UniBwTAS/sensor_calib_tas` | **[VERIFIED exists, builds for ROS 2 Jazzy]**, but young/low-adoption (12 stars) — treat as promising, unproven at scale ([GitHub](https://github.com/UniBwTAS/sensor_calib_tas)) |
| Radar clustering/tracking | *(no dedicated package exists)* | **[CONFIRMED GAP]** — custom node required (Section 12); `radar_msgs` supplies only message types, not algorithms |

Explicitly **not recommended**: TEB local planner (no official Jazzy/ROS 2 release exists; only unofficial community forks) **[VERIFIED absence]** ([teb_local_planner ROS Index](https://index.ros.org/r/teb_local_planner/); [Issue #931](https://github.com/ros-navigation/navigation2/issues/931)); Kalibr for camera-IMU calibration (no confirmed native ROS 2 Jazzy release — build-from-source/separate-environment tool) **[GAP]**; any of the dedicated radar-SLAM repositories surveyed in Section 5 (none have Jazzy support or RMS2000 validation).

---

## 10. Recommended TF Tree

Per REP-105, the frame chain is fixed as `(earth →) map → odom → base_link`, with publishing responsibility split between a localization component (`map→odom`, discrete corrections) and an odometry source (`odom→base_link`, continuous) **[VERIFIED]** ([REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)). REP-103 fixes the body-frame convention (x-forward, y-left, z-up) and defines a separate `_optical`-suffixed convention (z-forward, x-right, y-down) specifically for camera/optical frames **[VERIFIED]** ([REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)).

```
map
 └── odom
      └── base_link  (or base_footprint, per the robot's existing URDF convention)
           ├── radar_link                          (static, URDF/robot_state_publisher)
           ├── imu_link                             (static, if VESC6 IMU is used)
           ├── camera_link                          (static, URDF/robot_state_publisher)
           │     └── camera_optical_frame           (static, fixed rotation only — see Gap below)
           ├── left_wheel_link                       (dynamic, joint-state driven)
           └── right_wheel_link                      (dynamic, joint-state driven)
```

| Transform | Static/Dynamic | Publisher |
|---|---|---|
| `map` → `odom` | Dynamic, discrete corrections | RTAB-Map (localization mode) — per REP-105 this is the localizer's job, not a sensor driver **[VERIFIED mechanism]** |
| `odom` → `base_link` | Dynamic, continuous | `robot_localization`'s `ekf_node`, fusing AS5047P-derived wheel odometry (+ optional gated IMU) **[VERIFIED mechanism; PROPOSED tool choice]** |
| `base_link` → `radar_link` | Static | `robot_state_publisher` from URDF (measured/CAD offset); `custom_radar.launch` currently sets `publish_tf:=false`, so **this transform must come from the URDF or it will be missing entirely** **[VERIFIED — real gap in the existing launch config]** |
| `base_link` → `imu_link` | Static | `robot_state_publisher` from URDF; ensure the VESC driver's `sensor_msgs/Imu` `frame_id` matches `imu_link` |
| `base_link` → `camera_link` | Static | `robot_state_publisher` from URDF (measured/CAD offset for the OAK-D housing) |
| `camera_link` → `camera_optical_frame` | Static, rotation-only | **[GAP]** Unconfirmed whether `depthai_ros_driver` auto-publishes this internally or expects it from the URDF — check the driver's `i_publish_tf_from_calibration`-style parameters directly before duplicating it in both places, which would create a TF conflict |
| `base_link` → wheel/encoder frames | Dynamic (if modeled as joints) | `robot_state_publisher`, driven by `/joint_states` from the AS5047P-reading node; a literal `encoder_link` TF frame is not required — the encoder value is more naturally consumed directly by the odometry node than published as its own frame **[INFERENCE]** |

This robot's existing xacro already encodes concrete, re-checkable values worth flagging here rather than trusting blind: `radar.xacro` sets the radar's joint at `xyz="0.32 0 0.060" rpy="0 0.436 0"` (~25° downward/forward tilt) **[VERIFIED from source]** — confirm this matches the physical mount angle by hand, since a wrong tilt here silently corrupts every downstream fusion result. For a single-computer robot, all static transforms can be bundled into one URDF/xacro served by a single `robot_state_publisher` instance; there is no need for per-sensor `static_transform_publisher` processes except as a bring-up debugging shortcut **[INFERENCE]**. Validate the live tree with `ros2 run tf2_tools view_frames` (a 5 s listen window producing `frames.pdf`) and `ros2 run tf2_ros tf2_echo base_link radar`, cross-checked against hand measurements **[VERIFIED commands]**.

---

## 11. Recommended ROS2 Topics

| Topic | Type | Publisher | Role |
|---|---|---|---|
| `/radar` | `sick_scan_xd/RadarScan` (custom) | `sick_scan_xd` | Full radar message (targets + tracked objects) |
| `/cloud_radar_rawtarget` | `sensor_msgs/PointCloud2` (x, y, z, vrad, amplitude) | `sick_scan_xd` | Raw, unfiltered radar detections — **[VERIFIED fields via driver docs]**; this workspace's `custom_radar.launch` already names this topic |
| `/cloud_radar_track` | `sensor_msgs/PointCloud2` / `RadarObject[]` | `sick_scan_xd` | Sensor's own internally tracked/filtered objects — prefer this over raw targets for dynamic-obstacle gating (Section 20) |
| `/radar_scan_filtered` | `sensor_msgs/PointCloud2` | custom filter node (Section 12) | Amplitude/Doppler-gated, clustered radar points, supplementary input to RTAB-Map's `scan_cloud` |
| `/radar_tracks` | custom `ObstacleArray`-style msg | custom clustering node (Section 12/20) | Centroid + velocity + covariance per dynamic cluster, feeding the Nav2 dynamic-obstacle costmap layer |
| `/oak/rgb/image_rect`, `/oak/rgb/camera_info` | `sensor_msgs/Image`, `CameraInfo` | `depthai_ros_driver` | Primary RGB input to RTAB-Map and YOLO |
| `/oak/stereo/image_raw`, `/oak/stereo/camera_info` | `sensor_msgs/Image`, `CameraInfo` | `depthai_ros_driver` | Depth input to RTAB-Map |
| `/oak/points` | `sensor_msgs/PointCloud2` | `depthai_ros_driver` (`rgbd_pcl.launch.py`) | Registered RGB-D point cloud, optional |
| `/left/sensors/core`, `/right/sensors/core` | `vesc_msgs/VescStateStamped` | `vesc_driver` (×2) | Raw per-wheel VESC telemetry |
| `/odom` | `nav_msgs/Odometry` | `odometry_estimator` | Raw wheel-derived odometry (vx, vyaw) |
| `/vesc/imu/data` (if validated) | `sensor_msgs/Imu` | VESC driver's `sensors/imu/raw` | Gated `vyaw`-only input to the EKF |
| `/odometry/filtered` | `nav_msgs/Odometry` | `robot_localization` `ekf_node` | Fused, continuous `odom`-frame estimate; RTAB-Map's external odometry input |
| `/rtabmap/mapData`, `/rtabmap/mapGraph` | `rtabmap_msgs/*` | `rtabmap` node | Pose graph |
| `/map` | `nav_msgs/OccupancyGrid` | `rtabmap` / `slam_toolbox` | 2D occupancy grid for Nav2 |
| `/rtabmap/localization_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `rtabmap` (localization mode) | Feeds `map→odom` correction |
| `/scan` (optional) | `sensor_msgs/LaserScan` | `pointcloud_to_laserscan`, from camera depth **only, never from radar** (Section 12) | AMCL/costmap-compatible flattened scan if needed |
| `/global_costmap/costmap`, `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | Nav2 `costmap_2d` | Planning inputs |
| `/goal_pose` | `geometry_msgs/PoseStamped` | operator / `nav2_simple_commander` | Navigation goal |
| `/plan`, `/local_plan` | `nav_msgs/Path` | `planner_server`, `controller_server` | Global/local plans |
| `/cmd_vel` | `geometry_msgs/Twist` | `controller_server` | Output to `diff_drive_bridge` |
| `/left/commands/motor/speed`, `/right/commands/motor/speed` | `std_msgs/Float64` (ERPM) | `diff_drive_bridge` | Final actuation command to the VESC6 units |

---

## 12. Radar Processing Pipeline

Raw RMS2000 output cannot be used as-is for either SLAM-supplementary or costmap purposes; it requires a dedicated processing chain, all of it **[PROPOSED IMPLEMENTATION]** built on **[VERIFIED]** driver primitives, since no off-the-shelf radar clustering/tracking package exists for ROS 2 **[CONFIRMED GAP]** (ROS2 Package Catalog, Categories 4 and 10).

1. **Acquisition**: `sick_scan_xd` with `transmit_raw_targets:=true` (and/or `transmit_objects:=true` for the sensor's own onboard tracking) publishes `PointCloud2 {x, y, z, vrad, amplitude}` on `/cloud_radar_rawtarget` **[VERIFIED driver capability]** ([sick_scan_xd README](https://raw.githubusercontent.com/SICKAG/sick_scan_xd/develop/README.md)). Evaluate both raw-target and onboard-object modes before committing to a custom pipeline, since onboard tracking may already perform steps 2–4 in firmware.
2. **Amplitude/SNR gating**: drop low-amplitude returns likely to be clutter, using the `amplitude` field already present in the message **[PROPOSED IMPLEMENTATION]**.
3. **Static/dynamic split via Doppler**: threshold `vrad` (radial velocity) near zero to separate static structure (walls, furniture) from moving returns (people, carts) — a documented technique in radar point-cloud-processing research (sliding-window + Doppler-gated DBSCAN) **[RESEARCH-BASED]** ([A Point-cloud Clustering & Tracking Algorithm for Radar Interferometry, arXiv:2406.00962](https://arxiv.org/abs/2406.00962)).
4. **Clustering**: DBSCAN (the most commonly documented choice in the radar-clustering literature) groups sparse points into obstacle-sized clusters, suppressing single-point noise hits that never form a persistent cluster **[RESEARCH-BASED]**.
5. **Coordinate transform**: transform clustered detections from `radar_link` into `base_link`/`odom` via the static TF published in Section 10 **[INFERENCE, standard ROS 2 practice]**.
6. **Two downstream branches**:
   - **Dynamic branch** → per-cluster centroid, mean radial velocity, and rough covariance, published as a custom "radar track" message ideally matching the `ObstacleArray` schema the real `radar_layer` Nav2 plugin already consumes, for direct reuse **[PROPOSED IMPLEMENTATION]**.
   - **Static branch** → a filtered, optionally multi-frame-accumulated `PointCloud2` (since a single RMS2000 frame is almost certainly too sparse for ray-tracing-based occupancy inference) republished as `/radar_scan_filtered`, fed into RTAB-Map's `subscribe_scan_cloud` as a supplementary occupancy-grid contributor (Section 17) **[PROPOSED IMPLEMENTATION]**.

**What must never happen in this pipeline**: flattening `/cloud_radar_rawtarget` into a synthetic `sensor_msgs/LaserScan` as a primary representation. `LaserScan` assumes a fixed `angle_increment` and a continuously populated `ranges[]` array; with only ~8 real angular bins across the RMS2000's aperture, a "LaserScan" built this way would be mostly fabricated max-range filler, and no prior art validates this conversion for FMCW radar **[VERIFIED message semantics + INFERENCE on consequence]** (Sensor Capabilities note, Key Question 2). If a flattened 2D scan is ever genuinely needed (e.g., to feed AMCL), it must come from the **camera's** depth data via `depthimage_to_laserscan`, not from radar.

---

## 13. Camera Processing Pipeline

1. **Driver bring-up**: `depthai_ros_driver_v3` via `camera.launch.py` (RGB+depth), `rgbd_pcl.launch.py` (adds a registered point cloud), or `camera_as_part_of_a_robot.launch.py` (integrates into an existing robot TF tree) — all confirmed present on disk in this workspace's installed `depthai_ros_driver` share directory **[VERIFIED]**. The repo's own `config/oak_rgbd_params.yaml` already sets `i_fps: 20.0` for RGB and stereo and clips depth to a 0.3–4.0 m window (`i_threshold_filter_min_range: 300` / `i_threshold_filter_max_range: 4000` mm) **[VERIFIED config values]** — verify this window is actually sufficient for the robot's intended obstacle-detection distances before relying on it.
2. **Rectification/alignment**: use `/oak/rgb/image_rect` (not raw) and confirm `i_align_depth: true` is actually taking effect by visually checking RGB/depth registration.
3. **Depth quality triage**: large depth holes on low-texture or reflective surfaces are an *expected* active-stereo limitation, not a bug — re-run DepthAI's own calibration tool (`calibration.launch.py`, confirmed present) if the stereo pair looks geometrically misaligned after re-mounting, and enable `i_enable_temporal_filter`/decimation filtering (currently disabled in the repo's config) if depth noise, not holes, is the dominant problem **[VERIFIED config state]**.
4. **Primary SLAM consumption**: feed `/oak/rgb/image_rect`, `/oak/stereo/image_raw`, `/oak/rgb/camera_info` into RTAB-Map with `approx_sync:=true` and RTAB-Map's own `visual_odometry:=false` (the repo's existing pattern — RTAB-Map performs mapping/loop-closure, not its own odometry; external `/odometry/filtered` supplies the pose prior) **[VERIFIED config value / INFERENCE on interaction]**, matching a documented, official pattern (Luxonis's own published guide, "Visual SLAM Using Wheel Odometry and Luxonis OAK-D Pro on ROS 2," builds exactly this configuration against an iRobot Create 3 base) **[RESEARCH-BASED]**.
5. **Secondary consumption — dynamic obstacles**: `/oak/rgb/image_rect` → `mgonzs13/yolo_ros` (Jazzy-confirmed Ultralytics YOLO wrapper) for "person"-class detection → back-project detected bounding boxes into 3D using the aligned depth map → person position (and semantic class) in `base_link` frame, for fusion with radar tracks (Section 20) **[VERIFIED package capability; PROPOSED IMPLEMENTATION for the back-projection/fusion step]**.
6. **Degraded-condition flagging**: treat an abrupt, large increase in invalid-depth-pixel fraction (direct sun/IR glare) as a camera-health flag and down-weight camera-derived obstacle input until it clears, per Section 26's failure-handling table **[PROPOSED IMPLEMENTATION]**.

---

## 14. Radar-Camera Calibration

**There is no standard ROS 2 package for radar-camera extrinsic calibration, analogous to `camera_calibration` for camera intrinsics — this is an active automotive-research problem, not a solved one, and this report does not pretend otherwise.**

For **camera intrinsics**, the picture is mature: the OAK-D ships a factory stereo/mono calibration in onboard EEPROM that Luxonis describes as generally "optimal," and the Jazzy `camera_calibration` package provides `cameracalibrator` for monocular and stereo re-calibration via a checkerboard target if the factory calibration proves inadequate on a given unit (a documented, real failure mode — see cited GitHub issues) **[VERIFIED tool; RESEARCH-BASED on factory-calibration reliability]** ([Monocular Calibration Tutorial](https://docs.ros.org/en/ros2_packages/jazzy/api/camera_calibration/doc/tutorial_mono.html); [Luxonis Depth Accuracy docs](https://docs.luxonis.com/hardware/platform/depth/depth-accuracy); [GitHub luxonis/depthai-viewer#54](https://github.com/luxonis/depthai-viewer/issues/54)). Start with the factory calibration; keep `cameracalibrator` as cheap insurance if reprojection or depth error looks high in practice **[INFERENCE]**.

For **radar↔camera extrinsic**, the honest assessment is that no turnkey tool exists. Corner reflectors (trihedral metal targets) are the standard radar-visible calibration target in the literature, because they return strong, localizable detections that ordinary objects do not **[RESEARCH-BASED]** ([arXiv:1812.11445](https://arxiv.org/pdf/1812.11445); [arXiv:2507.19829](https://arxiv.org/pdf/2507.19829)). The most concrete published method, Cheng, Sengupta & Cao's single-corner-reflector + PnP/RANSAC/Levenberg-Marquardt approach, reports an average reprojection error of 15.31 pixels **[RESEARCH-BASED]** ([arXiv:2307.15264](https://arxiv.org/abs/2307.15264)). Two real, ROS-native tools were found — `UniBwTAS/sensor_calib_tas` (builds for ROS 2 Jazzy directly, includes a radar Doppler simulator and a `radar_target_detection` package, but is young and low-adoption at 12 stars) and `tudelft-iv/multi_sensor_calibration` (ROS 1 only, 556 stars, tied to a peer-reviewed ICRA 2019 paper) **[VERIFIED tool existence]** ([UniBwTAS/sensor_calib_tas](https://github.com/UniBwTAS/sensor_calib_tas); [tudelft-iv/multi_sensor_calibration](https://github.com/tudelft-iv/multi_sensor_calibration)) — neither validated against the RMS2000 specifically.

**Recommended tiered procedure [PROPOSED IMPLEMENTATION]**: (1) measure the rigid radar-to-base and camera-to-base offsets by hand (calipers/CAD) as the baseline — this is adequate for every other sensor-to-base pair on this robot, since those are pure mechanical offsets with no correspondence-matching problem **[INFERENCE]**; (2) if calibration accuracy is a graded deliverable, implement a simplified single-corner-reflector + OpenCV PnP refinement following Cheng/Sengupta/Cao; (3) validate qualitatively by checking that a radar detection of a known object (e.g., a person at a measured position) projects to the expected pixel location in the camera image. One concrete reason not to over-invest here: the RMS2000's own angular accuracy is only ~1.5° with 15° resolution, so sub-degree hand-eye calibration precision claimed in some automotive papers (down to 0.02° rotation error) may exceed what this sensor's own measurement resolution can usefully exploit **[INFERENCE from VERIFIED datasheet figures]**.

Miscalibration here is not a cosmetic problem: it degrades geometrically. Every point a miscalibrated sensor reports is displaced by a fixed rigid-body error before being composed with other sensors' data or the robot's changing pose, which produces exactly the "doubled obstacle" artifact seen when the same physical object is observed from two robot headings and projects to two different map locations, and the same bias is absorbed by SLAM/EKF estimators as if it were real pose error, producing steady drift **[RESEARCH-BASED mechanism; INFERENCE on the specific doubled-obstacle explanation]** ([RC-AutoCalib, arXiv:2505.22427](https://arxiv.org/html/2505.22427v1); [Incorporating Point Uncertainty in Radar SLAM](https://www.researchgate.net/publication/387831296_Incorporating_Point_Uncertainty_in_Radar_SLAM)). **GAP**: no primary paper quantifies "X° of radar-camera miscalibration → Y cm of map drift" for a setup resembling this one; the mechanism is well-supported, the magnitude is not.

---

## 15. Time Synchronization

All three non-trivial sensors on this robot — SICK radar over Ethernet, OAK-D over USB, encoder/VESC data over serial — rely on **software/host-side timestamping, not a shared hardware clock**, making driver-introduced latency variance, not clock disagreement, the real synchronization risk **[VERIFIED for the radar and camera drivers; INFERENCE for the encoder/VESC serial path]**.

`sick_scan_xd` timestamps packets against system time on arrival and implements a "SoftwarePLL" that estimates the sensor's internal tick-to-system-time relationship for a corrected timestamp — software timestamping with correction, not true PTP hardware timestamping **[VERIFIED]** ([sick_scan_xd GitHub](https://github.com/SICKAG/sick_scan_xd/tree/develop)). Nothing in the public RMS2000 datasheet indicates PTP hardware timestamping support, and the sensor's own measurement-to-telegram latency is unquantified in the public manual **[VERIFIED absence; GAP]** ([RMS2831C-636111 datasheet](https://www.sick.com/media/pdf/2/82/282/dataSheet_RMS2831C-636111_1129088_en.pdf)). `depthai-ros` has documented, reported timestamp-accuracy issues ("Inaccurate OAK-D PoE Timestamps," frames reported older than a previously received one); its own internal `Sync` node aligns multiple camera-internal streams to each other, but not to the ROS host clock used by other sensors **[VERIFIED issue reports]** ([GitHub depthai-ros#314](https://github.com/luxonis/depthai-ros/issues/314); [#53](https://github.com/luxonis/depthai-ros/issues/53)). AS5047P/VESC6 serial telemetry is almost certainly software-timestamped at parse time, since neither vendor documents a hardware-timestamped interface — this is an **inference from absence of a hardware-timestamping claim, not a positive confirmation**, and should be verified against the exact driver in use **[INFERENCE, explicitly flagged as such]**.

**Recommendation**: use `message_filters::sync_policies::ApproximateTime` (never `ExactTime`) for any radar+camera pairing, since their clocks and rates will never align exactly **[VERIFIED tool]** ([message_filters Jazzy docs](https://docs.ros.org/en/ros2_packages/jazzy/api/message_filters/message_filters.html)). RTAB-Map's own `approx_sync` parameter follows the same reasoning, with community practice around a 0.05 s (50 ms) slop as a starting point for RGB-D-class data — **this specific figure is RESEARCH-BASED community practice, not independently re-verified against a canonical RTAB-Map wiki page in this research pass (the official page was blocked by bot protection), and should be spot-checked** **[RESEARCH-BASED; GAP on primary-source re-verification]**. Because the RMS2000's actual output rate in Hz was not found in any public source, a **[PROPOSED IMPLEMENTATION]** conservative starting point is `queue_size≈10`, `slop≈0.1 s`, tightened empirically from a recorded rosbag once the radar's real publish rate is measured with `ros2 topic hz`. Quantitatively, at 0.5 m/s a 50 ms mismatch implies ~2.5 cm of positional disagreement between what a radar detection and a camera frame each imply about the robot's "true" position; at 1 m/s and 100 ms, ~10 cm — comparable to the calibration errors in Section 14, meaning there is limited value tightening timestamp sync far below the precision already set by the hand-measured/PnP-refined extrinsic **[INFERENCE — simple speed×time arithmetic, not an independently cited number]**.

NTP/PTP matters only across independent clocks on separate networked computers; if (as inferred, but **not definitively confirmed — GAP**) Sabby Robby runs all drivers on one onboard computer sharing one system clock, PTP/NTP is unnecessary for intra-robot sync, and `message_filters`' slop parameter is the correct tool for the real problem (latency variance) **[INFERENCE]**. This should be confirmed against the robot's actual compute architecture before being treated as settled; if a second onboard or offboard computer ever publishes into the same TF/fusion pipeline, `chrony`-based NTP (or PTP for sub-ms needs) becomes necessary, following the pattern Clearpath Robotics documents for multi-computer robots **[RESEARCH-BASED]** ([Clearpath NTP docs](https://docs.clearpathrobotics.com/docs/ros/networking/ntp/)).

---

## 16. EKF/UKF/Robot Localization Design

**Recommendation: a single `ekf_node` instance (not UKF — Section 7 justifies this), `world_frame: odom`, `two_d_mode: true`, fusing wheel odometry as the mandatory backbone and treating IMU and any future radar-velocity input as individually enable/disable-able, each requiring empirical validation before being trusted.**

### Wheel encoders (AS5047P) → `odom0`
Contribute reliable short-term `vx`/`vyaw`; wheel slip is the known degradation mode this filter exists partly to bound. Position fields are deliberately **disabled** — feeding wheel odometry's own integrated position back as a measurement is circular, since the filter's job is to produce a *better* position than raw wheel odometry alone, mirroring the official `ekf.yaml` example's own choice to enable `vx`/`vyaw` rather than absolute x/y **[VERIFIED package convention; PROPOSED IMPLEMENTATION for this robot's specific config]**:
```yaml
odom0: /odom
odom0_config: [false, false, false,   false, false, false,
               true,  false, false,   false, false, true,
               false, false, false]
odom0_differential: false
odom0_relative: false
odom0_queue_size: 10
odom0_nodelay: true
```

### VESC6 onboard IMU → `imu0`, conditional
Treated as **untrustworthy until bench-verified**: no VESC6 datasheet or empirical noise characterization (Allan variance, bias stability, measured RMS noise) was found; low-cost MEMS IMUs of the MPU9250 class are documented to suffer electrical/vibration-induced noise and gyro drift **[RESEARCH-BASED generic chip-class behavior]** ([MPU6050-class noise discussion](https://forum.arduino.cc/t/mpu6050-vibration-noise-filtering-dlpf-and-kalman-filter/898227)), and this specific chip sits on a motor-controller PCB next to a spinning BLDC motor — a harsher-than-typical vibration/EMI environment **[INFERENCE]**. Accelerometer fields must never be enabled; if used at all, enable only `vyaw` with a conservatively large rejection threshold, validated against wheel-odometry-derived yaw over a known bench rotation first:
```yaml
imu0: /vesc/imu/data
imu0_config: [false, false, false,   false, false, false,
              false, false, false,   false, false, true,
              false, false, false]
imu0_differential: false
imu0_relative: true
imu0_remove_gravitational_acceleration: true
imu0_queue_size: 10
```
If bench testing shows the gyro unusably noisy or biased, the correct, fully supported fallback is to **omit `imu0` entirely** — `robot_localization` fuses cleanly with whatever subset of sensor slots is configured **[VERIFIED package design]**.

### Radar-derived velocity → `twist0`, strictly optional, never position
If an ego-velocity extraction stage is ever built (explicitly a stretch goal, not required for the primary architecture), it must enter as **velocity only**, with position-related config entries left `false`, because the RMS2000's 15° angular resolution and sparse indoor returns are too coarse for position-level corrections, while Doppler/range-rate is a direct, geometrically simple measurement largely independent of angular resolution — the single clearest, most load-bearing physical conclusion in this entire research effort **[VERIFIED physics + INFERENCE on EKF design consequence]**:
```yaml
twist0: /radar/ego_velocity
twist0_config: [false, false, false,  false, false, false,
                true,  false, false,  false, false, false,
                false, false, false]
twist0_queue_size: 5
```
No off-the-shelf package computes ego-velocity from `sick_scan_xd`'s output — this would be custom Doppler-weighted least-squares work, analogous to the RAVE paper's method, and the RMS2000's suitability for this role (versus the denser automotive radars every cited ego-velocity paper uses) is itself unverified **[CONFIRMED GAP]**. The defensible default, if this work is not completed in time, is to **omit radar from the EKF entirely**.

### Frame configuration
```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true        # deliberate deviation from the stock example — indoor, floor-bound robot
    sensor_timeout: 0.1
    world_frame: odom        # this EKF owns odom->base_link, never map->odom (REP-105)
    odom_frame: odom
    base_link_frame: base_link
    map_frame: map
```
**[VERIFIED against REP-105 and `robot_localization`'s own `ros2`-branch `ekf.yaml`]** ([ekf.yaml source](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml)). Output: `/odometry/filtered` and the `odom→base_link` TF — the exact topic RTAB-Map should consume as its external odometry input (**[GAP]**: the precise multi-source wiring between RTAB-Map's own internal odometry mode and this EKF's output was not resolved in the underlying research and should be settled against RTAB-Map's ROS 2 integration docs directly before implementation).

---

## 17. SLAM Pipeline

```
OAK-D RGB-D ──► depthai_ros_driver_v3 ──► /oak/rgb/image_rect, /oak/stereo/image_raw, /oak/rgb/camera_info
                                                        │
AS5047P/VESC6 wheel odom ──► odometry_estimator ──► /odom ──► robot_localization ekf_node ──► /odometry/filtered
                                                                                                      │
SICK RMS2000 ──► sick_scan_xd ──► radar processing (Sec. 12) ──► /radar_scan_filtered (supplementary)
                                                                                                      │
                     rtabmap_ros (rgb + depth + camera_info + /odometry/filtered + /radar_scan_filtered, approx_sync:=true)
                                                        │
                                   ┌────────────────────┴────────────────────┐
                                   ▼                                         ▼
                      /map (nav_msgs/OccupancyGrid)              /rtabmap/mapData, mapGraph (pose graph)
```
**[PROPOSED IMPLEMENTATION, built from VERIFIED package capabilities]**

RTAB-Map's own source confirms a critical mechanism this pipeline depends on: feeding `PointCloud2` data via `subscribe_scan_cloud:=true` does **not** limit it to 3D accumulation/ICP — it directly drives 2D occupancy-grid generation. Reading `CoreWrapper.cpp` on the live `ros2` branch shows that as soon as `subscribe_scan_cloud` is true, RTAB-Map automatically sets `Grid/Sensor` to `0` ("laser scan") rather than its default `1` ("depth image"), with an explicit log message stating "the occupancy grid map will be constructed from laser scans" **[VERIFIED, read directly from source]** ([CoreWrapper.cpp](https://github.com/introlab/rtabmap_ros); corroborated by [Parameters.h `Grid/Sensor` definition](https://github.com/introlab/rtabmap)). This is exactly the mechanism the recommended architecture exploits to let radar supplement the camera's occupancy-grid construction in corridors — but RTAB-Map has **no radar-specific logic**: it treats whatever arrives on `scan_cloud` as if it were lidar, with no built-in multipath/clutter rejection, which is why the filtering in Section 12 must happen upstream, not inside RTAB-Map **[VERIFIED mechanism + INFERENCE on implication]**.

A direct GitHub search of `introlab/rtabmap` and `introlab/rtabmap_ros` for "radar" turned up **zero genuine RF-radar precedents** — the only two hits used "radar" as a mistranslation of "lidar" (one from a non-native-English speaker's issue text) **[VERIFIED by direct inspection of both issues]**. This confirms, from the SLAM backend's own community record, that feeding real FMCW radar into RTAB-Map is unprecedented — consistent with the broader literature-gap finding in Section 27 — and that the filtered-radar-into-`scan_cloud` design in this report (Path A of three considered paths, preferred over flattening radar into a synthetic `LaserScan` or building a fully separate radar evidence grid fused only at the Nav2 costmap layer) is original engineering, not a reproduction of an existing system **[INFERENCE, explicitly flagged]**.

RTAB-Map's own existing config in this workspace already states the intended purpose for this supplementary input — reducing corridor-wall "speckle" where the camera's grazing-angle depth is weakest — but this has not yet been empirically demonstrated with a controlled A/B comparison, which is exactly what the testing plan in Section 25 is designed to produce **[VERIFIED config comment; INFERENCE on unproven status]**.

---

## 18. Mapping Pipeline

1. Drive a full representative traverse of the operating area with the SLAM pipeline (Section 17) active and `--delete_db_on_start` set, to build a fresh map.
2. Export the result via `ros2 run nav2_map_server map_saver_cli -f ~/maps/sabby_robby_map`, producing a `.pgm`/`.yaml` pair at `slam_toolbox`'s configured `resolution: 0.05` (already set in this workspace's `real_mapper_params_online_async.yaml`) **[VERIFIED config value]**.
3. Visually audit the map against the real floor plan; drive the same loop twice and confirm the second pass does not produce double walls, which would indicate uncorrected drift or failed loop closure **[PROPOSED IMPLEMENTATION testing method]**.
4. Explicitly check for two radar/camera-specific coverage failure modes before declaring the map complete: (a) areas mapped from only one angle, since the RMS2000's narrow ~90°-equivalent field of view (as modeled in simulation, and likely similar on hardware) and the OAK-D's limited depth range can both under-constrain geometrically complex corners; (b) false "walls" baked into the static map from radar multipath reflections off flat metal or glass surfaces — re-traverse any suspiciously sparse or noisy area from a second angle before finalizing **[PROPOSED IMPLEMENTATION]**.
5. Both a 2D occupancy grid (for Nav2 costmaps, via RTAB-Map or `slam_toolbox`) and, optionally, RTAB-Map's native 3D point-cloud/mesh map (for inspection and thesis documentation) should be retained as deliverables **[VERIFIED RTAB-Map dual-output capability]**.

This workspace already has a working, standalone `slam_toolbox`-based 2D mapping path (`slam_only_test.launch.py`, wrapping `online_async_launch.py`) as a simpler fallback or cross-check against RTAB-Map's output, should RTAB-Map's radar-augmented grid prove unstable during characterization **[VERIFIED — direct file inspection]**.

---

## 19. Nav2 Pipeline

```
map.yaml + nav2_params.yaml
        │
        ▼
nav2_bringup bringup_launch.py (use_sim_time:=False, autostart:=True)
        │
        ├─► map_server ──► /map
        ├─► amcl OR rtabmap localization mode ──► map→odom TF, /amcl_pose or /rtabmap/localization_pose
        ├─► global_costmap (static layer ← /map; obstacle/voxel layer ← camera depth; inflation layer)
        ├─► local_costmap  (obstacle/voxel layer ← camera depth + radar dynamic-obstacle layer; inflation layer)
        ├─► planner_server (NavFn plugin)
        ├─► controller_server (Regulated Pure Pursuit plugin; MPPI as conditional fallback)
        ├─► behavior_server (spin, backup, wait recoveries)
        ├─► bt_navigator (NavigateToPose / NavigateThroughPoses action interfaces)
        └─► lifecycle_manager (brings all of the above to `active`)
```
**[VERIFIED node roles and lifecycle pattern from Nav2's own documentation and this workspace's confirmed-installed packages]** ([nav2_bringup launch files, confirmed on disk at `/opt/ros/jazzy/share/nav2_bringup/launch/`](https://github.com/ros-navigation/navigation2/blob/main/nav2_bringup/launch/bringup_launch.py))

A goal is sent via `/goal_pose` (RViz "2D Goal Pose" or `nav2_simple_commander`'s Python API, confirmed installed), triggering the `NavigateToPose` behavior tree, which coordinates `planner_server` (global plan), `controller_server` (local trajectory execution and `/cmd_vel` output), and `behavior_server` (recovery) until the goal is reached or a failure condition triggers a BT-defined recovery sequence **[VERIFIED]**. All lifecycle-managed nodes must reach the `active` state before navigation will proceed (`ros2 lifecycle get /controller_server`); the most common real-world failure at this stage on this specific robot is a mismatch between the topic names configured in `nav2_params.yaml`'s costmap `observation_sources` and the actual topics produced by the radar/camera processing pipelines in Sections 12–13, not a Nav2 bug — verify with `ros2 topic info <topic> -v` rather than trusting the YAML alone **[PROPOSED IMPLEMENTATION troubleshooting guidance]**.

---

## 20. Dynamic Obstacle Pipeline

The core engineering question — **can the RMS2000 feed Nav2's costmap layers directly?** — has a definitive, dual answer. `range_sensor_layer` is disqualified outright: it expects `sensor_msgs/Range`, modeling a single narrow symmetric cone from a sonar/IR-style sensor, while the RMS2000 is a multi-point-per-cycle scanning radar with per-point angle, range, and Doppler velocity — a sensor-model mismatch, not a software gap **[VERIFIED layer source + INFERENCE on mismatch]** ([range_sensor_layer.cpp](https://github.com/ros-navigation/navigation2/blob/main/nav2_costmap_2d/plugins/range_sensor_layer.cpp)). `obstacle_layer`/`voxel_layer` will technically accept the radar's valid `PointCloud2` output as an `observation_source`, but doing so with raw, unfiltered, sparse/noisy radar points risks populating the costmap with phantom obstacles and planner replanning thrash — **possible, but not advisable without the Section 12 preprocessing** **[VERIFIED message compatibility + INFERENCE on advisability]**.

**Recommended fused dynamic-obstacle pipeline [PROPOSED IMPLEMENTATION, built on real prior art for each stage]**:
1. **Radar branch**: Section 12's clustered, Doppler-gated dynamic tracks (centroid + velocity + covariance).
2. **Camera branch**: `mgonzs13/yolo_ros` person detection → depth back-projection → 3D person position + semantic class, in `base_link` frame.
3. **Fusion**: nearest-neighbor/gated association between radar tracks and camera-derived person detections in the common `base_link` frame, producing fused detections carrying position + radar-derived velocity + camera-derived semantic confirmation — radar supplies robust velocity, camera confirms "this is actually a person" rather than static clutter **[PROPOSED IMPLEMENTATION]**.
4. **Costmap integration**: feed fused tracks into a dynamic-obstacle costmap layer following the real `polymathrobotics/radar_layer` pattern — a Nav2 `costmap_2d` plugin that renders tracked objects as either a rectangular lethal-footprint stamp or a 2D Gaussian cost distribution that can be **projected forward using the object's velocity**, consuming an `ObstacleArray` schema from the companion `navigation2_dynamic` project **[VERIFIED plugin exists and does this; GAP on its Jazzy compatibility — confirm directly before adopting]** ([polymathrobotics/radar_layer](https://github.com/polymathrobotics/radar_layer)).

The overall architecture pattern — external tracker/detector → custom Nav2 costmap plugin carrying position+velocity+class → a predictive controller reacting to it — **has real prior implementations** in the Nav2 ecosystem: `radar_layer` itself (the radar-track-to-costmap half, static example) and `Sachin6120/predictive-dynamic-obstacle-navigation` (a full, working, ROS 2 Jazzy LiDAR-track-to-costmap-to-MPPI pipeline, confirming the pattern is buildable on this exact ROS distro, albeit with LiDAR rather than radar as the tracking sensor) **[VERIFIED/RESEARCH-BASED prior art for the pattern]** ([Sachin6120/predictive-dynamic-obstacle-navigation](https://github.com/Sachin6120/predictive-dynamic-obstacle-navigation)). What has **not** been found anywhere is this exact radar-model-plus-YOLO fusion feeding one combined track into a Nav2 costmap — building it for Sabby Robby is genuine integration engineering on top of separately-proven building blocks, not a from-scratch invention of the overall approach, and not a reproduction of prior work either **[INFERENCE, explicitly flagged as the report's own honesty check]**.

---

## 21. Global Planner Recommendation

**Recommendation: NavFn**, with Smac Planner Hybrid-A* flagged as a conditional, explicitly-justified fallback.

NavFn is Nav2's long-standing, cost-aware A*/Dijkstra-style planner, documented as supporting "circular differential-drive robots," and is computationally lighter than Hybrid-A*'s full SE2 search **[RESEARCH-BASED]** ([nav2_smac_planner README](https://github.com/ros-navigation/navigation2/blob/main/nav2_smac_planner/README.md)). In one cited benchmark on circular differential-drive robots, NavFn and Smac Hybrid-A* produced comparable path lengths (~52 m vs ~51 m) and plan times (61 ms vs 39 ms) — not a decisive gap, and not necessarily generalizable to every layout **[RESEARCH-BASED]** ([A Survey of Modern & Capable Mobile Robotics Algorithms in ROS2, arXiv:2307.15236](https://arxiv.org/pdf/2307.15236)). Given Sabby Robby is a differential-drive robot with modest onboard compute, and assuming a reasonably circular/simple footprint approximation for global planning purposes, NavFn's lower compute cost is preferable to Hybrid-A*'s extra SE2-search overhead, whose main value (kinematically feasible global paths, reversing support) matters more for car-like/ackermann robots or strongly non-circular footprints than for an in-place-rotation-capable diff-drive platform **[INFERENCE]**. If Sabby Robby's real footprint turns out to be notably elongated and 65 cm-class corridor widths make orientation-aware global planning materially helpful for threading corners, **Smac Planner Hybrid-A*** is the documented, ready fallback — a conditional alternative, not a silent menu item **[PROPOSED IMPLEMENTATION, conditional]**.

---

## 22. Local Controller Recommendation

**Recommendation: Regulated Pure Pursuit (RPP)** as the primary local controller, with **MPPI** as a documented, conditional fallback specifically for dense dynamic-obstacle conditions — **not TEB**, which has no officially maintained ROS 2/Jazzy release and should not be relied on for a safety-relevant control component **[VERIFIED absence of official Jazzy support]** ([teb_local_planner ROS Index](https://index.ros.org/r/teb_local_planner/); [Issue #931](https://github.com/ros-navigation/navigation2/issues/931)).

RPP's `rotate_to_heading` behavior is Nav2's own documented answer to exactly this robot's kinematic mismatch — a differential-drive robot executing a path from a holonomic-style global planner (NavFn) — and is explicitly recommended "for all robot types that can rotate in place" **[VERIFIED]** ([Regulated Pure Pursuit — Nav2 docs](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html)). Its curvature- and proximity-based speed regulation is a documented, purpose-built mechanism for safer narrow-corridor behavior, and in one comparative study RPP had the fastest time-to-goal of DWB/RPP/MPPI while also being the lightest computationally (geometric, not sampling-based) **[RESEARCH-BASED]** ([Systems 14(3):228 comparison](https://doi.org/10.3390/systems14030228)). Its documented weakness — "struggles in highly dynamic environments" — is real and relevant given this robot will encounter people; the mitigation is architectural, not a controller swap: pair RPP with the Section 20 dynamic-obstacle costmap layer so moving obstacles are already reflected as inflated, slowed-for costmap regions by the time RPP's own (comparatively simple) collision/speed logic sees them **[RESEARCH-BASED weakness; PROPOSED IMPLEMENTATION mitigation]**. If dynamic-obstacle density in practice proves too high for this mitigation to suffice, **MPPI** is the documented fallback, given its explicit SE2 footprint collision checking (`consider_footprint`, default `False`, must be explicitly enabled) and smoother, lower-control-effort behavior — at the cost of being "significantly slower than DWB" in time-to-goal and documented to be "prone to local-minima entrapment in narrow, crowded, dynamic spaces" with only soft-cost collision avoidance and no formal safety guarantee **[VERIFIED MPPI capabilities; RESEARCH-BASED tradeoffs]** ([Nav2 MPPI README](https://api.nav2.org/nav2-jazzy/html/md_nav2_mppi_controller_README.html); [EXACT-MPPI, arXiv:2605.29663](https://arxiv.org/pdf/2605.29663)).

**GAP carried forward explicitly**: whether RPP performs true polygon-footprint collision checking (versus a simpler circular/inflation-radius check) in narrow corridors specifically was not confirmed against RPP's primary parameter docs (`use_collision_detection` and related footprint parameters) — this matters directly for a ~65 cm-wide robot in tight corridors and must be checked before final tuning, not assumed.

---

## 23. Gazebo Simulation Plan

ROS 2 Jazzy's paired simulator is **Gazebo Sim "Harmonic"**, confirmed both by official install docs and by this workspace's own installed packages (`ros-jazzy-gz-sim-vendor`, `ros-jazzy-ros-gz-bridge`) and its xacro's use of `gz-sim-diff-drive-system`/`gz::sim::systems::DiffDrive` plugin names rather than classic Gazebo's `libgazebo_ros_diff_drive` **[VERIFIED]**.

Per-sensor simulation feasibility, with the project's own existing simulation evidence folded in directly:

- **Wheel encoders/diff-drive**: well supported via Gazebo Harmonic's `DiffDrive` plugin and `gz_ros2_control`, including configurable per-wheel friction (already set asymmetrically front/rear in this repo's xacro) **[VERIFIED]** — but real encoder quantization noise and VESC-specific ERPM measurement noise are only approximated, not reproduced **[INFERENCE]**.
- **IMU**: feasible in principle, but multiple users report `gz_ros2_control`/Gazebo-IMU integration friction ("Library does not export any plugins" errors) in this exact Jazzy/Harmonic combination, and real bias-drift/temperature/vibration-coupled-noise characteristics are chassis-specific and not reproducible by a generic simulated IMU **[RESEARCH-BASED issue reports; INFERENCE]**.
- **Camera**: RGB and idealized/stereo depth rendering are both available via Gazebo Sim's camera/depth-camera plugins and `ros_gz_image`/`ros_gz_bridge` (confirmed installed) **[VERIFIED package presence]** — but OAK-D-specific failure modes (texture-dependent depth holes, IR interference in sunlight, rolling-shutter artifacts, real lens distortion) will not appear in a simulated "perfect" depth sensor unless deliberately modeled **[INFERENCE]**.
- **Radar**: **this is the clearest, concretely demonstrated weak point.** Gazebo Sim/Harmonic ships no official, physically modeled FMCW radar plugin (no Doppler channel, no per-material radar cross-section, no multipath model) **[RESEARCH-BASED absence]**, and this exact gap is already visible inside this workspace: `radar.xacro` implements the simulated "rms2000" as a `<sensor type="gpu_lidar">` — i.e., **the project's own simulation substitutes a ray-cast LiDAR for the radar**, with a narrow 90° FOV, 32 samples, 0.2–40 m range, no Doppler/velocity channel, no RCS, no multipath **[VERIFIED — direct file evidence]**. The most credible third-party alternative, RadaRays (ray-tracing-based rotating FMCW radar simulation, with an independent ROS 2 Jazzy/Gazebo Harmonic continuation fork and an associated IEEE RA-L 2025 paper), was not independently validated in this research beyond its own repository description **[RESEARCH-BASED, unvalidated]** ([sotomotocross/radarays_gazebo_plugins](https://github.com/sotomotocross/radarays_gazebo_plugins)).

**Sim-to-real transfer plan [PROPOSED IMPLEMENTATION]**: (1) use simulation for what it is genuinely good at — TF tree correctness, Nav2 behavior-tree logic, costmap configuration, and gross navigation-stack integration bugs — before ever touching the physical sensors; (2) explicitly treat the simulated "radar" as a LiDAR-equivalent placeholder, never drawing conclusions about real radar robustness (multipath, Doppler dynamic-obstacle sensing) from it — that evidence can only come from real-hardware bench tests (Section 24/25); (3) evaluate the RadaRays Jazzy/Harmonic fork only if radar-simulation realism becomes genuinely load-bearing before hardware access, with the explicit caveat that it is an unvalidated third-party research artifact; (4) for the camera, deliberately inject degraded-condition test cases (randomized lighting, textureless-wall rooms) in simulation *and* dedicate real bench time to camera failure modes simulation cannot reproduce; (5) replace the current `ros2_control` `mock_components/GenericSystem` hardware interface (confirmed in use in this workspace's `sabby_robby.ros2_control.xacro` — i.e., **simulated wheel odometry today is idealized/noise-free, not physically grounded**) with `gz_ros2_control`'s physics-driven interface before using simulated odometry to tune real EKF/localization parameters **[VERIFIED current interface + INFERENCE on implication]**; (6) always validate final navigation parameters (costmap inflation, controller tuning) on hardware before trusting simulation-tuned values.

---

## 24. Real Robot Deployment Plan

**Networking**: the RMS2000 is an Ethernet device at default IP `192.168.0.1` and must be wired (directly or via switch), never over Wi-Fi; Wi-Fi is appropriate only for a supervisory laptop's teleop/RViz/`rqt` link, which is more exposed to multicast-discovery packet loss and bandwidth contention than Ethernet — heavy topics (raw camera/point clouds) should not be streamed continuously over that link **[VERIFIED radar interface requirement; INFERENCE on Wi-Fi tradeoffs]**. Set a single, consistent, non-default `ROS_DOMAIN_ID` across all of Sabby Robby's own machines to avoid cross-talk with other ROS systems on a shared lab network — the exact valid numeric range was not independently re-confirmed against a live Jazzy doc page in this research pass (blocked by bot protection) and should be checked directly before relying on a specific boundary value **[RESEARCH-BASED standard DDS behavior; GAP on exact numeric range]**.

**Compute split [PROPOSED IMPLEMENTATION]**: run the entire perception+navigation stack (VESC drivers, `diff_drive_bridge`, `odometry_estimator`, `sick_scan_xd`, `depthai_ros_driver`, `robot_state_publisher`, RTAB-Map/`slam_toolbox`, `nav2_bringup`) onboard, so high-bandwidth sensor data never round-trips over Wi-Fi before being usable for control; a development laptop subscribes only to lower-bandwidth visualization topics (`rviz2`, `rqt`) and handles offline bag playback/evaluation.

**Firewall/QoS**: DDS discovery relies on UDP multicast; a host firewall blocking it will silently prevent cross-machine node discovery while same-machine nodes keep working — a common, confusing failure pattern — so either disable the onboard firewall on the trusted robot-local network segment or explicitly allow UDP multicast and the active RMW implementation's discovery/data ports **[RESEARCH-BASED, standard ROS 2 networking troubleshooting]**. QoS reliability/durability must be explicitly matched between `depthai_ros_driver`'s publishers, `sick_scan_xd`'s publishers, and every subscriber — this workspace's own `rtab_mapping.launch.py` already sets `qos:'1'` "to match DepthAI SensorData QoS," a direct acknowledgment that mismatched QoS causes silent non-delivery, not a loud error **[VERIFIED repo practice; RESEARCH-BASED general QoS convention]**.

**Bandwidth**: streaming raw RGB+depth, radar point clouds, and any additional point-cloud topics simultaneously is bandwidth-intensive; keep raw high-bandwidth topics on the onboard computer's internal loop only, publishing compressed/downsampled versions over Wi-Fi to a supervisory laptop **[PROPOSED IMPLEMENTATION]**.

**SICK RMS2000 specifics**: default IP `192.168.0.1`/`255.255.255.0`, web UI at `http://192.168.0.1/#/configuration/ethernet`, SOPAS/CoLa protocol — port 2111 for CoLa A/ASCII, with a separate port commonly used for CoLa B/binary on other SICK sensors; **the exact RMS2000-specific binary port, and whether this workspace's own `custom_radar.launch` (`port:=2112` + `use_binary_protocol:=false`) is self-consistent, was not independently confirmed against the full manual and should be cross-checked before relying on it operationally** **[VERIFIED defaults; GAP flagged explicitly, carried over from Section 2]**.

---

## 25. Testing Plan

**SLAM metrics**: Absolute Trajectory Error (ATE, whole-trajectory RMSE after alignment), Relative Pose Error (RPE, local drift rate over fixed sub-segments), orientation (yaw) RMSE tracked separately, qualitative wall-straightness/double-wall map audit, occupancy-grid coverage percentage, drift rate (ATE growth per meter/minute), loop-closure success rate, and CPU/memory usage (RTAB-Map's incremental memory mode grows with map size) **[PROPOSED IMPLEMENTATION, grounded in standard SLAM-evaluation literature]**.

**Localization metrics**: RMSE against marked physical landmarks, drift while stationary over several minutes, and recovery behavior (time-to-reconverge, final error) after a deliberate "kidnapped robot" disturbance.

**Navigation metrics**: success rate across ≥10 repeated A→B trials, travel time, path-length ratio versus optimal, minimum obstacle clearance, collision count (target zero), final goal-pose error, and recovery-behavior trigger frequency (a high rate indicates a tuning/sensing problem even when the goal is eventually reached).

**The controlled experiment this entire thesis should be built around — the sensor-fusion configuration matrix [PROPOSED IMPLEMENTATION]**: run the identical A→B navigation task (and separately, the mapping task) under each of the following configurations, holding environment and path constant, recording the full metric set for each:

| # | Configuration | Purpose |
|---|---|---|
| 1 | Camera only | Baseline visual SLAM/nav; exposes textureless-corridor weakness |
| 2 | Radar only | Baseline radar-only perception; exposes narrow-FOV/sparse-point weakness |
| 3 | Encoder only (dead reckoning) | Pure drift-accumulation baseline |
| 4 | Camera + Encoder | Typical RGB-D SLAM baseline (this repo's current default without radar fusion) |
| 5 | Camera + IMU + Encoder | Adds inertial correction, if IMU validates |
| 6 | Radar + Encoder | Radar-based aiding without camera |
| 7 | Radar + Camera | This repo's current `rtab_mapping.launch.py` architecture, minus encoder input |
| 8 | Radar + Camera + Encoder + (IMU) | Full recommended configuration |

This matrix directly tests whether radar fusion (configs 6–8) measurably improves on camera-only performance (configs 1, 4, 5), specifically in the textureless-corridor and glass/metal failure modes — the exact claim this workspace's own `rtabmap_params.yaml` comments already assume ("supplements camera depth for walls near-parallel to travel") but have not yet empirically demonstrated with a controlled A/B comparison **[VERIFIED config assumption; INFERENCE on what remains unproven]**.

Field-test logging should use `ros2 bag record -a` (recording all topics, including Jazzy's added service-call capability) across varying lighting, foot-traffic, and multi-day conditions, deliberately including the failure-mode edge cases in Section 26 (glass doors, direct sunlight glare, crowded hallways) **[VERIFIED command capability]**. Offline evaluation against these bags (`evo` for ATE/RPE, or custom scripts) should populate every metric above with at least one measured value — a metric that cannot be computed from bagged data is a bagging gap to fix before the next test campaign, not something to approximate after the fact **[RESEARCH-BASED tool; PROPOSED IMPLEMENTATION methodology]**.

---

## 26. Failure Handling

| Failure scenario | Likely symptom | Mitigation / graceful degradation |
|---|---|---|
| Camera fails | RTAB-Map loses visual features; mapping/localization relies only on radar+odom or halts | Watchdog on `/oak/...` topic liveness; fall back to radar+odom-only navigation at reduced speed/confidence |
| Radar fails | Loss of `/cloud_radar_rawtarget`; reduced coverage especially for glass/low-texture obstacles camera also struggles with | Fall back to camera+encoder navigation with larger costmap inflation to compensate for reduced redundancy |
| Wheel encoder slips | `/odom` reports motion that didn't happen | Cross-check wheel-reported velocity against visual/radar ego-motion or IMU acceleration; large disagreement flags a slip event |
| Wheel encoder fails entirely | No `/odom`; EKF loses its primary proprioceptive input | Fall back to RTAB-Map's own visual-odometry mode (currently disabled, `visual_odometry:='false'`) at reduced trust/speed |
| Lighting changes | Camera exposure/white-balance transients cause momentary feature loss | Rely on radar/odom to bridge short transients; down-weight camera during rapid lighting change |
| Camera blinded (sun/IR glare) | Large invalid-depth regions, false "obstacle-free" readings | Treat an abrupt rise in invalid-depth-pixel fraction as a camera-health flag; down-weight camera, rely on radar in that direction |
| Radar false detections (clutter) | Phantom obstacles, unnecessary stops | Prefer `/cloud_radar_track` (already internally filtered) over raw targets; require camera corroboration before a radar-only detection triggers a hard stop |
| Radar multipath | Phantom targets at geometrically inconsistent ranges (behind a mapped wall) | Filter detections inconsistent with the known static map; flag persistent static ghosts during mapping so they aren't baked in |
| Dynamic obstacles appear | Local costmap must update faster than static-map assumptions allow | Section 20's fused radar+camera dynamic layer, feeding Nav2's local costmap for early detection/replanning |
| Textureless corridor | Visual odometry/loop closure starves for features — a documented RGB-D SLAM weak point | This is precisely the scenario the radar `scan_cloud` supplement (Section 17) is meant to cover, since radar's wall-range measurement does not depend on visual texture |
| Large open room | Both sensors' limited range/FOV under-constrain the pose estimate | Rely more heavily on wheel odometry (+IMU) for short-term consistency; seek landmarks at room edges for loop closure before crossing |
| Glass encountered | Radar may pass through or weakly reflect depending on angle/coating; camera active-stereo/IR depth typically fails entirely on glass | **A genuine blind-spot combination neither sensor covers** — flag explicitly in the thesis rather than assuming fusion solves it; pad costmap conservatively in known glass-door areas |
| Metal surfaces encountered | Radar returns strong/specular off flat metal (saturation/multipath risk); camera depth usually fine unless mirror-like | Favor camera depth over radar range for close-range metal obstacles if the two disagree |
| People encountered | Dynamic, non-rigid, variably radar-reflective targets | Section 20's cross-validated radar+camera detection before any high-confidence automated response |
| Network connection lost | Supervisory laptop loses visualization/teleop link | Onboard autonomy is unaffected if the full stack runs onboard per Section 24 — no safety-critical function should ever depend on the laptop link |
| Sensor timestamps incorrect | `approx_sync`-based fusion silently drops or misaligns messages | Section 15's direct `header.stamp` verification rather than assuming sync is working |
| TF calibration wrong | Systematic offset between sensors' reported data and real geometry | Section 10/14's hand-measurement-first discipline, applied explicitly to the radar's 0.436 rad tilt already encoded (and not yet re-verified) in `radar.xacro` |

**The glass and large-open-room rows are the most important ones to carry into the thesis honestly**: this is a real, acknowledged blind spot of this exact sensor combination, not a solved problem papered over by fusion — reporting it as such is itself a defensible, honest finding, not a shortfall of the architecture **[PROPOSED IMPLEMENTATION framing, directly reflecting the underlying research's own epistemic-honesty requirement]**.

---

## 27. Research Gap

**No published, peer-reviewed work combines an industrial point-target FMCW radar of the RMS2000's class with a camera for SLAM or navigation on a ground mobile robot.** Every radar-camera SLAM/odometry paper found (4DRVO-Net, MS-VRO, the NTNU tightly-coupled radar-visual-inertial odometry `radvio`, the low-cost visual-radar framework, Rad-GS) uses either dense 4D automotive radar or specialized mmWave imaging radar on vehicles or drones, never a coarse industrial safety/detection radar on a wheeled robot **[RESEARCH-BASED, confirmed across 15+ search variants]** (Literature Review, Gap A). **No published work fuses radar with an RGB-D camera specifically** (as opposed to monocular/stereo) — RGB-D's native metric depth already solves the scale-ambiguity problem that motivates most existing radar-camera fusion work, meaning the actual research question for an RGB-D+radar robot (dynamic-object cues, velocity, depth-failure backup) is different and unaddressed in any paper found **[RESEARCH-BASED]** (Gap B). **No published work integrates radar into Nav2's costmap/behavior-tree architecture at all** — every "radar Nav2" search returned only generic documentation or unrelated robots **[RESEARCH-BASED]** (Gap C). **No published work combines radar + camera + wheel encoders** as a three-leg fusion stack for any mobile robot **[RESEARCH-BASED]** (Gap D). **Quantitative radar-camera extrinsic calibration procedures and accuracy figures specific to a coarse industrial 2D radar are essentially absent** from the literature — the base survey paper's only statement on this is one unsupported line ("camera and radar require calibration... sensitive to the distance to an object") **[RESEARCH-BASED]** (Gap E). Because every SLAM-capable radar in the surveyed literature is categorically denser than the RMS2000, **no existing method could be adopted unmodified** for this sensor class on an indoor robot — a thesis using this exact hardware must either treat radar purely as a secondary/auxiliary channel, or make the sparse-industrial-radar characterization itself the novel contribution **[INFERENCE, drawn from Gaps A–D plus the independently sourced RMS2000 angular-resolution datasheet figures]** (Gap F).

A direct, exhaustive search for the exact phrase-level combination — "SICK," "RMS2000," "Nav2," "ROS 2," "wheel encoder," "IMU" in various pairings — returned only SICK's own driver documentation (confirming the RMS2000 is ROS 2/Jazzy-supported at the driver level, not as a published research application) and unrelated robots' theses with no radar component at all. **This absence is itself the key literature finding**: a thesis executing this exact sensor-suite-and-software-stack combination on a real robot is investigating genuinely unpublished territory, though it must draw its *methods* (fusion architecture, filtering, velocity correction, dynamic-object handling) from the closest adjacent literature identified — RDynaSLAM, MS-VRO, the NTNU radar-visual-inertial odometry system, the ground-robot radar-inertial odometry paper, and the security-robot radar+inertial Kalman-fusion result — since no single existing paper supplies a ready-made template **[RESEARCH-BASED, confirmed absence across all search variants used]** (Literature Review, Section 3.3).

Every other gap surfaced throughout this report's sections is carried forward here rather than re-stated: the unconfirmed VESC6-onboard IMU noise characteristics and exact chip identity (Sections 2, 16); the RMS2000's unpublished output rate in Hz, needed to finalize time-sync slop (Section 15); unconfirmed Jazzy compatibility for `allan_variance_ros2`, `imu_calib`, Kalibr, `radar_layer`, and `UniBwTAS/sensor_calib_tas` at scale (Sections 9, 14, 16); the unverified `depthai_ros_driver`'s TF-publishing behavior for `camera_link`→`camera_optical_frame` (Section 10); the possible CoLa A/B port-protocol mismatch in this workspace's own radar launch file (Sections 2, 24); and the unresolved RTAB-Map-vs.-EKF odometry wiring question (Section 16). None of these are cosmetic — each gates a specific, concrete engineering decision this report has otherwise made a definite recommendation on.

---

## 28. Master's Thesis Contribution

Five concrete thesis-contribution options were developed and ranked against achievable scope, genuine novelty, and fit to hardware already on hand (Literature Review, Section 3.4–3.5). The recommended sequencing treats them not as competing choices but as one coherent, risk-managed plan:

**Primary backbone — Proposal 5, a systematic characterization thesis**: rather than committing upfront to one fusion algorithm, rigorously benchmark the RMS2000's raw point/object output against the OAK-D and wheel encoders across controlled indoor scenarios (static obstacles, moving people, textureless walls, varying lighting), quantify where each sensor independently fails, then implement and compare the lightweight fusion strategies below — directly closing Gaps A and E, robust to a "negative" result, and achievable entirely with hardware already on hand. Ranked **lowest risk, highest achievable contribution** of the five options **[INFERENCE, synthesizing the underlying literature review's own ranking]**.

**First concrete fusion strategy — Proposal 3, folded in as a sub-study**: extend the real, published security-robot radar+inertial Kalman-fusion result (Zheng et al. 2024, which reduced average localization error from ~11 cm radar-only to ~8 cm fused, DOI: [10.3390/s24237551](https://doi.org/10.3390/s24237551)) and the ground-robot radar-inertial odometry paper (Coto Elena, Caballero & Merino, DOI: [10.1007/s10846-025-02301-9](https://doi.org/10.1007/s10846-025-02301-9)) to the RMS2000 + wheel encoders + (gated) IMU, using `robot_localization`'s EKF with the RGB-D camera held out as an independent accuracy baseline — a clean, well-scoped, highly feasible contribution even if the result is a defensible "no significant improvement" finding.

**Second concrete fusion strategy — Proposal 1, folded in as a sub-study**: a radar-aided dynamic-obstacle/velocity-gating Nav2 costmap layer (Section 20), directly closing the confirmed Gap C (no published Nav2-radar integration exists at all) with high feasibility and strong real operational payoff for Sabby Robby independent of whether SLAM accuracy improves.

**Optional extension, conditional on an early feasibility checkpoint — Proposal 2**: RDynaSLAM-style radar-Doppler-assisted dynamic-feature rejection for RGB-D visual SLAM, closing Gaps B and D simultaneously if a 4–6 week early feasibility study shows the RMS2000's 15° angular resolution is adequate for radar-to-visual-feature association — the single highest-novelty option that remains realistically scoped, but carrying real technical risk given the sensor's coarseness relative to the automotive-grade radar RDynaSLAM itself used.

**Explicitly not recommended as the primary thesis plan — Proposal 4**: a full tightly-coupled four-sensor (radar+RGB-D+wheel+IMU) odometry estimator extending the open-source `radvio` codebase. Highest research ceiling, highest difficulty/time/risk; a scoped-down version (2D-only, loosely- rather than tightly-coupled) is a legitimate stretch goal layered on top of Proposal 5's findings, not a safe primary commitment given a typical one-year MS timeline **[INFERENCE, direct from the literature review's own risk assessment]**.

This sequencing — characterization backbone, two fast concrete fusion sub-studies, one conditional stretch extension — produces a thesis that is simultaneously low-risk, genuinely novel (every element closes a confirmed, citable literature gap), and directly useful to Sabby Robby's actual operation, rather than betting the entire thesis timeline on one unproven algorithmic idea.

---

## 29. Complete Implementation Roadmap

A twenty-phase roadmap was developed against what is *actually* in `~/vesc_ws` today, not a generic tutorial robot — every phase below references real, confirmed packages/launch files/config values from this workspace **[VERIFIED by direct inspection]**.

| Phase | Objective | Key output / gate |
|---|---|---|
| 1 | Audit the existing system (`colcon build` — plain, never `--symlink-install`, per standing project rule; `ros2 pkg list`; review every launch/config file against actual node source, not filenames/comments alone) | A written architecture diagram matching source code — this phase exists specifically to catch mismatches like the dead `robot_assembly`-referencing EKF launch found in Section 2 |
| 2 | Bring up wheel-encoder odometry (`sabby_robby_bringup.launch.py` + `odometry_estimator`) | Steady `/odom`; verify `diff_drive_bridge.py`'s hard-coded `wheel_separation=0.534`, `wheel_radius=0.15`, `gear_ratio=10.0` against the physical robot by driving a measured 1 m and solving back for the true values — the code's own `# Update these!` comment is a real landmine, not hypothetical |
| 3 | Bring up the OAK-D (`depthai_ros_driver camera.launch.py`/`rgbd_pcl.launch.py`) | Steady RGB+depth at the configured 20 fps; confirm USB3 (not USB2/hub) |
| 4 | Bring up the RMS2000 (`sick_scan_xd sick_rms_xxxx.launch.py` or this repo's `custom_radar.launch`) | Non-empty `PointCloud2` on `/cloud_radar_rawtarget`; resolve the CoLa A/B port question (Section 24) before trusting the connection |
| 5 | Verify radar data against measured ground truth (corner reflector/metal plate at 1/3/5 m, on- and off-axis) | Range/angle error within datasheet spec; baseline clutter characterized in an empty room |
| 6 | Verify camera data against measured ground truth (flat target at 0.5–3 m) | Depth error within the active-stereo norm; confirm `i_threshold_filter_min/max_range` (0.3–4.0 m) is actually enforced |
| 7 | Build the TF tree (URDF + `robot_state_publisher`, `view_frames`) | Single connected tree, zero orphan frames; hand-verify the radar's 0.436 rad tilt and `custom_radar.launch`'s `publish_tf:=false` implication |
| 8 | Calibration (camera intrinsics re-check; hand-measured + optional PnP radar-camera extrinsic) | Reprojection error within tool-reported bounds; radar/camera agreement on a known target within a few cm/degrees |
| 9 | Camera-only SLAM baseline (`rtabmap_launch` with `subscribe_scan_cloud` disabled) | Visible loop closure; geometrically consistent map — establishes the Section 25 matrix's config-4 baseline |
| 10 | Radar processing (Section 12): install `pointcloud_to_laserscan` if a flattened scan is ever needed for AMCL, but build the real Doppler/amplitude/clustering pipeline for the primary path | Clean, filtered `/radar_scan_filtered` and `/radar_tracks` |
| 11 | Sensor fusion (`rtab_mapping.launch.py`, the repo's existing camera+radar RTAB-Map fusion) | A/B comparison vs. Phase 9 showing (or honestly not showing) reduced corridor-wall speckle — the Section 25 matrix's config-7/8 data point |
| 12 | Localization (RTAB-Map localization mode, or `nav2_bringup localization_launch.py` + AMCL as fallback) | Stable, low-jitter pose at marked landmarks; no drift while stationary |
| 13 | Mapping (`slam_only_test.launch.py` or RTAB-Map) → `map_saver_cli` | Full-coverage, double-wall-free saved map |
| 14 | Nav2 bring-up (`nav2_bringup bringup_launch.py`) | All lifecycle nodes `active`; a short in-sight goal reached via RViz |
| 15 | Obstacle avoidance (live, unmapped obstacles) | Local costmap inflates and replans around a placed obstacle; zero collisions |
| 16 | Dynamic obstacle detection (Section 20 pipeline) | Walking person flagged distinctly from static clutter, cross-validated against the camera feed |
| 17 | Point A → Point B autonomous navigation (`nav2_simple_commander` or `/goal_pose`) | ≥10 repeated trials, success rate/time/path-efficiency logged per Section 25 |
| 18 | Real-world stress testing (varying lighting, more people, longer runtime; `ros2 bag record -a`) | A library of field-test bags spanning conditions, including Section 26's edge cases |
| 19 | Evaluation (offline bag analysis against Section 25's metric set) | Every metric populated by at least one measured value, not an aspiration |
| 20 | Thesis documentation | Every quantitative claim traced to a specific logged run; a maintained "known limitations" appendix including the `radar.xacro` LiDAR-substitution gap and the dead EKF launch file, updated throughout rather than reconstructed from memory at the end |

Full CLI command references, troubleshooting steps, and common-error tables for every phase are preserved in the underlying `implementation_roadmap_deployment_and_testing.md` research note and should be consulted directly during execution; they are not repeated in full here to keep this report at thesis-chapter scale rather than a duplicate command manual.

---

## 30. Final Recommended Architecture

This is the one architecture this report recommends — not a menu. Every arrow below is justified by a section above; none of it requires replacing the radar or camera with LiDAR, because the research found no technical insufficiency in the existing sensors that LiDAR uniquely solves — only a role mismatch (radar is not a primary mapping sensor at this angular resolution) that this architecture already resolves by assigning radar a supplementary role instead.

```
SENSOR                    ROS DRIVER                 PROCESSING                        FUSION / ESTIMATION              SLAM / MAP                 LOCALIZATION              COSTMAP                       NAV2                         CONTROLLER            VESC6 / ROBOT
──────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────

SICK RMS2000 ──────────► sick_scan_xd ─────────► Sec.12: amplitude/Doppler ──┬──► filtered PointCloud2 ──► RTAB-Map's                                      ──► local/global costmap
(FMCW radar,                (Ethernet/           gating → DBSCAN clustering │    (supplementary        scan_cloud input                                      dynamic-obstacle layer
supplementary)               SOPAS)                                         │     scan_cloud)           (occupancy-grid                                      (radar_layer pattern,
                                                                             │                           speckle reduction                                    velocity-projected)
                                                                             └──► radar tracks ──────────────────────────────────────────────────────────► (fused w/ YOLO person
                                                                                  (centroid+vel+cov)                                                           detections, Sec.20)

Luxonis OAK-D ─────────► depthai_ros_driver_v3 ─► Sec.13: rectify/align, ────────────────────────────► RTAB-Map                 RTAB-Map            RTAB-Map            global/local
(RGB-D camera,              (USB3)                 depth-quality triage,                               (PRIMARY SLAM:          produces            (localization        costmap static +
PRIMARY)                                            YOLO person detection                               RGB-D, graph-based,     occupancy           mode): map→odom      obstacle/voxel
                                                                                                          loop closure)          grid (2D)           TF correction         layer (camera
                                                                                                                                                                             depth, primary)

AS5047P wheel            vesc_driver +           Sec.16: vx, vyaw                                       ──► external odom
encoders (via VESC6) ──► odometry_estimator ──►  extraction                ──► robot_localization                              input to RTAB-Map
                                                                                 ekf_node                                        (visual_odometry:=false)
VESC6 onboard IMU ─────► vesc driver's           Sec.16: vyaw ONLY,             (odom→base_link TF,
(gated, conditional,       sensors/imu/raw        heavily gated, validated      /odometry/filtered)
NOT default-on)                                   before use; omit if noisy

                                                                                                                                                                                      │
                                                                                                                                                                                      ▼
                                                                                                                                  map + localization + costmaps ──► bt_navigator ──► planner_server
                                                                                                                                                                                      (NavFn, global plan)
                                                                                                                                                                                      │
                                                                                                                                                                                      ▼
                                                                                                                                                                              controller_server
                                                                                                                                                                              (Regulated Pure Pursuit;
                                                                                                                                                                               MPPI conditional fallback)
                                                                                                                                                                                      │
                                                                                                                                                                                      ▼
                                                                                                                                                                              behavior_server (recoveries)
                                                                                                                                                                                      │
                                                                                                                                                                                      ▼
                                                                                                                                                                              /cmd_vel ──► diff_drive_bridge
                                                                                                                                                                              ──► per-wheel VESC ERPM
                                                                                                                                                                              ──► VESC6 controllers ──► wheels
```

**Why this is the one architecture, not a candidate among several**: it is the only one of six compared fusion architectures with zero unverified package dependencies (Section 6); it is the only visual SLAM choice with full official Jazzy support *and* a confirmed working baseline already in this exact workspace (Section 5); it keeps radar out of the state estimator specifically because its 15° angular resolution physically disqualifies it from position-level fusion, while still using its one unambiguous strength — direct Doppler velocity — for exactly the roles the broader radar literature validates: dynamic-obstacle detection and (as an explicitly optional stretch goal, not a dependency of the primary architecture) coarse ego-velocity aiding (Section 4, 16, 20); it treats the one genuinely uncertain sensor on this robot, the VESC6's onboard IMU, exactly as the project's own standing rule demands — gated, conditional, validated before trust, and omittable without breaking anything (Section 16); and it formalizes, rather than reinvents, the direction this codebase had already started in `rtab_mapping.launch.py`, while explicitly fixing the two concrete defects already found in it (the dead `robot_assembly`/`bno055` EKF launch, and the radar-as-LiDAR simulation substitute) rather than silently inheriting them.

**What this architecture deliberately does not claim**: it does not claim to be the best *theoretically achievable* accuracy for this sensor set — a genuinely radar-ego-velocity-aided or radar-Doppler-dynamic-masking system (Proposals 2–4 in Section 28) could, if the RMS2000's coarseness problem is solved for this specific indoor, low-speed regime, outperform it. It is the feasibility-first, lowest-integration-risk, zero-unverified-dependency architecture that a responsible engineer builds first, validates thoroughly, and only then extends — and it is explicitly not a recommendation to abandon radar or camera for LiDAR: nothing in this research found the existing sensors technically insufficient for the roles this architecture assigns them; it found only that radar was being asked, in some of the research directions considered, to do a job (primary SLAM) that its physics cannot support, and this architecture simply stops asking that of it.
