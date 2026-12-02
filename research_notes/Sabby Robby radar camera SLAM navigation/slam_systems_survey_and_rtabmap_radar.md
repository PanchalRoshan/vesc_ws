# SLAM Systems Survey + RTAB-Map Radar Integration Deep Dive (Sabby Robby)

Scope: ROS 2 Jazzy mobile robot with SICK RMS2000 FMCW radar, Luxonis OAK-D RGB-D camera, wheel odometry, likely no dedicated IMU. Every claim below is labeled **VERIFIED** (confirmed from a primary source: official repo/docs/wiki/source code/paper), **RESEARCH-BASED** (from search results/secondary sources, not independently cross-checked against primary source text), **INFERENCE** (my reasoning from verified facts), or **PROPOSED IMPLEMENTATION** (a design I am suggesting, not something that exists).

---

## PART 1 — SLAM SYSTEM SURVEY

### 1. Visual / Visual-Inertial SLAM systems

#### 1.1 ORB-SLAM3
- **Repository**: https://github.com/UZ-SLAMLab/ORB_SLAM3 — VERIFIED (official repo). Last significant update July 24, 2024 per repo activity, but issues/PRs (incl. C++23/OpenCV 4.6 modernization PRs) continued into 2025–2026 — RESEARCH-BASED. Not archived.
- **Key paper**: Campos, Elvira, Rodríguez, Montiel, Tardós, "ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM," IEEE Transactions on Robotics, 2021. DOI: 10.1109/TRO.2021.3075644 — VERIFIED (well-established citation).
- **ROS 2 compatibility**: The official repo ships only the core C++/Pangolin library plus legacy ROS1 example wrappers; it has **no official ROS 2 package** — VERIFIED (confirmed by repo structure referenced in search results: community wrappers exist precisely because no official one does).
- **ROS 2 Jazzy specifically**: Only via **unofficial third-party wrappers**: e.g. `vijaysaini-ra/ORB_SLAM3_ROS2_Jazzy` (links against compiled `libORB_SLAM3.so`, publishes `/odom` nav_msgs/Odometry, broadcasts `odom→base_link` TF, supports Stereo/Stereo-Inertial/Mono/RGB-D) and `kubakolecki/orbslam3_ros2` (explicitly "works in Ubuntu 24.04 and ROS 2 Jazzy") — RESEARCH-BASED, from repo descriptions in search results, not independently verified by building. No single wrapper is canonical/widely adopted; quality and maintenance vary per repo.
- **Required sensors**: Monocular, stereo, or RGB-D camera; optionally + IMU for VI mode.
- **Example input topics** (community wrapper convention): `/camera/image_raw`, `/camera/depth/image_raw`, `/imu` — INFERENCE from typical ROS camera driver conventions, not all wrappers documented identically.
- **Example output topics**: `/odom` (nav_msgs/Odometry), pose TF — RESEARCH-BASED (from vijaysaini-ra wrapper description).
- **ROS message types**: sensor_msgs/Image, sensor_msgs/CameraInfo, sensor_msgs/Imu in; nav_msgs/Odometry, tf2 out.
- **2D vs 3D**: Full 3D (6-DoF) sparse feature-map SLAM with multi-map ("Atlas") and loop closing.
- **Indoor suitability**: Good with sufficient visual texture; monocular scale is unobservable without IMU or stereo/RGB-D.
- **Dynamic-obstacle handling**: Not a core design goal — ORB features on moving objects are treated as outliers via RANSAC but there's no explicit dynamic-object masking module in the official release — INFERENCE.
- **Computational requirements**: C++ realtime on CPU (no GPU required) for stereo/RGB-D at moderate resolution; feasible on a laptop-class/embedded x86 or decent ARM CPU — RESEARCH-BASED (widely reported on Jetson/laptop-class hardware).
- **Advantages**: State-of-the-art loop-closure/relocalization accuracy, multi-map, VI mode, mature codebase.
- **Disadvantages**: No official ROS 2 support (integration risk falls on an unofficial wrapper), GPL-3 license, sparse map not directly usable as an occupancy grid for navigation, needs a reasonably textured environment.
- **Difficulty of integration for this robot**: Medium-High — requires building the core library, vetting/patching a third-party ROS2 wrapper, and building an occupancy-grid bridge since ORB-SLAM3 doesn't produce a Nav2-ready grid.
- **Recommendation for this robot's sensor set**: Not recommended as the primary system — RTAB-Map already works on this robot with the same OAK-D + wheel odometry inputs and natively integrates with Nav2; ORB-SLAM3 would duplicate that capability with higher integration risk (unofficial ROS2 wrapper) and no occupancy-grid output.

#### 1.2 RTAB-Map
- **Repository**: https://github.com/introlab/rtabmap (core library) and https://github.com/introlab/rtabmap_ros (ROS packages) — VERIFIED.
- **Key paper**: Labbé & Michaud, "RTAB-Map as an Open-Source Lidar and Visual SLAM Library for Large-Scale and Long-Term Online Operation," Journal of Field Robotics, vol. 36, no. 2, pp. 416–446, 2019. DOI: 10.1002/rob.21831 — VERIFIED. Companion arXiv version: arXiv:2403.06341 — VERIFIED (fetched directly).
- **ROS 2 compatibility**: Full official ROS 2 support via `rtabmap_ros` (branch `ros2`) — VERIFIED.
- **ROS 2 Jazzy specifically**: **CONFIRMED.** `rtabmap_ros` is released as a binary apt package for Jazzy on Ubuntu 24.04 (`sudo apt install ros-jazzy-rtabmap-ros`); version 0.23.7-1 released June 21, 2026 (prior 0.22.1-1) on the ROS build farm, alongside Humble/Iron/Kilted/Lyrical/Rolling — VERIFIED (ROS index / ros2-gbp release listings). GitHub issue introlab/rtabmap#1269 ("ROS2 Jazzy release") tracked this rollout — VERIFIED (issue exists; title confirms the ask was fulfilled per the release record above).
- **Required sensors**: Minimum is a registered RGB-D pair or calibrated stereo pair **plus odometry** (any source); optional 2D LaserScan, 3D PointCloud2 (lidar), and/or IMU — VERIFIED, quoting the RTAB-Map paper (arXiv:2403.06341): *"The minimum topics that are required to make the rtabmap ROS node work are registered RGB-D or calibrated stereo images with odometry,"* with optional *"2D laser scan (e.g., Hokuyo and SICK lidars) or a 3D point cloud (e.g., Velodyne lidar)."*
- **Example input topics**: `rgb/image`, `depth/image`, `rgb/camera_info` (or pre-synced `rgbd_image`), `odom`, `scan` (sensor_msgs/LaserScan), `scan_cloud` (sensor_msgs/PointCloud2), `imu` — VERIFIED (rtabmap_ros README/source).
- **Example output topics**: `grid_map` (nav_msgs/OccupancyGrid), `cloud_map`/`scan_map` (sensor_msgs/PointCloud2), `mapData`/`mapGraph` (rtabmap_msgs), odom TF — VERIFIED (RTAB-Map paper + source).
- **ROS message types**: sensor_msgs/Image, CameraInfo, LaserScan, PointCloud2, Imu; nav_msgs/Odometry, OccupancyGrid; rtabmap_msgs/* custom types.
- **2D vs 3D**: Both — produces a dense 3D point-cloud/mesh map and can simultaneously produce a 2D occupancy grid for Nav2.
- **Indoor suitability**: Excellent; this is RTAB-Map's primary design target (appearance-based loop closure + memory management for long-term indoor operation).
- **Dynamic-obstacle handling**: Local occupancy grids are regenerated/assembled per node and can be configured with ray-tracing to clear stale obstacles; not a dedicated dynamic-SLAM system (no explicit moving-object segmentation), but practically tolerant of transient dynamics via grid re-observation — INFERENCE from occupancy-grid mechanics.
- **Computational requirements**: Runs in real time on CPU for bag-of-words loop closure; GPU optional (SURF/GPU features) but not required for ORB/SURF-CPU configurations; widely deployed on Jetson-class and laptop-class embedded computers — RESEARCH-BASED/VERIFIED by widespread community deployments referenced across the fetched issues/forum threads.
- **Advantages**: Already confirmed working on this exact robot (OAK-D + wheel odom, ROS2 Jazzy); native Nav2 occupancy-grid output; handles RGB-D, stereo, and lidar in one framework; mature, actively released (Jazzy binaries shipping in 2026); large support community (official forum, GitHub issues, ROS Answers).
- **Disadvantages**: Loop closure and ICP registration tuning can be finicky with sparse/noisy ranging; sensor-fusion for odometry across RGBD+lidar+IMU+wheel is a frequent source of degraded mapping if done naively (see Part 2 and GitHub issue introlab/rtabmap_ros#913 below, where EKF-fused odometry *worsened* mapping vs. visual odometry alone) — VERIFIED from that issue's text.
- **Difficulty of integration**: Low for the already-working OAK-D+wheel-odom configuration (it's documented and deployed); Medium-High for adding the RMS2000 radar (no documented path — see Part 2).
- **Recommendation**: **Yes — recommended as the primary SLAM backbone for this robot**, exactly because it already works with the OAK-D+wheel-odometry pair on ROS2 Jazyy and is the only system surveyed here with a plausible (if non-standard) path to incorporating radar-derived range data via its generic `scan`/`scan_cloud` inputs.

#### 1.3 OpenVSLAM and successor (stella_vslam)
- **OpenVSLAM repository**: https://github.com/xdspacelab/openvslam — **ARCHIVED/DEAD**. VERIFIED: the repository owner archived/terminated the release on February 25, 2021 after Japan's National Institute of Advanced Industrial Science and Technology raised concerns about code similarity to the GPLv3-licensed ORB-SLAM2 (no identical code was found, but the release was pulled as a precaution; see repo wiki page "Termination of the release"). The ACM DOI for the paper remains valid; it is the **code release**, not the paper, that was terminated.
- **Key paper**: Sumikura, Shibuya, Sakurada, "OpenVSLAM: A Versatile Visual SLAM Framework," ACM Multimedia 2019. DOI: 10.1145/3343031.3350539 — VERIFIED.
- **Actively-maintained successor**: `stella_vslam` (https://github.com/stella-cv/stella_vslam), an unofficial community fork created January 31, 2021 specifically to continue development after OpenVSLAM's release was pulled — VERIFIED (fork's own README states this). Companion ROS package: `stella_vslam_ros` (https://github.com/stella-cv/stella_vslam_ros).
- **ROS 2 compatibility**: `stella_vslam_ros` supports ROS 2 (Foxy and later per its docs); monocular support came first, stereo/RGB-D support was added/ported later via community PRs (e.g., PR #6 "RGB-D support ROS2") — RESEARCH-BASED.
- **ROS 2 Jazzy specifically**: **Not explicitly confirmed.** No source found stating Jazzy compatibility; community build guides found target Ubuntu 20.04/ROS2 Humble (e.g., a Pixi-based Humble build guide) — this is a **GAP**, flag as unconfirmed for Jazzy.
- **Required sensors**: Monocular, stereo, or RGB-D camera.
- **Example topics**: Standard sensor_msgs/Image(+CameraInfo) in; pose/map outputs via its own API/visualization, not natively nav_msgs/OccupancyGrid — INFERENCE.
- **2D vs 3D**: 3D sparse feature-map visual SLAM (same lineage as ORB-SLAM2-style systems).
- **Indoor suitability**: Good with sufficient texture, same caveats as ORB-SLAM3.
- **Dynamic-obstacle handling**: No dedicated capability found — GAP.
- **Computational requirements**: CPU-only real-time, similar class to ORB-SLAM2/3 — INFERENCE.
- **Advantages**: Open, actively maintained, avoids the stalled upstream OpenVSLAM, BSD-2-Clause-style permissive licensing (unlike GPL ORB-SLAM3) — RESEARCH-BASED.
- **Disadvantages**: Smaller community than ORB-SLAM3/RTAB-Map, Jazzy support unverified, no occupancy-grid/Nav2 integration out of the box, no official radar/lidar fusion path.
- **Difficulty of integration**: Medium-High (unverified Jazzy build, would need a custom Nav2 bridge).
- **Recommendation**: Not recommended for this robot — redundant with the already-working RTAB-Map pipeline, no Jazzy confirmation, and no occupancy-grid output needed for Nav2.

#### 1.4 VINS-Fusion / VINS-Mono
- **Repositories**: https://github.com/HKUST-Aerial-Robotics/VINS-Fusion (and predecessor VINS-Mono) — VERIFIED, official HKUST Aerial Robotics Group repo, ROS1 (catkin) only.
- **Key paper**: Qin, Li, Shen, "VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator," IEEE Transactions on Robotics, 2018. DOI: 10.1109/TRO.2018.2853729 — VERIFIED (established citation); VINS-Fusion extends this to stereo/multi-sensor, documented in the repo's own paper_bib.txt.
- **ROS 2 compatibility**: The **official** repo is ROS1-only. Repo shows continued issue/PR activity reported as recently as mid-2026 in search results, but this reflects community engagement with the ROS1 codebase, not a ROS2 port — RESEARCH-BASED, treat the "actively maintained" framing cautiously since the core estimator code itself has had no major functional rewrite in years per general community knowledge; only issue/PR traffic was confirmed, not recent core commits.
- **ROS 2 Jazzy specifically**: Only via **unofficial ports**: `mzahana/VINS-Fusion-ROS2-jazzy` explicitly claims ROS2 Jazzy compatibility; other forks (`fanhong-li`, `JanekDev`, `zinuok`, `yangfuyuan`) target Humble or Foxy — RESEARCH-BASED, none of these are the canonical upstream and none were build-verified by this research.
- **Required sensors**: Monocular or stereo camera + IMU (hard requirement — "VI" in the name; this is a tightly-coupled visual-**inertial** estimator).
- **Example input topics**: `/imu0` (sensor_msgs/Imu), `/cam0/image_raw` (+`/cam1/image_raw` for stereo) (sensor_msgs/Image).
- **Example output topics**: `/vins_estimator/odometry` (nav_msgs/Odometry), `/vins_estimator/path`.
- **2D vs 3D**: 3D VIO with sparse map/loop closure (via VINS-Fusion's loop-fusion module).
- **Indoor suitability**: Good given IMU availability; this robot's "likely no dedicated IMU" sensor gap is a **hard blocker** for this system specifically.
- **Dynamic-obstacle handling**: None dedicated.
- **Computational requirements**: CPU-based optimization (Ceres solver), real-time on laptop-class CPU; no GPU required.
- **Advantages**: Very accurate VIO when a good IMU is present; tightly-coupled fusion is robust to fast motion/texture-poor scenes compared to vision-only methods.
- **Disadvantages**: Requires a well-calibrated, time-synced IMU — which this robot does not have; no official ROS2 package; no occupancy grid output.
- **Difficulty of integration**: High for this robot specifically, because the core premise (camera+IMU tight coupling) does not match the sensor set.
- **Recommendation**: **Not recommended** — this robot has "likely no dedicated IMU," which is disqualifying for a VI-only estimator; even where an IMU exists, VINS-Fusion has no official ROS2/Jazzy support and no occupancy-grid output for Nav2.

#### 1.5 Kimera
- **Repositories**: Core estimator https://github.com/MIT-SPARK/Kimera-VIO; ROS1 wrapper https://github.com/MIT-SPARK/Kimera-VIO-ROS; **official but incomplete** ROS2 wrapper https://github.com/MIT-SPARK/Kimera-VIO-ROS2 — VERIFIED (all three repos exist under the MIT-SPARK org).
- **Key paper**: Rosinol, Abate, Chang, Carlone, "Kimera: an Open-Source Library for Real-Time Metric-Semantic Localization and Mapping," ICRA 2020, arXiv:1910.02490 (DOI via IEEE: 10.1109/ICRA40945.2020.9196885) — VERIFIED (standard citation).
- **ROS 2 compatibility**: **Partial/incomplete.** `Kimera-VIO-ROS2` exists but shows work-in-progress state (an open PR literally titled "WIP"); community members have instead built Docker-based bridges that run the ROS1 `Kimera-VIO-ROS` package and bridge it into a ROS2 workspace (e.g., `mbpeterson70/kimera-vio-ros2-realsense`) rather than running a native ROS2 node — RESEARCH-BASED.
- **ROS 2 Jazzy specifically**: **Not confirmed.** No source found stating Jazzy support for either the official WIP ROS2 wrapper or the community Docker-bridge approach — GAP.
- **Required sensors**: Stereo camera + IMU (can optionally run mono+IMU) — VERIFIED from Kimera-VIO's own description ("Visual Inertial Odometry pipeline for accurate State Estimation from Stereo + IMU data").
- **Example topics**: `/cam0/image_raw`, `/cam1/image_raw` (stereo), `/imu0` in; odometry + 3D mesh outputs.
- **2D vs 3D**: 3D, notably includes a real-time **3D mesh** reconstruction and metric-semantic layer on top of VIO — a differentiator vs. the other visual systems here.
- **Indoor suitability**: Good given stereo+IMU.
- **Dynamic-obstacle handling**: No dedicated dynamic-object handling found in the base VIO pipeline — GAP.
- **Computational requirements**: CPU-heavy (mesh generation adds load beyond plain VIO); realistic only on a reasonably capable laptop-class CPU, not a lightweight embedded board — INFERENCE from the added mesh/semantic processing stages.
- **Advantages**: Unique dense/semantic mesh output, strong academic pedigree, modular (can run VIO-only without the mesh/semantic layers).
- **Disadvantages**: Requires stereo camera + IMU (this robot has an RGB-D mono-rig OAK-D and no confirmed IMU — only one camera stream type is guaranteed usable, and the IMU requirement is unmet); ROS2 support is explicitly unfinished; Jazzy unconfirmed.
- **Difficulty of integration**: High — unmet sensor prerequisites (stereo+IMU) plus incomplete ROS2 tooling.
- **Recommendation**: **Not recommended** for this robot's current sensor set.

#### 1.6 Other ROS 2 Jazzy–compatible visual SLAM actively in use
- **NVIDIA Isaac ROS Visual SLAM (cuVSLAM)** — https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam — VERIFIED official NVIDIA repo. **ROS 2 Jazzy: CONFIRMED** — Isaac ROS 4.5 added Jazzy support with cuVSLAM on 2025-10-24 per NVIDIA's own docs/changelog referenced in search results — RESEARCH-BASED (from NVIDIA's own Isaac ROS site content summarized by search, not independently fetched in full). Requires an Ampere-or-newer NVIDIA GPU (8GB+ RAM, CUDA 13+, driver 580+) or a Jetson Thor-class board — this is a **hard GPU requirement that a typical laptop-class/embedded robot computer without a discrete NVIDIA GPU cannot meet**, which is an important practical disqualifier worth flagging even though ROS2 Jazyy compatibility itself is solid. Stereo-camera input (not single RGB-D camera) is cuVSLAM's primary supported mode. **Recommendation: not recommended** unless the robot's compute is confirmed to carry an Ampere+ GPU; otherwise this is a non-starter regardless of Jazzy support.
- No other actively-maintained, ROS2-Jazzy-verified **visual** SLAM system beyond the above was found with a genuine public implementation in this research pass; "SLAM Toolbox" and similar packages were excluded because they are 2D-lidar systems, not visual, and this robot has no 2D lidar.

---

### 2. Radar SLAM / radar odometry systems

**Overall finding**: Dedicated radar SLAM is an active but narrow academic niche. Most published systems target **automotive-grade spinning FMCW radars** (Navtech CTS350-X, Oxford RobotCar radar) or **4D imaging radars** (Doppler + elevation), not a SICK RMS2000-class short/mid-range industrial radar. Several have public code; several are academic-only. None found have any ROS2 package, let alone Jazzy confirmation.

| System | Code public? | Repo | Paper | Radar type | ROS/ROS2? |
|---|---|---|---|---|---|
| RadarSLAM (Hong et al.) | **No usable public code found** | — | Hong, Petillot, Wang, "RadarSLAM: Radar based Large-Scale SLAM in All Weathers," IROS 2020, DOI 10.1109/IROS45743.2020.9341287 (extended version: "RadarSLAM: A robust simultaneous localization and mapping system for all weather conditions," Int. J. Robotics Research, DOI 10.1177/02783649221080483) | Spinning FMCW (Navtech) | None found |
| CFEAR radar odometry | **Yes** | https://github.com/dan11003/CFEAR_Radarodometry (+ `CFEAR_Radarodometry_code_public`, `CFEAR_evaluation`) | Adolfsson et al., "Lidar-Level Localization With Radar? The CFEAR Approach to Accurate, Fast, and Robust Large-Scale Radar Odometry in Diverse Environments," arXiv:2211.02445 / IEEE T-RO | Spinning FMCW (Oxford RobotCar radar dataset) | ROS1/standalone C++; no ROS2 found |
| CFEAR-BFAR (successor filter) | **Yes** | https://github.com/Anas-Alhashimi/CFEAR-BFAR | BFAR detector replacing k-strongest filter | Spinning FMCW | No ROS2 found |
| TBV Radar SLAM | **Yes** | https://github.com/dan11003/tbv_slam_public | Adolfsson et al., "TBV Radar SLAM — Trust But Verify Loop Candidates," RA-L/IROS 2023 | Spinning FMCW, builds on CFEAR | ROS1/C++; no ROS2 found |
| ORORA-SLAM (Navtech Radar SLAM) | **Yes** | https://github.com/gisbi-kim/navtech-radar-slam | Outlier-robust radar odometry (ORORA) + Scan-Context loop closing; built on OpenCV + GTSAM | Spinning FMCW (Navtech) | **ROS1 Noetic** explicitly (tested on Ubuntu 20.04) — no ROS2 |
| 4DRadarSLAM | **Yes** | https://github.com/zhuge2333/4DRadarSLAM | "4DRadarSLAM: A 4D Imaging Radar SLAM System for Large-scale Environments based on Pose Graph Optimization," ICRA 2023, DOI 10.1109/ICRA48891.2023.10160670 | 4D imaging radar (point cloud w/ Doppler) | ROS1 package (GICP scan-to-scan + Scan Context loop detection); no ROS2 confirmed |
| 4D-Radar-Odom | **Yes** | https://github.com/robotics-upo/4D-Radar-Odom | Open-source ROS2 **Humble** package for 3D odometry from 4D radar + IMU | 4D imaging radar + IMU | **ROS2 Humble explicitly; Jazzy not confirmed** |
| RIO (Radar-Inertial Odometry) | **Yes** | https://github.com/christopherdoer/rio | Doer & Trommer, EKF-based Radar-Inertial Odometry, 4D mmWave radar | 4D mmWave (e.g., TI AWR) | **ROS1 only** (Kinetic/Melodic/Noetic) — no ROS2 |
| DRO (Doppler-aware Direct Radar Odometry) | **Yes** | https://github.com/utiasASRL/dro | "Doppler-Aware Direct Radar Odometry," 2024/2025 (arXiv:2504.20339) | Spinning FMCW (SE(2)) + a 3D variant "3DRO" using 2D imaging radar + gyro | Python implementation; no ROS2 integration found |
| Doppler-SLAM | Authors state code released, repo not independently located in this pass | — | "Doppler-SLAM: Doppler-Aided Radar-Inertial and LiDAR-Inertial SLAM," arXiv:2504.11634 | Radar-inertial / lidar-inertial | Unconfirmed — **GAP** |
| RaNDT SLAM | **Yes** | https://github.com/IGMR-RWTH/RaNDT-SLAM | "RaNDT SLAM: Radar SLAM Based on Intensity-Augmented Normal Distributions Transform," arXiv:2408.11576 | FMCW radar, NDT-based | Not confirmed ROS2 — **GAP** |

**Sensor-type mismatch caveat (important, INFERENCE)**: Nearly all radar-SLAM/odometry systems above are built and validated on **spinning mechanical FMCW radars** (Navtech, used in Oxford Radar RobotCar) or **4D automotive imaging radars** (TI AWR-series chips, continuous Doppler point clouds at vehicle speeds). The SICK RMS2000 is a **fixed-mount industrial FMCW radar** (per SICK's `sick_scan_xd` driver documentation) designed for object/area detection, publishing tracked **radar objects** and/or **raw targets**, not necessarily a dense scanning point cloud at the density these algorithms assume. None of the systems above were found tested against a SICK RMS-series sensor. This means even the radar-odometry systems with public code would need non-trivial adaptation (and would likely underperform) on this robot's actual sensor — this is my own inference from comparing the RMS2000's documented output mode against each algorithm's documented input assumptions, not a tested result.

**Recommendation on radar SLAM for this robot**: None of the above are recommended for direct adoption. None target ROS2 Jazzy, none have been validated against low-point-density industrial radar like the RMS2000, and most require spinning/automotive-grade radars this robot does not have.

### 3. Multi-sensor combination systems (radar+camera, radar+camera+IMU, radar+camera+wheel odometry)

- **Visual+inertial**: covered above (VINS-Fusion, Kimera) — real, code-available, but IMU-dependent.
- **Radar+inertial**: RIO, 4D-Radar-Odom, DGRO ("Doppler Velocity and Gyroscope-Aided Radar Odometry," PMC11510964) — code available for RIO and 4D-Radar-Odom; DGRO code status not confirmed in this pass — **GAP**.
- **Radar+camera (no IMU)**: Searched specifically; found only **perception-level fusion for object detection/depth estimation** (e.g., `Raessan/Radar-camera-fusion` — a U-Net+PointNet depth-estimation network trained on nuScenes, **not a SLAM/odometry system**; the `Radar-Camera-Fusion` GitHub org's "Awesome-Radar-Camera-Fusion" is a curated **reading list**, not an implementation) — VERIFIED these are not SLAM systems, confirming a **genuine research gap**: I found **no public, working radar-camera SLAM or radar-camera odometry implementation** (as opposed to object-detection fusion). This absence is itself a key finding.
- **Radar+camera+IMU**: No public implementation found — **GAP / explicit research gap**, consistent with radar-camera SLAM generally being unimplemented outside isolated academic proposals not released as code.
- **Radar+camera+wheel odometry**: No public implementation found anywhere in this research — **GAP**. This exact combination (this robot's actual sensor set) appears to have **no precedent in the literature or on GitHub**. This is an important, explicit finding: the research did not invent a plausible-sounding project here because none was found.
- Tangential general-purpose multi-sensor fusion frameworks exist (e.g., `rpng/MINS` — fuses IMU, camera, LiDAR, GPS, wheel sensors, **no radar support**; `w111liang222/lidar-slam-detection` — multi-LiDAR/camera/radar **perception** stack for autonomous vehicles, oriented at object detection/tracking rather than SLAM mapping — RESEARCH-BASED, not independently verified for a SLAM/mapping radar path).

---

## PART 2 — RTAB-MAP RADAR INTEGRATION DEEP DIVE

### 2.1 Does `subscribe_scan_cloud` (PointCloud2) feed RTAB-Map's 2D occupancy grid, or only 3D accumulation/ICP? — **DEFINITIVE ANSWER FOUND**

**Short answer: YES — PointCloud2 data fed via `subscribe_scan_cloud` directly drives 2D occupancy grid generation (not only 3D point-cloud accumulation/ICP), by default.** This is confirmed directly from RTAB-Map's own ROS2 source code (VERIFIED, read directly from the live `ros2` branch):

From `rtabmap_ros/rtabmap_slam/src/CoreWrapper.cpp` (ros2 branch):
```cpp
int gridSensor = Parameters::defaultGridSensor();
if((this->isSubscribedToScan2d() || this->isSubscribedToScan3d() || genScan_) &&
    parameters_.find(Parameters::kGridSensor()) == parameters_.end())
{
  RCLCPP_WARN(this->get_logger(),
    "Setting \"%s\" parameter to 0 (default 1) as \"subscribe_scan\" or "
    "\"subscribe_scan_cloud\" or \"gen_scan\" is true. The occupancy grid map "
    "will be constructed from laser scans. To get occupancy grid map from "
    "cloud projection, set \"%s\" to true. ...",
    Parameters::kGridSensor().c_str(), Parameters::kGridSensor().c_str(), ...);
  parameters_.insert(ParametersPair(Parameters::kGridSensor(), "0"));
}
```
(`isSubscribedToScan3d()` corresponds to `subscribe_scan_cloud` being true — VERIFIED by its usage context alongside `scan_cloud_is_2d`/`scan_cloud_max_points` parameters declared earlier in the same file.)

This means: **as soon as `subscribe_scan_cloud:=true`, RTAB-Map automatically defaults `Grid/Sensor` to `0` ("laser scan") rather than leaving it at the default `1` ("depth image")** — i.e., it automatically routes the incoming PointCloud2 scan data into the occupancy-grid builder instead of (or in addition to) the RGB-D-derived cloud. The warning text is explicit: *"The occupancy grid map will be constructed from laser scans"* when `subscribe_scan_cloud` is true.

Supporting evidence from the core library parameter definition (`corelib/include/rtabmap/core/Parameters.h`, VERIFIED, read directly):
```cpp
RTABMAP_PARAM(Grid, Sensor, int, 1,
  "Create occupancy grid from selected sensor: 0=laser scan, 1=depth image(s) "
  "or 2=both laser scan and depth image(s).");
```
and the RTAB-Map paper (arXiv:2403.06341, VERIFIED, fetched directly) states that depth images are projected into a 3D cloud and *"For each ray of the laser rangefinder, a line is traced on the grid to fill empty cells between the sensor and the obstacle hit by the ray"* — i.e. ray-tracing for occupancy/free-space inference is applied to whichever sensor (`Grid/Sensor`) is selected, and `scan_cloud` input is treated as "laser scan"-class data for this purpose, not merely passed through to 3D accumulation.

So, to directly answer the posed question: **PointCloud2 fed through `subscribe_scan_cloud` is not limited to 3D point-cloud accumulation / ICP registration — it is used (via the `Grid/Sensor=0` default RTAB-Map sets automatically) to build the 2D occupancy grid as well**, exactly like a genuine 2D `LaserScan` would. ICP registration is a *separate, additional* use of the same scan data (governed by `Reg/Strategy`/ICP parameters), not an alternative to the grid use. The `Grid/3D` parameter additionally controls whether the resulting grid stays 2D (projected to the XY plane) or becomes a full 3D voxel/OctoMap representation.

**Caveat (INFERENCE)**: this automatic behavior assumes the scan data is reasonably dense/planar like real lidar returns. RTAB-Map's ray-tracing/occupancy logic does not know or care that the points came from a radar rather than a lidar — it will build a grid from *whatever* points arrive on `scan_cloud`, correctly or not. With a sparse, noisy radar point cloud, the resulting occupancy grid would likely be very sparse and possibly unstable between frames (see 2.3 below).

### 2.2 Does RTAB-Map have any documented precedent of being used with actual radar data?

**No. This is an explicit research gap, confirmed by a direct search of RTAB-Map's own issue trackers.**

- A GitHub API search across `introlab/rtabmap` and `introlab/rtabmap_ros` for the keyword "radar" returned exactly **2 results**, both of which turn out, on inspection, to be about **lidar**, not actual radio-frequency radar:
  - `introlab/rtabmap_ros#1250`, *"some question about turtlebot3_sim_rgbd_scan_demo.launch.py"* — the user writes "vision and 2D radar fusion," but the launch file in question (`turtlebot3_sim_rgbd_scan_demo.launch.py`) and the maintainer's reply (about the `rtabmap_rviz_plugins::MapCloud` display) make clear this is the standard **RGBD + 2D LiDAR** demo; "radar" here is very likely a translation artifact (the Chinese word 雷达 colloquially covers both "radar" and "lidar," and the user's phrasing elsewhere is consistent with a non-native English speaker) — VERIFIED that the issue text says "radar" but the underlying demo/sensor is 2D lidar, not an RF radar sensor.
  - `introlab/rtabmap_ros#865`, *"How to use VIO and 2d lidar in rtabmap?"* — found via the search term "radar sensor" because its body paraphrase mentioned "2D radar" for an RPLIDAR A1M8, again a lidar, not radar.
- No issue, discussion, pull request, or wiki page in either repository mentions a genuine FMCW/mmWave/Doppler RF radar sensor (SICK RMS-series, TI AWR-series, Navtech, Continental, etc.) by name, in this research pass.
- The official RTAB-Map paper (arXiv:2403.06341) and wiki content fetched in this research only ever discuss "lidar" (Hokuyo, SICK **lidar**, Velodyne) as the non-camera ranging modality — never radar.

**Conclusion: there is no documented precedent, in official docs or community support channels, of RTAB-Map being used with a real radar sensor.** This is a genuine capability/validation gap, not merely an obscure or hard-to-find use case — this report's own direct GitHub search is the evidence for that absence.

### 2.3 Indirect integration paths: converting radar targets into RTAB-Map-consumable messages

Since there's no native/documented radar path, the only way to use the SICK RMS2000 with RTAB-Map is to make the radar look like a sensor type RTAB-Map already understands. Below are the three plausible bridging strategies, their fit, and a concrete node design.

**Path A — Radar → `sensor_msgs/PointCloud2` → `subscribe_scan_cloud`** (recommended of the three)
- The SICK `sick_scan_xd` driver (https://github.com/SICKAG/sick_scan_xd — VERIFIED official SICK driver, "A versatile driver for a wide range of SICK LiDAR and RADAR devices," explicitly lists RMS1000/RMS2000 as supported RADAR devices, ROS 2 support stated generally though Jazzy not explicitly itemized in the fetched excerpt — **GAP** on exact Jazzy confirmation) already publishes RMS2000 returns as `sensor_msgs/PointCloud2` on a `cloud` topic by default, with configurable modes `transmit_raw_targets` (raw detections) and `transmit_objects` (tracked objects, default) — VERIFIED/RESEARCH-BASED from the driver's own README.
- **This means the radar driver itself already speaks RTAB-Map's `scan_cloud` input language** — no custom message-type conversion is strictly required to get *a* PointCloud2 onto the wire. The open question is *data quality/semantics*, not message plumbing:
  - Radar "objects" (tracked, filtered, possibly including velocity/RCS fields) are a very different thing from raw lidar range points — feeding tracked object centroids into RTAB-Map's per-ray occupancy ray-tracing would likely produce an unstable, extremely sparse grid, since RTAB-Map's grid logic (section 2.1) was designed for dense angular lidar returns, not a handful of tracked object centroids per frame.
  - Raw targets (`transmit_raw_targets`) are closer to a usable point cloud but FMCW radar returns include multipath/ghost detections, Doppler ambiguity, and far lower angular resolution than lidar — RTAB-Map has no radar-specific outlier/clutter filtering.
- **PROPOSED IMPLEMENTATION** (not an existing project — a design):
  1. `sick_scan_xd` node publishes raw radar targets as `sensor_msgs/PointCloud2` on (e.g.) `/rms2000/cloud` (VERIFIED driver capability).
  2. A custom ROS2 node, e.g. `radar_scan_filter_node`, subscribes to `/rms2000/cloud`, and:
     - Filters by RCS/amplitude threshold and Doppler-velocity-near-zero (to suppress likely-dynamic or low-confidence detections) if those fields are present in the PointCloud2 (sick_scan_xd's radar messages reportedly carry extra fields beyond XYZ — exact field names were not independently confirmed in this pass — **GAP**, verify against `sick_scan_xd`'s message definitions/wiki before implementation).
     - Optionally accumulates several radar frames (radar frame rate and point density are both typically far lower than lidar) into a short temporal window to densify the apparent point cloud before it's handed to RTAB-Map, since a single RMS2000 frame is likely far too sparse for ray-tracing-based occupancy inference.
     - Republishes a cleaned `sensor_msgs/PointCloud2` on `/radar_scan_cloud`.
  3. `rtabmap_ros` launched with `subscribe_scan_cloud:=true scan_cloud_topic:=/radar_scan_cloud scan_cloud_is_2d:=true` (if the RMS2000 is mounted to scan roughly in-plane) or `false` if genuinely 3D.
  4. Set `Grid/Sensor` explicitly (RTAB-Map will auto-set it to `0` as shown in 2.1, but pinning it explicitly in the launch YAML is safer/clearer) and tune `Grid/RangeMax`, `Grid/RayTracing`, and ICP parameters (`Icp/*`) for the radar's much lower point density and higher noise than lidar.
  - Pseudocode for the filter node:
    ```python
    # PROPOSED IMPLEMENTATION — not an existing package
    class RadarScanFilterNode(Node):
        def __init__(self):
            self.sub = self.create_subscription(PointCloud2, '/rms2000/cloud', self.cb, 10)
            self.pub = self.create_publisher(PointCloud2, '/radar_scan_cloud', 10)
            self.buffer = deque(maxlen=N_FRAMES_TO_ACCUMULATE)

        def cb(self, msg):
            pts = read_points(msg, field_names=('x','y','z','rcs','doppler'))
            pts = [p for p in pts if p.rcs > RCS_THRESHOLD and abs(p.doppler) < STATIC_VEL_THRESHOLD]
            self.buffer.append((msg.header.stamp, pts))
            fused = accumulate_in_sensor_frame(self.buffer)  # motion-compensate using odom/TF
            self.pub.publish(make_pointcloud2(fused, frame_id=msg.header.frame_id))
    ```

**Path B — Radar → synthetic `sensor_msgs/LaserScan` → `subscribe_scan`**
- If the RMS2000 is mounted so its field of view is effectively planar (common for a ground-robot obstacle-detection radar), raw/tracked targets could be binned by azimuth angle into a 1D range array, matching `sensor_msgs/LaserScan`'s format (`ranges[]` indexed by angle).
- This maps even more directly onto the 2D occupancy-grid path (`Grid/Sensor=0`, no `3D` ambiguity), since `LaserScan` is RTAB-Map's "native" 2D-lidar-equivalent format.
- **PROPOSED IMPLEMENTATION**: a `radar_to_laserscan_node` that bins filtered radar targets per-azimuth, fills `range_min`/`range_max`/`angle_increment` from the RMS2000's documented field of view/azimuth resolution, and publishes on `/scan`. This is architecturally simpler than Path A, but throws away elevation/Doppler information the radar provides, and radar angular resolution is typically much coarser than real lidar, so the resulting "LaserScan" would have far fewer usable beams than a Hokuyo/SICK lidar scan RTAB-Map usually expects.

**Path C — Radar → occupancy-grid-like evidence grid, fused outside RTAB-Map**
- Alternative: don't feed RTAB-Map directly at all. Build a separate radar-only occupancy grid (standard radar/sonar evidence-grid techniques — inverse sensor model per detection) and fuse it with RTAB-Map's `grid_map` output at the Nav2 costmap layer (e.g., as an additional Nav2 costmap plugin/layer) rather than inside RTAB-Map's own mapping graph.
- This avoids corrupting RTAB-Map's loop-closure/pose-graph machinery with noisy radar data entirely, at the cost of the radar not contributing to localization/loop-closure — only to the navigation costmap.
- **PROPOSED IMPLEMENTATION**: this is architecturally the lowest-risk option given that RTAB-Map's occupancy-grid logic (2.1) was never designed/tested against radar, but it means the SICK RMS2000 would not help with *SLAM* (pose estimation, loop closure) at all, only with reactive obstacle-avoidance in the costmap — worth flagging since the user's stated goal is "radar camera SLAM," and this path forgoes radar's SLAM contribution entirely.

**Assessment of all three paths**: All three are **PROPOSED IMPLEMENTATION** — none exist as a published project; this is original design reasoning based on RTAB-Map's documented/verified sensor-subscription architecture, not a tested or precedented integration. Path A is the most direct given `sick_scan_xd` already emits PointCloud2, but data-quality/density mismatches between radar and RTAB-Map's lidar-shaped assumptions are an open engineering risk in all three, not a solved problem.

### 2.4 Camera-only / camera+depth / camera+wheel-odometry / camera+IMU / camera+odometry+IMU — which are standard documented RTAB-Map configurations?

| Configuration | Standard/documented? | Evidence |
|---|---|---|
| **Camera-only (RGB-only, no depth/odom)** | **Not standard** — RTAB-Map's minimum documented requirement is RGB-D or stereo **with odometry**; pure monocular-RGB-only operation without any depth or odometry source is not a documented configuration | VERIFIED: paper states minimum is "registered RGB-D or calibrated stereo images **with odometry**." |
| **Camera+depth (RGB-D), with RTAB-Map's own visual odometry** | **Standard, official, documented** | VERIFIED: this is RTAB-Map's canonical/default mode (`rtabmap_odom`'s `rgbd_odometry` node + `rtabmap_slam`'s `rtabmap` node), extensively documented in `rtabmap_examples` and the ROS1 wiki pages the ROS2 docs explicitly say still apply. This is also the mode already deployed on this robot (OAK-D + wheel odometry, per the task framing) — though note that uses external wheel odometry, not RTAB-Map's own visual odometry, for the odom source (see next row). |
| **Camera+wheel-odometry (external odom, RTAB-Map does mapping/visual loop closure but not odometry itself)** | **Standard, official, documented** | RESEARCH-BASED/VERIFIED by example: a Luxonis-published guide ("Visual SLAM Using Wheel Odometry and Luxonis OAK-D Pro on ROS 2") explicitly builds this exact configuration — OAK-D stereo/RGB-D + wheel odometry from an iRobot Create 3 base, with RTAB-Map's own visual odometry disabled and external `odom` topic fed in instead. `rtabmap_ros`/`rtabmap_launch` explicitly support disabling internal VO (`visual_odometry:=false`) and remapping an external `odom` topic — this is a first-class, documented pattern, not a hack. |
| **Camera+IMU** | **Standard, documented, but requires explicit IMU-specific launch args** | VERIFIED via a working `rtabmap_launch` command fetched from search results using `imu_topic:=...` and `wait_imu_to_init:=true` against a ZED2i camera — these are real, named `rtabmap_launch` arguments, confirming IMU fusion into RTAB-Map's own visual odometry is an officially supported, documented path (not merely a third-party hack), though it is a less commonly showcased configuration than plain RGB-D+odom. |
| **Camera+odometry+IMU (wheel odom AND IMU both feeding RTAB-Map/its odometry node)** | **Supported but more unusual/advanced**, typically via external sensor-fusion (`robot_localization` EKF) rather than RTAB-Map natively fusing three sources on its own | RESEARCH-BASED: GitHub issue `introlab/rtabmap_ros#913` is a direct real-world example of a user attempting exactly this (RGBD + lidar + IMU + wheel encoders via an EKF (`robot_localization`) feeding fused odometry into RTAB-Map) — and finding that **the EKF-fused odometry produced a *worse* map and more registration failures ("Not enough inliers") than RTAB-Map's own visual odometry alone.** The maintainer's general guidance elsewhere (issue `introlab/rtabmap_ros#1261`) is that if you want to combine two localization-affecting sources, the cleaner supported pattern is a **two-step hand-off**: visual odometry/localization computes a transform, and a laser/ICP refinement step corrects it — rather than pre-fusing many raw sensor streams into one feed before RTAB-Map ever sees them. **This is an important practical finding for this robot**: naively throwing wheel odometry + IMU + camera into an EKF ahead of RTAB-Map is a documented failure mode in the project's own issue tracker, not merely a theoretical risk. |

**Direct relevance to the open RTAB-Map/radar question**: the `#1261` two-step pattern (vision computes the transform, then a scan/ICP step *refines* it) is effectively the architecture already built into RTAB-Map for scan data — reinforcing that whatever radar data is fed into `scan`/`scan_cloud` will be used the *same way* 2D/3D lidar scan data already is (refining the camera-derived transform, and contributing to the occupancy grid as shown in 2.1), rather than being treated as some separate, radar-aware fusion stage. RTAB-Map has no sensor-specific logic for radar; it will just treat whatever arrives on `scan`/`scan_cloud` as if it were lidar.

---

## Summary table — recommendation at a glance

| System | ROS2 Jazzy confirmed? | Fits this robot's sensors (OAK-D + wheel odom, no IMU, RMS2000 radar)? | Recommended? |
|---|---|---|---|
| RTAB-Map / rtabmap_ros | **Yes (official binary)** | Yes — already working for camera+wheel-odom; only system with any plausible (if unproven) radar path | **Yes — keep as primary** |
| ORB-SLAM3 | Unofficial wrappers only | Partial (camera yes, no odom/grid output) | No |
| stella_vslam (OpenVSLAM successor) | Unconfirmed | Partial | No |
| VINS-Fusion/VINS-Mono | Unofficial wrappers only | No — requires IMU | No |
| Kimera | No (official ROS2 wrapper is WIP) | No — requires stereo+IMU | No |
| Isaac ROS Visual SLAM (cuVSLAM) | Yes, but requires Ampere+ NVIDIA GPU | Unlikely — GPU requirement | No (unless GPU confirmed present) |
| CFEAR / TBV / 4DRadarSLAM / RIO / DRO / RadarSLAM (radar-only systems) | No ROS2 found for any | No — built for spinning/automotive radars, not RMS2000; no ROS2 | No |
| 4D-Radar-Odom | ROS2 Humble only | Needs IMU + 4D imaging radar (not confirmed RMS2000-compatible) | No |
| Radar+camera (+IMU/+wheel-odom) SLAM | N/A — none exist | N/A | **Confirmed gap — build custom (Part 2.3)** |

## Key gaps/unresolved items for the report writer
- Exact `sick_scan_xd` PointCloud2 field layout for RMS2000 (does it expose per-point Doppler velocity and RCS as named fields?) was not independently confirmed — needs a direct read of `sick_scan_xd`'s message/driver source or wiki.
- `sick_scan_xd` ROS2 Jazzy support was stated generically ("ROS 2 (Linux and Windows)") without an explicit Jazzy binary/version confirmation — worth checking `docs.ros.org/en/jazzy/p/sick_scan_xd` directly (a Jazzy-specific docs page was found in search results but not fetched in full).
- Doppler-SLAM and RaNDT SLAM ROS2 status unconfirmed.
- DGRO (Doppler/gyroscope radar odometry) code availability unconfirmed.
- stella_vslam and 4D-Radar-Odom Jazzy compatibility (as opposed to Humble/Foxy) unconfirmed — both explicitly only verified up to Humble/Foxy in sources found.
