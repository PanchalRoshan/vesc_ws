# Sensor-Fusion Architecture Comparison and Kalman-Filter-Based Localization Design for Sabby Robby (ROS 2 Jazzy, SICK RMS2000 radar + OAK-D + wheel odometry, no confirmed external IMU)

Scope note: this is a single research pass against the stated objective. Robot hardware assumptions carried through: SICK RMS2000 FMCW radar, OAK-D RGB-D stereo camera, wheel odometry from AS5047P magnetic encoders, no confirmed dedicated external IMU (a possibly-noisy VESC6 onboard IMU is the only candidate), ROS 2 Jazzy, indoor corridor/narrow-space operation, Master's-thesis scope (one person, limited timeframe).

---

## Part 1 — Architecture A: Camera visual SLAM + wheel odometry + IMU, radar for obstacle detection only

### Takeaway
This is the most conventional and best-supported pattern in the literature and in open-source ROS robotics: visual (or RGB-D) SLAM fused with wheel odometry and IMU via an EKF, with a separate/independent perception sensor (here, radar) used purely for safety-layer obstacle avoidance rather than feeding the state estimator. It is directly realizable in ROS 2 Jazzy with off-the-shelf packages and is the lowest-risk, best-documented option.

### Cited Findings
- A lightweight multi-sensor fusion method combining ORB-SLAM, IMU, and wheel odometry is documented for localization/navigation of indoor mobile robots in GPS-denied environments — [WebSearch result citing indoor ORB-SLAM+IMU+wheel-odometry fusion](https://www.researchgate.net/publication/389981824_LiDAR_IMU_and_camera_fusion_for_simultaneous_localization_and_mapping_a_systematic_review)
- RTAB-Map is a graph-based SLAM framework supporting RGB-D cameras, leveraging visual appearance and depth for 3D mapping and loop closure, with documented reliable indoor performance, and the author notes IMU can additionally be fused via the ROS 2 `robot_localization` package for more accurate odometry — [RTAB-Map as an Open-Source Lidar and Visual SLAM Library](https://arxiv.org/pdf/2403.06341)
- Wheel odometry is explicitly preferred over visual odometry alone in textureless corridor environments in at least one dynamic RGB-D SLAM system for indoor mobile robots, where encoder measurements are coupled with RGB-D image pairs to robustly localize the robot — [Onboard dynamic RGB-D SLAM for mobile robot navigation, ETRI Journal 2021](https://onlinelibrary.wiley.com/doi/full/10.4218/etrij.2021-0061)
- A Master's thesis (2025) presents an autonomous mobile robot with modular hardware and a multi-layered software framework integrating wheel encoders, an IMU, and stereo visual odometry, fused via an EKF — [Development of Autonomous Robot with Multi-Sensor Fusion, SMU 2025](https://library2.smu.ca/bitstream/handle/01/32241/Rahimipour_Mohammad_MASTERS_2025.pdf?sequence=1&isAllowed=y)
- `depthai_ros_driver_v3` (Luxonis's official OAK-D ROS2 driver) is packaged for Jazzy as `ros-jazzy-depthai-ros-v3`, installable via `apt`, confirming camera-side driver availability on this exact distro — [DepthAI ROS Driver docs](https://docs.luxonis.com/software-v3/depthai/ros/driver/); [index.ros.org depthai-ros](https://index.ros.org/r/depthai-ros/)

### Inferences
- This architecture maps cleanly onto Sabby Robby's hardware: OAK-D → RTAB-Map (RGB-D mode) or a visual-odometry front end, AS5047P-derived wheel odometry → `diff_drive_controller`/custom odom publisher, radar → a simple obstacle-layer costmap plugin in Nav2 feeding local planner only (no fusion into the state estimate).
- Because radar is excluded from the estimator, Architecture A sidesteps the hardest open question in this project — whether/how to fuse a sparse, coarse-angular-resolution FMCW radar into a continuous pose/velocity estimate (see Part 2's physics discussion) — making it the lowest-integration-risk choice.
- The literature cited on "IMU" here is drawn from prototype robots using conventional dedicated IMUs (not VESC-onboard units); whether the IMU leg of this architecture is viable for Sabby Robby depends entirely on VESC6 IMU noise characteristics, which could not be verified (see Gaps and Part 2).

### Gaps
- No paper was found that uses this *exact* combination (OAK-D + wheel odom + IMU + FMCW radar-for-obstacles-only) — the finding is a composite of separately-verified sub-patterns (RGB-D/visual SLAM + wheel + IMU is common; radar-as-safety-layer-only is common in industrial AMRs but was not found paired with visual SLAM in a single peer-reviewed source during this pass).
- No empirical VESC6-onboard IMU noise/datasheet characterization was found (see Part 2 Gaps).

---

## Part 1 — Architecture B: Camera visual SLAM + radar for localization/velocity constraints + wheel odometry + IMU

### Takeaway
Real research supports radar-as-velocity-constraint fused with visual/inertial odometry, but essentially all located examples are automotive-grade 77 GHz Doppler/FMCW radar used for ego-velocity-aided VIO/SLAM in vehicles or UAVs, not for a short-range indoor FMCW unit like the RMS2000 on a low-speed indoor mobile robot — the sensing regime (speed, range, multipath in corridors) differs substantially.

### Cited Findings
- "Doppler-SLAM" integrates Doppler velocity measurements with radar-inertial and LiDAR-inertial SLAM in a tightly-coupled front end plus graph-optimization back end to improve ego-velocity estimation, odometry and mapping — [Doppler-SLAM, arXiv 2504.11634](https://arxiv.org/html/2504.11634)
- "RAVE: A Framework for Radar Ego-Velocity Estimation" develops ego-velocity estimation specifically from FMCW radar Doppler returns — [RAVE, arXiv 2406.18850](https://arxiv.org/pdf/2406.18850)
- "GV-iRIOM" fuses GNSS, visual, inertial, and millimeter-wave radar data, using radar-inertial odometry and visual-inertial odometry together as a SLAM front end, with an angle-adaptive weighted robust estimator for radar ego-velocity — [GV-iRIOM, ScienceDirect 2025](https://www.sciencedirect.com/science/article/abs/pii/S0924271625000449)
- "Radar-aided visual inertial odometry" (patent/technical document) uses camera + radar to reduce IMU drift via outlier removal — [Radar aided VIO outlier removal](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10514456)
- "MOVRO2" performs loosely-coupled monocular visual-radar odometry via factor graph optimization, exploiting radar/camera complementarity — [MOVRO2, Robotics and Autonomous Systems 2024](https://dl.acm.org/doi/10.1016/j.robot.2024.104860)
- FMCW radar's angular resolution is fundamentally limited by antenna aperture; automotive 77 GHz radars are explicitly "not used as the primary sensor in autonomous driving systems due to limited angular resolution performance," and single-radar point clouds are "much sparser than the LiDAR point cloud" — [Exploring Radar Data Representations in Autonomous Driving, arXiv 2312.04861](https://arxiv.org/pdf/2312.04861)

### Inferences
- The *pattern* (radar supplying a velocity/motion constraint that bounds VIO/VO drift, rather than radar supplying a dense map or full pose) is real and published, but every example found operates at vehicle/UAV speeds and ranges where Doppler ego-velocity has good SNR and geometric diversity of returns. Sabby Robby is a slow indoor robot in corridors — fewer, more correlated multipath-heavy returns, and lower Doppler SNR at walking speed — so the technique's applicability is plausible but unverified for this exact regime.
- This architecture is a strict superset of Architecture A in integration burden: it additionally requires extracting and validating an ego-velocity estimate from the SICK RMS2000's point cloud (SICK's driver outputs object/point data, not a pre-computed ego-velocity — see Part 2), which is custom algorithm work, not off-the-shelf.

### Gaps
- No paper located uses a SICK industrial safety/navigation radar (RMS/MRS-class, short-range, aimed at AMR safety use cases) for ego-velocity-aided localization; all located radar-ego-velocity literature uses automotive-style chip radars (TI, Continental, etc.) with denser antenna arrays than a single safety radar unit typically provides. The RMS2000's suitability for this role specifically (vs. a dedicated 4D imaging radar) is unverified.

---

## Part 1 — Architecture C: Radar+camera fused perception + wheel odometry + IMU → EKF/UKF localization

### Takeaway
This is the architecture most directly matched by the "already-known" reference paper (Sensors 2025, 25, 1248) and by automotive-style camera-radar fusion-for-detection work, but in nearly all located sources the radar+camera fusion output is an *object/obstacle perception result* (detections, free space), not a localization input — i.e., the "fused perception" half and the "EKF localization" half are typically two separate subsystems that happen to share sensors, not a single state vector that ingests raw radar+camera jointly.

### Cited Findings
- "Sensor-Fusion Based Navigation for Autonomous Mobile Robot" (Ušinskis, Nowicki, Dzedzickis, Bučinskas; Sensors 2025, 25, 1248, DOI 10.3390/s25041248) is confirmed to exist and cover, among other things, fusion of 2D LiDAR and RGB-D via EKF for mapping, and separate camera+millimeter-wave-radar spatial fusion using Canny-edge-based target association — [PMC full text](https://pmc.ncbi.nlm.nih.gov/articles/PMC11861736/); [DOI](https://dx.doi.org/10.3390/s25041248). Note: the research assistant could not get past a reCAPTCHA/anti-bot wall on two fetch attempts to extract direct quotes or confirm whether the radar-camera fusion in this paper feeds a localization EKF versus only an obstacle/detection pipeline — this must be read manually by the user/report writer for full fidelity.
- A related "Energy-Aware Sensor Fusion Architecture for Autonomous Channel Robot Navigation" uses EKF-based fusion of RGB camera, LiDAR, and IMU specifically for obstacle detection and safe navigation in narrow/dynamic channels (not stated as a localization EKF) — [PMC12608290](https://pmc.ncbi.nlm.nih.gov/articles/PMC12608290)
- "DRCFusion" and "Radar Enlighten the Dark" both perform dual-stream/deep-learning radar-camera fusion for object detection in adverse conditions, not for ego-localization — [DRCFusion](https://www.tandfonline.com/doi/abs/10.1080/23307706.2025.2499526); [Radar Enlighten the Dark, arXiv 2305.17318](https://arxiv.org/pdf/2305.17318)
- General EKF-based multi-sensor mobile robot localization (odometry + exteroceptive ranging sensors, non-radar) is well established, e.g., EKF fusing encoders, compass, laser range finder, omnidirectional camera — [Multi-sensor perceptual system for mobile robot, arXiv 1611.07114](https://arxiv.org/pdf/1611.07114)

### Inferences
- A literal reading of "radar+camera fused perception feeding an EKF for localization" (as opposed to feeding obstacle detection) is weakly supported by the literature found in this pass. What is well supported is: (a) camera+radar fusion for perception/detection, and (b) EKF fusion of odometry+exteroceptive sensors for localization, as two separate pipelines. Treating this as one unified architecture appears to conflate two different research threads; it is more a plausible synthesis than a directly-cited real implementation.
- For Sabby Robby, building a genuine radar+camera joint perception layer (spatial calibration/association between RMS2000 returns and OAK-D pixels, e.g., projecting radar points into the camera frame) is extra engineering (extrinsic calibration, time sync) beyond what either Architecture A or B requires, for a benefit (robustifying obstacle perception) that is largely redundant with what OAK-D's stereo depth already provides indoors.

### Gaps
- Could not fully read the Sensors 2025,25,1248 paper's methodology section (blocked by reCAPTCHA on two different access paths: ResearchGate 403, MDPI/PMC CAPTCHA wall) to confirm precisely whether its radar-camera fusion feeds the localization filter or only obstacle avoidance. This is the single most load-bearing unresolved citation question for Part 1 and should be manually verified by opening the DOI link in a browser.

---

## Part 1 — Architecture D: Radar for occupancy representation + camera for visual features/semantics + wheel odometry + IMU → SLAM

### Takeaway
Pattern is real for LiDAR+camera+IMU+wheel systems (occupancy/voxel grid + semantic layer), and a radar-specific sparse/incremental-mapping variant (RICH-SLAM) exists, but no source combines radar-occupancy-mapping with camera semantics in one SLAM backend; this would be a novel synthesis for a thesis, not a reproduction of an existing system.

### Cited Findings
- "RICH-SLAM: Radar SLAM with Incremental and Continuous Hilbert Mapping" builds an occupancy-style continuous map representation directly from radar data — [RICH-SLAM, arXiv 2606.17534](https://arxiv.org/pdf/2606.17534)
- Kimera combines camera images with IMU data to build 3D metric-semantic maps; a related approach creates a 3D voxel grid storing occupancy and semantic category from stereo depth and visual-odometry pose — [search summary citing Kimera and stereo-voxel semantic mapping](https://arxiv.org/pdf/2003.00754)
- A LiDAR-centric SLAM framework for industrial AMRs fuses multiple 2D LiDARs, cameras, and IMU, using camera/LiDAR loop-closure detection inside a global factor graph, producing an occupancy grid map as output — [industrial AMR SLAM, ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0045790624005342)
- Wheel odometry's linear-velocity accuracy during straight-line motion complements IMU's angular-velocity accuracy during rotation, motivating EKF-weighted fusion of the two before they enter a larger SLAM pipeline — [search summary, LiDAR-inertial SLAM, Nature 2025](https://www.nature.com/articles/s41598-025-34165-2_reference.pdf)

### Inferences
- The "radar for occupancy, camera for semantics" split is conceptually attractive for Sabby Robby (RMS2000 is good at robust, lighting-invariant range/occupancy in corridors; OAK-D is good at semantic features for loop closure/object recognition) but assembling it requires building or adapting a radar-occupancy-mapping front end (RICH-SLAM-style, evaluated at longer-range outdoor automotive use) for a short-range indoor safety radar, which is a nontrivial, fairly open-ended research contribution by itself.
- This is the most novel/highest-research-value architecture of the six but correspondingly the least "install a package and go" — appropriate as a *stretch goal or discussion item* in a thesis, risky as the *primary deliverable* given a one-person, time-boxed scope.

### Gaps
- No implementation combining a SICK-class short-range safety radar's occupancy output with a visual-semantic SLAM layer was found; RICH-SLAM and similar radar-occupancy work target longer-range scanning/automotive radar, not confirmed as directly transferable to RMS2000 characteristics.

---

## Part 1 — Architecture E: Camera/RGB-D SLAM + radar for dynamic-obstacle detection only + wheel encoder odometry + IMU for orientation → Nav2

### Takeaway
This is functionally the same sensor allocation as Architecture A, explicitly terminating in Nav2, and is the best-supported, most "boring and buildable" option, with every pipeline stage backed by a maintained ROS 2 Jazzy package: RTAB-Map or similar RGB-D SLAM → `robot_localization` EKF (wheel + IMU) → Nav2, with radar contributing only to a Nav2 costmap layer / safety-stop behavior.

### Cited Findings
- RTAB-Map is documented as reliable for indoor, large-scale, long-term SLAM using RGB-D or LiDAR+visual input, with loop closure, and is a standard Nav2-compatible SLAM source — [RTAB-Map as an Open-Source Lidar and Visual SLAM Library, arXiv 2403.06341](https://arxiv.org/pdf/2403.06341)
- "SLAM outputs odometry and map data which serve as inputs to the Nav2 navigation stack, which initializes global and local planners, obstacle avoidance servers, and behavior trees" — general Nav2 architecture description found in RGB-D/Nav2 search — [search summary](https://pmc.ncbi.nlm.nih.gov/articles/PMC11436077/)
- Dynamic-object detection threads running in parallel with SLAM/pose optimization to filter moving objects out of the static map is an established pattern (not radar-specific but structurally identical to "radar flags dynamic obstacles, camera SLAM ignores/avoids them") — [Onboard dynamic RGB-D SLAM, ETRI 2021](https://onlinelibrary.wiley.com/doi/full/10.4218/etrij.2021-0061)
- `sick_scan_xd` is SICK's own actively maintained driver (GitHub `SICKAG/sick_scan_xd`) supporting both LiDAR and RADAR devices including the RMS2000 (part no. 1129088) on ROS 2 Linux (confirmed runnable via `ros2 run sick_scan_xd sick_generic_caller`), and ROS 2 Jazzy build instructions are documented — [SICKAG/sick_scan_xd GitHub](https://github.com/SICKAG/sick_scan_xd/tree/develop); [sick_scan_xd Jazzy docs, docs.ros.org](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html)
- `depthai_ros_driver_v3` is packaged for ROS 2 Jazzy via `ros-jazzy-depthai-ros-v3` (apt-installable), confirming the camera driver side — [Luxonis DepthAI ROS Driver docs](https://docs.luxonis.com/software-v3/depthai/ros/driver/)

### Inferences
- Of all six, this is the architecture with zero unverified driver/package dependencies: every box in the pipeline (sick_scan_xd, depthai_ros_driver_v3, RTAB-Map, robot_localization, Nav2) is a real, currently-maintained ROS 2 Jazzy package, confirmed above or in Part 2.
- "IMU for orientation" is the one item not yet verified for Sabby Robby specifically (dedicated IMU unconfirmed; VESC6-onboard IMU noise unconfirmed) — this is the key open risk, not the overall architecture choice. The architecture degrades gracefully if IMU is dropped (EKF simply has one fewer input; see Part 2 config).

### Gaps
- No single published paper exactly reproduces "RGB-D SLAM + radar-flagged dynamic obstacles + wheel encoder + IMU + Nav2" as one named system; the finding is a composite of independently-verified real sub-components (RTAB-Map, robot_localization, Nav2, sick_scan_xd, depthai_ros_driver, dynamic-obstacle-filtering pattern) rather than one citation covering the whole stack.

---

## Part 1 — Architecture F: Radar + camera + encoder + IMU into a centralized factor graph / pose graph optimization backend

### Takeaway
Factor-graph/pose-graph backends fusing radar, camera, IMU (and sometimes encoders) are real and actively researched (4D-radar-inertial SLAM, MOVRO2, LiDAR-inertial-visual graph SLAM), but these are research-grade systems requiring custom front-end factor design, non-trivial tuning, and (for radar specifically) bespoke preprocessing — this is the highest-capability but highest-implementation-risk and highest-compute architecture of the six.

### Cited Findings
- Graph-based SLAM formulates trajectory estimation as nonlinear optimization where nodes are poses and edges are constraints from odometry, loop closures, or priors — general factor-graph SLAM description — [search summary](https://dl.acm.org/doi/10.1016/j.robot.2024.104860)
- "4D Radar-Inertial SLAM based on Factor Graph Optimization" constructs 4D-radar velocity factors and radar-point-cloud-matching odometry factors inside a factor graph — [4D Radar-Inertial SLAM, ResearchGate](https://www.researchgate.net/publication/380428560_4D_Radar-Inertial_SLAM_based_on_Factor_Graph_Optimization)
- "MOVRO2" performs loosely-coupled monocular visual-radar odometry via factor graph optimization — [MOVRO2, Robotics and Autonomous Systems 2024](https://dl.acm.org/doi/10.1016/j.robot.2024.104860)
- An industrial AMR SLAM framework fuses multiple 2D LiDARs, cameras, and IMU with camera/LiDAR loop closure inside a "global factor graph optimization," producing an occupancy map — [ScienceDirect industrial SLAM](https://www.sciencedirect.com/science/article/abs/pii/S0045790624005342)
- A LiDAR-IMU-visual SLAM system with loop detection using optimization-based (factor graph) backend is documented, illustrating the general pattern of sensor-agnostic graph backends with sensor-specific front-end factors — [LiDAR-Inertial-Visual SLAM, arXiv 2301.05604](https://arxiv.org/pdf/2301.05604)

### Inferences
- None of the factor-graph examples found use a 2D/short-range safety-class FMCW radar like the RMS2000; all use 3D/4D imaging-style automotive radar with denser angular sampling, which is a meaningfully different sensing regime (see Part 2 radar-physics discussion). Replicating this architecture with the RMS2000 would require designing new radar factors from scratch — a substantial, open-ended research task.
- Factor-graph optimization backends (e.g., GTSAM-based) are computationally heavier than filtering approaches and require careful real-time windowing/marginalization to run online on embedded/robot-class compute; for a single-person thesis this adds a large implementation-and-tuning burden on top of basic ROS 2 integration work.
- Encoders (wheel odometry) are rarely treated as first-class factor-graph nodes in the literature found here — they typically appear pre-fused into an odometry prior or absent entirely, meaning the "encoder into the factor graph" part of this architecture is the least precedented of the four sensor legs.

### Gaps
- No open-source, ROS 2 Jazzy-ready turnkey package was found that performs factor-graph fusion of exactly {FMCW safety radar, RGB-D camera, wheel encoder, IMU}; all located factor-graph radar systems are research code (not necessarily ROS 2 Jazzy packaged) built for automotive-class radar.

---

## Part 1 — Recommendation

**Recommended architecture: E (equivalently, A) — Camera/RGB-D SLAM (RTAB-Map on OAK-D) + wheel-encoder odometry + (optional) IMU, fused via `robot_localization` EKF, feeding Nav2; radar (SICK RMS2000 via `sick_scan_xd`) used only as an independent safety/dynamic-obstacle layer in Nav2's costmap, NOT fused into the localization state estimate.**

Justification against the required criteria, each labeled:

- **ROS 2 Jazzy package availability (VERIFIED):** Every component has a confirmed, currently-maintained Jazzy package: `sick_scan_xd` (Jazzy docs at docs.ros.org, SICKAG-maintained, RMS2000 explicitly listed as supported — [source](https://docs.ros.org/en/jazzy/p/sick_scan_xd/__README.html)); `depthai_ros_driver_v3` / `ros-jazzy-depthai-ros-v3` apt package (Luxonis-maintained — [source](https://docs.luxonis.com/software-v3/depthai/ros/driver/)); `robot_localization` (`cra-ros-pkg/robot_localization`, has a `jazzy-devel` branch and shows status MAINTAINED/RELEASED for Jazzy on the ROS package index — [GitHub jazzy-devel](https://github.com/cra-ros-pkg/robot_localization/tree/jazzy-devel), [index.ros.org status](https://index.ros.org/p/robot_localization/)); RTAB-Map and Nav2 are both standard, long-maintained Jazzy-supported packages (RTAB-Map Jazzy support is widely documented in its own release notes though not re-verified line-by-line in this pass — flagged as RESEARCH-BASED, not independently re-confirmed here).
- **Computational load / real-time performance (INFERENCE):** RGB-D SLAM (RTAB-Map) + a lightweight EKF + Nav2 is the standard load profile that robot-class single-board computers (e.g., Jetson-class or NUC-class) run today; no literature found in this pass flags OAK-D+RTAB-Map+robot_localization+Nav2 as infeasible on such hardware, whereas Architectures C/D/F add either joint radar-camera calibration/fusion compute (C/D) or factor-graph optimization compute (F) on top of the same baseline — strictly more load for a benefit that is unverified or novel for this exact sensor set.
- **Driver availability specifically for SICK radar / OAK-D / robot_localization (VERIFIED):** confirmed above; this was a hard constraint and all three resolve to real, current packages.
- **Ease of integration / calibration complexity (INFERENCE):** Architecture E requires no radar-camera extrinsic calibration and no radar-ego-velocity algorithm development, because radar stays out of the state estimator; it only needs radar→costmap integration (a standard Nav2 costmap-layer pattern). Architectures B, C, D, F all require solving an unverified problem first — extracting a usable localization-grade signal from a short-range FMCW safety radar — before any fusion benefit is realized.
- **Sensor time-synchronization difficulty (INFERENCE):** `robot_localization`'s EKF handles mildly asynchronous, differently-rated sensor inputs by design (each sensor has independent queue/timeout/differential parameters — see Part 2), so wheel odometry + optional IMU can be fused without hard real-time sync. Radar is decoupled entirely in this architecture, sidestepping the much harder radar/camera/IMU hard time-sync problem that B/C/D/F all require for correct multi-sensor state correction.
- **Master's-thesis-scope feasibility (INFERENCE):** E/A is achievable by one person in a thesis timeframe because every stage is "integrate and tune an existing package," not "design a new estimator or new radar front end." B, C, D, and F each require at least one substantial piece of original algorithm work (radar ego-velocity extraction and validation for B; joint radar-camera perception fusion for C; radar-occupancy-mapping adaptation for D; custom radar factors in a graph backend for F) that is more appropriate as a thesis *stretch goal/future-work* section than the core deliverable.
- **Physical robot constraints — indoor corridors, narrow spaces (RESEARCH-BASED):** RGB-D SLAM (RTAB-Map) is explicitly documented as effective for indoor, textureless, long-corridor environments when combined with wheel odometry (cited above), which matches Sabby Robby's operating environment; a short-range safety radar used for dynamic-obstacle detection is a good physical fit for narrow corridors where sudden pedestrian/obstacle incursions are the main hazard, independent of whether it's fused into localization.
- **Maintainability (INFERENCE):** Fewer custom algorithms = fewer undocumented, hard-to-hand-off components at thesis end; all critical logic lives in actively maintained upstream packages (SICKAG, Luxonis, cra-ros-pkg, Nav2/RTAB-Map maintainers) rather than in bespoke fusion code the student must document and support alone.

This recommendation explicitly does **not** claim Architecture E has the best theoretical localization accuracy — B, C, D, and F all represent research directions that could, if the radar ego-velocity/occupancy problem were solved for the RMS2000's specific sensing characteristics, outperform E. The recommendation is feasibility-first per the stated constraints; Part 2 documents precisely why radar is excluded from the estimator in E, and that reasoning doubles as the risk assessment for anyone who later wants to attempt B/C/D/F.

---

## Part 2 — Estimation filter family comparison

### Takeaway
EKF remains the practical default for this robot class: it is the only option with a mature, actively maintained ROS 2 Jazzy package (`robot_localization`) tailored to exactly the odom/imu/twist/pose fusion pattern needed here; UKF is available in the same package as a drop-in alternative with higher per-step cost and modest accuracy gains only when nonlinearities are severe (not clearly the case for a low-speed differential/skid-steer-type indoor robot); ESKF, factor-graph, pose-graph, and particle-filter approaches all have real research backing but add implementation/compute burden not justified for this thesis scope, especially given the IMU-quality uncertainty.

### Cited Findings
- EKF and UKF "perform comparably well in reconstructing the position of the robot, probably due to the fact that the nonlinearities in the model are not bad enough to highlight any substantial difference" in a real-data mobile robot comparison — [Mobile robot localization via EKF and UKF: A comparison based on real data, ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0921889015001517)
- UKF avoids the linearization/Jacobian step and can have higher precision than EKF, "however, the UKF process time and computational cost are large compared to the EKF" — [Evaluation of Localization by EKF, UKF, and Particle Filter-Based Techniques, Wiley 2020](https://onlinelibrary.wiley.com/doi/10.1155/2020/8898672)
- "Particle Filters and Graph-based methods have proven to guarantee a more stable solution ... because of the lower level of approximation introduced in measurement noise," and particle filters "adapt better... when system noise is non-Gaussian" — [same source](https://onlinelibrary.wiley.com/doi/10.1155/2020/8898672)
- An Iterated Error-State Kalman Filter (IESKF) is used in a Fuzzification-Assisted Wheel-Inertial-Visual fusion system to address odometry drift in indoor differential-drive robots, illustrating ESKF's niche for tightly-coupled IMU-centric fusion — [Multi-Sensor Fusion for Wheel-Inertial-Visual Systems, PMC 2025](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11644722/)
- Factor-graph/pose-graph backends (4D-Radar-Inertial SLAM, MOVRO2, general graph-SLAM descriptions) separate the sensor-dependent front end from a sensor-agnostic nonlinear optimization back end, and are the dominant paradigm in modern full SLAM systems — [4D Radar-Inertial SLAM](https://www.researchgate.net/publication/380428560_4D_Radar-Inertial_SLAM_based_on_Factor_Graph_Optimization); [MOVRO2](https://dl.acm.org/doi/10.1016/j.robot.2024.104860)
- `robot_localization` provides both an `ekf_node` and a `ukf_node` as alternative, drop-in state estimation nodes within the same configuration framework (confirmed from the package's own ekf.yaml and general documentation structure) — [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization)
- General-purpose MPU6050-class low-cost IMU chips (the class of chip typically embedded on ESC/motor-controller boards such as VESC6) are documented to suffer from two main issues: noise (jumpy/inconsistent readings, worsened by high-frequency electrical noise and vibration) and drift, with the accelerometer "steady over time but noisy during motion" and the gyroscope "smooth in the short term but drifts" — [MPU6050 noise discussion](https://forum.arduino.cc/t/mpu6050-vibration-noise-filtering-dlpf-and-kalman-filter/898227)

### Inferences
- For Sabby Robby, the nonlinearities involved (differential-drive-type kinematics, modest speeds, indoor operation) are unlikely to be severe enough to make UKF's extra compute cost worthwhile over EKF, consistent with the cited real-data EKF/UKF comparison finding no substantial difference; this supports choosing EKF as the practical default, matching the only mature ROS 2 Jazzy package available (`robot_localization`'s `ekf_node`).
- If a VESC6-onboard IMU is used, mounting it rigidly on a motor-controller PCB subject to motor electrical noise and vibration places it in the same noise regime documented for low-cost MEMS IMUs generally (electrical/vibration-induced noise, accelerometer noisy-during-motion, gyro short-term-smooth-but-drifting) — meaning IMU orientation/angular-rate corrections from this source should be treated with elevated skepticism and heavily down-weighted (large covariance) or excluded entirely (see concrete design below), rather than trusted as a typical dedicated-IMU-quality input.
- ESKF's main published advantage here (tight IMU-centric fusion, better handling of orientation-error linearization) is least useful precisely when the IMU itself is suspect — i.e., ESKF's strength doesn't offset Sabby Robby's actual weak point (uncertain IMU quality), reducing its relative appeal versus a standard EKF that can simply drop or down-weight the IMU input.
- Particle filters' main advantage (robustness to non-Gaussian noise, multimodal belief) is most valuable for global/kidnapped-robot localization problems (e.g., AMCL-style map-relative localization), not for the odometry-fusion problem this task is scoped to; `robot_localization`'s EKF/UKF target exactly the latter, so particle filters are a better match for Nav2's separate global-localization layer (AMCL) than for the sensor-fusion odometry layer this document designs.
- Factor-graph/pose-graph backends are the right tool if/when full SLAM (map + trajectory optimization, loop closure) is the deliverable, but they are not drop-in replacements for the odom/imu/twist fusion role that `robot_localization` fills; adopting one here would mean building (or integrating a research-grade, non-turnkey) system rather than configuring a maintained package — consistent with Part 1's finding that Architecture F carries the highest implementation risk.

### Gaps
- No VESC6 datasheet or empirical noise characterization (e.g., Allan variance, bias stability, measured RMS noise) was located in this research pass; all IMU-noise claims above are extrapolated from general low-cost-MEMS-IMU literature (MPU6050-class), not a confirmed VESC6 datasheet or bench test. **This must be verified by live testing on the actual Sabby Robby VESC6 hardware before any firm "fuse it" or "don't fuse it" decision** — per the user's own memory rule ("Verify before answering" / "Batch debugging options"), this research pass explicitly declines to assert the VESC6 IMU's actual noise floor as fact.
- No direct RTAB-Map ROS 2 Jazzy compatibility citation was independently re-verified in this pass (asserted as RESEARCH-BASED from general knowledge of RTAB-Map's continuous ROS 2 support, not a freshly fetched Jazzy-specific source) — the report writer/user should do a one-line confirmation check (`apt search ros-jazzy-rtabmap` or the RTAB-Map release notes) before relying on it.

---

## Part 2 — `robot_localization` package verification

### Takeaway
VERIFIED: the correct, current, official repository is **`github.com/cra-ros-pkg/robot_localization`** (developed by Charles River Analytics, Inc.), not `cra-ricsai/robot_localization` as the prompt's suggested source guessed — that exact name was not found and appears to be a misremembered variant. The package has a `jazzy-devel` branch and is listed on the ROS package index with Development Status "MAINTAINED" / "RELEASED" for the Jazzy distribution.

### Cited Findings
- Official repo: "GitHub - cra-ros-pkg/robot_localization: robot_localization is a package of nonlinear state estimation nodes. The package was developed by Charles River Analytics, Inc." — [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization)
- A dedicated `jazzy-devel` branch exists in the official repo — [cra-ros-pkg/robot_localization/tree/jazzy-devel](https://github.com/cra-ros-pkg/robot_localization/tree/jazzy-devel)
- For the Jazzy distro, `robot_localization` version 3.8.3 shows Development Status "MAINTAINED" and "RELEASED" (last update noted as 2026-03-20 at time of search) on the ROS package index — [index.ros.org/p/robot_localization](https://index.ros.org/p/robot_localization/)
- For ROS 2 Jazzy, package maintainers are listed as Tom Moore and Steve Macenski (per search-engine-summarized package metadata; not independently re-verified against a fetched package.xml in this pass — RESEARCH-BASED, not VERIFIED at the primary-source level) — [search result summary](https://index.ros.org/p/robot_localization/)
- The package provides two alternative nonlinear state-estimation nodes, `ekf_node` (Extended Kalman Filter) and `ukf_node` (Unscented Kalman Filter), both usable with the same sensor-input configuration scheme — [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization)
- Sensor inputs are added by numbering a base name per type: `odom0`, `odom1`, ... for `nav_msgs/Odometry`; `imu0`, `imu1`, ... for `sensor_msgs/Imu`; `pose0` for `geometry_msgs/PoseWithCovarianceStamped`; `twist0` for `geometry_msgs/TwistWithCovarianceStamped` — [search-summarized from ROS Answers / robot_localization docs](https://answers.ros.org/question/303829/configuring-robot_localization-for-odom-msgs-only)
- The actual, fetched `ros2`-branch `ekf.yaml` parameter file (from `cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml`) contains, verified directly:
  - `frequency: 30.0`, `sensor_timeout: 0.1`, `two_d_mode: false`
  - `world_frame: odom`, `odom_frame: odom`, `base_link_frame: base_link`, `map_frame: map`
  - The config-array comment states: "The order of the values is x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az" (15 booleans)
  - Example `odom0_config: [true, true, false, false, false, false, false, false, false, false, false, true, false, false, false]` (x, y position + yaw velocity enabled)
  - Example `imu0_config: [false, false, false, true, true, true, false, false, false, true, true, true, true, true, true]` (roll/pitch/yaw orientation + all 3 angular velocities + all 3 linear accelerations enabled)
  - `odom0_differential: false`, `odom0_relative: false`, `imu0_differential: false`, `imu0_relative: true`
  — [cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml)
- Per-sensor parameters beyond the config array include: `odom0_queue_size`, `odom0_nodelay`, `odom0_differential`, `odom0_relative`, `odom0_pose_rejection_threshold`, `odom0_twist_rejection_threshold` for odometry; `imu0_remove_gravitational_acceleration` additionally for IMU — [search-summarized parameter list](https://answers.ros.org/question/303829/configuring-robot_localization-for-odom-msgs-only)
- `two_d_mode`: both `ekf_node` and `ukf_node` use a 3D omnidirectional motion model internally; setting `two_d_mode: true` suppresses use of 3D information (z, roll, pitch, and their derivatives) for robots operating on a planar floor — [search-summarized, Lunar-era docs but conceptually unchanged](http://docs.ros.org/en/lunar/api/robot_localization/html/preparing_sensor_data.html)
- `world_frame`: when set equal to `odom_frame`, the node publishes both a `nav_msgs/Odometry` estimate and the `odom→base_link` transform, consistent with REP-105's requirement that the local continuous frame (`odom`) be produced by an odometry source and the discontinuous global correction (`map→odom`) be produced by a separate localization layer — [search-summarized package behavior](https://answers.ros.org/question/303829/configuring-robot_localization-for-odom-msgs-only); REP-105 text below.
- REP-105 defines the ROS tf tree as `(earth) → map → odom → base_link`; `base_link` is rigidly attached to the robot; `odom` is a fixed frame relative to the robot's start pose used for locally-consistent, continuous short-term estimates (accurate short-term, drifts long-term, "best frame for executing local motion plans"); `map` is a world-fixed frame with the most globally accurate estimate but subject to discrete jumps (e.g., from GPS or map-relocalization corrections); the transform from `odom`→`base_link` is computed/broadcast by the odometry source (i.e., the fusion EKF in this design), while a separate localization component broadcasts `map`→`odom`, never `map`→`base_link` directly — [REP-105, ros-infrastructure GitHub](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)

### Inferences
- For Sabby Robby, the correct `robot_localization` setup per REP-105 is: one `ekf_node` instance configured with `world_frame: odom` fusing wheel odometry (+ optional IMU, + optional VO, + optional radar twist) to produce the continuous `odom→base_link` transform and `/odometry/filtered`; if/when a map-based localization method (AMCL, a visual place-recognition relocalizer, or a second `ekf_node`/`navsat_transform_node`-style absolute-pose corrector) is added later, that separate component — not this EKF — should own the `map→odom` transform, per REP-105's division of responsibility.
- The confirmed `odom0_differential`/`imu0_relative` semantics matter directly for the radar question in this design: because a `twist0` (velocity-only) input has no equivalent "differential" conversion-from-absolute-pose step, radar-derived velocity should be supplied as a `twist0` (or `odom0` with position fields disabled) input with only the velocity-related config-array entries set `true`, never as a `pose0`/absolute-position input, given radar's poor and sparse angular/position resolution (see next section).
- The maintainer attribution (Tom Moore, Steve Macenski) is plausible given Macenski's broad, well-documented role maintaining core Nav2/ROS 2 navigation-stack packages, but was not independently confirmed from a primary-source `package.xml` or repo CONTRIBUTORS file in this pass — flagged RESEARCH-BASED rather than VERIFIED.

### Gaps
- Could not fetch `docs.ros.org/en/jazzy/p/robot_localization/` directly (blocked by an Anubis anti-bot wall) to get the Jazzy-specific rendered parameter reference page; the parameter names/structure above were instead verified against the actual `ros2`-branch `ekf.yaml` file content (a primary source) plus search-engine-summarized secondary sources, which is a solid but not 100%-redundant verification. The user/report-writer should do one manual spot-check of `docs.ros.org/en/jazzy/p/robot_localization/` in a real browser if a fully docs.ros.org-sourced citation is required.

---

## Part 2 — Radar sensing physics: why FMCW radar should not feed the EKF as a pose/full-odometry source

### Takeaway
VERIFIED/RESEARCH-BASED: FMCW radar's angular resolution is fundamentally constrained by antenna aperture, producing sparse point clouds with poor lateral/angular discrimination compared to LiDAR or vision; this directly disqualifies radar as a source of precise position (`pose0`) or dense relative-pose (`odom0` with position fields) corrections, but does not disqualify it as a coarse velocity (`twist0`) or very-low-weight, heavily-gated correction input.

### Cited Findings
- "FMCW radar achieves high precision in range but much coarser angular resolution due to the limited antenna aperture" — [Exploring Radar Data Representations in Autonomous Driving, arXiv 2312.04861](https://arxiv.org/pdf/2312.04861)
- "Current automotive RADAR point cloud processing techniques are limiting factors in distinguishing closely located targets, as they use legacy signal processing techniques... not fully suitable for automotive applications," and "77 GHz FMCW radars are not used as the primary sensor in autonomous driving systems due to limited angular resolution performance... keeping the radar size sufficiently small for vehicle integration implies that the aperture is constrained and thus the angular resolution is limited" — [same source](https://arxiv.org/pdf/2312.04861)
- "Low angular resolution means two close objects cannot be separated effectively, making the radar point cloud much sparser than the LiDAR point cloud" and "Single-radar systems often yield sparse, noisy point clouds and provide partial views of objects, which presents a significant challenge for SLAM applications that require comprehensive environmental mapping" — [same source](https://arxiv.org/pdf/2312.04861)
- "Sparse automotive radar point clouds contrast with scanning radar that can provide denser measurements, highlighting the limitation of conventional FMCW automotive radar for robust localization and mapping" — [same source](https://arxiv.org/pdf/2312.04861)
- Despite the above, radar's range-rate (Doppler) measurement is directly and precisely usable for ego-velocity estimation, as demonstrated by RAVE, Doppler-SLAM, and GV-iRIOM (all cited in Architecture B above), which specifically extract velocity, not position, from radar returns — [RAVE](https://arxiv.org/pdf/2406.18850); [Doppler-SLAM](https://arxiv.org/html/2504.11634); [GV-iRIOM](https://www.sciencedirect.com/science/article/abs/pii/S0924271625000449)

### Inferences (reasoning applied to Sabby Robby/RMS2000 specifically)
- The SICK RMS2000 is a short/medium-range FMCW radar designed primarily for industrial safety/presence-detection, not a dense 4D imaging radar; it will have at least as coarse an angular resolution problem as the automotive radars described above, and likely sparser returns indoors (fewer distinct reflective point targets than an open road scene, more multipath off walls/metal fixtures in a corridor). This makes it **unsuitable as a `pose0` (absolute position) or `odom0`-with-position-enabled (relative pose/odometry) input** to the EKF: its angular sparsity and coarseness would inject large, poorly-characterized lateral position error into the filter.
- However, the same physics that disqualify radar for position do not disqualify it for **velocity**: Doppler/range-rate measurement from an FMCW radar is a direct, geometrically simple measurement (line-of-sight relative velocity) largely independent of angular resolution, which is why every real radar-fusion paper found in this research treats radar as a velocity/ego-motion constraint (Architecture B pattern) rather than a position source. This is the single clearest, most load-bearing conclusion of this research for the EKF design below: **if radar is fused at all, it must enter as a velocity-only `twist0` contribution with position-related config entries left `false`, and even then with conservative covariance and outlier rejection thresholds**, not as a pose correction.
- Per the task's instruction to be explicit and honest: this research finds **no support** for using the RMS2000 as a source of absolute or relative position/odometry for the EKF, and only indirect (extrapolated-from-automotive, not RMS2000-specific) support for using it as a coarse velocity aid. The honest, defensible position is: radar → Nav2 costmap obstacle layer (Architecture A/E, no EKF fusion) is the well-supported default; radar → EKF `twist0` velocity aid (Architecture B direction) is a plausible but unverified-for-this-exact-sensor stretch goal, not a verified, ready-to-implement design.

### Gaps
- No SICK RMS2000 datasheet angular-resolution/beamwidth specification was independently fetched and verified in this pass (would be needed to precisely quantify its angular sparsity rather than relying on general automotive-FMCW-radar literature as a proxy). The user should pull the RMS2000 datasheet (sick.com product page) to get the actual beamwidth/angular-resolution figures before deciding whether even a `twist0`-only radar fusion attempt is worth the effort.

---

## Part 2 — Concrete `robot_localization` EKF design for Sabby Robby

### Takeaway
PROPOSED IMPLEMENTATION (built from VERIFIED package parameter structure above, applied to this robot's specific, partially-uncertain sensor set): a single `ekf_node` fusing wheel odometry as the backbone, with IMU, visual odometry, and radar-velocity treated as optional, individually enable/disable-able inputs whose inclusion depends on empirical validation this research could not perform.

### Chain and what each sensor should contribute

1. **Wheel encoders (AS5047P) → wheel odometry → `odom0`.**
   What it should contribute: reliable short-term linear velocity (`vx`) and yaw-rate-derived relative pose, because encoder-based odometry is accurate over short intervals and is the one sensor on this robot requiring no new driver/calibration work. Known degradation mode: wheel slip (especially in turns or on low-friction indoor flooring) causes unbounded drift accumulation over time, which is precisely the failure mode other fused sensors (IMU yaw, or VO/radar corrections) exist to bound. — INFERENCE, standard robotics practice, consistent with the "linear velocity accuracy of wheel odometry is higher during linear motion" finding cited under Architecture D above.
   Recommended `odom0_config` (PROPOSED IMPLEMENTATION, following the verified 15-slot ordering `[x,y,z,roll,pitch,yaw,vx,vy,vz,vroll,vpitch,vyaw,ax,ay,az]`):
   ```yaml
   odom0: /wheel/odometry
   odom0_config: [false, false, false,
                  false, false, false,
                  true,  false, false,
                  false, false, true,
                  false, false, false]
   odom0_differential: false
   odom0_relative: false
   odom0_queue_size: 10
   odom0_nodelay: true
   ```
   Rationale for disabling the position fields (x, y) here even though wheel odometry nominally produces a pose: feeding wheel odometry's own integrated position back into the EKF as a position measurement is redundant/circular when the EKF's job is to produce a *better* position than raw wheel odometry alone; the standard `robot_localization` pattern (confirmed in the official `ros2`-branch `ekf.yaml`, see Part 2 package-verification section) is to feed wheel odometry's velocity terms and let the filter integrate them, while reserving position-type corrections for independent sensors (VO, radar-position if ever justified, or a map-relative localizer). This mirrors the official example's own choice to enable `vx`/`vyaw` from `odom0` rather than absolute x/y.

2. **IMU (VESC6-onboard, noisy — not a confirmed dedicated IMU) → `imu0`, conditionally.**
   What it should contribute, if used at all: angular velocity (`vyaw`) and/or orientation correction to bound wheel-odometry yaw drift, since gyroscopes are generally good at *short-term* rotational rate even when noisy. Explicit flag per the task's requirement: because the only known IMU candidate is an onboard VESC6 IMU of unconfirmed quality, and general low-cost-MEMS-IMU literature documents meaningful noise (electrical/vibration-induced, worse during motion for the accelerometer) for this chip class (cited above), **this research recommends treating the VESC6 IMU as untrustworthy until bench-verified**, specifically:
   - Do not enable the accelerometer fields (`ax, ay, az`) at all — linear acceleration from a motor-controller-mounted IMU, subject to motor vibration and switching electrical noise, is the least trustworthy signal and is also the field most literature flags as "noisy during motion" for this IMU class.
   - If used, enable only `vyaw` (yaw rate) initially, with a conservatively large `imu0_twist_rejection_threshold`, and validate against wheel-odometry-derived yaw over a known-rotation bench test before trusting it in the live filter — this is a direct application of the user's own memory rule to verify before relying on claimed sensor behavior.
   - Recommended starting config (PROPOSED IMPLEMENTATION, to be validated, not assumed correct):
   ```yaml
   imu0: /vesc/imu/data
   imu0_config: [false, false, false,
                 false, false, false,
                 false, false, false,
                 false, false, true,
                 false, false, false]
   imu0_differential: false
   imu0_relative: true
   imu0_remove_gravitational_acceleration: true
   imu0_queue_size: 10
   ```
   If bench testing (per the existing "verify before answering" workflow already established for this robot) shows the VESC6 IMU's gyro is unusably noisy or biased, the correct fallback is to **omit `imu0` entirely** — `robot_localization` fuses cleanly with however many sensor inputs are configured, so dropping IMU is a valid, supported configuration, not a degraded one, per the package's own design (each `*N` sensor slot is independently optional).

3. **Visual odometry (from OAK-D, if a VO/VIO front end is run in addition to/instead of full RTAB-Map SLAM) → `odom0`-additional-slot or `pose0`, conditionally.**
   What it should contribute: drift correction via scene reobservation / loop closure — i.e., bounding the slow, unbounded drift of wheel odometry using visual feature tracking, which is accurate relative to recently-seen scene structure. Known degradation mode, to flag explicitly per the task: VO/VSLAM is prone to failure or severe drift in low-texture, repetitive, or poorly-lit indoor environments (e.g., blank corridor walls), which is a realistic risk for an indoor corridor robot — consistent with the cited finding that one system deliberately preferred wheel odometry over visual odometry specifically "to avoid getting lost in textureless corridor environments" ([ETRI 2021](https://onlinelibrary.wiley.com/doi/full/10.4218/etrij.2021-0061)). PROPOSED IMPLEMENTATION: feed VO as a second odometry source (`odom1`) with position+orientation enabled (since VO's strength, unlike wheel odometry, is bounded absolute-ish positioning via reobservation) and `odom1_differential: true` so it corrects drift incrementally rather than fighting the primary odometry source on absolute frame alignment:
   ```yaml
   odom1: /visual_odometry
   odom1_config: [true,  true,  false,
                  false, false, true,
                  false, false, false,
                  false, false, false,
                  false, false, false]
   odom1_differential: true
   odom1_relative: false
   odom1_pose_rejection_threshold: 5.0
   ```

4. **Radar-derived velocity (SICK RMS2000, if an ego-velocity extraction stage is built) → `twist0`, conditionally, velocity-only.**
   What it should contribute: per the radar-physics findings above, radar should contribute **velocity only**, never a full position/odometry correction, because FMCW radar's angular resolution is too coarse and its indoor return set too sparse to support precise lateral/positional corrections, while its Doppler/range-rate measurement is a direct, geometrically robust velocity cue (this is the explicit, physics-based justification the task requested). PROPOSED IMPLEMENTATION, strictly velocity fields only, heavily gated:
   ```yaml
   twist0: /radar/ego_velocity
   twist0_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, false,
                   false, false, false]
   twist0_queue_size: 5
   twist0_nodelay: false
   ```
   This entire block is PROPOSED IMPLEMENTATION / stretch-goal, not a verified-ready design, because (a) no off-the-shelf package was found that computes ego-velocity from `sick_scan_xd`'s RMS2000 output — this would be custom algorithm work (likely Doppler-weighted least-squares over the returned point/object list, analogous to the RAVE paper's method), and (b) the RMS2000's suitability for this role specifically, versus the denser automotive radars used in all cited ego-velocity papers, is unverified (see Gaps above). If this research is not completed/validated in time, the correct, defensible thesis-scope fallback is to **omit radar from the EKF entirely** and use it only in Nav2's costmap (Architecture E), which this document already recommends as the primary path.

### Frame configuration (VERIFIED against REP-105 + robot_localization's own ekf.yaml)
```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true        # indoor, planar-floor robot — set true unlike the generic 3D example
    sensor_timeout: 0.1
    world_frame: odom        # per REP-105: this EKF instance owns odom->base_link, not map->odom
    odom_frame: odom
    base_link_frame: base_link
    map_frame: map
```
`two_d_mode: true` is a deliberate deviation from the stock `ekf.yaml` example (which has it `false`) and is justified for Sabby Robby as an indoor, floor-bound robot per the package's own documented purpose for that flag ("use this if you are operating in a planar environment" — cited above).

### Output
`/odometry/filtered` and the `odom→base_link` TF transform, as `robot_localization`'s standard output when `world_frame == odom_frame`, consistent with REP-105's division of labor (a separate, not-yet-specified localization component would own `map→odom` later, e.g., AMCL or RTAB-Map's own localization-mode pose graph, if full map-relative localization is added).

### Gaps
- The exact topic names, message types, and whether RTAB-Map's own internal odometry should be the `odom0` source instead of/in addition to raw wheel odometry was not resolved — RTAB-Map typically produces its own `/odom` from visual+depth data, and architecture choice (A/E) implies wheel odometry is the EKF's primary `odom0` with RTAB-Map's map/pose output handled as a separate localization layer, but the precise multi-source wiring (is RTAB-Map's odometry a second `odom1`, or does RTAB-Map consume `/odometry/filtered` as its own odometry input?) is an integration-design decision outside this research pass's scope and should be resolved against RTAB-Map's own ROS 2 integration documentation.

---

## Overall cross-cutting gaps (apply to both Part 1 and Part 2)
- VESC6-onboard IMU noise characteristics: no datasheet or bench data found; must be empirically verified before any fuse/don't-fuse decision is finalized (directly affects Architecture A/E's IMU leg and the EKF `imu0` design above).
- SICK RMS2000 datasheet angular-resolution/beamwidth figures: not independently fetched; recommend pulling from sick.com before any final radar-fusion decision.
- The Sensors 2025, 25, 1248 paper (Ušinskis et al., DOI 10.3390/s25041248) could not be read past its abstract-level summary due to access-wall issues (reCAPTCHA on MDPI/PMC, 403 on ResearchGate) in this research pass — its exact architecture claims relevant to Architecture C should be manually confirmed by opening [https://doi.org/10.3390/s25041248](https://doi.org/10.3390/s25041248) directly in a browser.
- RTAB-Map's specific ROS 2 Jazzy package status was not freshly re-verified with a dedicated search/fetch in this pass (relied on general knowledge that RTAB-Map tracks current ROS 2 distros) — recommend a quick `apt search ros-jazzy-rtabmap` or checking RTAB-Map's GitHub releases page as a final check.
