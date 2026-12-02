# Sabby Robby — Hardware Prototype: Radar-Based Traction Control for AMRs

Hardware control stack and validation pipeline for a radar-based longitudinal
traction controller on a differential-drive autonomous mobile robot. The robot
estimates wheel slip from **directly measured** FMCW Doppler ground velocity
(SICK RMS2000) rather than from an inverted tyre-force model, and uses that
signal to drive Type-1 and Interval Type-2 Fuzzy Logic Controllers that modulate
wheel torque to mitigate trajectory drift on low-friction floors.

This repository accompanies the M.Eng. thesis *Radar-Inertial Robust Control for
Autonomous Mobile Robots: Mitigating Trajectory Drift on Slippery Warehouse
Floors* (Hochschule Schmalkalden). It contains the **primary hardware
validation** artifacts. The Software-in-the-Loop digital twin used for
design-time verification lives in a separate, frozen repository (see
[Related repositories](#related-repositories)).

---

## Research context

Two results are well established in the prior literature: an Interval Type-2 FLC
outperforms a Type-1 FLC under *modelled* wheel slip, and FMCW radar provides
robust localisation where optical sensors degrade. They have largely been
developed independently. The contribution here is to close that gap on a
physically realised platform — using a *measured* radar Doppler ground-velocity
as the real-time slip-ratio input to a type-2 traction controller, and
evaluating it against an uncompensated baseline and a Type-1 controller on a
low-friction course with tape-measured ground truth.

The distinction between **measured** slip (this work) and **modelled** slip
(prior work) is the core novelty. The codebase is organised to make that
distinction auditable end to end: the radar pipeline, the slip estimator, and
the controllers are separable and independently inspectable.

---

## Platform summary

| Subsystem        | Component                                              |
|------------------|-------------------------------------------------------|
| Chassis          | Aluminium-extrusion, differential-drive, off-road rubber tyres, e-stop |
| Ground-velocity  | SICK RMS2000 FMCW 61 GHz radar                         |
| Spatial context  | Luxonis OAK-D stereo camera                            |
| Wheel feedback   | AS5047P magnetic absolute encoders                    |
| Actuation        | VESC 6 MK VI motor controllers (FOC)                  |
| Compute / OS     | ROS 2 Jazzy on Ubuntu                                 |
| Twin (verify)    | Gazebo Harmonic 8.11.0 via `ros_gz` bridge            |

Full bill of materials, wiring, and mounting geometry are in [`docs/`](docs/).

---

## Repository layout

```
src/ros2_vesc_drv/   ROS 2 package: slip estimator, T1/IT2 FLC nodes, drivers
launch/              Launch files, incl. the 3-arm experiment selector
config/              VESC params and radar QoS profile
description/         URDF/xacro for the physical robot
calibration/         Radar + odometry calibration scripts and accepted runs
analysis/            Bag extraction and metric computation (e_final, e_lat, e_gap)
docs/                BOM, wiring, radar geometry, SOPAS config notes
data/                Pointer to the archived rosbag dataset (DOI)
```

---

## Quick start

> Tested on ROS 2 Jazzy / Ubuntu. Adjust serial device paths and the radar IP
> for your hardware before running.

```bash
# Build
cd ~/vesc_ws
colcon build --packages-select ros2_vesc_drv
source install/setup.bash

# Bring up propulsion + teleop
ros2 launch ros2_vesc_drv vesc_with_joy_launch.py

# Bring up the radar (publisher is RELIABLE + TRANSIENT_LOCAL — see config/radar_qos.yaml)
ros2 launch ros2_vesc_drv sick_rms_xxxx_launch.py

# Run one experimental arm: baseline | t1 | it2
ros2 launch ros2_vesc_drv three_arm_experiment_launch.py arm:=it2
```

### Reproducing the reported results

All quantitative results in the thesis are regenerated from recorded rosbags —
never from intermediate or transcript values. The bags are archived with a
persistent DOI (see [`data/README.md`](data/README.md)).

```bash
# 1. Download the bag dataset from the archived DOI into ./bags
# 2. Extract per-run trajectories and slip signals
python analysis/bag_extract.py --bags ./bags --out ./extracted

# 3. Compute the metrics tables (final, lateral, sensing-control gap errors)
python analysis/compute_metrics.py --in ./extracted --out ./tables

# 4. (Optional) Refit the radar scale/phase calibration from the accepted runs
python calibration/radar_calib_fit.py --runs ./calibration/results
```

---

## Calibration and known platform properties

These are documented properties of the testbed, not bugs to be eliminated.
They are the disturbance the controllers are designed to overcome, and are
reported transparently for defensibility.

- **Odometry over-read (~14%).** Wheel-radius error plus mechanical asymmetry.
  A rightward drift is a stable, documented platform characteristic and forms
  the uncompensated baseline disturbance.
- **Radar calibration.** Scale gain and phase fitted from accepted straight-line
  runs via 1-DOF RANSAC ego-velocity solving; an anomalous run is flagged and
  retained (not silently dropped) for transparency. See
  [`calibration/`](calibration/).
- **Depression-angle non-identifiability.** The radar mounting depression angle
  and the scale gain are degenerate in straight-line runs and cannot be
  separated from that data alone. This is noted explicitly rather than papered
  over; multi-heading runs or IMU pitch compensation are identified as the
  resolution. See [`docs/radar_mounting_geometry.md`](docs/radar_mounting_geometry.md).
- **QoS.** The radar raw-target publisher is `RELIABLE` + `TRANSIENT_LOCAL`.
  Subscribers must match exactly or the topic silently fails to deliver. See
  [`config/radar_qos.yaml`](config/radar_qos.yaml).
- **SOPAS persistence.** The device configuration (`TransmitTargets 1`) is
  persisted to EEPROM; a failed `SetAccessMode 4` on later launches is cosmetic
  and does not affect data flow. See [`docs/SOPAS_config_notes.md`](docs/SOPAS_config_notes.md).

---

## Data availability

Raw rosbags are **not** committed to this repository. They are archived with a
persistent identifier so the results remain reproducible without bloating the
git history:

> Dataset DOI: *to be added on archival (Zenodo / institutional repository)*

---

## Related repositories

- **Simulation digital twin (frozen):** `sabby_robby` — the SolidWorks-derived
  URDF and Gazebo model used for design-time verification only. Tagged
  `v1.0-sim` as the snapshot referenced in the thesis.
  <https://github.com/sabhack/sabby_robby>

---

## Citation

If you use this code or the accompanying dataset, please cite the thesis (see
[`CITATION.cff`](CITATION.cff)).

## License

Released under the terms in [`LICENSE`](LICENSE).

## Acknowledgements

Developed at Hochschule Schmalkalden under the supervision of
Prof. Dr.-Ing. Frank Schrödel and M.Eng. Swaraj Tendulkar.
