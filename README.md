# vesc_ws: Sabby Robby thesis workspace

Radar-based traction control for the Sabby Robby AMR (ROS 2 Jazzy).
Phase 1: autonomous navigation with Nav2 and the OAK-D camera. Phase 2: SICK RMS2000 radar slip estimation and an IT2 fuzzy traction controller, compared with a baseline.

## Contents

| Path | What |
| --- | --- |
| `src/sabby_robby_hardware` | Robot packages (`ros2_vesc_drv`, `sabby_nav`, `sabby_robby`, odometry) with the thesis changes; based on [sabhack/sabby_robby_hardware](https://github.com/sabhack/sabby_robby_hardware) |
| `src/vesc` | VESC driver with thesis changes; based on [f1tenth/vesc](https://github.com/f1tenth/vesc) |
| `src/sick_scan_xd`, `src/transport_drivers` | Unchanged upstream drivers: [SICKAG/sick_scan_xd](https://github.com/SICKAG/sick_scan_xd) 3.9.0-22-ged15756, [ros-drivers/transport_drivers](https://github.com/ros-drivers/transport_drivers) 1.2.0-8-g9fff59f |
| `direction_test/` | Test scripts, analysis tools, test logs, simulator drafts, config backups (rosbag recordings not included) |
| `PLAN_NOV.md` | November work plan |
| `reports/`, `research_notes/` | Notes |
| `cyclone_lo.xml` | Cyclone DDS on loopback: `export CYCLONEDDS_URI=file://$HOME/vesc_ws/cyclone_lo.xml` |

All packages are plain folders in this one repo (no submodules).

## Get and build (e.g. on the robot's Intel NUC)

```bash
gh auth login       # the repo is private
cd ~ && git clone https://github.com/PanchalRoshan/vesc_ws.git
cd ~/vesc_ws
colcon build        # plain build, no --symlink-install
echo 'export CYCLONEDDS_URI=file://$HOME/vesc_ws/cyclone_lo.xml' >> ~/.bashrc
```

Clone to `~/vesc_ws`: the test scripts in `direction_test/` use that path.
Not included: `build/`, `install/`, `log/` (made by colcon) and the rosbag recordings in `direction_test/bags/`.
