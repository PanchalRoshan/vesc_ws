# vesc_ws: Sabby Robby thesis workspace

Radar-based traction control for the Sabby Robby AMR (ROS 2 Jazzy).
Phase 1: autonomous navigation with Nav2 and the OAK-D camera. Phase 2: SICK RMS2000 radar slip estimation and an IT2 fuzzy traction controller, compared with a baseline.

## Contents

| Path | What |
| --- | --- |
| `src/sabby_robby_hardware` | Robot packages (`ros2_vesc_drv`, `sabby_nav`, `sabby_robby`, odometry), branch `thesis-roshan`; based on [sabhack/sabby_robby_hardware](https://github.com/sabhack/sabby_robby_hardware) |
| `src/vesc` | VESC driver with thesis changes, branch `thesis-roshan`; based on [f1tenth/vesc](https://github.com/f1tenth/vesc) |
| `src/sick_scan_xd`, `src/transport_drivers` | Unchanged upstream drivers, pinned versions |
| `direction_test/` | Test scripts, analysis tools, test logs, simulator drafts, config backups (rosbag recordings not included) |
| `PLAN_NOV.md` | November work plan |
| `reports/`, `research_notes/` | Notes |
| `cyclone_lo.xml` | Cyclone DDS on loopback: `export CYCLONEDDS_URI=file://$HOME/vesc_ws/cyclone_lo.xml` |

## Get and build

```bash
git clone --recurse-submodules https://github.com/PanchalRoshan/vesc_ws.git
cd vesc_ws
colcon build        # plain build, no --symlink-install
```
