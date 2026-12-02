#!/bin/bash
# Record one comparison run (everything the analysis needs, no camera images).
# usage:  record_run.sh ARM RUN_NO [NOTE]      e.g.  record_run.sh it2 3 "patch wet"
# stop:   Ctrl+C  (the bag is closed properly)
ARM=${1:?arm: baseline or it2}; RUN=${2:?run number}; NOTE=${3:-}
source ~/vesc_ws/install/setup.bash
OUT=~/vesc_ws/direction_test/bags/$(date +%Y%m%d_%H%M%S)_${ARM}_run${RUN}
echo "recording -> $OUT   (Ctrl+C to stop)"
mkdir -p "$(dirname "$OUT")"
{ echo "arm: $ARM"; echo "run: $RUN"; echo "note: $NOTE"; echo "start: $(date '+%F %T')"; } > "${OUT}_notes.txt"
ros2 bag record -o "$OUT" --include-hidden-topics \
  /cloud_radar_rawtarget /radar/ego_velocity /slip_ratio /radar/twist \
  /flc/delta_d /commands/motor/duty_cycle/left /commands/motor/duty_cycle/right \
  /commands/motor/duty_cycle/left_target /commands/motor/duty_cycle/right_target \
  /sensors/core_left /sensors/core_right /odom \
  /cmd_vel /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_phys /collision_monitor_state /joy \
  /amcl_pose /tf /tf_static /plan /goal_pose /navigate_to_pose/_action/status \
  /scan /scan_raw
echo "end: $(date '+%F %T')" >> "${OUT}_notes.txt"
