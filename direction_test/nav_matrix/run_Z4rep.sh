#!/bin/bash
# 2026-12-14 SIM ONLY: repeat bend vs bend + BackUp 0.3 m, 3 times each, interleaved, zig-zag courses only (run-to-run spread is large).
cd ~/vesc_ws/direction_test/nav_matrix
SC="O07_two_staggered Z1_zigzag15 Z2_zigzag20"
BT0=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
for r in 2 3 4; do
  NPAR=3 ./matrix.sh Z7rep${r}_bend params_Z7_bend.yaml $BT0 $SC > matrix_Z7rep${r}_bend.log 2>&1; echo "$(date +%H:%M:%S) Z7rep${r}_bend done"
  NPAR=3 ./matrix.sh Z7b03rep${r}_bend params_Z7_bend.yaml bt_Z4_backup03.xml $SC > matrix_Z7b03rep${r}_bend.log 2>&1; echo "$(date +%H:%M:%S) Z7b03rep${r}_bend done"
done
echo ALL_REP_DONE
