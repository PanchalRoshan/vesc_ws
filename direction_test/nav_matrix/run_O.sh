#!/bin/bash
# 2026-12-14 Block 3 (starts after run_N.sh ends): why the 0.75 m gap (K2) fails -> tighter tracking (lookahead 0.4) and
# turn-factor sensitivity (fake base TURNF 1.0 = robot turns as commanded, vs 0.75 from 11-29 before the encoder setup). Max 3 sims.
cd ~/vesc_ws/direction_test/nav_matrix
while pgrep -f "run_N.sh" >/dev/null; do sleep 30; done
BT3=bt_Z4_backup03.xml; BT0=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
FOCUS="O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c"
run() { tag=$1; sh=$2; prm=$3; bt=$4; tf=$5; shift 5
  TURNF=$tf SIM_SHADOW=$sh NPAR=3 DOMBASE=90 ./matrix_x.sh $tag $prm $bt "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done ($(uptime | sed 's/.*load average: //'))"
  python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
echo "=== run_O start $(date)" >> N_report.txt
for r in 1 2; do
  run O${r}_la04       0 params_O2_bend_la04.yaml   $BT3 0.75 $FOCUS
  run O${r}_bend_F10   0 params_Z7_bend.yaml        $BT3 1.0  $FOCUS
  run O${r}_la04_F10   0 params_O2_bend_la04.yaml   $BT3 1.0  $FOCUS
  run O${r}_robot_F10  0 params_Z0_robot.yaml       $BT0 1.0  $FOCUS
done
echo ALL_O_DONE
