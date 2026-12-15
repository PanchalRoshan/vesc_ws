#!/bin/bash
# 2026-12-14 SIM ONLY: user sketch course K1 (3 identical copies = 3 repeats) on 5 variants; waits for run_Z4rep.sh first.
cd ~/vesc_ws/direction_test/nav_matrix
while pgrep -f run_Z4rep.sh > /dev/null; do sleep 10; done
SC="K1_sketch_a K1_sketch_b K1_sketch_c"
BT0=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
run() { NPAR=3 ./matrix.sh $1 $2 $3 $SC > matrix_$1.log 2>&1; echo "$(date +%H:%M:%S) $1 done"; }
run K_Z0_robot   params_Z0_robot.yaml        $BT0
run K_Z7_bend    params_Z7_bend.yaml         $BT0
run K_Z7b03      params_Z7_bend.yaml         bt_Z4_backup03.xml
run K_Z8b03_lat  params_Z8_bend_lat05.yaml   bt_Z4_backup03.xml
run K_Z5b03_csf5 params_Z5_csf5_bend.yaml    bt_Z4_backup03.xml
echo ALL_K_DONE
