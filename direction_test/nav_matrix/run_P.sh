#!/bin/bash
# 2026-12-14 SIM ONLY: contact check. Robot-now repeats on the zig-zag courses + bend/0.3 m back-up + footprint padding 0.05 (x3). Waits for run_K2.sh.
cd ~/vesc_ws/direction_test/nav_matrix
while pgrep -f run_K2.sh > /dev/null || pgrep -f run_K.sh > /dev/null; do sleep 10; done
BT0=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
ZZ="O07_two_staggered Z1_zigzag15 Z2_zigzag20"
run() { t=$1; p=$2; b=$3; shift 3; NPAR=3 ./matrix.sh $t $p $b "$@" > matrix_$t.log 2>&1; echo "$(date +%H:%M:%S) $t done"; }
run Z0rep2_robot params_Z0_robot.yaml $BT0 $ZZ
run Z0rep3_robot params_Z0_robot.yaml $BT0 $ZZ
for r in 1 2 3; do run Z11pad05_r$r params_Z11_bend_pad05.yaml bt_Z4_backup03.xml $ZZ K1_sketch_a K2_gap075_a K2_gap075_b; done
echo ALL_P_DONE
