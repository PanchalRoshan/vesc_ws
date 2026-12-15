#!/bin/bash
# 2026-12-14 OVERNIGHT SIM (02:10 -> ~08:00), ONE queue, max 3 sims at once (5 at once overloaded the laptop 01:51-02:04).
# Block 1: 8 variants x focus courses (zig-zag 3 + user sketch 3 + 0.75 m gap 3), 2 rounds. Report: N_report.txt after every variant.
cd ~/vesc_ws/direction_test/nav_matrix
BT3=bt_Z4_backup03.xml; BT0=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
FOCUS="O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c"
run() { tag=$1; sh=$2; prm=$3; bt=$4; shift 4
  SIM_SHADOW=$sh NPAR=3 DOMBASE=90 ./matrix_x.sh $tag $prm $bt "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done ($(uptime | sed 's/.*load average: //'))"
  python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
echo "=== run_N start $(date)" >> N_report.txt
for r in 1 2; do
  run N${r}_A_bend      0 params_Z7_bend.yaml          $BT3 $FOCUS
  run N${r}_B_rpp1s     0 params_Z12_bend_rpp1s.yaml   $BT3 $FOCUS
  run N${r}_C_pad05     0 params_Z11_bend_pad05.yaml   $BT3 $FOCUS
  run N${r}_D_mppi      0 params_M1_mppi.yaml          $BT3 $FOCUS
  run N${r}_E_mppirev   0 params_M2_mppi_rev.yaml      $BT3 $FOCUS
  run N${r}_F_depth30   1 params_S1_bend_shadow.yaml   $BT3 $FOCUS
  run N${r}_G_sz32      0 params_Z9_bend_sz32.yaml     $BT3 $FOCUS
  run N${r}_Z0_robot    0 params_Z0_robot.yaml         $BT0 $FOCUS
done
echo BLOCK1_DONE
# Block 2 (if nobody changed this file): regression on all old courses for the two front-runners + robot now
ALL="$(python3 scen.py list | grep -v -E '^K' | tr '\n' ' ')"
run R_A_bend    0 params_Z7_bend.yaml        $BT3 $ALL
#                                                     
run R_Z0_robot  0 params_Z0_robot.yaml       $BT0 $ALL
echo ALL_N_DONE
