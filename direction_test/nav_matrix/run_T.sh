#!/bin/bash
# 2026-12-14 Block 7: N26 regression - tight U-turn 0.1 m from a wall (U12/U13) fails with BackUp 0.3 (robot-now 0.8 passes). Test BackUp 0.5.
cd ~/vesc_ws/direction_test/nav_matrix
run() { tag=$1; prm=$2; bt=$3; shift 3
  TURNF=0.75 SIM_SHADOW=0 NPAR=3 DOMBASE=90 ./matrix_x.sh $tag $prm $bt "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done"; python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
run T1_bu05 params_Q2_bend_csf5.yaml bt_T_backup05.xml U12_left12_tight U13_right12_tight O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c
run T2_bu05 params_Q2_bend_csf5.yaml bt_T_backup05.xml U12_left12_tight U13_right12_tight                 
echo ALL_T_DONE
