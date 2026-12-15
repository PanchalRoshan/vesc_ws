#!/bin/bash
# 2026-12-14 Block 9: STRAIGHTENED map (straight_map/) with the laptop robot config (= Q2: bend + csf5, BackUp 0.3). Max 3 sims.
# Compare: tilted map Q1-3_csf5 (focus) and R_Q_csf5 (all 42).
cd ~/vesc_ws/direction_test/nav_matrix
BT3=bt_Z4_backup03.xml
FOCUS="O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c"
run() { tag=$1; shift
  TURNF=0.75 SIM_SHADOW=0 NPAR=3 DOMBASE=90 ./matrix_s.sh $tag params_Q2_bend_csf5.yaml $BT3 "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done"; python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
echo "=== run_S (straight map) start $(date)" >> N_report.txt
for r in 1 2 3; do run S${r}_straight $FOCUS; done
run R_S_straight $(python3 scen.py list)
echo ALL_S_DONE
