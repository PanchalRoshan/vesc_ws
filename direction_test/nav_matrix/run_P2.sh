#!/bin/bash
# 2026-12-14 06:05 Block 4: 0.75 m gap (K2) still 3/6 at best. Footprint padding 0 (default 0.01) and finer local costmap. Max 3 sims.
cd ~/vesc_ws/direction_test/nav_matrix
BT3=bt_Z4_backup03.xml
FOCUS="O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c"
run() { tag=$1; prm=$2; shift 2
  TURNF=0.75 SIM_SHADOW=0 NPAR=3 DOMBASE=90 ./matrix_x.sh $tag $prm $BT3 "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done ($(uptime | sed 's/.*load average: //'))"
  python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
echo "=== run_P2 start $(date)" >> N_report.txt
for r in 1 2; do
  run P${r}_pad0        params_P1_bend_pad0.yaml          $FOCUS
  run P${r}_pad0_loc025 params_P2_bend_pad0_loc025.yaml   $FOCUS
done
echo ALL_P_DONE
