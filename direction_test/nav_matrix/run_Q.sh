#!/bin/bash
# 2026-12-14 06:05 Block 5: cost-regulated speed near obstacles, inflation csf 5 (clean load). Max 3 sims.
cd ~/vesc_ws/direction_test/nav_matrix
BT3=bt_Z4_backup03.xml
FOCUS="O07_two_staggered Z1_zigzag15 Z2_zigzag20 K1_sketch_a K1_sketch_b K1_sketch_c K2_gap075_a K2_gap075_b K2_gap075_c"
run() { tag=$1; prm=$2; shift 2
  TURNF=0.75 SIM_SHADOW=0 NPAR=3 DOMBASE=90 ./matrix_x.sh $tag $prm $BT3 "$@" > matrix_$tag.log 2>&1
  echo "$(date +%H:%M:%S) $tag done ($(uptime | sed 's/.*load average: //'))"
  python3 agg.py "$tag=$tag" -v | tail -n +2 >> N_report.txt; }
echo "=== run_Q start $(date)" >> N_report.txt
for r in 1 2; do
  run Q${r}_costreg     params_Q1_bend_costreg.yaml        $FOCUS
  run Q${r}_csf5        params_Q2_bend_csf5.yaml   $FOCUS
done
echo ALL_Q_DONE
