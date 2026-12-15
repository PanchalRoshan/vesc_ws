#!/bin/bash
# 2026-12-14 SIM ONLY: K2 (sketch course, gap 0.75 m) x3 on 4 variants; waits for run_K.sh first.
cd ~/vesc_ws/direction_test/nav_matrix
while pgrep -f run_K.sh > /dev/null; do sleep 10; done
SC="K2_gap075_a K2_gap075_b K2_gap075_c"
run() { NPAR=3 ./matrix.sh $1 $2 $3 $SC > matrix_$1.log 2>&1; echo "$(date +%H:%M:%S) $1 done"; }
run K2_Z7b03        params_Z7_bend.yaml             bt_Z4_backup03.xml
run K2_Z8b03_lat    params_Z8_bend_lat05.yaml       bt_Z4_backup03.xml
run K2_Z9b03_sz32   params_Z9_bend_sz32.yaml        bt_Z4_backup03.xml
run K2_Z10b03_sz32lat params_Z10_bend_sz32_lat05.yaml bt_Z4_backup03.xml
echo ALL_K2_DONE
