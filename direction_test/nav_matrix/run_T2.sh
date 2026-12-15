#!/bin/bash
# 2026-12-14 Block 8: BackUp 0.5 + csf5 + bend on ALL 42 courses (regression vs R_Q_csf5 with BackUp 0.3). Max 3 sims.
cd ~/vesc_ws/direction_test/nav_matrix
ALL="$(python3 scen.py list)"
TURNF=0.75 SIM_SHADOW=0 NPAR=3 DOMBASE=90 ./matrix_x.sh R_T_bu05 params_Q2_bend_csf5.yaml bt_T_backup05.xml $ALL > matrix_R_T_bu05.log 2>&1
echo "$(date +%H:%M:%S) R_T_bu05 done"; python3 agg.py "R_T_bu05=R_T_bu05" -v | tail -n +2 >> N_report.txt; echo ALL_T2_DONE
