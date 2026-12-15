#!/bin/bash
# 2026-12-13 SIM ONLY (dead-zone base): does L1 (analytic expansion 25 m, straight long paths) change the U-turns? waits for suite M first
D=$(dirname "$(readlink -f "$0")"); cd $D; L1=$D/../obst_draft/sim_L1.yaml
until grep -q "SUITE M DONE" ../obst_draft/suiteM.log 2>/dev/null; do sleep 10; done
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
env $MID ./run_uturn_dead.sh Z_U1_middle_L1 $L1 4.0 0.0 999 1 200
env $RS ./run_uturn_dead.sh Z_U2_rightside_L1 $L1 4.0 0.0 999 1 200
env $X1 ./run_uturn_dead.sh Z_X1_wallhit_L1 $L1 4.0 0.0 999 1 200
env $GD ./run_uturn_dead.sh Z_U4_glassdoors_L1 $L1 4.0 0.0 999 1 200
./run_uturn_dead.sh Z_S1_straight_L1 $L1 4.0 0.0 999 1 150
echo SUITE L1REG DONE
