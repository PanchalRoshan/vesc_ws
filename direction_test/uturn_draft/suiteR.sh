#!/bin/bash
# 2026-12-12 SIM ONLY: R1 (turn on the spot: Smac2D + RPP rotate_to_heading 0.4) vs R0 (robot file: 0.4 m/s + map walls in local costmap)
D=$(dirname "$(readlink -f "$0")"); cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
for p in R1 R0; do
  env $MID ./run_uturn_drag.sh K_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $RS ./run_uturn_drag.sh K_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $X1 ./run_uturn_drag.sh K_X1_wallhit_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $GD ./run_uturn_drag.sh K_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  ./run_uturn_drag.sh K_S1_straight_$p $D/sim_$p.yaml 4.0 0.0 999 1 150
  ./run_uturn_drag.sh K_P3_person_0.8m_standing_$p $D/sim_$p.yaml 4.0 0.0 3.2 9999 300
done
echo SUITE R DONE
