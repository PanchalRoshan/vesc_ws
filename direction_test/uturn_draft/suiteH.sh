#!/bin/bash
# 2026-12-12 SIM ONLY: F2 + global costmap cheaper near walls (H1 cost_scaling 6.0, H2 inflation 0.65): right-side U-turn without long reversing?
D=$(dirname "$(readlink -f "$0")"); cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
for p in H1 H2; do
  env $RS ./run_uturn_drag.sh J_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $X1 ./run_uturn_drag.sh J_X1_wallhit_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $MID ./run_uturn_drag.sh J_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $GD ./run_uturn_drag.sh J_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
done
echo SUITE H DONE
