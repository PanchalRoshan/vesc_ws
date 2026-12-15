#!/bin/bash
# 2026-12-12 SIM ONLY: today's wall hit (U-turn 2 m before the corridor end) + standard U-turns, E0 (robot now) vs EA vs EAD18.
D=$(dirname "$(readlink -f "$0")"); cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"          # 12-12 13:07 real start/goal (hit the wall)
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
for p in E0 EA EAD18; do env $X1 ./run_uturn_drag.sh G_X1_wallhit_$p $D/sim_$p.yaml 4.0 0.0 999 1 300; done
for p in E0 EA EAD18; do env $GD ./run_uturn_drag.sh G_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 300; done
for p in E0 EA EAD18; do env $MID ./run_uturn_drag.sh G_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 300; done
for p in E0 EA EAD18; do env $RS ./run_uturn_drag.sh G_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 300; done
echo SUITE E DONE
