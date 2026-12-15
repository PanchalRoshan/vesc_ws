#!/bin/bash
# 2026-12-12 SIM ONLY: F1 (EAD18 + arrive facing the goal + reverse_penalty 5) and F2 (F1 + 0.4 m/s straight).
D=$(dirname "$(readlink -f "$0")"); cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
for p in F1 F2; do
  env $X1 ./run_uturn_drag.sh H_X1_wallhit_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $MID ./run_uturn_drag.sh H_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $RS ./run_uturn_drag.sh H_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
  env $GD ./run_uturn_drag.sh H_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 300
done
./run_uturn_drag.sh H_S1_straight_F2 $D/sim_F2.yaml 4.0 0.0 999 1 150
./run_uturn_drag.sh H_P3_person_0.8m_standing_F2 $D/sim_F2.yaml 4.0 0.0 3.2 9999 300
# speed change ALONE on the robot-now params (no U-turn fix)
env $MID ./run_uturn_drag.sh H_U1_middle_S04 $D/sim_S04.yaml 4.0 0.0 999 1 300
./run_uturn_drag.sh H_S1_straight_S04 $D/sim_S04.yaml 4.0 0.0 999 1 150
./run_uturn_drag.sh H_P3_person_0.8m_standing_S04 $D/sim_S04.yaml 4.0 0.0 3.2 9999 300
env $X1 ./run_uturn_drag.sh H_X1_wallhit_S04 $D/sim_S04.yaml 4.0 0.0 999 1 300
echo SUITE F DONE
