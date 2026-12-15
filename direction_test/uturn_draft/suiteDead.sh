#!/bin/bash
# 2026-12-13 SIM ONLY with wheel dead zone (fake_base_dead.py): R4 (robot now) should NOT spin; R6 (max_angular_accel 3.2 + no slow-down when spinning) should.
D=$(dirname "$(readlink -f "$0")"); cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
env $MID ./run_uturn_dead.sh Z_U1_middle_R4 $D/sim_R4.yaml 4.0 0.0 999 1 200
env $MID ./run_uturn_dead.sh Z_U1_middle_R6 $D/sim_R6.yaml 4.0 0.0 999 1 200
env $RS ./run_uturn_dead.sh Z_U2_rightside_R6 $D/sim_R6.yaml 4.0 0.0 999 1 200
env $X1 ./run_uturn_dead.sh Z_X1_wallhit_R6 $D/sim_R6.yaml 4.0 0.0 999 1 200
env $GD ./run_uturn_dead.sh Z_U4_glassdoors_R6 $D/sim_R6.yaml 4.0 0.0 999 1 200
./run_uturn_dead.sh Z_S1_straight_R6 $D/sim_R6.yaml 4.0 0.0 999 1 150
./run_uturn_dead.sh Z_P3_person_0.8m_standing_R6 $D/sim_R6.yaml 4.0 0.0 3.2 9999 300
echo SUITE DEAD DONE
