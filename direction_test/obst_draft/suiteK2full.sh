#!/bin/bash
# 2026-12-13 SIM ONLY: K2 (StopZone spin + rotation_penalty 1 + rotate min angle 0.5) - static obstacles + U-turns (wheel dead zone base)
O=$(dirname "$(readlink -f "$0")"); D=$O/../uturn_draft; cd $O
export GX=19.14 GY=1.384 GYAW=0.1187
OBST="4.0,0.0,0.5,0"                       ./run_obst.sh O1_box_centre_K2 $O/sim_K2.yaml 200
OBST="4.0,0.40,0.5,0;6.5,-0.40,0.5,0"      ./run_obst.sh O2_slalom_K2 $O/sim_K2.yaml 200
OBST="4.5,-0.80,0.5,0;4.5,0.80,0.5,0"      ./run_obst.sh O3_gap110_K2 $O/sim_K2.yaml 200
unset GX GY GYAW; cd $D
X1="SX=30.98 SY=2.28 SYAW=0.031 GX=22.89 GY=1.76 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
env $MID ./run_uturn_dead.sh Z_U1_middle_K2 $O/sim_K2.yaml 4.0 0.0 999 1 200
env $RS ./run_uturn_dead.sh Z_U2_rightside_K2 $O/sim_K2.yaml 4.0 0.0 999 1 200
env $X1 ./run_uturn_dead.sh Z_X1_wallhit_K2 $O/sim_K2.yaml 4.0 0.0 999 1 200
env $GD ./run_uturn_dead.sh Z_U4_glassdoors_K2 $O/sim_K2.yaml 4.0 0.0 999 1 200
./run_uturn_dead.sh Z_S1_straight_K2 $O/sim_K2.yaml 4.0 0.0 999 1 150
echo SUITE K2 FULL DONE
