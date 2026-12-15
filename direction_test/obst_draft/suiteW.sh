#!/bin/bash
# 2026-12-13 SIM ONLY: U-turn starting with the tail 5 cm from the LEFT wall (real robot 13:33, stuck). R6 = robot now, K6 = + forward escape
O=$(dirname "$(readlink -f "$0")"); cd $O
W1="SX=19.29 SY=2.46 SYAW=-0.1745 GX=10.84 GY=0.95 GYAW=3.2603"
env $W1 OBST="" ./run_obst.sh W1_leftwall_R6 $O/../uturn_draft/sim_R6.yaml 120
env $W1 OBST="" SIM_BT=$O/bt_K6.xml ./run_obst.sh W1_leftwall_K6 $O/sim_K6.yaml 200
echo SUITE W DONE
