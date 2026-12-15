#!/bin/bash
# 2026-12-13 SIM ONLY: long corridor goal (robot 13:52: 19.7 m, zig-zag first 8 m). L0 = robot file, L1 = analytic expansion 25 m
O=$(dirname "$(readlink -f "$0")"); cd $O
LG="SX=11.10 SY=0.50 SYAW=0.1187 GX=30.47 GY=2.92 GYAW=0.1187"
env $LG OBST="" ./run_obst.sh L_long_L0 $O/sim_L0.yaml 120
env $LG OBST="" ./run_obst.sh L_long_L1 $O/sim_L1.yaml 120
env $LG OBST="12.0,0.0,0.5,0" ./run_obst.sh L_long_box_L1 $O/sim_L1.yaml 150
env SX=19.32 SY=2.39 SYAW=0.1536 GX=10.84 GY=0.95 GYAW=3.2603 OBST="" ./run_obst.sh W2_leftwall_from_goal_R6 $O/sim_L0.yaml 150
echo SUITE L DONE
