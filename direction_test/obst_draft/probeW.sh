#!/bin/bash
# SIM ONLY: start W1 (R6), probe the BackUp/DriveOnHeading collision view after 35 s
O=$(dirname "$(readlink -f "$0")"); cd $O
(env SX=19.29 SY=2.46 SYAW=-0.1745 GX=10.84 GY=0.95 GYAW=3.2603 OBST="" ./run_obst.sh W1_probe $O/../uturn_draft/sim_R6.yaml 70 > probeW_run.log 2>&1 &)
sleep 40
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 25 python3 /tmp/claude-1000/s/622267480151/scratchpad/fp_raw.py
sleep 40; echo PROBE DONE
