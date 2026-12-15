#!/bin/bash
O=$(dirname "$(readlink -f "$0")"); cd $O; export GX=19.14 GY=1.384 GYAW=0.1187
for k in 1 2; do for p in K2 K4; do OBST="4.5,-0.80,0.5,0;4.5,0.80,0.5,0" ./run_obst.sh O3_gap110_${p}_rep$k $O/sim_$p.yaml 200; done; done
echo SUITE O3REP DONE
