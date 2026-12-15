#!/bin/bash
# 2026-12-13 SIM ONLY: left-wall U-turn from the real 13:33:07 start pose (side +0.97, facing +2 deg toward the wall), fixes M1..M4
O=$(dirname "$(readlink -f "$0")"); cd $O
W2="SX=19.32 SY=2.39 SYAW=0.1536 GX=10.84 GY=0.95 GYAW=3.2603"
for v in M4 M1 M2 M3; do env $W2 OBST="" ./run_obst.sh W2_leftwall_$v $O/sim_$v.yaml 150; done
echo SUITE M DONE
