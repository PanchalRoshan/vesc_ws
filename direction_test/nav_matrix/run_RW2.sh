#!/bin/bash
# SIM 2026-12-13 ~16:20: reproduce the real 16:12 stuck (robot 14 cm from the left wall, heading +1 deg vs corridor, U-turn goal back to the lab end)
# usage: run_RW.sh TAG PARAMS BT REVB DOM
cd $(dirname "$(readlink -f "$0")")
export SX=${SX_RW:-18.46} SY=${SY_RW:-2.37} SYAW=${SYAW_RW:-0.1396} GX=${GX_RW:-11.21} GY=${GY_RW:-1.54} GYAW=3.26 OBST="" SIM_BT=$(readlink -f $3) REVB=$4 DOM=$5
./run_sim.sh RW1612__$1 $2 150 > logs/RW1612__$1.log 2>&1
