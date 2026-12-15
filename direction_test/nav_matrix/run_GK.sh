#!/bin/bash
# SIM 2026-12-13 ~18:00: goal keeper (B) - the stuck wall cases with the goal moved to the spin-safe spot (goal_core.adjust_goal)
# 16:12 goal (11.21,1.54) -> (11.21,1.24); mirror (11.47,-0.628) -> (11.47,-0.33). Starts unchanged (14 cm / 8 cm from the wall).
# usage: run_GK.sh TAG BT DOMBASE
cd $(dirname "$(readlink -f "$0")")
P=params_V8_K5fwd_rot785_T200.yaml; B=$2; D0=$3; T=$1
d2=$(python3 -c "import math;print(round(math.radians(2),4))"); d5=$(python3 -c "import math;print(round(math.radians(5),4))")
SYAW_RW=0.0  GY_RW=1.24 ./run_RW2.sh GK_${T}_h0 $P $B -0.027 $((D0)) &
SYAW_RW=$d2  GY_RW=1.24 ./run_RW2.sh GK_${T}_h2 $P $B -0.027 $((D0+1)) &
SYAW_RW=$d5  GY_RW=1.24 ./run_RW2.sh GK_${T}_h5 $P $B -0.027 $((D0+2)) &
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.2060 GX_RW=11.47 GY_RW=-0.33 ./run_RW2.sh GK_${T}_mirr_p5 $P $B -0.027 $((D0+3)) &
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.0314 GX_RW=11.47 GY_RW=-0.33 ./run_RW2.sh GK_${T}_mirr_m5 $P $B -0.027 $((D0+4)) &
wait; echo "GK $T done"
