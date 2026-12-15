#!/bin/bash
# SIM 2026-12-13: S2 (spin either way after a refused back-up) - wall cases (real drift -0.027) then done
cd $(dirname "$(readlink -f "$0")")
P=params_V8_K5fwd_rot785_T200.yaml; B=bt_S2_spin_after_backup.xml; d=$(python3 -c "import math;print(round(math.radians(2),4))"); z=0.0; m3=$(python3 -c "import math;print(round(math.radians(-3),4))")
SYAW_RW=$d ./run_RW2.sh S2h2b $P $B -0.027 140 & SYAW_RW=$z ./run_RW2.sh S2h0 $P $B -0.027 141 & SYAW_RW=$m3 ./run_RW2.sh S2hm3 $P $B -0.027 142 &
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.2060 GX_RW=11.47 GY_RW=-0.628 ./run_RW2.sh S2mirr_p5 $P $B -0.027 143 & wait
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.0314 GX_RW=11.47 GY_RW=-0.628 ./run_RW2.sh S2mirr_m5 $P $B -0.027 140 &
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.0314 GX_RW=11.47 GY_RW=-0.628 ./run_RW2.sh W2mirr_m5 $P bt_V7_fwd_escape.xml -0.027 141 &
SX_RW=18.71 SY_RW=0.265 SYAW_RW=0.2060 GX_RW=11.47 GY_RW=-0.628 ./run_RW2.sh W2mirr_p5 $P bt_V7_fwd_escape.xml -0.027 142 &
SYAW_RW=$z ./run_RW2.sh W2h0 $P bt_V7_fwd_escape.xml -0.027 143 & wait
echo S2check done
