#!/bin/bash
# SIM W3: W2 without the K1 "spin" polygon (= StopZone also active while turning on the spot, like the robot now)
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX W1 DONE" matrix_W1.log 2>/dev/null; do sleep 10; done
NPAR=3 DOMBASE=110 ./matrix.sh W3 params_W3_noK1.yaml bt_V7_fwd_escape.xml > matrix_W3.log 2>&1
echo W3 done
