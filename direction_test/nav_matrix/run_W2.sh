#!/bin/bash
# SIM W2: V8 + 200 ms timeout, back-up 0.8 m (to separate the effect of the 0.4 m back-up in W1)
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX V7 DONE" matrix_V7.log 2>/dev/null; do sleep 10; done
NPAR=3 DOMBASE=120 ./matrix.sh W2 params_V8_K5fwd_rot785_T200.yaml bt_V7_fwd_escape.xml > matrix_W2.log 2>&1
echo W2 done
