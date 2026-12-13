#!/bin/bash
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX V1r DONE" matrix_V1r.log 2>/dev/null; do sleep 10; done
NPAR=3 DOMBASE=110 ./matrix.sh V5 params_V5_MPPI.yaml - U06_left10_real1333 U07_left09_facewall U13_right12_tight U12_left12_tight O07_two_staggered U01_mid O05_person_0.8m O01_box_centre C06_long > matrix_V5.log 2>&1
echo V5 done
