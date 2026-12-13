#!/bin/bash
# SIM: what if slow reverse were straight (reverse trim fixed)? wall-trap scenarios, base and V1, REVB=0
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX V3 DONE" matrix_V3.log 2>/dev/null; do sleep 10; done
export REVB=0.0
NPAR=4 DOMBASE=100 ./matrix.sh V1rev0 params_V1_K5.yaml - U06_left10_real1333 U07_left09_facewall U12_left12_tight U13_right12_tight U08_right09_facewall O07_two_staggered O05_person_0.8m U02_right05 > matrix_V1rev0.log 2>&1
echo REV0 done
