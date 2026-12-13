#!/bin/bash
# SIM V7: V1 obstacle set + forward escape (back-up blocked -> drive straight ahead 0.4 m, up to 3 times)
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX V3 DONE" matrix_V3.log 2>/dev/null; do sleep 10; done
NPAR=3 DOMBASE=120 ./matrix.sh V7 params_V7_K5fwd.yaml bt_V7_fwd_escape.xml U06_left10_real1333 U07_left09_facewall U12_left12_tight U13_right12_tight O07_two_staggered U08_right09_facewall U02_right05 O05_person_0.8m C04_goal_beside > matrix_V7.log 2>&1
echo V7 done
