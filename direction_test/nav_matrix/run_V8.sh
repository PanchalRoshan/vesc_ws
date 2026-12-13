#!/bin/bash
# SIM V8: V7 (obstacle set + forward escape) but keep rotate_to_heading_min_angle 0.785 like the robot
cd $(dirname "$(readlink -f "$0")")
until grep -q "MATRIX V6 DONE" matrix_V6.log 2>/dev/null; do sleep 10; done
NPAR=3 DOMBASE=110 ./matrix.sh V8 params_V8_K5fwd_rot785.yaml bt_V7_fwd_escape.xml U06_left10_real1333 U07_left09_facewall U12_left12_tight U13_right12_tight O07_two_staggered O10_two_people_line C02_diagonal O05_person_0.8m C04_goal_beside > matrix_V8.log 2>&1
echo V8 done
