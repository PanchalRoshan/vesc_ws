#!/bin/bash
# SIM: repeat the hard cases with W2 twice more (repeatability; each scenario ran only once)
cd $(dirname "$(readlink -f "$0")")
H="U06_left10_real1333 U07_left09_facewall U12_left12_tight U13_right12_tight O07_two_staggered O10_two_people_line C04_goal_beside O05_person_0.8m O06_box_left_wall"
NPAR=3 DOMBASE=120 ./matrix.sh W2b params_V8_K5fwd_rot785_T200.yaml bt_V7_fwd_escape.xml $H > matrix_W2b.log 2>&1
NPAR=3 DOMBASE=120 ./matrix.sh W2c params_V8_K5fwd_rot785_T200.yaml bt_V7_fwd_escape.xml $H > matrix_W2c.log 2>&1
echo W2rep done
