#!/bin/bash
# SIM: recovery back-up 0.4 m instead of 0.8 m (less tail swing from the slow-reverse drift), with the V1 obstacle set
cd $(dirname "$(readlink -f "$0")")
# (was: wait for the MPPI trial; MPPI stopped 15:10 - CPU overload, 481 control-loop misses in 3 runs)
NPAR=3 DOMBASE=110 ./matrix.sh V6 params_V1_K5.yaml bt_V6_backup04.xml U06_left10_real1333 U07_left09_facewall U12_left12_tight U13_right12_tight O07_two_staggered O05_person_0.8m O04_person_steps_in U02_right05 C02_diagonal > matrix_V6.log 2>&1
echo V6 done
