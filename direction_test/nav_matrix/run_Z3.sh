#!/bin/bash
# 2026-12-14 SIM ONLY final round: Z7 repeat (robot BT) + Z7 with BackUp 0.3 m, incl. safety courses.
cd ~/vesc_ws/direction_test/nav_matrix
SC="O07_two_staggered Z1_zigzag15 Z2_zigzag20 O02_slalom O01_box_centre O03_gap110 O06_box_left_wall O09_chair_right O10_two_people_line U01_mid C02_diagonal C03_turn90_inplace O04_person_steps_in O05_person_0.8m O08_box_after_uturn O11_box_at_goal"
NPAR=3 ./matrix.sh Z7r_bend params_Z7r_bend.yaml ~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml $SC > matrix_Z7r_bend.log 2>&1; echo "$(date +%H:%M:%S) Z7r_bend done"
NPAR=3 ./matrix.sh Z7b03_bend params_Z7b03_bend.yaml bt_Z4_backup03.xml $SC > matrix_Z7b03_bend.log 2>&1; echo "$(date +%H:%M:%S) Z7b03_bend done"
echo ALL_Z3_DONE
