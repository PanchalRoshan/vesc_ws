#!/bin/bash
# 2026-12-14 SIM ONLY: closer obstacle passing - Z0 robot as is, Z1 lattice 0.5 m, Z2 inflation csf 8, Z3 both.
cd ~/vesc_ws/direction_test/nav_matrix
BT=~/vesc_ws/install/sabby_nav/share/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
SC="O07_two_staggered Z1_zigzag15 Z2_zigzag20 O02_slalom O01_box_centre O03_gap110 O06_box_left_wall O09_chair_right O10_two_people_line U01_mid C02_diagonal C03_turn90_inplace"
for v in Z7_bend Z5_csf5_bend Z6_lat05_csf5_bend; do NPAR=3 ./matrix.sh $v params_$v.yaml $BT $SC > matrix_$v.log 2>&1; echo "$(date +%H:%M:%S) $v done"; done
echo ALL_Z2_DONE
