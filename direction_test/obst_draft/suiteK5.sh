#!/bin/bash
O=$(dirname "$(readlink -f "$0")"); cd $O; export GX=19.14 GY=1.384 GYAW=0.1187; P=$O/sim_K5.yaml
OBST="4.5,-0.80,0.5,0;4.5,0.80,0.5,0"      ./run_obst.sh O3_gap110_K5_rep1 $P 200
OBST="4.5,-0.80,0.5,0;4.5,0.80,0.5,0"      ./run_obst.sh O3_gap110_K5_rep2 $P 200
OBST="4.0,0.0,0.4,2.94"                    ./run_obst.sh O4_person_steps_in_K5 $P 200
OBST="4.0,0.0,0.4,3.2"                     ./run_obst.sh O5_person_0.8m_K5 $P 200
OBST="4.0,0.0,0.5,0"                       ./run_obst.sh O1_box_centre_K5 $P 200
OBST="4.0,0.40,0.5,0;6.5,-0.40,0.5,0"      ./run_obst.sh O2_slalom_K5 $P 200
echo SUITE K5 DONE
