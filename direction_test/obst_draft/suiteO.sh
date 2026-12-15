#!/bin/bash
# 2026-12-13 SIM ONLY: obstacle passing. usage: suiteO.sh PARAMS_TAG [BT_XML]   (params = ../uturn_draft/sim_TAG.yaml or ./sim_TAG.yaml)
O=$(dirname "$(readlink -f "$0")"); cd $O; P=$O/sim_$1.yaml; [ -f $P ] || P=$O/../uturn_draft/sim_$1.yaml
[ -n "$2" ] && export SIM_BT=$2
export GX=19.14 GY=1.384 GYAW=0.1187        # 9 m straight down the corridor (along 1 -> 10)
OBST="4.0,0.0,0.5,0"                       ./run_obst.sh O1_box_centre_$1 $P 200
OBST="4.0,0.40,0.5,0;6.5,-0.40,0.5,0"      ./run_obst.sh O2_slalom_$1 $P 200
OBST="4.5,-0.80,0.5,0;4.5,0.80,0.5,0"      ./run_obst.sh O3_gap110_$1 $P 200
OBST="4.0,0.0,0.4,2.94"                    ./run_obst.sh O4_person_steps_in_$1 $P 200
OBST="4.0,0.0,0.4,3.2"                     ./run_obst.sh O5_person_0.8m_$1 $P 200
echo SUITE O $1 DONE
