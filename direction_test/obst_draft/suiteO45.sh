#!/bin/bash
# quick: only the two 'person directly in front' cases. usage: suiteO45.sh TAG [BT]
O=$(dirname "$(readlink -f "$0")"); cd $O; P=$O/sim_$1.yaml; [ -f $P ] || P=$O/../uturn_draft/sim_$1.yaml
[ -n "$2" ] && export SIM_BT=$2
export GX=19.14 GY=1.384 GYAW=0.1187
OBST="4.0,0.0,0.4,2.94"                    ./run_obst.sh O4_person_steps_in_$1 $P 200
OBST="4.0,0.0,0.4,3.2"                     ./run_obst.sh O5_person_0.8m_$1 $P 200
echo SUITE O45 $1 DONE
