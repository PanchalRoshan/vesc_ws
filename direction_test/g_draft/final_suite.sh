#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); cd $D; export SIM_PARAMS=$D/nav2_params_g2test.yaml SIM_BT=$D/bt_g2_final.xml
run() { N=$1; shift; ./run_person.sh $N $D/nav_test2.launch.py "$@" | grep -v "smallest gap robot-front"; (cd out && python3 $D/true_gap.py $N.csv ${N}_person.csv | tail -1); echo "   back-ups: $(grep -c 'Running backup' out/${N}_nav.log), waits: $(grep -c 'Running wait' out/${N}_nav.log)"; }
for ps in 0.0 0.4 -0.5; do PSIDE=$ps run Y_forever_side$ps 0.35 2.94 9999 300; done
PSIDE=0.0 run Y_block15s 0.35 2.94 15 200
PSIDE=0.0 run Y_straight_noPerson 0.35 999 1 150
SX=15.17 SY=0.91 SYAW=0.1187 GX=12.19 GY=0.555 GYAW=3.2603 PSIDE=0.0 run Y_uturn 0.35 999 1 200
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo SUITE DONE
