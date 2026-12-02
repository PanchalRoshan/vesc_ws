#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); cd $D
GU="GX=12.685 GY=0.614 GYAW=3.2603"
for p in current uturn; do
  env SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603 ./run_uturn.sh U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603 ./run_uturn.sh U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env SX=17.059 SY=1.942 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603 ./run_uturn.sh U3_leftside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603 ./run_uturn.sh U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
done
./run_uturn.sh S1_straight_uturn $D/sim_uturn.yaml 4.0 0.0 999 1 150
./run_uturn.sh P1_person_front_uturn $D/sim_uturn.yaml 4.0 0.0 2.94 9999 300
env SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603 ./run_uturn.sh P2_person_in_turn_uturn $D/sim_uturn.yaml 9.2 0.6 0 9999 250
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo SUITE DONE
