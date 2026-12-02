#!/bin/bash
# 2026-11-29 SIM ONLY: fake robot that under-turns like the real one (fake_base_drag.py).
# current = robot nav2_params.yaml now; A085 / A090 = option A (min speed 0.18, planner radius 0.85 / 0.90, turning zones)
D=$(dirname "$(readlink -f "$0")"); cd $D
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
LS="SX=17.059 SY=1.942 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
env $MID ./run_uturn_drag.sh D_U1_middle_current $D/sim_current.yaml 4.0 0.0 999 1 200
env $GD  ./run_uturn_drag.sh D_U4_glassdoors_current $D/sim_current.yaml 4.0 0.0 999 1 200
for p in A085 A090; do
  env $MID ./run_uturn_drag.sh D_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env $RS  ./run_uturn_drag.sh D_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env $LS  ./run_uturn_drag.sh D_U3_leftside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env $GD  ./run_uturn_drag.sh D_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 200
  env $MID ./run_uturn_drag.sh D_P2_person_in_turn_$p $D/sim_$p.yaml 9.2 0.6 0 9999 250
done
./run_uturn_drag.sh D_S1_straight_A085 $D/sim_A085.yaml 4.0 0.0 999 1 150
./run_uturn_drag.sh D_P1_person_front_A085 $D/sim_A085.yaml 4.0 0.0 2.94 9999 300
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo SUITE DONE
