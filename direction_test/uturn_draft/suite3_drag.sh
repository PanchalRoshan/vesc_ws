#!/bin/bash
# 2026-11-29 SIM ONLY, v2: fake robot turns 0.75 x the asked turn rate (worst Nav2-like ramp run), cleanup fixed.
# current = robot nav2_params.yaml now;  A090f / A085f = option A final draft (min speed 0.18 below 1.5 m curves,
# planner radius 0.90 / 0.85, smoother turn ramp 0.15, turning zones)
D=$(dirname "$(readlink -f "$0")"); cd $D
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
LS="SX=17.059 SY=1.942 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
left() { echo "   [domain-87 processes left after this run: $(for p in $(pgrep -f 'python3|ros2|nav2|_server|collision|twist'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)]"; }
env $GD  ./run_uturn_drag.sh E_U4_glassdoors_current $D/sim_current.yaml 4.0 0.0 999 1 200; left
p=A090f
env $MID ./run_uturn_drag.sh E_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left
env $RS  ./run_uturn_drag.sh E_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left
env $LS  ./run_uturn_drag.sh E_U3_leftside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left
env $GD  ./run_uturn_drag.sh E_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left
env $MID ./run_uturn_drag.sh E_P2_person_in_turn_$p $D/sim_$p.yaml 9.2 0.6 0 9999 250; left
./run_uturn_drag.sh E_S1_straight_$p $D/sim_$p.yaml 4.0 0.0 999 1 150; left
./run_uturn_drag.sh E_P1_person_front_$p $D/sim_$p.yaml 4.0 0.0 2.94 9999 300; left
env $GD  ./run_uturn_drag.sh E_U4_glassdoors_A085f $D/sim_A085f.yaml 4.0 0.0 999 1 200; left
echo SUITE DONE
