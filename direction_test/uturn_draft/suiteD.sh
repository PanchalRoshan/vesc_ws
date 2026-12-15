#!/bin/bash
# 2026-12-11 SIM ONLY: B+C (robot now) vs D (reversing planner) with reverse cap -0.10 / -0.20. Same scenarios as suite3 + P3.
D=$(dirname "$(readlink -f "$0")"); cd $D
MID="SX=17.154 SY=1.147 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
RS="SX=17.248 SY=0.353 SYAW=0.1187 GX=12.685 GY=0.614 GYAW=3.2603"
GD="SX=30.559 SY=2.746 SYAW=0.1187 GX=24.104 GY=1.976 GYAW=3.2603"
left() { echo "   [domain-87 processes left after this run: $(for p in $(pgrep -f 'python3|ros2|nav2|_server|collision|twist'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)]"; }
for p in BC D10 D20; do env $MID ./run_uturn_drag.sh F_U1_middle_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left; done
for p in BC D10 D20; do ./run_uturn_drag.sh F_P3_person_0.8m_standing_$p $D/sim_$p.yaml 4.0 0.0 3.2 9999 300; left; done
for p in BC D10 D20; do ./run_uturn_drag.sh F_S1_straight_$p $D/sim_$p.yaml 4.0 0.0 999 1 150; left; done
for p in BC D10 D20; do ./run_uturn_drag.sh F_P1_person_front_$p $D/sim_$p.yaml 4.0 0.0 2.94 9999 300; left; done
for p in BC D10 D20; do env $RS ./run_uturn_drag.sh F_U2_rightside_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left; done
for p in BC D10 D20; do env $GD ./run_uturn_drag.sh F_U4_glassdoors_$p $D/sim_$p.yaml 4.0 0.0 999 1 200; left; done
echo SUITE D DONE
