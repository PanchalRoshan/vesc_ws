#!/bin/bash
# usage: run_person.sh NAME LAUNCHFILE BLIND APPEAR_AT [STAY_S] [TIMEOUT_S]
D=$(dirname "$(readlink -f "$0")"); source ~/vesc_ws/install/setup.bash; export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; OUT=$D/out; N=$1
X0=${SX:-10.203}; Y0=${SY:-0.318}; YAW0=${SYAW:-0.1187}
python3 $D/fake_base.py $OUT/$N.csv -0.03 > $OUT/${N}_base.log 2>&1 &
ros2 launch sabby_nav localization.launch.py mode:=static init_x:=$X0 init_y:=$Y0 init_yaw:=$YAW0 > $OUT/${N}_loc.log 2>&1 &
python3 $D/fake_scan_person.py $3 4.0 0.0 $4 ${5:-10} $OUT/${N}_person.csv > $OUT/${N}_scan.log 2>&1 &
ros2 launch $2 > $OUT/${N}_nav.log 2>&1 &
R=$(python3 $D/goal.py $X0 $Y0 $YAW0 ${GX:-15.16} ${GY:-0.92} ${GYAW:-0.1187} $OUT/$N.csv ${6:-150} 2>&1 | grep -v ddsi | tail -1)
python3 $D/person_result.py $OUT/${N}_person.csv $OUT/$N.csv "$N" "$R"
echo "   collision monitor log: $(grep -c -i 'robot to stop\|stop' $OUT/${N}_nav.log) stop-related lines; $(grep -o -i 'Robot to [a-z]*' $OUT/${N}_nav.log | sort | uniq -c | tr '\n' ' ')"
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base.py|fake_scan_person|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
