#!/bin/bash
# 2026-12-13 copy with fake_base_dead.py (wheel dead zone). SIMULATOR (domain 87) with fake_base_drag.py (turns like the real robot): realistic camera + cleaner (min_angle -21 deg) + Nav2 with the given params file.
# usage: run_uturn.sh NAME PARAMS_YAML PERSON_ALONG PERSON_SIDE APPEAR_AT STAY_S TIMEOUT_S   (env SX SY SYAW GX GY GYAW)
D=$(dirname "$(readlink -f "$0")"); G=~/vesc_ws/direction_test/g_draft; C=~/vesc_ws/direction_test/scan_cleaner
source ~/vesc_ws/install/setup.bash; export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=$D/out; mkdir -p $OUT; N=$1
X0=${SX:-10.203}; Y0=${SY:-0.318}; YAW0=${SYAW:-0.1187}; GXX=${GX:-15.16}; GYY=${GY:-0.92}; GYW=${GYAW:-0.1187}
export SIM_PARAMS=$2 SIM_BT=~/vesc_ws/src/sabby_robby_hardware/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
# 2026-11-29: first remove anything left over on domain 87 (v1 cleanup missed fake_base_drag.py -> 12 fake robots at once)
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base|fake_cam.py|scan_cleaner|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
python3 $D/fake_base_dead.py $OUT/$N.csv -0.03 > $OUT/${N}_base.log 2>&1 &
ros2 launch sabby_nav localization.launch.py mode:=static init_x:=$X0 init_y:=$Y0 init_yaw:=$YAW0 > $OUT/${N}_loc.log 2>&1 &
python3 $C/fake_cam.py $C/flicker_stats.json $3 $4 $5 $6 $OUT/${N}_person.csv 1.0 > $OUT/${N}_cam.log 2>&1 &
python3 $C/scan_cleaner.py --ros-args -p confirm_frames:=3 -p confirm_needed:=2 -p min_cluster:=8 -p min_angle:=-0.3665 > $OUT/${N}_cleaner.log 2>&1 &
ros2 launch $G/nav_test2.launch.py > $OUT/${N}_nav.log 2>&1 &
R=$(python3 $G/goal.py $X0 $Y0 $YAW0 $GXX $GYY $GYW $OUT/$N.csv ${7:-200} 2>&1 | grep -v ddsi | tail -1)
echo "$N [$(basename $2)]: $R"
python3 $D/uturn_metrics_drag.py $OUT/$N.csv $X0 $Y0 $YAW0 $GYW 2>&1 | grep -v Warning
[ "$6" != "1" ] && python3 $G/true_gap.py $OUT/$N.csv $OUT/${N}_person.csv 2>&1 | tail -1
echo "   back-ups: $(grep -c 'Running backup' $OUT/${N}_nav.log), waits: $(grep -c 'Running wait' $OUT/${N}_nav.log), collision-monitor: $(grep -o -i 'Robot to [a-z]*' $OUT/${N}_nav.log | sort | uniq -c | tr '\n' ' ')"
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base|goal.py|fake_cam.py|scan_cleaner|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
