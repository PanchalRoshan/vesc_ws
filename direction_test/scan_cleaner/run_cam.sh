#!/bin/bash
# SIMULATOR (isolated ROS_DOMAIN_ID=87, localhost only) - realistic camera + Nav2 OLD or NEW
# usage: run_cam.sh NAME old|new PERSON_ALONG PERSON_SIDE APPEAR_AT STAY_S TIMEOUT_S
# env: SX SY SYAW GX GY GYAW (start/goal), NEED CONFIRM MINCL (cleaner), FSCALE (flicker amount)
D=$(dirname "$(readlink -f "$0")"); G=~/vesc_ws/direction_test/g_draft
source ~/vesc_ws/install/setup.bash; export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=$D/out; mkdir -p $OUT; N=$1; MODE=$2
X0=${SX:-10.203}; Y0=${SY:-0.318}; YAW0=${SYAW:-0.1187}
export SIM_PARAMS=$D/sim_$MODE.yaml SIM_BT=~/vesc_ws/src/sabby_robby_hardware/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml
python3 $G/fake_base.py $OUT/$N.csv -0.03 > $OUT/${N}_base.log 2>&1 &
ros2 launch sabby_nav localization.launch.py mode:=static init_x:=$X0 init_y:=$Y0 init_yaw:=$YAW0 > $OUT/${N}_loc.log 2>&1 &
python3 $D/fake_cam.py $D/flicker_stats.json $3 $4 $5 $6 $OUT/${N}_person.csv ${FSCALE:-1.0} > $OUT/${N}_cam.log 2>&1 &
[ "$MODE" = new ] && python3 $D/scan_cleaner.py --ros-args -p confirm_frames:=${CONFIRM:-3} -p confirm_needed:=${NEED:-2} -p min_cluster:=${MINCL:-8} > $OUT/${N}_cleaner.log 2>&1 &
ros2 launch $G/nav_test2.launch.py > $OUT/${N}_nav.log 2>&1 &
R=$(python3 $G/goal.py $X0 $Y0 $YAW0 ${GX:-15.16} ${GY:-0.92} ${GYAW:-0.1187} $OUT/$N.csv ${7:-150} 2>&1 | grep -v ddsi | tail -1)
echo "$N [$MODE]: $R"
python3 $D/wave.py $OUT/$N.csv $X0 $Y0 $YAW0 ${GX:-15.16} ${GY:-0.92}
python3 $G/person_result.py $OUT/${N}_person.csv $OUT/$N.csv "$N" "" | tail -n +2
echo "   back-ups: $(grep -c 'Running backup' $OUT/${N}_nav.log), waits: $(grep -c 'Running wait' $OUT/${N}_nav.log), 'collision ahead': $(grep -c 'collision ahead' $OUT/${N}_nav.log), collision-monitor: $(grep -o -i 'Robot to [a-z]*' $OUT/${N}_nav.log | sort | uniq -c | tr '\n' ' ')"
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base.py|fake_cam.py|scan_cleaner|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
