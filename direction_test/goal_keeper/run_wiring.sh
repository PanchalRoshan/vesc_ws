#!/bin/bash
# SIM wiring test 2026-12-13: fake RViz goal -> goal_keeper -> bt_navigator (remapped) -> robot drives. usage: run_wiring.sh NAME SX SY SYAW GX GY GYAW DOM
M=~/vesc_ws/direction_test/nav_matrix; O=~/vesc_ws/direction_test/obst_draft; C=~/vesc_ws/direction_test/scan_cleaner; K=~/vesc_ws/direction_test/goal_keeper
N=$1; X0=$2; Y0=$3; YAW0=$4; DOM=$8; OUT=$K/out; mkdir -p $OUT
source ~/vesc_ws/install/setup.bash; export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export SIM_PARAMS=$M/params_V8_K5fwd_rot785_T200.yaml SIM_BT=$M/bt_V7_fwd_escape.xml REVB=-0.027
python3 $M/fake_base_real.py $OUT/$N.csv 0.006 > $OUT/${N}_base.log 2>&1 & P1=$!
ros2 launch sabby_nav localization.launch.py mode:=static init_x:=$X0 init_y:=$Y0 init_yaw:=$YAW0 > $OUT/${N}_loc.log 2>&1 & P2=$!
python3 $O/fake_cam_multi.py $C/flicker_stats.json $OUT/${N}_obst.csv 1.0 > $OUT/${N}_cam.log 2>&1 & P3=$!
python3 $C/scan_cleaner.py --ros-args -p confirm_frames:=3 -p confirm_needed:=2 -p min_cluster:=8 -p min_angle:=-0.3665 > $OUT/${N}_cleaner.log 2>&1 & P4=$!
ros2 launch $K/nav_test_gk.launch.py > $OUT/${N}_nav.log 2>&1 & P5=$!
python3 $K/send_rviz_goal.py $5 $6 $7 150 2>&1 | grep -v ddsi
grep -h -E "goal_keeper|goal \(" $OUT/${N}_nav.log | cut -c1-260 | tail -3
grep -h -E "Begin navigating" $OUT/${N}_nav.log | cut -c1-200 | tail -2
tail -1 $OUT/$N.csv | awk -F, -v x=$X0 -v y=$Y0 -v c=$YAW0 '{printf "final pose map (%.2f, %.2f)\n", x+$3*cos(c)-$4*sin(c), y+$3*sin(c)+$4*cos(c)}'
for sig in INT TERM KILL; do kill -$sig $P1 $P2 $P3 $P4 $P5 2>/dev/null; for p in $(pgrep -f "fake_base|fake_cam|scan_cleaner|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|goal_keeper|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=$DOM" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
