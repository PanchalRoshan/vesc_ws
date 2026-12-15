#!/bin/bash
# 2026-12-14 COPY run_sim_s.sh: STRAIGHTENED map (straight_map/), fake_cam_multi_s.py, obst_metrics_s.py
# 2026-12-14 SIM copy of run_sim.sh: env SIM_SHADOW=1 -> scan_shadow.py (SHADOW_DEPTH), env TURNF -> fake base turn factor (default 0.75)
# 2026-12-13 nav_matrix: DOM=domain (parallel runs), fake_base_real.py (measured reverse drift). Was: copy with fake_base_dead.py (wheel dead zone). SIMULATOR (domain 87) with fake_base_drag.py (turns like the real robot): realistic camera + cleaner (min_angle -21 deg) + Nav2 with the given params file.
# usage: run_obst.sh NAME PARAMS_YAML TIMEOUT_S   (env SX SY SYAW GX GY GYAW OBST="along,side,size,appear_at;..." SIM_BT)
D=~/vesc_ws/direction_test/uturn_draft; O=~/vesc_ws/direction_test/obst_draft; M=~/vesc_ws/direction_test/nav_matrix; DOM=${DOM:-87}; G=~/vesc_ws/direction_test/g_draft; C=~/vesc_ws/direction_test/scan_cleaner
source ~/vesc_ws/install/setup.bash; export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
OUT=${OUTD:-$M/out}; mkdir -p $OUT; N=$1
X0=${SX:-10.203}; Y0=${SY:-0.318}; YAW0=${SYAW:-0.1187}; GXX=${GX:-15.16}; GYY=${GY:-0.92}; GYW=${GYAW:-0.1187}
export SIM_PARAMS=$2 SIM_BT=${SIM_BT:-~/vesc_ws/src/sabby_robby_hardware/sabby_nav/behavior_trees/navigate_to_pose_no_spin.xml}
# 2026-11-29: first remove anything left over on domain 87 (v1 cleanup missed fake_base_drag.py -> 12 fake robots at once)
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base|fake_cam|scan_cleaner|scan_shadow|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=$DOM" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
python3 $M/fake_base_real_F.py $OUT/$N.csv ${DRIFT:-0.006} > $OUT/${N}_base.log 2>&1 &
ros2 launch sabby_nav localization.launch.py mode:=static map:=/home/roshan/vesc_ws/direction_test/straight_map/my_nav_map_corridor_straight.yaml init_x:=$X0 init_y:=$Y0 init_yaw:=$YAW0 > $OUT/${N}_loc.log 2>&1 &
python3 $M/fake_cam_multi_s.py $C/flicker_stats.json $OUT/${N}_obst.csv 1.0 > $OUT/${N}_cam.log 2>&1 &
python3 $C/scan_cleaner.py --ros-args -p confirm_frames:=3 -p confirm_needed:=2 -p min_cluster:=8 -p min_angle:=-0.3665 > $OUT/${N}_cleaner.log 2>&1 &
[ "${SIM_SHADOW:-0}" = 1 ] && python3 $M/scan_shadow.py --ros-args -p depth:=${SHADOW_DEPTH:-0.30} > $OUT/${N}_shadow.log 2>&1 &
ros2 launch $G/nav_test2.launch.py > $OUT/${N}_nav.log 2>&1 &
R=$(python3 $G/goal.py $X0 $Y0 $YAW0 $GXX $GYY $GYW $OUT/$N.csv ${3:-200} 2>&1 | grep -v ddsi | tail -1)
echo "$N [$(basename $2)]: $R"
python3 $M/obst_metrics_s.py $OUT/$N.csv $OUT/${N}_nav.log 2>&1 | grep -v Warning
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base|goal.py|fake_cam|scan_cleaner|scan_shadow|ros2 launch|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|twist_to_duty|static_transform_publisher|collision_monitor|ros2cli.daemon"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=$DOM" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
