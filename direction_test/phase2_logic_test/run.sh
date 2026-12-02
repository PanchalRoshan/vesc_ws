#!/bin/bash
# usage: run.sh LABEL NODE [extra --ros-args -p ...]
D=$(dirname "$(readlink -f "$0")"); source ~/vesc_ws/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
L=$1; NODE=$2; shift 2
ros2 run ros2_vesc_drv $NODE --ros-args -p dd_max:=0.05 -p max_wheel_speed:=6.9 "$@" > $D/${L}_node.log 2>&1 &
python3 $D/harness.py "$L" 2>&1 | grep -v ddsi
for sig in INT KILL; do for p in $(pgrep -f "$NODE|logic_harness|harness.py"); do [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 1; done
grep -i -E "warn|error|stale|active" $D/${L}_node.log | sed 's/^/   node log: /' | cut -c1-160 | head -6
