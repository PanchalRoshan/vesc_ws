#!/bin/bash
# usage: run_one.sh DOMAIN NAME PARAMS BT SEED GX GY GYAW TIMEOUT   (start pose fixed: along 1.0 m, centre, facing along)
D=$(dirname "$(readlink -f "$0")"); source ~/vesc_ws/install/setup.bash
export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SIM_PARAMS=$D/$3 SIM_BT=$D/$4
N=$2; X0=10.203; Y0=0.318; YAW0=0.1187; OUT=$D/out; mkdir -p $OUT
python3 $D/fake_base.py $OUT/$N.csv -0.03 > $OUT/${N}_base.log 2>&1 &
python3 $D/fake_loc.py $X0 $Y0 $YAW0 ${NOISE_SIG:-0.07} ${NOISE_YAW:-1.5} $5 > $OUT/${N}_loc.log 2>&1 &
ros2 launch $D/sim.launch.py > $OUT/${N}_nav.log 2>&1 &
R=$(python3 $D/goal.py $X0 $Y0 $YAW0 $6 $7 $8 $OUT/$N.csv $9 2>&1 | grep -v ddsi | tail -1)
echo "$N: $R"
for sig in INT TERM KILL; do for p in $(pgrep -f "fake_base.py|fake_loc.py|sim.launch.py|map_server|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager"); do
  [ "$(tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep '^ROS_DOMAIN_ID=')" = "ROS_DOMAIN_ID=$1" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done
