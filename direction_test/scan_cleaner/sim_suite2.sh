#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); cd $D; export NEED=2 CONFIRM=3 MINCL=8
./run_cam.sh S1b_straight_new new 4.0 0.0 999 1 150
./run_cam.sh S1c_straight_new new 4.0 0.0 999 1 150
FSCALE=2.0 ./run_cam.sh S1d_straight_new_2xflicker new 4.0 0.0 999 1 150
FSCALE=0.0 ./run_cam.sh S1e_straight_old_NOflicker old 4.0 0.0 999 1 150
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo SIM SUITE2 DONE
