#!/bin/bash
# old vs new, realistic camera, isolated simulator (domain 87)
D=$(dirname "$(readlink -f "$0")"); cd $D
export NEED=2 CONFIRM=3 MINCL=8
for m in old new; do
  ./run_cam.sh S1_straight_empty_$m $m 4.0 0.0 999 1 150
  ./run_cam.sh S2_person_stays_$m   $m 4.0 0.0 2.94 9999 300
  ./run_cam.sh S3_person_15s_$m     $m 4.0 0.0 2.94 15 200
done
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo SIM SUITE DONE
