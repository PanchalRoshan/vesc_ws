#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); cd $D
./run_installed.sh I1_straight_empty new 4.0 0.0 999 1 150
./run_installed.sh I2_person_15s new 4.0 0.0 2.94 15 200
./run_installed.sh I3_person_stays new 4.0 0.0 2.94 9999 300
for n in I2_person_15s I3_person_stays; do echo "== $n"; python3 ~/vesc_ws/direction_test/g_draft/true_gap.py out/$n.csv out/${n}_person.csv 2>&1 | tail -1; done
echo "cleaner start lines: $(grep -h 'seen in 2 of last 3' out/I*_nav.log | wc -l)"; grep -h "last 30 s" out/I*_nav.log | head -3
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo INSTALLED SUITE DONE
