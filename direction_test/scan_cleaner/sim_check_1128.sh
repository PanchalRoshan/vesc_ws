#!/bin/bash
D=$(dirname "$(readlink -f "$0")"); cd $D
./run_installed.sh J1_straight new 4.0 0.0 999 1 150
./run_installed.sh J2_person_stays new 4.0 0.0 2.94 9999 300
python3 ~/vesc_ws/direction_test/g_draft/true_gap.py out/J2_person_stays.csv out/J2_person_stays_person.csv 2>&1 | tail -1
echo "twist_to_duty start line: $(grep -h 'min_moving_speed' out/J1_straight_nav.log | head -1 | cut -c1-220)"
echo "back-up speeds commanded (fake base log, reversing samples):"; awk -F, '$2 < -0.001 {print $2}' out/J2_person_stays.csv | sort | uniq -c | sort -rn | head -4
echo "domain-87 leftovers: $(for p in $(pgrep -f 'ros2|nav2|fake_|twist_to_duty|collision|scan_cleaner'); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=87$' && echo $p; done | wc -l)"
echo CHECK DONE
