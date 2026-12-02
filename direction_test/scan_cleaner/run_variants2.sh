#!/bin/bash
cd ~/vesc_ws/direction_test/scan_cleaner; source ~/vesc_ws/install/setup.bash
B=~/vesc_ws/direction_test/bags/20261126_215315_it2_run0
for v in "1 2 0 0.0" "2 3 0 0.0" "1 2 8 0.0" "2 3 8 0.0" "2 3 12 0.0"; do set -- $v
  echo "=================== NEED=$1 of $2, MINCL=$3, RT_MIN=$4"
  NEED=$1 CONFIRM=$2 MINCL=$3 RT_MIN_NEW=$4 python3 eval_bag.py $B 2>&1 | grep -v -E "ddsi|RTPS|RuntimeWarning|astype" | grep -E "settings|wall points|STANDING|max over|standing|driving"
done
echo VARIANTS2 DONE
