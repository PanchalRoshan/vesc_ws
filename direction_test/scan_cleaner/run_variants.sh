#!/bin/bash
# offline replay of the 26-Nov bag with several cleaner settings (listen-free, no robot needed)
cd ~/vesc_ws/direction_test/scan_cleaner; source ~/vesc_ws/install/setup.bash
B=~/vesc_ws/direction_test/bags/20261126_215315_it2_run0
for v in "2 1.0" "2 0.7" "3 0.7"; do set -- $v
  echo "=================== CONFIRM=$1 RT_MIN_NEW=$2"
  CONFIRM=$1 RT_MIN_NEW=$2 python3 eval_bag.py $B 2>&1 | grep -v -E "ddsi|RTPS|RuntimeWarning|astype" | grep -E "settings|wall points|STANDING|max over|standing|driving|dropped"
done
echo VARIANTS DONE
