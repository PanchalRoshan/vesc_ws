# usage: run.sh NAME CLICK_X CLICK_Y CLICK_YAW   (truth starts at x=12.0 on the corridor centre line)
D=$(cd "$(dirname "$0")" && pwd); N=$1
stop87() { for sig in INT TERM KILL; do for p in $(pgrep -f "amcl|map_server|lifecycle_manager|fake_world|evaluate.py|localization_test"); do [ "$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep ROS_DOMAIN_ID)" = "ROS_DOMAIN_ID=87" ] && kill -$sig $p 2>/dev/null; done; sleep 2; done; }
ros2 launch $D/localization_test.launch.py mode:=amcl > $D/$N.launch.log 2>&1 &
sleep 1
python3 $D/fake_world.py 12.0 0.5346 0.1187 0.2 12 60 -6 1.05 > $D/$N.world.log 2>&1 &
python3 $D/evaluate.py $2 $3 $4 70
stop87
