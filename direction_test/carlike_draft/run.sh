# usage: run.sh NAME X Y YAW TIMEOUT
D=$(dirname "$0"); N=$1
setsid python3 $D/fake_base.py $D/$N.csv > $D/${N}_base.log 2>&1 & B=$!
setsid ros2 launch $D/sim.launch.py > $D/${N}_nav.log 2>&1 & L=$!
python3 $D/goal.py $2 $3 $4 $D/$N.csv $5
kill -INT -- -$L 2>/dev/null; kill -INT -- -$B 2>/dev/null; sleep 4
kill -TERM -- -$L 2>/dev/null; sleep 1
