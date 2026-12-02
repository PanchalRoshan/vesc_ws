#!/bin/bash
# TEST ONLY, isolated domain 88: does the loopback config work with 40 participants, and which interface is used?
# usage: net_test.sh [default|lo]
cd ~/vesc_ws/direction_test/net; source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=88 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; unset ROS_AUTOMATIC_DISCOVERY_RANGE
if [ "$1" = lo ]; then export CYCLONEDDS_URI="file://$PWD/cyclone_lo.xml,<CycloneDDS><Domain id=\"any\"><Tracing><Category>config</Category><OutputFile>$PWD/trace_lo.log</OutputFile></Tracing></Domain></CycloneDDS>"; fi
rm -f talker_*.log trace_lo.log
for i in $(seq 1 40); do python3 -c "
import rclpy, sys
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('t$i'); p = n.create_publisher(String, '/net_test', 10)
t = n.create_timer(0.5, lambda: p.publish(String(data='$i')))
rclpy.spin(n)" > talker_$i.log 2>&1 & done
sleep 12
python3 -c "
import rclpy, time
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('listener'); got = set()
n.create_subscription(String, '/net_test', lambda m: got.add(m.data), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < 8: rclpy.spin_once(n, timeout_sec=0.1)
print(f'listener heard {len(got)} of 40 talkers')" 2>&1 | grep -v ddsi
echo "talkers that failed to start: $(grep -l -i 'error\|failed' talker_*.log 2>/dev/null | wc -l)"; grep -h -i "participant index\|failed" talker_*.log 2>/dev/null | sort | uniq -c | head -3
for p in $(pgrep -f "rclpy.init"); do tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_DOMAIN_ID=88$' && kill $p; done
[ -f trace_lo.log ] && grep -i -E "interface|selected|AllowMulticast|MaxAutoParticipantIndex" trace_lo.log | head -8
