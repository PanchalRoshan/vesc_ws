"""2026-12-13 ROBOT TEST (moves the robot! only with the student at the e-stop, Nav2 active, NO goal running).
Uses Nav2's own BackUp / DriveOnHeading behaviours (same path as the recoveries: behavior_server -> smoother -> collision monitor
-> twist_to_duty), so the result is exactly what a recovery does. Measures heading change per metre from /odom (wheel odometry).
usage: python3 drift_test.py LOGFILE  STEP [STEP ...]   STEP = back:DIST:SPEED or fwd:DIST:SPEED   e.g. back:0.6:0.09 fwd:0.6:0.10"""
import math, sys, time, rclpy
from rclpy.action import ActionClient
from nav_msgs.msg import Odometry
from nav2_msgs.action import BackUp, DriveOnHeading
from builtin_interfaces.msg import Duration

rclpy.init(); n = rclpy.create_node('claude_drift_test')
st = {}
def cb(m):
    q = m.pose.pose.orientation
    st['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    st['x'], st['y'] = m.pose.pose.position.x, m.pose.pose.position.y
n.create_subscription(Odometry, '/odom', cb, 20)
cli = {'back': ActionClient(n, BackUp, 'backup'), 'fwd': ActionClient(n, DriveOnHeading, 'drive_on_heading')}
log = open(sys.argv[1], 'a', buffering=1)
def spin_for(s):
    end = time.time() + s
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
spin_for(1.0)
for k, c in cli.items():
    if not c.wait_for_server(timeout_sec=5): print('no action server', k); sys.exit(1)
for step in sys.argv[2:]:
    kind, dist, speed = step.split(':'); dist, speed = float(dist), float(speed)
    g = (BackUp if kind == 'back' else DriveOnHeading).Goal()
    g.target.x = dist; g.speed = speed; g.time_allowance = Duration(sec=int(dist / speed * 2 + 5))
    spin_for(1.5)                                   # let the robot settle
    y0, x0, yy0 = st['yaw'], st['x'], st['y']
    fut = cli[kind].send_goal_async(g)
    while not fut.done(): rclpy.spin_once(n, timeout_sec=0.05)
    h = fut.result()
    if not h.accepted: print(step, 'REJECTED'); continue
    rf = h.get_result_async()
    while not rf.done(): rclpy.spin_once(n, timeout_sec=0.05)
    spin_for(1.0)
    d = math.hypot(st['x'] - x0, st['y'] - yy0)
    dth = math.degrees(math.atan2(math.sin(st['yaw'] - y0), math.cos(st['yaw'] - y0)))
    line = (f'{time.strftime("%H:%M:%S")} {step:16s} status {rf.result().status} | odom distance {d:.3f} m | heading change {dth:+.2f} deg'
            f' -> {dth / d if d > 0.02 else float("nan"):+.1f} deg/m  ({"clockwise" if dth < 0 else "counter-clockwise"})')
    print(line); log.write(line + '\n')
