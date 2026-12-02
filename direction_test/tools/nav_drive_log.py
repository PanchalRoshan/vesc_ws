"""LISTEN-ONLY recorder for a Nav2 drive: goal, plan, commands at each stage, odometry speed, pose in the corridor.
usage: nav_drive_log.py SECONDS"""
import math, sys, time, numpy as np, rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
SECS = float(sys.argv[1])
C = math.radians(6.8); u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
rclpy.init(); n = rclpy.create_node('claude_listen_navdrive'); buf = Buffer(); TransformListener(buf, n)
st = {'nav': None, 'phys': None, 'duty': None, 'odom': None, 'plan': None, 'goal': None, 'tn': 0, 'tp': 0, 'td': 0}
def tw(m): return m.twist if isinstance(m, TwistStamped) else m
def mk(key):
    def cb(m): st[key] = (time.monotonic(), tw(m))
    return cb
for key, topic in (('nav', '/cmd_vel_nav'), ('phys', '/cmd_vel_phys'), ('duty', '/cmd_vel')):
    n.create_subscription(Twist, topic, mk(key), 10)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m.twist.twist), 10)
n.create_subscription(Path, '/plan', lambda m: st.__setitem__('plan', m), 10)
n.create_subscription(PoseStamped, '/goal_pose', lambda m: (st.__setitem__('goal', m), print(f'### GOAL received: x={m.pose.position.x:.2f} y={m.pose.position.y:.2f}', flush=True)), 10)
def corr(x, y):
    d = np.array([x, y]) - END; return d @ u, d @ v
def f(k):
    s = st[k]
    if s is None or time.monotonic() - s[0] > 0.6: return '   -    -  '
    return f'{s[1].linear.x:+.3f} {s[1].angular.z:+.2f}'
print(' t[s] | along  side  head | Nav2 v   w  | smooth v  w | duty x   z  | odom v   w  | plan', flush=True)
t0 = time.monotonic(); nxt = t0 + 0.5
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        nxt += 0.5
        try:
            tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.05)).transform
            a, s = corr(tf.translation.x, tf.translation.y); yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
            pose = f'{a:5.2f} {s:+5.2f} {math.degrees(math.atan2(math.sin(yaw - C), math.cos(yaw - C))):+5.1f}'
        except Exception: pose = '   (no tf)      '
        o = st['odom']; od = f'{o.linear.x:+.3f} {o.angular.z:+.2f}' if o else '   -    -  '
        p = st['plan']; pl = '-'
        if p is not None and p.poses:
            L = sum(math.hypot(p.poses[i+1].pose.position.x - p.poses[i].pose.position.x, p.poses[i+1].pose.position.y - p.poses[i].pose.position.y) for i in range(len(p.poses) - 1))
            pl = f'{L:4.2f} m left'
        print(f'{time.monotonic() - t0:5.1f} | {pose} | {f("nav")} | {f("phys")} | {f("duty")} | {od} | {pl}', flush=True)
