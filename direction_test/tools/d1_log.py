"""LISTEN-ONLY distance recorder: per-wheel rolled distance (radii as in odometry_estimation_node.h) + /odom.
usage: d1_log.py SECONDS"""
import math, sys, time, rclpy
from nav_msgs.msg import Odometry
from vesc_msgs.msg import VescStateStamped
SECS = float(sys.argv[1]); RAD = {'left': 0.13853, 'right': 0.14848}   # D2 values (2026-11-21)
rclpy.init(); n = rclpy.create_node('claude_listen_d1')
d = {'left': 0.0, 'right': 0.0}; last = {'left': None, 'right': None}; o = {'p0': None, 'p': None, 'path': 0.0, 'yaw0': None, 'yaw': 0.0}
def on_w(side, m):
    now = time.monotonic()
    if last[side] is not None: d[side] += m.state.speed / 4.0 / 9.6115 / 60.0 * 2 * math.pi * RAD[side] * (now - last[side])
    last[side] = now
def on_o(m):
    p = m.pose.pose.position; q = m.pose.pose.orientation; yaw = 2 * math.atan2(q.z, q.w)
    if o['p0'] is None: o['p0'] = (p.x, p.y); o['yaw0'] = yaw
    if o['p'] is not None: o['path'] += math.hypot(p.x - o['p'][0], p.y - o['p'][1])
    o['p'] = (p.x, p.y); o['yaw'] = yaw
for s in ('left', 'right'): n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: on_w(s, m), 50)
n.create_subscription(Odometry, '/odom', on_o, 10)
print(' time | LEFT wheel  RIGHT wheel | /odom path  straight  turned', flush=True)
t0 = time.monotonic(); nxt = t0 + 1
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        nxt += 1.0
        st = math.hypot(o['p'][0] - o['p0'][0], o['p'][1] - o['p0'][1]) if o['p'] else 0.0
        tu = math.degrees(math.atan2(math.sin(o['yaw'] - o['yaw0']), math.cos(o['yaw'] - o['yaw0']))) if o['p'] else 0.0
        ok = '' if (last['left'] and last['right']) else '   (no wheel data yet)'
        print(f'{time.monotonic() - t0:5.0f} | {d["left"]:7.3f} m   {d["right"]:7.3f} m | {o["path"]:7.3f} m  {st:7.3f} m  {tu:+6.1f} deg{ok}', flush=True)
