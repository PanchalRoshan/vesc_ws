"""LISTEN-ONLY, per second: safety-zone points (raw /scan and cleaned /scan_costmap) and Nav2 local-map marks
in the driving lane.  usage: positive_watch2.py SECONDS"""
import math, sys, time, datetime, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('claude_listen_positive2'); buf = Buffer(); TransformListener(buf, n)
Q = {'/scan': [], '/scan_costmap': []}; st = {'l': None}; TF = {}
for t in Q: n.create_subscription(LaserScan, t, lambda m, t=t: Q[t].append(m), qos_profile_sensor_data)
n.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: st.__setitem__('l', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
def zones(s):
    if s.header.frame_id not in TF:
        try: TF[s.header.frame_id] = buf.lookup_transform('base_footprint', s.header.frame_id, rclpy.time.Time(), Duration(seconds=0.2)).transform
        except Exception: return None
    tf = TF[s.header.frame_id]; yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; r = np.array(s.ranges, float); ok = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
    x = tf.translation.x + r * np.cos(yaw + a); y = tf.translation.y + r * np.sin(yaw + a)
    return int((ok & (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40)).sum()), int((ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)).sum())
def lane():
    m = st['l']
    if m is None: return None
    try:
        tf = buf.lookup_transform(m.header.frame_id, 'base_footprint', rclpy.time.Time(), Duration(seconds=0.1)).transform
    except Exception: return None
    C = np.array(m.data, np.int16).reshape(m.info.height, m.info.width); q = tf.rotation; yw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    F, L = np.meshgrid(np.arange(0.36, 2.16, 0.05), np.arange(-0.6, 0.61, 0.05))
    X = tf.translation.x + F * math.cos(yw) - L * math.sin(yw); Y = tf.translation.y + F * math.sin(yw) + L * math.cos(yw)
    c = ((X - m.info.origin.position.x) / m.info.resolution).astype(int); r = ((Y - m.info.origin.position.y) / m.info.resolution).astype(int)
    ok = (c >= 0) & (c < m.info.width) & (r >= 0) & (r < m.info.height); return int((C[r[ok], c[ok]] == 100).sum())
print('time      RAW stop/slow (trig 30/40)   CLEAN stop/slow   Nav2 local-map marks in lane', flush=True)
t0 = time.monotonic(); nxt = t0 + 1
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.02)
    if time.monotonic() < nxt: continue
    nxt += 1; out = {}
    for t in Q:
        zz = [z for z in (zones(s) for s in Q[t]) if z]; Q[t] = []
        out[t] = (max(z[0] for z in zz), max(z[1] for z in zz)) if zz else (0, 0)
    rs, rl = out['/scan']; cs, cl = out['/scan_costmap']; ln = lane()
    print(f'{datetime.datetime.now():%H:%M:%S}  {rs:4d} {"STOP" if rs >= 30 else "  - "} {rl:4d} {"SLOW" if rl >= 40 else "  - "}        '
          f'{cs:4d} {"STOP" if cs >= 30 else "  - "} {cl:4d} {"SLOW" if cl >= 40 else "  - "}   {"-" if ln is None else ln:>5}', flush=True)
