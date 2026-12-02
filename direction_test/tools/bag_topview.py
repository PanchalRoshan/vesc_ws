"""Offline: camera scan + robot path from a bag, drawn on the clean map (corridor coordinates).
usage: bag_topview.py BAG OUT.png ALONG_MIN ALONG_MAX"""
import math, os, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import tf2_ros
B, OUT, A0, A1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
C = 0.1187; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
buf = tf2_ros.Buffer(cache_time=Duration(seconds=4000))
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
scans, cmds = [], []
while r.has_next():
    t, data, ts = r.read_next()
    if t in ('/tf', '/tf_static'):
        for tr in deserialize_message(data, TFMessage).transforms:
            (buf.set_transform_static if t == '/tf_static' else buf.set_transform)(tr, 'bag')
    elif t == '/scan': scans.append(deserialize_message(data, LaserScan))
    elif t == '/cmd_vel_nav': m = deserialize_message(data, Twist); cmds.append((ts * 1e-9, m.linear.x))
def corr(p): d = np.asarray(p) - END; return d @ u, d @ v
path, pts = [], []
for k, s in enumerate(scans):
    st = Time.from_msg(s.header.stamp)
    try:
        tb = buf.lookup_transform('map', 'base_footprint', st).transform
        tc = buf.lookup_transform('map', s.header.frame_id, st).transform
    except Exception: continue
    a, sd = corr((tb.translation.x, tb.translation.y)); yb = 2 * math.atan2(tb.rotation.z, tb.rotation.w)
    path.append((st.nanoseconds * 1e-9, a, sd, math.degrees(yb - C)))
    if k % 2: continue
    yaw = 2 * math.atan2(tc.rotation.z, tc.rotation.w)
    for i in range(0, len(s.ranges), 6):
        rr = s.ranges[i]
        if math.isfinite(rr) and s.range_min <= rr <= s.range_max:
            ang = s.angle_min + i * s.angle_increment
            pts.append(corr((tc.translation.x + rr * math.cos(yaw + ang), tc.translation.y + rr * math.sin(yaw + ang))))
P = np.array(pts); W = np.array(path)
print(f'{len(scans)} scans, {len(W)} with a map pose, {len(P)} dots')
sel = (P[:, 0] > A0) & (P[:, 0] < A1)
inner = sel & (P[:, 1] < -0.55) & (P[:, 1] > -1.40)          # dots inside the corridor on the RIGHT (not on the right wall)
if inner.sum():
    h, edges = np.histogram(P[inner, 0], bins=np.arange(A0, A1 + 0.25, 0.25))
    busy = edges[:-1][h > max(15, 0.2 * h.max())]
    print(f'dots INSIDE the corridor on the right (side -1.40..-0.55): {inner.sum()}; dense from along {busy.min():.2f} to {busy.max() + 0.25:.2f} m' if len(busy) else 'no dense block')
    if len(busy):
        blk = inner & (P[:, 0] >= busy.min()) & (P[:, 0] <= busy.max() + 0.25)
        print(f'   its face at side {np.median(P[blk, 1]):+.2f} m (right wall at -1.50) => sticks out about {np.median(P[blk, 1]) + 1.5:.2f} m into the corridor')
left = sel & (P[:, 1] > 1.2) & (P[:, 1] < 1.9); right = sel & (P[:, 1] < -1.2) & (P[:, 1] > -1.9)
print(f'left wall dots median side {np.median(P[left, 1]):+.2f} (map +1.50); right wall dots median side {np.median(P[right, 1]):+.2f} (map -1.50)')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(14, 4.6))
ax.axhline(1.5, color='k', lw=3); ax.axhline(-1.5, color='k', lw=3)
ax.plot(P[sel, 0], P[sel, 1], '.', ms=1, color='0.55', alpha=0.5, label='camera dots (all drives)')
ws = (W[:, 1] > A0) & (W[:, 1] < A1)
sc = ax.scatter(W[ws, 1], W[ws, 2], c=W[ws, 0] - W[0, 0], s=4, cmap='viridis', label='robot path (colour = time)')
plt.colorbar(sc, label='time [s]', pad=0.01)
ax.set_xlim(A0, A1); ax.set_ylim(-2.0, 2.0); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_xlabel('distance from the start end wall [m]'); ax.set_ylabel('left of centre [m]')
ax.set_title('Map walls (black) vs what the camera saw (grey) and where the robot drove')
ax.legend(loc='upper left', fontsize=8); plt.tight_layout(); plt.savefig(OUT, dpi=90); print('picture:', OUT)
