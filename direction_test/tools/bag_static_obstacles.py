"""Offline: which scan dots are FIXED objects (seen in many separate moments) vs moving/one-off. usage: BAG OUT.png A0 A1"""
import math, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
import tf2_ros
B, OUT, A0, A1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
C = 0.1187; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
buf = tf2_ros.Buffer(cache_time=Duration(seconds=4000)); scans = []
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
while r.has_next():
    t, data, ts = r.read_next()
    if t in ('/tf', '/tf_static'):
        for tr in deserialize_message(data, TFMessage).transforms: (buf.set_transform_static if t == '/tf_static' else buf.set_transform)(tr, 'bag')
    elif t == '/scan': scans.append(deserialize_message(data, LaserScan))
RES = 0.10; cells = {}; path = []
for k, s in enumerate(scans):
    st = Time.from_msg(s.header.stamp)
    try:
        tc = buf.lookup_transform('map', s.header.frame_id, st).transform; tb = buf.lookup_transform('map', 'base_footprint', st).transform
    except Exception: continue
    d = np.array([tb.translation.x, tb.translation.y]) - END; path.append((d @ u, d @ v))
    yaw = 2 * math.atan2(tc.rotation.z, tc.rotation.w); win = int(st.nanoseconds * 1e-9 // 5)     # 5-second windows
    for i in range(0, len(s.ranges), 4):
        rr = s.ranges[i]
        if not (math.isfinite(rr) and s.range_min <= rr <= 3.0): continue        # only up to 3 m (more reliable)
        ang = s.angle_min + i * s.angle_increment
        p = np.array([tc.translation.x + rr * math.cos(yaw + ang), tc.translation.y + rr * math.sin(yaw + ang)]) - END
        key = (int(np.floor(p @ u / RES)), int(np.floor(p @ v / RES)))
        cells.setdefault(key, set()).add(win)
fixed = np.array([(a * RES + RES / 2, b * RES + RES / 2) for (a, b), w in cells.items() if len(w) >= 4])
once = np.array([(a * RES + RES / 2, b * RES + RES / 2) for (a, b), w in cells.items() if len(w) <= 1])
inside = fixed[(fixed[:, 1] > -1.4) & (fixed[:, 1] < 1.4) & (fixed[:, 0] > A0) & (fixed[:, 0] < A1)]
print(f'fixed cells (seen in >= 4 separate 5-s moments): {len(fixed)}; one-off cells: {len(once)}')
if len(inside):
    for side_name, m in (('RIGHT half', inside[:, 1] < 0), ('LEFT half', inside[:, 1] >= 0)):
        X = inside[m]
        if not len(X): continue
        xs = np.sort(X[:, 0]); groups = np.split(xs, np.where(np.diff(xs) > 0.35)[0] + 1)
        for g in groups:
            if len(g) < 3: continue
            G = X[(X[:, 0] >= g[0]) & (X[:, 0] <= g[-1])]
            edge = G[:, 1].max() if side_name == 'RIGHT half' else G[:, 1].min()
            print(f'  FIXED object {side_name}: from {g[0]-0.05:.1f} to {g[-1]+0.05:.1f} m along, reaches side {edge:+.2f} (=> {abs(edge) and (1.5 - abs(edge)):.2f} m into the corridor), {len(G)} cells')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P = np.array(path); fig, ax = plt.subplots(figsize=(14, 4.6))
ax.axhline(1.5, color='k', lw=3); ax.axhline(-1.5, color='k', lw=3)
if len(once): ax.plot(once[:, 0], once[:, 1], 's', ms=1.5, color='0.8', label='seen once (moving / noise)')
ax.plot(fixed[:, 0], fixed[:, 1], 's', ms=3, color='#D85A30', label='FIXED (seen again and again)')
ax.plot(P[:, 0], P[:, 1], '-', lw=1, color='#378ADD', label='robot path')
ax.set_xlim(A0, A1); ax.set_ylim(-2, 2); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_xlabel('distance from the start end wall [m]'); ax.set_ylabel('left of centre [m]'); ax.legend(loc='upper left', fontsize=8)
ax.set_title('Fixed objects the camera saw in the corridor (orange) vs map walls (black)'); plt.tight_layout(); plt.savefig(OUT, dpi=90); print('picture:', OUT)
