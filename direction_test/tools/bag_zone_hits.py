"""Offline: which scan points fell inside the safety zones (base_footprint frame), and where."""
import math, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import tf2_ros
B = sys.argv[1]
buf = tf2_ros.Buffer(cache_time=Duration(seconds=4000)); scans = []; odo = []
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
while r.has_next():
    t, data, ts = r.read_next()
    if t in ('/tf', '/tf_static'):
        for tr in deserialize_message(data, TFMessage).transforms: (buf.set_transform_static if t == '/tf_static' else buf.set_transform)(tr, 'bag')
    elif t == '/scan': scans.append(deserialize_message(data, LaserScan))
    elif t == '/odom': m = deserialize_message(data, Odometry); odo.append((ts * 1e-9, m.twist.twist.linear.x))
O = np.array(odo); T0 = None; rows = []
for s in scans:
    try: tf = buf.lookup_transform('base_footprint', s.header.frame_id, Time.from_msg(s.header.stamp)).transform
    except Exception: continue
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; rr = np.array(s.ranges)
    ok = np.isfinite(rr) & (rr >= s.range_min) & (rr <= s.range_max)
    x = tf.translation.x + rr[ok] * np.cos(yaw + a[ok]); y = tf.translation.y + rr[ok] * np.sin(yaw + a[ok])
    stop = (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40); slow = (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)
    t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9; T0 = T0 or t
    v = O[np.argmin(np.abs(O[:, 0] - t)), 1] if len(O) else 0
    rows.append((t - T0, v, stop.sum(), slow.sum(), x[slow], y[slow], rr[ok], a[ok]))
mv = [q for q in rows if abs(q[1]) > 0.02 or q[2] or q[3]]
print(f'{len(rows)} scans; scans with points in STOP zone: {sum(1 for q in rows if q[2] >= 4)}, in SLOW zone: {sum(1 for q in rows if q[3] >= 4)}')
X = np.concatenate([q[4] for q in rows if q[3]]) if any(q[3] for q in rows) else np.array([]); Y = np.concatenate([q[5] for q in rows if q[3]]) if any(q[3] for q in rows) else np.array([])
if len(X):
    print(f'points in the slow zone: {len(X)}; distance ahead of axle: median {np.median(X):.2f} m (10-90% {np.percentile(X,10):.2f}-{np.percentile(X,90):.2f}); sideways median {np.median(Y):+.2f} (10-90% {np.percentile(Y,10):+.2f}..{np.percentile(Y,90):+.2f})')
    h, e = np.histogram(X, bins=np.arange(0.15, 1.55, 0.1)); print('   distance histogram:', ' '.join(f'{e[i]:.2f}:{h[i]}' for i in range(len(h)) if h[i]))
# timeline around the drive
for q in rows[::4]:
    if abs(q[1]) > 0.02 or q[2] >= 4 or q[3] >= 4:
        print(f'  t={q[0]:6.1f} v={q[1]:+.2f}  stop-zone pts {q[2]:3d}  slow-zone pts {q[3]:3d}')
