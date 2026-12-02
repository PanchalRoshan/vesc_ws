"""LISTEN-ONLY: every 0.5 s, the closest thing straight ahead for the camera (/scan_raw, +-10 deg) and the radar (+-20 deg)."""
import math, sys, time, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
rclpy.init(); n = rclpy.create_node('claude_listen_near'); st = {}
def on_scan(m):
    a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; r = np.array(m.ranges)
    ok = (np.abs(a) < math.radians(10)) & np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
    st['cam'] = (time.monotonic(), r[ok].min() if ok.any() else None, int(ok.sum()))
def on_radar(m):
    P = [p for p in point_cloud2.read_points(m, field_names=['x', 'y', 'vrad', 'amplitude'], skip_nans=True)]
    near = [(math.hypot(x, y), math.degrees(math.atan2(y, x)), amp) for x, y, vr, amp in P if abs(math.degrees(math.atan2(y, x))) < 20]
    st['radar'] = (time.monotonic(), min(near) if near else None, len(P))
n.create_subscription(LaserScan, '/scan_raw', on_scan, qos_profile_sensor_data)
n.create_subscription(PointCloud2, '/cloud_radar_rawtarget', on_radar, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
print(' t[s] | CAMERA closest ahead (+-10 deg)  dots | RADAR closest ahead (+-20 deg): range  angle  strength | radar targets', flush=True)
t0 = time.monotonic(); nxt = t0 + 0.5
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        nxt += 0.5; c = st.get('cam'); r = st.get('radar')
        cs = f'{c[1]:5.2f} m {c[2]:5d}' if c and c[1] is not None else '   none     '
        rs = f'{r[1][0]:5.2f} m {r[1][1]:+4.0f}  {r[1][2]:5.1f}' if r and r[1] else '   none           '
        print(f'{time.monotonic() - t0:5.1f} | {cs:>30s} | {rs:>40s} | {r[2] if r else 0}', flush=True)
