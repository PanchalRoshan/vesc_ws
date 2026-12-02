"""LISTEN-ONLY standstill check: scan points inside the collision-monitor zones (base_footprint frame) + full-FOV near points.
usage: zone_check_live.py SECONDS"""
import math, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('claude_listen_zones'); buf = Buffer(); TransformListener(buf, n); S = {'scan': [], 'raw': []}
n.create_subscription(LaserScan, '/scan', lambda m: S['scan'].append(m), qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan_raw', lambda m: S['raw'].append(m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.02)
def pts(s, tf):
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; r = np.array(s.ranges)
    ok = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
    return tf.translation.x + r[ok] * np.cos(yaw + a[ok]), tf.translation.y + r[ok] * np.sin(yaw + a[ok]), np.degrees(a[ok]), r[ok]
tf = buf.lookup_transform('base_footprint', S['scan'][0].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
stop_n, slow_n, trig_stop, trig_slow, where = [], [], 0, 0, []
for s in S['scan']:
    x, y, a, r = pts(s, tf)
    st = (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40); sl = (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)
    stop_n.append(st.sum()); slow_n.append(sl.sum()); trig_stop += st.sum() >= 4; trig_slow += sl.sum() >= 4
    where += list(zip(x[sl], y[sl], a[sl]))
print(f'/scan (what the safety monitor uses): {len(S["scan"])} scans in {sys.argv[1]} s ({len(S["scan"])/float(sys.argv[1]):.1f}/s)')
print(f'  STOP zone: scans that would trigger (>= 4 points): {trig_stop}  | max points in one scan {max(stop_n)}')
print(f'  SLOW zone: scans that would trigger (>= 4 points): {trig_slow}  | max points in one scan {max(slow_n)}')
if where:
    W = np.array(where); print(f'  zone points at: ahead {np.percentile(W[:,0],10):.2f}-{np.percentile(W[:,0],90):.2f} m, sideways {np.percentile(W[:,1],10):+.2f}..{np.percentile(W[:,1],90):+.2f}, camera angle {np.percentile(W[:,2],10):+.0f}..{np.percentile(W[:,2],90):+.0f} deg')
# full field of view on the RAW scan: any points closer than 1.5 m, per 8-degree band
R = S['raw']; tr = buf.lookup_transform('base_footprint', R[0].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
print(f'/scan_raw full view (-32..+31 deg): points closer than 1.5 m per scan, by direction:')
bands = {}
for s in R:
    x, y, a, r = pts(s, tr)
    for lo in range(-32, 32, 8):
        m = (a >= lo) & (a < lo + 8) & (r < 1.5); bands.setdefault(lo, []).append(m.sum())
print('  ' + '  '.join(f'{lo:+d}..{lo+8:+d}: {np.mean(v):.1f}' for lo, v in sorted(bands.items())))
