"""LISTEN-ONLY: per second, STOP/SLOW zone point counts and WHERE the 30th-closest point straight ahead is
(the STOP zone fires when that point is inside 0.95 m from the axle = 0.79 m from the bumper).
usage: person_zone_watch.py SECONDS"""
import math, sys, time, datetime, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
BUMPER = 0.162
rclpy.init(); n = rclpy.create_node('claude_listen_person'); buf = Buffer(); TransformListener(buf, n); Q = []
n.create_subscription(LaserScan, '/scan', lambda m: Q.append(m), qos_profile_sensor_data)
tf = None; t0 = time.monotonic(); last = t0; st_max = sl_max = 0; k30 = []
print('time      STOP pts  SLOW pts   30th-closest point ahead, from bumper (STOP when < 0.79 m)', flush=True)
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.02)
    while Q:
        s = Q.pop(0)
        if tf is None:
            try: tf = buf.lookup_transform('base_footprint', s.header.frame_id, rclpy.time.Time(), Duration(seconds=1)).transform
            except Exception: continue
        yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; r = np.array(s.ranges, float)
        ok = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max); x = tf.translation.x + r * np.cos(yaw + a); y = tf.translation.y + r * np.sin(yaw + a)
        st = (ok & (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40)).sum(); sl = (ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)).sum()
        st_max = max(st_max, st); sl_max = max(sl_max, sl)
        xs = np.sort(x[ok & (x >= 0.17) & (np.abs(y) <= 0.40)]); k30.append(xs[29] - BUMPER if len(xs) >= 30 else float('nan'))
    if time.monotonic() - last >= 1.0:
        last = time.monotonic(); k = np.nanmin(k30) if k30 and not np.all(np.isnan(k30)) else float('nan')
        print(f'{datetime.datetime.now():%H:%M:%S}  {st_max:5d} {"STOP" if st_max >= 30 else "  - "}  {sl_max:5d} {"SLOW" if sl_max >= 30 else "  - "}   '
              + (f'{k:.2f} m' if np.isfinite(k) else '  (fewer than 30 points ahead)'), flush=True)
        st_max = sl_max = 0; k30 = []
