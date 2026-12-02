"""LISTEN-ONLY: safety-zone point counts per scan for the raw /scan (what the safety monitor uses) and for
/scan_costmap (cleaned), at the real limits STOP >= 30, SLOW >= 40.  usage: zone_compare.py SECONDS"""
import math, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('claude_listen_zone_compare'); buf = Buffer(); TransformListener(buf, n); S = {'/scan': [], '/scan_costmap': []}
for t in S: n.create_subscription(LaserScan, t, lambda m, t=t: S[t].append(m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.02)
for t, L in S.items():
    if not L: print(t, 'no data'); continue
    tf = buf.lookup_transform('base_footprint', L[0].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); st, sl = [], []
    for s in L:
        a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; r = np.array(s.ranges, float)
        ok = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
        x = tf.translation.x + r * np.cos(yaw + a); y = tf.translation.y + r * np.sin(yaw + a)
        st.append(int((ok & (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40)).sum())); sl.append(int((ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)).sum()))
    st, sl = np.array(st), np.array(sl)
    print(f'{t:14s} {len(L)} scans: STOP zone >=30 in {(st >= 30).sum()} scans ({(st >= 30).mean() * 100:.1f} %), max {st.max()} | SLOW zone >=40 in {(sl >= 40).sum()} scans ({(sl >= 40).mean() * 100:.1f} %), max {sl.max()}')
