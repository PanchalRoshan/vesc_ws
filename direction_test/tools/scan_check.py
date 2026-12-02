"""LISTEN-ONLY: compare /scan_raw and /scan (rate, angle range, valid dots)."""
import math, time, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('claude_listen_scancheck'); got = {'/scan_raw': [], '/scan': []}
for t in got: n.create_subscription(LaserScan, t, lambda m, t=t: got[t].append((time.monotonic(), m)), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < 8: rclpy.spin_once(n, timeout_sec=0.02)
for t, L in got.items():
    if len(L) < 2: print(f'{t}: {len(L)} messages'); continue
    m = L[-1][1]; rate = (len(L) - 1) / (L[-1][0] - L[0][0])
    valid = [sum(1 for r in x.ranges if math.isfinite(r) and x.range_min <= r <= x.range_max) for _, x in L]
    print(f'{t:10s}: {rate:4.1f}/s, frame {m.header.frame_id}, {len(m.ranges)} beams, angles {math.degrees(m.angle_min):+.1f}..{math.degrees(m.angle_max):+.1f} deg, valid dots/scan {np.mean(valid):.0f}')
