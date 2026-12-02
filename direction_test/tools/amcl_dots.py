"""LISTEN-ONLY: what AMCL gets from the camera: valid /scan_raw points per scan and how many sit on a saved-map wall.
usage: amcl_dots.py SECONDS"""
import math, os, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm'); OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split()); IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]
DW = ndimage.distance_transform_edt(IMG >= 100) * RES
rclpy.init(); n = rclpy.create_node('claude_listen_amcl_dots'); buf = Buffer(); TransformListener(buf, n); L = []
n.create_subscription(LaserScan, '/scan_raw', lambda m: L.append(m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.02)
cnt, w10, w20 = [], [], []
for m in L:
    try: tf = buf.lookup_transform('map', m.header.frame_id, rclpy.time.Time(), Duration(seconds=0.2)).transform
    except Exception: continue
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); r = np.array(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max); x = tf.translation.x + r[ok] * np.cos(yaw + a[ok]); y = tf.translation.y + r[ok] * np.sin(yaw + a[ok])
    c = ((x - OX) / RES).astype(int); rr = ((y - OY) / RES).astype(int); inm = (c >= 0) & (c < W) & (rr >= 0) & (rr < H)
    d = np.full(len(x), 9.9); d[inm] = DW[rr[inm], c[inm]]
    cnt.append(ok.sum()); w10.append((d <= 0.10).sum()); w20.append((d <= 0.20).sum())
cnt, w10, w20 = map(np.array, (cnt, w10, w20))
print(f'AMCL input /scan_raw: {len(cnt)} scans | valid points per scan median {np.median(cnt):.0f} (10-90 % {np.percentile(cnt,10):.0f}-{np.percentile(cnt,90):.0f}) | '
      f'on a map wall: within 10 cm median {np.median(w10):.0f}, within 20 cm median {np.median(w20):.0f} ({np.median(w20 / np.maximum(cnt, 1)) * 100:.0f} %)')
