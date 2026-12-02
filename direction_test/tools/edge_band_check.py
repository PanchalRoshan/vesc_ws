"""LISTEN-ONLY: are the dots that the edge filter removes real wall dots or fake ones? (uses /scan_raw + current map pose)"""
import math, os, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
LO, HI = -0.5096, 0.4957
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
WD = ndimage.distance_transform_edt(np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W) >= (1 - 0.65) * 255) * RES
rclpy.init(); n = rclpy.create_node('claude_listen_edgeband'); buf = Buffer(); TransformListener(buf, n); L = []
n.create_subscription(LaserScan, '/scan_raw', lambda m: L.append(m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.02)
tf = buf.lookup_transform('map', L[0].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
tx, ty, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
res = {'kept': [0, 0, 0], 'cut R (robot right)': [0, 0, 0], 'cut L (robot left)': [0, 0, 0]}
rng_cut = []
for s in L:
    a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; r = np.array(s.ranges)
    v = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
    px = tx + r * np.cos(yaw + a); py = ty + r * np.sin(yaw + a)
    for name, band in (('kept', (a >= LO) & (a <= HI)), ('cut R (robot right)', a < LO), ('cut L (robot left)', a > HI)):
        m = v & band
        c = ((px[m] - OX) / RES).astype(int); rw = H - 1 - ((py[m] - OY) / RES).astype(int)
        ok = (c >= 0) & (c < W) & (rw >= 0) & (rw < H); d = np.full(m.sum(), 9.9); d[ok] = WD[rw[ok], c[ok]]
        res[name][0] += m.sum(); res[name][1] += (d <= 0.30).sum(); res[name][2] += (d > 0.45).sum()
        if name != 'kept': rng_cut += list(r[m])
k = len(L)
print(f'{k} raw scans at map x={tx:.2f} y={ty:.2f}')
for name, (t, w, st) in res.items(): print(f'  {name:20s}: {t/k:6.1f} dots/scan, on a wall {w/k:6.1f}, stray {st/k:5.1f}')
if rng_cut: print(f'  cut dots distance: median {np.median(rng_cut):.2f} m, 10-90% {np.percentile(rng_cut,10):.2f}-{np.percentile(rng_cut,90):.2f} m')
