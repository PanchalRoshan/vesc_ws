"""LISTEN-ONLY: rebuild the camera scan from the live depth image the way depthimage_to_laserscan does,
for several slice heights and edge crops, and count dots on map walls vs stray dots in free space.
usage: scan_variants.py [SECONDS]"""
import math, os, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 6
FX, CX, CY = 1032.1, 629.5, 359.6; RMIN, RMAX = 0.3, 4.0
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)
WD = ndimage.distance_transform_edt(IMG >= (1 - 0.65) * 255) * RES
rclpy.init(); n = rclpy.create_node('claude_listen_scanvar'); buf = Buffer(); TransformListener(buf, n); frames = []
n.create_subscription(Image, '/oak/stereo/image_raw', lambda m: frames.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).copy()), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < SECS: rclpy.spin_once(n, timeout_sec=0.02)
tf = buf.lookup_transform('map', 'oak-d-base-frame', rclpy.time.Time(), Duration(seconds=2)).transform
tx, ty, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
u = np.arange(1280); th = -np.arctan((u - CX) / FX)              # beam angle per column (+ = left)
edge_r = u >= 1280 * 0.95; edge_l = u < 1280 * 0.05               # image right edge = robot right (th < 0)
print(f'{len(frames)} depth frames; camera at map x={tx:.2f} y={ty:.2f} yaw={math.degrees(yaw):+.1f}; beams {math.degrees(th.min()):+.1f}..{math.degrees(th.max()):+.1f} deg')
print('slice  edge cut | dots/scan  on wall  STRAY (free space) | stray from outer 5% R / L | AMCL(640) wall dots/scan')
for hgt in (5, 15, 30, 60):
    r0 = int(CY - hgt / 2)
    for cut in (0.0, 3.0):
        keep = (np.degrees(th) >= np.degrees(th.min()) + cut) & (np.degrees(th) <= np.degrees(th.max()) - cut)
        tot = wall = stray = sr = sl = amcl = 0
        for f in frames:
            z = f[r0:r0 + hgt, :].astype(float) / 1000.0
            x = (u - CX) * z / FX; rng = np.hypot(x, z)
            ok = (z > 0) & (rng >= RMIN) & (rng <= RMAX); rng[~ok] = np.inf
            r = rng.min(axis=0); v = np.isfinite(r) & keep
            px = tx + r[v] * np.cos(yaw + th[v]); py = ty + r[v] * np.sin(yaw + th[v])
            c = ((px - OX) / RES).astype(int); rw = H - 1 - ((py - OY) / RES).astype(int)
            inb = (c >= 0) & (c < W) & (rw >= 0) & (rw < H); d = np.full(px.shape, 9.9); d[inb] = WD[rw[inb], c[inb]]
            onw = d <= 0.30; st = d > 0.45
            tot += v.sum(); wall += onw.sum(); stray += st.sum()
            sr += (st & edge_r[v]).sum(); sl += (st & edge_l[v]).sum()
            amcl += (onw & (u[v] % 2 == 0)).sum()
        k = len(frames)
        print(f'{hgt:4d}   {cut:3.0f} deg  | {tot/k:7.1f}  {wall/k:7.1f}   {stray/k:7.1f}            | {sr/k:6.1f} / {sl/k:5.1f}            | {amcl/k:6.1f}')
