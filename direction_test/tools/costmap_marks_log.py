"""LISTEN-ONLY (2026-12-13, B3 run 2): log every NEW obstacle mark inside the corridor (>= 35 cm from saved-map walls) in the
GLOBAL costmap, once per second, with WHERE it is (corridor along/side) and where the robot was. Ends with a list of every
mark spot (5 cm cells grouped into 0.5 m blobs), when it first appeared and how long it stayed.
usage: costmap_marks_log.py SECONDS   (run with tools/rosenv.sh)"""
import math, os, sys, time
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from tf2_ros import Buffer, TransformListener

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 300
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05; U = 0.1187; EX, EY = 9.21, 0.20
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]
INTERIOR = (IMG > 250) & (ndimage.distance_transform_edt(IMG >= 100) * RES >= 0.35)
def corr(x, y): return (x - EX) * math.cos(U) + (y - EY) * math.sin(U), -(x - EX) * math.sin(U) + (y - EY) * math.cos(U)

rclpy.init(); n = rclpy.create_node('claude_listen_costmap_marks'); buf = Buffer(); TransformListener(buf, n); st = {}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: st.__setitem__('g', m), q)
def robot():
    try:
        tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.1)).transform
        qq = tf.rotation; yaw = math.atan2(2 * (qq.w * qq.z + qq.x * qq.y), 1 - 2 * (qq.y * qq.y + qq.z * qq.z))
        a, s = corr(tf.translation.x, tf.translation.y); return a, s, math.degrees(yaw - U)
    except Exception:
        return None
prev = None; first = {}; last = {}; t0 = time.monotonic(); nxt = t0 + 1
print('time     | event'); sys.stdout.flush()
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() < nxt or 'g' not in st: continue
    nxt += 1.0; m = st['g']
    C = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    if C.shape != IMG.shape: continue
    cells = set(zip(*np.nonzero((C == 100) & INTERIOR)))
    now = time.strftime('%H:%M:%S'); r = robot()
    for c in cells:
        first.setdefault(c, now); last[c] = now
    if prev is not None:
        new = cells - prev; gone = prev - cells
        if new:
            pts = [corr(OX + (cc + .5) * RES, OY + (rr + .5) * RES) for rr, cc in new]
            a = np.array(pts)
            rs = '-' if r is None else f'robot along {r[0]:.1f} side {r[1]:+.2f} heading {r[2]:+.0f}'
            print(f'{now} | NEW {len(new):3d} cells along {a[:,0].min():.1f}..{a[:,0].max():.1f} side {a[:,1].min():+.2f}..{a[:,1].max():+.2f} | {rs}')
        if gone:
            print(f'{now} | cleared {len(gone)} cells')
        sys.stdout.flush()
    prev = cells
print(f'\nSUMMARY {SECS:.0f} s: every mark spot (0.5 m blobs) - first seen, last seen, cells')
blobs = {}
for (rr, cc), f in first.items():
    a, s = corr(OX + (cc + .5) * RES, OY + (rr + .5) * RES); k = (round(a * 2) / 2, round(s * 2) / 2)
    b = blobs.setdefault(k, [f, last[(rr, cc)], 0]); b[0] = min(b[0], f); b[1] = max(b[1], last[(rr, cc)]); b[2] += 1
for (a, s), (f, l, k) in sorted(blobs.items()):
    print(f'  along {a:5.1f} side {s:+.1f}: {k:3d} cells, first {f}, last {l}')
