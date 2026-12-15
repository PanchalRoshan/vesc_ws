"""LISTEN-ONLY: fake obstacle marks in Nav2's maps, once per second.
  GLOBAL: lethal cells inside the corridor (>= 35 cm from saved-map walls) within 6 m of the robot
  LOCAL : lethal cells in the driving lane 0.2-2.0 m ahead of the robot, +-0.6 m sideways
          (2026-12-13: only lane cells >= 35 cm from saved-map walls; before, a wall beside the robot counted)
  plus /scan_costmap rate (scan_cleaner running?)
usage: costmap_check.py SECONDS        (run with tools/rosenv.sh so it uses the robot's network settings)"""
import math, os, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 30
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]
INTERIOR = (IMG > 250) & (ndimage.distance_transform_edt(IMG >= 100) * RES >= 0.35)

rclpy.init(); n = rclpy.create_node('claude_listen_costmap_check'); buf = Buffer(); TransformListener(buf, n)
st = {'g': None, 'l': None, 'nscan': 0, 'ninf': 0, 'nfin': 0}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: st.__setitem__('g', m), q)
n.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: st.__setitem__('l', m), q)
def on_sc(m):
    r = np.array(m.ranges, float); st['nscan'] += 1; st['ninf'] += int(np.isposinf(r).sum()); st['nfin'] += int(np.isfinite(r).sum())
n.create_subscription(LaserScan, '/scan_costmap', on_sc, qos_profile_sensor_data)

def robot(frame):
    try:
        tf = buf.lookup_transform(frame, 'base_footprint', rclpy.time.Time(), Duration(seconds=0.1)).transform
        q = tf.rotation; return tf.translation.x, tf.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    except Exception:
        return None

def grid(m):
    return np.array(m.data, np.int16).reshape(m.info.height, m.info.width), m.info

print('  time   | GLOBAL fake marks <=6 m | LOCAL marks in driving lane | /scan_costmap: scans/s, readings kept per scan')
t0 = time.monotonic(); nxt = t0 + 1; G = []; L = []
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() < nxt: continue
    nxt += 1.0; g = l = None
    if st['g'] is not None and (p := robot('map')):
        C, ci = grid(st['g'])
        if C.shape == IMG.shape:
            rr, cc = np.nonzero((C == 100) & INTERIOR)
            d = np.hypot(OX + (cc + .5) * RES - p[0], OY + (rr + .5) * RES - p[1]); g = int((d <= 6.0).sum())
    if st['l'] is not None and (p := robot(st['l'].header.frame_id)) and (pm := robot('map')):
        C, ci = grid(st['l']); x, y, yw = p
        f = np.arange(0.2 + 0.162, 2.0 + 0.162, RES); lt = np.arange(-0.6, 0.61, RES); F, Lt = np.meshgrid(f, lt)
        X = x + F * math.cos(yw) - Lt * math.sin(yw); Y = y + F * math.sin(yw) + Lt * math.cos(yw)
        c = ((X - ci.origin.position.x) / ci.resolution).astype(int); r = ((Y - ci.origin.position.y) / ci.resolution).astype(int)
        # 2026-12-13: the same lane points in the MAP frame; skip cells within 0.35 m of a saved-map wall (= real wall, not fake)
        mx, my, myw = pm
        XM = mx + F * math.cos(myw) - Lt * math.sin(myw); YM = my + F * math.sin(myw) + Lt * math.cos(myw)
        cm = ((XM - OX) / RES).astype(int); rm = ((YM - OY) / RES).astype(int)
        inmap = (cm >= 0) & (cm < W) & (rm >= 0) & (rm < H)
        interior = np.zeros(F.shape, bool); interior[inmap] = INTERIOR[rm[inmap], cm[inmap]]
        ok = (c >= 0) & (c < ci.width) & (r >= 0) & (r < ci.height) & interior; l = int((C[r[ok], c[ok]] == 100).sum())
    G.append(g); L.append(l)
    print(f'  {time.strftime("%H:%M:%S")} | {"-" if g is None else g:>6}                  | {"-" if l is None else l:>6}                      | '
          f'{st["nscan"]:3d}/s, {st["nfin"] / max(st["nscan"], 1):6.0f}', flush=True)
    st['nscan'] = st['ninf'] = st['nfin'] = 0
Gv = [v for v in G if v is not None]; Lv = [v for v in L if v is not None]
print(f'SUMMARY {SECS:.0f} s: GLOBAL fake marks mean {np.mean(Gv) if Gv else float("nan"):.1f} max {max(Gv) if Gv else "-"} | '
      f'LOCAL lane: seconds with ANY mark {sum(v > 0 for v in Lv)} of {len(Lv)}, max {max(Lv) if Lv else "-"}')
