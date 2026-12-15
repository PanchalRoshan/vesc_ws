"""LISTEN-ONLY (2026-12-13): would AMCL gain from camera wall points beyond 4 m?  Robot standing still.
Compares /scan_raw (robot, 4 m) with /scan_amcl_test (temporary 6 m converter) against the saved map walls, and the best-fit
heading/side of each vs the camera vanishing-point heading (vp_heading.py).
usage: range_test.py MAP_YAML SECONDS OUTDIR [ALONG SIDE HEADING_DEG]   (pose guess when AMCL is not running)"""
import math, os, sys, time
import numpy as np, rclpy, yaml, cv2
from PIL import Image as PImage
from scipy.ndimage import distance_transform_edt
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Image
import tf2_ros
sys.path.insert(0, '/var/tmp'); from vp_heading import vp_heading
MAPY, SECS, OUT = sys.argv[1], float(sys.argv[2]), sys.argv[3]
U = 0.1187; EX, EY = 9.21, 0.20
m = yaml.safe_load(open(MAPY)); res = m['resolution']; ox, oy = m['origin'][:2]
img = np.array(PImage.open(MAPY.replace('.yaml', '.pgm')))[::-1]; occ = img == 0
dist = distance_transform_edt(~occ) * res; H, W = occ.shape
rclpy.init(); n = rclpy.create_node('claude_listen_range_test')
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
S = {'/scan_raw': [], '/scan_amcl_test': []}; IM = {}
for t in S: n.create_subscription(LaserScan, t, lambda msg, t=t: S[t].append(msg), qos_profile_sensor_data)
n.create_subscription(Image, '/oak/rgb/image_raw', lambda msg: IM.__setitem__('rgb', msg), qos_profile_sensor_data)
def spin(s):
    t = time.time()
    while time.time() - t < s: rclpy.spin_once(n, timeout_sec=0.05)
def look(a, b):
    for _ in range(60):
        try: return buf.lookup_transform(a, b, rclpy.time.Time()).transform
        except Exception: spin(0.1)
    raise RuntimeError(f'no TF {a} <- {b}')
spin(2); [S[t].clear() for t in S]; spin(SECS)
if len(sys.argv) >= 7:
    A0, S0, H0 = float(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6])   # fixed guess (no AMCL)
else:
    T = look('map', 'base_footprint'); X0, Y0 = T.translation.x, T.translation.y; YAW0 = 2 * math.atan2(T.rotation.z, T.rotation.w)
    A0 = (X0 - EX) * math.cos(U) + (Y0 - EY) * math.sin(U); S0 = -(X0 - EX) * math.sin(U) + (Y0 - EY) * math.cos(U)
    H0 = math.degrees(math.atan2(math.sin(YAW0 - U), math.cos(YAW0 - U)))
cam = None
if 'rgb' in IM:
    mm = IM['rgb']; im = np.frombuffer(mm.data, np.uint8).reshape(mm.height, mm.width, 3)
    if mm.encoding == 'rgb8': im = im[:, :, ::-1]
    p = os.path.join(OUT, 'range_test_camera.png'); cv2.imwrite(p, im); r = vp_heading(p); cam = r and r['heading']
print(('GUESS' if len(sys.argv) >= 7 else 'AMCL') + f' pose: along {A0:.2f}, side {S0:+.2f}, heading {H0:+.1f} deg | CAMERA heading {cam if cam is None else round(cam, 1)} deg'
      + ('' if cam is None or abs(H0) < 90 else ' (robot faces the lab end: compare with AMCL heading -+180)'))
def pts(topic):                                       # ALL valid points of ALL scans (AMCL uses every scan as it comes)
    L = S[topic]; s0 = L[0]; tf = look('base_footprint', s0.header.frame_id); ty = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    R = np.array([s.ranges for s in L], float); R[~np.isfinite(R) | (R < s0.range_min) | (R > s0.range_max)] = np.nan
    a = s0.angle_min + np.arange(R.shape[1]) * s0.angle_increment
    jit = np.nanstd(R, 0); jit = np.broadcast_to(jit, R.shape)
    k = np.isfinite(R); r = R[k]; aa = np.broadcast_to(a, R.shape)[k]; j = jit[k]
    per_scan = R                                         # for per-scan counts
    return tf.translation.x + r * np.cos(ty + aa), tf.translation.y + r * np.sin(ty + aa), r, j, len(L), per_scan
def resid(bx, by, side, hdeg, along=None):
    al = A0 if along is None else along
    X = EX + al * math.cos(U) - side * math.sin(U); Y = EY + al * math.sin(U) + side * math.cos(U); yw = U + math.radians(hdeg)
    px = X + math.cos(yw) * bx - math.sin(yw) * by; py = Y + math.sin(yw) * bx + math.cos(yw) * by
    ix = np.floor((px - ox) / res).astype(int); iy = np.floor((py - oy) / res).astype(int)
    ins = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    return np.where(ins, dist[np.clip(iy, 0, H - 1), np.clip(ix, 0, W - 1)], 1.0)
FIT_ALONG = float(os.environ.get('FIT_ALONG', '0'))      # >0: also search along +-FIT_ALONG m (end walls in view)
def score(bx, by, sd, hd, al): return np.mean(np.exp(-resid(bx, by, sd, hd, al) ** 2 / (2 * 0.07 ** 2)))
def fit(bx, by):
    als = np.arange(A0 - FIT_ALONG, A0 + FIT_ALONG + 1e-6, 0.1) if FIT_ALONG > 0 else [A0]
    best = (-1, 0, 0, A0)
    for al in als:                                        # coarse
        for sd in np.arange(S0 - 0.6, S0 + 0.601, 0.05):
            for hd in np.arange(H0 - 12, H0 + 12.01, 0.5):
                sc = score(bx, by, sd, hd, al)
                if sc > best[0]: best = (sc, sd, hd, al)
    _, s1, h1, a1 = best
    for al in (np.arange(a1 - 0.1, a1 + 0.101, 0.02) if FIT_ALONG > 0 else [A0]):   # fine
        for sd in np.arange(s1 - 0.05, s1 + 0.051, 0.01):
            for hd in np.arange(h1 - 0.5, h1 + 0.51, 0.1):
                sc = score(bx, by, sd, hd, al)
                if sc > best[0]: best = (sc, sd, hd, al)
    return best
for topic, lim in (('/scan_raw', 4.0), ('/scan_amcl_test', 6.0)):
    if not S[topic]: print(f'{topic}: NO DATA'); continue
    bx, by, r, jit, ns, PS = pts(topic)
    if len(r) == 0: print(f'{topic}: {ns} scans, no valid points'); continue
    sub = np.random.default_rng(0).choice(len(r), min(len(r), 3000), replace=False)
    sc, sd, hd, alf = fit(bx[sub], by[sub]); d = resid(bx, by, sd, hd, alf)
    print(f'\n{topic} (max {lim} m): {ns} scans, {len(r)} points pooled | best fit: along {alf:.2f}, side {sd:+.2f}, heading {hd:+.1f} deg (score {sc:.2f})')
    for lo, hi in ((0.3, 2.8), (2.8, 4.0), (4.0, 5.0), (5.0, 6.0)):
        k = (r >= lo) & (r < hi)
        if k.sum() == 0: print(f'   {lo:.1f}-{hi:.1f} m:   0 points'); continue
        cnt = np.sum((PS >= lo) & (PS < hi), 1)
        print(f'   {lo:.1f}-{hi:.1f} m: points per scan median {np.median(cnt):4.0f} (max {cnt.max():4d}) | distance to map wall median {np.median(d[k])*100:4.0f} cm, within 10 cm {100*np.mean(d[k] < 0.10):3.0f} % '
              f'| frame-to-frame jitter median {np.median(jit[k])*100:4.1f} cm')
