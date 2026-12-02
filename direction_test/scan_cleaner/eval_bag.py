#!/usr/bin/env python3
"""OFFLINE replay of a recorded bag: what would Nav2's obstacle layers contain
OLD = raw /scan (NaN ignored, marks up to 4.0 m, no clearing min range)
NEW = scan_cleaner output (confirm in 2 frames, NaN/flicker -> inf, inf_is_valid,
      marks up to OBST_MAX_NEW, raytrace_min_range RT_MIN_NEW)
Simulates the GLOBAL costmap (map frame, 1 Hz, newest scan) and the LOCAL costmap (odom, 5 Hz).
usage: eval_bag.py BAG [STATS_JSON]"""
import json, math, os, sys
import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from scipy import ndimage
from tf2_ros import Buffer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan_cleaner import ScanCleanerCore

OBST_MAX_NEW = float(os.environ.get('OBST_MAX_NEW', 3.5)); RT_MIN_NEW = float(os.environ.get('RT_MIN_NEW', 1.0)); CONFIRM = int(os.environ.get('CONFIRM', 2)); NEED = int(os.environ.get('NEED', 1)); MINCL = int(os.environ.get('MINCL', 0))
BAG = sys.argv[1]
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]          # row 0 = lowest y
WALL = IMG < 100
DWALL = ndimage.distance_transform_edt(~WALL) * RES
INTERIOR = (IMG > 250) & (DWALL >= 0.35)         # corridor floor at least 35 cm from any wall

# ---------- read bag ----------
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=BAG), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
buf = Buffer(cache_time=Duration(seconds=3600)); scans = []; vel = []
while r.has_next():
    topic, data, ts = r.read_next()
    if topic in ('/tf', '/tf_static'):
        m = deserialize_message(data, get_message(types[topic]))
        for t in m.transforms:
            (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(t, 'bag')
    elif topic == '/scan':
        scans.append(deserialize_message(data, get_message(types[topic])))
    elif topic == '/cmd_vel_phys':
        m = deserialize_message(data, get_message(types[topic])); vel.append((ts * 1e-9, m.linear.x))
vel = np.array(vel) if vel else np.zeros((0, 2))
print(f'{len(scans)} scans, frame {scans[0].header.frame_id}, {len(scans[0].ranges)} beams')

def pose(target, s):
    for t in (Time.from_msg(s.header.stamp),):
        try:
            tf = buf.lookup_transform(target, s.header.frame_id, t).transform
            q = tf.rotation
            return tf.translation.x, tf.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return None

class Layer:
    """Nav2 obstacle layer, 2-D: clear along rays (from rt_min), then mark endpoints (<= obst_max)."""
    def __init__(self, ox, oy, w, h, obst_max, rt_min, inf_valid):
        self.ox, self.oy, self.w, self.h = ox, oy, w, h
        self.g = np.zeros((h, w), bool); self.obst_max, self.rt_min, self.inf_valid = obst_max, rt_min, inf_valid
    def cells(self, x, y):
        c = ((x - self.ox) / RES).astype(int); rr = ((y - self.oy) / RES).astype(int)
        ok = (c >= 0) & (c < self.w) & (rr >= 0) & (rr < self.h); return rr[ok], c[ok]
    def update(self, rng, a0, da, rmin, rmax, T):
        x0, y0, yaw = T; rg = np.asarray(rng, float); a = yaw + a0 + np.arange(len(rg)) * da
        fin = np.isfinite(rg) & (rg >= rmin) & (rg < rmax)
        end = np.where(fin, rg, np.nan)
        if self.inf_valid: end = np.where(np.isposinf(rg), rmax - 1e-4, end)
        use = np.isfinite(end)
        steps = np.arange(self.rt_min, 5.0, RES / 2)
        if use.any():
            S = steps[None, :]; E = end[use][:, None]; A = a[use][:, None]
            m = S < (E - RES)                                  # cells before the end point
            xs = (x0 + S * np.cos(A))[m]; ys = (y0 + S * np.sin(A))[m]
            rr, cc = self.cells(xs, ys); self.g[rr, cc] = False          # clear
        mk = fin & (rg <= self.obst_max)
        rr, cc = self.cells(x0 + rg[mk] * np.cos(a[mk]), y0 + rg[mk] * np.sin(a[mk])); self.g[rr, cc] = True   # mark

core = ScanCleanerCore(confirm_frames=CONFIRM, confirm_needed=NEED, min_cluster=MINCL)
SNAP = None
if len(sys.argv) > 3:
    import datetime
    hh, mm, ss = map(int, sys.argv[3].split(':')); d0 = datetime.datetime.fromtimestamp(scans[0].header.stamp.sec)
    SNAP = d0.replace(hour=hh, minute=mm, second=ss).timestamp()
def snapshot(name, g, T, t):
    import time as _t
    x0, y0, yaw = T
    print(f'\n{name.upper()} global obstacle layer at {_t.strftime("%H:%M:%S", _t.localtime(t))}, camera view (camera at bottom, looking UP). 10 cm/char')
    print('  W = map wall  # = obstacle mark  . = free floor; marks >=35 cm from walls listed by wall distance')
    for f in np.arange(4.45, -0.6, -0.1):
        line = ''
        for l in np.arange(1.85, -1.86, -0.1):
            X = x0 + f * math.cos(yaw) - l * math.sin(yaw); Y = y0 + f * math.sin(yaw) + l * math.cos(yaw)
            c, rr = int((X - OX) / RES), int((Y - OY) / RES)
            if not (0 <= c < W - 1 and 0 <= rr < H - 1): line += ' '; continue
            mk = g[rr:rr + 2, c:c + 2].any(); wl = WALL[rr:rr + 2, c:c + 2].any()
            line += '#' if mk and not wl else ('W' if wl else ('.' if IMG[rr, c] > 250 else ' '))
        print(f'  {f:4.1f} m |{line}|')
    rr, cc = np.nonzero(g & INTERIOR); dw = DWALL[rr, cc]
    print(f'  interior marks: {len(dw)}; distance to nearest map wall: 0.35-0.5 m: {np.sum(dw < 0.5)}, 0.5-0.8 m: {np.sum((dw >= 0.5) & (dw < 0.8))}, >= 0.8 m: {np.sum(dw >= 0.8)}')
G = {'old': Layer(OX, OY, W, H, 4.0, 0.0, False), 'new': Layer(OX, OY, W, H, OBST_MAX_NEW, RT_MIN_NEW, True)}
LO = {'old': Layer(-10, -15, 800, 600, 4.0, 0.0, False), 'new': Layer(-10, -15, 800, 600, OBST_MAX_NEW, RT_MIN_NEW, True)}
t_g = t_l = -1e9; rows = []; flick = []; wall_in = wall_ok = 0
s0 = scans[0]; a_all = s0.angle_min + np.arange(len(s0.ranges)) * s0.angle_increment
for k, s in enumerate(scans):
    t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
    To = pose('odom', s); Tm = pose('map', s)
    rg = np.array(s.ranges, float)
    clean, nin, nok = core.process(rg, s.angle_min, s.angle_increment, s.range_min, s.range_max, To)
    valid = np.isfinite(rg) & (rg >= s.range_min) & (rg <= s.range_max)
    dropped = valid & ~np.isfinite(clean)
    # flicker statistics (dropped clusters) + how many wall points survive (map frame)
    if Tm is not None and valid.any():
        x, y, yw = Tm; px = x + rg * np.cos(yw + a_all); py = y + rg * np.sin(yw + a_all)
        c = ((px - OX) / RES).astype(int); rr = ((py - OY) / RES).astype(int)
        inmap = valid & (c >= 0) & (c < W) & (rr >= 0) & (rr < H)
        nearwall = np.zeros_like(valid); nearwall[inmap] = DWALL[rr[inmap], c[inmap]] <= 0.35
        wall_in += int(nearwall.sum()); wall_ok += int((nearwall & np.isfinite(clean)).sum())
        lab, nl = ndimage.label(dropped & ~nearwall)
        for j in range(1, nl + 1):
            idx = np.nonzero(lab == j)[0]
            flick.append((t, len(idx), float(np.median(rg[idx])), float(math.degrees(a_all[idx].mean()))))
    if Tm is not None and t - t_g >= 1.0:
        t_g = t
        G['old'].update(rg, s.angle_min, s.angle_increment, s.range_min, s.range_max, Tm)
        G['new'].update(clean, s.angle_min, s.angle_increment, s.range_min, s.range_max, Tm)
        bx, by = Tm[0], Tm[1]
        cc, rr2 = np.meshgrid(np.arange(W), np.arange(H)); near = np.hypot(OX + (cc + .5) * RES - bx, OY + (rr2 + .5) * RES - by) <= 6.0
        v = np.interp(t, vel[:, 0], vel[:, 1], left=0.0, right=0.0) if len(vel) else 0.0
        for name in ('old', 'new'):
            if SNAP and abs(t - SNAP) < 0.6: snapshot(name, G[name].g, Tm, t)
        rows.append((t, abs(v) > 0.01, int((G['old'].g & INTERIOR & near).sum()), int((G['new'].g & INTERIOR & near).sum()),
                     int((G['old'].g & INTERIOR).sum()), int((G['new'].g & INTERIOR).sum())))
    if To is not None and t - t_l >= 0.2:
        t_l = t
        LO['old'].update(rg, s.angle_min, s.angle_increment, s.range_min, s.range_max, To)
        LO['new'].update(clean, s.angle_min, s.angle_increment, s.range_min, s.range_max, To)
        # cells in the robot's driving lane: 0.2..2.0 m ahead of the camera, +-0.6 m sideways
        x, y, yw = To; L = LO['old']
        f = np.arange(0.2, 2.0, RES); l = np.arange(-0.6, 0.61, RES); F, Lt = np.meshgrid(f, l)
        X = x + F * math.cos(yw) - Lt * math.sin(yw); Y = y + F * math.sin(yw) + Lt * math.cos(yw)
        rr, cc = L.cells(X.ravel(), Y.ravel())
        rows[-1:] and None
        LO.setdefault('lane', []).append((t, int(LO['old'].g[rr, cc].sum()), int(LO['new'].g[rr, cc].sum()), float(abs(np.interp(t, vel[:, 0], vel[:, 1], left=0.0, right=0.0)) > 0.01 if len(vel) else 0.0)))

import time as _t
R = np.array(rows, float); LN = np.array(LO['lane'], float)
print(f'settings: NEED={NEED} of CONFIRM={CONFIRM}, MINCL={MINCL}, RT_MIN_NEW={RT_MIN_NEW} OBST_MAX_NEW={OBST_MAX_NEW}')
print(f'\nwall points (within 35 cm of a map wall) passed by the cleaner: {100 * wall_ok / max(wall_in, 1):.0f} % of {wall_in}')
print('\nGLOBAL costmap (planner): fake marks in the corridor interior (>=35 cm from walls)')
print('  time      moving | within 6 m of robot: OLD   NEW | whole corridor: OLD   NEW')
for i in range(0, len(R), max(1, len(R) // 25)):
    t, mv, a, b, c, d = R[i]
    print(f'  {_t.strftime("%H:%M:%S", _t.localtime(t))}  {"yes" if mv else " no"}    |                   {int(a):4d}  {int(b):4d} |              {int(c):4d}  {int(d):4d}')
st = R[:, 1] == 0
print(f'  STANDING ({st.sum()} updates): within 6 m OLD mean {R[st,2].mean():.0f} NEW mean {R[st,3].mean():.0f}; DRIVING: OLD mean {R[~st,2].mean() if (~st).any() else 0:.0f} NEW mean {R[~st,3].mean() if (~st).any() else 0:.0f}')
print(f'  max over the bag: within 6 m OLD {int(R[:,2].max())} NEW {int(R[:,3].max())}; whole corridor OLD {int(R[:,4].max())} NEW {int(R[:,5].max())}')
print('\nLOCAL costmap (controller "collision ahead"): marked cells in the driving lane 0.2-2.0 m ahead, +-0.6 m')
for name, sel in (('standing', LN[:, 3] == 0), ('driving', LN[:, 3] > 0)):
    sel = np.asarray(sel, bool)
    print(f'  {name:8s}: OLD mean {LN[sel,1].mean():5.1f} max {int(LN[sel,1].max()):3d} | NEW mean {LN[sel,2].mean():5.1f} max {int(LN[sel,2].max()):3d} | updates with ANY lane mark: OLD {np.mean(LN[sel,1]>0)*100:4.0f} %  NEW {np.mean(LN[sel,2]>0)*100:4.0f} %')
if flick:
    Fk = np.array(flick)
    dur = (scans[-1].header.stamp.sec - scans[0].header.stamp.sec)
    print(f'\ndropped (unconfirmed, not near a wall) clusters: {len(Fk)} in {dur} s = {len(Fk)/dur:.2f}/s; width beams median {np.median(Fk[:,1]):.0f} '
          f'(90 % {np.percentile(Fk[:,1],90):.0f}); range median {np.median(Fk[:,2]):.2f} m (10-90 % {np.percentile(Fk[:,2],10):.2f}-{np.percentile(Fk[:,2],90):.2f}); '
          f'angle: {np.mean(Fk[:,3] < -15)*100:.0f} % right edge (<-15 deg), {np.mean(Fk[:,3] > 15)*100:.0f} % left edge, {np.mean(np.abs(Fk[:,3]) <= 15)*100:.0f} % middle')
    if len(sys.argv) > 2:
        json.dump({'rate_per_s': len(Fk) / dur, 'width': Fk[:, 1].tolist(), 'range': Fk[:, 2].tolist(), 'angle_deg': Fk[:, 3].tolist()}, open(sys.argv[2], 'w'))
