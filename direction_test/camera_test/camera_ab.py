#!/usr/bin/env python3
"""LISTEN-ONLY camera A/B test at one spot (robot standing still).
  phase EMPTY  (EMPTY_S seconds, nobody in view): fake points in front, safety-zone triggers (30/40),
               what the scan cleaner would let into Nav2's map, depth coverage, scan rate, one camera picture
  phase PERSON (PERSON_S seconds): per second, the most points in the stop / slow zone (person must give >> 30)
usage: camera_ab.py LABEL EMPTY_S PERSON_S OUTDIR"""
import math, os, sys, time
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.expanduser('~/vesc_ws/direction_test/scan_cleaner'))
from scan_cleaner import ScanCleanerCore  # noqa: E402

LABEL, EMPTY_S, PERSON_S, OUT = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
STOP_FILE = '/var/tmp/camera_ab_stop'   # touch it to end the current phase early (2026-12-13)
if os.path.exists(STOP_FILE): os.remove(STOP_FILE)
rclpy.init(); n = rclpy.create_node('claude_listen_camera_ab'); buf = Buffer(); TransformListener(buf, n)
Q = {'/scan': [], '/scan_raw': []}; IM = {}
for t in Q: n.create_subscription(LaserScan, t, lambda m, t=t: Q[t].append((time.monotonic(), m)), qos_profile_sensor_data)
n.create_subscription(Image, '/oak/rgb/image_raw', lambda m: IM.__setitem__('rgb', m), qos_profile_sensor_data)


def spin(sec):
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        rclpy.spin_once(n, timeout_sec=0.02)
        if os.path.exists(STOP_FILE):          # 2026-12-13: 'done' -> end this phase NOW and print the result
            os.remove(STOP_FILE); print(f'   (stopped early after {time.monotonic() - t0:.0f} s)', flush=True); break


def frame_tf(frame):
    return buf.lookup_transform('base_footprint', frame, rclpy.time.Time(), Duration(seconds=2)).transform


def xy(m, tf, ranges=None):
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    r = np.array(m.ranges if ranges is None else ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
    return ok, tf.translation.x + r * np.cos(yaw + a), tf.translation.y + r * np.sin(yaw + a), r, a


print(f'=== {LABEL}: EMPTY phase {EMPTY_S:.0f} s - keep the camera view EMPTY', flush=True)
spin(EMPTY_S)
L = Q['/scan']; RAW = Q['/scan_raw']
if not L:
    print('NO /scan data - is the bringup running with the camera?'); sys.exit(1)
tf = frame_tf(L[0][1].header.frame_id)
core = ScanCleanerCore(confirm_frames=3, confirm_needed=2, min_cluster=8, min_angle=-0.3665)
lane_raw, lane_clean, stop_n, slow_n, cover = [], [], [], [], []
for _, m in L:
    ok, x, y, r, a = xy(m, tf)
    lane = ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.6)
    lane_raw.append(lane.sum())
    stop_n.append((ok & (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40)).sum()); slow_n.append((ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)).sum())
    cover.append(ok.mean())
    clean, _, _ = core.process(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, (0.0, 0.0, 0.0))  # robot standing
    okc, xc, yc, _, _ = xy(m, tf, clean)
    lane_clean.append((okc & (xc >= 0.17) & (xc <= 1.5) & (np.abs(yc) <= 0.6)).sum())
lane_raw, lane_clean, stop_n, slow_n = map(np.array, (lane_raw, lane_clean, stop_n, slow_n))
rate = len(L) / (L[-1][0] - L[0][0]) if len(L) > 1 else 0
print(f'{LABEL} EMPTY: {len(L)} scans ({rate:.1f}/s) | depth coverage (valid beams) {np.mean(cover) * 100:.1f} %')
print(f'   fake points in front (0.17-1.5 m, +-0.6 m): RAW in {np.mean(lane_raw >= 20) * 100:.0f} % of scans (median {np.median(lane_raw):.0f}, max {lane_raw.max()}) '
      f'| CLEANED in {np.mean(lane_clean >= 20) * 100:.0f} % (max {lane_clean.max()})')
print(f'   safety monitor would trigger: STOP (>=30) in {(stop_n >= 30).sum()} scans ({np.mean(stop_n >= 30) * 100:.1f} %, max {stop_n.max()}), '
      f'SLOW (>=40) in {(slow_n >= 40).sum()} ({np.mean(slow_n >= 40) * 100:.1f} %, max {slow_n.max()})')
if 'rgb' in IM:
    m = IM['rgb']
    if m.encoding in ('bgr8', 'rgb8'):
        from PIL import Image as P
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        P.fromarray(img[:, :, ::-1] if m.encoding == 'bgr8' else img).save(os.path.join(OUT, f'{LABEL}_camera.png'))
        print(f'   picture saved: {os.path.join(OUT, LABEL + "_camera.png")}')
if PERSON_S > 0:
    print(f'=== {LABEL}: PERSON phase {PERSON_S:.0f} s - stand 1 m straight ahead (15 s), then 70 cm ahead + 30 cm right (15 s)', flush=True)
    Q['/scan'] = []; t0 = time.monotonic(); nxt = t0 + 1
    while time.monotonic() - t0 < PERSON_S:
        rclpy.spin_once(n, timeout_sec=0.02)
        if time.monotonic() >= nxt:
            nxt += 1; st = sl = 0
            for _, m in Q['/scan']:
                ok, x, y, _, _ = xy(m, tf)
                st = max(st, (ok & (x >= 0.17) & (x <= 0.95) & (np.abs(y) <= 0.40)).sum()); sl = max(sl, (ok & (x >= 0.17) & (x <= 1.5) & (np.abs(y) <= 0.5)).sum())
            Q['/scan'] = []
            print(f'   {time.monotonic() - t0:4.0f} s  stop-zone {st:4d} {"STOP" if st >= 30 else "    "}  slow-zone {sl:4d} {"SLOW" if sl >= 40 else ""}', flush=True)
print(f'=== {LABEL}: done')
