#!/usr/bin/env python3
"""SIMULATOR ONLY: fake OAK-D scan that behaves like the real one (measured 26 Nov):
  - 1159 beams, -29.2..+28.4 deg, 7.5 Hz, range_max 4.0, camera 0.117 m ahead of the axle
  - NaN for "nothing seen" (beyond 4 m or no stereo match)
  - real surfaces give a reading only on ~60 % of beams, +-2..4 cm noise
  - objects closer than 0.63 m are reported at ~0.63 m (stereo clamp)
  - FLICKER: random one-frame fake clusters, widths/ranges/angles drawn from the recorded statistics
  - 2026-12-13 MULTI: several square obstacles, env OBST="along,side,size,appear_at;..." (appear_at = robot along position
    when it shows up; <= start along = there from the start); each stays forever. Log: t, robot along, active flags
usage: fake_cam_multi.py FLICKER_JSON LOGCSV [FLICKER_SCALE]"""
import json, math, os, sys, time
import numpy as np
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster

FJ = json.load(open(sys.argv[1])); LOG = sys.argv[2]
FSCALE = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
OB = [tuple(map(float, o.split(','))) for o in os.environ.get('OBST', '').split(';') if o.strip()]
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)
C = 0.1187; U = np.array([math.cos(C), math.sin(C)]); V = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
OBC = [(END + a * U + sd * V, sz / 2, ap) for a, sd, sz, ap in OB]
NB = 1159; AMIN, AMAX = math.radians(-29.2), math.radians(28.4); AINC = (AMAX - AMIN) / (NB - 1)
STEPS = np.arange(0.05, 4.0 + 1e-6, 0.02)
rng = np.random.default_rng(int(time.time()) % 100000)
F_W = np.array(FJ['width'], int); F_R = np.array(FJ['range']); F_A = np.array(FJ['angle_deg'])
F_PER_FRAME = FJ['rate_per_s'] / 7.5 * FSCALE

rclpy.init(); n = rclpy.create_node('fake_cam'); buf = Buffer(); TransformListener(buf, n); stb = StaticTransformBroadcaster(n)
st = TransformStamped(); st.header.frame_id, st.child_frame_id = 'base_footprint', 'sim_cam'; st.transform.translation.x = 0.117; st.transform.rotation.w = 1.0
stb.sendTransform(st)
pub = n.create_publisher(LaserScan, '/scan', 10); log = open(LOG, 'w', buffering=1)
on = [False] * len(OBC); nxt = time.monotonic()
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() < nxt: continue
    nxt += 1 / 7.5
    try: tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.05)).transform
    except Exception: continue
    bx, by, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    ralong = (np.array([bx, by]) - END) @ U
    for i, (_, _, ap) in enumerate(OBC):
        if ralong >= ap: on[i] = True
    cx, cy = bx + 0.117 * math.cos(yaw), by + 0.117 * math.sin(yaw)
    a = yaw + AMIN + np.arange(NB) * AINC
    X = cx + STEPS[None, :] * np.cos(a)[:, None]; Y = cy + STEPS[None, :] * np.sin(a)[:, None]
    c = ((X - OX) / RES).astype(int); r = H - 1 - ((Y - OY) / RES).astype(int)
    inside = (c >= 0) & (c < W) & (r >= 0) & (r < H)
    blk = np.ones(X.shape, bool); blk[inside] = IMG[r[inside], c[inside]] < 250
    for (pc, hs, _), a_ in zip(OBC, on):
        if a_:
            dx, dy = X - pc[0], Y - pc[1]; blk |= (np.abs(dx * U[0] + dy * U[1]) <= hs) & (np.abs(dx * V[0] + dy * V[1]) <= hs)
    hit = blk.any(axis=1); first = np.argmax(blk, axis=1)
    rngs = np.full(NB, np.nan)
    d = STEPS[first[hit]]
    d = np.where(d < 0.63, 0.63 + rng.normal(0, 0.01, d.shape), d + rng.normal(0, 1, d.shape) * (0.01 + 0.006 * d * d))
    keep = rng.random(d.shape) < 0.6                                  # stereo: no match on ~40 % of beams
    idx = np.nonzero(hit)[0][keep]; rngs[idx] = d[keep]
    # flicker: one-frame fake clusters
    for _ in range(rng.poisson(F_PER_FRAME)):
        k = rng.integers(len(F_W)); wdt = max(1, int(F_W[k])); ang = math.radians(F_A[k]) + rng.normal(0, 0.02)
        b0 = int((ang - AMIN) / AINC); rr = F_R[k] + rng.normal(0, 0.05)
        b = np.arange(b0, b0 + wdt); b = b[(b >= 0) & (b < NB)]
        rngs[b] = np.fmin(np.nan_to_num(rngs[b], nan=np.inf), rr)
    s = LaserScan(); s.header.stamp = n.get_clock().now().to_msg(); s.header.frame_id = 'sim_cam'
    s.angle_min, s.angle_max, s.angle_increment = AMIN, AMAX, AINC; s.range_min, s.range_max = 0.3, 4.0
    s.ranges = rngs.astype(np.float32).tolist(); pub.publish(s)
    log.write(f'{time.monotonic():.2f},{ralong:.3f},' + ','.join(str(int(a_)) for a_ in on) + '\n')
