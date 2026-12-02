"""LISTEN-ONLY radar tests with the robot standing still.
A: noise of the radar speed estimate (same maths as slip_estimator.py: vr = -k cos(theta-phi) v, amp>=8, RANSAC 0.15)
B: where the radar targets are vs the camera scan (top view picture)
D: message delay (arrival time - header stamp) for radar and odometry
usage: radar_standstill.py SECONDS OUT.png"""
import math, sys, time, numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
SECS, OUT = float(sys.argv[1]), sys.argv[2]
K, PHI, AMP_MIN, THR, ITERS, MINT = 0.983, math.radians(0.78), 8.0, 0.15, 100, 4
rclpy.init(); n = rclpy.create_node('claude_listen_radartests'); buf = Buffer(); TransformListener(buf, n)
R, O, S = [], [], []
def stamp(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def now(): return n.get_clock().now().nanoseconds * 1e-9
n.create_subscription(PointCloud2, '/cloud_radar_rawtarget', lambda m: R.append((now(), stamp(m.header), m)), QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(Odometry, '/odom', lambda m: O.append((now(), stamp(m.header), m.twist.twist.linear.x)), 20)
n.create_subscription(LaserScan, '/scan', lambda m: S.append(m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < SECS: rclpy.spin_once(n, timeout_sec=0.01)
rng = np.random.default_rng(0)
def solve(a, vr):
    best, bc = None, -1
    for _ in range(ITERS):
        j = int(rng.integers(len(vr)))
        if abs(a[j]) < 1e-3: continue
        inl = np.abs(vr - a * (vr[j] / a[j])) < THR
        if inl.sum() > bc: bc, best = int(inl.sum()), inl
    if best is None or bc < MINT: return None
    return float(a[best] @ vr[best] / (a[best] @ a[best]))
vego, ntg, allv, pts = [], [], [], []
for _, _, m in R:
    P = np.array([[p[0], p[1], p[3], p[4]] for p in point_cloud2.read_points(m, field_names=['x', 'y', 'z', 'vrad', 'amplitude'], skip_nans=True)]) if m.width else np.zeros((0, 4))
    if len(P): allv += list(P[:, 2]); pts += [tuple(r) for r in P]
    P = P[P[:, 3] >= AMP_MIN] if len(P) else P
    ntg.append(len(P))
    if len(P) >= MINT:
        th = np.arctan2(P[:, 1], P[:, 0]); v = solve(-K * np.cos(th - PHI), P[:, 2])
        if v is not None: vego.append(v)
odv = [o[2] for o in O]
print(f'=== A: radar speed estimate with the robot standing still ({len(R)} radar frames in {SECS:.0f} s, {len(R)/SECS:.1f}/s)')
print(f'  targets per frame after amplitude >= {AMP_MIN}: median {np.median(ntg):.0f} (min {min(ntg)}, max {max(ntg)}); frames usable (>= {MINT}): {len(vego)}/{len(R)}')
if vego:
    v = np.array(vego)
    print(f'  radar speed: mean {v.mean():+.4f} m/s, std {v.std():.4f}, 95% of frames within +-{np.percentile(np.abs(v), 95):.4f}, worst {np.abs(v).max():.4f} m/s')
    for w in (5, 10):
        if len(v) >= w:
            med = np.array([np.median(v[i:i + w]) for i in range(len(v) - w + 1)])
            print(f'  with a {w}-frame median ({w/10:.1f} s): 95% within +-{np.percentile(np.abs(med), 95):.4f} m/s')
uv = np.unique(np.round(allv, 4))
print(f'  raw vrad values seen: {uv[:12]}{" ..." if len(uv) > 12 else ""}  (step {np.min(np.diff(uv)) if len(uv) > 1 else float("nan"):.4f} m/s)')
print(f'  wheel odometry speed meanwhile: mean {np.mean(odv):+.4f}, max |v| {np.max(np.abs(odv)):.4f} m/s')
print('=== D: message delay (arrival - header stamp)')
for name, L in (('radar', R), ('odom', O)):
    d = np.array([a - s for a, s, *_ in L])
    print(f'  {name:5s}: median {d.median() if hasattr(d, "median") else np.median(d)*1000:8.1f} ms, 5-95% {np.percentile(d, 5)*1000:8.1f} .. {np.percentile(d, 95)*1000:8.1f} ms')
ia = np.diff([a for a, *_ in R]); print(f'  radar arrival gaps: median {np.median(ia)*1000:.0f} ms, max {ia.max()*1000:.0f} ms')
print('=== B: where the radar targets are (picture)')
try:
    tr = buf.lookup_transform('base_footprint', 'radar', rclpy.time.Time(), Duration(seconds=2)).transform
    rx, ry, rz = tr.translation.x, tr.translation.y, tr.translation.z
    Pm = np.array(pts)
    r = np.hypot(Pm[:, 0], Pm[:, 1]); th = np.arctan2(Pm[:, 1], Pm[:, 0])
    rh = np.sqrt(np.maximum(r ** 2 - rz ** 2, 0))                       # slant range -> floor distance (target on the floor)
    X, Y = rx + rh * np.cos(th), ry + rh * np.sin(th)
    SX, SY = [], []
    if S:
        ts = buf.lookup_transform('base_footprint', S[-1].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
        yaw = 2 * math.atan2(ts.rotation.z, ts.rotation.w)
    for s in S[-30:]:
        for i, rr in enumerate(s.ranges):
            if math.isfinite(rr) and s.range_min <= rr <= s.range_max:
                a = s.angle_min + i * s.angle_increment; SX.append(ts.translation.x + rr * math.cos(yaw + a)); SY.append(ts.translation.y + rr * math.sin(yaw + a))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.plot(SX, SY, '.', ms=1.5, color='0.55', label='camera scan (walls etc.)')
    sca = ax.scatter(X, Y, c=Pm[:, 3], s=14, cmap='viridis', label='radar targets (colour = amplitude)')
    plt.colorbar(sca, label='radar amplitude')
    ax.add_patch(plt.Rectangle((-0.498, -0.30), 0.66, 0.60, fill=False, color='red', lw=1.5)); ax.plot([0], [0], 'r+', ms=10)
    for side in (-1, 1): ax.plot([rx, rx + 11 * math.cos(math.radians(50 * side))], [ry, ry + 11 * math.sin(math.radians(50 * side))], 'b:', lw=0.8)
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xlim(-1, 12); ax.set_ylim(-5.5, 5.5)
    ax.set_xlabel('ahead of the wheel axle [m]'); ax.set_ylabel('left [m]'); ax.legend(loc='upper right', fontsize=8)
    ax.set_title('Top view: radar targets vs camera scan (robot = red box)')
    plt.tight_layout(); plt.savefig(OUT, dpi=90)
    near = np.sum(rh < 2.0)
    print(f'  {len(Pm)} radar target points; floor distance median {np.median(rh):.2f} m; {near} points closer than 2 m; picture: {OUT}')
    print(f'  radar sideways spread: {np.percentile(Y, 5):+.2f} .. {np.percentile(Y, 95):+.2f} m (5-95%)' + (f'; camera scan sideways: {np.percentile(SY, 5):+.2f} .. {np.percentile(SY, 95):+.2f} m' if SY else ' (no camera scan)'))
except Exception as e: print('  picture failed:', type(e).__name__, e)
