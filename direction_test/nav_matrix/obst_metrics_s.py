# 2026-12-14 COPY for the STRAIGHTENED map (direction_test/straight_map): corridor along x, y = side
"""SIM ONLY: obstacle-pass metrics. usage: obst_metrics.py BASE_CSV NAV_LOG   (env SX SY SYAW OBST)
true smallest gap robot outline <-> each obstacle, contact, standstill times (robot not moving while driving the goal)."""
import math, os, sys, numpy as np
sys.path.insert(0, os.path.expanduser('~/vesc_ws/direction_test/g_draft'))
C = 0.0; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.0])
X0, Y0, YAW0 = float(os.environ.get('SX', 10.203)), float(os.environ.get('SY', 0.318)), float(os.environ.get('SYAW', 0.1187))
OB = [tuple(map(float, o.split(','))) for o in os.environ.get('OBST', '').split(';') if o.strip()]
def segd(p, a, b):
    ab = b - a; t = max(0.0, min(1.0, float(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12)))); return float(np.linalg.norm(p - (a + t * ab)))
def overlap(A, B):
    for P in (A, B):
        for i in range(len(P)):
            e = P[(i + 1) % len(P)] - P[i]; n = np.array([-e[1], e[0]]); pa, pb = A @ n, B @ n
            if pa.max() < pb.min() or pb.max() < pa.min(): return False
    return True
def pdist(A, B):
    if overlap(A, B): return 0.0
    return min(min(segd(p, B[i], B[(i + 1) % len(B)]) for p in A for i in range(len(B))), min(segd(p, A[i], A[(i + 1) % len(A)]) for p in B for i in range(len(A))))
R = np.array([list(map(float, l.split(','))) for l in open(sys.argv[1]) if l.strip()])
x = X0 + R[:, 2] * math.cos(YAW0) - R[:, 3] * math.sin(YAW0); y = Y0 + R[:, 2] * math.sin(YAW0) + R[:, 3] * math.cos(YAW0); yaw = YAW0 + R[:, 4]
FP = [(0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30)]
along = (np.stack([x, y], 1) - END) @ u
parts = []
for k, (a, sd, sz, ap) in enumerate(OB):
    pc = END + a * u + sd * v; h = sz / 2
    box = np.array([pc + p * u + q * v for p, q in ((h, h), (h, -h), (-h, -h), (-h, h))])
    seen = np.maximum.accumulate(along >= ap)
    g = [pdist(np.array([(px + fx * math.cos(th) - fy * math.sin(th), py + fx * math.sin(th) + fy * math.cos(th)) for fx, fy in FP]), box)
         for px, py, th, s_ in zip(x, y, yaw, seen) if s_]
    parts.append(f'obst{k + 1} ({a:.1f},{sd:+.2f},{sz:.2f}) gap {min(g):.2f} m' if g else f'obst{k + 1} never appeared')
moving = (np.abs(R[:, 6]) > 0.02) | (np.abs(R[:, 7]) > 0.05)
started = np.argmax(moving) if moving.any() else len(R)
still = ~moving; still[:started] = False
last = len(R) - 1 - np.argmax(moving[::-1]) if moving.any() else 0; still[last + 1:] = False
runs, cur = [], 0
for s_ in still:
    if s_: cur += 1
    else:
        if cur: runs.append(cur)
        cur = 0
runs = [r * 0.2 for r in runs]
print('   ' + ' | '.join(parts))
print(f'   standing still while on the way: total {sum(runs):.1f} s, longest {max(runs) if runs else 0:.1f} s, reversing {np.sum(R[:, 6] < -0.01) * 0.2:.0f} s')
L = open(sys.argv[2]).read()
print(f'   stops {L.count("Robot to stop")}, slowdowns {L.count("Robot to slowdown")}, progress failures {L.count("Failed to make progress")}, '
      f'collision-ahead {L.count("detected collision ahead")}, back-ups {L.count("Running backup")}, waits {L.count("Running wait")}')
