"""True smallest distance between the robot outline (axle frame: front +0.162, rear -0.498, sides +-0.30) and the person box."""
import math, sys, numpy as np

def _segdist(p, a, b):
    ab = b - a; tt = max(0.0, min(1.0, float(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12)))); return float(np.linalg.norm(p - (a + tt * ab)))
def _overlap(A, B):
    for P in (A, B):
        for i in range(len(P)):
            e = P[(i + 1) % len(P)] - P[i]; n = np.array([-e[1], e[0]])
            pa, pb = A @ n, B @ n
            if pa.max() < pb.min() or pb.max() < pa.min(): return False
    return True
class Polygon:
    def __init__(self, pts): self.P = np.array(pts, float)
    def distance(self, other):
        A, B = self.P, other.P
        if _overlap(A, B): return 0.0
        return min(min(_segdist(p, B[i], B[(i + 1) % len(B)]) for p in A for i in range(len(B))),
                   min(_segdist(p, A[i], A[(i + 1) % len(A)]) for p in B for i in range(len(A))))
csv, plog = sys.argv[1], sys.argv[2]
import os
X0, Y0, YAW0 = float(os.environ.get('SX', 10.203)), float(os.environ.get('SY', 0.318)), float(os.environ.get('SYAW', 0.1187))
C = 0.1187; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20]); PC = END + 4.0 * u + float(os.environ.get('PSIDE', 0.0)) * v
person = Polygon([tuple(PC + a * u + b * v) for a, b in ((0.2, 0.2), (0.2, -0.2), (-0.2, -0.2), (-0.2, 0.2))])
P = np.array([list(map(float, l.split(','))) for l in open(plog) if l.strip()]); t_on = P[P[:, 2] == 1, 0]
B = np.array([list(map(float, l.split(','))) for l in open(csv) if l.strip()])
def along_of(row):
    ox, oy = row[2], row[3]; x = X0 + ox * math.cos(YAW0) - oy * math.sin(YAW0); y = Y0 + ox * math.sin(YAW0) + oy * math.cos(YAW0)
    return (np.array([x, y]) - END) @ u
ab = np.array([along_of(r) for r in B]); bt = B[:, 0]; T0 = P[0, 0]
def err(off):
    tt = P[:, 0] - T0 + off; m = (tt >= bt[0]) & (tt <= bt[-1]); return np.mean(np.abs(np.interp(tt[m], bt, ab) - P[m, 1])) if m.sum() > 10 else 9e9
off = min(np.arange(-5, 5, 0.05), key=err)
act = P[P[:, 2] == 1, 0]
w0, w1 = (act[0] - T0 + off, act[-1] - T0 + off) if len(act) else (1e9, -1e9)
print(f'   (person present {w1 - w0:.0f} s; time alignment error {err(off):.3f} m)')
best = (9.9, None)
for row in B[(bt >= w0) & (bt <= w1)]:
    ox, oy, oyaw = row[2], row[3], row[4]
    x = X0 + ox * math.cos(YAW0) - oy * math.sin(YAW0); y = Y0 + ox * math.sin(YAW0) + oy * math.cos(YAW0); yaw = YAW0 + oyaw
    c, s = math.cos(yaw), math.sin(yaw)
    robot = Polygon([(x + fx * c - fy * s, y + fx * s + fy * c) for fx, fy in ((0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30))])
    d = robot.distance(person)
    if d < best[0]: best = (d, (x, y, math.degrees(yaw)))
print(f'   TRUE smallest distance robot outline <-> person: {best[0]:.2f} m' + ('   *** CONTACT ***' if best[0] <= 0.0 else '   (no contact)'))
