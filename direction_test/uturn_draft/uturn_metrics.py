"""SIM metrics for one run.  usage: uturn_metrics.py BASE_CSV X0 Y0 YAW0 GYAW
BASE_CSV rows: t, v_cmd, x, y, yaw (odom frame, every 0.2 s) from fake_base.py (drift -0.03 rad/s while moving)."""
import math, os, sys, numpy as np
from scipy import ndimage
R = np.array([list(map(float, l.split(','))) for l in open(sys.argv[1]) if l.strip()])
X0, Y0, YAW0, GYAW = map(float, sys.argv[2:6])
MAPF = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm'); OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAPF, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split()); IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)[::-1]
DW = ndimage.distance_transform_edt(IMG >= 100) * RES
x = X0 + R[:, 2] * math.cos(YAW0) - R[:, 3] * math.sin(YAW0); y = Y0 + R[:, 2] * math.sin(YAW0) + R[:, 3] * math.cos(YAW0); yaw = YAW0 + R[:, 4]
FP = [(0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30)]
def outline(px, py, th, n=12):
    pts = []
    for (ax, ay), (bx, by) in zip(FP, FP[1:] + FP[:1]):
        for k in range(n):
            fx, fy = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            pts.append((px + fx * math.cos(th) - fy * math.sin(th), py + fx * math.sin(th) + fy * math.cos(th)))
    return pts
clear = []
for px, py, th in zip(x, y, yaw):
    d = [DW[int((qy - OY) / RES), int((qx - OX) / RES)] for qx, qy in outline(px, py, th)]
    clear.append(min(d))
clear = np.array(clear)
dt = np.diff(R[:, 0]); dyaw = (np.diff(R[:, 4]) + math.pi) % (2 * math.pi) - math.pi
v = R[1:, 1]; w = dyaw / np.maximum(dt, 1e-3); w = np.where(np.abs(v) > 0.02, w + 0.03, w)   # remove the fake drift
inner = np.where(w >= 0, v - w * 0.267, v + w * 0.267); outer = np.where(w >= 0, v + w * 0.267, v - w * 0.267)
turn = (np.abs(w) >= 0.10) & (v > 0.01)
head = (yaw[-1] - GYAW + math.pi) % (2 * math.pi) - math.pi
print(f'   end heading vs goal heading: {math.degrees(head):+.0f} deg | closest outline-to-wall: {clear.min():.2f} m | reversing {np.sum(R[:,1] < -0.01) * 0.2:.0f} s')
if turn.any():
    print(f'   while TURNING ({turn.sum() * 0.2:.0f} s): speed {np.median(v[turn]):.3f} m/s, turn {np.median(np.abs(w[turn])):.2f} rad/s | inner wheel min {inner[turn].min():+.3f}, median {np.median(inner[turn]):+.3f} m/s; '
          f'below 0.03 (no kick) {np.mean(inner[turn] < 0.03) * 100:.0f} %, below 0.09 (under the smooth level) {np.mean(inner[turn] < 0.09) * 100:.0f} %')
else:
    print('   no turning segments')
