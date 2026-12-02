"""SIM metrics for one run with fake_base_drag.py.  usage: uturn_metrics_drag.py BASE_CSV X0 Y0 YAW0 GYAW
BASE_CSV rows: t, v_cmd, x, y, yaw, w_cmd, v_real, w_real (every 0.2 s).
Inner wheel = what Nav2 ASKS (v_cmd - 0.267*|w_cmd|): that is what twist_to_duty turns into a pedal on the real robot."""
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
clear = np.array([min(DW[int((qy - OY) / RES), int((qx - OX) / RES)] for qx, qy in outline(px, py, th)) for px, py, th in zip(x, y, yaw)])
v, w, vr, wr = R[:, 1], R[:, 5], R[:, 6], R[:, 7] + np.where(np.abs(R[:, 6]) > 0.02, 0.03, 0.0)   # real w without the fake drift
inner = v - np.abs(w) * 0.267
turn = (np.abs(w) >= 0.10) & (v > 0.01)
head = (yaw[-1] - GYAW + math.pi) % (2 * math.pi) - math.pi
print(f'   end heading vs goal heading: {math.degrees(head):+.0f} deg | closest outline-to-wall: {clear.min():.2f} m | reversing {np.sum(v < -0.01) * 0.2:.0f} s')
if turn.any():
    rr = vr[turn] / np.maximum(np.abs(wr[turn]), 1e-3); rc = v[turn] / np.abs(w[turn])
    print(f'   while TURNING ({turn.sum() * 0.2:.0f} s): asked speed {np.median(v[turn]):.3f} m/s, turn {np.median(np.abs(w[turn])):.2f} rad/s (asked radius median {np.median(rc):.2f} m, REAL {np.median(rr):.2f} m)')
    print(f'   inner wheel ASKED: min {inner[turn].min():+.3f}, median {np.median(inner[turn]):+.3f} m/s | below 0.03 (no kick) {np.mean(inner[turn] < 0.03) * 100:.0f} %, '
          f'below 0.093 (untested on the robot = crrrk risk) {np.mean(inner[turn] < 0.093) * 100:.0f} % ({np.sum(inner[turn] < 0.093) * 0.2:.1f} s)')
else:
    print('   no turning segments')
