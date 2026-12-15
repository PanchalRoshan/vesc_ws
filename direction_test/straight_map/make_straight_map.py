"""2026-12-14 SIM/TEST ONLY: straighten the corridor map (corridor was 6.8 deg = 0.1187 rad off the map x-axis).
new = R(-C) (old - END) + (EX, 0): x = along + 9.21 (similar numbers as before), y = side (0 = corridor middle, + = left).
Nearest-neighbour resampling (keeps the 3 trinary values). Reads the robot map read-only, writes here.
usage: make_straight_map.py"""
import math, os, numpy as np
SRC = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
C = 0.1187; EX, EY = 9.21, 0.20
raw = open(SRC, 'rb').read(); parts = raw.split(b'\n', 3)
assert parts[0] == b'P5'; W, H = map(int, parts[1].split()); assert int(parts[2]) == 255
img = np.frombuffer(parts[3][:W * H], np.uint8).reshape(H, W)
c, s = math.cos(C), math.sin(C)
def to_new(x, y): dx, dy = x - EX, y - EY; return c * dx + s * dy + EX, -s * dx + c * dy
def to_old(x, y): dx = x - EX; return EX + c * dx - s * y, EY + s * dx + c * y
corners = [to_new(OX + i * W * RES, OY + j * H * RES) for i in (0, 1) for j in (0, 1)]
nx0 = math.floor(min(p[0] for p in corners) / RES) * RES; ny0 = math.floor(min(p[1] for p in corners) / RES) * RES
nx1 = max(p[0] for p in corners); ny1 = max(p[1] for p in corners)
NW, NH = int(math.ceil((nx1 - nx0) / RES)), int(math.ceil((ny1 - ny0) / RES))
cols, rows = np.meshgrid(np.arange(NW), np.arange(NH))
X = nx0 + (cols + 0.5) * RES; Y = ny0 + (NH - 1 - rows + 0.5) * RES       # row 0 = top
xo, yo = to_old(X, Y)
ci = np.floor((xo - OX) / RES).astype(int); ri = H - 1 - np.floor((yo - OY) / RES).astype(int)
ok = (ci >= 0) & (ci < W) & (ri >= 0) & (ri < H)
out = np.full((NH, NW), 205, np.uint8); out[ok] = img[ri[ok], ci[ok]]
open('my_nav_map_corridor_straight.pgm', 'wb').write(b'P5\n%d %d\n255\n' % (NW, NH) + out.tobytes())
open('my_nav_map_corridor_straight.yaml', 'w').write(
    'image: my_nav_map_corridor_straight.pgm\nmode: trinary\nresolution: 0.050\n'
    f'origin: [{nx0:.3f}, {ny0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
    '# 2026-12-14 straightened copy of my_nav_map_corridor_res050 (rotated -0.1187 rad about END (9.21, 0.20) -> y = side)\n')
print('size', NW, NH, 'origin', round(nx0, 3), round(ny0, 3))
# wall check: occupied cells per row band (y) over the corridor x 0..24
occ = out < 50
for yy in (-1.6, -1.55, -1.5, -1.45, 1.45, 1.5, 1.55, 1.6):
    r = NH - 1 - int((yy - ny0) / RES); xs = np.arange(int((0 - nx0) / RES), int((24 - nx0) / RES))
    print(f'y {yy:+.2f}: occupied {occ[r, xs].mean()*100:4.0f}% of x 0..24')
