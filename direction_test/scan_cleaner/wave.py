"""waviness of a simulated drive: sideways deviation from the start->goal line and how often it changes direction
usage: wave.py BASE_CSV X0 Y0 YAW0 GX GY"""
import math, sys, numpy as np
rows = np.array([list(map(float, l.split(','))) for l in open(sys.argv[1]) if l.strip()])
X0, Y0, YAW0, GX, GY = map(float, sys.argv[2:7])
x = X0 + rows[:, 2] * math.cos(YAW0) - rows[:, 3] * math.sin(YAW0); y = Y0 + rows[:, 2] * math.sin(YAW0) + rows[:, 3] * math.cos(YAW0)
h = math.atan2(GY - Y0, GX - X0); lat = -(x - X0) * math.sin(h) + (y - Y0) * math.cos(h)
mv = np.abs(rows[:, 1]) > 0.01; l = lat[mv]
swings = 0
if len(l) > 3:
    ext = l[0]; dirn = 0
    for v in l[1:]:
        if dirn >= 0 and v < ext - 0.03: swings += dirn > 0; dirn = -1; ext = v
        elif dirn <= 0 and v > ext + 0.03: swings += dirn < 0; dirn = 1; ext = v
        elif (dirn >= 0 and v > ext) or (dirn <= 0 and v < ext): ext = v
print(f'   sideways off the straight line: {l.min() if len(l) else 0:+.2f} .. {l.max() if len(l) else 0:+.2f} m, direction swings (>3 cm): {swings}')
