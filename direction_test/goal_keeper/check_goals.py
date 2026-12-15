"""Clearance of the sim scenario goals/starts and the real near-wall goals (offline, the real clean map)."""
import math, sys, yaml, numpy as np
sys.path.insert(0, '/home/roshan/vesc_ws/direction_test/goal_keeper'); sys.path.insert(0, '/home/roshan/vesc_ws/direction_test/nav_matrix')
from goal_core import ClearanceMap, clearance, centre_distance, adjust_goal
from PIL import Image
M = '/home/roshan/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/'
meta = yaml.safe_load(open(M + 'my_nav_map_corridor_res050.yaml'))
img = np.array(Image.open(M + meta['image']))
occ = (255 - img.astype(float)) / 255.0
data = np.where(occ > meta['occupied_thresh'], 100, np.where(occ < meta['free_thresh'], 0, -1))[::-1]   # row 0 = bottom
h, w = data.shape
cm = ClearanceMap(data.ravel(), w, h, meta['resolution'], meta['origin'][0], meta['origin'][1])
def load_scen():
    src = open('/home/roshan/vesc_ws/direction_test/nav_matrix/scen.py').read().split("if sys.argv[1] == 'list'")[0]
    g = {}; exec(src, g); return g['S'], g['P']
S, P = load_scen()
if __name__ == '__main__':
    print('name                     | goal clear | goal centre | start clear')
    for k, (st, gl, ob, tmo) in S.items():
        gx, gy, gyaw = P(*gl); sx, sy, syaw = P(*st)
        print(f'{k:24s} | {clearance(cm, gx, gy, gyaw):9.2f}  | {centre_distance(cm, gx, gy):9.2f}   | {clearance(cm, sx, sy, syaw):6.2f}')
    for name, (x, y, yaw) in {'RW goal 16:12 (11.21,1.54)': (11.21, 1.54, 3.26), 'RW mirror goal (11.47,-0.628)': (11.47, -0.628, 3.26),
                               'RW start 16:12 (18.46,2.37)': (18.46, 2.37, 0.1396), 'RW mirror start (18.71,0.265)': (18.71, 0.265, 0.2060),
                               'first goal 16:06 (19.16,2.58)': (19.16, 2.58, 0.1187)}.items():
        print(f'{name:30s} clear {clearance(cm, x, y, yaw):.2f} centre {centre_distance(cm, x, y):.2f}')
    print('\nadjust_goal (spin-safe = centre >= 0.681 m):')
    import time
    tests = {k: P(*v[1]) for k, v in S.items()}
    tests.update({'RW goal 16:12': (11.21, 1.54, 3.26), 'RW mirror goal': (11.47, -0.628, 3.26), 'first goal 16:06': (19.16, 2.58, 0.1187)})
    for k, (x, y, yaw) in tests.items():
        t = time.time(); r = adjust_goal(cm, x, y, yaw); dt = time.time() - t
        if r['moved'] > 0 or k.startswith(('RW', 'first')):
            print(f"{k:24s} ({x:.2f},{y:.2f}) -> ({r['x']:.2f},{r['y']:.2f}) moved {r['moved']:.2f} m tier {r['tier']} | outline {r['clear_before']:.2f}->{r['clear_after']:.2f} centre {r['centre_before']:.2f}->{r['centre_after']:.2f} | {dt*1000:.0f} ms")
