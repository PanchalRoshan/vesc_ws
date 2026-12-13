"""2026-12-13: one line per scenario: result, time, stuck/standing, back-ups, min wall clearance (footprint), obstacle gaps, final error.
usage: summary.py TAG [TAG2 ...]"""
import sys, re, glob, math, os, subprocess
import numpy as np
M = os.path.dirname(os.path.abspath(__file__)); U = 0.1187; EX, EY = 9.21, 0.20
FP = [(0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30)]
names = subprocess.run(['python3', f'{M}/scen.py', 'list'], capture_output=True, text=True).stdout.split()
def env(n):
    e = subprocess.run(['python3', f'{M}/scen.py', 'env', n], capture_output=True, text=True).stdout
    return {k: v.strip('"') for k, v in re.findall(r'(\w+)=("[^"]*"|\S+)', e)}
for tag in sys.argv[1:]:
    print(f'===== {tag}')
    for n in names:
        lf = f'{M}/logs/{n}__{tag}.log'
        if not os.path.exists(lf): continue
        L = open(lf).read()
        m = re.search(r'\]: (\w+)\s+(\d+)s', L); res, tt = (m.group(1), int(m.group(2))) if m else ('?', 0)
        still = re.search(r'standing still while on the way: total ([\d.]+) s', L); bu = re.search(r'back-ups (\d+)', L)
        gaps = re.findall(r'gap ([\d.-]+) m', L); miss = re.search(r'final TRUE miss ([\d.]+) m', L)
        e = env(n); sx, sy, syaw = float(e['SX']), float(e['SY']), float(e['SYAW'])
        wall = float('nan'); fin = ''
        cf = f'{M}/out/{n}__{tag}.csv'
        if os.path.exists(cf):
            try:
                X = np.genfromtxt(cf, delimiter=',')
                X = X[np.isfinite(X).all(axis=1)] if X.ndim == 2 else X
                ox, oy, oyaw = X[:, 2], X[:, 3], X[:, 4]
                mx = sx + ox * math.cos(syaw) - oy * math.sin(syaw); my = sy + ox * math.sin(syaw) + oy * math.cos(syaw); myaw = syaw + oyaw
                worst = 9.0
                for cx, cy in FP:
                    px = mx + cx * np.cos(myaw) - cy * np.sin(myaw); py = my + cx * np.sin(myaw) + cy * np.cos(myaw)
                    side = -(px - EX) * math.sin(U) + (py - EY) * math.cos(U); along = (px - EX) * math.cos(U) + (py - EY) * math.sin(U)
                    worst = min(worst, np.min(1.5 - np.abs(side)), np.min(24.1 - along))
                wall = worst
            except Exception as ex: fin = f'(csv err {ex})'
        flag = 'OK ' if res == 'SUCCEEDED' else 'BAD'
        print(f'{flag} {n:26s} {res:9s} {tt:4d} s | standing {float(still.group(1)) if still else -1:5.1f} s | back-ups {bu.group(1) if bu else "?"} | '
              f'min wall clearance {wall:+.2f} m | obst gaps {",".join(gaps) if gaps else "-":14s} | miss {miss.group(1) if miss else "?"} {fin}')
