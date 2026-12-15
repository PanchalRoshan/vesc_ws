"""2026-12-14 SIM: draw a course (scen.py) in corridor coordinates, optionally with robot paths from out/<SCEN>__<TAG>.csv.
usage: plot_course.py SCEN OUT.png [TAG ...]   (paths: csv x,y,yaw are odom from the start -> map via SX,SY,SYAW)"""
import csv, math, subprocess, sys
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
U = 0.1187; EX, EY = 9.21, 0.20
scen, png, tags = sys.argv[1], sys.argv[2], sys.argv[3:]
env = dict(kv.split('=', 1) for kv in subprocess.run(['python3', 'scen.py', 'env', scen], capture_output=True, text=True).stdout.split())
SX, SY, SYAW, GX, GY = (float(env[k]) for k in ('SX', 'SY', 'SYAW', 'GX', 'GY'))
def cor(x, y): return (x - EX) * math.cos(U) + (y - EY) * math.sin(U), -(x - EX) * math.sin(U) + (y - EY) * math.cos(U)
sa, ss = cor(SX, SY); ga, gs = cor(GX, GY)
fig, ax = plt.subplots(figsize=(4.2, 9))
for w in (-1.5, 1.5): ax.plot([w, w], [-0.8, ga - sa + 0.8], 'k', lw=3)
for o in env['OBST'].strip('"').split(';'):
    a, s, z = map(float, o.split(',')[:3])
    ax.add_patch(plt.Rectangle((-s - z / 2, a - z / 2 - sa), z, z, color='0.35'))
def foot(a, s, h, **kw):   # footprint front +0.162 rear -0.498 +-0.30, x = -side (right on the right), y = along from start
    pts = [(0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30), (0.162, 0.30)]
    xs = [-(s + px * math.sin(h) + py * math.cos(h)) for px, py in pts]; ys = [a - sa + px * math.cos(h) - py * math.sin(h) for px, py in pts]
    ax.plot(xs, ys, **kw)
foot(sa, ss, 0, color='tab:blue', lw=1.5); ax.text(-ss + 0.35, -0.3, 'start', color='tab:blue')
ax.plot(-gs, ga - sa, 'r*', ms=14); ax.text(-gs + 0.15, ga - sa, 'goal', color='r')
cols = ['tab:green', 'tab:orange', 'tab:purple', 'tab:brown', 'tab:cyan', 'tab:pink']
for k, t in enumerate(tags):
    try: rows = [list(map(float, r)) for r in csv.reader(open(f'out/{scen}__{t}.csv')) if r and r[0][0].isdigit()]
    except FileNotFoundError: continue
    P = []
    for r in rows:
        x = SX + r[2] * math.cos(SYAW) - r[3] * math.sin(SYAW); y = SY + r[2] * math.sin(SYAW) + r[3] * math.cos(SYAW)
        a, s = cor(x, y); P.append((a, s, SYAW + r[4] - U))
    ax.plot([-p[1] for p in P], [p[0] - sa for p in P], color=cols[k % 6], lw=1.5, label=t)
    for p in P[::40]: foot(*p, color=cols[k % 6], lw=0.4, alpha=0.6)
if tags: ax.legend(loc='upper left', fontsize=7)
ax.set_aspect('equal'); ax.set_xlim(-1.7, 1.7); ax.set_ylim(-0.8, ga - sa + 0.8)
ax.set_xlabel('left  <-  side (m)  ->  right'); ax.set_ylabel('distance from start (m)'); ax.set_title(scen, fontsize=9)
ax.grid(alpha=0.3); plt.tight_layout(); plt.savefig(png, dpi=110)
