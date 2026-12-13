"""OFFLINE: watch-only (dry run) analysis per goal: slip + what the IT2 FLC WOULD cut (delta_d) by phase; cruise duty from crk CSV for scale.
usage: dry_ana.py FLC_CSV CRK_CSV 'HH:MM:SS-HH:MM:SS' ..."""
import sys, datetime, numpy as np, collections
day = datetime.date.today(); ts = lambda h: datetime.datetime.combine(day, datetime.time.fromisoformat(h)).timestamp()
F = np.genfromtxt(sys.argv[1], delimiter=',', skip_header=1)   # t, v, w, radar, slip, dd, ddmax
wins = [tuple(map(ts, w.split('-'))) for w in sys.argv[3:]]
lo, hi = min(a for a, b in wins) - 2, max(b for a, b in wins) + 2
D = collections.defaultdict(list)
for line in open(sys.argv[2]):
    p = line.rstrip().split(',')
    if len(p) != 5 or p[0] not in ('dl', 'dr'): continue
    try: t = float(p[1])
    except ValueError: continue
    if lo <= t <= hi: D[p[0]].append((t, float(p[2])))
dl = np.array(D['dl']); dr = np.array(D['dr'])
def duty_at(t):
    i = np.searchsorted(dl[:, 0], t); j = np.searchsorted(dr[:, 0], t)
    return (abs(dl[min(i, len(dl)-1), 1]) + abs(dr[min(j, len(dr)-1), 1])) / 2
allp = collections.defaultdict(list)
for k, (a, b) in enumerate(wins, 1):
    X = F[(F[:, 0] >= a) & (F[:, 0] <= b + 1.5)]
    t, v, w, r, s, dd, ddm = X.T
    mv = np.abs(v) > 0.03
    t0 = t[mv][0] if mv.any() else a; t1 = t[mv][-1] if mv.any() else b
    ph = np.full(len(t), 'stand', dtype=object)
    ph[(np.abs(v) < 0.05) & (np.abs(w) > 0.15)] = 'spin'
    ph[(np.abs(v) >= 0.05) & (np.abs(v) < 0.30)] = 'slow/curve'
    ph[(np.abs(v) >= 0.30)] = 'cruise'
    ph[(t >= t0) & (t <= t0 + 2.0) & (np.abs(v) >= 0.05)] = 'start 2s'
    ph[(t >= t1 - 2.0) & (t <= t1) & (np.abs(v) >= 0.05)] = 'stop 2s'
    print(f'GOAL {k} {datetime.datetime.fromtimestamp(a):%H:%M:%S}-{datetime.datetime.fromtimestamp(b):%H:%M:%S}: moving {t1-t0:.0f} s')
    for p in ('start 2s', 'cruise', 'slow/curve', 'spin', 'stop 2s'):
        m = ph == p
        if m.sum() < 3: continue
        cr = m & (np.abs(v) > 0.05) & np.isfinite(r)
        ratio = np.median(r[cr] / v[cr]) if cr.sum() > 2 else float('nan')
        duty = np.median([duty_at(x) for x in t[m]])
        act = ddm[m] > 0.0005
        print(f'   {p:10s} {m.sum()/10:4.1f} s | wheel v {np.median(np.abs(v[m])):.2f} | radar/wheel {ratio:.2f} | slip median {np.median(s[m]):+.2f} max {np.max(s[m]):+.2f} | '
              f'FLC would cut: {100*act.mean():3.0f} % of the time, max {np.max(ddm[m]):.3f} duty (duty now {duty:.3f} -> {100*np.max(ddm[m])/max(duty,1e-3):3.0f} %)')
        for q in ('slip', 'dd', 'ratio'): pass
        allp[p].append((m.sum(), act.sum(), np.max(ddm[m])))
print('ALL GOALS: ' + ' | '.join(f'{p}: cut {100*sum(x[1] for x in L)/max(1,sum(x[0] for x in L)):.0f} % of time, max {max(x[2] for x in L):.3f}' for p, L in allp.items()))
