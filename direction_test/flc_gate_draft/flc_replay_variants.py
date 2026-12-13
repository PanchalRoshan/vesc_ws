"""usage: python3 flc_replay_variants.py data/flc_dry_1213.csv data/crk_dry.csv
OFFLINE replay (2026-12-13): today's watch-only data through the REAL IT2-FLC math (it2_flc_node.it2_membership + its rule base,
live params from ros2 param dump), unchanged vs. variant gates:
  A  = slip counts as 0 while the wheel speed (odom |v|) < 0.33 m/s
  C  = slip counts only after it stayed >= 0.05 for >= 0.3 s without a break
  AC = both.  Validation: 'orig' replay must match the logged /flc/delta_d."""
import sys, math, datetime, numpy as np
sys.path.insert(0, '/home/roshan/vesc_ws/src/sabby_robby_hardware/ros2_vesc_drv/ros2_vesc_drv')
import it2_flc_node as F
P = dict(s_mf={'Z': [0, 0, 0.15], 'S': [0.05, 0.2, 0.4], 'Md': [0.3, 0.5, 0.7], 'Lg': [0.6, 1.0, 1.0]},
         w_mf={'Lo': [0, 0, 0.4], 'Me': [0.25, 0.5, 0.75], 'Hi': [0.6, 1.0, 1.0]}, fou_s=0.25, fou_w=0.1,
         y={'MA': 0.0, 'RS': 0.33, 'RM': 0.66, 'RA': 1.0}, dd_max=0.05, max_w=6.9, deadband=0.02)
RULES = {("Z", "Lo"): "MA", ("Z", "Me"): "MA", ("Z", "Hi"): "MA", ("S", "Lo"): "MA", ("S", "Me"): "RS", ("S", "Hi"): "RS",
         ("Md", "Lo"): "RS", ("Md", "Me"): "RM", ("Md", "Hi"): "RM", ("Lg", "Lo"): "RM", ("Lg", "Me"): "RA", ("Lg", "Hi"): "RA"}
def delta_d(s, erpm_l, erpm_r):          # same steps as IT2FLC._delta_d (it2_flc_node.py:243-278)
    s = max(0.0, min(1.0, s))
    if s < P['deadband']: return 0.0
    wo = 0.5 * (abs(erpm_l) + abs(erpm_r)) / F.POLE_DIV / F.GEAR * 2 * math.pi / 60
    w = max(0.0, min(1.0, wo / P['max_w']))
    su = {k: F.it2_membership(s, P['s_mf'][k], P['fou_s']) for k in P['s_mf']}
    wu = {k: F.it2_membership(w, P['w_mf'][k], P['fou_w']) for k in P['w_mf']}
    num = den = 0.0
    for (ss, ws), out in RULES.items():
        fu = min(su[ss][0], wu[ws][0]); fl = min(su[ss][1], wu[ws][1]); yi = P['y'][out]
        num += yi * fu + yi * fl; den += fu + fl
    return 0.0 if den < F.EPS else max(0.0, min(1.0, num / den)) * P['dd_max']
X = np.genfromtxt(sys.argv[1], delimiter=',', skip_header=1)      # t, v, w, radar, slip, dd, ddmax
C = {k: [] for k in ('cl', 'cr', 'dl', 'dr')}
for line in open(sys.argv[2]):
    p = line.split(','); C[p[0]].append((float(p[1]), float(p[2])))
C = {k: np.array(v) for k, v in C.items()}
at = lambda k, t: C[k][min(np.searchsorted(C[k][:, 0], t), len(C[k]) - 1), 1]
day = datetime.date.today(); ts = lambda h: datetime.datetime.combine(day, datetime.time.fromisoformat(h)).timestamp()
W = [(ts(a), ts(b)) for a, b in (('14:19:12', '14:19:33'), ('14:19:44', '14:20:22'), ('14:20:33', '14:21:04'), ('14:21:09', '14:21:40'))]
m = np.zeros(len(X), bool)
for a, b in W: m |= (X[:, 0] >= a) & (X[:, 0] <= b)
X = X[m]
t, v, s, dd_log = X[:, 0], np.abs(X[:, 1]), X[:, 4], X[:, 5]
el = np.array([at('cl', x) for x in t]); er = np.array([at('cr', x) for x in t]); duty = np.array([(abs(at('dl', x)) + abs(at('dr', x))) / 2 for x in t])
run = np.zeros(len(t))                       # how long slip has stayed >= 0.05 (C)
for i in range(1, len(t)):
    run[i] = run[i-1] + (t[i] - t[i-1]) if (s[i] >= 0.05 and t[i] - t[i-1] < 0.25) else 0.0
gA = v >= 0.33; gC = run >= 0.3
V = {'orig': s, 'A': np.where(gA, s, 0.0), 'C': np.where(gC, s, 0.0), 'AC': np.where(gA & gC, s, 0.0)}
R = {k: np.array([delta_d(x, a, b) for x, a, b in zip(sv, el, er)]) for k, sv in V.items()}
print(f'validation: replay orig vs logged /flc/delta_d: median |diff| {np.median(np.abs(R["orig"]-dd_log)):.5f}, 99 % {np.percentile(np.abs(R["orig"]-dd_log), 99):.5f}, max logged {dd_log.max():.4f} replay {R["orig"].max():.4f}')
phases = {'cruise >= 0.30 m/s': v >= 0.30, 'slow 0.05-0.30 m/s': (v >= 0.05) & (v < 0.30), 'all moving': v >= 0.05}
print(f'{"":20s}' + ''.join(f'| {k:^30s}' for k in V))
for pn, pm in phases.items():
    row = f'{pn:20s}'
    for k in V:
        d = R[k][pm]; rel = d / np.maximum(duty[pm], 1e-3)
        row += f'| cut {100*np.mean(d > 0.0005):3.0f} %t, {np.sum(d > 0.0005)/10:4.1f} s, max {100*rel.max():3.0f} % '
    print(row)
for k in ('A', 'C', 'AC'):
    left = t[R[k] > 0.0005]
    print(f'{k}: remaining cut moments ({len(left)} x 0.1 s): ' + ' '.join(sorted(set(datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S') for x in left))))

# ---- part 2: radar-lag fixes. Recompute slip like slip_estimator (s = (vw - vr)/max(|vw|,|vr|), EMA 0.4) from the logged radar speed,
# with the wheel speed DELAYED by tau (= radar latency matching); validate tau=0 against the logged slip.
r = X[:, 3]
def slip_from(vw):
    out = np.zeros(len(vw)); e = 0.0
    for i in range(len(vw)):
        if abs(r[i]) < 0.05 and abs(vw[i]) < 0.05: raw = 0.0
        else: raw = (vw[i] - r[i]) / max(abs(vw[i]), abs(r[i]), 1e-9)
        e = 0.4 * raw + 0.6 * e; out[i] = e
    return out
def delayed(tau): return np.interp(t - tau, t, v)
s0 = slip_from(v); kk = v >= 0.05
print(f'\nvalidation part 2: recomputed slip (no delay) vs logged slip while moving: median |diff| {np.median(np.abs(s0[kk]-s[kk])):.3f}, corr {np.corrcoef(s0[kk], s[kk])[0,1]:.2f}')
hold = np.zeros(len(t))
for i in range(1, len(t)): hold[i] = hold[i-1] + (t[i]-t[i-1]) if (v[i] >= 0.33 and t[i]-t[i-1] < 0.25) else 0.0
V2 = {'A (v>=0.33)': np.where(v >= 0.33, s, 0.0), 'AH (v>=0.33 for 1 s)': np.where(hold >= 1.0, s, 0.0)}
for tau in (0.3, 0.4, 0.5):
    vd = delayed(tau); sl = slip_from(vd)
    V2[f'L{tau} (lag-matched, vd>=0.33)'] = np.where(vd >= 0.33, sl, 0.0)
R2 = {k: np.array([delta_d(x, a, b) for x, a, b in zip(sv, el, er)]) for k, sv in V2.items()}
for k in V2:
    d = R2[k]; rel = d / np.maximum(duty, 1e-3); big = d > 0.005
    print(f'{k:32s}: cuts {np.sum(d > 0.0005)/10:4.1f} s (of {np.sum(v >= 0.05)/10:.0f} s moving), cuts > 0.005 duty {np.sum(big)/10:4.1f} s, max {100*rel.max():3.0f} % of duty | big at: ' +
          ' '.join(sorted(set(datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S') for x in t[big]))))
print()
for db in (0.02, 0.05):
    P['deadband'] = db
    d = np.array([delta_d(x, a, b) for x, a, b in zip(np.where(hold >= 1.0, s, 0.0), el, er)]); rel = d / np.maximum(duty, 1e-3)
    print(f'AH + slip_deadband {db:.2f}: cuts {np.sum(d > 0.0005)/10:4.1f} s, cuts > 0.005 duty {np.sum(d > 0.005)/10:.1f} s, median cut while cutting {np.median(rel[d > 0.0005])*100 if (d > 0.0005).any() else 0:.0f} %, max {100*rel.max():.0f} % of duty')

# ---- part 3: T1-FLC on the same data (t1_flc_node._delta_d math: tri() memberships, min t-norm, weighted average; same launch dd_max/max_w)
sys.path.insert(0, '/home/roshan/vesc_ws/src/sabby_robby_hardware/ros2_vesc_drv/ros2_vesc_drv')
import t1_flc_node as T
def delta_d_t1(s, erpm_l, erpm_r, deadband=0.02):
    s = max(0.0, min(1.0, s))
    if s < deadband: return 0.0
    wo = 0.5 * (abs(erpm_l) + abs(erpm_r)) / T.POLE_DIV / T.GEAR * 2 * math.pi / 60
    w = max(0.0, min(1.0, wo / P['max_w']))
    ms = {k: T.tri(s, *P['s_mf'][k]) for k in P['s_mf']}; mw = {k: T.tri(w, *P['w_mf'][k]) for k in P['w_mf']}
    num = den = 0.0
    for (ss, ws), out in RULES.items():
        f = min(ms[ss], mw[ws])
        if f <= 0: continue
        num += f * P['y'][out]; den += f
    return 0.0 if den < F.EPS else max(0.0, min(1.0, num / den)) * P['dd_max']
P['deadband'] = 0.02
print('\nT1 vs IT2 on the same normal-floor drives (watch-only data, live settings dd_max 0.05):')
for name, sv, db in (('no fix', s, 0.02), ('AH + deadband 0.05', np.where(hold >= 1.0, s, 0.0), 0.05)):
    P['deadband'] = db
    d2 = np.array([delta_d(x, a, b) for x, a, b in zip(sv, el, er)]); d1 = np.array([delta_d_t1(x, a, b, db) for x, a, b in zip(sv, el, er)])
    for lab, d in (('IT2', d2), ('T1 ', d1)):
        rel = d / np.maximum(duty, 1e-3)
        print(f'  {name:20s} {lab}: cuts {np.sum(d > 0.0005)/10:4.1f} s, > 0.005 duty {np.sum(d > 0.005)/10:4.1f} s, mean cut while moving {100*np.mean(rel[v >= 0.05]):4.1f} %, max {100*rel.max():3.0f} % of duty, cut jumpiness (std of change per 0.1 s) {np.std(np.diff(d))*1000:.2f} m-duty')
