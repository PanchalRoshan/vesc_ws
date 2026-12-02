"""OFFLINE (corrected 2026-11-28): only inside the time Nav2 actually sent moving commands.
stall = wheel asked >= 0.024 duty for the last 0.3 s but ERPM < 60; one-wheel = one wheel's pedal > 0.001, the other 0;
restarts = starts from standstill (incl. after safety STOPs).  usage: start_stats.py BAG"""
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}; D = {k: [] for k in ('L', 'R', 'dl', 'dr', 'ph', 'cm')}
while r.has_next():
    t, d, ts = r.read_next(); s = ts * 1e-9
    if t in ('/sensors/core_left', '/sensors/core_right'): st = deserialize_message(d, get_message(types[t])).state; D['L' if 'left' in t else 'R'].append((s, st.speed))
    elif t == '/commands/motor/duty_cycle/left': D['dl'].append((s, deserialize_message(d, get_message(types[t])).data))
    elif t == '/commands/motor/duty_cycle/right': D['dr'].append((s, deserialize_message(d, get_message(types[t])).data))
    elif t == '/cmd_vel_phys': m = deserialize_message(d, get_message(types[t])); D['ph'].append((s, m.linear.x, m.angular.z))
    elif t == '/collision_monitor_state': D['cm'].append((s, deserialize_message(d, get_message(types[t])).action_type))
A = {k: np.array(v) for k, v in D.items() if v}; P = A['ph']
mv = np.abs(P[:, 1]) > 1e-4; t0, t1 = P[mv, 0].min(), P[mv, 0].max()
starts = int(mv[0]) + int(np.sum(mv[1:] & ~mv[:-1]))
out = []
for side, W, C in (('L', A['L'], A['dl']), ('R', A['R'], A['dr'])):
    W = W[(W[:, 0] >= t0) & (W[:, 0] <= t1)]
    # the pedal the wheel had been asked for during the previous 0.3 s (minimum of |pedal|)
    held = np.array([np.min(np.abs(C[(C[:, 0] > s - 0.3) & (C[:, 0] <= s), 1])) if np.any((C[:, 0] > s - 0.3) & (C[:, 0] <= s)) else 0 for s in W[:, 0]])
    asked = held >= 0.024; stall = asked & (np.abs(W[:, 1]) < 60)
    out.append(f'{side} stalled {stall.sum()}/{asked.sum()} ({stall.sum() / max(asked.sum(), 1) * 100:.1f} %)')
cl = A['dl'][(A['dl'][:, 0] >= t0) & (A['dl'][:, 0] <= t1)]; cr = A['dr'][(A['dr'][:, 0] >= t0) & (A['dr'][:, 0] <= t1)]
n = min(len(cl), len(cr)); one = (np.abs(cl[:n, 1]) > 0.001) != (np.abs(cr[:n, 1]) > 0.001)
stops = int(sum(1 for s, a in A.get('cm', []) if a == 1 and t0 <= s <= t1)); slows = int(sum(1 for s, a in A.get('cm', []) if a == 2 and t0 <= s <= t1))
print(f'drive {t1 - t0:5.1f} s | starts from standstill {starts} | safety STOPs {stops}, SLOWs {slows} | one-wheel-only {one.sum() * 0.05:.1f} s | ' + ' | '.join(out))
