"""OFFLINE: the first seconds of a Nav2 start in 0.1 s steps (pedal sent, VESC duty, wheel ERPM, current, odom).
usage: start_check.py BAG [SECONDS]"""
import sys, time, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]), rosbag2_py.ConverterOptions('', ''))
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5
types = {t.name: t.type for t in r.get_all_topics_and_types()}
D = {k: [] for k in ('L', 'R', 'dl', 'dr', 'ph', 'od', 'cm')}
while r.has_next():
    t, d, ts = r.read_next(); s = ts * 1e-9
    if t in ('/sensors/core_left', '/sensors/core_right'):
        st = deserialize_message(d, get_message(types[t])).state; D['L' if 'left' in t else 'R'].append((s, st.speed, st.current_motor, st.duty_cycle))
    elif t == '/commands/motor/duty_cycle/left': D['dl'].append((s, deserialize_message(d, get_message(types[t])).data))
    elif t == '/commands/motor/duty_cycle/right': D['dr'].append((s, deserialize_message(d, get_message(types[t])).data))
    elif t == '/cmd_vel_phys': m = deserialize_message(d, get_message(types[t])); D['ph'].append((s, m.linear.x, m.angular.z))
    elif t == '/odom': m = deserialize_message(d, get_message(types[t])); D['od'].append((s, m.twist.twist.linear.x, m.twist.twist.angular.z))
    elif t == '/collision_monitor_state': m = deserialize_message(d, get_message(types[t])); D['cm'].append((s, m.action_type))
A = {k: np.array(v) for k, v in D.items() if v}
P = A['ph']; mv = np.nonzero(np.abs(P[:, 1]) > 1e-4)[0]
T = lambda s: time.strftime('%H:%M:%S', time.localtime(s)) + f'.{int(round((s % 1) * 100)):02d}'
starts = [mv[0]] + [j for a, j in zip(mv, mv[1:]) if j != a + 1]          # every start from standstill
print(f'Nav2 moving commands from {T(P[mv[0],0])} to {T(P[mv[-1],0])}; starts from standstill: {len(starts)} at', ', '.join(T(P[j, 0]) for j in starts))
print('safety monitor:', [(T(s), ['ok', 'STOP', 'SLOW'][int(a)]) for s, a in A.get('cm', np.zeros((0, 2)))][:10])
t0 = P[starts[0], 0]
print('  t[s]  Nav2 v / w        | pedal sent L / R  | VESC duty L / R   | wheel ERPM L / R | motor A L / R | odom v')
for k in np.arange(-0.1, SECS, 0.1):
    tt = t0 + k; i = lambda X: max(np.searchsorted(X[:, 0], tt) - 1, 0)
    ph = P[i(P)]; dl = A['dl'][i(A['dl']), 1]; dr = A['dr'][i(A['dr']), 1]; L = A['L'][i(A['L'])]; R = A['R'][i(A['R'])]; od = A['od'][i(A['od'])]
    print(f' {k:+4.1f}  {ph[1]:+.3f} / {ph[2]:+.3f}  | {dl:+.4f} / {dr:+.4f} | {L[3]:+.4f} / {R[3]:+.4f} | {L[1]:+5.0f} / {R[1]:+5.0f}   | {abs(L[2]):4.1f} / {abs(R[2]):4.1f}   | {od[1]:+.3f}')
# stall count over the whole drive: a wheel commanded >= 0.024 duty but ERPM < 60
for side, Wd, Dc in (('left', A['L'], A['dl']), ('right', A['R'], A['dr'])):
    cmd = np.interp(Wd[:, 0], Dc[:, 0], Dc[:, 1]); asked = np.abs(cmd) >= 0.024
    stall = asked & (np.abs(Wd[:, 1]) < 60)
    print(f'{side}: samples asked to move {asked.sum()}, of those STALLED (ERPM<60) {stall.sum()} ({stall.sum() / max(asked.sum(), 1) * 100:.0f} %)')
