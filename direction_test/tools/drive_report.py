"""OFFLINE report of one recorded drive (bag from record_run.sh).
usage: drive_report.py BAG"""
import math, sys, time
from collections import Counter
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1]), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
D = {k: [] for k in ('/cmd_vel_phys', '/cmd_vel_smoothed', '/collision_monitor_state', '/odom', '/radar/twist', '/plan', '/amcl_pose', '/goal_pose')}
while r.has_next():
    t, data, ts = r.read_next()
    if t not in D: continue
    m = deserialize_message(data, get_message(types[t])); s = ts * 1e-9
    if t in ('/cmd_vel_phys', '/cmd_vel_smoothed'):
        tw = m.twist if hasattr(m, 'twist') else m; D[t].append((s, tw.linear.x, tw.angular.z))
    elif t == '/collision_monitor_state': D[t].append((s, m.action_type, m.polygon_name))
    elif t == '/odom': D[t].append((s, m.twist.twist.linear.x, m.twist.twist.angular.z))
    elif t == '/radar/twist': D[t].append((s, m.twist.twist.linear.x if hasattr(m.twist, 'twist') else m.twist.linear.x))
    elif t == '/plan': D[t].append((s, len(m.poses)))
    elif t == '/amcl_pose': D[t].append((s, m.pose.pose.position.x, m.pose.pose.position.y))
    elif t == '/goal_pose': D[t].append((s, m.pose.position.x, m.pose.position.y))
T = lambda s: time.strftime('%H:%M:%S', time.localtime(s))
P = np.array(D['/cmd_vel_phys'])
if not len(P): print('no /cmd_vel_phys in the bag (robot never driven by Nav2)'); sys.exit()
dt = np.minimum(np.diff(P[:, 0], append=P[-1, 0]), 0.2)
fw = P[:, 1] > 0.005; bw = P[:, 1] < -0.005; spin = ~fw & ~bw & (np.abs(P[:, 2]) > 0.02)
print(f'Nav2 driving {T(P[0,0])} - {T(P[-1,0])}: forward {dt[fw].sum():.0f} s, REVERSING {dt[bw].sum():.0f} s, turning on the spot {dt[spin].sum():.0f} s, stopped {dt[~fw & ~bw & ~spin].sum():.0f} s')
ep = []; on = False
for i in range(len(P)):
    if bw[i] and not on: on, s0 = True, P[i, 0]
    if not bw[i] and on: on = False; ep.append((s0, P[i, 0]))
print('  reversing episodes: ' + (', '.join(f'{T(a)} ({b - a:.0f} s)' for a, b in ep) or 'none'))
w = P[fw, 2]; big = w[np.abs(w) > 0.05]
print(f'  forward speed command median {np.median(P[fw, 1]) if fw.any() else 0:.3f} m/s | steering direction changes (|w|>0.05): {int(np.sum(np.diff(np.sign(big)) != 0)) if len(big) > 1 else 0}')
print(f'  plans received by the controller: {len(D["/plan"])}')
if D['/collision_monitor_state']:
    print('  safety monitor actions:', dict(Counter(f'{["none", "STOP", "SLOW", "limit", "approach"][a] if a < 5 else a} {n}'.strip() for _, a, n in D['/collision_monitor_state'])))
A = np.array(D['/amcl_pose']); G = D['/goal_pose']
if len(A) > 2 and G:
    gx, gy = G[-1][1], G[-1][2]; sx, sy = A[np.searchsorted(A[:, 0], P[0, 0]) - 1, 1:3] if np.searchsorted(A[:, 0], P[0, 0]) > 0 else A[0, 1:3]
    h = math.atan2(gy - sy, gx - sx); sel = (A[:, 0] >= P[0, 0]) & (A[:, 0] <= P[-1, 0])
    lat = -(A[sel, 1] - sx) * math.sin(h) + (A[sel, 2] - sy) * math.cos(h)
    if len(lat): print(f'  AMCL path sideways off the start->goal line: {lat.min():+.2f} .. {lat.max():+.2f} m')
O = np.array(D['/odom']); R = np.array(D['/radar/twist'])
if len(R) and len(O):
    v = np.interp(R[:, 0], O[:, 0], O[:, 1]); mv = v > 0.08
    if mv.any(): print(f'  radar vs wheels while driving > 0.08 m/s ({mv.sum()} samples): wheels {np.median(v[mv]):.3f} m/s, radar {np.median(R[mv, 1]):.3f} m/s, ratio {np.median(R[mv, 1] / v[mv]):.2f}')
    print(f'  radar messages until {T(R[-1, 0])} (bag ends {T(max(P[-1, 0], O[-1, 0]))})')
