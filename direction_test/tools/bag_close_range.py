"""Offline: how close did things in FRONT of the robot get, and did they vanish when close? usage: BAG"""
import math, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
B = sys.argv[1]
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
S, O, N = [], [], []
while r.has_next():
    t, data, ts = r.read_next(); T = ts * 1e-9
    if t == '/scan_raw':
        s = deserialize_message(data, LaserScan); a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; rr = np.array(s.ranges)
        front = (np.abs(a) < math.radians(20)) & np.isfinite(rr) & (rr >= s.range_min) & (rr <= s.range_max)
        S.append((T, rr[front].min() if front.any() else np.inf, int(front.sum())))
    elif t == '/odom': m = deserialize_message(data, Odometry); O.append((T, m.twist.twist.linear.x))
    elif t == '/cmd_vel_nav': m = deserialize_message(data, Twist); N.append((T, m.linear.x))
S = np.array(S); O = np.array(O); N = np.array(N)
print(f'closest valid depth reading straight ahead (+-20 deg) in the whole drive: {np.min(S[:,1]):.2f} m;  readings closer than 0.7 m: {np.sum(S[:,1] < 0.7)} of {len(S)} scans')
# episodes: something ahead within 1.5 m while the robot moves forward, then the reading disappears while still moving
def v_at(T): i = np.searchsorted(O[:, 0], T); return O[min(i, len(O) - 1), 1]
ep = []; i = 0
while i < len(S):
    if S[i, 1] < 1.5 and v_at(S[i, 0]) > 0.05:
        j = i; mins = []
        while j < len(S) and S[j, 0] - S[i, 0] < 15:
            mins.append(S[j, 1]); j += 1
            if S[j - 1, 1] == np.inf and v_at(S[j - 1, 0]) > 0.05 and min(mins) < 1.2: break
        last_seen = min([m for m in mins if np.isfinite(m)], default=np.inf)
        vanished = not np.isfinite(mins[-1])
        ep.append((S[i, 0] - S[0, 0], last_seen, vanished, v_at(S[j - 1, 0])))
        i = j + 30
    else: i += 1
print('episodes: something within 1.5 m ahead while driving forward')
for t0, ls, van, vv in ep[:20]:
    print(f'  t={t0:6.1f} s: closest seen {ls:.2f} m' + (f'  -> then VANISHED from the scan while still driving at {vv:.2f} m/s' if van else ''))
