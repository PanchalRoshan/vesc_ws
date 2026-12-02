"""Offline: is the waviness in the plan, the driving, or AMCL corrections? usage: BAG A0 A1"""
import math, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist, PoseStamped
import tf2_ros
B, A0, A1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
C = 0.1187; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
def corr(x, y): d = np.array([x, y]) - END; return d @ u, d @ v
buf = tf2_ros.Buffer(cache_time=Duration(seconds=4000)); plans, cmds, odoms, goals, mo = [], [], [], [], []
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
while r.has_next():
    t, data, ts = r.read_next(); T = ts * 1e-9
    if t in ('/tf', '/tf_static'):
        for tr in deserialize_message(data, TFMessage).transforms:
            (buf.set_transform_static if t == '/tf_static' else buf.set_transform)(tr, 'bag')
            if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom': mo.append((T, tr.transform.translation.x, tr.transform.translation.y, 2 * math.atan2(tr.transform.rotation.z, tr.transform.rotation.w)))
    elif t == '/plan': plans.append((T, deserialize_message(data, Path)))
    elif t == '/cmd_vel_nav': m = deserialize_message(data, Twist); cmds.append((T, m.linear.x, m.angular.z))
    elif t == '/odom': m = deserialize_message(data, Odometry); odoms.append((T, m.pose.pose.position.x, m.pose.pose.position.y, m.header.stamp))
    elif t == '/goal_pose': goals.append(T)
# segments: robot driving forward along +x inside [A0, A1] (outbound) using map pose from TF at odom times
seg = []
for T, ox, oy, st in odoms[::2]:
    try: tb = buf.lookup_transform('map', 'base_footprint', Time.from_msg(st)).transform
    except Exception: continue
    a, s = corr(tb.translation.x, tb.translation.y); seg.append((T, a, s, ox, oy))
S = np.array(seg)
def wave(x, y):
    """remove a straight line, return amplitude (std) and dominant wavelength along x"""
    if len(x) < 20: return float('nan'), float('nan')
    p = np.polyfit(x, y, 1); res = y - np.polyval(p, x)
    xs = np.linspace(x.min(), x.max(), 256); rs = np.interp(xs, x, res); F = np.abs(np.fft.rfft(rs - rs.mean())); fr = np.fft.rfftfreq(len(xs), xs[1] - xs[0])
    k = 1 + np.argmax(F[1:]); return float(np.std(res)), float(1 / fr[k]) if fr[k] else float('nan')
windows = [(goals[k], goals[k + 1] if k + 1 < len(goals) else 1e18) for k in range(len(goals))]
for k, (g0, g1) in enumerate(windows):
    m = (S[:, 0] >= g0) & (S[:, 0] < g1) & (S[:, 1] > A0) & (S[:, 1] < A1); X = S[m]
    if len(X) < 30: continue
    name = f'GOAL #{k+1} ' + ('outbound' if X[-1, 1] > X[0, 1] else 'return')
    if len(X) < 30: print(name, ': too little data'); continue
    amp, wl = wave(X[:, 1], X[:, 2])
    # odometry-only path over the same time: rotate odom track to best straight line
    od = X[:, 3:5] - X[0, 3:5]; ang = math.atan2(od[-1, 1], od[-1, 0]); R = np.array([[math.cos(-ang), -math.sin(-ang)], [math.sin(-ang), math.cos(-ang)]]); odr = od @ R.T
    amp_o, wl_o = wave(odr[:, 0], odr[:, 1])
    # plan used at the start of this segment: sideways waviness of its points inside [A0, A1]
    t0 = X[0, 0]; pl = [p for T, p in plans if T <= t0 + 2.0]
    if pl:
        P = np.array([corr(q.pose.position.x, q.pose.position.y) for q in pl[-1].poses]); mp = (P[:, 0] > A0) & (P[:, 0] < A1)
        amp_p, wl_p = wave(P[mp, 0], P[mp, 1]) if mp.sum() > 20 else (float('nan'), float('nan'))
    else: amp_p = wl_p = float('nan')
    # AMCL corrections during the segment: jumps of map->odom (sideways part)
    J = np.array([q for q in mo if X[0, 0] <= q[0] <= X[-1, 0]]); jumps = []
    if len(J) > 1:
        for a, b in zip(J, J[1:]):
            dx, dy = b[1] - a[1], b[2] - a[2]
            if math.hypot(dx, dy) > 0.005 or abs(b[3] - a[3]) > 0.002: jumps.append(abs(-dx * math.sin(C) + dy * math.cos(C)))
    W = np.array([c for c in cmds if X[0, 0] <= c[0] <= X[-1, 0]])
    flips = int(np.sum(np.diff(np.sign(W[np.abs(W[:, 2]) > 0.02, 2])) != 0)) if len(W) else 0
    print(f'{name}: along {X[0,1]:.1f} -> {X[-1,1]:.1f} m ({X[-1,0]-X[0,0]:.0f} s)')
    print(f'   PLAN       sideways wiggle {amp_p*100:5.1f} cm (wavelength {wl_p:4.1f} m)')
    print(f'   DRAWN path (AMCL/map)  wiggle {amp*100:5.1f} cm (wavelength {wl:4.1f} m)')
    print(f'   ODOMETRY-only path     wiggle {amp_o*100:5.1f} cm (wavelength {wl_o:4.1f} m)  <- what the wheels actually did')
    print(f'   AMCL sideways corrections: {len(jumps)} jumps, median {np.median(jumps)*100 if jumps else 0:.1f} cm, max {max(jumps)*100 if jumps else 0:.1f} cm')
    print(f'   steering command: left/right sign changes {flips} in {X[-1,0]-X[0,0]:.0f} s; |w| median {np.median(np.abs(W[:,2])) if len(W) else 0:.3f} rad/s')
