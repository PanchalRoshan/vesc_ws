"""2026-12-13 ROBOT TEST for C (heading hold) - MOVES THE ROBOT: only with the student at the e-stop, Nav2 active, NO goal running.
Like reverse_trim/drift_test.py (Nav2's own BackUp / DriveOnHeading behaviours -> smoother -> collision monitor -> twist_to_duty),
but the heading change is measured THREE ways, because heading hold steers with /odom itself:
  odom   = wheel odometry (what heading hold sees - will look good by construction)
  amcl   = map pose (TF map -> base_footprint, corrected against the walls)
  camera = floor-tile vanishing point in the colour picture (vp_heading.py) - no odometry at all
usage: python3 drift_test2.py OUTDIR STEP [STEP ...]   STEP = back:DIST:SPEED or fwd:DIST:SPEED"""
import math, os, sys, time
import numpy as np, rclpy, cv2
from rclpy.action import ActionClient
from rclpy.duration import Duration as RDuration
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from nav2_msgs.action import BackUp, DriveOnHeading
from builtin_interfaces.msg import Duration
import tf2_ros
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vp_heading import vp_heading

OUT = sys.argv[1]; os.makedirs(OUT, exist_ok=True); log = open(os.path.join(OUT, 'drift2.log'), 'a', buffering=1)
rclpy.init(); n = rclpy.create_node('claude_drift_test2'); st = {}; IM = {}
def cb(m):
    q = m.pose.pose.orientation
    st['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); st['x'] = m.pose.pose.position.x; st['y'] = m.pose.pose.position.y
n.create_subscription(Odometry, '/odom', cb, 20)
n.create_subscription(Image, '/oak/rgb/image_raw', lambda m: IM.__setitem__('rgb', m), qos_profile_sensor_data)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
cli = {'back': ActionClient(n, BackUp, 'backup'), 'fwd': ActionClient(n, DriveOnHeading, 'drive_on_heading')}
def spin_for(s):
    t = time.time()
    while time.time() - t < s: rclpy.spin_once(n, timeout_sec=0.05)
def wrap(a): return math.degrees(math.atan2(math.sin(a), math.cos(a)))
def amcl_yaw():                                     # no timeout inside lookup_transform (the rclpy wait is broken, record N12): retry
    for _ in range(40):
        try:
            T = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            return 2 * math.atan2(T.rotation.z, T.rotation.w)
        except Exception:
            spin_for(0.1)
    return float('nan')
def cam(tag):
    IM.pop('rgb', None); spin_for(0.6)
    m = IM.get('rgb')
    if m is None or m.encoding not in ('bgr8', 'rgb8'): return None
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    if m.encoding == 'rgb8': img = img[:, :, ::-1]
    p = os.path.join(OUT, f'{time.strftime("%H%M%S")}_{tag}.png'); cv2.imwrite(p, img)
    r = vp_heading(p); return None if r is None else r['heading']
spin_for(2.0)
for k in cli: cli[k].wait_for_server(timeout_sec=5)
for idx, step in enumerate(sys.argv[2:], 1):
    kind, dist, speed = step.split(':'); dist, speed = float(dist), float(speed)
    g = (BackUp if kind == 'back' else DriveOnHeading).Goal()
    g.target.x = dist; g.speed = speed; g.time_allowance = Duration(sec=int(dist / speed * 2 + 5))
    spin_for(1.5)                                   # settle
    o0, x0, y0 = st['yaw'], st['x'], st['y']; a0 = amcl_yaw(); c0 = cam(f's{idx}_before')
    fut = cli[kind].send_goal_async(g)
    while not fut.done(): rclpy.spin_once(n, timeout_sec=0.05)
    h = fut.result()
    if not h.accepted: print(step, 'REJECTED', flush=True); log.write(f'{step} REJECTED\n'); continue
    rf = h.get_result_async()
    while not rf.done(): rclpy.spin_once(n, timeout_sec=0.05)
    spin_for(1.0)
    d = math.hypot(st['x'] - x0, st['y'] - y0)
    do = wrap(st['yaw'] - o0); da = wrap(amcl_yaw() - a0); c1 = cam(f's{idx}_after')
    dc = (c1 - c0) if (c0 is not None and c1 is not None) else float('nan')
    per = lambda v: v / d if d > 0.05 else float('nan')
    line = (f'{time.strftime("%H:%M:%S")} {step:15s} status {rf.result().status} | {d:.2f} m | heading change: odom {do:+.1f}  '
            f'amcl {da:+.1f}  camera {dc:+.1f} deg  ->  per metre: odom {per(do):+.1f}  amcl {per(da):+.1f}  camera {per(dc):+.1f} deg/m'
            f'  (camera heading {c0 if c0 is None else round(c0, 1)} -> {c1 if c1 is None else round(c1, 1)})')
    print(line, flush=True); log.write(line + '\n')
print('drift_test2 finished', flush=True)
