"""LISTEN-ONLY (2026-12-13): catch camera fakes in the act. Keeps the last 2 s of depth images, /scan_raw and /scan in memory.
When the collision monitor says "Robot to stop" / "slowdown" (/rosout), it saves 1.5 s before + 0.5 s after to
OUTDIR/event_HHMMSS.npz (depth frames, scans, robot map pose), so the depth image of a fake can be inspected later.
usage: fake_catcher.py OUTDIR SECONDS [MAX_EVENTS]     (run with tools/rosenv.sh)"""
import collections, math, os, sys, threading, time
import numpy as np
import rclpy
from rcl_interfaces.msg import Log
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener

OUT, SECS = sys.argv[1], float(sys.argv[2]); MAXEV = int(sys.argv[3]) if len(sys.argv) > 3 else 15
os.makedirs(OUT, exist_ok=True)
rclpy.init(); n = rclpy.create_node('claude_listen_fake_catcher'); buf = Buffer(); TransformListener(buf, n)
lock = threading.Lock()
depth = collections.deque(maxlen=40); raw = collections.deque(maxlen=60); filt = collections.deque(maxlen=60); poses = collections.deque(maxlen=60)
pending = []; saved = [0]; last_ev = [0.0]
def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def on_depth(m):
    a = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)
    with lock: depth.append((stamp(m), a))
def on_scan(store):
    def cb(m):
        with lock: store.append((stamp(m), np.array(m.ranges, np.float32), m.angle_min, m.angle_increment))
    return cb
def pose():
    try:
        tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.05)).transform
        q = tf.rotation; return (tf.translation.x, tf.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    except Exception:
        return (float('nan'),) * 3
def on_log(m):
    if m.name != 'collision_monitor' or not ('Robot to stop' in m.msg or 'slowdown' in m.msg): return
    now = time.time()
    if now - last_ev[0] < 3.0 or saved[0] + len(pending) >= MAXEV: return
    last_ev[0] = now; pending.append((now + 0.5, now, m.msg))
    print(time.strftime('%H:%M:%S'), 'TRIGGER:', m.msg, flush=True)
n.create_subscription(Image, '/oak/stereo/image_raw', on_depth, qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan_raw', on_scan(raw), qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan', on_scan(filt), qos_profile_sensor_data)
n.create_subscription(Log, '/rosout', on_log, 100)
def tick():
    p = pose()
    with lock: poses.append((time.time(), *p))
    while pending and time.time() >= pending[0][0]:
        _, t_ev, txt = pending.pop(0)
        with lock:
            d = list(depth); r = list(raw); f = list(filt); ps = list(poses)
        name = os.path.join(OUT, 'event_' + time.strftime('%H%M%S', time.localtime(t_ev)) + '.npz')
        np.savez_compressed(name, trigger=txt, t_event=t_ev,
                            depth_t=np.array([x[0] for x in d]), depth=np.stack([x[1] for x in d]) if d else np.zeros(0),
                            raw_t=np.array([x[0] for x in r]), raw=np.stack([x[1] for x in r]) if r else np.zeros(0),
                            scan_t=np.array([x[0] for x in f]), scan=np.stack([x[1] for x in f]) if f else np.zeros(0),
                            angle_min=r[0][2] if r else 0.0, angle_inc=r[0][3] if r else 0.0,
                            raw_angle_min=r[0][2] if r else 0.0, scan_angle_min=f[0][2] if f else 0.0, scan_angle_inc=f[0][3] if f else 0.0,
                            pose=np.array(ps))
        saved[0] += 1
        print(time.strftime('%H:%M:%S'), 'saved', name, f'({len(d)} depth frames, {len(r)} raw scans)', flush=True)
n.create_timer(0.05, tick)
if os.environ.get('CATCH_TEST'):                     # self-test: save one event 3 s after the start
    pending.append((time.time() + 3.5, time.time() + 3.0, 'SELF-TEST'))
ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n)
print(time.strftime('%H:%M:%S'), f'fake_catcher running {SECS:.0f} s -> {OUT}', flush=True)
end = time.time() + SECS
while time.time() < end and rclpy.ok():
    ex.spin_once(timeout_sec=0.1)
print(time.strftime('%H:%M:%S'), 'done,', saved[0], 'events saved', flush=True)
