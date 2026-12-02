"""Fake camera scan with a blind zone and a 'person' (0.4 x 0.4 m box) that steps into the corridor.
usage: fake_scan_person.py BLIND_M PERSON_ALONG PERSON_SIDE APPEAR_WHEN_ROBOT_ALONG STAY_S LOGCSV"""
import math, os, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
BLIND, PA, PS, APPEAR_AT, STAY = map(float, sys.argv[1:6]); LOG = sys.argv[6]
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split()); IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)
C = 0.1187; u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)]); END = np.array([9.21, 0.20])
PC = END + PA * u + PS * v                       # person centre in the map
def in_person(x, y, active):
    if not active: return False
    d = np.array([x, y]) - PC; return abs(d @ u) <= 0.2 and abs(d @ v) <= 0.2
def blocked(x, y, active):
    c = int((x - OX) / RES); r = H - 1 - int((y - OY) / RES)
    if not (0 <= c < W and 0 <= r < H) or IMG[r, c] < 250: return True
    return in_person(x, y, active)
rclpy.init(); n = rclpy.create_node('fake_scan'); buf = Buffer(); TransformListener(buf, n); stb = StaticTransformBroadcaster(n)
st = TransformStamped(); st.header.frame_id, st.child_frame_id = 'base_footprint', 'sim_cam'; st.transform.translation.x = 0.117; st.transform.rotation.w = 1.0; stb.sendTransform(st)
pub = n.create_publisher(LaserScan, '/scan', 10); log = open(LOG, 'w', buffering=1)
t_on = None; nxt = time.monotonic(); NB = 116
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() < nxt: continue
    nxt += 1 / 7.5
    try: tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.05)).transform
    except Exception: continue
    bx, by, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    ralong = (np.array([bx, by]) - END) @ u
    if t_on is None and ralong >= APPEAR_AT: t_on = time.monotonic()
    active = t_on is not None and time.monotonic() - t_on < STAY
    cx, cy = bx + 0.117 * math.cos(yaw), by + 0.117 * math.sin(yaw)
    s = LaserScan(); s.header.stamp = n.get_clock().now().to_msg(); s.header.frame_id = 'sim_cam'
    s.angle_min, s.angle_max = math.radians(-29.2), math.radians(28.4); s.angle_increment = (s.angle_max - s.angle_min) / (NB - 1); s.range_min, s.range_max = 0.3, 4.0
    rs = []
    for i in range(NB):
        a = yaw + s.angle_min + i * s.angle_increment; d = 0.05; hit = float('inf')
        while d <= 4.0:
            if blocked(cx + d * math.cos(a), cy + d * math.sin(a), active): hit = d; break
            d += 0.02
        rs.append(hit if hit >= BLIND else float('inf'))            # stereo camera: nothing closer than BLIND
    s.ranges = rs; pub.publish(s)
    # true gap between the robot's front edge (axle +0.162, width +-0.30) and the person box
    gap = float('nan')
    if active:
        d = PC - np.array([bx, by]); fwd = d @ np.array([math.cos(yaw), math.sin(yaw)]); lat = d @ np.array([-math.sin(yaw), math.cos(yaw)])
        gap = fwd - 0.2 - 0.162 if abs(lat) < 0.30 + 0.2 else float('nan')
    log.write(f'{time.monotonic():.2f},{ralong:.3f},{int(active)},{gap:.3f}\n')
