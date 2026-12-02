"""LISTEN-ONLY: where is the clicked/AMCL pose relative to the corridor start? Is the footprint clear of the walls?
usage: click_check.py"""
import math, os, time, numpy as np, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read(); hdr = raw.split(b'\n', 3); W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W); OCC = IMG < (1 - 0.65) * 255
C = math.radians(6.8); u = np.array([math.cos(C), math.sin(C)]); v = np.array([-math.sin(C), math.cos(C)])
END = np.array([9.21, 0.20])           # end-wall inner face on the corridor centre line (from the map)
rclpy.init(); n = rclpy.create_node('claude_listen_click'); buf = Buffer(); TransformListener(buf, n); st = {}
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: st.__setitem__('p', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
t0 = time.monotonic()
while time.monotonic() - t0 < 4: rclpy.spin_once(n, timeout_sec=0.05)
try:
    tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=2)).transform
except Exception as e:
    print('no map -> base_footprint yet (2D Pose Estimate clicked? AMCL running?)'); raise SystemExit
x, y, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
d = np.array([x, y]) - END; along, side = d @ u, d @ v
hd = math.degrees(math.atan2(math.sin(yaw - C), math.cos(yaw - C)))
print(f'pose Nav2 uses: x={x:.2f} y={y:.2f} heading {math.degrees(yaw):+.1f} deg')
print(f'  axle -> end wall      : {along:.2f} m   => robot BACK -> end wall gap {along - 0.498:+.2f} m')
print(f'  axle sideways         : {side:+.2f} m from the corridor centre (+ = left)  => left side gap {1.50 - side - 0.30:.2f} m, right side gap {1.50 + side - 0.30:.2f} m')
print(f'  heading vs corridor   : {hd:+.1f} deg (+ = nose turned left)')
c, s = math.cos(yaw), math.sin(yaw); hit = 0; tot = 0
for fx in np.arange(-0.498, 0.163, 0.025):
    for fy in np.arange(-0.30, 0.301, 0.025):
        px, py = x + fx * c - fy * s, y + fx * s + fy * c
        col, row = int((px - OX) / RES), H - 1 - int((py - OY) / RES); tot += 1
        hit += bool(OCC[row, col]) if 0 <= col < W and 0 <= row < H else 1
print(f'  footprint in a wall   : {"NO - clear" if hit == 0 else f"YES - {hit} of {tot} footprint points are inside a wall"}')
if 'p' in st:
    cv = st['p'].pose.covariance
    print(f'  AMCL /amcl_pose       : x={st["p"].pose.pose.position.x:.2f} y={st["p"].pose.pose.position.y:.2f} (+-{math.sqrt(max(cv[0],0)):.2f} / +-{math.sqrt(max(cv[7],0)):.2f} m, +-{math.degrees(math.sqrt(max(cv[35],0))):.1f} deg)')
