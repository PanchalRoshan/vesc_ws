"""'Click' 2D Pose Estimate, then compare AMCL and odometry-only with the truth.

usage: evaluate.py CLICK_X CLICK_Y CLICK_YAW DURATION
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

CX, CY, CYAW, DUR = map(float, sys.argv[1:5])
CORR = math.radians(6.8)                       # corridor direction in the map
rclpy.init()
n = rclpy.create_node('amcl_eval')
buf = Buffer()
TransformListener(buf, n)
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
st = {'truth': None, 'odom': None, 'odom0': None, 'truth0': None}


def yaw_of(o):
    return 2 * math.atan2(o.z, o.w)


n.create_subscription(PoseStamped, '/sim_truth', lambda m: st.__setitem__('truth', m.pose), 10)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m.pose.pose), 10)

t0 = time.monotonic()
while time.monotonic() - t0 < 6:              # let AMCL and the map come up
    rclpy.spin_once(n, timeout_sec=0.05)
ip = PoseWithCovarianceStamped()               # same message RViz "2D Pose Estimate" sends
ip.header.frame_id = 'map'
ip.header.stamp = n.get_clock().now().to_msg()
ip.pose.pose.position.x, ip.pose.pose.position.y = CX, CY
ip.pose.pose.orientation.z, ip.pose.pose.orientation.w = math.sin(CYAW / 2), math.cos(CYAW / 2)
ip.pose.covariance[0], ip.pose.covariance[7], ip.pose.covariance[35] = 0.25, 0.25, 0.0685
for _ in range(3):
    pub.publish(ip)
    rclpy.spin_once(n, timeout_sec=0.2)
print(f'clicked start pose x={CX:.2f} y={CY:.2f} yaw={math.degrees(CYAW):.1f} deg')
while st['truth'] is None or st['odom'] is None:
    rclpy.spin_once(n, timeout_sec=0.05)
st['truth0'], st['odom0'] = st['truth'], st['odom']


def errors(ex, ey, eyaw):
    tr = st['truth']
    dx, dy = ex - tr.position.x, ey - tr.position.y
    along = dx * math.cos(CORR) + dy * math.sin(CORR)
    side = -dx * math.sin(CORR) + dy * math.cos(CORR)
    dyaw = math.degrees(math.atan2(math.sin(eyaw - yaw_of(tr.orientation)), math.cos(eyaw - yaw_of(tr.orientation))))
    return along, side, dyaw


def odom_only():                               # mode:=static with a perfect start
    t0p, o0, o = st['truth0'], st['odom0'], st['odom']
    a0 = yaw_of(t0p.orientation) - yaw_of(o0.orientation)
    rx, ry = o.position.x - o0.position.x, o.position.y - o0.position.y
    x = t0p.position.x + rx * math.cos(a0) - ry * math.sin(a0)
    y = t0p.position.y + rx * math.sin(a0) + ry * math.cos(a0)
    return x, y, a0 + yaw_of(o.orientation)


print('   t[s]  driven |  AMCL: along  side  heading |  odometry only: along  side  heading')
t1 = time.monotonic()
nxt = t1
while time.monotonic() - t1 < DUR:
    rclpy.spin_once(n, timeout_sec=0.02)
    if time.monotonic() >= nxt:
        nxt += 5
        try:
            tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.2)).transform
            a = errors(tf.translation.x, tf.translation.y, yaw_of(tf.rotation))
            amcl = f'{a[0]:+6.2f} {a[1]:+5.2f} {a[2]:+6.1f}'
        except Exception:
            amcl = '  (no map->odom yet)  '
        driven = math.hypot(st['truth'].position.x - st['truth0'].position.x, st['truth'].position.y - st['truth0'].position.y)
        o = errors(*odom_only())
        print(f'  {time.monotonic() - t1:5.0f}  {driven:5.1f} m | {amcl} m/deg |  {o[0]:+6.2f} {o[1]:+5.2f} {o[2]:+6.1f}', flush=True)
