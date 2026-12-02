"""LISTEN-ONLY: AMCL position + certainty, and how well the /scan dots sit on the clean map walls.

usage: amcl_watch.py SECONDS      (prints one line per second)
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 10
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
OX, OY, RES = -0.525, -4.087, 0.05
raw = open(MAP, 'rb').read()
hdr = raw.split(b'\n', 3)
W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)
WALL_DIST = ndimage.distance_transform_edt(IMG >= (1 - 0.65) * 255) * RES   # metres to nearest wall pixel

rclpy.init()
n = rclpy.create_node('claude_listen_amcl')
buf = Buffer()
TransformListener(buf, n)
st = {'pose': None, 'scan': None, 'n_pose': 0}


def on_pose(m):
    st['pose'] = m
    st['n_pose'] += 1


n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_pose,
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), qos_profile_sensor_data)


def scan_match():
    s = st['scan']
    if s is None:
        return 'no /scan'
    try:
        t = buf.lookup_transform('map', s.header.frame_id, rclpy.time.Time(), Duration(seconds=0.2)).transform
    except Exception:
        return 'no map->scan transform yet (click 2D Pose Estimate)'
    yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
    d = []
    for i, r in enumerate(s.ranges):
        if not (math.isfinite(r) and s.range_min <= r <= s.range_max):
            continue
        a = s.angle_min + i * s.angle_increment
        x = t.translation.x + r * math.cos(yaw + a)
        y = t.translation.y + r * math.sin(yaw + a)
        c, row = int((x - OX) / RES), H - 1 - int((y - OY) / RES)
        d.append(WALL_DIST[row, c] if 0 <= c < W and 0 <= row < H else 9.9)
    if not d:
        return 'scan has no valid points'
    d = np.array(d)
    return (f'scan dots on a wall: {np.mean(d <= 0.10) * 100:3.0f}% within 10 cm, '
            f'{np.mean(d <= 0.20) * 100:3.0f}% within 20 cm (median {np.median(d):.2f} m, {len(d)} dots)')


t0 = time.monotonic()
nxt = t0 + 1.5
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() >= nxt:
        nxt += 1.0
        p = st['pose']
        if p is None:
            pose = 'no /amcl_pose yet'
        else:
            q, c = p.pose.pose, p.pose.covariance
            yaw = math.degrees(2 * math.atan2(q.orientation.z, q.orientation.w))
            pose = (f'AMCL x={q.position.x:6.2f} y={q.position.y:5.2f} yaw={yaw:+6.1f} deg | '
                    f'uncertainty +-{math.sqrt(max(c[0], 0)):.2f} m / +-{math.sqrt(max(c[7], 0)):.2f} m / '
                    f'+-{math.degrees(math.sqrt(max(c[35], 0))):.1f} deg')
        try:
            tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.2)).transform
            used = (f'Nav2 sees x={tf.translation.x:6.2f} y={tf.translation.y:5.2f} '
                    f'yaw={math.degrees(2 * math.atan2(tf.rotation.z, tf.rotation.w)):+6.1f}')
        except Exception:
            used = 'Nav2 sees: no map->base_footprint yet'
        print(f'{time.monotonic() - t0:5.1f}s  {pose} | {used} | {scan_match()}', flush=True)
