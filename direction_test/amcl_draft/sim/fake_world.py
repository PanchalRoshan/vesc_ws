"""Fake robot in the clean corridor map: true motion, drifting odometry, ray-cast camera scan.

usage: fake_world.py X0 Y0 YAW0 SPEED START_DELAY DURATION BIAS_DEG_PER_M DIST_SCALE
Publishes /odom + TF odom->base_footprint (from the DRIFTING odometry), static TF
base_footprint->sim_laser (+0.16 m, like the camera), /scan (64 deg, 0.3-4 m, 7.5 Hz,
ray-cast from the TRUE pose) and /sim_truth (true pose, PoseStamped in map).
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

X0, Y0, YAW0, V, DELAY, DUR, BIAS, SCALE = map(float, sys.argv[1:9])
MAP = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/sabby_nav/maps/my_nav_map_corridor_res050.pgm')
raw = open(MAP, 'rb').read()
hdr = raw.split(b'\n', 3)
W, H = map(int, hdr[1].split())
IMG = np.frombuffer(hdr[3], np.uint8)[:W * H].reshape(H, W)
OX, OY, RES = -0.525, -4.087, 0.05
LASER_X = 0.16


def blocked(x, y):
    c = int((x - OX) / RES)
    r = H - 1 - int((y - OY) / RES)
    if not (0 <= c < W and 0 <= r < H):
        return True
    return IMG[r, c] < 250            # anything that is not free space


def raycast(x, y, a):
    d = 0.3
    while d <= 4.0:
        if blocked(x + d * math.cos(a), y + d * math.sin(a)):
            return d
        d += 0.01
    return float('inf')


def q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


rclpy.init()
n = rclpy.create_node('fake_world')
tfb, stb = TransformBroadcaster(n), StaticTransformBroadcaster(n)
st = TransformStamped()
st.header.frame_id, st.child_frame_id = 'base_footprint', 'sim_laser'
st.transform.translation.x = LASER_X
st.transform.rotation.w = 1.0
stb.sendTransform(st)
po = n.create_publisher(Odometry, '/odom', 10)
ps = n.create_publisher(LaserScan, '/scan', 10)
pt = n.create_publisher(PoseStamped, '/sim_truth', 10)
rng = np.random.default_rng(1)

tx, ty, tyaw = X0, Y0, YAW0          # truth (map frame)
ox = oy = oyaw = 0.0                  # odometry (odom frame, starts at 0)
t0 = last = time.monotonic()
nxt_o = nxt_s = t0
while time.monotonic() - t0 < DELAY + DUR + 3:
    now = time.monotonic()
    dt, last = now - last, now
    t = now - t0
    v = V if DELAY <= t < DELAY + DUR else 0.0
    tx += v * math.cos(tyaw) * dt
    ty += v * math.sin(tyaw) * dt                 # truth: perfectly straight
    vo = v * SCALE
    oyaw += math.radians(BIAS) * vo * dt          # odometry: false turning per metre
    ox += vo * math.cos(oyaw) * dt
    oy += vo * math.sin(oyaw) * dt
    stamp = n.get_clock().now().to_msg()
    if now >= nxt_o:
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q(oyaw)
        o.twist.twist.linear.x = vo
        o.twist.twist.angular.z = math.radians(BIAS) * vo
        po.publish(o)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = ox, oy
        tf.transform.rotation.z, tf.transform.rotation.w = q(oyaw)
        tfb.sendTransform(tf)
        tr = PoseStamped()
        tr.header.stamp, tr.header.frame_id = stamp, 'map'
        tr.pose.position.x, tr.pose.position.y = tx, ty
        tr.pose.orientation.z, tr.pose.orientation.w = q(tyaw)
        pt.publish(tr)
        nxt_o = now + 0.05
    if now >= nxt_s:
        s = LaserScan()
        s.header.stamp, s.header.frame_id = stamp, 'sim_laser'
        s.angle_min, s.angle_max = -math.radians(32), math.radians(32)
        nb = 161
        s.angle_increment = (s.angle_max - s.angle_min) / (nb - 1)
        s.range_min, s.range_max = 0.3, 4.0
        lx, ly = tx + LASER_X * math.cos(tyaw), ty + LASER_X * math.sin(tyaw)
        rs = []
        for i in range(nb):
            r = raycast(lx, ly, tyaw + s.angle_min + i * s.angle_increment)
            rs.append(r + float(rng.normal(0, 0.01)) if math.isfinite(r) else r)
        s.ranges = rs
        ps.publish(s)
        nxt_s = now + 1 / 7.5
    rclpy.spin_once(n, timeout_sec=0.005)
