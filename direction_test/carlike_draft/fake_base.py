"""Ideal diff-drive base: integrates /cmd_vel_phys (m/s, rad/s), publishes /odom + TF odom->base_footprint.

Logs every command to the CSV given as argv[1]: t, v, w, x, y, yaw (odom frame).
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

rclpy.init()
n = rclpy.create_node('fake_base')
tfb = TransformBroadcaster(n)
odom_pub = n.create_publisher(Odometry, '/odom', 10)
cmd = [0.0, 0.0, time.monotonic()]
log = open(sys.argv[1], 'w', buffering=1)   # line-buffered: readable while running
x = y = yaw = 0.0
t0 = time.monotonic()


def on_cmd(m):
    cmd[0], cmd[1], cmd[2] = m.linear.x, m.angular.z, time.monotonic()
    log.write(f'{time.monotonic() - t0:.3f},{m.linear.x:.4f},{m.angular.z:.4f},'
              f'{x:.4f},{y:.4f},{yaw:.4f}\n')


n.create_subscription(Twist, '/cmd_vel_phys', on_cmd, 10)
last = time.monotonic()
nxt = last
try:
    while True:
        now = time.monotonic()
        dt, last = now - last, now
        v, w = (cmd[0], cmd[1]) if now - cmd[2] < 0.5 else (0.0, 0.0)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        if now >= nxt:
            stamp = n.get_clock().now().to_msg()
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
            o.pose.pose.position.x, o.pose.pose.position.y = x, y
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
            odom_pub.publish(o)
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'odom', 'base_footprint'
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            tfb.sendTransform(tf)
            nxt = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.005)
except KeyboardInterrupt:
    pass
finally:
    log.close()
