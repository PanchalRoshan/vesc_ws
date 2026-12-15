#!/usr/bin/env python3
"""2026-12-14 SIM DRAFT: "objects have depth". The camera only sees the FRONT face of a box; the costmap then thinks the box is a
thin line and the robot's tail / back-ups go through the unseen back part (sim: 5 of 27 zig-zag drives, all 3 sketch-course drives).
For every real hit in the cleaned scan this publishes extra points BEHIND the hit along the same beam (hit + step .. hit + depth) as a
PointCloud2 -> costmap source with marking only (no clearing). The normal scan source still clears them as soon as the camera looks
through that spot from another angle (a ray that passes there = the spot is free).
params: input_topic (/scan_costmap), output_topic (/scan_shadow), depth (0.30 m), step (0.05 m), max_hit (3.5 m = costmap mark range)"""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class Shadow(Node):
    def __init__(self):
        super().__init__('scan_shadow')
        p = self.declare_parameter
        self.depth = p('depth', 0.30).value; self.step = p('step', 0.05).value; self.max_hit = p('max_hit', 3.5).value
        self.pub = self.create_publisher(PointCloud2, p('output_topic', '/scan_shadow').value, 10)
        self.create_subscription(LaserScan, p('input_topic', '/scan_costmap').value, self.cb, qos_profile_sensor_data)
        self.k = np.arange(1, int(round(self.depth / self.step)) + 1) * self.step
        self.get_logger().info(f'shadow depth {self.depth} m step {self.step} m for hits <= {self.max_hit} m')

    def cb(self, s):
        r = np.asarray(s.ranges, dtype=np.float32); a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r >= s.range_min) & (r <= self.max_hit)
        rr = (r[ok][:, None] + self.k[None, :]).ravel(); aa = np.repeat(a[ok], len(self.k))
        pts = np.stack([rr * np.cos(aa), rr * np.sin(aa), np.zeros_like(rr)], 1)
        self.pub.publish(point_cloud2.create_cloud_xyz32(s.header, pts.tolist()))


def main():
    rclpy.init(); rclpy.spin(Shadow())


if __name__ == '__main__':
    main()
