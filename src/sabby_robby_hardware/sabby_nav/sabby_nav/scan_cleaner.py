#!/usr/bin/env python3
"""scan_cleaner: camera scan -> scan for Nav2's COSTMAPS only (added 2026-11-28).

    /scan  --(scan_cleaner)-->  /scan_costmap  --> local + global costmap obstacle layers
    /scan  ------------------------------------> collision_monitor (UNCHANGED, raw scan)

Why: the OAK-D depth scan has two properties that break Nav2's obstacle layer
  1. FLICKER: for single frames a few beams (median 3) report a fake object.
     The costmap marks it as an obstacle.
  2. NaN = "nothing seen": depthimage_to_laserscan sends NaN for beams with no depth
     (91 % of beams in an empty corridor).  The obstacle layer ignores NaN, so it can
     never clear the fake marks -> they pile up -> wavy path, "collision ahead", back-ups.

What it does, per scan:
  a) CONFIRM: a reading is kept only if the previous `confirm_frames` scans contain a
     point within  tol = tol_base + tol_per_m * range  of it in at least `confirm_needed`
     of them (compared in the odom frame, so the robot's own motion does not matter).
  b) SIZE: kept readings are chained beam by beam (neighbours closer than
     cluster_gap + cluster_gap_per_m * range); chains shorter than `min_cluster` are dropped.
     Flicker: 1 frame, ~3 beams -> dropped.  Person / box / wall: every frame, 20-500 beams -> kept.
  c) CLEAR: every other beam is sent as +inf = "free up to range_max".  With
     inf_is_valid: true in the costmap, the obstacle layer then wipes old marks along it.
  d) ANGLE LIMIT (min_angle / max_angle): beams outside are sent as NaN = "no information"
     (no mark, no clear).  2026-11-28: min_angle -21 deg hides the plain white right wall that
     the stereo camera mis-measures; the safety monitor still uses the full raw /scan.
If no odom pose is available, (a) is skipped but (b) and (c) still run.
Tested 26-28 Nov on the 26-Nov recording and in the simulator (direction_test/scan_cleaner/).
The safety stop/slow zones do NOT use this topic.
"""
import math
from collections import deque

import numpy as np


class ScanCleanerCore:
    """ROS-free logic (also used offline on recorded bags)."""

    def __init__(self, confirm_frames=3, tol_base=0.10, tol_per_m=0.02, nan_to_inf=True,
                 confirm_needed=2, min_cluster=8, cluster_gap=0.05, cluster_gap_per_m=0.04,
                 min_angle=-math.pi, max_angle=math.pi):
        self.min_angle, self.max_angle = float(min_angle), float(max_angle)   # [rad] beams outside -> NaN
        self.confirm_frames = int(confirm_frames)
        self.confirm_needed = int(confirm_needed)   # how many of the previous frames must contain a match
        self.min_cluster = int(min_cluster)         # min points in a chain of neighbouring readings
        self.cluster_gap = float(cluster_gap)       # [m] max gap between neighbouring readings in one chain ...
        self.cluster_gap_per_m = float(cluster_gap_per_m)   # ... + this much per metre of range (stereo noise grows)
        self.tol_base = float(tol_base)
        self.tol_per_m = float(tol_per_m)
        self.nan_to_inf = bool(nan_to_inf)
        self.hist = deque(maxlen=max(self.confirm_frames, 1))   # previous scans' points (odom frame)

    def reset(self):
        self.hist.clear()

    def process(self, ranges, angle_min, angle_inc, range_min, range_max, T):
        """ranges: 1-D float array.  T: (x, y, yaw) of the scan frame in odom, or None if unknown.
        Returns (new_ranges, n_valid_in, n_confirmed)."""
        r = np.asarray(ranges, dtype=np.float64)
        beam_a = angle_min + np.arange(len(r)) * angle_inc
        inside = (beam_a >= self.min_angle) & (beam_a <= self.max_angle)
        valid = np.isfinite(r) & (r >= range_min) & (r <= range_max) & inside
        out = np.full(r.shape, np.inf if self.nan_to_inf else np.nan)
        out[~inside] = np.nan             # outside the angle limit: no information (no mark, no clear)
        no_pose = T is None
        if no_pose:                       # no odom pose: skip the frame check, keep the size check
            T = (0.0, 0.0, 0.0)
            self.hist.clear()
        a = angle_min + np.arange(len(r)) * angle_inc
        x, y, yaw = T
        px = x + r[valid] * np.cos(yaw + a[valid])
        py = y + r[valid] * np.sin(yaw + a[valid])
        hits = np.zeros(int(valid.sum()), dtype=np.int32)
        if self.confirm_frames <= 0 or no_pose:
            hits[:] = 99
        elif len(self.hist) and len(px):
            tol = self.tol_base + self.tol_per_m * r[valid]
            for qx, qy in self.hist:
                if not len(qx):
                    continue
                # nearest previous point for every current point (chunked to bound memory)
                for s in range(0, len(px), 512):
                    dx = px[s:s + 512, None] - qx[None, :]
                    dy = py[s:s + 512, None] - qy[None, :]
                    d2 = (dx * dx + dy * dy).min(axis=1)
                    hits[s:s + 512] += d2 <= tol[s:s + 512] ** 2
        conf = hits >= self.confirm_needed
        if self.min_cluster > 1 and conf.any():
            # chain readings beam by beam: neighbours closer than cluster_gap belong to one object
            cx, cy, cr = px[conf], py[conf], r[valid][conf]
            lim = self.cluster_gap + self.cluster_gap_per_m * np.maximum(cr[1:], cr[:-1])
            gap = np.hypot(np.diff(cx), np.diff(cy)) > lim
            lab = np.concatenate([[0], np.cumsum(gap)])
            size = np.bincount(lab)
            keep = size[lab] >= self.min_cluster
            ci = np.nonzero(conf)[0]
            conf[ci[~keep]] = False
        idx = np.nonzero(valid)[0]
        out[idx[conf]] = r[idx[conf]]
        if not no_pose:
            self.hist.append((px, py))
        return out, int(valid.sum()), int(conf.sum())


def main():
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    class ScanCleaner(Node):
        def __init__(self):
            super().__init__('scan_cleaner')
            p = self.declare_parameter
            self.odom_frame = p('odom_frame', 'odom').value
            self.core = ScanCleanerCore(p('confirm_frames', 3).value, p('tol_base', 0.10).value,
                                        p('tol_per_m', 0.02).value, p('nan_to_inf', True).value,
                                        p('confirm_needed', 2).value, p('min_cluster', 8).value,
                                        p('cluster_gap', 0.05).value, p('cluster_gap_per_m', 0.04).value,
                                        p('min_angle', -math.pi).value, p('max_angle', math.pi).value)
            self.buf = Buffer()
            self.tfl = TransformListener(self.buf, self)
            self.pub = self.create_publisher(LaserScan, p('output_topic', '/scan_costmap').value,
                                             QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(LaserScan, p('input_topic', '/scan').value, self.on_scan,
                                     qos_profile_sensor_data)
            self.n = self.n_in = self.n_ok = 0
            self.no_tf = 0
            self.create_timer(30.0, self.report)
            self.get_logger().info(
                f'scan_cleaner: seen in {self.core.confirm_needed} of last {self.core.confirm_frames} frames, '
                f'min_cluster={self.core.min_cluster}, angles {math.degrees(self.core.min_angle):+.1f}..'
                f'{math.degrees(self.core.max_angle):+.1f} deg, tol={self.core.tol_base}+'
                f'{self.core.tol_per_m}*r nan_to_inf={self.core.nan_to_inf}')

        def pose(self, msg):
            for t in (Time.from_msg(msg.header.stamp), Time()):      # exact time, else latest
                try:
                    tf = self.buf.lookup_transform(self.odom_frame, msg.header.frame_id, t,
                                                   Duration(seconds=0.0)).transform   # 2026-12-13: was 0.05 - that wait never succeeds in rclpy (0 % exact poses, ~62 ms/scan -> 15.7/s); no wait: 89 % exact, 20/s (record N12)
                    q = tf.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    return tf.translation.x, tf.translation.y, yaw
                except Exception:
                    continue
            return None

        def on_scan(self, msg):
            T = self.pose(msg)
            if T is None:
                self.no_tf += 1
            out, nin, nok = self.core.process(msg.ranges, msg.angle_min, msg.angle_increment,
                                              msg.range_min, msg.range_max, T)
            msg.ranges = out.astype(np.float32).tolist()
            msg.intensities = []
            self.pub.publish(msg)
            self.n += 1
            self.n_in += nin
            self.n_ok += nok

        def report(self):
            if self.n:
                self.get_logger().info(
                    f'last 30 s: {self.n} scans, readings in {self.n_in}, confirmed {self.n_ok} '
                    f'({100.0 * self.n_ok / max(self.n_in, 1):.0f} %), scans without odom pose {self.no_tf}')
            self.n = self.n_in = self.n_ok = self.no_tf = 0

    rclpy.init()
    node = ScanCleaner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
