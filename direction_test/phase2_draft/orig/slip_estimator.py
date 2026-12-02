#!/usr/bin/env python3
# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
"""
slip_estimator.py — Real-time longitudinal slip from radar + wheel odometry.

This node is the inverse of radar_calib_fit.py. The calibration script knew
v_ego (from /odom on a grip run) and solved for the mounting geometry
(k = s*cos(alpha), phi). At runtime the geometry is FIXED (k, phi are now
parameters), and the unknown is the chassis ground speed v_ego — because the
moment the wheels slip, /odom is exactly the signal we can no longer trust as
ground truth. The radar recovers v_ego independently of wheel rotation.

Per radar frame, for every stationary target i:

    vrad_i = -k * v_ego * cos(theta_i - phi)        (calibration model)

This is linear in the single unknown v_ego (forward-speed assumption — valid
for this differential-drive platform on a straight longitudinal slip test;
documented, not hidden). Stacking a_i = -k*cos(theta_i - phi):

    v_ego = (a . vrad) / (a . a)         over RANSAC inliers

Outlier rejection, amplitude gate, sign convention and field parsing are kept
identical to radar_calib_fit.py so the live ground-speed estimate is consistent
with what was validated offline.

Slip ratio published (symmetric, bounded form):

    s = (v_wheel - v_ego) / max(|v_wheel|, |v_ego|, eps)

This equals the thesis definition s = (R*omega_w - v) / (R*omega_w)
(eq:slip_ratio) whenever v_wheel >= v_ego (the slipping case, s >= 0); the
bounded denominator only changes behaviour when v_ego > v_wheel, keeping s in
[-1, 1] and well-defined near zero speed. v_wheel is taken from /odom
twist.linear.x, which already uses the rope-calibrated R = 0.1616 m, so no
extra radius correction is applied here.
"""

import math
import struct
from typing import Final, Optional, List, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64

TOPIC_RADAR: Final = "/cloud_radar_rawtarget"
TOPIC_ODOM: Final = "/odom"
TOPIC_SLIP: Final = "/slip_ratio"
TOPIC_VEGO: Final = "/radar/ego_velocity"   # published for logging / debug

EPS: Final = 1e-3


def _f32(buf: bytes, off: int) -> float:
    return struct.unpack_from("<f", buf, off)[0]


class SlipEstimator(Node):
    def __init__(self):
        super().__init__("slip_estimator")

        # --- calibrated geometry (retunable) -----------------------------
        self.declare_parameter("k", 0.983)          # combined gain s*cos(alpha)
        self.declare_parameter("phi_deg", 0.78)     # azimuth mount offset
        # --- gates / RANSAC (mirror radar_calib_fit defaults) ------------
        self.declare_parameter("amp_min", 8.0)
        self.declare_parameter("ransac_thresh", 0.15)
        self.declare_parameter("ransac_iters", 100)
        self.declare_parameter("min_targets", 4)
        # --- behaviour ---------------------------------------------------
        self.declare_parameter("vego_min", 0.05)    # below this, hold s = 0
        self.declare_parameter("odom_timeout", 0.30)  # s; stale odom guard
        self.declare_parameter("ema_alpha", 0.4)    # output smoothing (0=off)

        self.k = float(self.get_parameter("k").value)
        self.phi = math.radians(float(self.get_parameter("phi_deg").value))
        self.amp_min = float(self.get_parameter("amp_min").value)
        self.ransac_thresh = float(self.get_parameter("ransac_thresh").value)
        self.ransac_iters = int(self.get_parameter("ransac_iters").value)
        self.min_targets = int(self.get_parameter("min_targets").value)
        self.vego_min = float(self.get_parameter("vego_min").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout").value)
        self.ema_alpha = float(self.get_parameter("ema_alpha").value)

        self._v_wheel: Optional[float] = None
        self._t_odom: Optional[float] = None
        self._s_filt: Optional[float] = None
        self._rng = np.random.default_rng(0)

        # The sick_rms_xxxx driver publishes RELIABLE + TRANSIENT_LOCAL.
        # A BEST_EFFORT subscriber will NOT connect to a RELIABLE publisher,
        # so the subscription QoS is matched to the publisher here.
        radar_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,  # transient_local not needed; we only care about live frames
            history=HistoryPolicy.KEEP_LAST, depth=5)

        self.sub_odom = self.create_subscription(
            Odometry, TOPIC_ODOM, self._on_odom, 10)
        self.sub_radar = self.create_subscription(
            PointCloud2, TOPIC_RADAR, self._on_radar, radar_qos)
        self.pub_slip = self.create_publisher(Float64, TOPIC_SLIP, 10)
        self.pub_vego = self.create_publisher(Float64, TOPIC_VEGO, 10)

        self.get_logger().info(
            f"SabbyRobby slip estimator active "
            f"(k={self.k:.4f}, phi={math.degrees(self.phi):+.2f} deg).")

    # ---------------------------------------------------------------- odom
    def _on_odom(self, msg: Odometry):
        # /odom twist.linear.x already uses R = 0.1616 m (calibrated).
        self._v_wheel = float(msg.twist.twist.linear.x)
        self._t_odom = self.get_clock().now().nanoseconds * 1e-9

    # --------------------------------------------------------------- radar
    def _on_radar(self, msg: PointCloud2):
        offs = {f.name: f.offset for f in msg.fields}
        if not {"x", "y", "vrad", "amplitude"} <= set(offs):
            self.get_logger().warn(
                "radar cloud missing x/y/vrad/amplitude fields; skipping.",
                throttle_duration_sec=5.0)
            return

        buf = bytes(msg.data)
        step = msg.point_step
        a_list: List[float] = []
        vr_list: List[float] = []
        for i in range(msg.width):
            b = i * step
            amp = _f32(buf, b + offs["amplitude"])
            if amp < self.amp_min:
                continue
            x = _f32(buf, b + offs["x"])
            y = _f32(buf, b + offs["y"])
            vr = _f32(buf, b + offs["vrad"])
            theta = math.atan2(y, x)
            a_list.append(-self.k * math.cos(theta - self.phi))
            vr_list.append(vr)

        if len(a_list) < self.min_targets:
            return  # not enough targets this frame; skip silently

        a = np.asarray(a_list)
        vr = np.asarray(vr_list)
        v_ego = self._solve_vego(a, vr)
        if v_ego is None:
            return

        self.pub_vego.publish(Float64(data=float(v_ego)))
        self._emit_slip(v_ego)

    def _solve_vego(self, a: np.ndarray, vr: np.ndarray) -> Optional[float]:
        """1-DOF RANSAC fit of vr ~ a * v_ego; returns inlier LS estimate."""
        n = len(vr)
        denom_all = float(a @ a)
        if denom_all < EPS:
            return None  # geometry degenerate (all targets near broadside)

        best_inliers = None
        best_count = -1
        for _ in range(self.ransac_iters):
            j = int(self._rng.integers(n))
            if abs(a[j]) < EPS:
                continue
            v_hyp = vr[j] / a[j]
            resid = np.abs(vr - a * v_hyp)
            inliers = resid < self.ransac_thresh
            c = int(inliers.sum())
            if c > best_count:
                best_count, best_inliers = c, inliers

        if best_inliers is None or best_count < self.min_targets:
            ai, vi = a, vr               # fall back to all points
        else:
            ai, vi = a[best_inliers], vr[best_inliers]

        denom = float(ai @ ai)
        if denom < EPS:
            return None
        return float((ai @ vi) / denom)

    # ----------------------------------------------------------- slip out
    def _emit_slip(self, v_ego: float):
        if self._v_wheel is None or self._t_odom is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._t_odom > self.odom_timeout:
            self.get_logger().warn("stale /odom; skipping slip update.",
                                   throttle_duration_sec=2.0)
            return

        v_wheel = self._v_wheel
        # Radar speed is unsigned (magnitude of forward motion); align its
        # sign with the wheel direction so braking/forward slip are correct.
        v_ego_signed = math.copysign(abs(v_ego), v_wheel if v_wheel != 0 else 1.0)

        denom = max(abs(v_wheel), abs(v_ego_signed), self.vego_min)
        if denom < self.vego_min + EPS and abs(v_wheel) < self.vego_min:
            s = 0.0  # essentially stationary; slip undefined -> report 0
        else:
            s = (v_wheel - v_ego_signed) / denom
            s = max(-1.0, min(1.0, s))

        if self.ema_alpha > 0.0:
            self._s_filt = s if self._s_filt is None else (
                self.ema_alpha * s + (1.0 - self.ema_alpha) * self._s_filt)
            s_out = self._s_filt
        else:
            s_out = s

        # Snap negligible values to a clean zero. Without this, the EMA tail
        # decays through denormalised floats (e.g. 2e-316) when motion stops,
        # producing meaningless near-zero noise on the topic.
        if abs(s_out) < 1e-4:
            s_out = 0.0
            self._s_filt = 0.0

        self.pub_slip.publish(Float64(data=float(s_out)))


def main(args=None):
    rclpy.init(args=args)
    node = SlipEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()