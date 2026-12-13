#!/usr/bin/env python3
# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
"""
it2_flc_node.py — Interval Type-2 Fuzzy Logic traction controller (IT2-FLC).

Experimental arm 3 of 3. This is the thesis's central contribution: an IT2-FLC
whose Footprint of Uncertainty (FoU) absorbs the radar Doppler noise and the
bounded slip error from chassis pitch (chap:control_synthesis), giving steadier
correction than the Type-1 controller under uncertain slip estimates.

It shares EVERYTHING structural with the T1-FLC:
  - same inputs:  s (slip) and w_norm (wheel speed normalised to [0,1])
  - same 4x3 rule base (tab:rulebase), AND = min t-norm
  - same singleton outputs MA/RS/RM/RA (scaled by dd_max)
  - same control law: d_final = d_target - Delta d
  - same *_target -> real-duty wiring

The ONLY difference is the membership functions and the defuzzification:

  * Each Type-1 triangular MF becomes an Interval Type-2 set with an Upper
    MF (UMF) and Lower MF (LMF). The FoU is created by scaling each triangle's
    membership by (1 +/- fou) about its peak: UMF is inflated, LMF deflated,
    both clamped to [0,1]. The 'fou' fraction is a per-input ROS parameter.

  * Type-reduction uses the Nie-Tan operator (eq. in chap:control_synthesis),
    which avoids the iterative Karnik-Mendel procedure for real-time use:

        Delta d = [ sum_i y_i*mu_bar_i + sum_i y_i*mu_under_i ]
                  ---------------------------------------------
                  [ sum_i mu_bar_i      + sum_i mu_under_i    ]

    where y_i is the i-th output singleton, mu_bar_i the UMF firing strength,
    mu_under_i the LMF firing strength. With fou=0 (UMF==LMF) this reduces
    EXACTLY to the T1 weighted-average defuzzification, so IT2 with zero FoU
    is identical to T1 (verified in the offline tests).

All MF breakpoints, the FoU widths, the velocity normaliser and dd_max are ROS
parameters. Defaults are reasonable starting points pending hardware tuning.

Phase-2 additions:
  * when the duty targets go stale (input_timeout) one 0.0 is published per
    wheel, then nothing (previously: just silence).
  * reduction_mode: 'absolute' (default, thesis eq. A.2) or 'proportional':
        d_final = d * max(0, 1 - Delta d / d_ref)
    which equals 'absolute' at |d| = d_ref (default 0.15 = thesis pedal).
  * 2026-12-13 low-speed / speed-up slip gate (dry run 12-13, 4 Nav2 drives): on a normal
    floor the radar reads only ~0.75 of the wheel speed at 0.17-0.30 m/s and lags ~0.4 s when
    the robot speeds up -> fake slip 0.2-0.4 -> the controller would have cut up to 40 % of the
    duty. Now slip counts only after the wheels have stayed above gate_wheel_omega (2.3 rad/s
    = 0.33 m/s) for gate_hold_time (1.0 s); slip_deadband 0.02 -> 0.05 (radar noise at cruise).
    Offline replay of the dry-run data (real code, 50 Hz): cuts > 0.005 duty 8.0 s -> 0 s,
    biggest cut 40 % -> 11 % of the duty (T1: 43 % -> 11 %).
    gate_wheel_omega 0, gate_hold_time 0, slip_deadband 0.02 = the previous behaviour.
"""

import math
from typing import Final, Optional, Dict, List, Tuple

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

TOPIC_SLIP: Final = "/slip_ratio"
TOPIC_CORE_L: Final = "/sensors/core_left"
TOPIC_CORE_R: Final = "/sensors/core_right"
TOPIC_DUTY_TARGET_L: Final = "/commands/motor/duty_cycle/left_target"
TOPIC_DUTY_TARGET_R: Final = "/commands/motor/duty_cycle/right_target"
TOPIC_DUTY_FINAL_L: Final = "/commands/motor/duty_cycle/left"
TOPIC_DUTY_FINAL_R: Final = "/commands/motor/duty_cycle/right"
TOPIC_DELTA_D: Final = "/flc/delta_d"

POLE_DIV: Final = 4.0
GEAR: Final = 9.6115
EPS: Final = 1e-9


def tri(x: float, a: float, b: float, c: float) -> float:
    """Type-1 triangular membership (with shoulders when a==b or b==c)."""
    if x <= a or x >= c:
        if a == b and x <= a:
            return 1.0
        if b == c and x >= c:
            return 1.0
        return 0.0
    if x == b:
        return 1.0
    if x < b:
        return (x - a) / (b - a) if b > a else 1.0
    return (c - x) / (c - b) if c > b else 1.0


def it2_membership(x: float, mf: List[float], fou: float) -> Tuple[float, float]:
    """Return (upper, lower) membership for an IT2 set from a T1 triangle.

    The FoU is created by WIDENING the support for the UMF and NARROWING it for
    the LMF, by a fraction `fou` of the triangle's half-widths. This is the
    standard breakpoint-blur FoU: near a set boundary the UMF reaches further
    (so it can fire a neighbouring rule the LMF does not), which is precisely
    what makes the Nie-Tan output differ from Type-1. A purely multiplicative
    blur of the grade would cancel in Nie-Tan and have no effect, so it is
    avoided here.

    With fou=0 -> UMF==LMF==T1 triangle (collapses to Type-1).
    """
    a, b, c = mf
    lw = b - a            # left half-width
    rw = c - b            # right half-width
    # UMF: wider base (lower-left shifted left, upper-right shifted right)
    a_u = a - fou * lw
    c_u = c + fou * rw
    # LMF: narrower base (pulled toward the peak)
    a_l = a + fou * lw
    c_l = c - fou * rw
    upper = tri(x, a_u, b, c_u)
    lower = tri(x, a_l, b, c_l)
    # Guard: shoulder sets (a==b or b==c) keep their flat side at full grade.
    if a == b:                      # left shoulder (e.g. Z, Lo): full to the left
        if x <= b:
            upper = max(upper, 1.0)
            lower = max(lower, 1.0)
    if b == c:                      # right shoulder (e.g. Lg, Hi): full to the right
        if x >= b:
            upper = max(upper, 1.0)
            lower = max(lower, 1.0)
    return upper, lower


class IT2FLC(Node):
    def __init__(self):
        super().__init__("it2_flc")

        # ---- input MF breakpoints (same as T1) --------------------------
        self.declare_parameter("s_Z",  [0.0, 0.0, 0.15])
        self.declare_parameter("s_S",  [0.05, 0.20, 0.40])
        self.declare_parameter("s_Md", [0.30, 0.50, 0.70])
        self.declare_parameter("s_Lg", [0.60, 1.0, 1.0])
        self.declare_parameter("w_Lo", [0.0, 0.0, 0.40])
        self.declare_parameter("w_Me", [0.25, 0.50, 0.75])
        self.declare_parameter("w_Hi", [0.60, 1.0, 1.0])

        # ---- Footprint of Uncertainty (per input) -----------------------
        # Fraction by which UMF/LMF are inflated/deflated about the T1 grade.
        # fou_s is larger because the radar Doppler slip estimate is the noisy
        # channel the FoU is meant to absorb (chap:control_synthesis).
        self.declare_parameter("fou_s", 0.25)    # slip-input uncertainty
        self.declare_parameter("fou_w", 0.10)    # velocity-input uncertainty

        # ---- output singletons (same as T1) -----------------------------
        self.declare_parameter("y_MA", 0.0)
        self.declare_parameter("y_RS", 0.33)
        self.declare_parameter("y_RM", 0.66)
        self.declare_parameter("y_RA", 1.0)
        self.declare_parameter("dd_max", 0.15)

        # ---- scaling / safety (same as T1) ------------------------------
        self.declare_parameter("max_wheel_speed", 6.9)
        self.declare_parameter("duty_max", 1.0)
        self.declare_parameter("slip_deadband", 0.05)      # 2026-12-13 (was 0.02): radar noise at cruise gave 2-5 % fake slip
        self.declare_parameter("gate_wheel_omega", 2.3)   # rad/s (= 0.33 m/s): below this slip counts as 0 (2026-12-13)
        self.declare_parameter("gate_hold_time", 1.0)     # s the wheels must stay above gate_wheel_omega first (2026-12-13)
        self.declare_parameter("input_timeout", 0.30)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("reduction_mode", "absolute")  # or "proportional"
        self.declare_parameter("d_ref", 0.15)

        self._load_params()
        self._t_above: Optional[float] = None    # when the wheels rose above gate_wheel_omega (2026-12-13 gate)

        self._s: Optional[float] = None
        self._t_s: Optional[float] = None
        self._erpm_l = 0.0
        self._erpm_r = 0.0
        self._last_duty_l: Optional[float] = None
        self._last_duty_r: Optional[float] = None
        self._t_duty: Optional[float] = None
        self._stopped = False                    # zeros already sent after targets went stale

        self.create_subscription(Float64, TOPIC_SLIP, self._on_slip, 10)
        self.create_subscription(VescStateStamped, TOPIC_CORE_L, self._on_core_l, 10)
        self.create_subscription(VescStateStamped, TOPIC_CORE_R, self._on_core_r, 10)
        self.create_subscription(Float64, TOPIC_DUTY_TARGET_L, self._on_duty_l, 10)
        self.create_subscription(Float64, TOPIC_DUTY_TARGET_R, self._on_duty_r, 10)

        self.pub_l = self.create_publisher(Float64, TOPIC_DUTY_FINAL_L, 10)
        self.pub_r = self.create_publisher(Float64, TOPIC_DUTY_FINAL_R, 10)
        self.pub_dd = self.create_publisher(Float64, TOPIC_DELTA_D, 10)

        self.create_timer(1.0 / max(self.control_rate, 1.0), self._on_timer)

        mode = "DRY-RUN (no actuation)" if self.dry_run else "ACTUATING"
        self.get_logger().info(
            f"IT2-FLC active [{mode}] (dd_max={self.dd_max:.3f}, "
            f"fou_s={self.fou_s:.2f}, fou_w={self.fou_w:.2f}, "
            f"max_wheel_speed={self.max_w:.1f}, reduction={self.reduction_mode}, "
            f"d_ref={self.d_ref:.3f}).")

    def _load_params(self):
        g = self.get_parameter
        self.s_mf = {k: list(g(f"s_{k}").value) for k in ("Z", "S", "Md", "Lg")}
        self.w_mf = {k: list(g(f"w_{k}").value) for k in ("Lo", "Me", "Hi")}
        self.fou_s = float(g("fou_s").value)
        self.fou_w = float(g("fou_w").value)
        self.y = {k: float(g(f"y_{k}").value) for k in ("MA", "RS", "RM", "RA")}
        self.dd_max = float(g("dd_max").value)
        self.max_w = float(g("max_wheel_speed").value)
        self.duty_max = float(g("duty_max").value)
        self.deadband = float(g("slip_deadband").value)
        self.gate_w = float(g("gate_wheel_omega").value)
        self.gate_hold = float(g("gate_hold_time").value)
        self.timeout = float(g("input_timeout").value)
        self.dry_run = bool(g("dry_run").value)
        self.control_rate = float(g("control_rate").value)
        self.reduction_mode = str(g("reduction_mode").value)
        self.d_ref = float(g("d_ref").value)
        if self.reduction_mode not in ("absolute", "proportional"):
            raise ValueError(f"reduction_mode must be 'absolute' or 'proportional', "
                             f"not {self.reduction_mode!r}")
        if self.d_ref <= 0.0:
            raise ValueError("d_ref must be > 0")

        self.rules: Dict[Tuple[str, str], str] = {
            ("Z", "Lo"): "MA", ("Z", "Me"): "MA", ("Z", "Hi"): "MA",
            ("S", "Lo"): "MA", ("S", "Me"): "RS", ("S", "Hi"): "RS",
            ("Md", "Lo"): "RS", ("Md", "Me"): "RM", ("Md", "Hi"): "RM",
            ("Lg", "Lo"): "RM", ("Lg", "Me"): "RA", ("Lg", "Hi"): "RA",
        }

    # ---------------------------------------------------------------- inputs
    def _on_slip(self, msg: Float64):
        self._s = float(msg.data)
        self._t_s = self.get_clock().now().nanoseconds * 1e-9

    def _on_core_l(self, msg: VescStateStamped):
        self._erpm_l = float(msg.state.speed)

    def _on_core_r(self, msg: VescStateStamped):
        self._erpm_r = float(msg.state.speed)

    def _on_duty_l(self, msg: Float64):
        self._last_duty_l = float(msg.data)
        self._t_duty = self.get_clock().now().nanoseconds * 1e-9

    def _on_duty_r(self, msg: Float64):
        self._last_duty_r = float(msg.data)
        self._t_duty = self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ core logic
    def _wheel_omega(self) -> float:
        erpm = 0.5 * (abs(self._erpm_l) + abs(self._erpm_r))
        wheel_rpm = erpm / POLE_DIV / GEAR
        return wheel_rpm * 2.0 * math.pi / 60.0

    def _delta_d(self) -> float:
        """IT2 inference + Nie-Tan type-reduction -> corrective reduction."""
        if self._s is None or self._t_s is None:
            return 0.0
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._t_s > self.timeout:
            self.get_logger().warn("stale /slip_ratio; holding Delta d = 0.",
                                   throttle_duration_sec=2.0)
            return 0.0

        # 2026-12-13 low-speed / speed-up gate: the radar under-reads below ~0.33 m/s and lags
        # ~0.4 s when the robot speeds up -> fake slip. Count slip only after the wheels have
        # stayed above gate_wheel_omega for gate_hold_time.
        if self._wheel_omega() < self.gate_w:
            self._t_above = None
            return 0.0
        if self._t_above is None:
            self._t_above = now
        if now - self._t_above < self.gate_hold:
            return 0.0

        s = max(0.0, min(1.0, self._s))
        if s < self.deadband:
            return 0.0

        w = max(0.0, min(1.0, self._wheel_omega() / max(self.max_w, EPS)))

        # IT2 fuzzification: upper/lower memberships for each input set
        s_up = {k: it2_membership(s, self.s_mf[k], self.fou_s)[0] for k in self.s_mf}
        s_lo = {k: it2_membership(s, self.s_mf[k], self.fou_s)[1] for k in self.s_mf}
        w_up = {k: it2_membership(w, self.w_mf[k], self.fou_w)[0] for k in self.w_mf}
        w_lo = {k: it2_membership(w, self.w_mf[k], self.fou_w)[1] for k in self.w_mf}

        # Nie-Tan accumulation: pool UMF and LMF firing strengths.
        num = 0.0   # sum y_i*mu_bar_i + sum y_i*mu_under_i
        den = 0.0   # sum mu_bar_i      + sum mu_under_i
        for (ss, ws), out in self.rules.items():
            fire_up = min(s_up[ss], w_up[ws])     # UMF firing (min t-norm)
            fire_lo = min(s_lo[ss], w_lo[ws])     # LMF firing
            yi = self.y[out]
            num += yi * fire_up + yi * fire_lo
            den += fire_up + fire_lo

        if den < EPS:
            return 0.0
        frac = num / den                          # in [0,1]
        return max(0.0, min(1.0, frac)) * self.dd_max

    def _on_timer(self):
        dd = self._delta_d()
        self.pub_dd.publish(Float64(data=float(dd)))
        if self.dry_run:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t_duty is None or now - self._t_duty > self.timeout:
            # no fresh baseline duty: one explicit stop, then silence
            if self._t_duty is not None and not self._stopped:
                self.pub_l.publish(Float64(data=0.0))
                self.pub_r.publish(Float64(data=0.0))
                self.get_logger().warn("duty targets stale: sent 0.0 to both wheels.")
            self._stopped = True
            return
        self._stopped = False
        if self._last_duty_l is not None:
            self.pub_l.publish(Float64(data=self._apply(self._last_duty_l, dd)))
        if self._last_duty_r is not None:
            self.pub_r.publish(Float64(data=self._apply(self._last_duty_r, dd)))

    def _apply(self, d_target: float, dd: float) -> float:
        mag = abs(d_target)
        if self.reduction_mode == "proportional":
            mag_final = mag * max(0.0, 1.0 - dd / self.d_ref)
        else:  # absolute (thesis eq. A.2)
            mag_final = max(0.0, mag - dd)
        d_final = math.copysign(mag_final, d_target) if d_target != 0.0 else 0.0
        return float(max(-self.duty_max, min(self.duty_max, d_final)))


def main(args=None):
    rclpy.init(args=args)
    node = IT2FLC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
