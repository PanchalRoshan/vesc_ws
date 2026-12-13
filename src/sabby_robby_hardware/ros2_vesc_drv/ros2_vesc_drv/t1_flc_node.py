#!/usr/bin/env python3
# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
"""
t1_flc_node.py — Type-1 Fuzzy Logic traction controller (T1-FLC).

Experimental arm 2 of 3 (Baseline / T1-FLC / IT2-FLC). Consumes the measured
slip ratio from slip_estimator.py and the wheel angular velocity from the VESC,
and applies a corrective reduction to the baseline duty cycle:

    d_final(t) = d_target(t) - Delta d(t)            (eq. in chap:control_synthesis)

Fuzzy design (matches tab:rulebase exactly):

  Inputs
    s      : slip ratio, universe [0,1], sets  {Z, S, Md, Lg}
    w_norm : wheel angular velocity normalised to [0,1] of max_wheel_speed,
             sets {Lo, Me, Hi}
  Rule base (4x3 Mamdani matrix, AND = min t-norm):
                 Lo    Me    Hi
        Z   ->   MA    MA    MA
        S   ->   MA    RS    RS
        Md  ->   RS    RM    RM
        Lg  ->   RM    RA    RA
  Output sets (Sugeno singletons, scaled by dd_max):
        MA = 0.00, RS = 0.33, RM = 0.66, RA = 1.00   (times dd_max)
  Defuzzification: firing-strength-weighted average (Sugeno / TSK).

NOTE on inference: the rule base is the Mamdani matrix of tab:rulebase; the
consequents are implemented as singletons (Sugeno) so the output is the
weighted average  Delta d = sum(mu_i * y_i) / sum(mu_i). This yields the
smooth, monotonic control surface described in chap:control_synthesis and is
consistent with the singleton-centroid form of the IT2-FLC Nie-Tan
type-reduction (so T1 and IT2 share the same output representation).
Chapter 4 prose should describe a Sugeno/TSK inference accordingly.

All membership-function breakpoints, the velocity normaliser, and the output
scale dd_max are ROS parameters so the controller is tuned on hardware without
editing code. The defaults below are reasonable starting points, NOT a tuned
controller -- tuning is part of the experimental procedure.

Phase-2 additions:
  * SAFETY: the duty targets have a staleness timeout (input_timeout, as in the
    IT2 node). When they stop arriving, one 0.0 is published per wheel and then
    nothing, so the VESC firmware timeout can stop the motors. Previously the
    last target was re-sent at control_rate forever.
  * reduction_mode: 'absolute' (default, thesis eq. A.2):
        d_final = sgn(d) * max(0, |d| - Delta d)
    'proportional': the same relative cut at every speed,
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

# --- pipeline interfaces (overridable as parameters) ---------------------
TOPIC_SLIP: Final = "/slip_ratio"
TOPIC_CORE_L: Final = "/sensors/core_left"
TOPIC_CORE_R: Final = "/sensors/core_right"
# baseline duty in (from cmdv_mapper, remapped to a *_target topic):
TOPIC_DUTY_TARGET_L: Final = "/commands/motor/duty_cycle/left_target"
TOPIC_DUTY_TARGET_R: Final = "/commands/motor/duty_cycle/right_target"
# corrected duty out (to the VESC driver, the real input topics):
TOPIC_DUTY_FINAL_L: Final = "/commands/motor/duty_cycle/left"
TOPIC_DUTY_FINAL_R: Final = "/commands/motor/duty_cycle/right"
TOPIC_DELTA_D: Final = "/flc/delta_d"   # published for logging / analysis

# eRPM -> wheel angular velocity (rad/s): erpm / POLE_DIV / GEAR * 2pi/60
POLE_DIV: Final = 4.0
GEAR: Final = 9.6115
EPS: Final = 1e-9


def tri(x: float, a: float, b: float, c: float) -> float:
    """Triangular membership; supports shoulders when a==b or b==c."""
    if x <= a or x >= c:
        # shoulder cases: open on the left (a==b) or right (b==c)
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


class T1FLC(Node):
    def __init__(self):
        super().__init__("t1_flc")

        # ---- input MF breakpoints (triangles on [0,1]) ------------------
        # slip s: Z, S, Md, Lg  (shoulders at the ends)
        self.declare_parameter("s_Z",  [0.0, 0.0, 0.15])
        self.declare_parameter("s_S",  [0.05, 0.20, 0.40])
        self.declare_parameter("s_Md", [0.30, 0.50, 0.70])
        self.declare_parameter("s_Lg", [0.60, 1.0, 1.0])
        # wheel speed (normalised): Lo, Me, Hi
        self.declare_parameter("w_Lo", [0.0, 0.0, 0.40])
        self.declare_parameter("w_Me", [0.25, 0.50, 0.75])
        self.declare_parameter("w_Hi", [0.60, 1.0, 1.0])

        # ---- output singletons (fractions of dd_max) --------------------
        self.declare_parameter("y_MA", 0.0)
        self.declare_parameter("y_RS", 0.33)
        self.declare_parameter("y_RM", 0.66)
        self.declare_parameter("y_RA", 1.0)
        self.declare_parameter("dd_max", 0.15)      # max duty reduction

        # ---- scaling / safety -------------------------------------------
        self.declare_parameter("max_wheel_speed", 40.0)  # rad/s -> normaliser
        self.declare_parameter("duty_min", 0.0)      # clamp d_final floor
        self.declare_parameter("duty_max", 1.0)      # clamp d_final ceiling
        self.declare_parameter("slip_deadband", 0.05)  # ignore |s| below this. 2026-12-13 (was 0.02): radar noise at cruise gave 2-5 % fake slip
        self.declare_parameter("gate_wheel_omega", 2.3)   # rad/s (= 0.33 m/s): below this slip counts as 0 (2026-12-13)
        self.declare_parameter("gate_hold_time", 1.0)     # s the wheels must stay above gate_wheel_omega first (2026-12-13)
        self.declare_parameter("input_timeout", 0.30)  # s; stale-input guard
        self.declare_parameter("dry_run", False)     # observe-only: never actuate
        self.declare_parameter("control_rate", 50.0)  # Hz; delta_d publish rate
        self.declare_parameter("reduction_mode", "absolute")  # or "proportional"
        self.declare_parameter("d_ref", 0.15)        # proportional: duty where both modes agree

        self._load_params()
        self._t_above: Optional[float] = None    # when the wheels rose above gate_wheel_omega (2026-12-13 gate)

        # state
        self._s: Optional[float] = None
        self._t_s: Optional[float] = None
        self._erpm_l = 0.0
        self._erpm_r = 0.0
        self._duty_l: Optional[float] = None
        self._duty_r: Optional[float] = None
        self._t_duty: Optional[float] = None     # when a duty target last arrived
        self._stopped = False                    # zeros already sent after targets went stale

        # subscriptions
        self.create_subscription(Float64, self.p_slip, self._on_slip, 10)
        self.create_subscription(VescStateStamped, self.p_core_l, self._on_core_l, 10)
        self.create_subscription(VescStateStamped, self.p_core_r, self._on_core_r, 10)
        self.create_subscription(Float64, self.p_duty_t_l, self._on_duty_l, 10)
        self.create_subscription(Float64, self.p_duty_t_r, self._on_duty_r, 10)

        # publishers
        self.pub_l = self.create_publisher(Float64, self.p_duty_f_l, 10)
        self.pub_r = self.create_publisher(Float64, self.p_duty_f_r, 10)
        self.pub_dd = self.create_publisher(Float64, self.p_delta_d, 10)

        # Control timer: computes and publishes Delta d continuously from the
        # latest slip, independent of whether a duty target is arriving. This
        # makes /flc/delta_d observable even with no duty stream (dry_run), and
        # decouples the correction rate from the duty publish rate.
        self.create_timer(1.0 / max(self.control_rate, 1.0), self._on_timer)

        if self.dry_run:
            self.get_logger().warn(
                "DRY-RUN mode: computing Delta d but NOT actuating duty.")

        self.get_logger().info(
            f"T1-FLC active (dd_max={self.dd_max:.3f}, "
            f"max_wheel_speed={self.max_w:.1f} rad/s, reduction={self.reduction_mode}, "
            f"d_ref={self.d_ref:.3f}, duty timeout={self.timeout:.2f} s).")

    def _load_params(self):
        g = self.get_parameter
        self.p_slip = TOPIC_SLIP
        self.p_core_l, self.p_core_r = TOPIC_CORE_L, TOPIC_CORE_R
        self.p_duty_t_l, self.p_duty_t_r = TOPIC_DUTY_TARGET_L, TOPIC_DUTY_TARGET_R
        self.p_duty_f_l, self.p_duty_f_r = TOPIC_DUTY_FINAL_L, TOPIC_DUTY_FINAL_R
        self.p_delta_d = TOPIC_DELTA_D

        self.s_mf = {k: list(g(f"s_{k}").value) for k in ("Z", "S", "Md", "Lg")}
        self.w_mf = {k: list(g(f"w_{k}").value) for k in ("Lo", "Me", "Hi")}
        self.y = {k: float(g(f"y_{k}").value) for k in ("MA", "RS", "RM", "RA")}
        self.dd_max = float(g("dd_max").value)
        self.max_w = float(g("max_wheel_speed").value)
        self.duty_min = float(g("duty_min").value)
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

        # rule base: (slip_set, vel_set) -> output_set  (tab:rulebase)
        self.rules: Dict[Tuple[str, str], str] = {
            ("Z", "Lo"): "MA", ("Z", "Me"): "MA", ("Z", "Hi"): "MA",
            ("S", "Lo"): "MA", ("S", "Me"): "RS", ("S", "Hi"): "RS",
            ("Md", "Lo"): "RS", ("Md", "Me"): "RM", ("Md", "Hi"): "RM",
            ("Lg", "Lo"): "RM", ("Lg", "Me"): "RA", ("Lg", "Hi"): "RA",
        }

    # ----------------------------------------------------------- inputs
    def _on_slip(self, msg: Float64):
        self._s = float(msg.data)
        self._t_s = self.get_clock().now().nanoseconds * 1e-9

    def _on_core_l(self, msg: VescStateStamped):
        self._erpm_l = float(msg.state.speed)

    def _on_core_r(self, msg: VescStateStamped):
        self._erpm_r = float(msg.state.speed)

    def _on_duty_l(self, msg: Float64):
        self._duty_l = float(msg.data)
        self._t_duty = self.get_clock().now().nanoseconds * 1e-9

    def _on_duty_r(self, msg: Float64):
        self._duty_r = float(msg.data)
        self._t_duty = self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------- core logic
    def _wheel_omega(self) -> float:
        """Mean wheel angular velocity (rad/s) from L/R eRPM."""
        erpm = 0.5 * (abs(self._erpm_l) + abs(self._erpm_r))
        wheel_rpm = erpm / POLE_DIV / GEAR
        return wheel_rpm * 2.0 * math.pi / 60.0

    def _delta_d(self) -> float:
        """Sugeno T1-FLC inference -> corrective duty reduction (>=0)."""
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
            return 0.0  # negligible slip -> maintain (MA), no correction

        w = max(0.0, min(1.0, self._wheel_omega() / max(self.max_w, EPS)))

        # fuzzify
        mu_s = {k: tri(s, *self.s_mf[k]) for k in self.s_mf}
        mu_w = {k: tri(w, *self.w_mf[k]) for k in self.w_mf}

        # inference: AND = min; accumulate weighted singletons
        num = 0.0
        den = 0.0
        for (ss, ws), out in self.rules.items():
            fire = min(mu_s[ss], mu_w[ws])   # min t-norm
            if fire <= 0.0:
                continue
            num += fire * self.y[out]
            den += fire

        if den < EPS:
            return 0.0
        frac = num / den                      # in [0,1] (singleton fractions)
        return max(0.0, min(1.0, frac)) * self.dd_max

    def _on_timer(self):
        """Compute Delta d from latest slip every cycle; publish it always.

        Actuate the corrected duty only when NOT in dry_run AND a fresh duty
        target exists. In dry_run, /flc/delta_d is published for observation
        but no duty command is ever sent.
        """
        dd = self._delta_d()
        self.pub_dd.publish(Float64(data=float(dd)))

        if self.dry_run:
            return  # observe-only: never touch the duty topics

        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t_duty is None or now - self._t_duty > self.timeout:
            # SAFETY: no fresh baseline duty -> one explicit stop, then silence,
            # so the VESC firmware timeout can also act.
            if self._t_duty is not None and not self._stopped:
                self.pub_l.publish(Float64(data=0.0))
                self.pub_r.publish(Float64(data=0.0))
                self.get_logger().warn("duty targets stale: sent 0.0 to both wheels.")
            self._stopped = True
            return
        self._stopped = False

        if self._duty_l is not None:
            self._actuate(self._duty_l, dd, self.pub_l)
        if self._duty_r is not None:
            self._actuate(self._duty_r, dd, self.pub_r)

    def _final_duty(self, d_target: float, dd: float) -> float:
        """Apply the corrective reduction to one wheel's target duty."""
        if d_target == 0.0:
            return 0.0
        if self.reduction_mode == "proportional":
            mag_final = abs(d_target) * max(0.0, 1.0 - dd / self.d_ref)
        else:  # absolute (thesis eq. A.2)
            mag_final = max(0.0, abs(d_target) - dd)
        return math.copysign(mag_final, d_target)

    def _actuate(self, d_target: float, dd: float, pub):
        """d_final = d_target reduced by Delta d (magnitude-reducing), clamped."""
        d_final = self._final_duty(d_target, dd)
        d_final = max(-self.duty_max, min(self.duty_max, d_final))
        pub.publish(Float64(data=float(d_final)))


def main(args=None):
    rclpy.init(args=args)
    node = T1FLC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()