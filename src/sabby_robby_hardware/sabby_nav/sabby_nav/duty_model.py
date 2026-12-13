"""Pure conversion maths for twist_to_duty (no ROS imports, unit-testable).

cmdv_mapper (ros2_vesc_drv) turns a Twist into wheel duty cycles with
    left  = linear.x - angular.z
    right = linear.x + angular.z          (each clamped to [-1, 1])
and then inverts the right motor for the mirrored mounting.  So the numbers in
its Twist are duty fractions, not m/s and rad/s.  This module converts a Twist
in physical units into the duty-fraction Twist that cmdv_mapper expects.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class DutyModel:
    track: float = 0.534           # distance between wheel centres [m]
    speed_per_duty: float = 1.0    # wheel speed at duty 1.0 [m/s]  (1.0 = identity, uncalibrated)
    deadband: float = 0.0          # duty at which a wheel just starts to move
    min_speed: float = 0.01        # |wheel speed| below this -> duty 0 [m/s]
    min_moving_speed: float = 0.0  # 0 < |wheel speed| below this -> raised to this [m/s] (0.0 = off)
    left_gain: float = 1.0         # per-side trim for motor mismatch
    right_gain: float = 1.0
    max_wheel_duty: float = 0.5    # safety ceiling for either wheel
    max_linear: float = 0.4        # safety ceiling on the commanded linear speed [m/s]
    max_angular: float = 1.0       # safety ceiling on the commanded angular speed [rad/s]


def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def speed_to_duty(speed: float, m: DutyModel) -> float:
    """Wheel speed [m/s] -> duty fraction, linear with an optional start-up offset.

    A wheel is either stopped (|speed| < min_speed) or asked for at least min_moving_speed:
    below that the motors shake instead of rolling (ramp tests 2026-11-28)."""
    if abs(speed) < m.min_speed:
        return 0.0
    if abs(speed) < m.min_moving_speed:
        speed = math.copysign(m.min_moving_speed, speed)
    magnitude = m.deadband + (1.0 - m.deadband) * abs(speed) / m.speed_per_duty
    return math.copysign(magnitude, speed)


def twist_to_duty_twist(v: float, w: float, m: DutyModel) -> Tuple[float, float]:
    """(v [m/s], w [rad/s]) -> (linear.x, angular.z) in duty fractions for cmdv_mapper."""
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0.0
    v = _clamp(v, -m.max_linear, m.max_linear)
    w = _clamp(w, -m.max_angular, m.max_angular)

    v_left = v - w * m.track / 2.0
    v_right = v + w * m.track / 2.0
    d_left = speed_to_duty(v_left, m) * m.left_gain
    d_right = speed_to_duty(v_right, m) * m.right_gain

    peak = max(abs(d_left), abs(d_right))
    if peak > m.max_wheel_duty:                 # scale both, keep the turning ratio
        scale = m.max_wheel_duty / peak
        d_left *= scale
        d_right *= scale

    return (d_left + d_right) / 2.0, (d_right - d_left) / 2.0


def wrap_angle(a: float) -> float:
    """Angle difference into (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


class HeadingHold:
    """2026-12-13: keep the heading during a DEAD-STRAIGHT move (angular request exactly 0).

    Nav2's BackUp and DriveOnHeading (forward escape) drive "blind" with angular = 0.  At their slow
    speeds the motors are not matched (robot test 13 Dec, drift_test.py, wheel odometry): back-up
    0.09-0.20 m/s turned -9 to -12 deg/m, forward 0.10-0.15 m/s -9 to -19 deg/m, both clockwise -> the
    tail swung into the wall.  A fixed trim cannot fit every speed (the 12-12 trims are right at
    0.24 m/s).  So: while the request is straight and the robot moves, remember the heading at the
    start and steer back to it:  angular = gain * (start heading - heading), at most max_correction.
    Any real turn request (|angular| > straight_eps) or standing still resets it, so normal Nav2
    driving (the controller always sends some angular) is unchanged.  gain 0 = off."""

    def __init__(self, gain: float = 0.0, max_correction: float = 0.15,
                 straight_eps: float = 1e-6, min_linear: float = 0.02):
        self.gain = gain                      # [1/s]: angular [rad/s] per rad of heading error
        self.max_correction = max_correction  # [rad/s]
        self.straight_eps = straight_eps      # [rad/s] |angular| at or below this = "straight" (behaviours send exactly 0)
        self.min_linear = min_linear          # [m/s] slower = standing -> no hold
        self.start_yaw: Optional[float] = None

    def update(self, linear: float, angular: float, yaw: Optional[float]) -> float:
        """Angular request [rad/s] to send instead of `angular`."""
        straight = abs(angular) <= self.straight_eps and abs(linear) >= self.min_linear
        if self.gain <= 0.0 or not straight or yaw is None or not math.isfinite(yaw):
            self.start_yaw = None
            return angular
        if self.start_yaw is None:
            self.start_yaw = yaw
        correction = self.gain * wrap_angle(self.start_yaw - yaw)
        return _clamp(correction, -self.max_correction, self.max_correction)
