#!/usr/bin/env python3
"""twist_to_duty: Nav2-style Twist (m/s, rad/s) -> duty-fraction Twist for cmdv_mapper.

    Nav2 / teleop  --/cmd_vel_phys-->  twist_to_duty  --/cmd_vel-->  cmdv_mapper

Open loop.  With the default speed_per_duty = 1.0 and no dead band linear.x passes
through unchanged, but angular.z [rad/s] becomes the wheel-duty difference
angular.z * track / 2 (0.3 rad/s -> 0.0801).  Calibrate speed_per_duty / deadband
and change them live with `ros2 param set`.

Start kick (off while kick_duty = 0.0): a wheel needs more duty to START than to KEEP
moving.  While a wheel is asked to move at least kick_speed but /odom says it is almost
standing still, it gets at least kick_duty, for at most kick_max_time seconds.
Heading hold (2026-12-13, off while heading_hold_gain = 0.0): during a dead-straight request
(angular exactly 0, e.g. Nav2 BackUp / DriveOnHeading) steer back to the heading of the start
(wheel odometry), because the slow-speed motor mismatch curved those moves ~10 deg/m.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node

from sabby_nav.duty_model import DutyModel, HeadingHold, speed_to_duty, twist_to_duty_twist

ODOM_TIMEOUT = 0.5   # [s] older /odom is not trusted -> no kick

# parameter name -> validity rule
RULES = {
    'track': lambda x: x > 0.0,
    'speed_per_duty': lambda x: x > 0.0,
    'deadband': lambda x: 0.0 <= x < 0.9,
    'min_speed': lambda x: x >= 0.0,
    'left_gain': lambda x: 0.1 <= x <= 3.0,
    'right_gain': lambda x: 0.1 <= x <= 3.0,
    'max_wheel_duty': lambda x: 0.0 < x <= 1.0,
    'max_linear': lambda x: x > 0.0,
    'max_angular': lambda x: x > 0.0,
    'cmd_timeout': lambda x: x >= 0.1,
    'kick_duty': lambda x: 0.0 <= x <= 0.2,
    'kick_speed': lambda x: x > 0.0,
    'min_moving_speed': lambda x: 0.0 <= x <= 0.2,
    'kick_max_time': lambda x: x > 0.0,
    'heading_hold_gain': lambda x: 0.0 <= x <= 5.0,
    'heading_hold_max': lambda x: 0.0 <= x <= 0.5,
}


class _Kick:
    """Start-kick memory of one wheel."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.started = None    # when the current kick began [s]; None = not kicking
        self.sign = 0.0        # direction the wheel is asked to turn
        self.gave_up = False   # kicked for kick_max_time without moving


class TwistToDuty(Node):
    def __init__(self):
        super().__init__('twist_to_duty')

        self.declare_parameter('input_topic', '/cmd_vel_phys')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        defaults = DutyModel()
        self.declare_parameter('track', defaults.track)
        self.declare_parameter('speed_per_duty', defaults.speed_per_duty)
        self.declare_parameter('deadband', defaults.deadband)
        self.declare_parameter('min_speed', defaults.min_speed)
        self.declare_parameter('min_moving_speed', defaults.min_moving_speed)
        self.declare_parameter('left_gain', defaults.left_gain)
        self.declare_parameter('right_gain', defaults.right_gain)
        self.declare_parameter('max_wheel_duty', defaults.max_wheel_duty)
        self.declare_parameter('max_linear', defaults.max_linear)
        self.declare_parameter('max_angular', defaults.max_angular)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('kick_duty', 0.0)
        self.declare_parameter('kick_speed', 0.03)
        self.declare_parameter('kick_max_time', 1.0)
        self.declare_parameter('heading_hold_gain', 0.0)   # 2026-12-13: 0 = off (see HeadingHold in duty_model.py)
        self.declare_parameter('heading_hold_max', 0.15)   # [rad/s] largest steering correction

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        if in_topic == out_topic:
            raise ValueError('input_topic and output_topic must differ (feedback loop)')

        # values from a YAML file or the command line arrive before the callback exists
        checked = self._validate([self.get_parameter(name) for name in RULES])
        if not checked.successful:
            raise ValueError(checked.reason)
        self.add_on_set_parameters_callback(self._validate)

        self._pub = self.create_publisher(Twist, out_topic, 10)
        self._sub = self.create_subscription(Twist, in_topic, self._on_cmd, 10)
        self._odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._on_odom, 10)
        self._timer = self.create_timer(0.05, self._watchdog)
        self._active = False
        self._last_rx = self.get_clock().now()
        self._wheel_speed = {'left': 0.0, 'right': 0.0}   # [m/s] from /odom
        self._odom_rx = None                              # when /odom last arrived [s]
        self._kicks = {'left': _Kick(), 'right': _Kick()}
        self._yaw = None                                  # [rad] heading from /odom (wheel odometry)
        self._hold = HeadingHold()

        self.get_logger().info(
            f'twist_to_duty: {in_topic} (m/s, rad/s) -> {out_topic} (duty fractions), '
            f'speed_per_duty={self.get_parameter("speed_per_duty").value}, '
            f'kick_duty={self.get_parameter("kick_duty").value}, '
            f'min_moving_speed={self.get_parameter("min_moving_speed").value}')

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _validate(params):
        for p in params:
            rule = RULES.get(p.name)
            if rule is None:
                continue
            ok = isinstance(p.value, (int, float)) and math.isfinite(p.value) and rule(p.value)
            if not ok:
                return SetParametersResult(successful=False,
                                           reason=f'invalid value for {p.name}: {p.value}')
        return SetParametersResult(successful=True)

    def _model(self) -> DutyModel:
        g = lambda n: float(self.get_parameter(n).value)  # noqa: E731
        return DutyModel(track=g('track'), speed_per_duty=g('speed_per_duty'),
                         deadband=g('deadband'), min_speed=g('min_speed'),
                         min_moving_speed=g('min_moving_speed'),
                         left_gain=g('left_gain'), right_gain=g('right_gain'),
                         max_wheel_duty=g('max_wheel_duty'), max_linear=g('max_linear'),
                         max_angular=g('max_angular'))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, linear: float, angular: float):
        out = Twist()
        out.linear.x = float(linear)
        out.angular.z = float(angular)
        self._pub.publish(out)

    def _reset_kicks(self):
        for k in self._kicks.values():
            k.reset()

    def _apply_kick(self, side: str, duty: float, m: DutyModel, now: float) -> float:
        """Raise one wheel's duty to kick_duty while it is asked to move but stands still."""
        k = self._kicks[side]
        kick = min(float(self.get_parameter('kick_duty').value), m.max_wheel_duty)
        if kick <= 0.0 or duty == 0.0:
            k.reset()                       # kick switched off, or wheel told to stop
            return duty
        sign = math.copysign(1.0, duty)
        if sign != k.sign:                  # new start, or the wheel changes direction
            k.reset()
            k.sign = sign
        kick_speed = float(self.get_parameter('kick_speed').value)
        odom_ok = self._odom_rx is not None and now - self._odom_rx < ODOM_TIMEOUT
        if (k.gave_up or not odom_ok or abs(duty) >= kick
                or abs(duty) < speed_to_duty(kick_speed, m)):
            return duty                     # gave up / cannot see the wheel / no need
        if abs(self._wheel_speed[side]) >= kick_speed:
            k.started = None                # the wheel is turning: no kick
            return duty
        if k.started is None:
            k.started = now
        if now - k.started > float(self.get_parameter('kick_max_time').value):
            k.gave_up = True
            self.get_logger().warn(f'{side} wheel did not start during the kick - '
                                   'no more kicks until it is told to stop')
            return duty
        return math.copysign(kick, duty)

    # ---------------------------------------------------------------- callbacks
    def _on_odom(self, msg: Odometry):
        half = float(self.get_parameter('track').value) / 2.0
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self._wheel_speed = {'left': v - w * half, 'right': v + w * half}
        self._odom_rx = self._now()
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_cmd(self, msg: Twist):
        m = self._model()
        now = self._now()
        self._hold.gain = float(self.get_parameter('heading_hold_gain').value)
        self._hold.max_correction = float(self.get_parameter('heading_hold_max').value)
        odom_ok = self._odom_rx is not None and now - self._odom_rx < ODOM_TIMEOUT
        request_w = self._hold.update(msg.linear.x, msg.angular.z, self._yaw if odom_ok else None)
        linear, angular = twist_to_duty_twist(msg.linear.x, request_w, m)
        # cmdv_mapper drives left = linear - angular, right = linear + angular
        left, right = linear - angular, linear + angular
        kick_left = self._apply_kick('left', left, m, now)
        kick_right = self._apply_kick('right', right, m, now)
        if (kick_left, kick_right) != (left, right):
            linear, angular = (kick_left + kick_right) / 2.0, (kick_right - kick_left) / 2.0
        self._publish(linear, angular)
        self._last_rx = self.get_clock().now()
        self._active = True

    def _watchdog(self):
        """Stop the wheels once if the commands stop arriving (e.g. Nav2 crashed)."""
        if not self._active:
            return
        age = (self.get_clock().now() - self._last_rx).nanoseconds * 1e-9
        if age > float(self.get_parameter('cmd_timeout').value):
            self._publish(0.0, 0.0)
            self._active = False
            self._reset_kicks()
            self.get_logger().warn('no command received - sent zero duty')

    def stop(self):
        if self._active:
            self._publish(0.0, 0.0)
            self._active = False
        self._reset_kicks()


def main(args=None):
    rclpy.init(args=args)
    node = TwistToDuty()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:  # context may already be shut down
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
