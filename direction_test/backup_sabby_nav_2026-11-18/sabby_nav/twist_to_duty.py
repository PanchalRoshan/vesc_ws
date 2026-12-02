#!/usr/bin/env python3
"""twist_to_duty: Nav2-style Twist (m/s, rad/s) -> duty-fraction Twist for cmdv_mapper.

    Nav2 / teleop  --/cmd_vel_phys-->  twist_to_duty  --/cmd_vel-->  cmdv_mapper

Open loop.  With the default speed_per_duty = 1.0 and no dead band linear.x passes
through unchanged, but angular.z [rad/s] becomes the wheel-duty difference
angular.z * track / 2 (0.3 rad/s -> 0.0801).  Calibrate speed_per_duty / deadband
and change them live with `ros2 param set`.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node

from sabby_nav.duty_model import DutyModel, twist_to_duty_twist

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
}


class TwistToDuty(Node):
    def __init__(self):
        super().__init__('twist_to_duty')

        self.declare_parameter('input_topic', '/cmd_vel_phys')
        self.declare_parameter('output_topic', '/cmd_vel')
        defaults = DutyModel()
        self.declare_parameter('track', defaults.track)
        self.declare_parameter('speed_per_duty', defaults.speed_per_duty)
        self.declare_parameter('deadband', defaults.deadband)
        self.declare_parameter('min_speed', defaults.min_speed)
        self.declare_parameter('left_gain', defaults.left_gain)
        self.declare_parameter('right_gain', defaults.right_gain)
        self.declare_parameter('max_wheel_duty', defaults.max_wheel_duty)
        self.declare_parameter('max_linear', defaults.max_linear)
        self.declare_parameter('max_angular', defaults.max_angular)
        self.declare_parameter('cmd_timeout', 0.5)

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
        self._timer = self.create_timer(0.05, self._watchdog)
        self._active = False
        self._last_rx = self.get_clock().now()

        self.get_logger().info(
            f'twist_to_duty: {in_topic} (m/s, rad/s) -> {out_topic} (duty fractions), '
            f'speed_per_duty={self.get_parameter("speed_per_duty").value}')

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
                         left_gain=g('left_gain'), right_gain=g('right_gain'),
                         max_wheel_duty=g('max_wheel_duty'), max_linear=g('max_linear'),
                         max_angular=g('max_angular'))

    def _publish(self, linear: float, angular: float):
        out = Twist()
        out.linear.x = float(linear)
        out.angular.z = float(angular)
        self._pub.publish(out)

    # ---------------------------------------------------------------- callbacks
    def _on_cmd(self, msg: Twist):
        linear, angular = twist_to_duty_twist(msg.linear.x, msg.angular.z, self._model())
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
            self.get_logger().warn('no command received - sent zero duty')

    def stop(self):
        if self._active:
            self._publish(0.0, 0.0)
            self._active = False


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
