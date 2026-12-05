"""joy_guard: stale stick values must not drive the robot (2026-12-05).

Why: when a controller connects, joy_node (joy 3.3.0, joy.cpp:384-385) fills every axis with SDL's
"initial state". For the Xbox controller over Bluetooth that is FULL deflection (1.0) until the stick
is moved for the first time (seen on the NUC 2026-12-05 19:08:59-19:09:32). Holding the deadman
before touching the sticks then drives full forward + full left turn.

What: sits between joy_node and teleop_node (/joy -> /joy_guarded). After every (re)connect, each
axis is sent as 0.0 until its value changes once (= a real stick event has arrived). Buttons pass
through unchanged, so the deadman still works - it just can't drive with stale stick values.
A (re)connect is: the first message, a pause in /joy longer than gap_timeout (joy_node publishes at
20 Hz only while a controller is open, joy.cpp:476), or a different number of axes.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

MOVED_EPS = 0.01  # [-] an axis counts as moved once it differs from its connect value by more than this


class JoyGuard(Node):
    def __init__(self):
        super().__init__('joy_guard')
        self.declare_parameter('gap_timeout', 0.5)  # [s] /joy silence that counts as a disconnect
        self._ref = None       # axis values at (re)connect
        self._live = []        # per axis: True once it has moved since the (re)connect
        self._last_rx = None
        self._pub = self.create_publisher(Joy, 'joy_guarded', 10)
        self.create_subscription(Joy, 'joy', self._on_joy, 10)

    def _on_joy(self, msg: Joy):
        now = self.get_clock().now()
        gap = 0.0 if self._last_rx is None else (now - self._last_rx).nanoseconds * 1e-9
        self._last_rx = now
        if (self._ref is None or len(msg.axes) != len(self._ref)
                or gap > float(self.get_parameter('gap_timeout').value)):
            self._ref = list(msg.axes)
            self._live = [False] * len(msg.axes)
            self.get_logger().warn('joystick (re)connected: sticks send 0 until each one is moved once')

        axes = []
        for i, v in enumerate(msg.axes):
            if not self._live[i] and abs(v - self._ref[i]) > MOVED_EPS:
                self._live[i] = True
                self.get_logger().info(f'axis {i} live')
            axes.append(v if self._live[i] else 0.0)

        out = Joy()
        out.header = msg.header
        out.axes = axes
        out.buttons = list(msg.buttons)
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JoyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
