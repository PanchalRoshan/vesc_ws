#!/usr/bin/env python3
"""Live view for the direction test: what is commanded and what the robot reports, twice a second.

Ctrl+C to quit.  Only listens, never sends anything.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

HEADER = ('  command to twist_to_duty |  duty sent to VESCs |  motor speed (ERPM)  |      odometry\n'
          '     fwd m/s  turn rad/s   |    left     right   |    left      right   |  fwd m/s  turn rad/s')


class Monitor(Node):
    def __init__(self):
        super().__init__('direction_monitor')
        self.value = {}
        self.stamp = {}
        self._listen(Twist, '/cmd_vel_phys', 'cmd', lambda m: (m.linear.x, m.angular.z))
        self._listen(Float64, '/commands/motor/duty_cycle/left', 'duty_l', lambda m: m.data)
        self._listen(Float64, '/commands/motor/duty_cycle/right', 'duty_r', lambda m: m.data)
        self._listen(VescStateStamped, '/sensors/core_left', 'erpm_l', lambda m: m.state.speed)
        self._listen(VescStateStamped, '/sensors/core_right', 'erpm_r', lambda m: m.state.speed)
        self._listen(Odometry, '/odom', 'odom',
                     lambda m: (m.twist.twist.linear.x, m.twist.twist.angular.z))
        self.lines = 0
        self.create_timer(0.5, self._print)

    def _listen(self, kind, topic, key, extract):
        def callback(msg):
            self.value[key] = extract(msg)
            self.stamp[key] = time.monotonic()
        self.create_subscription(kind, topic, callback, 10)

    def _get(self, key, max_age=None):
        if key not in self.value:
            return None
        if max_age is not None and time.monotonic() - self.stamp[key] > max_age:
            return None
        return self.value[key]

    def _print(self):
        if self.lines % 20 == 0:
            print(HEADER)
        self.lines += 1
        cmd = self._get('cmd', 0.5)            # commands repeat 10x/s while a test runs
        odom = self._get('odom', 1.0)
        dl, dr = self._get('duty_l'), self._get('duty_r')   # last order each VESC received

        def num(v, width, digits):
            return f'{"-":>{width}s}' if v is None else f'{v:+{width}.{digits}f}'
        cmd_txt = ('  (no command)       ' if cmd is None else
                   f'{num(cmd[0], 9, 2)} {num(cmd[1], 10, 2)} ')
        print(f'  {cmd_txt}    | {num(dl, 8, 3)} {num(dr, 8, 3)}   |'
              f' {num(self._get("erpm_l", 1.0), 8, 0)} {num(self._get("erpm_r", 1.0), 9, 0)}   |'
              f' {num(None if odom is None else odom[0], 8, 3)} {num(None if odom is None else odom[1], 10, 3)}',
              flush=True)


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
