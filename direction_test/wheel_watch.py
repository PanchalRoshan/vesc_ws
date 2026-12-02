#!/usr/bin/env python3
"""Show live how far EACH wheel has rolled, from the VESC speed messages (read-only).

  python3 wheel_watch.py

Uses the same numbers as the odometry node (4 pole pairs, gear 9.6115, radius 0.1616 m).
Enter = reset to 0, Ctrl+C = quit and print the final numbers.
Drive a straight line, then compare left / right with the tape-measured distance.
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from vesc_msgs.msg import VescStateStamped

R, POLES, GEAR, TRACK = 0.1616, 4.0, 9.6115, 0.534


def wheel_speed(erpm):                      # [m/s], same formula as odometry_estimation_node.cpp
    return erpm / POLES / GEAR / 60.0 * 2.0 * math.pi * R


class WheelWatch(Node):
    def __init__(self):
        super().__init__('wheel_watch')
        self.d = {'left': 0.0, 'right': 0.0}
        self.last = {'left': None, 'right': None}
        self.count = {'left': 0, 'right': 0}
        self.reset_wanted = False
        for side in ('left', 'right'):
            self.create_subscription(VescStateStamped, f'/sensors/core_{side}',
                                     lambda m, s=side: self._on(s, m), 50)
        self.create_timer(0.2, self._show)

    def _on(self, side, msg):
        now = time.monotonic()
        if self.reset_wanted:
            self.d = {'left': 0.0, 'right': 0.0}
            self.reset_wanted = False
            print('\n--- reset to 0 ---')
        if self.last[side] is not None:
            self.d[side] += wheel_speed(msg.state.speed) * (now - self.last[side])
        self.last[side] = now
        self.count[side] += 1

    def line(self):
        dl, dr = self.d['left'], self.d['right']
        mean = (dl + dr) / 2.0
        diff = (dl - dr) / mean * 100.0 if abs(mean) > 0.05 else 0.0
        yaw = math.degrees((dr - dl) / TRACK)
        return (f'left {dl:6.3f} m   right {dr:6.3f} m   mean {mean:6.3f} m   '
                f'left-right {diff:+5.1f} %   odometry turn {yaw:+6.1f} deg')

    def _show(self):
        if not self.count['left'] or not self.count['right']:
            print('\rwaiting for /sensors/core_left and /sensors/core_right ... (bringup running?)',
                  end='', flush=True)
            return
        print('\r' + self.line() + '   ', end='', flush=True)


def main():
    rclpy.init()
    node = WheelWatch()
    print('Enter = reset to 0,  Ctrl+C = quit')

    def keys():
        while True:
            try:
                input()
            except (EOFError, KeyboardInterrupt):
                return
            node.reset_wanted = True

    threading.Thread(target=keys, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.count['left']:
            print('\nFINAL: ' + node.line())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
