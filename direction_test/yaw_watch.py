#!/usr/bin/env python3
"""Show live how far the robot has TURNED according to /odom, in degrees (read-only).

  python3 yaw_watch.py

It only listens to /odom; it never moves the robot.
  Enter   = set the counters back to 0 (e.g. after rolling forward a little)
  Ctrl+C  = quit and print the final numbers

The angle keeps counting past 360 (one full left turn = +360, right turn = -360),
so you can compare it with what the robot really did.
"""
import math
import sys
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class YawWatch(Node):
    def __init__(self):
        super().__init__('yaw_watch')
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(0.2, self._show)
        self.turned = 0.0          # [rad] since the last reset, keeps counting past 360
        self.driven = 0.0          # [m] path length since the last reset
        self.rate = 0.0            # [rad/s] from /odom twist
        self.last = None           # (yaw, x, y) of the previous message
        self.count = 0
        self.reset_wanted = False

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose
        yaw = yaw_of(p.orientation)
        if self.last is not None:
            dyaw = math.atan2(math.sin(yaw - self.last[0]), math.cos(yaw - self.last[0]))
            self.turned += dyaw
            self.driven += math.hypot(p.position.x - self.last[1], p.position.y - self.last[2])
        self.last = (yaw, p.position.x, p.position.y)
        self.rate = msg.twist.twist.angular.z
        self.count += 1
        if self.reset_wanted:
            self.turned = self.driven = 0.0
            self.reset_wanted = False
            print('\n--- reset to 0 ---')

    def line(self) -> str:
        return (f'turned {math.degrees(self.turned):+8.1f} deg   '
                f'({self.turned / (2 * math.pi):+5.2f} full turns)   '
                f'now {math.degrees(self.rate):+6.1f} deg/s   driven {self.driven:5.2f} m')

    def _show(self):
        if self.count == 0:
            print('\rwaiting for /odom ... (is the bringup running?)', end='', flush=True)
            return
        print('\r' + self.line() + '   ', end='', flush=True)


def main():
    rclpy.init()
    node = YawWatch()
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
        if node.count:
            print('\nFINAL: ' + node.line())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
