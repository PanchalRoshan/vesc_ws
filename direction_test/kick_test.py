#!/usr/bin/env python3
"""Start-kick test (robot ON THE FLOOR): pedal KICK for 1 s to get moving, then CRUISE for 3 s, then stop.

  python3 kick_test.py linear 0.05 0.03    # straight: 1 s at pedal 0.05, then 3 s at 0.03
  python3 kick_test.py turn   0.05 0.03    # on the spot: each wheel +/- the pedal (turns left)

Prints the steady /odom speed at the end of the kick and during the cruise, so you can see
whether the robot KEEPS moving at a pedal that is too small to START it.
Needs the bringup running. twist_to_duty must NOT run. Do not hold the joystick deadman.
Sends a stop at the end and on Ctrl+C.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

KICK_S, CRUISE_S, RATE = 1.0, 3.0, 10.0
HALF_TRACK = 0.267


def main():
    if len(sys.argv) != 4 or sys.argv[1] not in ('linear', 'turn'):
        print(__doc__)
        return
    mode, kick, cruise = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    if not (0.0 <= kick <= 0.1 and 0.0 <= cruise <= 0.1):
        print('pedals must be between 0.0 and 0.1')
        return
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # keeps ROS up on Ctrl+C so the stop is sent
    n = Node('kick_test')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    odom = []
    n.create_subscription(Odometry, '/odom', lambda m: odom.append(
        (time.monotonic(), m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)

    def send(p):
        t = Twist()
        if mode == 'turn':
            t.angular.z = p
        else:
            t.linear.x = p
        pub.publish(t)

    end = time.monotonic() + 10.0
    while time.monotonic() < end and not (pub.get_subscription_count() and odom):
        rclpy.spin_once(n, timeout_sec=0.1)
    if not pub.get_subscription_count() or not odom:
        print('PROBLEM: no cmdv_mapper listening on /cmd_vel or no /odom -> is the bringup running?')
        return

    marks = {}
    try:
        for name, pedal, secs in (('kick', kick, KICK_S), ('cruise', cruise, CRUISE_S)):
            marks[name] = time.monotonic()
            stop_at = marks[name] + secs
            nxt = 0.0
            while time.monotonic() < stop_at:
                if time.monotonic() >= nxt:
                    send(pedal)
                    nxt = time.monotonic() + 1.0 / RATE
                rclpy.spin_once(n, timeout_sec=0.01)
        marks['end'] = time.monotonic()
    except KeyboardInterrupt:
        print('stopped by user')
    finally:
        for _ in range(3):
            send(0.0)
            time.sleep(0.05)
        pub.wait_for_all_acked(Duration(seconds=0.5))
    if 'end' not in marks:
        n.destroy_node()
        rclpy.shutdown()
        return

    idx = 2 if mode == 'turn' else 1
    unit = 'rad/s' if mode == 'turn' else 'm/s'

    def mean(t0, t1):
        vals = [o[idx] for o in odom if t0 <= o[0] <= t1]
        return sum(vals) / len(vals) if vals else 0.0

    v_kick = mean(marks['cruise'] - 0.5, marks['cruise'])
    v_cruise = mean(marks['end'] - 2.0, marks['end'])
    print(f'{mode}: kick pedal {kick:.3f} -> {v_kick:+.3f} {unit} (end of the 1 s kick)')
    print(f'{mode}: cruise pedal {cruise:.3f} -> {v_cruise:+.3f} {unit} (last 2 s of the cruise)')
    if mode == 'turn':
        print(f'      = each wheel about {abs(v_cruise) * HALF_TRACK:.3f} m/s')
    moving = abs(v_cruise) > (0.05 if mode == 'turn' else 0.02)
    print('RESULT: kept moving at the cruise pedal' if moving else 'RESULT: STOPPED at the cruise pedal')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
