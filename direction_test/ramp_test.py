#!/usr/bin/env python3
"""Gentle-ramp start test (robot ON THE FLOOR) - a preview of the planned start kick.

  python3 ramp_test.py linear 0.0     # JUMP: pedal straight to 0.05
  python3 ramp_test.py linear 0.3     # RAMP: pedal climbs 0 -> 0.05 over 0.3 s
  python3 ramp_test.py turn   0.3     # the same while turning on the spot (left)
  python3 ramp_test.py back   0.3     # the same driving BACKWARDS (added 2026-11-28; check the space behind!)

Start: the pedal rises to 0.05 over RAMP seconds and stays there until /odom sees the
wheels turning (at most 1.5 s).  Then, like the planned kick, it drops to the normal
pedal for 0.1 m/s (0.027) or 0.3 rad/s (0.025) for 2 s and stops.
LISTEN to the gears during the start.
Needs the bringup running.  twist_to_duty must NOT run.  Do not hold the joystick deadman.
Sends a stop at the end and on Ctrl+C.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions

KICK = 0.05
CRUISE = {'linear': 0.027, 'turn': 0.025, 'back': 0.027}   # calibrated pedal for 0.1 m/s / 0.3 rad/s
START_MAX_S, CRUISE_S, RATE = 1.5, 2.0, 20.0
HALF_TRACK = 0.267
MOVING = 0.03          # [m/s] wheel speed that counts as "turning" (same as kick_speed)


def run(n, mode, ramp, pub, odom, send):
    """Drive the start + cruise.  Returns (moved_at, pedal_then, t0, t_cruise) or None."""
    t0 = nxt = time.monotonic()
    moved_at = moved_pedal = t_cruise = None
    while True:
        now = time.monotonic()
        if t_cruise is None:                                  # starting
            t = now - t0
            pedal = KICK if ramp == 0.0 else min(KICK, KICK * t / ramp)
            latest = [w for (ts, w) in odom if ts > t0]
            if latest and latest[-1] >= MOVING:
                moved_at, moved_pedal, t_cruise = t, pedal, now
                pedal = CRUISE[mode]
            elif t > START_MAX_S:
                return None
        else:                                                 # cruising
            pedal = CRUISE[mode]
            if now - t_cruise > CRUISE_S:
                return moved_at, moved_pedal, t0, t_cruise
        if now >= nxt:
            send(pedal)
            nxt = now + 1.0 / RATE
        rclpy.spin_once(n, timeout_sec=0.005)


def report(mode, ramp, odom, result):
    if result is None:
        print(f'{mode}, ramp {ramp:.1f} s: RESULT: did NOT start within {START_MAX_S} s')
        return
    moved_at, moved_pedal, t0, t_cruise = result
    unit = 'rad/s' if mode == 'turn' else 'm/s'
    scale = 1.0 / HALF_TRACK if mode == 'turn' else 1.0
    start = t0 + moved_at
    peak = max([w for (ts, w) in odom if start <= ts <= start + 1.0] or [0.0])
    cruise = [w for (ts, w) in odom if ts >= t_cruise + CRUISE_S - 1.0]
    mean = sum(cruise) / len(cruise) if cruise else 0.0
    kind = 'JUMP to 0.050' if ramp == 0.0 else f'RAMP to 0.050 over {ramp:.1f} s'
    print(f'{mode}, {kind}:')
    print(f'  odom saw the wheels turning after {moved_at:.2f} s '
          f'(pedal was {moved_pedal:.3f} by then)')
    print(f'  fastest just after the start: {peak * scale:.3f} {unit}')
    print(f'  then pedal {CRUISE[mode]:.3f} -> {mean * scale:.3f} {unit} (last 1 s)'
          + ('   <- STOPPED' if mean < MOVING else ''))


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ('linear', 'turn', 'back'):
        print(__doc__)
        return
    mode, ramp = sys.argv[1], float(sys.argv[2])
    if not 0.0 <= ramp <= 1.0:
        print('ramp must be between 0.0 and 1.0 seconds')
        return
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # keeps ROS up on Ctrl+C
    n = rclpy.create_node('ramp_test')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    odom = []   # (time, wheel speed [m/s])

    def on_odom(m):
        if mode == 'turn':
            w = abs(m.twist.twist.angular.z) * HALF_TRACK
        else:
            w = abs(m.twist.twist.linear.x)
        odom.append((time.monotonic(), w))

    n.create_subscription(Odometry, '/odom', on_odom, 10)

    def send(p):
        t = Twist()
        if mode == 'turn':
            t.angular.z = p
        elif mode == 'back':
            t.linear.x = -p
        else:
            t.linear.x = p
        pub.publish(t)

    try:
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not (pub.get_subscription_count() and odom):
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('stopped by user (nothing was sent)')
    else:
        if not pub.get_subscription_count() or not odom:
            print('PROBLEM: no cmdv_mapper listening on /cmd_vel or no /odom '
                  '-> is the bringup running?')
        else:
            result, finished = None, False
            try:
                result = run(n, mode, ramp, pub, odom, send)
                finished = True
            except KeyboardInterrupt:
                print('stopped by user')
            finally:
                for _ in range(3):
                    send(0.0)
                    time.sleep(0.05)
                pub.wait_for_all_acked(Duration(seconds=0.5))
            if finished:
                report(mode, ramp, odom, result)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
