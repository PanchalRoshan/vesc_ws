#!/usr/bin/env python3
"""U-turn style test (robot ON THE FLOOR, Nav2 NOT running) - 2026-11-29.

  python3 uturn_test.py spin03       # turn on the spot 0.3 rad/s (today's Nav2 setting)
  python3 uturn_test.py spin04       # turn on the spot 0.4 rad/s
  python3 uturn_test.py spin05       # turn on the spot 0.5 rad/s
  python3 uturn_test.py pivot        # turn around the stopped left wheel (right wheel 0.2 m/s)
  python3 uturn_test.py curve_fast   # curved U-turn, radius 0.5 m, 0.2 m/s
  python3 uturn_test.py curve_slow   # curved U-turn, radius 0.5 m, 0.1 m/s (like Nav2 on 28 Nov)
  python3 uturn_test.py curve R V DEG # any curve: radius R [m], speed V [m/s], turn DEG [deg], e.g. curve 1.0 0.15 90

All turn LEFT about 180 deg (stops when /odom says 175 deg, or at the time limit).
Start: every wheel that has to move gets the kick (pedal 0.05) until /odom sees motion (max 0.8 s),
then the calibrated pedal for its speed (same maths as twist_to_duty).  LISTEN to the wheels.
Needs the bringup running.  Nav2 / twist_to_duty must NOT run.  Do not hold the joystick deadman.
Space: spins need ~1.3 m circle free; curves move ~1 m to the LEFT and ~0.6 m forward.
Sends a stop at the end and on Ctrl+C.  Log: ~/vesc_ws/direction_test/uturn_logs/<style>_<time>.csv
"""
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions
from vesc_msgs.msg import VescStateStamped

from sabby_nav.duty_model import DutyModel, speed_to_duty

HALF = 0.267                       # half track [m]
M = DutyModel(speed_per_duty=6.5, deadband=0.0138, min_speed=0.01)
KICK, KICK_MAX_S, RATE = 0.05, 0.8, 20.0
STYLES = {   # name: (left wheel speed, right wheel speed) [m/s]; turning left = right wheel faster
    'spin03': (-0.3 * HALF, 0.3 * HALF),
    'spin04': (-0.4 * HALF, 0.4 * HALF),
    'spin05': (-0.5 * HALF, 0.5 * HALF),
    'pivot': (0.0, 0.20),
    'curve_fast': (0.20 * (1 - HALF / 0.5), 0.20 * (1 + HALF / 0.5)),
    'curve_slow': (0.10 * (1 - HALF / 0.5), 0.10 * (1 + HALF / 0.5)),
}


def main():
    target_deg = 175.0
    if len(sys.argv) == 5 and sys.argv[1] == 'curve':
        R, V, target_deg = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]) - 5.0
        if not (0.3 <= R <= 3.0 and 0.05 <= V <= 0.25 and 10 <= target_deg <= 180):
            print('curve: radius 0.3-3.0 m, speed 0.05-0.25 m/s, angle 15-185 deg'); return
        style = f'curve_R{R:.1f}_V{V:.2f}'; vl, vr = V * (1 - HALF / R), V * (1 + HALF / R)
    elif len(sys.argv) == 2 and sys.argv[1] in STYLES:
        style = sys.argv[1]; vl, vr = STYLES[style]
    else:
        print(__doc__)
        return
    w = (vr - vl) / (2 * HALF)
    t_limit = math.radians(target_deg + 5.0) / w + 4.0
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = rclpy.create_node('uturn_test')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    st = {'yaw': None, 'v': 0.0, 'w': 0.0}
    core = {'left': [], 'right': []}

    def on_odom(m):
        q = m.pose.pose.orientation
        st['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['v'], st['w'] = m.twist.twist.linear.x, m.twist.twist.angular.z

    n.create_subscription(Odometry, '/odom', on_odom, 10)
    for side in ('left', 'right'):
        n.create_subscription(VescStateStamped, f'/sensors/core_{side}',
                              lambda m, s=side: core[s].append((time.monotonic(), m.state.speed, m.state.current_motor)), 10)

    def send(pl, pr):
        t = Twist()
        t.linear.x, t.angular.z = (pl + pr) / 2.0, (pr - pl) / 2.0     # cmdv_mapper: left = lin - ang, right = lin + ang
        pub.publish(t)

    cruise_l, cruise_r = speed_to_duty(vl, M), speed_to_duty(vr, M)
    kick_l = math.copysign(KICK, vl) if vl != 0 else 0.0
    kick_r = math.copysign(KICK, vr) if vr != 0 else 0.0
    print(f'{style}: wheels L {vl:+.3f} R {vr:+.3f} m/s (turn {w:.2f} rad/s) -> pedal L {cruise_l:+.4f} R {cruise_r:+.4f} '
          f'(after cmdv_mapper trim about L {cruise_l * 0.95:+.4f} R {cruise_r * 1.05:+.4f})')
    log = []
    try:
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not (pub.get_subscription_count() and st['yaw'] is not None):
            rclpy.spin_once(n, timeout_sec=0.1)
        if not pub.get_subscription_count() or st['yaw'] is None:
            print('PROBLEM: no cmdv_mapper on /cmd_vel or no /odom -> is the bringup running?')
            return
        yaw0, prev, turned = st['yaw'], st['yaw'], 0.0
        t0 = nxt = time.monotonic(); moved_at = None; phase = 'kick'
        while True:
            rclpy.spin_once(n, timeout_sec=0.005)
            now = time.monotonic(); t = now - t0
            d = (st['yaw'] - prev + math.pi) % (2 * math.pi) - math.pi; prev = st['yaw']; turned += d
            moving = abs(st['w']) * HALF >= 0.03 or abs(st['v']) >= 0.03
            if phase == 'kick' and (moving or t > KICK_MAX_S):
                phase = 'cruise'; moved_at = t if moving else None
            pl, pr = (kick_l, kick_r) if phase == 'kick' else (cruise_l, cruise_r)
            if turned >= math.radians(target_deg) or t > t_limit:
                break
            if now >= nxt:
                send(pl, pr); nxt = now + 1.0 / RATE
                log.append((t, pl, pr, math.degrees(turned), st['v'], st['w']))
    except KeyboardInterrupt:
        print('stopped by user')
    finally:
        for _ in range(6):
            send(0.0, 0.0); time.sleep(0.05)
    dur = log[-1][0] if log else 0.0
    print(f'  odom: turned {log[-1][3] if log else 0:.0f} deg in {dur:.1f} s; wheels started after '
          + (f'{moved_at:.2f} s' if moved_at is not None else 'NOT detected within the kick'))
    t_start = time.monotonic() - dur - 0.3
    for side, ped in (('left', cruise_l), ('right', cruise_r)):
        rows = [r for r in core[side] if r[0] >= t_start + 1.0]          # after the kick
        if not rows:
            continue
        erpm = [abs(r[1]) for r in rows]; cur = [abs(r[2]) for r in rows]
        mean = sum(erpm) / len(erpm); sd = (sum((e - mean) ** 2 for e in erpm) / len(erpm)) ** 0.5
        stall = sum(1 for e in erpm if e < 60) / len(erpm) * 100
        print(f'  {side:5s} pedal {ped:+.4f}: speed {mean:5.0f} rpm (wobble +-{sd:4.0f}), stalled {stall:4.0f} % of the time, '
              f'current avg {sum(cur) / len(cur):4.1f} A max {max(cur):4.1f} A' + ('   (not driven)' if ped == 0 else ''))
    os.makedirs(os.path.expanduser('~/vesc_ws/direction_test/uturn_logs'), exist_ok=True)
    fn = os.path.expanduser(f'~/vesc_ws/direction_test/uturn_logs/{style}_{time.strftime("%H%M%S")}.csv')
    with open(fn, 'w') as f:
        f.write('t,pedal_l,pedal_r,turned_deg,odom_v,odom_w\n')
        for r in log:
            f.write(','.join(f'{x:.4f}' for x in r) + '\n')
        for side in ('left', 'right'):
            for r in core[side]:
                f.write(f'#core_{side},{r[0]:.3f},{r[1]:.0f},{r[2]:.2f}\n')
    print(f'  log: {fn}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
