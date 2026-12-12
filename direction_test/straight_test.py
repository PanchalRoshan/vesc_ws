#!/usr/bin/env python3
"""Straight RADAR speed test through the REAL twist_to_duty (robot ON THE FLOOR, Nav2 NOT running) - 2026-12-12.

  python3 straight_test.py V DIST      e.g.  python3 straight_test.py 0.30 12

V = forward speed [m/s] (0.10-0.40), DIST = how far [m] by /odom (2-16).
Speeds up like Nav2's velocity smoother (0.3 m/s^2), holds the /odom heading it started with (small steering,
at most 0.10 rad/s), brakes at 0.5 m/s^2 when /odom says DIST - or earlier:
  SAFETY STOP: >= 30 /scan points within 1.2 m ahead and +-0.40 m sideways (Nav2's STOP zone is 0.95 m long),
               or no /scan for 1 s (camera not working = no safety).
The Nav2 collision monitor is NOT running in this test -> keep the corridor clear.  Ctrl+C = immediate stop.
Needs: the bringup AND  ros2 launch sabby_nav twist_to_duty.launch.py .  Nav2 must NOT run.
Do not hold the joystick deadman.
At the end: wheel speed (/odom), radar speed (/radar/ego_velocity) and radar/wheel ratio over the steady part.
Log: ~/vesc_ws/direction_test/uturn_logs/straight_V<V>_<time>.csv
"""
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

RATE = 20.0                                    # velocity_smoother smoothing_frequency
ACC_V, DEC_V = 0.30, 0.50                      # velocity_smoother max_accel / max_decel (x)
K_HEAD, W_MAX = 1.0, 0.10                      # heading hold: rad/s per rad of heading error, limit
STOP_X, STOP_Y, STOP_N = 1.2, 0.40, 30         # safety zone ahead of the camera [m], [m], points
K = {'left': 2 * math.pi * 0.13853 / 60 / 38.446,     # ERPM -> m/s (odometry node: /4 poles, /9.6115 gear,
     'right': 2 * math.pi * 0.14848 / 60 / 38.446}    #  wheel radii L 0.13853 / R 0.14848)


def med(x):
    x = sorted(x)
    return x[len(x) // 2] if x else float('nan')


def main():
    if len(sys.argv) != 3:
        print(__doc__); return
    V, DIST = map(float, sys.argv[1:3])
    if not (0.10 <= V <= 0.40 and 2.0 <= DIST <= 16.0):
        print('V 0.10-0.40 m/s, DIST 2-16 m'); return
    print(f'straight V {V:.2f} m/s for {DIST:.1f} m: ramp {V / ACC_V:.1f} s, then ~{DIST / V:.0f} s at full speed. Ctrl+C = stop.')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = rclpy.create_node('straight_test')
    pub = n.create_publisher(Twist, '/cmd_vel_phys', 10)
    st = {'x': None, 'y': 0.0, 'yaw': 0.0, 'v': 0.0, 'radar': [], 'scan_t': None, 'block': 0}
    core = {'left': [], 'right': []}

    def on_odom(m):
        q = m.pose.pose.orientation
        st['x'], st['y'] = m.pose.pose.position.x, m.pose.pose.position.y
        st['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['v'] = m.twist.twist.linear.x

    def on_scan(m):
        c = 0
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min <= r <= m.range_max:
                a = m.angle_min + i * m.angle_increment
                x, y = r * math.cos(a), r * math.sin(a)
                c += (0.05 < x < STOP_X and abs(y) < STOP_Y)
        st['block'], st['scan_t'] = c, time.monotonic()

    n.create_subscription(Odometry, '/odom', on_odom, 10)
    n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    n.create_subscription(Float64, '/radar/ego_velocity', lambda m: st['radar'].append((time.monotonic(), m.data)), 10)
    for side in ('left', 'right'):
        n.create_subscription(VescStateStamped, f'/sensors/core_{side}',
                              lambda m, s=side: core[s].append((time.monotonic(), m.state.speed, m.state.current_motor)), 10)

    def send(v, w):
        t = Twist(); t.linear.x, t.angular.z = v, w; pub.publish(t)

    log = []; t0 = None; why = 'distance reached'; t_brake = None
    try:
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not (pub.get_subscription_count() and st['x'] is not None and st['scan_t']):
            rclpy.spin_once(n, timeout_sec=0.1)
        for _ in range(10):
            rclpy.spin_once(n, timeout_sec=0.05)
        if not pub.get_subscription_count():
            print('PROBLEM: nobody listens on /cmd_vel_phys -> start:  ros2 launch sabby_nav twist_to_duty.launch.py'); return
        if st['x'] is None:
            print('PROBLEM: no /odom -> is the bringup running?'); return
        if not st['scan_t']:
            print('PROBLEM: no /scan -> camera not running = no safety stop. Not driving.'); return
        if n.count_publishers('/cmd_vel_phys') > 1:
            print('PROBLEM: something else publishes /cmd_vel_phys (Nav2 / collision monitor / teleop?) -> stop it first'); return
        if st['block'] >= STOP_N:
            print(f'PROBLEM: something is in front ({st["block"]} scan points within {STOP_X} m) -> clear the way first'); return
        if not st['radar']:
            print('WARNING: no /radar/ego_velocity yet (radar / slip_estimator running?) -> no radar result at the end')
        x0, y0, yaw0 = st['x'], st['y'], st['yaw']
        cv = 0.0; phase = 'drive'
        t0 = nxt = time.monotonic(); dt = 1.0 / RATE
        while True:
            rclpy.spin_once(n, timeout_sec=0.005)
            now = time.monotonic(); t = now - t0
            dist = math.hypot(st['x'] - x0, st['y'] - y0)
            if phase == 'drive':
                if dist >= DIST - cv * cv / (2 * DEC_V):
                    phase = 'brake'
                elif st['block'] >= STOP_N:
                    phase, why = 'brake', f'SAFETY STOP: {st["block"]} scan points within {STOP_X} m ahead'
                elif now - st['scan_t'] > 1.0:
                    phase, why = 'brake', 'SAFETY STOP: no /scan for 1 s'
                if phase == 'brake':
                    t_brake = t
            if now >= nxt:
                tv = V if phase == 'drive' else 0.0
                lim = (ACC_V if tv > cv else DEC_V) * dt
                cv += max(-lim, min(lim, tv - cv))
                err = (st['yaw'] - yaw0 + math.pi) % (2 * math.pi) - math.pi
                cw = max(-W_MAX, min(W_MAX, -K_HEAD * err)) if cv > 0.02 else 0.0
                send(cv, cw); nxt += dt
                rv = st['radar'][-1][1] if st['radar'] and now - st['radar'][-1][0] < 0.5 else float('nan')
                log.append((t, cv, cw, st['v'], rv, dist, math.degrees(err)))
                if phase == 'brake' and cv == 0.0:
                    break
    except KeyboardInterrupt:
        why = 'stopped by user (Ctrl+C)'
    finally:
        for _ in range(6):
            send(0.0, 0.0); time.sleep(0.05)
    if t0 is None or not log:
        n.destroy_node(); rclpy.shutdown(); return
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.02)
    print(f'  end: {why} | driven {log[-1][5]:.2f} m (odom) in {log[-1][0]:.1f} s | heading error max {max(abs(r[6]) for r in log):.1f} deg')
    t_ss = V / ACC_V + 1.0                     # steady part: 1 s after the ramp until braking
    t_end = t_brake if t_brake else log[-1][0]
    ss = [r for r in log if t_ss <= r[0] <= t_end]
    if len(ss) < 20:
        print('  steady part too short (< 1 s) for a radar result')
    else:
        ov = med([r[3] for r in ss])
        rv = [abs(r[4]) for r in ss if math.isfinite(r[4])]
        print(f'  STEADY {t_ss:.1f}-{t_end:.1f} s: asked {V:.3f} m/s | wheels (odom) {ov:.3f} m/s', end='')
        if rv:
            rm = med(rv)
            print(f' | radar {rm:.3f} m/s ({len(rv)} of {len(ss)} samples) | RADAR / WHEELS = {rm / ov:.3f}  (12-11 at 0.2 m/s: 0.734)')
        else:
            print(' | radar: NO DATA')
        for side in ('left', 'right'):
            C = [(tt - t0, abs(e) * K[side], abs(c)) for tt, e, c in core[side] if t0 + t_ss <= tt <= t0 + t_end]
            if C:
                print(f'  {side:5s} wheel {med([c[1] for c in C]):.3f} m/s, current avg {sum(c[2] for c in C) / len(C):.1f} A max {max(c[2] for c in C):.1f} A')
    os.makedirs(os.path.expanduser('~/vesc_ws/direction_test/uturn_logs'), exist_ok=True)
    fn = os.path.expanduser(f'~/vesc_ws/direction_test/uturn_logs/straight_V{V:.2f}_{time.strftime("%H%M%S")}.csv')
    with open(fn, 'w') as f:
        f.write('t,v_cmd,w_cmd,odom_v,radar_v,dist,heading_err_deg\n')
        for r in log:
            f.write(','.join(f'{x:.4f}' for x in r) + '\n')
    print(f'  log: {fn}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
