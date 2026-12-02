#!/usr/bin/env python3
"""Nav2-like U-turn test through the REAL twist_to_duty (robot ON THE FLOOR, Nav2 NOT running) - 2026-11-29.

  python3 uturn_ramp_test.py V W DEG [ACC_W]    e.g.  python3 uturn_ramp_test.py 0.18 0.30 180
                                                     python3 uturn_ramp_test.py 0.18 0.30 180 0.25

V = forward speed [m/s], W = turn rate [rad/s] (+ = LEFT, - = RIGHT), DEG = how far to turn [deg],
ACC_W = how fast the turn rate builds up [rad/s^2] (optional, default 0.5 = Nav2 now).
Sends m/s + rad/s on /cmd_vel_phys (what the collision monitor sends during a Nav2 drive) and speeds up
like Nav2's velocity smoother (0.3 m/s^2 and 0.5 rad/s^2, each on its own, 20 Hz; nav2_params.yaml
velocity_smoother).  twist_to_duty does the real kick + pedal maths, cmdv_mapper the 0.95/1.05 trim.
Stops (braking like the smoother: 0.5 m/s^2, 0.8 rad/s^2) when /odom says DEG-5 deg, or at the time limit.
Needs: the bringup AND  ros2 launch sabby_nav twist_to_duty.launch.py .  Nav2 must NOT run.
Do not hold the joystick deadman.  Ctrl+C = immediate stop.
Log: ~/vesc_ws/direction_test/uturn_logs/ramp_V<V>_W<W>[_A<ACC_W>]_<time>.csv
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

HALF = 0.267                                   # half track [m] (twist_to_duty track 0.534)
RATE = 20.0                                    # velocity_smoother smoothing_frequency
ACC_V, ACC_W_NAV2, DEC_V, DEC_W = 0.30, 0.50, 0.50, 0.80   # velocity_smoother max_accel / max_decel (ACC_W: 4th argument)
K = {'left': 2 * math.pi * 0.13853 / 60 / 38.446,     # ERPM -> m/s (odometry node: /4 poles, /9.6115 gear,
     'right': 2 * math.pi * 0.14848 / 60 / 38.446}    #  wheel radii L 0.13853 / R 0.14848)
TRIM = {'left': 0.95, 'right': 1.05}           # cmdv_mapper
KICK = 0.05                                    # twist_to_duty kick_duty
M = DutyModel(speed_per_duty=6.5, deadband=0.0138, min_speed=0.01)   # twist_to_duty.yaml


def step(cur, target, up, down, dt):
    """One velocity_smoother step: move cur towards target, faster limit when slowing down."""
    lim = (up if abs(target) > abs(cur) else down) * dt
    return cur + max(-lim, min(lim, target - cur))


def main():
    if len(sys.argv) not in (4, 5):
        print(__doc__); return
    V, W, DEG = map(float, sys.argv[1:4])
    ACC_W = float(sys.argv[4]) if len(sys.argv) == 5 else ACC_W_NAV2
    if not (0.05 <= V <= 0.22 and 0.05 <= abs(W) <= 0.40 and 15 <= DEG <= 185 and 0.05 <= ACC_W <= 1.0):
        print('V 0.05-0.22 m/s, W 0.05-0.40 rad/s (minus = right), DEG 15-185, ACC_W 0.05-1.0'); return
    SGN = 1.0 if W > 0 else -1.0                 # +1 turning left, -1 turning right
    target_deg = DEG - 5.0
    vl_c, vr_c = V - W * HALF, V + W * HALF
    t_ramp = max(V / ACC_V, abs(W) / ACC_W)
    t_limit = t_ramp + math.radians(DEG) / (0.6 * abs(W)) + 3.0      # allows the robot to turn 40 % slower than asked
    style = f'ramp_V{V:.2f}_W{W:.2f}' + (f'_A{ACC_W:.2f}' if ACC_W != ACC_W_NAV2 else '')
    print(f'{style}: target v {V:.2f} m/s, w {W:+.2f} rad/s ({"LEFT" if SGN > 0 else "RIGHT"}, turn ramp {ACC_W:.2f} rad/s^2, asked radius {V / abs(W):.2f} m) -> wheels L {vl_c:+.3f} R {vr_c:+.3f} m/s; '
          f'ramp {t_ramp:.1f} s; time limit {t_limit:.0f} s')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = rclpy.create_node('uturn_ramp_test')
    pub = n.create_publisher(Twist, '/cmd_vel_phys', 10)
    st = {'yaw': None, 'v': 0.0, 'w': 0.0}
    core = {'left': [], 'right': []}
    pedal = []

    def on_odom(m):
        q = m.pose.pose.orientation
        st['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['v'], st['w'] = m.twist.twist.linear.x, m.twist.twist.angular.z

    def on_duty(m):                            # twist_to_duty output (before the cmdv_mapper trim)
        pedal.append((time.monotonic(), m.linear.x - m.angular.z, m.linear.x + m.angular.z))

    n.create_subscription(Odometry, '/odom', on_odom, 10)
    n.create_subscription(Twist, '/cmd_vel', on_duty, 10)
    for side in ('left', 'right'):
        n.create_subscription(VescStateStamped, f'/sensors/core_{side}',
                              lambda m, s=side: core[s].append((time.monotonic(), m.state.speed, m.state.current_motor)), 10)

    def send(v, w):
        t = Twist(); t.linear.x, t.angular.z = v, w; pub.publish(t)

    log = []; t0 = None; moved = 0.0
    try:
        end = time.monotonic() + 10.0
        while time.monotonic() < end and not (pub.get_subscription_count() and st['yaw'] is not None):
            rclpy.spin_once(n, timeout_sec=0.1)
        for _ in range(10):
            rclpy.spin_once(n, timeout_sec=0.05)
        if not pub.get_subscription_count():
            print('PROBLEM: nobody listens on /cmd_vel_phys -> start:  ros2 launch sabby_nav twist_to_duty.launch.py'); return
        if st['yaw'] is None:
            print('PROBLEM: no /odom -> is the bringup running?'); return
        if n.count_publishers('/cmd_vel_phys') > 1:
            print('PROBLEM: something else publishes /cmd_vel_phys (Nav2 / collision monitor / teleop?) -> stop it first'); return
        if not n.count_publishers('/cmd_vel'):
            print('PROBLEM: twist_to_duty does not publish /cmd_vel'); return
        if not core['left'] or not core['right']:
            print('WARNING: no /sensors/core_left|right yet -> no wheel report at the end')
        prev, turned = st['yaw'], 0.0
        cv = cw = 0.0; phase = 'drive'
        t0 = nxt = time.monotonic(); dt = 1.0 / RATE
        while True:
            rclpy.spin_once(n, timeout_sec=0.005)
            now = time.monotonic(); t = now - t0
            d = (st['yaw'] - prev + math.pi) % (2 * math.pi) - math.pi; prev = st['yaw']; turned += d
            if phase == 'drive' and (SGN * turned >= math.radians(target_deg) or t > t_limit):
                phase = 'brake'; moved = t
            if now >= nxt:
                tv, tw = (V, W) if phase == 'drive' else (0.0, 0.0)
                cv, cw = step(cv, tv, ACC_V, DEC_V, dt), step(cw, tw, ACC_W, DEC_W, dt)
                send(cv, cw); nxt += dt
                log.append((t, cv, cw, math.degrees(turned), st['v'], st['w']))
                if phase == 'brake' and cv == 0.0 and cw == 0.0:
                    break
    except KeyboardInterrupt:
        print('stopped by user')
    finally:
        for _ in range(6):
            send(0.0, 0.0); time.sleep(0.05)
    if t0 is None or not log:
        n.destroy_node(); rclpy.shutdown(); return
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.02)

    L = log; dur = L[-1][0]
    print(f'  odom: turned {SGN * L[-1][3]:.0f} deg {"left" if SGN > 0 else "right"} in {dur:.1f} s' + ('  (TIME LIMIT reached)' if moved and moved > t_limit else ''))
    cruise = [r for r in L if abs(r[1] - V) < 1e-6 and abs(r[2] - W) < 1e-6 and r[0] > t_ramp + 1.0 and (not moved or r[0] < moved)]
    if cruise:
        ov = sorted(r[4] for r in cruise)[len(cruise) // 2]; ow = SGN * sorted(r[5] for r in cruise)[len(cruise) // 2]
        print(f'  odom at full command: v {ov:.3f} m/s, w {ow:.3f} rad/s (asked {abs(W):.2f}) -> REAL radius {ov / ow if ow > 0.01 else float("inf"):.2f} m (asked {V / abs(W):.2f})')

    for side, vc in (('left', vl_c), ('right', vr_c)):
        P = [(tt - t0, l if side == 'left' else r) for tt, l, r in pedal if tt >= t0]
        C = [(tt - t0, abs(e) * K[side], abs(c)) for tt, e, c in core[side] if tt >= t0]
        if not C:
            print(f'  {side}: no wheel data'); continue
        seg = []                                # stretches of kick messages: pedal 0.05 where the ramp alone gives another pedal
        sgn = -1.0 if side == 'left' else 1.0
        for i, (tt, p) in enumerate(P):
            cmd = [r for r in L if r[0] <= tt + 0.01]
            plain = speed_to_duty(cmd[-1][1] + sgn * cmd[-1][2] * HALF, M) if cmd else 0.0
            if abs(abs(p) - KICK) < 1e-4 and abs(abs(plain) - KICK) > 0.002:
                if seg and seg[-1][2] == i - 1:
                    seg[-1][1], seg[-1][2] = tt, i
                else:
                    seg.append([tt, tt, i])
        kick_s = ('kicked ' + ', '.join(f'{a:.2f}-{b:.2f} s' for a, b, _ in seg)) if seg else 'no kick'
        st_ = [c for c in C if c[0] < t_ramp + 1.0]
        print(f'  {side:5s} START (0-{t_ramp + 1.0:.1f} s): {kick_s} | current max {max(c[2] for c in st_):4.1f} A | speed reading max {max(c[1] for c in st_):.3f} m/s')
        cr = [c for c in C if c[0] > t_ramp + 1.0 and (not moved or c[0] < moved)]
        pc = [p for tt, p in P if tt > t_ramp + 1.0 and (not moved or tt < moved)]
        if cr:
            sp = [c[1] for c in cr]; m = sum(sp) / len(sp); sd = (sum((x - m) ** 2 for x in sp) / len(sp)) ** 0.5
            ped = sorted(pc)[len(pc) // 2] if pc else 0.0
            print(f'  {side:5s} TURN: asked {vc:.3f} m/s, pedal {ped:+.4f} (after trim {ped * TRIM[side]:+.4f}) -> real {sorted(sp)[len(sp) // 2]:.3f} m/s '
                  f'(wobble +-{sd:.3f}), stalled {sum(1 for x in sp if x < 0.023) / len(sp) * 100:.0f} %, current avg {sum(c[2] for c in cr) / len(cr):.1f} A max {max(c[2] for c in cr):.1f} A')
        bursts = []
        for b in range(int(dur * 10)):
            w_ = [c for c in C if b * 0.1 <= c[0] < b * 0.1 + 0.1]
            if w_ and sum(c[1] for c in w_) / len(w_) > abs(vc) + 0.12 and sum(c[2] for c in w_) / len(w_) > 10.0:
                bursts.append(b * 0.1)
        print(f'  {side:5s} slip bursts (speed reading >0.12 m/s above asked AND >10 A): ' + (', '.join(f'{b:.1f}s' for b in bursts) if bursts else 'none'))

    os.makedirs(os.path.expanduser('~/vesc_ws/direction_test/uturn_logs'), exist_ok=True)
    fn = os.path.expanduser(f'~/vesc_ws/direction_test/uturn_logs/{style}_{time.strftime("%H%M%S")}.csv')
    with open(fn, 'w') as f:
        f.write('t,v_cmd,w_cmd,turned_deg,odom_v,odom_w\n')
        for r in log:
            f.write(','.join(f'{x:.4f}' for x in r) + '\n')
        for tt, l, r in pedal:
            f.write(f'#pedal,{tt - t0:.3f},{l:.4f},{r:.4f}\n')
        for side in ('left', 'right'):
            for r in core[side]:
                f.write(f'#core_{side},{r[0] - t0:.3f},{r[1]:.0f},{r[2]:.2f}\n')
    print(f'  log: {fn}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
