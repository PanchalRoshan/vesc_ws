#!/usr/bin/env python3
"""Sabby Robby direction test -- run it with both drive wheels LIFTED off the ground.

Needs terminal A (bringup) and terminal B (twist_to_duty) running.
Sends each test command to /cmd_vel_phys (through twist_to_duty, so its 0.5 s guard
also stops the wheels if this script dies), records the motor speeds and /odom, asks
what you saw, and prints a results table (also saved to results.txt next to this file).
Ctrl+C at any time stops the wheels.
"""
import datetime
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from vesc_msgs.msg import VescStateStamped

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS_FILE = os.path.join(HERE, 'results.txt')
HALF_TRACK = 0.267      # m, half of track 0.534 (twist_to_duty.yaml)
ERPM_ZERO = 50.0        # |motor speed| below this counts as "not turning"
SPIN_UP = 1.5           # s of driving before recording starts
RECORD = 2.5            # s recorded per test

# name, linear.x, angular.z, expected left wheel, right wheel, odom forward, odom turn, what to watch
TESTS = [
    ('1 left only', 0.05, -0.187, 'f', 's', None, None, 'only the LEFT wheel should turn, forward'),
    ('2 right only', 0.05, 0.187, 's', 'f', None, None, 'only the RIGHT wheel should turn, forward'),
    ('3 forward', 0.10, 0.0, 'f', 'f', '+', '0', 'BOTH wheels should turn forward'),
    ('4 turn left', 0.0, 0.4, 'b', 'f', '0', '+', 'LEFT wheel backward, RIGHT wheel forward'),
    ('5 backward', -0.10, 0.0, 'b', 'b', '-', '0', 'BOTH wheels should turn backward'),
]
WORD = {'f': 'forward', 'b': 'backward', 's': 'still'}


class DirectionTest(Node):
    def __init__(self):
        super().__init__('direction_test')
        self.pub = self.create_publisher(Twist, '/cmd_vel_phys', 10)
        self.create_subscription(VescStateStamped, '/sensors/core_left',
                                 lambda m: self._store('left', m.state.speed), 10)
        self.create_subscription(VescStateStamped, '/sensors/core_right',
                                 lambda m: self._store('right', m.state.speed), 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.count = {'left': 0, 'right': 0, 'odom': 0}
        self.rec = None

    def _store(self, key, value):
        self.count[key] += 1
        if self.rec is not None:
            self.rec[key].append(value)

    def _on_odom(self, m):
        self.count['odom'] += 1
        if self.rec is not None:
            self.rec['fwd'].append(m.twist.twist.linear.x)
            self.rec['turn'].append(m.twist.twist.angular.z)

    def send(self, x, z):
        t = Twist()
        t.linear.x = float(x)
        t.angular.z = float(z)
        self.pub.publish(t)

    def run_for(self, secs, x=None, z=None):
        """Spin for secs; if x/z are given, send that command 10 times a second."""
        end = time.monotonic() + secs
        nxt = 0.0
        while time.monotonic() < end:
            if x is not None and time.monotonic() >= nxt:
                self.send(x, z)
                nxt = time.monotonic() + 0.1
            rclpy.spin_once(self, timeout_sec=0.02)

    def record(self, secs, x=None, z=None):
        self.rec = {'left': [], 'right': [], 'fwd': [], 'turn': []}
        self.run_for(secs, x, z)
        rec, self.rec = self.rec, None
        return {k: (sum(v) / len(v) if v else None) for k, v in rec.items()}

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)
            time.sleep(0.05)
        self.pub.wait_for_all_acked(Duration(seconds=0.5))

    def other_publishers(self):
        return [i.node_name for i in self.get_publishers_info_by_topic('/cmd_vel_phys')
                if i.node_name != self.get_name()]

    def twist_to_duty_listening(self):
        return any(i.node_name == 'twist_to_duty'
                   for i in self.get_subscriptions_info_by_topic('/cmd_vel_phys'))


def motor_sign(v):
    if v is None:
        return '?'
    return '+' if v > ERPM_ZERO else '-' if v < -ERPM_ZERO else '0'


def odom_signs(fwd, turn):
    """Signs of odom forward speed and turn rate, '0' when tiny compared to the other."""
    if fwd is None or turn is None:
        return '?', '?'
    a, b = fwd, turn * HALF_TRACK          # both as a wheel speed [m/s] so they compare fairly
    big = max(abs(a), abs(b))
    if big < 0.005:
        return '0', '0'

    def s(v):
        return '+' if v > 0.25 * big else '-' if v < -0.25 * big else '0'
    return s(a), s(b)


def ask(prompt):
    while True:
        answer = input(prompt).strip().lower()[:1]
        if answer in WORD:
            return answer
        print('      please type f, b or s')


def fmt(v, digits):
    return '   ?   ' if v is None else f'{v:+.{digits}f}'


def ready(node):
    print('Checking that the bringup and twist_to_duty are running ...')
    end = time.monotonic() + 10.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.twist_to_duty_listening() and all(node.count.values()):
            break
    problems = []
    if not node.twist_to_duty_listening():
        problems.append('twist_to_duty is not running -> start it in terminal B')
    if not node.count['left']:
        problems.append('no data on /sensors/core_left -> is the bringup (terminal A) running?')
    if not node.count['right']:
        problems.append('no data on /sensors/core_right -> is the bringup (terminal A) running?')
    if not node.count['odom']:
        problems.append('no data on /odom -> is the odometry node in the bringup running?')
    others = node.other_publishers()
    if others:
        problems.append(f'something else is sending /cmd_vel_phys ({", ".join(others)}) '
                        '-> stop Nav2 / teleop first')
    for p in problems:
        print('   PROBLEM: ' + p)
    return not problems


def report(base, results):
    out = []
    out.append(f'Sabby Robby direction test  {datetime.datetime.now():%Y-%m-%d %H:%M}')
    out.append('')
    out.append('test          | wheels seen L / R   | expected L / R      | motor speed L / R (ERPM) '
               '| odom fwd / turn     | expected odom')
    out.append('-' * 118)
    out.append(f'0 baseline    | {"-":19s} | {"still / still":19s} | '
               f'{fmt(base["left"], 0):>9s} / {fmt(base["right"], 0):<9s}    | '
               f'{fmt(base["fwd"], 3)} / {fmt(base["turn"], 3):<9s} | 0 / 0')
    notes = []
    for (name, _, _, el, er, ef, et, _), r in results:
        sl, sr = r['seen']
        ml, mr = motor_sign(r['left']), motor_sign(r['right'])
        of, ot = odom_signs(r['fwd'], r['turn'])
        exp_odom = '-' if ef is None else f'{ef} / {et}'
        out.append(f'{name:13s} | {WORD[sl] + " / " + WORD[sr]:19s} | {WORD[el] + " / " + WORD[er]:19s} | '
                   f'{fmt(r["left"], 0):>9s} / {fmt(r["right"], 0):<9s} ({ml}/{mr}) | '
                   f'{fmt(r["fwd"], 3)} / {fmt(r["turn"], 3):<9s} | {exp_odom}')
        if (sl, sr) != (el, er):
            notes.append(f'Test {name}: wheels went L {WORD[sl]} / R {WORD[sr]}, '
                         f'expected L {WORD[el]} / R {WORD[er]}.')
        if ml == '0' and mr == '0':
            notes.append(f'Test {name}: the motors reported no speed (did the wheels move at all?).')
        if ef is not None and (of, ot) != (ef, et):
            notes.append(f'Test {name}: odometry said forward {of} / turn {ot}, expected {ef} / {et}.')
        if name.startswith('1') and (sl, sr) == ('s', 'f'):
            notes.append('Test 1: the RIGHT wheel turned when only the LEFT was commanded '
                         '-> left/right motors are swapped (ttyACM0 / ttyACM1).')
        if name.startswith('3'):
            if {ml, mr} == {'+', '-'}:
                notes.append('Test 3: the two motors report OPPOSITE signs while driving forward. '
                             'Odometry adds them without flipping the right one '
                             '(odometry_estimation_node.cpp:34, 148-152), so /odom is wrong. '
                             'Prediction CONFIRMED.')
            elif ml == mr and ml in '+-':
                notes.append('Test 3: both motors report the SAME sign while driving forward. '
                             'The odometry prediction was WRONG.')
    out.append('')
    out.extend(['FINDINGS:'] + ['  - ' + n for n in notes] if notes else
               ['ALL OK: the wheels and odometry agree in every test.'])
    return '\n'.join(out)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # keeps ROS up on Ctrl+C so stop() works
    node = DirectionTest()
    results = []
    try:
        if not ready(node):
            return
        print('\nSAFETY: both drive wheels must be OFF the ground and free to spin.')
        print('        Ctrl+C at any time stops the wheels.')
        print('        Stand BEHIND the robot (radar side = front). Your left = robot left.')
        print('        "forward" = the top of the wheel moves toward the front.')
        input('Ready? Press Enter to begin ')
        print('\nTest 0 (baseline): recording with no command ...')
        base = node.record(1.5)
        for test in TESTS:
            name, x, z, _, _, _, _, watch = test
            print(f'\n=== Test {name}: {watch}')
            if input('Press Enter to start (q = quit): ').strip().lower() == 'q':
                break
            print('   wheels turning for 4 s - watch them ...')
            node.run_for(SPIN_UP, x, z)
            r = node.record(RECORD, x, z)
            node.stop()
            node.run_for(1.5)
            print('   stopped.')
            r['seen'] = (ask('   Which way did the LEFT wheel turn?  f = forward, b = backward, s = still: '),
                         ask('   Which way did the RIGHT wheel turn? f = forward, b = backward, s = still: '))
            results.append((test, r))
        if results:
            text = report(base, results)
            print('\n' + text)
            with open(RESULTS_FILE, 'w') as f:
                f.write(text + '\n')
            print(f'\nSaved to {RESULTS_FILE}')
    except (KeyboardInterrupt, EOFError):
        print('\nStopped by user.')
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
