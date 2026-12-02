"""Fake sticky robot + Nav2-like driver for testing the start kick (isolated ROS domain).

Fake wheel: needs |duty| >= 0.05 to break free; once moving speed -> 7.42*(|duty|-0.0138)
(time constant 0.25 s); stalls again below 0.02 m/s.  Publishes /odom at 10 Hz like the
odometry node.  usage: sim.py normal|blocked|noodom
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

MODE = sys.argv[1]
HALF = 0.267
rclpy.init()
n = rclpy.create_node('sim')
duty = {'left': 0.0, 'right': 0.0}
speed = {'left': 0.0, 'right': 0.0}
stuck = {'left': True, 'right': True}


def on_duty(m):
    duty['left'], duty['right'] = m.linear.x - m.angular.z, m.linear.x + m.angular.z


n.create_subscription(Twist, '/cmd_vel', on_duty, 10)
odom_pub = n.create_publisher(Odometry, '/odom', 10)
cmd_pub = n.create_publisher(Twist, '/cmd_vel_phys', 10)

end = time.monotonic() + 10
while time.monotonic() < end and not (cmd_pub.get_subscription_count()
                                      and n.count_publishers('/cmd_vel')):
    rclpy.spin_once(n, timeout_sec=0.1)


def step_wheels(dt):
    for s in ('left', 'right'):
        d = duty[s]
        if MODE == 'blocked':
            speed[s] = 0.0
            continue
        if stuck[s]:
            if abs(d) >= 0.05:
                stuck[s] = False
            else:
                continue
        target = math.copysign(7.42 * max(abs(d) - 0.0138, 0.0), d)
        speed[s] += (target - speed[s]) * min(dt / 0.25, 1.0)
        if abs(target) < 0.02 and abs(speed[s]) < 0.03:
            speed[s], stuck[s] = 0.0, True


def run(label, v, w, secs, detail=1.0):
    print(f'--- {label}: Nav2 sends v={v} m/s, w={w} rad/s for {secs} s')
    print('    t[s]  pedal L   pedal R   wheel L  wheel R  [m/s]')
    t0 = last = nxt_cmd = nxt_odom = nxt_print = time.monotonic()
    while time.monotonic() - t0 < secs:
        now = time.monotonic()
        step_wheels(now - last)
        last = now
        if now >= nxt_cmd:                     # velocity_smoother rate 20 Hz
            c = Twist()
            c.linear.x, c.angular.z = v, w
            cmd_pub.publish(c)
            nxt_cmd = now + 0.05
        if now >= nxt_odom and MODE != 'noodom':
            o = Odometry()
            o.twist.twist.linear.x = (speed['left'] + speed['right']) / 2
            o.twist.twist.angular.z = (speed['right'] - speed['left']) / (2 * HALF)
            odom_pub.publish(o)
            nxt_odom = now + 0.1
        if now >= nxt_print:
            t = now - t0
            print(f'   {t:5.2f}  {duty["left"]:+.4f}  {duty["right"]:+.4f}   '
                  f'{speed["left"]:+.3f}   {speed["right"]:+.3f}')
            nxt_print = now + (0.1 if t < detail else 0.5)
        rclpy.spin_once(n, timeout_sec=0.005)


if MODE == 'normal':
    run('straight 0.1 m/s', 0.1, 0.0, 2.5)
    run('stop', 0.0, 0.0, 1.0, 0.0)
    run('spin 0.3 rad/s on the spot', 0.0, 0.3, 2.5)
    run('stop', 0.0, 0.0, 1.0, 0.0)
    run('curve: inner (left) wheel asked 0.02 m/s only', 0.1, 0.3, 2.5)
    run('stop', 0.0, 0.0, 1.0, 0.0)
elif MODE == 'blocked':
    run('robot blocked, straight 0.1 m/s', 0.1, 0.0, 2.0, 1.3)
    run('stop', 0.0, 0.0, 0.5, 0.0)
    run('again 0.1 m/s (kick must be allowed again)', 0.1, 0.0, 0.5, 0.5)
else:
    run('no /odom, straight 0.1 m/s', 0.1, 0.0, 1.0, 0.5)
n.destroy_node()
rclpy.shutdown()
