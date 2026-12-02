"""LISTEN-ONLY: wheel turn counters (VESC tachometer) per side. usage: tacho_watch.py SECONDS"""
import sys, time, rclpy
from vesc_msgs.msg import VescStateStamped
rclpy.init(); n = rclpy.create_node('claude_listen_tachow'); last = {}
for s in ('left', 'right'): n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: last.__setitem__(s, (m.state.displacement, m.state.speed, m.state.duty_cycle)), 50)
t0 = time.monotonic(); nxt = t0 + 0.5; prev = None
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt and len(last) == 2:
        nxt += 0.5; cur = (last['left'][0], last['right'][0])
        if cur != prev or any(abs(last[s][1]) > 0 for s in last):
            print(f'{time.monotonic() - t0:6.1f} | tacho L {cur[0]:7d} R {cur[1]:7d} | ERPM L {last["left"][1]:+6.0f} R {last["right"][1]:+6.0f} | duty L {last["left"][2]:+.3f} R {last["right"][2]:+.3f}', flush=True)
        prev = cur
