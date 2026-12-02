"""LISTEN-ONLY: wheel speed vs radar speed, slip, controller ease-off, motor pedals (every 0.5 s). usage: slip_watch.py SECONDS"""
import sys, time, rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
rclpy.init(); n = rclpy.create_node('claude_listen_slipw'); st = {}
def mk(k): return lambda m: st.__setitem__(k, (time.monotonic(), m.data))
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('wheel', (time.monotonic(), m.twist.twist.linear.x)), 10)
for k, t in (('radar', '/radar/ego_velocity'), ('slip', '/slip_ratio'), ('dd', '/flc/delta_d'), ('L', '/commands/motor/duty_cycle/left'), ('R', '/commands/motor/duty_cycle/right')):
    n.create_subscription(Float64, t, mk(k), 50)
print(' t[s] | wheel m/s | radar m/s | slip   | ease-off | pedal L  pedal R', flush=True)
t0 = time.monotonic(); nxt = t0 + 0.5
g = lambda k, f='+.3f': (format(st[k][1], f) if k in st and time.monotonic() - st[k][0] < 0.7 else '  -   ')
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        nxt += 0.5
        print(f'{time.monotonic() - t0:5.1f} | {g("wheel"):>9s} | {g("radar"):>9s} | {g("slip"):>6s} | {g("dd", "+.4f"):>8s} | {g("L", "+.4f")}  {g("R", "+.4f")}', flush=True)
