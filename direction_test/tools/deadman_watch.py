"""LISTEN-ONLY: every 0.5 s print deadman, sticks, /cmd_vel and duty sent to each VESC.  usage: deadman_watch.py SECONDS"""
import sys, time, rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64
secs = float(sys.argv[1]); rclpy.init(); n = rclpy.create_node('claude_listen_only')
st = {'joy': None, 'cmd': None, 'L': None, 'R': None, 'ncmd': 0}
def j(m): st['joy'] = m
def c(m): st['cmd'] = (m.linear.x, m.angular.z); st['ncmd'] += 1
def l(m): st['L'] = m.data
def r(m): st['R'] = m.data
n.create_subscription(Joy, '/joy', j, 10); n.create_subscription(Twist, '/cmd_vel', c, 10)
n.create_subscription(Float64, '/commands/motor/duty_cycle/left', l, 10); n.create_subscription(Float64, '/commands/motor/duty_cycle/right', r, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < 2: rclpy.spin_once(n, timeout_sec=0.05)
for t in ('/joy', '/cmd_vel', '/commands/motor/duty_cycle/left', '/commands/motor/duty_cycle/right'):
    print(f'publishers of {t}: {[p.node_name for p in n.get_publishers_info_by_topic(t)] or "none"}')
nxt = time.monotonic(); end = nxt + secs
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.02)
    if time.monotonic() >= nxt:
        jm = st['joy']
        js = 'no /joy' if jm is None else f"deadman(6)={jm.buttons[6] if len(jm.buttons) > 6 else '?'} pressed={[i for i, v in enumerate(jm.buttons) if v]} axes={[round(x, 2) for x in jm.axes]}"
        cs = f"cmd_vel x={st['cmd'][0]:+.3f} z={st['cmd'][1]:+.3f}" if st['cmd'] else 'cmd_vel -'
        ds = f"duty L={st['L']:+.3f} R={st['R']:+.3f}" if st['L'] is not None and st['R'] is not None else 'duty -'
        print(f"{time.monotonic()-t0:5.1f}s {js} | {cs} | {ds} (cmd msgs {st['ncmd']})", flush=True); nxt += 0.5
n.destroy_node(); rclpy.shutdown()
