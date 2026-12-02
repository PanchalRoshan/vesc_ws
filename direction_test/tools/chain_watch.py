"""LISTEN-ONLY: follow a joystick command through the phase-2 chain. usage: chain_watch.py SECONDS"""
import sys, time, rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from sensor_msgs.msg import Joy
from vesc_msgs.msg import VescStateStamped
SECS = float(sys.argv[1])
rclpy.init(); n = rclpy.create_node('claude_listen_chain'); last = {}; cnt = {}
def mk(k):
    def cb(m):
        last[k] = (time.monotonic(), m.linear.x if isinstance(m, Twist) else m.data, m.angular.z if isinstance(m, Twist) else None); cnt[k] = cnt.get(k, 0) + 1
    return cb
n.create_subscription(Twist, '/cmd_vel', mk('joystick /cmd_vel'), 10)
for k, t in (('target L', '/commands/motor/duty_cycle/left_target'), ('target R', '/commands/motor/duty_cycle/right_target'),
             ('to motor L', '/commands/motor/duty_cycle/left'), ('to motor R', '/commands/motor/duty_cycle/right'),
             ('slip', '/slip_ratio'), ('ease-off', '/flc/delta_d')):
    n.create_subscription(Float64, t, mk(k), 50)
joy = {}
erpm = {}
for s in ('left', 'right'): n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: erpm.__setitem__(s, (time.monotonic(), m.state.speed, m.state.voltage_input)), 50)
n.create_subscription(Joy, '/joy', lambda m: joy.__setitem__('m', m), 10)
print(' t[s] | buttons pressed | stick axes != 0 | joystick x / z    | target L  target R | to motor L  to motor R | slip   ease-off | msgs to motor L | wheel ERPM L / R | battery V', flush=True)
t0 = time.monotonic(); nxt = t0 + 0.5
def g(k, i=1):
    v = last.get(k)
    return f'{v[i]:+.3f}' if v and time.monotonic() - v[0] < 0.5 else '  -   '
while time.monotonic() - t0 < SECS:
    rclpy.spin_once(n, timeout_sec=0.01)
    if time.monotonic() >= nxt:
        nxt += 0.5
        jm = joy.get('m'); pb = [i for i, b in enumerate(jm.buttons) if b] if jm else '?'; ax = {i: round(a, 2) for i, a in enumerate(jm.axes) if abs(a) > 0.05 and i not in (4, 5)} if jm else '?'
        print(f'{time.monotonic() - t0:5.1f} | {str(pb):15s} | {str(ax):16s} | {g("joystick /cmd_vel")} / {g("joystick /cmd_vel", 2)} | {g("target L")}    {g("target R")} | {g("to motor L")}     {g("to motor R")}  | {g("slip")} {g("ease-off")} | {cnt.get("to motor L", 0):6d} | ' + ' / '.join(f'{erpm[s][1]:+6.0f}' if s in erpm and time.monotonic() - erpm[s][0] < 0.5 else '   -  ' for s in ('left', 'right')) + (f' | {erpm["left"][2]:.1f}' if 'left' in erpm else ''), flush=True)
