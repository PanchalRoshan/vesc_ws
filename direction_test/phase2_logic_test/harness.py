"""Logic test for the traction controllers (isolated ROS domain, no hardware).
Feeds fake duty targets, wheel ERPM and slip; records what the controller would send to the motors.
usage: harness.py LABEL"""
import sys, time, rclpy
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped
LABEL = sys.argv[1]
rclpy.init(); n = rclpy.create_node('logic_harness')
p_tl = n.create_publisher(Float64, '/commands/motor/duty_cycle/left_target', 10)
p_tr = n.create_publisher(Float64, '/commands/motor/duty_cycle/right_target', 10)
p_s = n.create_publisher(Float64, '/slip_ratio', 10)
p_cl = n.create_publisher(VescStateStamped, '/sensors/core_left', 10)
p_cr = n.create_publisher(VescStateStamped, '/sensors/core_right', 10)
out = {'l': [], 'r': [], 'dd': []}
n.create_subscription(Float64, '/commands/motor/duty_cycle/left', lambda m: out['l'].append((time.monotonic(), m.data)), 50)
n.create_subscription(Float64, '/commands/motor/duty_cycle/right', lambda m: out['r'].append((time.monotonic(), m.data)), 50)
n.create_subscription(Float64, '/flc/delta_d', lambda m: out['dd'].append((time.monotonic(), m.data)), 50)
ERPM_01 = 256.0          # 0.10 m/s with R ~0.1435 m (4 pole pairs, gear 9.6115)
PHASES = [  # name, target duty (None = stop sending), slip (None = stop sending), erpm, seconds
    ('P1 normal floor, slip 0',        0.029, 0.0,  ERPM_01, 3.0),
    ('P2 slip 0.3',                    0.029, 0.3,  ERPM_01, 3.0),
    ('P3 slip 0.8',                    0.029, 0.8,  ERPM_01, 3.0),
    ('P4 slip messages stop',          0.029, None, ERPM_01, 3.0),
    ('P5 reverse, slip 0.3',          -0.029, 0.3,  ERPM_01, 3.0),
    ('P6 pedal commands STOP',          None, 0.3,  ERPM_01, 3.0),
    ('P7 pedal commands back',         0.029, 0.0,  ERPM_01, 3.0),
]
t_wait = time.monotonic()
while time.monotonic() - t_wait < 4: rclpy.spin_once(n, timeout_sec=0.05)   # let the controller start
res = []
for name, d, s, erpm, dur in PHASES:
    t0 = time.monotonic(); nxt_d = nxt_s = nxt_c = t0; i0 = {k: len(v) for k, v in out.items()}
    while time.monotonic() - t0 < dur:
        now = time.monotonic()
        if d is not None and now >= nxt_d: p_tl.publish(Float64(data=d)); p_tr.publish(Float64(data=d)); nxt_d = now + 0.05
        if s is not None and now >= nxt_s: p_s.publish(Float64(data=s)); nxt_s = now + 0.1
        if now >= nxt_c:
            for p in (p_cl, p_cr):
                m = VescStateStamped(); m.state.speed = erpm; p.publish(m)
            nxt_c = now + 0.02
        rclpy.spin_once(n, timeout_sec=0.005)
    seg = {k: [x for x in v[i0[k]:]] for k, v in out.items()}
    late = {k: [x for x in seg[k] if x[0] > t0 + 1.0] for k in seg}             # after 1 s settling
    def last(k): return late[k][-1][1] if late[k] else None
    res.append((name, d, s, len(seg['l']), len(seg['r']), last('l'), last('r'), last('dd'),
                ([round(x[1], 4) for x in seg['l']][-2:], [round(x[1], 4) for x in seg['r']][-2:], round(seg['l'][-1][0] - t0, 2) if seg['l'] else None)))
print(f'=== {LABEL}')
print(f'{"phase":30s} {"pedal in":>8s} {"slip":>5s} | {"msgs to motors L/R":>18s} | {"out L":>8s} {"out R":>8s} | {"ease-off dd":>11s}')
for name, d, s, nl, nr, ol, orr, dd, first in res:
    f = lambda v: f'{v:+.4f}' if v is not None else '   -   '
    print(f'{name:30s} {d if d is not None else "-":>8} {s if s is not None else "-":>5} | {nl:8d} / {nr:<8d} | {f(ol):>8s} {f(orr):>8s} | {f(dd):>11s}' + (f'   last 2 msgs L {first[0]} R {first[1]}, last one at +{first[2]} s' if name.startswith('P6') else ''))
