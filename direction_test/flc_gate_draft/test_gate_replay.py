"""OFFLINE test (2026-12-13): run the REAL controller classes (original src vs. draft with the gate) on the 12-13 dry-run data at 50 Hz.
Nodes are created in an isolated ROS domain (99, localhost only), never spun, dry_run=True; the clock is replaced by the replay time."""
import os, sys, math, importlib.util, numpy as np, datetime
os.environ['ROS_DOMAIN_ID'] = '99'; os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from rclpy.parameter import Parameter
HERE = os.path.dirname(os.path.abspath(__file__)); SRC = os.path.expanduser('~/vesc_ws/src/sabby_robby_hardware/ros2_vesc_drv/ros2_vesc_drv')
FLC, CRK = sys.argv[1], sys.argv[2]
def load(path, modname):
    spec = importlib.util.spec_from_file_location(modname, path); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m
X = np.genfromtxt(FLC, delimiter=',', skip_header=1)      # t, v, w, radar, slip, dd, ddmax (10 Hz)
C = {k: [] for k in ('cl', 'cr', 'dl', 'dr')}
for line in open(CRK):
    p = line.split(','); C[p[0]].append((float(p[1]), float(p[2])))
C = {k: np.array(v) for k, v in C.items()}
day = datetime.date.today(); ts = lambda h: datetime.datetime.combine(day, datetime.time.fromisoformat(h)).timestamp()
W = [(ts(a), ts(b)) for a, b in (('14:19:12', '14:19:33'), ('14:19:44', '14:20:22'), ('14:20:33', '14:21:04'), ('14:21:09', '14:21:40'))]
class Clk:
    t = 0.0
    def now(self):
        class N: pass
        n = N(); n.nanoseconds = int(Clk.t * 1e9); return n
rclpy.init()
results = {}
for label, path, cls in (('IT2 original', f'{SRC}/it2_flc_node.py', 'IT2FLC'), ('IT2 draft (gate)', f'{HERE}/it2_flc_node.py', 'IT2FLC'),
                         ('T1  original', f'{SRC}/t1_flc_node.py', None), ('T1  draft (gate)', f'{HERE}/t1_flc_node.py', None)):
    m = load(path, 'mod_' + label.split()[0] + str(abs(hash(path))))
    K = getattr(m, cls) if cls else next(getattr(m, n) for n in dir(m) if n.endswith('FLC') and isinstance(getattr(m, n), type))
    node = K(); node.set_parameters([Parameter('dry_run', value=True), Parameter('dd_max', value=0.05), Parameter('max_wheel_speed', value=6.9)])
    node._load_params(); node.get_clock = lambda: Clk()
    tot = big = 0; mx = 0.0; moving = 0
    for a, b in W:
        node._t_above = None if hasattr(node, '_t_above') else None
        for t in np.arange(a, b, 0.02):                   # 50 Hz like control_rate
            Clk.t = t; i = min(np.searchsorted(X[:, 0], t), len(X) - 1)
            node._s = float(X[i, 4]); node._t_s = t
            node._erpm_l = float(np.interp(t, C['cl'][:, 0], C['cl'][:, 1])); node._erpm_r = float(np.interp(t, C['cr'][:, 0], C['cr'][:, 1]))
            duty = 0.5 * (abs(np.interp(t, C['dl'][:, 0], C['dl'][:, 1])) + abs(np.interp(t, C['dr'][:, 0], C['dr'][:, 1])))
            dd = node._delta_d(); moving += abs(X[i, 1]) >= 0.05
            tot += dd > 0.0005; big += dd > 0.005; mx = max(mx, dd / max(duty, 1e-3))
    print(f'{label:18s}: deadband {node.deadband:.2f}, gate {getattr(node, "gate_w", "-")} rad/s / {getattr(node, "gate_hold", "-")} s | cutting {tot*0.02:4.1f} s, cuts > 0.005 duty {big*0.02:4.1f} s (of {moving*0.02:.0f} s moving), biggest cut {100*mx:3.0f} % of duty')
    node.destroy_node()
# off-switch check: draft with gate 0 / hold 0 / deadband 0.02 must equal the original exactly
m = load(f'{HERE}/it2_flc_node.py', 'mod_off'); node = m.IT2FLC()
node.set_parameters([Parameter('dry_run', value=True), Parameter('dd_max', value=0.05), Parameter('max_wheel_speed', value=6.9),
                     Parameter('gate_wheel_omega', value=0.0), Parameter('gate_hold_time', value=0.0), Parameter('slip_deadband', value=0.02)])
node._load_params(); node.get_clock = lambda: Clk()
o = load(f'{SRC}/it2_flc_node.py', 'mod_orig2'); ref = o.IT2FLC()
ref.set_parameters([Parameter('dry_run', value=True), Parameter('dd_max', value=0.05), Parameter('max_wheel_speed', value=6.9)]); ref._load_params(); ref.get_clock = lambda: Clk()
diff = 0.0
for t in np.arange(W[1][0], W[1][1], 0.02):
    Clk.t = t; i = min(np.searchsorted(X[:, 0], t), len(X) - 1)
    for n in (node, ref):
        n._s = float(X[i, 4]); n._t_s = t; n._erpm_l = float(np.interp(t, C['cl'][:, 0], C['cl'][:, 1])); n._erpm_r = float(np.interp(t, C['cr'][:, 0], C['cr'][:, 1]))
    diff = max(diff, abs(node._delta_d() - ref._delta_d()))
print(f'off-switch check (draft with gate 0 / hold 0 / deadband 0.02 vs original, goal 2 at 50 Hz): max difference {diff:.6f}')
rclpy.shutdown()
