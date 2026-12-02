"""LISTEN-ONLY: compare left/right motors (speed, current, power) per pedal band. usage: motor_power.py SECONDS"""
import sys, time, numpy as np, rclpy
from vesc_msgs.msg import VescStateStamped
SECS = float(sys.argv[1])
rclpy.init(); n = rclpy.create_node('claude_listen_power'); D = {'left': [], 'right': []}
for s in D: n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: D[s].append((time.monotonic(), m.state.duty_cycle, m.state.speed, m.state.current_motor, m.state.current_input, m.state.voltage_input, m.state.fault_code)), 100)
t0 = time.monotonic()
while time.monotonic() - t0 < SECS: rclpy.spin_once(n, timeout_sec=0.01)
if not D['left']: print('no VESC data'); raise SystemExit
print(f'{SECS:.0f} s recorded: left {len(D["left"])} msgs, right {len(D["right"])} msgs; battery {np.median([x[5] for x in D["left"]]):.2f} V')
print(f'{"pedal band":>15s} | {"time s":>6s} | {"ERPM L":>7s} {"ERPM R":>7s} {"R/L":>5s} | {"motor A L":>9s} {"motor A R":>9s} | {"battery W L":>11s} {"battery W R":>11s} | faults')
for lo, hi in [(0.002, 0.02), (0.02, 0.035), (0.035, 0.06), (0.06, 0.2), (-0.035, -0.02), (-0.06, -0.035)]:
    sel = {}
    for s in D:
        A = np.array(D[s]); sel[s] = A[(A[:, 1] >= lo) & (A[:, 1] < hi)]
    L, R = sel['left'], sel['right']
    if min(len(L), len(R)) < 25: continue
    f = lambda X, i: np.median(X[:, i])
    print(f'{lo:+.3f}..{hi:+.3f} | {len(L)/50:6.1f} | {f(L,2):+7.0f} {f(R,2):+7.0f} {f(R,2)/f(L,2) if f(L,2) else float("nan"):5.2f} | {f(L,3):+9.2f} {f(R,3):+9.2f} | {np.median(L[:,4]*L[:,5]):+11.1f} {np.median(R[:,4]*R[:,5]):+11.1f} | {int(max(L[:,6].max(), R[:,6].max()))}')
for s in D:
    A = np.array(D[s]); print(f'  {s}: max |motor current| {np.abs(A[:,3]).max():.2f} A, max |ERPM| {np.abs(A[:,2]).max():.0f}, max |pedal| {np.abs(A[:,1]).max():.3f}')
