"""Send one NavigateToPose goal; report result, plan jumps, loops, distance, final TRUE miss.
usage: goal.py X0 Y0 YAW0 GX GY GYAW LOGCSV TIMEOUT"""
import math, sys, time, rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
X0, Y0, YAW0, GX, GY, GYAW = map(float, sys.argv[1:7]); CSV, TO = sys.argv[7], float(sys.argv[8])
rclpy.init(); n = rclpy.create_node('goal_sender'); plans = []
def L(p): return sum(math.dist((a.pose.position.x, a.pose.position.y), (b.pose.position.x, b.pose.position.y)) for a, b in zip(p.poses, p.poses[1:]))
n.create_subscription(Path, '/plan', lambda m: plans.append((time.monotonic(), L(m), len(m.poses))), 10)
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
if not ac.wait_for_server(timeout_sec=90): print('PROBLEM: no navigate_to_pose'); sys.exit(1)
t1 = time.monotonic()
while time.monotonic() - t1 < 6: rclpy.spin_once(n, timeout_sec=0.1)     # costmaps + localisation settle
g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
g.pose.pose.position.x, g.pose.pose.position.y = GX, GY
g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(GYAW / 2), math.cos(GYAW / 2)
t0 = time.monotonic(); f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
gh = f.result()
if not gh or not gh.accepted: print('PROBLEM: goal rejected'); sys.exit(1)
r = gh.get_result_async()
while not r.done() and time.monotonic() - t0 < TO: rclpy.spin_once(n, timeout_sec=0.1)
if not r.done(): gh.cancel_goal_async(); t2 = time.monotonic(); [rclpy.spin_once(n, timeout_sec=0.1) for _ in range(20)]
status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED', GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(r.result().status, '?') if r.done() else 'TIMEOUT'
dur = time.monotonic() - t0
rows = [list(map(float, l.split(','))) for l in open(CSV) if l.strip()]
C = YAW0
def tomap(x, y, yw): return (X0 + x * math.cos(C) - y * math.sin(C), Y0 + x * math.sin(C) + y * math.cos(C), yw + C)
mp = [tomap(*rw[2:5]) for rw in rows]
dist = sum(math.dist(a[:2], b[:2]) for a, b in zip(mp, mp[1:]))
dev = max(abs(math.degrees(math.atan2(math.sin(p[2] - C), math.cos(p[2] - C)))) for p in mp)
rev = sum(1 for rw in rows if rw[1] < -0.01) * 0.2
pl = [p for p in plans if p[0] >= t0]
jumps = sum(1 for a, b in zip(pl, pl[1:]) if b[1] > a[1] + 1.0)
fx, fy, fyaw = mp[-1]; straight = math.dist((X0, Y0), (GX, GY))
print(f'{status:9s} {dur:5.0f}s | driven {dist:5.2f} m (straight line {straight:.2f}) | max heading off corridor {dev:4.0f} deg | reversing {rev:3.0f}s | '
      f'plans {len(pl):3d}, plan JUMPS (+1 m) {jumps} | final TRUE miss {math.dist((fx, fy), (GX, GY)):.2f} m')
