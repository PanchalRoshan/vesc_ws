"""Send one NavigateToPose goal, wait, then analyse the fake base log and the first plan.

usage: goal.py X Y YAW LOGCSV TIMEOUT
"""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient

gx, gy, gyaw, csv, timeout = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], float(sys.argv[5])
rclpy.init()
n = rclpy.create_node('goal_sender')
plans = []
n.create_subscription(Path, '/plan', lambda m: plans.append(m), 10)
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
if not ac.wait_for_server(timeout_sec=60):
    print('PROBLEM: navigate_to_pose not available')
    sys.exit(1)
time.sleep(3.0)   # costmaps settle
g = NavigateToPose.Goal()
g.pose.header.frame_id = 'map'
g.pose.pose.position.x, g.pose.pose.position.y = gx, gy
g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
t0 = time.monotonic()
fut = ac.send_goal_async(g)
rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
gh = fut.result()
if not gh or not gh.accepted:
    print('PROBLEM: goal rejected')
    sys.exit(1)
res = gh.get_result_async()
while not res.done() and time.monotonic() - t0 < timeout:
    rclpy.spin_once(n, timeout_sec=0.1)
dur = time.monotonic() - t0
status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(res.result().status, '?') if res.done() else 'TIMEOUT'
print(f'result: {status} after {dur:.1f} s')

# --- what the robot did (odom frame of the fake base, start = 0,0,0)
rows = [list(map(float, line.split(','))) for line in open(csv) if line.strip()]
moving = [r for r in rows if abs(r[1]) > 0.005 or abs(r[2]) > 0.005]
spot = [r for r in moving if abs(r[2]) > 0.05 and abs(r[1]) < 0.03]
radii = [abs(r[1] / r[2]) for r in moving if abs(r[2]) > 0.05 and abs(r[1]) >= 0.03]
back = [r for r in moving if r[1] < -0.005]
dist = sum(math.hypot(b[3] - a[3], b[4] - a[4]) for a, b in zip(rows, rows[1:]))
print(f'commands while moving: {len(moving)}, of which turn-on-the-spot (|w|>0.05 and |v|<0.03): {len(spot)}, reversing: {len(back)}')
if radii:
    print(f'tightest commanded curve radius: {min(radii):.2f} m (v/w), fastest turn {max(abs(r[2]) for r in moving):.2f} rad/s')
print(f'distance driven: {dist:.2f} m, top speed {max((r[1] for r in moving), default=0):.3f} m/s')
# final pose in the map: start pose + odom
X0, Y0, YAW0 = 18.0, 1.25, 0.1187
if rows:
    x, y, yaw = rows[-1][3:6]
    mx = X0 + x * math.cos(YAW0) - y * math.sin(YAW0)
    my = Y0 + x * math.sin(YAW0) + y * math.cos(YAW0)
    myaw = math.degrees(math.atan2(math.sin(YAW0 + yaw), math.cos(YAW0 + yaw)))
    print(f'final pose: x={mx:.2f} y={my:.2f} heading {myaw:.0f} deg  '
          f'(goal x={gx:.2f} y={gy:.2f} heading {math.degrees(gyaw):.0f} deg, '
          f'miss {math.hypot(mx - gx, my - gy):.2f} m)')
# --- first plan: tightest radius
if plans:
    p = plans[0].poses
    pts = [(q.pose.position.x, q.pose.position.y) for q in p]
    rmin = float('inf')
    for a, b, c in zip(pts, pts[3:], pts[6:]):
        ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if area2 > 1e-9:
            rmin = min(rmin, ab * bc * ca / (2 * area2))
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    print(f'first plan: {len(pts)} points, {length:.2f} m long, tightest radius about {rmin:.2f} m')
    e = p[-1].pose
    eyaw = math.degrees(2 * math.atan2(e.orientation.z, e.orientation.w))
    print(f'first plan ends at x={e.position.x:.2f} y={e.position.y:.2f} heading {eyaw:.0f} deg; '
          f'{len(plans)} plans received (replanning at 1 Hz)')
n.destroy_node()
rclpy.shutdown()
