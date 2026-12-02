"""LISTEN-ONLY readiness check before a Nav2 goal: lifecycle states, params, topics, costmap around the robot."""
import math, time, numpy as np, rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from vesc_msgs.msg import VescStateStamped
rclpy.init(); n = rclpy.create_node('claude_listen_navready'); buf = Buffer(); TransformListener(buf, n)
c = {'left': 0, 'right': 0, 'odom': 0}; cm = {}
for s in ('left', 'right'): n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: c.__setitem__(s, c[s] + 1), 50)
n.create_subscription(Odometry, '/odom', lambda m: c.__setitem__('odom', c['odom'] + 1), 10)
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for t in ('/local_costmap/costmap', '/global_costmap/costmap'):
    n.create_subscription(OccupancyGrid, t, lambda m, t=t: cm.__setitem__(t, m), q)
t0 = time.monotonic()
while time.monotonic() - t0 < 5: rclpy.spin_once(n, timeout_sec=0.05)
print(f'wheel data left {c["left"]/5:.0f}/s right {c["right"]/5:.0f}/s, /odom {c["odom"]/5:.0f}/s')
def call(srv_type, name, req, wait=10):
    cl = n.create_client(srv_type, name)
    if not cl.wait_for_service(timeout_sec=wait): return None
    f = cl.call_async(req); t0 = time.monotonic()
    while not f.done() and time.monotonic() - t0 < wait: rclpy.spin_once(n, timeout_sec=0.05)
    return f.result() if f.done() else None
for node in ('controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother', 'amcl', 'map_server'):
    r = call(GetState, f'/{node}/get_state', GetState.Request())
    print(f'  {node:18s}: {r.current_state.label if r else "(no answer)"}')
r = call(GetParameters, '/twist_to_duty/get_parameters', GetParameters.Request(names=['speed_per_duty', 'deadband', 'kick_duty']))
print('twist_to_duty:', dict(zip(['speed_per_duty', 'deadband', 'kick_duty'], [v.double_value for v in r.values])) if r else '(no answer)')
for t in ('/scan', '/scan_raw', '/cmd_vel_nav', '/cmd_vel_phys', '/cmd_vel'):
    print(f'  {t:14s} read by:', sorted({i.node_name for i in n.get_subscriptions_info_by_topic(t)} - {'claude_listen_navready'}),
          '| written by:', sorted({i.node_name for i in n.get_publishers_info_by_topic(t)}))
try:
    tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=2)).transform
    x, y, yaw = tf.translation.x, tf.translation.y, 2 * math.atan2(tf.rotation.z, tf.rotation.w)
    print(f'robot in map: x={x:.2f} y={y:.2f} heading {math.degrees(yaw):+.1f}')
except Exception: print('no map->base_footprint'); x = None
for t, g in cm.items():
    a = np.array(g.data, np.int16).reshape(g.info.height, g.info.width)
    print(f'{t}: {g.info.width}x{g.info.height} @ {g.info.resolution} m, frame {g.header.frame_id}, lethal cells {np.sum(a >= 99)}')
    if x is not None:
        try:
            tr = buf.lookup_transform(g.header.frame_id, 'base_footprint', rclpy.time.Time(), Duration(seconds=1)).transform
            bx, by, byaw = tr.translation.x, tr.translation.y, 2 * math.atan2(tr.rotation.z, tr.rotation.w)
            line = []
            for d in np.arange(0.0, 2.6, 0.25):
                px, py = bx + d * math.cos(byaw), by + d * math.sin(byaw)
                cc = int((px - g.info.origin.position.x) / g.info.resolution); rr = int((py - g.info.origin.position.y) / g.info.resolution)
                line.append(f'{a[rr, cc]:3d}' if 0 <= cc < g.info.width and 0 <= rr < g.info.height else '  -')
            print('   cost straight ahead every 0.25 m (0 free .. 99+ blocked):', ' '.join(line))
        except Exception as e: print('   (no transform)', e)
