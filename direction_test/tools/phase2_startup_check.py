"""LISTEN-ONLY start-up check of the phase-2 bringup: nodes, rates, wiring, TF."""
import math, time, rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, Image
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
rclpy.init(); n = rclpy.create_node('claude_listen_p2check'); buf = Buffer(); TransformListener(buf, n)
t0 = time.monotonic()
while time.monotonic() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.1)
nodes = sorted(nm for nm, ns in n.get_node_names_and_namespaces())
want = ['vesc_driver_node_left', 'vesc_driver_node_right', 'robot_state_publisher', 'joy_node', 'teleop_node', 'odometry_estimator',
        'cmd_vel_to_dutycycle', 'it2_flc', 'oak', 'depthimage_to_laserscan_node', 'scan_edge_filter', 'sick_scan', 'slip_estimator', 'rviz2']
print('nodes:', '  '.join(f'{w}:{"OK" if any(w in x for x in nodes) else "MISSING"}' for w in want))
cnt = {}
def sub(topic, typ, qos):
    cnt[topic] = 0; n.create_subscription(typ, topic, lambda m, t=topic: cnt.__setitem__(t, cnt[t] + 1), qos)
sub('/oak/stereo/image_raw', Image, qos_profile_sensor_data); sub('/scan_raw', LaserScan, qos_profile_sensor_data); sub('/scan', LaserScan, qos_profile_sensor_data)
sub('/cloud_radar_rawtarget', PointCloud2, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)); sub('/odom', Odometry, 10)
sub('/radar/ego_velocity', Float64, 10); sub('/slip_ratio', Float64, 10); sub('/flc/delta_d', Float64, 10)
tfp = {}
n.create_subscription(TFMessage, '/tf', lambda m: [tfp.__setitem__((t.header.frame_id, t.child_frame_id), 1) for t in m.transforms], QoSProfile(depth=100))
t0 = time.monotonic()
while time.monotonic() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.02)
for t, c in cnt.items(): print(f'  {t:28s} {c/6:5.1f}/s')
def wiring(t):
    return (sorted({i.node_name for i in n.get_publishers_info_by_topic(t)}), sorted({i.node_name for i in n.get_subscriptions_info_by_topic(t)} - {'claude_listen_p2check'}))
print('wiring (topic: written by -> read by):')
for t in ('/cmd_vel', '/commands/motor/duty_cycle/left_target', '/commands/motor/duty_cycle/right_target', '/slip_ratio',
          '/commands/motor/duty_cycle/left', '/commands/motor/duty_cycle/right', '/cloud_radar_rawtarget', '/odom'):
    p, s = wiring(t); print(f'  {t:40s} {p} -> {s}')
print('radar TF parents:', sorted(p for p in tfp if p[1] == 'radar') or '(static only)')
try:
    tr = buf.lookup_transform('base_footprint', 'radar', rclpy.time.Time(), Duration(seconds=2)).transform
    print(f'TF base_footprint -> radar OK (x {tr.translation.x:.3f}, z {tr.translation.z:.3f})')
except Exception as e: print('TF base_footprint -> radar FAILED', type(e).__name__)
