"""AMCL-like localisation: every 1 s the believed robot pose = true pose + small random error
(lateral/along sigma SIG m, heading sigma SIGYAW deg, slowly varying), published as TF map->odom.
usage: fake_loc.py X0 Y0 YAW0 SIG SIGYAW SEED"""
import math, sys, time, numpy as np, rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
X0, Y0, YAW0, SIG, SIGY, SEED = map(float, sys.argv[1:7])
rng = np.random.default_rng(int(SEED)); rclpy.init(); n = rclpy.create_node('fake_loc'); tfb = TransformBroadcaster(n)
st = {'o': None}; n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('o', m), 10)
e = np.zeros(3); T = (X0, Y0, YAW0); nxt_u = time.monotonic(); nxt_p = nxt_u
def compose(a, b): return (a[0] + b[0] * math.cos(a[2]) - b[1] * math.sin(a[2]), a[1] + b[0] * math.sin(a[2]) + b[1] * math.cos(a[2]), a[2] + b[2])
def inv(a): c, s = math.cos(a[2]), math.sin(a[2]); return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])
while rclpy.ok():
    now = time.monotonic()
    if now >= nxt_u and st['o'] is not None:
        p = st['o'].pose.pose; od = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
        e = 0.7 * e + math.sqrt(1 - 0.49) * rng.normal(0, 1, 3) * np.array([SIG, SIG, math.radians(SIGY)])
        true_map = compose((X0, Y0, YAW0), od)
        believed = compose(true_map, tuple(e))          # error in the robot frame (along, lateral, heading)
        T = compose(believed, inv(od)); nxt_u = now + 1.0
    if now >= nxt_p:
        tf = TransformStamped(); tf.header.stamp = n.get_clock().now().to_msg(); tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = T[0], T[1]
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(T[2] / 2), math.cos(T[2] / 2); tfb.sendTransform(tf); nxt_p = now + 0.05
    rclpy.spin_once(n, timeout_sec=0.01)
