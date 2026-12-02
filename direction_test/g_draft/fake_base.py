"""Fake robot: integrates /cmd_vel_phys with a right-pulling drift (like the real robot), perfect odometry.
Publishes /odom + TF odom->base_footprint. usage: fake_base.py LOGCSV DRIFT_RAD_S"""
import math, sys, time, rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
LOG, DRIFT = sys.argv[1], float(sys.argv[2])
rclpy.init(); n = rclpy.create_node('fake_base'); tfb = TransformBroadcaster(n)
pub = n.create_publisher(Odometry, '/odom', 10)
cmd = [0.0, 0.0, -9.0]; x = y = yaw = 0.0
log = open(LOG, 'w', buffering=1); t0 = time.monotonic()
def on_cmd(m): cmd[0], cmd[1], cmd[2] = m.linear.x, m.angular.z, time.monotonic()
n.create_subscription(Twist, '/cmd_vel_phys', on_cmd, 10)
last = nxt = time.monotonic(); nlog = last
while rclpy.ok():
    now = time.monotonic(); dt, last = now - last, now
    v, w = (cmd[0], cmd[1]) if now - cmd[2] < 0.5 else (0.0, 0.0)
    if abs(v) > 0.02: w += DRIFT                    # the real robot pulls right while rolling
    x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; yaw += w * dt
    if now >= nxt:
        st = n.get_clock().now().to_msg()
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = st, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w; pub.publish(o)
        tf = TransformStamped(); tf.header.stamp, tf.header.frame_id, tf.child_frame_id = st, 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2); tfb.sendTransform(tf)
        nxt = now + 0.05
    if now >= nlog:
        log.write(f'{now - t0:.2f},{cmd[0] if now - cmd[2] < 0.5 else 0:.3f},{x:.4f},{y:.4f},{yaw:.4f}\n'); nlog = now + 0.2
    rclpy.spin_once(n, timeout_sec=0.005)
