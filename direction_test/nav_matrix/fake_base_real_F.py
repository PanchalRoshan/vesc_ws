"""2026-12-13 REALISTIC fake base = fake_base_dead.py + measured 12-13 behaviour:
  * reversing slowly (Nav2 BackUp 0.09 m/s) turns CLOCKWISE: odom -2.2 deg in 0.22 m = -10 deg/m -> w += -0.017 rad/s (13:33 left-wall stuck)
  * forward drift now +1.4..2.0 deg/m LEFT at 0.24 m/s (joystick test 14:02, after the encoder setup) -> DRIFT arg ~ +0.006 rad/s
usage: fake_base_real.py LOGCSV DRIFT_RAD_S"""
"""2026-12-13 + WHEEL DEAD ZONE (assumed from twist_to_duty.yaml: a stopped wheel starts only if asked >= kick_speed 0.03 m/s,
a moving wheel stops below min_speed 0.01 m/s) - to reproduce "no spin on the spot through Nav2".
Fake robot that TURNS LIKE THE REAL ONE (2026-11-29): copy of g_draft/fake_base.py plus the measured under-turning.
Real robot (uturn_test / uturn_ramp_test 29 Nov): the outer wheel runs what it is asked, the inner wheel runs faster
(pulled along), so the robot turns only F x the asked turn rate: 0.66-0.84 in step tests, 0.74-0.90 in the
Nav2-like ramp runs at v 0.18 / w 0.30 (real radius 0.73-0.91 m).  F = 0.75 = the worst ramp run (radius 0.91 m).
Model (rolling forward): outer wheel as asked, w_real = F*w, v_real = v + (1-F)*0.267*|w|  (check: v0.18/w0.30 ->
v 0.200, w 0.225, radius 0.89 m; measured v 0.203-0.206, radius 0.82-0.91).
(v1 floor model "inner >= 0.13" was wrong: at low speeds it made the robot unable to turn at all.)
(Below 0.093 the real inner wheel is UNTESTED - the sim cannot tell crrrk; uturn_metrics_drag.py counts that time.)
Reversing and turning on the spot: unchanged (perfect).  Right-pulling drift as in fake_base.py.
Publishes /odom (REAL motion, like the wheel odometry) + TF odom->base_footprint.
usage: fake_base_drag.py LOGCSV DRIFT_RAD_S     log rows: t, v_cmd, x, y, yaw, w_cmd, v_real, w_real"""
import math, os, sys, time, rclpy
REVB = float(os.environ.get('REVB', '-0.017'))
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
HALF, F = 0.267, float(os.environ.get('TURNF', '0.75'))   # 2026-12-14 copy: F from env TURNF (1.0 = turns exactly as asked)
LOG, DRIFT = sys.argv[1], float(sys.argv[2])


MOVING = {'l': False, 'r': False}
def dead(v, w):
    out = []
    for k, s_ in (('l', v - w * HALF), ('r', v + w * HALF)):
        if MOVING[k]: MOVING[k] = abs(s_) >= 0.01
        else: MOVING[k] = abs(s_) >= 0.03
        out.append(s_ if MOVING[k] else 0.0)
    return (out[0] + out[1]) / 2, (out[1] - out[0]) / (2 * HALF)
def drag(v, w):
    if v <= 0.0:
        return v, w                     # reversing / turning on the spot: not measured, left perfect
    return v + (1.0 - F) * HALF * abs(w), F * w


rclpy.init(); n = rclpy.create_node('fake_base'); tfb = TransformBroadcaster(n)
pub = n.create_publisher(Odometry, '/odom', 10)
cmd = [0.0, 0.0, -9.0]; x = y = yaw = 0.0
log = open(LOG, 'w', buffering=1); t0 = time.monotonic()
def on_cmd(m): cmd[0], cmd[1], cmd[2] = m.linear.x, m.angular.z, time.monotonic()
n.create_subscription(Twist, '/cmd_vel_phys', on_cmd, 10)
last = nxt = time.monotonic(); nlog = last
while rclpy.ok():
    now = time.monotonic(); dt, last = now - last, now
    vc, wc = (cmd[0], cmd[1]) if now - cmd[2] < 0.5 else (0.0, 0.0)
    v, w = drag(*dead(vc, wc))
    if v > 0.02: w += DRIFT                         # forward drift (12-13: slightly left)
    elif -0.15 < v < -0.02: w += REVB               # slow reverse turns clockwise (12-13 BackUp: -10 deg/m); env REVB (default -0.017)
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
        log.write(f'{now - t0:.2f},{vc:.3f},{x:.4f},{y:.4f},{yaw:.4f},{wc:.3f},{v:.3f},{w:.3f}\n'); nlog = now + 0.2
    rclpy.spin_once(n, timeout_sec=0.005)
