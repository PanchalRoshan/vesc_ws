"""Wiring test: behave like RViz "2D Goal Pose" (publish /goal_pose once), then wait for Nav2's own result."""
import math, sys, time, rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, DurabilityPolicy
GX, GY, GYAW, TO = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
rclpy.init(); n = rclpy.create_node('fake_rviz'); pub = n.create_publisher(PoseStamped, '/goal_pose', 10)
seen = {}
def on_status(m):
    for s in m.status_list: seen[bytes(s.goal_info.goal_id.uuid)] = s.status
n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_status,
                      QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
checked = []
n.create_subscription(PoseStamped, '/goal_pose_checked', lambda m: checked.append((m.pose.position.x, m.pose.position.y)), 10)
t = time.time()
while time.time() - t < 25: rclpy.spin_once(n, timeout_sec=0.1)      # Nav2 lifecycle + costmaps
g = PoseStamped(); g.header.frame_id = 'map'; g.header.stamp = n.get_clock().now().to_msg()
g.pose.position.x, g.pose.position.y = GX, GY; g.pose.orientation.z, g.pose.orientation.w = math.sin(GYAW / 2), math.cos(GYAW / 2)
pub.publish(g); t0 = time.time(); print(f'published /goal_pose ({GX}, {GY})')
while time.time() - t0 < TO:
    rclpy.spin_once(n, timeout_sec=0.1)
    if seen and all(v in (4, 5, 6) for v in seen.values()): break
names = {1: 'ACCEPTED', 2: 'EXECUTING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
print(f'checked goal seen by bt_navigator topic: {checked} | Nav2 goals: {[names.get(v, v) for v in seen.values()]} after {time.time() - t0:.0f} s')
