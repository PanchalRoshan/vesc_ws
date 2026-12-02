"""LISTEN-ONLY: is the odometry running with wheel data, and what is AMCL's max_beams?"""
import time, rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from vesc_msgs.msg import VescStateStamped
rclpy.init(); n = rclpy.create_node('claude_listen_nodes'); c = {'odom': 0, 'left': 0, 'right': 0}
n.create_subscription(Odometry, '/odom', lambda m: c.__setitem__('odom', c['odom'] + 1), 10)
for s in ('left', 'right'): n.create_subscription(VescStateStamped, f'/sensors/core_{s}', lambda m, s=s: c.__setitem__(s, c[s] + 1), 50)
t0 = time.monotonic()
while time.monotonic() - t0 < 4: rclpy.spin_once(n, timeout_sec=0.05)
print(f'/odom {c["odom"]/4:.1f}/s, wheel data left {c["left"]/4:.1f}/s right {c["right"]/4:.1f}/s')
cl = n.create_client(GetParameters, '/amcl/get_parameters')
if cl.wait_for_service(timeout_sec=15):
    f = cl.call_async(GetParameters.Request(names=['max_beams'])); t0 = time.monotonic()
    while not f.done() and time.monotonic() - t0 < 15: rclpy.spin_once(n, timeout_sec=0.1)
    print('AMCL max_beams =', f.result().values[0].integer_value if f.done() else '(no answer)')
else: print('AMCL parameter service not found')
