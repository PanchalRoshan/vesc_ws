"""LISTEN-ONLY localization monitor: one line per RTAB-Map update.  usage: loc_watch.py SECONDS"""
import sys, time, math, rclpy
from rclpy.duration import Duration
from rtabmap_msgs.msg import Info
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
secs = float(sys.argv[1]); rclpy.init(); n = rclpy.create_node('claude_listen_loc')
buf = Buffer(); TransformListener(buf, n)
st = {'cov': None, 'ncov': 0, 'dist': 0.0, 'last': None, 'v': 0.0}
def on_loc(m): st['cov'] = m.pose.covariance[0]; st['ncov'] += 1
def on_odom(m):
    p = m.pose.pose.position
    if st['last']: st['dist'] += math.hypot(p.x - st['last'][0], p.y - st['last'][1])
    st['last'] = (p.x, p.y); st['v'] = m.twist.twist.linear.x
def on_info(m):
    s = dict(zip(m.stats_keys, m.stats_values)) if hasattr(m, 'stats_keys') else {}
    def g(k): return next((v for kk, v in s.items() if kk.startswith(k)), float('nan'))
    try:
        t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time(), Duration(seconds=0.2)).transform
        yaw = math.degrees(2 * math.atan2(t.rotation.z, t.rotation.w)); pose = f'x={t.translation.x:6.2f} y={t.translation.y:5.2f} z={t.translation.z:+5.2f} yaw={yaw:+6.1f}'
    except Exception:
        pose = 'map pose ?'
    print(f"{time.monotonic()-t0:6.1f}s node {m.ref_id:4d} | loop {m.loop_closure_id:4d} prox {m.proximity_detection_id:4d} | "
          f"best hyp {int(g('Loop/Highest_hypothesis_id')) if not math.isnan(g('Loop/Highest_hypothesis_id')) else -1:4d} "
          f"val {g('Loop/Highest_hypothesis_value'):.2f} | matches {g('Loop/Visual_matches'):4.0f} inliers {g('Loop/Visual_inliers'):4.0f} "
          f"rejected {g('Loop/Rejected_hypothesis'):.0f} | cov {st['cov'] if st['cov'] is not None else float('nan'):8.4f} | "
          f"rolled {st['dist']:5.2f} m v {st['v']:+.2f} | {pose}", flush=True)
n.create_subscription(Info, '/rtabmap/info', on_info, 10)
n.create_subscription(PoseWithCovarianceStamped, '/rtabmap/localization_pose', on_loc, 10)
n.create_subscription(Odometry, '/odom', on_odom, 10)
t0 = time.monotonic()
while time.monotonic() - t0 < secs: rclpy.spin_once(n, timeout_sec=0.05)
