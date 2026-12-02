"""LISTEN-ONLY radar check: topics, rates, point fields and values, TF base_link->radar."""
import math, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('claude_listen_radar'); buf = Buffer(); TransformListener(buf, n)
t0 = time.monotonic()
while time.monotonic() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.1)
radar_topics = sorted(t for t, ty in n.get_topic_names_and_types() if 'radar' in t or 'cloud' in t)
print('radar-related topics:', [(t, ty) for t, ty in n.get_topic_names_and_types() if t in radar_topics])
got = {}
for t, ty in n.get_topic_names_and_types():
    if t in radar_topics and 'sensor_msgs/msg/PointCloud2' in ty:
        got[t] = []
        for q in (qos_profile_sensor_data, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)):
            n.create_subscription(PointCloud2, t, lambda m, t=t: got[t].append((time.monotonic(), m)), q)
t0 = time.monotonic()
while time.monotonic() - t0 < 8: rclpy.spin_once(n, timeout_sec=0.02)
for t, L in got.items():
    if not L: print(f'{t}: NO messages in 8 s'); continue
    m = L[-1][1]
    print(f'{t}: {len(L)/8:.1f} msg/s (both QoS counted), frame "{m.header.frame_id}", fields {[f.name for f in m.fields]}')
    counts = [x.width * x.height for _, x in L]
    print(f'   points per message: min {min(counts)} median {int(np.median(counts))} max {max(counts)}')
    names = [f.name for f in m.fields]
    allp = []
    for _, x in L[-20:]:
        allp += list(point_cloud2.read_points(x, field_names=names, skip_nans=True))
    if allp:
        A = np.array([[float(v) for v in p] for p in allp])
        for i, nm in enumerate(names):
            col = A[:, i]
            print(f'   {nm:12s}: min {col.min():+9.3f}  median {np.median(col):+9.3f}  max {col.max():+9.3f}')
        if {'x', 'y'} <= set(names):
            x, y = A[:, names.index('x')], A[:, names.index('y')]
            rng = np.hypot(x, y); az = np.degrees(np.arctan2(y, x))
            print(f'   range from radar: median {np.median(rng):.2f} m ({rng.min():.2f}..{rng.max():.2f}); azimuth {az.min():+.0f}..{az.max():+.0f} deg')
for parent in ('base_link', 'base_footprint'):
    try:
        tf = buf.lookup_transform(parent, 'radar', rclpy.time.Time(), Duration(seconds=2)).transform
        r = tf.rotation; pitch = math.degrees(math.asin(max(-1, min(1, 2 * (r.w * r.y - r.z * r.x)))))
        print(f'TF {parent} -> radar: x={tf.translation.x:+.3f} y={tf.translation.y:+.3f} z={tf.translation.z:+.3f}, pitch {pitch:+.1f} deg (+ = nose down)')
    except Exception as e: print(f'TF {parent} -> radar: not available ({type(e).__name__})')
