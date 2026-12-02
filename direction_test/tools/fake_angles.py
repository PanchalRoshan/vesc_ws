"""LISTEN-ONLY (area must be EMPTY): where do fake points come from?  Per 1-degree camera angle: how often the raw
/scan and the cleaned /scan_costmap have a point inside the corridor lane (|y| <= 1.0 m, 0.17..3.5 m ahead), and at what
distance.  Also saves one RGB + depth frame.  usage: fake_angles.py SECONDS OUTDIR"""
import math, os, sys, time, numpy as np, rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Image
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = rclpy.create_node('claude_listen_fake_angles'); buf = Buffer(); TransformListener(buf, n)
S = {'/scan': [], '/scan_costmap': []}; IM = {}
for t in S: n.create_subscription(LaserScan, t, lambda m, t=t: S[t].append(m), qos_profile_sensor_data)
for t in ('/oak/rgb/image_raw', '/oak/stereo/image_raw'): n.create_subscription(Image, t, lambda m, t=t: IM.__setitem__(t, m), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.02)
for t, L in S.items():
    if not L: print(t, 'no data'); continue
    tf = buf.lookup_transform('base_footprint', L[0].header.frame_id, rclpy.time.Time(), Duration(seconds=2)).transform
    yaw = 2 * math.atan2(tf.rotation.z, tf.rotation.w); s0 = L[0]; a = s0.angle_min + np.arange(len(s0.ranges)) * s0.angle_increment
    R = np.array([np.array(s.ranges, float) for s in L if len(s.ranges) == len(a)])
    ok = np.isfinite(R) & (R >= s0.range_min) & (R <= s0.range_max)
    X = tf.translation.x + R * np.cos(yaw + a); Y = tf.translation.y + R * np.sin(yaw + a)
    lane = ok & (X >= 0.17) & (X <= 3.5) & (np.abs(Y) <= 1.0)
    print(f'\n{t}: {len(R)} scans; scans with ANY point in the lane: {lane.any(1).mean() * 100:.0f} %')
    deg = np.degrees(a)
    for lo in range(int(np.floor(deg.min())), int(np.ceil(deg.max()))):
        b = (deg >= lo) & (deg < lo + 1); f = lane[:, b].any(1)
        if f.mean() >= 0.01:
            rr = R[:, b][lane[:, b]]; yy = Y[:, b][lane[:, b]]; xx = X[:, b][lane[:, b]]
            print(f'   {lo:+3d}..{lo+1:+3d} deg: in {f.mean() * 100:4.1f} % of scans, distance {np.percentile(rr, 10):.2f}-{np.percentile(rr, 90):.2f} m, '
                  f'ahead {np.median(xx):.2f} m, sideways {np.median(yy):+.2f} m')
od = sys.argv[2]
for t, m in IM.items():
    if 'rgb' in t and m.encoding in ('bgr8', 'rgb8'):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        if m.encoding == 'bgr8': img = img[:, :, ::-1]
        from PIL import Image as P; P.fromarray(img).save(os.path.join(od, 'camera_now.png')); print('saved camera_now.png', m.width, m.height)
    elif 'stereo' in t: np.save(os.path.join(od, 'depth_now.npy'), np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)); print('saved depth_now.npy', m.width, m.height)
