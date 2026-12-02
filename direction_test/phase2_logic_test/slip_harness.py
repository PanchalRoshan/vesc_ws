"""Logic test for slip_estimator (isolated domain): fake radar clouds + fake /odom."""
import math, struct, time, numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64
rclpy.init(); n = rclpy.create_node('slip_harness'); rng = np.random.default_rng(1)
pr = n.create_publisher(PointCloud2, '/cloud_radar_rawtarget', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
po = n.create_publisher(Odometry, '/odom', 10)
out = {'slip': [], 'vego': []}
n.create_subscription(Float64, '/slip_ratio', lambda m: out['slip'].append((time.monotonic(), m.data)), 50)
n.create_subscription(Float64, '/radar/ego_velocity', lambda m: out['vego'].append((time.monotonic(), m.data)), 50)
K, PHI = 0.983, math.radians(0.78)
def cloud(v):
    th = np.radians(np.linspace(-40, 40, 7)); r = np.linspace(2, 9, 7)
    vr = -K * np.cos(th - PHI) * v + rng.normal(0, 0.003, 7)
    data = b''.join(struct.pack('<5f', ri * math.cos(t), ri * math.sin(t), 0.0, vri, 15.0) for ri, t, vri in zip(r, th, vr))
    m = PointCloud2(); m.header.frame_id = 'radar'; m.header.stamp = n.get_clock().now().to_msg()
    m.height, m.width, m.point_step = 1, 7, 20; m.row_step = 140; m.is_dense = True
    m.fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, nm in enumerate(['x', 'y', 'z', 'vrad', 'amplitude'])]
    m.data = data; return m
PH_ALL = [  # name, radar speed (None = no radar), wheel speed (None = no odom), spike: radar value used once in the middle, seconds
    ('S1 normal floor 0.10/0.10',   0.10, 0.10, None, 3.0),
    ('S2 slip: radar 0.05, wheel 0.10', 0.05, 0.10, None, 4.0),
    ('S3 one radar spike 0.50',     0.10, 0.10, 0.50, 3.0),
    ('S4 radar says 0, wheel 0.10', 0.00, 0.10, None, 3.0),
    ('S5 back to normal',           0.10, 0.10, None, 3.0),
    ('S6 odom stops',               0.10, None, None, 3.0),
]
import sys
PH = [p for p in PH_ALL if p[0][:2] in sys.argv[1:]] if len(sys.argv) > 1 else PH_ALL
t = time.monotonic()
while time.monotonic() - t < 4: rclpy.spin_once(n, timeout_sec=0.05)
print(f'{"phase":34s} | slip msgs | slip at end | radar speed at end | max slip in phase')
for name, vr, vw, spike, dur in PH:
    t0 = time.monotonic(); nr = no = t0; i0 = {k: len(v) for k, v in out.items()}; k = 0
    while time.monotonic() - t0 < dur:
        now = time.monotonic()
        if vr is not None and now >= nr:
            k += 1; pr.publish(cloud(spike if (spike is not None and k == 12) else vr)); nr = now + 0.1
        if vw is not None and now >= no:
            o = Odometry(); o.twist.twist.linear.x = vw; po.publish(o); no = now + 0.05
        rclpy.spin_once(n, timeout_sec=0.005)
    s = out['slip'][i0['slip']:]; v = out['vego'][i0['vego']:]
    if name.startswith('S3'): print('   S3 slip series:', [round(q[1], 3) for q in s])
    f = lambda x: f'{x:+.3f}' if x is not None else '  -  '
    print(f'{name:34s} | {len(s):9d} | {f(s[-1][1] if s else None):>11s} | {f(v[-1][1] if v else None):>18s} | {f(max((abs(q[1]) for q in s), default=None)):>8s}')
